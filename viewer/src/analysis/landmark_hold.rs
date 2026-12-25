//! Static objects pinned to the ground between reports. Drives stop
//! listing signs, cones and markings about 25 m ahead, so drawing only the
//! latest Objects packet makes them vanish before the car passes. This
//! looks back over recent packets, maps every report into the playhead
//! car frame through the recorded poses, and keeps objects that left the
//! packet. Packets are walked newest first, so each object is placed by
//! its closest report and older, farther reports only confirm it; within
//! a packet reports match held objects one to one.
//! A pure function of the playhead, so a seek shows what playing up to it
//! does. The search only depends on the latest packet: [`Held`] keeps it
//! until the next one and then only moves what it found with the car.
use super::pose::{pose_after, pose_at, relative, with_poses, PoseSample, Poses, Relative};
use super::route::{route_index, Pose};
use super::signs::{is_arrow, is_marking};
use super::terrain::smoothstep;
use crate::log::model::{Landmark, Lists};
use glam::Vec4;

/// How far back reports count, seconds.
pub const HOLD: f64 = 8.0;
/// History samples per class are grouped in intervals of this many seconds.
pub const STEP: f64 = 0.1;
/// A held object is dropped this far behind the car, metres.
pub const BEHIND: f64 = 30.0;
/// Reports of one class closer than this are one object, metres, plus
/// [`MATCH_PER_METRE`] of the older report's range: far reports wander
/// several metres (a stop sign seen from 60 m projected 4–5 m apart).
const MATCH: f64 = 2.0;
const MATCH_PER_METRE: f64 = 0.1;
/// Road paint of one class this close along (and across) its lane is one
/// symbol, metres. The car corrects the place of a STOP by several metres
/// while it creeps up to it, and only then tells which way an arrow points.
/// Arrows in a row are painted twice as far apart.
const PAINT: [f64; 2] = [7.0, 1.5];
/// Most objects returned per frame.
const MAX_HELD: usize = 512;
/// Cone, bins and post: the car takes one for another from afar.
const UPRIGHT: [u8; 4] = [34, 41, 42, 45];
/// Every upright object keeps its ID until it is out of view, and the ID
/// rests for at least 9 s before another gets it. Silence this long ends it.
const ID_GAP: f64 = 1.0;
/// How far around an object's latest report its class counts, seconds. The
/// longest-lived ID lasted 24 s.
pub(crate) const VOTES: f64 = 12.0;

/// Seconds in which an object shows once it is reported, and the metres
/// before [`BEHIND`] over which it goes again.
const APPEAR: f64 = 0.6;
const LEAVE: f64 = 6.;

/// The history interval `t` is in.
fn slot_at(t: f64) -> i64 {
    (t * STEP.recip()) as i64
}

struct Seen {
    /// In the car frame at the latest packet.
    item: Landmark,
    /// As reported, and the car then.
    report: (Landmark, PoseSample),
    previous: [f32; 2],
    /// Its oldest report so far. The walk goes backwards.
    first: f64,
    latest: f64,
    confirmed: bool,
    fresh: bool,
}

/// Whether two reports in one car frame can be the same symbol on the road.
fn same_paint(a: &Landmark, [x, y]: [f32; 2], kind: u8, [u, v]: [f32; 2]) -> bool {
    if !(is_marking(a.kind) && (a.kind == kind || is_arrow(a.kind) && is_arrow(kind))) { return false; }
    let (s, c) = f64::from(a.yaw).sin_cos();
    let (x, y) = (f64::from(x - u), f64::from(y - v));
    (c * x + s * y).abs() < PAINT[0] && (c * y - s * x).abs() < PAINT[1]
}

/// A report placed in the car frame at the latest packet.
struct Report<'a> {
    item: &'a Landmark,
    x: f32,
    y: f32,
    /// How far from it the object may be listed, metres squared.
    reach: f64,
}

impl Seen {
    fn new(item: Landmark, report: (Landmark, PoseSample), fresh: bool) -> Self {
        let latest = report.1.time;
        Self { item, report, previous: [item.x, item.y], first: latest, latest, confirmed: false, fresh }
    }

    /// Metres squared to a report of this object, `None` for another one's.
    fn apart(&self, p: &Report) -> Option<f32> {
        // The same roadside marker can alternate between cone and post,
        // and with its ID between any upright classes.
        // Its position can also be corrected gradually as we approach.
        // Follow those corrections backwards by at most two matching
        // radii from the newest report. Only the newest report is drawn.
        let apart = |x: f32, y: f32| (x - p.x).powi(2) + (y - p.y).powi(2);
        let (a, b) = (&self.item, p.item);
        if same_paint(a, self.previous, b.kind, [p.x, p.y]) {
            return Some(apart(self.previous[0], self.previous[1]));
        }
        let marker = matches!(b.kind, 34 | 45) && matches!(a.kind, 34 | 45)
            || b.id != 0 && b.id == a.id && UPRIGHT.contains(&b.kind) && UPRIGHT.contains(&a.kind);
        if !marker && b.kind != a.kind {
            return None;
        }
        let mut d = apart(a.x, a.y);
        if marker && f64::from(d) < 4. * p.reach {
            let previous = apart(self.previous[0], self.previous[1]);
            if previous < d { d = previous; }
        }
        (f64::from(d) < p.reach).then_some(d)
    }
}

/// `x` and `y` of the newest and of the last matched report of four objects.
type Four = [Vec4; 4];
/// No report.
const NONE: usize = usize::MAX;

/// The objects so far.
#[derive(Default)]
struct Found {
    seen: Vec<Seen>,
    /// Where they are, in columns: most pairs of objects and reports are
    /// far apart, and this tells for four at once.
    places: Vec<Four>,
}

impl Found {
    fn push(&mut self, s: Seen) {
        let b = self.seen.len();
        if b.is_multiple_of(4) { self.places.push([Vec4::INFINITY; 4]); }
        let ([x, y], place) = (s.previous, &mut self.places[b / 4]);
        for (column, v) in place.iter_mut().zip([x, y, x, y]) { column[b % 4] = v; }
        self.seen.push(s);
    }

    /// Follows an object back to an older report.
    fn follow(&mut self, b: usize, p: &Report, t: f64) {
        let s = &mut self.seen[b];
        s.previous = [p.x, p.y];
        s.first = t;
        // Two consecutive packets can straddle an interval edge.
        // Preserve the minimum time between confirming sightings.
        s.confirmed |= s.latest - t >= STEP && (s.item.kind == p.item.kind || is_arrow(p.item.kind));
        let [.., x, y] = &mut self.places[b / 4];
        (x[b % 4], y[b % 4]) = (p.x, p.y);
    }

    /// The nearest object report `a` can be of, unless `claims` has a
    /// nearer report of it. If `guess` is right, one look at the rest will do.
    fn nearest(&self, a: usize, p: &Report, claims: &[(f32, usize)], guess: usize) -> (f32, usize) {
        // No match is farther. Paint goes 7.2 m.
        let mut best = (p.reach.clamp(52., f64::from(f32::MAX)) as f32, NONE);
        let look = |b: usize, best: &mut (f32, usize)| {
            let nearer = |&d: &f32| (d, b) < *best && (d, a) < claims[b];
            if let Some(d) = self.seen[b].apart(p).filter(nearer) { *best = (d, b); }
        };
        if guess != NONE { look(guess, &mut best); }
        let [px, py] = [p.x, p.y].map(Vec4::splat);
        for (k, &[x, y, u, v]) in self.places.iter().enumerate() {
            let [x, y, u, v] = [x - px, y - py, u - px, v - py];
            let near = (x * x + y * y).min(u * u + v * v);
            let mut close = near.cmple(Vec4::splat(best.0)).bitmask();
            while close != 0 {
                let b = 4 * k + close.trailing_zeros() as usize;
                if b != guess { look(b, &mut best); }
                close &= close - 1;
            }
        }
        best
    }

    /// Finds the report of each object, or [`NONE`]. One packet lists each
    /// object once: match its reports one to one, nearest pairs first, so a
    /// row of cones never folds into one. Every report takes the nearest
    /// object that has none nearer, and the one it displaces looks again.
    /// `last` has the objects of the packet before, mostly in this order.
    fn pair(&self, reports: &[Report], last: &[usize], claims: &mut Vec<(f32, usize)>) {
        claims.clear();
        claims.resize(self.seen.len(), (f32::INFINITY, NONE));
        for first in 0..reports.len() {
            let mut a = first;
            while let Some(p) = reports.get(a) {
                let (d, b) = self.nearest(a, p, claims, last.get(a).copied().unwrap_or(NONE));
                if b == NONE { break; }
                a = std::mem::replace(&mut claims[b], (d, a)).1;
            }
        }
    }
}

/// Where `p`, reported in a frame `r` away, is in the playhead car frame
/// (the same SE(2) transform that places terrain and paint).
fn place(p: &Landmark, r: &Relative) -> [f32; 2] {
    let (x, y) = (p.x as f64, p.y as f64);
    [(x * r.c - y * r.s - r.dz) as f32, (x * r.s + y * r.c - r.dx) as f32]
}

fn project(p: &Landmark, r: &Relative, angle: f64) -> Landmark {
    let [x, y] = place(p, r);
    Landmark { x, y, yaw: (p.yaw as f64 + angle) as f32, ..*p }
}

/// Gives upright objects the class they had most of the time under their
/// ID, close reports counting more. A cone is often a post until it is 10
/// or 20 m away. A replay knows better from the start.
fn settle_classes(stream: &Lists<Landmark>, latest: usize, hindsight: bool, seen: &mut [Seen]) {
    struct Votes { id: u16, seen: usize, last: f64, weight: [f64; UPRIGHT.len()] }
    let mut votes: Vec<Votes> = seen.iter().enumerate()
        .filter(|(_, s)| s.item.id != 0 && UPRIGHT.contains(&s.item.kind))
        .map(|(seen, s)| Votes { id: s.item.id, seen, last: s.latest, weight: [0.; UPRIGHT.len()] })
        .collect();
    votes.sort_by_key(|v| v.id);
    votes.dedup_by_key(|v| v.id);
    let from = stream.time(latest);
    let mut last = vec![];
    let mut count = |packets: &mut dyn Iterator<Item = usize>, way: f64| {
        for v in &mut votes { v.last = seen[v.seen].latest; }
        let mut slot = -1;
        for i in packets {
            let t = stream.time(i);
            if (t - from).abs() > VOTES { break; }
            if slot_at(t) == slot { continue; }
            slot = slot_at(t);
            // Nobody left to vote for.
            if votes.iter().all(|v| (t - v.last) * way > ID_GAP) { break; }
            let items = stream.items(i);
            last.resize(items.len(), usize::MAX);
            for (it, last) in items.iter().zip(&mut last) {
                let Some(class) = UPRIGHT.iter().position(|&k| k == it.kind) else { continue };
                // Mostly listed in the same order as before.
                if votes.get(*last).is_none_or(|v| v.id != it.id) {
                    let Ok(found) = votes.binary_search_by_key(&it.id, |v| v.id) else { continue };
                    *last = found;
                }
                let v = &mut votes[*last];
                if (t - v.last).abs() > ID_GAP { continue; }
                v.last = t;
                v.weight[class] += 1. / (5. + f64::from((it.x * it.x + it.y * it.y).sqrt()));
            }
        }
    };
    count(&mut (0..=latest).rev(), -1.);
    if hindsight { count(&mut (latest + 1..stream.len()), 1.); }
    for v in votes {
        let (class, weight) = v.weight.into_iter().enumerate().max_by(|a, b| a.1.total_cmp(&b.1)).unwrap();
        if weight > 0. { seen[v.seen].item.kind = UPRIGHT[class]; }
    }
}

/// The latest packet's objects of the classes `keep` accepts, plus those
/// reported in at least two sampled packets of the [`HOLD`] seconds before
/// it that are no longer listed, as long as no pose gap lies in between and
/// they are less than [`BEHIND`] metres behind. The newest report of each
/// object wins (reports sharpen as the car approaches), except for the
/// class of upright objects ([`settle_classes`]). Without a pose
/// only the latest packet is returned.
///
/// With each comes how much of it shows, 0 to 1. One that is new fades in,
/// unless it was there from the first report on or since a gap.
pub struct Held {
    keep: fn(u8) -> bool,
    /// Whether reports after the playhead may tell what class a thing is.
    pub hindsight: bool,
    /// The packets and poses that `found` came from.
    key: Option<Key>,
    found: Vec<Pinned>,
}

/// Times instead of indices: those change their meaning in a live window.
#[derive(Clone, Copy, PartialEq)]
struct Key {
    first: f64,
    latest: f64,
    packets: usize,
    pose: f64,
    poses: usize,
    hindsight: bool,
}

struct Pinned {
    /// As reported.
    item: Landmark,
    /// The car at the time, None for the latest packet's.
    from: Option<PoseSample>,
    /// When it turned up, if it did.
    since: f64,
}

impl Held {
    pub fn new(keep: fn(u8) -> bool) -> Self {
        Self { keep, hindsight: true, key: None, found: vec![] }
    }

    /// Everything on the ground at `time`, in the car frame of `now`.
    pub fn at(&mut self, stream: &Lists<Landmark>, poses: Poses, time: f64, now: Option<&PoseSample>) -> Vec<(Landmark, f32)> {
        with_poses!(poses, p => self.along(stream, p, time, now))
    }

    fn along<P: Pose>(&mut self, stream: &Lists<Landmark>, route: &[P], time: f64, now: Option<&PoseSample>) -> Vec<(Landmark, f32)> {
        let Some(latest) = stream.sample(time) else { return vec![] };
        let t = stream.time(latest);
        // Later poses would refine the car's place at this packet and make
        // the result depend on when it was first asked for.
        let (Some(now), Some(ni), Some(i)) = (now, route_index(route, time), route_index(route, t)) else {
            return stream.items(latest).iter().filter(|it| (self.keep)(it.kind)).map(|&it| (it, 1.)).collect();
        };
        let key = Key { first: stream.time(0), latest: t, packets: stream.len(), pose: route[0].time(), poses: i, hindsight: self.hindsight };
        if self.key != Some(key) {
            self.key = Some(key);
            self.found = find(stream, latest, &route[..=i], self.keep, self.hindsight);
        }
        let cut = route[i + 1..=ni].iter().any(|p| p.gap());
        self.found.iter().filter_map(|f| {
            let item = match &f.from {
                None => f.item,
                Some(_) if cut => return None,
                Some(from) => {
                    let r = relative(Some(from), Some(now));
                    Some(project(&f.item, &r, r.s.atan2(r.c))).filter(|p| f64::from(p.x) > -BEHIND)?
                }
            };
            let left = (BEHIND + f64::from(item.x)) / LEAVE;
            Some((item, smoothstep(((time - f.since) / APPEAR).min(left), 0., 1.) as f32))
        }).collect()
    }
}

/// `route` ends at the latest packet.
fn find<P: Pose>(stream: &Lists<Landmark>, latest: usize, route: &[P], keep: fn(u8) -> bool, hindsight: bool) -> Vec<Pinned> {
    let time = stream.time(latest);
    let mut latest_items: Vec<Landmark> = stream.items(latest).iter().filter(|it| keep(it.kind)).copied().collect();
    // For a moment a packet lists paint both where it was thought to be and
    // where it is, further on.
    let all = latest_items.clone();
    latest_items.retain(|s| !is_marking(s.kind) || !all.iter().any(|o| o.x > s.x && same_paint(s, [s.x, s.y], o.kind, [o.x, o.y])));
    let Some(now) = pose_at(route, time) else {
        return latest_items.into_iter().map(|item| Pinned { item, from: None, since: f64::NEG_INFINITY }).collect();
    };
    let mut found = Found::default();
    for it in latest_items { found.push(Seen::new(it, (it, PoseSample { time, ..now }), true)); }
    // Anchor history samples to the recording clock. Counting back from
    // each new packet would periodically skip the same old sightings and
    // make a stationary object blink even as empty packets arrive.
    let mut sampled = [-1; 256];
    let (mut reports, mut claims, mut objects) = (vec![], vec![], vec![]);
    let mut k = route.len() - 1;
    'history: for i in (0..latest).rev() {
        let t = stream.time(i);
        if t < time - HOLD {
            break;
        }
        let slot = slot_at(t);
        let mut items = stream.items(i).iter()
            .filter(|it| sampled[it.kind as usize] != slot && keep(it.kind))
            .peekable();
        if items.peek().is_none() {
            continue;
        }
        // Back to the pose at the packet, but not across a gap.
        while route[k].time() > t {
            if k == 0 || route[k].gap() { break 'history; }
            k -= 1;
        }
        let Some(from) = pose_after(route, k, t) else { break };
        let from = PoseSample { time: t, ..from };
        let r = relative(Some(&from), Some(&now));
        reports.clear();
        reports.extend(items.map(|item| {
            let (x, y) = (f64::from(item.x), f64::from(item.y));
            let reach = (MATCH + MATCH_PER_METRE * (x * x + y * y).sqrt()).powi(2);
            let [x, y] = place(item, &r);
            Report { item, x, y, reach }
        }));
        // Take the whole newest observation of each class in this
        // interval. A pole must not displace a row of cones.
        for p in &reports { sampled[p.item.kind as usize] = slot; }
        found.pair(&reports, &objects, &mut claims);
        objects.clear();
        objects.resize(reports.len(), NONE);
        for (b, &(_, a)) in claims.iter().enumerate().filter(|(_, c)| c.1 != NONE) {
            objects[a] = b;
            found.follow(b, &reports[a], t);
        }
        for (p, object) in reports.iter().zip(&mut objects).filter(|(_, b)| **b == NONE) {
            let known = |s: &Seen| same_paint(&s.item, s.previous, p.item.kind, [p.x, p.y]);
            if found.seen.len() < MAX_HELD && !(is_marking(p.item.kind) && found.seen.iter().any(known)) {
                *object = found.seen.len();
                found.push(Seen::new(project(p.item, &r, r.s.atan2(r.c)), (*p.item, from), false));
            }
        }
    }
    // What was there from the start, or since a gap, never turned up.
    while k > 0 && !route[k].gap() && route[k].time() >= time - HOLD { k -= 1; }
    let start = stream.time(0).max(route[k].time()) + 2. * STEP;
    let mut seen = found.seen;
    settle_classes(stream, latest, hindsight, &mut seen);
    seen.into_iter().filter(|s| s.fresh || s.confirmed).map(|s| Pinned {
        item: Landmark { kind: s.item.kind, ..s.report.0 },
        from: (!s.fresh).then_some(s.report.1),
        since: if s.first <= start { f64::NEG_INFINITY } else { s.first },
    }).collect()
}

/// The objects of [`Held::at`] without a memory.
#[cfg(test)]
pub fn held(stream: &Lists<Landmark>, poses: Poses, time: f64, now: Option<&PoseSample>, keep: fn(u8) -> bool) -> Vec<Landmark> {
    Held::new(keep).at(stream, poses, time, now).into_iter().map(|s| s.0).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::pose::test_pose;

    fn cone(x: f32, y: f32) -> Landmark {
        Landmark { dimensions: [0.; 3], x, y, height: 0.0, yaw: 0.0, value: 0, id: 0, kind: 34 }
    }

    /// The car drives north at 10 m/s past a cone 30 m ahead of the
    /// start, reported every 20 ms while more than 25 m ahead.
    fn drive(gap_at: Option<f64>) -> (Lists<Landmark>, Vec<PoseSample>) {
        let mut stream = Lists::default();
        let mut route = vec![];
        for k in 0..450 {
            let t = k as f64 * 0.02;
            let travelled = 10.0 * t;
            route.push(test_pose(t, 0.0, travelled, std::f64::consts::FRAC_PI_2, gap_at.is_some_and(|g| (t - g).abs() < 0.01)));
            let ahead = 30.0 - travelled as f32;
            if ahead > 25.0 {
                stream.stage(cone(ahead, 1.0)).unwrap();
                stream.stage(Landmark { kind: 5, ..cone(ahead, 1.0) }).unwrap();
            }
            stream.commit(t, ());
        }
        (stream, route)
    }

    fn held(stream: &Lists<Landmark>, route: &[PoseSample], t: f64, now: Option<&PoseSample>, keep: fn(u8) -> bool) -> Vec<Landmark> {
        Held::new(keep).along(stream, route, t, now).into_iter().map(|s| s.0).collect()
    }

    fn at(stream: &Lists<Landmark>, route: &[PoseSample], t: f64) -> Vec<Landmark> {
        held(stream, route, t, pose_at(route, t).as_ref(), |k| k == 34)
    }

    #[test]
    fn playing_shows_what_a_seek_does() {
        for gap in [None, Some(4.)] {
            let (stream, route) = drive(gap);
            let (mut playing, fresh) = (Held::new(|k| k == 34), || Held::new(|k| k == 34));
            for k in 0..540 {
                let t = f64::from(k) / 60.;
                let now = pose_at(&route, t);
                assert_eq!(playing.along(&stream, &route, t, now.as_ref()), fresh().along(&stream, &route, t, now.as_ref()), "{t}");
            }
        }
    }

    #[test]
    fn keeps_a_cone_on_the_ground_after_its_last_report() {
        let (stream, route) = drive(None);
        // 2 s in: the cone stopped being reported at 0.5 s; it is now
        // 10 m ahead, not where it was last listed.
        let got = at(&stream, &route, 2.0);
        assert_eq!(got.len(), 1, "{got:?}");
        assert!((got[0].x - 10.0).abs() < 0.3 && (got[0].y - 1.0).abs() < 0.1, "{got:?}");
        // Passed and more than 30 m behind: gone.
        assert!(at(&stream, &route, 7.0).is_empty());
    }

    #[test]
    fn a_new_cone_fades_in_and_one_far_behind_out() {
        let mut stream = Lists::default();
        let mut route = vec![];
        // Two cones, the second one first reported after 2 s.
        for k in 0..450 {
            let (t, travelled) = (f64::from(k) * 0.02, 0.2 * k as f32);
            route.push(test_pose(t, 0.0, f64::from(travelled), std::f64::consts::FRAC_PI_2, false));
            for (from, at) in [(0., 30.), (2., 45.)] {
                if t >= from && at - travelled > 5. { stream.stage(cone(at - travelled, 1.)).unwrap(); }
            }
            stream.commit(t, ());
        }
        // From the nearest on.
        let shown = |t: f64| {
            let mut all = Held::new(|k| k == 34).along(&stream, &route, t, pose_at(&route, t).as_ref());
            all.sort_by(|a, b| a.0.x.total_cmp(&b.0.x));
            all.iter().map(|s| (100. * s.1).round()).collect::<Vec<_>>()
        };
        assert_eq!(shown(0.), [100.]);
        assert_eq!(shown(1.9), [100.]);
        let rise: Vec<_> = (0..36).map(|i| shown(2.02 + f64::from(i) * 0.02)[1]).collect();
        assert!(rise[0] < 2. && rise.is_sorted() && rise[35] == 100. && rise.windows(2).all(|w| w[1] - w[0] < 8.), "{rise:?}");
        assert_eq!(shown(5.3), [100.; 2]);
        // 27 m behind: half gone.
        assert_eq!(shown(5.7), [50., 100.]);
    }

    #[test]
    fn never_holds_across_a_pose_gap_or_a_heading_change_wrongly() {
        let (stream, route) = drive(Some(1.0));
        assert!(at(&stream, &route, 2.0).is_empty());
        // A quarter turn maps forward onto the left.
        let r = relative(Some(&test_pose(0.0, 0.0, 0.0, std::f64::consts::FRAC_PI_2, false)), Some(&test_pose(0.0, 0.0, 0.0, 0.0, false)));
        let p = project(&cone(10.0, 0.0), &r, r.s.atan2(r.c));
        assert!(p.x.abs() < 1e-4 && (p.y.abs() - 10.0).abs() < 1e-4 && (p.yaw.abs() - std::f32::consts::FRAC_PI_2).abs() < 1e-4, "{p:?}");
    }

    #[test]
    fn far_reports_confirm_instead_of_spawning_ghosts() {
        // Parked car; a sign 50 m ahead earlier reported 4 m too far, and a
        // second sign 3 m beside it.
        let mut stream = Lists::default();
        let route: Vec<PoseSample> = (0..100).map(|k| test_pose(k as f64 * 0.02, 0.0, 0.0, 0.0, false)).collect();
        for k in 0..100 {
            let near = k >= 50;
            let x = if near { 50.0 } else { 54.0 };
            stream.stage(Landmark { kind: 1, ..cone(x, 0.0) }).unwrap();
            if near {
                stream.stage(Landmark { kind: 1, ..cone(50.0, 3.0) }).unwrap();
            }
            if k < 99 {
                stream.commit(k as f64 * 0.02, ());
            }
        }
        stream.commit(1.98, ());
        let now = pose_at(&route, 1.98);
        let mut got: Vec<_> = held(&stream, &route, 1.98, now.as_ref(), |k| k == 1).iter().map(|l| (l.x, l.y)).collect();
        got.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert_eq!(got, [(50.0, 0.0), (50.0, 3.0)]);
    }

    #[test]
    fn keeps_every_cone_of_a_row_whose_near_end_drops_out_first() {
        // Driving north at 10 m/s along cones every 1.5 m, 30–45 m ahead
        // of the start; each is reported only while more than 25 m ahead.
        let mut stream = Lists::default();
        let mut route = vec![];
        for k in 0..100 {
            let t = k as f64 * 0.02;
            route.push(test_pose(t, 0.0, 10.0 * t, std::f64::consts::FRAC_PI_2, false));
            for c in 0..10 {
                let ahead = 30.0 + 1.5 * c as f32 - 10.0 * t as f32;
                if ahead > 25.0 {
                    stream.stage(cone(ahead, 2.0)).unwrap();
                }
            }
            stream.commit(t, ());
        }
        let now = pose_at(&route, 1.98);
        assert_eq!(held(&stream, &route, 1.98, now.as_ref(), |k| k == 34).len(), 10);
    }

    #[test]
    fn pairs_as_if_every_distance_were_sorted() {
        let mut seed = 1u32;
        let mut random = |n: u32| {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 16) % n
        };
        let mut claims = vec![];
        for _ in 0..500 {
            // On a coarse grid, where many are equally far apart.
            let mut some = |n: u32| -> Vec<Landmark> {
                (0..random(n)).map(|_| {
                    let (x, y) = (random(24) as f32, random(8) as f32);
                    Landmark { kind: [34, 45, 41, 36, 49, 66][random(6) as usize], id: random(9) as u16, yaw: random(3) as f32, ..cone(x, y) }
                }).collect()
            };
            let (objects, listed) = (some(30), some(20));
            let reports: Vec<Report> = listed.iter().map(|item| Report { item, x: item.x, y: item.y, reach: 9. }).collect();
            let mut found = Found::default();
            for item in objects { found.push(Seen::new(item, (item, PoseSample { time: 1., ..Default::default() }), false)); }
            for (b, p) in reports.iter().enumerate().filter(|&(b, _)| b % 3 == 0 && b < found.seen.len()).collect::<Vec<_>>() {
                found.follow(b, p, 0.);
            }
            let mut pairs = vec![];
            for (a, p) in reports.iter().enumerate() {
                pairs.extend(found.seen.iter().enumerate().filter_map(|(b, s)| Some((s.apart(p)?, a, b))));
            }
            pairs.sort_by(|a, b| a.partial_cmp(b).unwrap());
            let mut nearest = vec![NONE; found.seen.len()];
            for (_, a, b) in pairs {
                if nearest[b] == NONE && !nearest.contains(&a) { nearest[b] = a; }
            }
            // Good and bad guesses alike.
            let last: Vec<usize> = (0..found.seen.len()).rev().collect();
            for last in [&[][..], &last] {
                found.pair(&reports, last, &mut claims);
                assert_eq!(claims.iter().map(|c| c.1).collect::<Vec<_>>(), nearest);
            }
        }
    }

    #[test]
    fn empty_updates_do_not_resample_the_last_sightings() {
        let mut stream = Lists::default();
        let mut route = vec![];
        for k in 0..80 {
            let t = f64::from(k) * 0.02;
            route.push(test_pose(t, 0., 0., 0., false));
            // Three reports at the same phase of different 100 ms
            // intervals, then only an unrelated pole.
            if matches!(k, 2 | 7 | 12) {
                stream.stage(cone(15., 1.)).unwrap();
            }
            stream.stage(Landmark { kind: 45, ..cone(18., 5.) }).unwrap();
            stream.commit(t, ());
        }
        for p in &route[15..] {
            let items = held(&stream, &route, p.time, Some(p), |k| matches!(k, 34 | 45));
            assert_eq!(items.iter().filter(|item| item.kind == 34).count(), 1, "at {:.2}", p.time);
        }
    }

    #[test]
    fn corrected_marker_class_wins_without_erasing_a_neighbour() {
        let mut stream = Lists::default();
        let mut route = vec![];
        let post = |x| Landmark { kind: 45, ..cone(x, 1.) };
        for (t, marker) in [(0., cone(8., 1.)), (0.2, cone(8., 1.)), (0.4, cone(10., 1.)), (0.6, post(12.))] {
            route.push(test_pose(t, 0., 0., 0., false));
            stream.stage(marker).unwrap();
            stream.commit(t, ());
        }
        let markers = |stream: &Lists<Landmark>, t| {
            held(stream, &route, t, pose_at(&route, t).as_ref(), |k| matches!(k, 34 | 45))
        };
        // The estimate moved gradually while changing from cone to post.
        assert_eq!(markers(&stream, 0.6), [post(12.)]);
        // Two markers reported together remain distinct, even close by.
        stream.stage(post(12.)).unwrap();
        stream.stage(cone(12.6, 1.)).unwrap();
        stream.commit(0.7, ());
        assert_eq!(markers(&stream, 0.7), [post(12.), cone(12.6, 1.)]);
    }

    /// A cone is a post until we are 15 m away, and one flash of a bin.
    /// Then its ID goes to a post.
    #[test]
    fn an_upright_object_keeps_one_class_under_its_id() {
        let mut stream = Lists::default();
        let mut route = vec![];
        for k in 0..=800 {
            let t = f64::from(k) * 0.02;
            let came = 10. * t as f32;
            route.push(test_pose(t, 0., f64::from(came), std::f64::consts::FRAC_PI_2, false));
            for (kind, ahead) in [(if k == 210 { 41 } else if came < 35. { 45 } else { 34 }, 50. - came), (45, 200. - came)] {
                if ahead > -20. && (kind != 45 || ahead < 60.) { stream.stage(Landmark { kind, id: 7, ..cone(ahead, 1.) }).unwrap(); }
            }
            stream.commit(t, ());
        }
        let kinds = |stream: &Lists<Landmark>, t: f64| -> Vec<u8> {
            held(stream, &route, t, pose_at(&route, t).as_ref(), |k| UPRIGHT.contains(&k)).iter().map(|l| l.kind).collect()
        };
        for t in [0.5, 2., 3.4, 3.6, 4.2, 6.] { assert_eq!(kinds(&stream, t), [34], "at {t}"); }
        assert_eq!(kinds(&stream, 15.), [45]);
        // Live knows only the past, and turns once.
        let mut live = Lists::default();
        let mut shown = vec![];
        for i in 0..350 {
            for &it in stream.items(i) { live.stage(it).unwrap(); }
            live.commit(stream.time(i), ());
            shown.extend(kinds(&live, stream.time(i)));
        }
        shown.dedup();
        assert_eq!(shown, [45, 34]);
    }

    #[test]
    fn straddling_a_sample_boundary_does_not_confirm_a_single_flash() {
        let mut stream = Lists::default();
        let mut route = vec![];
        for t in [0.09, 0.11, 0.13] {
            route.push(test_pose(t, 0., 0., 0., false));
            if t < 0.13 {
                stream.stage(cone(15., 1.)).unwrap();
            }
            stream.commit(t, ());
        }
        assert_eq!(at(&stream, &route, 0.11).len(), 1);
        assert!(at(&stream, &route, 0.13).is_empty());
    }

    /// A STOP or arrow in our lane, `x` metres ahead.
    fn paint(kind: u8, x: f32, y: f32) -> Landmark {
        Landmark { kind, ..cone(x, y) }
    }

    /// Creeping up at 2 m/s until `end`. `reports` gets the time and how far
    /// we came. Returns what lies on the road at the end, from the start.
    fn creep(end: f64, reports: impl Fn(f32, f32) -> Vec<Landmark>) -> Vec<(u8, f32)> {
        let mut stream = Lists::default();
        let mut route = vec![];
        for k in 0..=(end * 50.) as i32 {
            let (t, came) = (k as f32 * 0.02, k as f32 * 0.04);
            route.push(test_pose(f64::from(t), 0., f64::from(came), std::f64::consts::FRAC_PI_2, false));
            for item in reports(t, came) { stream.stage(item).unwrap(); }
            stream.commit(f64::from(t), ());
        }
        let now = pose_at(&route, end);
        held(&stream, &route, end, now.as_ref(), is_marking).iter().map(|l| (l.kind, (f64::from(l.x) + 2. * end).round() as f32)).collect()
    }

    #[test]
    fn paint_whose_place_is_corrected_while_we_creep_up_stays_one_symbol() {
        // One STOP slides from 10 to 22 m, and for a while both its old and
        // its new place are listed. The next lane has its own.
        let place = |t: f32| 10. + 4. * t.floor();
        let stops = |end| creep(end, |t, came| {
            let mut all = vec![paint(66, place(t) - came, 0.), paint(66, 20. - came, -3.3)];
            if t % 1. < 0.3 && t > 1. { all.insert(0, paint(66, place(t) - 4. - came, 0.)); }
            all
        });
        for end in [3.2, 3.9] { assert_eq!(stops(end), [(66, 22.), (66, 20.)], "{end}"); }
        // An arrow only tells where it points once it is near, and may be
        // out of sight right after.
        for gone in [9., 2.1] {
            let arrow = creep(3.9, |t, came| if t < gone { vec![paint(if t < 2. { 47 } else { 48 }, place(t) - came, 0.)] } else { vec![] });
            assert_eq!(arrow, [(48, if gone < 3. { 18. } else { 22. })]);
        }
    }

    #[test]
    fn arrows_in_a_row_stay_apart() {
        // Listed up to 15 m ahead and 5 m behind, 14 m apart in one lane.
        let seen = |came: f32| [4., 18., 32.].map(|x| x - came).into_iter().filter(|x| (-5. ..15.).contains(x));
        let mut row = creep(3.9, |_, came| seen(came).map(|x| paint(49, x, 0.)).collect());
        row.sort_by(|a, b| a.1.total_cmp(&b.1));
        assert_eq!(row, [(49, 4.), (49, 18.)]);
    }

    #[test]
    fn without_poses_only_the_latest_packet_counts() {
        let (stream, _) = drive(None);
        let route: Vec<PoseSample> = vec![];
        assert_eq!(held(&stream, &route, 0.1, None, |k| k == 34).len(), 1);
        assert!(held(&stream, &route, 2.0, None, |k| k == 34).is_empty());
    }
}
