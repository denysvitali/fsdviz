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
mod tests;
