//! Static objects pinned to the ground between reports. Drives stop
//! listing signs, cones and markings about 25 m ahead, so drawing only the
//! latest Objects packet makes them vanish before the car passes. This
//! looks back over recent packets, maps every report into the playhead
//! car frame through the recorded poses, and keeps objects that left the
//! packet. Packets are walked newest first, so each object is placed by
//! its closest report and older, farther reports only confirm it; within
//! a packet reports match held objects one to one.
//! Stateless: a pure function of the playhead, so seeks and a
//! growing live log need no invalidation.
use super::pose::{pose_at, relative, with_poses, PoseSample, Poses};
use super::route::{route_index, Pose};
use super::signs::{is_arrow, is_marking};
use crate::log::model::{Landmark, Lists};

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

struct Seen {
    item: Landmark,
    previous: [f32; 2],
    latest: f64,
    confirmed: bool,
    fresh: bool,
}

/// Whether two reports in one car frame can be the same symbol on the road.
fn same_paint(a: &Landmark, [x, y]: [f32; 2], b: &Landmark) -> bool {
    // Called for every pair of reports: the sines wait.
    if !(is_marking(a.kind) && (a.kind == b.kind || is_arrow(a.kind) && is_arrow(b.kind))) { return false; }
    let (s, c) = f64::from(a.yaw).sin_cos();
    let (x, y) = (f64::from(x - b.x), f64::from(y - b.y));
    (c * x + s * y).abs() < PAINT[0] && (c * y - s * x).abs() < PAINT[1]
}

impl Seen {
    fn new(item: Landmark, latest: f64, fresh: bool) -> Self {
        Self { item, previous: [item.x, item.y], latest, confirmed: false, fresh }
    }

    fn distance(&self, p: &Landmark, tolerance: f64) -> Option<f64> {
        // The same roadside marker can alternate between cone and post,
        // and with its ID between any upright classes.
        // Its position can also be corrected gradually as we approach.
        // Follow those corrections backwards by at most two matching
        // radii from the newest report. Only the newest report is drawn.
        let dist = |x: f32, y: f32| f64::from((x - p.x).powi(2) + (y - p.y).powi(2)).sqrt();
        if same_paint(&self.item, self.previous, p) {
            return Some(dist(self.previous[0], self.previous[1]));
        }
        let marker = matches!(p.kind, 34 | 45) && matches!(self.item.kind, 34 | 45)
            || p.id != 0 && p.id == self.item.id && UPRIGHT.contains(&p.kind) && UPRIGHT.contains(&self.item.kind);
        if !marker && p.kind != self.item.kind {
            return None;
        }
        let mut d = dist(self.item.x, self.item.y);
        if marker && d < 2. * tolerance {
            d = d.min(dist(self.previous[0], self.previous[1]));
        }
        (d < tolerance).then_some(d)
    }
}

/// `p` reported in a frame `r` away, in the playhead car frame (the
/// same SE(2) transform that places terrain and paint).
fn project(p: &Landmark, r: &super::pose::Relative, angle: f64) -> Landmark {
    let (x, y) = (p.x as f64, p.y as f64);
    Landmark {
        x: (x * r.c - y * r.s - r.dz) as f32,
        y: (x * r.s + y * r.c - r.dx) as f32,
        yaw: (p.yaw as f64 + angle) as f32,
        ..*p
    }
}

/// Gives upright objects the class they had most of the time under their
/// ID, close reports counting more. A cone is often a post until it is 10
/// or 20 m away. A replay knows better from the start.
fn settle_classes(stream: &Lists<Landmark>, latest: usize, seen: &mut [Seen]) {
    struct Votes { seen: usize, last: f64, weight: [f64; UPRIGHT.len()] }
    let mut votes: Vec<Votes> = seen.iter().enumerate()
        .filter(|(_, s)| s.item.id != 0 && UPRIGHT.contains(&s.item.kind))
        .map(|(seen, s)| Votes { seen, last: s.latest, weight: [0.; UPRIGHT.len()] })
        .collect();
    if votes.is_empty() { return; }
    let from = stream.time(latest);
    let mut count = |packets: &mut dyn Iterator<Item = usize>| {
        for v in &mut votes { v.last = seen[v.seen].latest; }
        let mut slot = f64::NAN;
        for i in packets {
            let t = stream.time(i);
            if (t - from).abs() > VOTES { break; }
            if (t * STEP.recip()).floor() == slot { continue; }
            slot = (t * STEP.recip()).floor();
            for it in stream.items(i) {
                let Some(class) = UPRIGHT.iter().position(|&k| k == it.kind) else { continue };
                let Some(v) = votes.iter_mut().find(|v| seen[v.seen].item.id == it.id) else { continue };
                if (t - v.last).abs() > ID_GAP { continue; }
                v.last = t;
                v.weight[class] += 1. / (5. + f64::from(it.x.hypot(it.y)));
            }
        }
    };
    count(&mut (0..=latest).rev());
    count(&mut (latest + 1..stream.len()));
    for v in votes {
        let (class, weight) = v.weight.into_iter().enumerate().max_by(|a, b| a.1.total_cmp(&b.1)).unwrap();
        if weight > 0. { seen[v.seen].item.kind = UPRIGHT[class]; }
    }
}

/// The latest packet's objects of the classes `keep` accepts, plus those
/// reported in at least two sampled packets of the last [`HOLD`] seconds
/// that are no longer listed, as long as no pose gap lies in between and
/// they are less than [`BEHIND`] metres behind. The newest report of each
/// object wins (reports sharpen as the car approaches), except for the
/// class of upright objects ([`settle_classes`]). Without a pose
/// only the latest packet is returned.
pub fn held<P: Pose>(stream: &Lists<Landmark>, route: &[P], time: f64, now: Option<&PoseSample>, keep: impl Fn(u8) -> bool) -> Vec<Landmark> {
    let Some(latest) = stream.sample(time) else { return vec![] };
    let mut seen: Vec<Seen> = stream.items(latest).iter().filter(|it| keep(it.kind))
        .map(|&item| Seen::new(item, stream.time(latest), true)).collect();
    let (Some(now), Some(ni)) = (now, route_index(route, time)) else {
        return seen.into_iter().map(|s| s.item).collect();
    };
    // For a moment a packet lists paint both where it was thought to be and
    // where it is, further on.
    let latest_items: Vec<Landmark> = seen.iter().map(|s| s.item).collect();
    seen.retain(|s| !latest_items.iter().any(|o| o.x > s.item.x && same_paint(&s.item, [s.item.x, s.item.y], o)));
    // The oldest pose index a report may come from: the last gap before
    // the playhead, or where the hold window ends.
    let mut floor = ni;
    while floor > 0 && !route[floor].gap() && route[floor].time() >= time - HOLD {
        floor -= 1;
    }
    // Anchor history samples to the recording clock. Counting back from
    // each new packet would periodically skip the same old sightings and
    // make a stationary object blink even as empty packets arrive.
    let mut sampled = [f64::NEG_INFINITY; 256];
    let mut reports = Vec::new();
    let mut pairs = Vec::new();
    let mut used_report = Vec::new();
    let mut used_seen = Vec::new();
    for i in (0..latest).rev() {
        let t = stream.time(i);
        if t < time - HOLD {
            break;
        }
        let slot = (t * STEP.recip()).floor();
        let mut items = stream.items(i).iter()
            .filter(|it| sampled[it.kind as usize] != slot && keep(it.kind))
            .peekable();
        if items.peek().is_none() {
            continue;
        }
        let Some(from) = route_index(route, t).filter(|&k| k >= floor).and_then(|_| pose_at(route, t)) else { break };
        let r = relative(Some(&from), Some(now));
        // One packet lists each object once: match its reports one to one,
        // nearest pairs first, so a row of cones never folds into one.
        let angle = r.s.atan2(r.c);
        reports.clear();
        reports.extend(items.map(|it| (project(it, &r, angle), MATCH + MATCH_PER_METRE * (it.x as f64).hypot(it.y as f64))));
        pairs.clear();
        for (a, (p, tolerance)) in reports.iter().enumerate() {
            // Take the whole newest observation of each class in this
            // interval. A pole must not displace a row of cones.
            sampled[p.kind as usize] = slot;
            for (b, s) in seen.iter().enumerate() {
                if let Some(d) = s.distance(p, *tolerance) {
                    pairs.push((d, a, b));
                }
            }
        }
        pairs.sort_by(|x, y| x.0.total_cmp(&y.0));
        used_report.clear();
        used_report.resize(reports.len(), false);
        used_seen.clear();
        used_seen.resize(seen.len(), false);
        for &(_, a, b) in &pairs {
            if !used_report[a] && !used_seen[b] {
                used_report[a] = true;
                used_seen[b] = true;
                // Two consecutive packets can straddle an interval edge.
                // Preserve the minimum time between confirming sightings.
                let p = reports[a].0;
                let s = &mut seen[b];
                s.previous = [p.x, p.y];
                s.confirmed |= s.latest - t >= STEP && (s.item.kind == p.kind || is_arrow(p.kind));
            }
        }
        for (a, &(p, _)) in reports.iter().enumerate() {
            let known = |s: &Seen| same_paint(&s.item, s.previous, &p);
            if !used_report[a] && seen.len() < MAX_HELD && !seen.iter().any(known) {
                seen.push(Seen::new(p, t, false));
            }
        }
    }
    settle_classes(stream, latest, &mut seen);
    seen.into_iter().filter(|s| s.fresh || (s.confirmed && s.item.x as f64 > -BEHIND)).map(|s| s.item).collect()
}

/// [`held`] over a drive's pose track.
pub fn held_in(stream: &Lists<Landmark>, poses: Poses, time: f64, now: Option<&PoseSample>, keep: impl Fn(u8) -> bool) -> Vec<Landmark> {
    with_poses!(poses, p => held(stream, p, time, now, keep))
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

    fn at(stream: &Lists<Landmark>, route: &[PoseSample], t: f64) -> Vec<Landmark> {
        let now = pose_at(route, t);
        held(stream, route, t, now.as_ref(), |k| k == 34)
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
