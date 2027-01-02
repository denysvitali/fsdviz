//! Covered parking and road tunnels from Bev3D edges and travel speed.
//! See docs/viewer.md for scenery limits.
use super::pose::{poses_at, with_poses};
use super::route::{route_index, Pose};
use super::terrain::smoothstep;
use crate::log::model::{Landmark, Lists, Log, ObsPoint};

const SECTORS: usize = 36;
const REACH: f64 = 20.0;
const TALL: f64 = 1.0;
pub const ENCLOSED_SECTORS: u32 = 24;
/// Seconds of weaker packets tolerated inside a span.
const BRIDGE: f64 = 4.0;
/// Seconds without any edge packet end a span.
const BREAK_GAP: f64 = 3.0;
const MIN_DURATION: f64 = 8.0;
/// Metres; rejects parking in a bay between cars.
const MIN_TRAVEL: f64 = 40.0;
const FADE: f64 = 3.0;
const RAMP_WINDOW: f64 = 12.0;
const CLIMB_TIME: f64 = 5.5;
/// Metres ahead of the car. A garage's own lights, at its barriers, are
/// within `REACH`. One twice as far off stands on a street in full view.
const OUTLOOK: f32 = 2.0 * REACH as f32;

/// One edge packet's enclosure.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Sample {
    /// Sectors with a tall return within reach.
    pub enclosed: u32,
    /// Returns above 1.9 m (a rising ramp ahead).
    pub climb: u32,
    pub points: u32,
    pub walls: bool,
    pub dense: bool,
    /// The car sees out, see [`outlook`].
    pub outlook: bool,
}

pub fn enclosure(points: &[ObsPoint]) -> Sample {
    let mut near = [false; SECTORS];
    let mut climb = 0;
    let (mut low, mut mid, mut high) = (0, 0, 0);
    for p in points {
        let (x, y, z) = (p.x as f64, p.y as f64, p.z as f64);
        if x.abs() <= 17.0 {
            if z >= 1.5 {
                high += 1;
            } else if z >= 1.0 {
                mid += 1;
            } else if z >= 0.5 {
                low += 1;
            }
        }
        if z > 1.9 {
            climb += 1;
        }
        if z < TALL || x * x + y * y > REACH * REACH {
            continue;
        }
        let k = ((y.atan2(x) + std::f64::consts::PI) / (2.0 * std::f64::consts::PI) * SECTORS as f64).floor() as usize;
        near[k % SECTORS] = true;
    }
    Sample {
        enclosed: near.iter().filter(|&&n| n).count() as u32,
        climb,
        points: points.len() as u32,
        walls: high >= 80.max(mid).max(low),
        dense: mid + high >= 300,
        outlook: false,
    }
}

/// Whether the car has a traffic light in view far ahead, now and half a
/// second ago. The walls of an open ramp return as much as those of a covered
/// aisle. Going up, the lights lie below the car's own plane, so `signals`
/// leaves them out.
fn outlook(log: &Log, time: f64) -> bool {
    let far = |l: &Landmark| l.direction().is_some() && l.x > OUTLOOK;
    [time, time - 0.5].iter().all(|&t| log.landmarks.sample(t).is_some_and(|i| log.landmarks.items(i).iter().any(far)))
}

/// The enclosure at edge packet `i`.
fn sample(log: &Log, i: usize) -> Sample {
    Sample { outlook: outlook(log, log.edges.time(i)), ..enclosure(log.edges.items(i)) }
}

/// A covered stretch with its entry and exit fades in seconds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Span {
    pub start: f64,
    pub end: f64,
    pub fade_in: f64,
    pub fade_out: f64,
    pub tunnel: bool,
}

fn travelled<P: Pose>(route: &[P], a: f64, b: f64) -> f64 {
    let i = route_index(route, a).unwrap_or(0);
    match route_index(route, b) {
        Some(j) => route[j].meters() - route[i].meters(),
        None => 0.0,
    }
}

/// Hysteresis: a span opens on an enclosed packet and survives weaker
/// packets for up to 4 s. Short or stationary spans are dropped.
/// `samples` yields each edge packet's time and enclosure.
pub fn covered_spans<P: Pose>(samples: impl Iterator<Item = (f64, Sample)>, route: &[P]) -> Vec<Span> {
    let mut spans = vec![];
    #[derive(Default)]
    struct Run {
        start: f64,
        last: f64,
        ramp: Option<f64>,
        tunnel: bool,
        strong: usize,
        packets: usize,
    }
    let mut close = |run: &mut Run| {
        let r = std::mem::take(run);
        let mut end = r.last + 0.5;
        let duration = if r.tunnel { 10.0 } else { MIN_DURATION };
        if r.packets == 0 || r.strong * 2 < r.packets || end - r.start < duration || travelled(route, r.start, end) < MIN_TRAVEL {
            return;
        }
        let fade = if r.tunnel { 1.0 } else { FADE };
        let mut out = fade;
        if let Some(ramp) = r.ramp.filter(|&t| !r.tunnel && end - t <= RAMP_WINDOW) {
            end = end.min(ramp + CLIMB_TIME);
            out = out.max(end - ramp);
        }
        spans.push(Span { start: r.start, end, tunnel: r.tunnel, fade_in: if r.start == 0.0 { 0.0 } else { fade }, fade_out: out.min((end - r.start) / 2.0) });
    };
    let mut run = Run::default();
    let mut previous = f64::NEG_INFINITY;
    for (time, s) in samples {
        let first = !previous.is_finite() && time < BREAK_GAP;
        if time - previous > BREAK_GAP || time - run.last > BRIDGE {
            close(&mut run);
        }
        previous = time;
        let fast = travelled(route, time - 1.0, time) >= 10.0;
        // A road tunnel can have lights, and its end in view from afar.
        if s.outlook && !fast {
            close(&mut run);
            continue;
        }
        let enclosed = if fast { s.walls && s.enclosed >= 13 } else { s.enclosed >= ENCLOSED_SECTORS };
        if enclosed {
            if run.tunnel != fast {
                close(&mut run);
            }
            if run.packets == 0 {
                run.start = if first { 0.0 } else { time };
                run.tunnel = fast;
            }
            run.packets += 1;
            run.strong += usize::from(if fast { s.enclosed >= ENCLOSED_SECTORS } else { s.dense || s.enclosed >= 30 });
            run.last = time;
        }
        if run.packets > 0 && s.climb >= 100 && s.climb as f64 >= 0.1 * s.points as f64 {
            run.ramp = Some(time);
        }
    }
    close(&mut run);
    spans
}

/// 0 outdoors, 1 under the slab, smooth across entry and exit ramps.
pub fn indoor_at(spans: &[Span], time: f64) -> f64 {
    for s in spans {
        if time < s.start || time > s.end {
            continue;
        }
        let enter = if s.fade_in != 0.0 { smoothstep((time - s.start) / s.fade_in, 0.0, 1.0) } else { 1.0 };
        let leave = if s.fade_out != 0.0 { smoothstep((s.end - time) / s.fade_out, 0.0, 1.0) } else { 1.0 };
        return enter.min(leave);
    }
    0.0
}

/// Covered spans of a growing log, recomputed only when the edge stream or
/// the pose track grew. Keeps one [`Sample`] per edge packet.
#[derive(Clone, Debug, Default)]
pub struct Indoor {
    samples: Vec<Sample>,
    route: usize,
    through: f64,
    spans: Vec<Span>,
}

impl Indoor {
    pub fn update(&mut self, log: &Log) -> &[Span] {
        self.update_at(log, f64::INFINITY)
    }

    pub fn update_at(&mut self, log: &Log, time: f64) -> &[Span] {
        let poses = poses_at(&log.poses, &log.route, time);
        let route = with_poses!(poses, r => r.len());
        let edges: &Lists<ObsPoint> = &log.edges;
        let count = edges.index_at(time).map_or(0, |i| i + 1);
        if count < self.samples.len() {
            self.samples.clear();
        }
        if count == self.samples.len() && route == self.route && time == self.through {
            return &self.spans;
        }
        for i in self.samples.len()..count {
            self.samples.push(sample(log, i));
        }
        self.route = route;
        self.through = time;
        let times = (0..count).map(|i| (edges.time(i), self.samples[i]));
        self.spans = with_poses!(poses, r => covered_spans(times, r));
        // A detector holds its last observation for half a second. Don't
        // query tunnel edges in that unobserved interval or fade an open exit.
        if let Some(span) = self.spans.last_mut().filter(|s| s.end >= time) {
            span.end = time;
            span.fade_out = 0.0;
        }
        &self.spans
    }

    pub fn spans(&self) -> &[Span] {
        &self.spans
    }
}

/// A covered parking aisle can run directly under a street. Suppress the
/// surface map only on sustained, almost all-round, dense returns at low
/// speed. An open bay or a pair of tunnel walls is not enough evidence.
/// A far [`outlook`] overrules them: an open ramp has walls all round too.
/// Unlike covered_spans this decision is causal, including at the exit.
#[derive(Clone, Copy, Default)]
struct Aisle {
    since: Option<f64>,
    last: Option<f64>,
    /// When it last had an [`outlook`].
    out: Option<f64>,
    inside: bool,
    /// Inside, or still between the walls of the ramp out of it.
    walled: bool,
}

impl Aisle {
    fn observe(&mut self, time: f64, sample: Sample, kmh: Option<f32>) {
        // The overlap of two live windows may contain the same scan.
        if self.last.is_some_and(|last| time <= last) { return; }
        if self.last.is_some_and(|last| time - last > BREAK_GAP) {
            *self = Self::default();
        }
        self.last = Some(time);
        if sample.outlook { self.out = Some(time); }
        // A lorry can hide the light for a moment.
        let open = self.out.is_some_and(|out| time - out <= BRIDGE);
        let speed = kmh.map(f32::abs);
        let enclosed = speed.is_some_and(|v| v < 30.) && sample.enclosed >= ENCLOSED_SECTORS;
        if open || !enclosed {
            self.inside = false;
            self.since = None;
        } else if !self.inside {
            if sample.dense && sample.enclosed >= SECTORS as u32 - 2 {
                let start = *self.since.get_or_insert(time);
                self.inside = time - start >= 2. && speed.is_some_and(|v| v >= 1.);
            } else {
                self.since = None;
            }
        }
        self.walled = enclosed && (self.inside || self.walled);
    }
}

/// One decision per edge packet. Only the running state crosses a live
/// rollover. Seeking a replay reads the decision at or before the playhead.
#[derive(Default)]
pub struct Garage {
    state: Aisle,
    /// Whether the car was inside, and whether still walled in.
    decisions: Vec<[bool; 2]>,
    /// The last scan walled in before these.
    before: Option<f64>,
}

impl Garage {
    pub fn at(&mut self, log: &Log, time: f64) -> bool {
        let edges = &log.edges;
        let Some(end) = edges.index_at(time) else { return false };
        for i in self.decisions.len()..=end {
            let t = edges.time(i);
            self.state.observe(t, sample(log, i), log.speed.sample(t).copied());
            self.decisions.push([self.state.inside, self.state.walled]);
        }
        self.decisions[end][0] && time - edges.time(end) <= BREAK_GAP
    }

    /// When we left the last garage and the walls of its ramp, where GPS is
    /// no better. None inside one.
    pub fn left(&mut self, log: &Log, time: f64) -> Option<f64> {
        if self.at(log, time) { return None; }
        let end = log.edges.index_at(time).map_or(0, |i| i + 1);
        self.decisions[..end].iter().rposition(|d| d[1]).map(|i| log.edges.time(i)).or(self.before)
    }

    pub fn inherit(&mut self, old: &mut Self, log: &Log) {
        old.at(log, log.duration);
        self.state = old.state;
        self.before = old.decisions.iter().rposition(|d| d[1]).map(|i| log.edges.time(i)).or(old.before);
        self.decisions.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::pose::{test_pose, PoseSample};

    /// A ring of tall returns over the 36 sectors, `open` of them left empty.
    fn ring(open: usize, radius: f32, height: f32, climb: usize) -> Vec<ObsPoint> {
        let mut points = vec![];
        for k in open..36 {
            let a = (k as f32 + 0.5) / 36.0 * 2.0 * std::f32::consts::PI - std::f32::consts::PI;
            points.push(ObsPoint { x: radius * a.cos(), y: radius * a.sin(), z: height, color: 0 });
        }
        for i in 0..climb {
            points.push(ObsPoint { x: 8.0 + i as f32 * 0.01, y: 0.0, z: 2.4, color: 0 });
        }
        points
    }

    fn walls(open: usize) -> Vec<ObsPoint> {
        ring(open, 6.0, 1.5, 0)
    }

    /// Straight drive at `speed` m/s, one pose per 0.1 s.
    fn drive(seconds: usize, speed: f64) -> Vec<PoseSample> {
        (0..=seconds * 10)
            .map(|i| {
                let t = i as f64 / 10.0;
                test_pose(t, t * speed, 0.0, 0.0, i == 0)
            })
            .collect()
    }

    fn edges(from: f64, to: f64, value: impl Fn(f64) -> Vec<ObsPoint>) -> Vec<(f64, Sample)> {
        let mut out = vec![];
        let mut t = from;
        while t <= to {
            out.push((t, enclosure(&value(t))));
            t += 1.2;
        }
        out
    }

    fn aisle_scan(log: &mut Log, time: f64, open: usize, speed: f32) {
        log.speed.push(time, speed);
        for p in walls(open).repeat(12) { log.edges.stage(p).unwrap(); }
        log.edges.commit(time, ());
        log.duration = time;
    }

    #[test]
    fn parking_aisle_survives_rollover_without_seeing_the_exit_early() {
        let mut log = Log::default();
        for t in [0., 1.2, 2.4] { aisle_scan(&mut log, t, 1, 8.); }
        let mut garage = Garage::default();
        assert!(!garage.at(&log, 1.5));
        let mut next = Garage::default();
        next.inherit(&mut garage, &log);
        assert!(garage.at(&log, 2.5));
        assert!(!garage.at(&log, 1.5));
        let mut overlap = Log::default();
        aisle_scan(&mut overlap, 2.4, 1, 8.);
        aisle_scan(&mut overlap, 3.6, 9, 0.);
        aisle_scan(&mut overlap, 4.8, 20, 10.);
        assert!(next.at(&overlap, 4.7));
        assert!(!next.at(&overlap, 4.8));
        assert!(next.at(&overlap, 3.7));
        assert!(!garage.at(&log, 6.));

        let mut roadside = crate::analysis::barriers::memory::Memory::default();
        assert!(!roadside.in_garage(&log, 1.5));
        roadside.finish_window(&log);
        assert!(!roadside.in_garage(&overlap, 4.8));
        assert!(roadside.in_garage(&overlap, 3.7));
    }

    #[test]
    fn the_exit_is_remembered_across_rollovers() {
        let (mut log, mut garage) = (Log::default(), Garage::default());
        for t in [0., 1.2, 2.4, 3.6] { aisle_scan(&mut log, t, 1, 8.); }
        assert_eq!(garage.left(&log, 1.5), None, "not in one yet");
        assert_eq!(garage.left(&log, 3.7), None, "still inside");
        let mut overlap = Log::default();
        aisle_scan(&mut overlap, 3.6, 1, 8.);
        for t in [4.8, 6.] { aisle_scan(&mut overlap, t, 20, 10.); }
        let mut next = Garage::default();
        next.inherit(&mut garage, &log);
        assert_eq!(next.left(&overlap, 6.), Some(3.6));
        let mut later = Log::default();
        aisle_scan(&mut later, 7.2, 20, 10.);
        let mut last = Garage::default();
        last.inherit(&mut next, &overlap);
        assert_eq!(last.left(&later, 7.3), Some(3.6));
    }

    #[test]
    fn a_street_light_far_ahead_opens_a_walled_ramp_but_one_at_a_barrier_does_not() {
        let light = |x| Landmark { dimensions: [1., 0.4, 1.], x, y: 5., height: -2., yaw: 0., value: 0, id: 0, kind: 25 };
        // Inside for good, and from 15 s on with a light `x` metres ahead.
        // It is out of sight from `hidden` on.
        let drive_in = |x, hidden: f64| {
            let mut log = Log::default();
            for p in drive(40, 3.) { crate::analysis::route::add_pose(&mut log.poses, p.time, 1, p.east as f32, 0., 0.); }
            for k in 0..=80 {
                let t = f64::from(k) * 0.5;
                if t >= 15. && t < hidden { log.landmarks.stage(light(x)).unwrap(); }
                log.landmarks.commit(t, ());
                if k % 2 == 0 { aisle_scan(&mut log, t, 0, 11.); }
            }
            log
        };
        let inside = |log: &Log, times: [f64; 4]| { let mut g = Garage::default(); times.map(|t| g.at(log, t)) };
        let street = drive_in(80., 99.);
        // One report alone doesn't count.
        assert_eq!(inside(&street, [14.5, 15.5, 16., 40.]), [true, true, false, false]);
        assert_eq!(Garage::default().left(&street, 30.5), Some(30.), "still between its walls");
        let mut indoor = Indoor::default();
        let spans = indoor.update(&street);
        assert!(spans.len() == 1 && spans[0].end < 16.);
        assert_eq!(indoor_at(indoor.update_at(&street, 30.), 30.), 0.);
        assert_eq!(inside(&drive_in(10., 99.), [14.5, 15.5, 16., 40.]), [true; 4]);
        // A lorry in front of it, then another storey.
        assert_eq!(inside(&drive_in(80., 20.), [19., 21., 23.5, 40.]), [false, false, false, true]);
    }

    #[test]
    fn open_parking_standing_still_and_fast_roads_keep_their_map() {
        for (open, speed) in [(5, 8.), (0, 0.), (0, 55.)] {
            let mut log = Log::default();
            for t in [0., 1., 2., 3.] { aisle_scan(&mut log, t, open, speed); }
            assert!(!Garage::default().at(&log, 3.));
        }
    }

    #[test]
    fn counts_sectors_with_tall_returns_within_reach() {
        assert_eq!(enclosure(&walls(0)).enclosed, 36);
        assert_eq!(enclosure(&walls(12)).enclosed, 24);
        assert_eq!(enclosure(&ring(0, 25.0, 1.5, 0)).enclosed, 0);
        // Curbs are not walls.
        assert_eq!(enclosure(&ring(0, 6.0, 0.2, 0)).enclosed, 0);
        assert_eq!(enclosure(&ring(0, 6.0, 1.5, 150)).climb, 150);
    }

    #[test]
    fn starts_at_zero_when_the_recording_begins_inside_and_fades_over_the_exit_ramp() {
        let ramp = |t: f64| t > 42.0 && t < 43.5;
        let log = edges(1.0, 60.0, |t| {
            if t < 50.0 {
                ring(if ramp(t) { 2 } else { 4 }, 6.0, 1.5, if ramp(t) { 300 } else { 0 })
            } else {
                walls(20)
            }
        });
        let spans = covered_spans(log.into_iter(), &drive(60, 4.0));
        assert_eq!(spans.len(), 1);
        let span = spans[0];
        assert_eq!((span.start, span.fade_in), (0.0, 0.0));
        // Ramp seen at 43 s; the walls beside it are ignored after the climb.
        assert!((span.end - 48.5).abs() < 1e-5);
        assert_eq!(indoor_at(&spans, 20.0), 1.0);
        let mid = indoor_at(&spans, 45.0);
        assert!(mid > 0.3 && mid < 1.0);
        assert_eq!(indoor_at(&spans, 49.0), 0.0);
    }

    #[test]
    fn bridges_a_few_weaker_packets_but_not_an_open_street() {
        let log = edges(1.0, 80.0, |t| if t > 10.0 && t < 30.0 { walls(if t > 18.0 && t < 21.0 { 16 } else { 2 }) } else { walls(24) });
        let spans = covered_spans(log.into_iter(), &drive(80, 4.0));
        assert_eq!(spans.len(), 1);
        assert!(spans[0].start > 10.0 && spans[0].fade_in == 3.0 && spans[0].end < 31.0);
    }

    #[test]
    fn rejects_a_bay_between_parked_cars_and_slow_short_enclosures() {
        // Enclosed for 30 s, but the car only creeps 6 m (parking in a lot).
        assert!(covered_spans(edges(1.0, 30.0, |_| walls(2)).into_iter(), &drive(30, 0.2)).is_empty());
        // Enclosed for 5 s at the end of a drive.
        let late = edges(1.0, 30.0, |t| if t > 25.0 { walls(2) } else { walls(20) });
        assert!(covered_spans(late.into_iter(), &drive(30, 4.0)).is_empty());
    }

    #[test]
    fn ends_a_span_at_a_gap_in_the_edge_stream() {
        let mut log = edges(1.0, 20.0, |_| walls(2));
        log.extend(edges(30.0, 50.0, |_| walls(2)));
        let spans = covered_spans(log.into_iter(), &drive(50, 4.0));
        assert_eq!(spans.iter().map(|s| (s.start, s.fade_in)).collect::<Vec<_>>(), vec![(0.0, 0.0), (30.0, 3.0)]);
    }

    #[test]
    fn distinguishes_tunnel_walls_from_streets_and_barriers() {
        let packet = |open, h| ring(open, 6.0, h, 0).repeat(6);
        let road = edges(1.0, 35.0, |t| packet(if t > 12.0 && t < 19.0 { 20 } else { 6 }, 1.6));
        let spans = covered_spans(road.into_iter(), &drive(35, 21.0));
        assert_eq!(spans.len(), 1);
        assert!(spans[0].tunnel);
        for (open, h, speed) in [(6, 1.1, 21.0), (20, 1.6, 21.0), (9, 1.6, 4.0)] {
            assert!(covered_spans(edges(1.0, 35.0, |_| packet(open, h)).into_iter(), &drive(35, speed)).is_empty());
        }
    }

    #[test]
    fn caches_spans_per_stream_length() {
        use crate::analysis::route::add_pose;
        let mut log = Log::default();
        for p in drive(20, 4.0) {
            add_pose(&mut log.poses, p.time, 1, p.east as f32, 0.0, 0.0);
        }
        let push = |log: &mut Log, t: f64, open: usize| {
            for p in walls(open) {
                log.edges.stage(p).unwrap();
            }
            log.edges.commit(t, ());
        };
        let mut t = 1.0;
        while t <= 20.0 {
            push(&mut log, t, 2);
            t += 1.2;
        }
        let mut indoor = Indoor::default();
        let a = indoor.update(&log).to_vec();
        assert_eq!(a.len(), 1);
        assert_eq!(indoor.update(&log), &a[..]);
        push(&mut log, 21.0, 30);
        let n = indoor.samples.len();
        indoor.update(&log);
        assert_eq!(indoor.samples.len(), n + 1);
        assert!(indoor.update_at(&log, 2.0).is_empty());
        let active = indoor.update_at(&log, 19.1).last().unwrap();
        assert_eq!((active.end, active.fade_out), (19.1, 0.0));
        assert_eq!(indoor.update(&log), &a[..]);
    }
}
