//! The road of a recording, laid once: the driven path is cut into bands,
//! and the paint, crossings and pavement of each come from the scans taken
//! there, or from the lanes reported there in recordings without scans. A
//! point on the ground belongs to one band, so what is drawn there never
//! depends on the playhead. Live has no such future and keeps drawing its
//! newest scan.
pub mod course;
mod court;
mod hatch;
mod kerb;
mod lined;
pub mod streets;
pub mod trunks;
mod walks;
mod zebras;

use self::court::{Beside, Court};
use self::kerb::Widths;
use self::lined::Lined;
use self::streets::Streets;
use self::walks::Walks;
pub use self::zebras::Map;
use self::zebras::{agree, rivals, Seen, Zebras, SAME};
use super::lane_road;
use crate::analysis::crossings::{framed, upright, Crossings, Stripe, Zebra};
use crate::analysis::lane_fit::{lines, moved, turned, Curve, Look, Node};
use crate::analysis::lane_history::{Fitted, LaneHistory};
use crate::analysis::lane_strokes::{paint, Setting};
use crate::analysis::line_class::ShortDashes;
use crate::analysis::markings::{line_style, Line, Stroke, Style};
use crate::analysis::pose::{drive_poses, relative, with_poses, PoseSample};
use crate::analysis::road_paint::PaintRules;
use crate::analysis::route::{Pose, Timed};
use crate::analysis::signs::BICYCLE;
use crate::analysis::terrain::{smoothstep, unpack_channel, Key, ScanChannel, Timeline, COL, COUNT, HEIGHT, ROW, SCALE, WIDTH};
use crate::analysis::world::{Kind, Section, World, DRIVEN_HALF_WIDTH};
use crate::log::model::Log;
use crate::scenery::snap::Nudge;
#[cfg(test)]
use crate::render::layers::street_map::walks::Side;
use std::rc::Rc;

/// Metres of path per band. Its scan is taken halfway, so every line is
/// drawn as the car saw it from a few metres away.
const BAND: f64 = 12.0;
/// Lanes are judged this far past the middle of the band: by then every
/// station in it has been seen from both sides.
const HINDSIGHT: f64 = 14.0;
/// Bands laid ahead of the car: all the road up to the haze, and what gives
/// the last of it its shape and its sidewalks. Behind it a seek lays what the camera can see.
const AHEAD: i64 = course::DRAWN + walks::SAY + 1;
const _: () = assert!(walks::SAY >= course::SHAPED);
const BEHIND: i64 = 27;
/// From this band ahead the road may still follow a map that moved.
const SETTLED: i64 = 9;
/// Those with paint, and more than there can be at once.
const PAINTED: std::ops::RangeInclusive<i64> = -BEHIND..=course::DRAWN;
pub const ROOMS: usize = 64;
/// Without these a frame would show a hole next to the car.
const NEAR: std::ops::RangeInclusive<i64> = -2..=4;
/// Two bands meet halfway between their fits, eased in over this far.
const EASE: f64 = 5.0;
/// A cycle lane is one for this far before and after its dashes were seen,
/// judged by a packet every few metres.
const KNOWN: f64 = 80.0;
const EVERY: f64 = 2.0;
/// Fits of one line this close are the same line.
const PAIR: f64 = 0.45;
/// From here on the match of single nodes fades out.
const STEADY: f64 = 0.25;
/// Two lines are rarely this close.
const NEXT: f64 = 0.9;
/// Path considered around a band: which of two passes along a street is
/// nearer. One further away in the drive only adds to the road.
const WINDOW: f64 = 200.0;
/// Fitting per piece of work in samples, about 0.7 ms on a desktop core.
/// Everything else done for a band is a piece as well, about a dozen in all.
const PIECE: usize = 2600;
/// A frame does one piece, and another for every few bands that are missing:
/// after a seek, and at speed.
const BACKLOG: usize = 3;
const MOST: usize = 6;

/// The driven path near a band, in the pose plane, with metres driven.
struct Track {
    points: Vec<([f64; 2], f64)>,
    /// A circle around every [`Self::RUN`] pieces.
    circles: Vec<([f64; 2], f64)>,
}

/// A point against the path: metres off it and driven, its side, and the
/// direction of the path there.
#[derive(Clone, Copy)]
struct Place {
    off: f64,
    at: f64,
    right: bool,
    along: [f64; 2],
}

impl Place {
    /// The direction of the path, one metre long.
    fn unit(&self) -> [f64; 2] {
        let long = self.along[0].hypot(self.along[1]).max(1e-9);
        self.along.map(|v| v / long)
    }
}

impl Track {
    const RUN: usize = 12;
    /// Metres by which a later pass has to be nearer.
    const CLEARLY: f64 = 1.0;

    /// What `run` drove from `reach` before `middle` until as far after it.
    fn around<P: Pose>(run: &[P], middle: f64, reach: f64) -> Self {
        let near = |m: f64| run.partition_point(|p| p.meters() < m);
        let mut points: Vec<([f64; 2], f64)> = vec![];
        for p in &run[near(middle - reach)..near(middle + reach)] {
            // The same points for every window: bands agree on whose ground is whose.
            if points.last().is_none_or(|l| (p.meters() / 1.5).floor() > (l.1 / 1.5).floor()) {
                points.push(([p.east(), p.north()], p.meters()));
            }
        }
        Self::new(points)
    }

    fn new(points: Vec<([f64; 2], f64)>) -> Self {
        let circles = (0..points.len().saturating_sub(1)).step_by(Self::RUN).map(|i| {
            let run = &points[i..=(i + Self::RUN).min(points.len() - 1)];
            let middle = run[run.len() / 2].0;
            (middle, run.iter().map(|(p, _)| (p[0] - middle[0]).hypot(p[1] - middle[1])).fold(0.0, f64::max))
        }).collect();
        Self { points, circles }
    }

    /// Metres driven at the point of the path nearest to `p`.
    fn station(&self, p: [f64; 2]) -> f64 {
        self.locate(p).at
    }

    /// Where the path is after `at` metres, and its direction there.
    fn place(&self, at: f64) -> ([f64; 2], [f64; 2]) {
        const EITHER: f64 = 2.0;
        // Parked for the whole stretch.
        if self.points.len() < 2 { return (self.points.first().map_or([0.; 2], |p| p.0), [1., 0.]); }
        let point = |at: f64| {
            let k = self.points.partition_point(|p| p.1 <= at).clamp(1, self.points.len() - 1);
            let ((a, from), (b, to)) = (self.points[k - 1], self.points[k]);
            let t = (at - from) / (to - from).max(1e-9);
            [0, 1].map(|i| a[i] + (b[i] - a[i]) * t)
        };
        let (a, b) = (point(at - EITHER), point(at + EITHER));
        let along = [b[0] - a[0], b[1] - a[1]];
        (point(at), Place { off: 0., at, right: false, along }.unit())
    }

    /// The point of the path nearest to `p`. Of two passes the first wins
    /// unless the other is clearly closer.
    fn locate(&self, p: [f64; 2]) -> Place {
        self.search(p, || 0..self.circles.len())
    }

    /// The circles that can hold the nearest point to any place within
    /// `reach` of `middle`, as long as the path comes that close to it.
    fn near(&self, middle: [f64; 2], reach: f64) -> Vec<usize> {
        (0..self.circles.len()).filter(|&i| {
            let (c, r) = self.circles[i];
            (c[0] - middle[0]).hypot(c[1] - middle[1]) < r + 2. * reach + Self::CLEARLY
        }).collect()
    }

    /// [`Self::locate`] among the circles from [`Self::near`].
    fn locate_in(&self, near: &[usize], p: [f64; 2]) -> Place {
        self.search(p, || near.iter().copied())
    }

    fn search<I: Iterator<Item = usize>>(&self, p: [f64; 2], among: impl Fn() -> I) -> Place {
        // A centre is itself on the path, giving an upper bound on
        // the nearest distance. Work in squared metres until we need
        // the margin. Coordinates here are local and bounded.
        let away = |c: &([f64; 2], f64)| (p[0] - c.0[0]).powi(2) + (p[1] - c.0[1]).powi(2);
        let near = among().map(|i| away(&self.circles[i])).fold(f64::INFINITY, f64::min).sqrt() + Self::CLEARLY;
        let mut best = Place { off: f64::INFINITY, at: self.points.first().map_or(0.0, |s| s.1), right: false, along: [1.0, 0.0] };
        for i in among().filter(|&i| away(&self.circles[i]) <= (near + self.circles[i].1).powi(2)) {
            let from = i * Self::RUN;
            for w in self.points[from..=(from + Self::RUN).min(self.points.len() - 1)].windows(2) {
                let ((a, from), (b, to)) = (w[0], w[1]);
                let (d, q) = ([b[0] - a[0], b[1] - a[1]], [p[0] - a[0], p[1] - a[1]]);
                let t = ((q[0] * d[0] + q[1] * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-9)).clamp(0.0, 1.0);
                let (off, at) = (((q[0] - t * d[0]).powi(2) + (q[1] - t * d[1]).powi(2)).sqrt(), from + (to - from) * t);
                if off < best.off - if at - best.at > 40.0 { Self::CLEARLY } else { 0.0 } {
                    best = Place { off, at, right: d[0] * q[1] - d[1] * q[0] < 0.0, along: d };
                }
            }
        }
        best
    }
}

/// Scene metres about `at` in the pose plane.
fn to_plane(at: &PoseSample, [x, z]: [f64; 2]) -> [f64; 2] {
    let (s, c) = at.heading.sin_cos();
    [at.east - z * c + x * s, at.north - z * s - x * c]
}

fn to_scene(at: &PoseSample, [e, n]: [f64; 2]) -> [f64; 2] {
    let (s, c) = at.heading.sin_cos();
    let (e, n) = (e - at.east, n - at.north);
    [e * s - n * c, -e * c - n * s]
}

/// The texel of a scan at a point of its scene.
fn texel([x, z]: [f64; 2]) -> Option<usize> {
    let (u, v) = ((COL + x * SCALE).round(), (ROW + z * SCALE).round());
    ((0.0..WIDTH as f64).contains(&u) && (0.0..HEIGHT as f64).contains(&v)).then(|| v as usize * WIDTH + u as usize)
}

/// A whole scan can be displaced by more than PAIR. Up to a lane marking's
/// usual distance from another, two lines that are each other's nearest are
/// one. Beyond, only relax the limit for an isolated solid with the same
/// parallel counterpart on both sides of the seam. A branch, double line or
/// end fails this test.
fn parallel(own: &Fitted, other: &Fitted, r: &crate::analysis::pose::Relative, n: &Node) -> Option<f64> {
    if n.alpha < 0.5 { return None; }
    let dir = turned(r, n.dir);
    let beside = |p: [f64; 2], d: f64| [p[0] + d * n.dir[1], p[1] - d * n.dir[0]];
    if let Some(d) = other.nearest(moved(r, n.p), dir, NEXT) {
        return own.nearest(beside(n.p, d), n.dir, NEXT + 0.2).filter(|back| (d + back).abs() < 0.15).map(|_| d);
    }
    if n.look.style.dash != 0. { return None; }
    let offset = |along: f64| {
        let p = [n.p[0] + along * n.dir[0], n.p[1] + along * n.dir[1]];
        let d = other.solid(moved(r, p), dir, n.look)?;
        let back = own.solid(beside(p, d), n.dir, n.look)?;
        ((d + back).abs() < 0.15).then_some(d)
    };
    let d = offset(0.)?;
    ((offset(-2.)? - d).abs() < 0.3 && (offset(2.)? - d).abs() < 0.3).then_some(d)
}

/// The car can report one line twice, once in dashes. Where two lie on the
/// same ink, only the longer stays. The two of a double line are further apart.
fn thin(curves: &mut [Curve]) {
    const INK: f64 = 0.12;
    let len = |c: &Curve| c.iter().filter(|n| n.alpha >= 0.5).count();
    let on = |n: &Node, main: &Curve| main.windows(2).any(|w| {
        let ([x, z], [dx, dz]) = ([n.p[0] - w[0].p[0], n.p[1] - w[0].p[1]], [w[1].p[0] - w[0].p[0], w[1].p[1] - w[0].p[1]]);
        // Every node meets every other line: squares spare the roots.
        let long2 = dx * dx + dz * dz;
        w.iter().all(|m| m.alpha >= 0.5) && (0. ..=long2).contains(&(x * dx + z * dz)) && long2 > 0.
            && (x * dz - z * dx).powi(2) < INK * INK * long2 && (n.dir[0] * dx + n.dir[1] * dz).powi(2) > 0.95 * 0.95 * long2
    });
    let mut order: Vec<_> = (0..curves.len()).collect();
    order.sort_by_key(|&i| std::cmp::Reverse(len(&curves[i])));
    for (k, &i) in order.iter().enumerate() {
        let hidden: Vec<_> = curves[i].iter().map(|n| order[..k].iter().any(|&j| on(n, &curves[j]))).collect();
        for (n, _) in curves[i].iter_mut().zip(hidden).filter(|(_, h)| *h) { n.alpha = 0.; }
    }
}

/// The part of a curve on this band's ground. A solid line ends right at the
/// seam: running on beside the next band's would show as a barb.
fn cut(curve: &Curve, stations: &[f64], seams: [f64; 2], ours: impl Fn(f64) -> bool) -> Curve {
    // Enough for no gap to shine through.
    const LAP: f64 = 0.05;
    let mut out = Vec::with_capacity(curve.len() + 4);
    for (i, n) in curve.iter().enumerate() {
        let mine = ours(stations[i]);
        out.push(Node { alpha: if mine { n.alpha } else { 0. }, ..*n });
        let Some(next) = curve.get(i + 1).filter(|m| m.look == n.look && n.look.style.dash == 0. && ours(stations[i + 1]) != mine) else { continue };
        let (from, to) = (stations[i], stations[i + 1]);
        let Some(seam) = seams.into_iter().find(|s| (from.min(to)..=from.max(to)).contains(s)) else { continue };
        let t = ((seam - from) / (to - from) + if mine { LAP } else { -LAP }).clamp(0., 1.);
        let end = Node { p: [0, 1].map(|k| n.p[k] + (next.p[k] - n.p[k]) * t), alpha: n.alpha + (next.alpha - n.alpha) * t, ..*n };
        let gone = Node { alpha: 0., ..end };
        out.extend(if mine { [end, gone] } else { [gone, end] });
    }
    out
}

/// A displaced fit can leave a short tail beside a through line. Only
/// drop it when it stays alongside that line for most of the band and
/// neither adjacent fit confirms two distinct stripes there.
fn spur(curve: &Curve, through: &[&Curve], neighbours: [(&Fitted, &crate::analysis::pose::Relative); 2]) -> bool {
    let visible = || curve.iter().filter(|n| n.alpha >= 0.5);
    let len = visible().count();
    if !(3..=9).contains(&len) || visible().any(|n| n.look.style.dash != 0. || n.dir[1].abs() < 0.9) {
        return false;
    }
    through.iter().any(|main| {
        let mut matched = 0;
        let mut confirmed = 0;
        for n in visible() {
            let Some(m) = main.iter().find(|m| {
                let [x, z] = [m.p[0] - n.p[0], m.p[1] - n.p[1]];
                m.alpha >= 0.5 && m.look == n.look
                    && (m.dir[0] * n.dir[0] + m.dir[1] * n.dir[1]).abs() > 0.98
                    && (x * n.dir[0] + z * n.dir[1]).abs() < 0.6
            }) else { continue };
            let gap = ((n.p[0] - m.p[0]) * n.dir[1] - (n.p[1] - m.p[1]) * n.dir[0]).abs();
            if !(PAIR..1.45).contains(&gap) { return false; }
            matched += 1;
            let reach = (0.45 * gap).min(0.32);
            if neighbours.iter().any(|(fit, r)| {
                [n, m].iter().all(|q| fit.at(moved(r, q.p), turned(r, q.dir), reach)
                    .is_some_and(|(_, alpha)| alpha >= 0.5))
            }) {
                confirmed += 1;
            }
        }
        // Fades at a band boundary can shorten either line by two samples.
        matched * 4 >= len * 3 && confirmed * 2 < matched
    })
}

/// One crossing as a band sees it.
struct Crossing {
    bars: Vec<Stripe>,
    /// Lines were traced along both its ends.
    framed: bool,
}

struct Band {
    index: i64,
    /// Never reused, so the course knows what it was drawn from.
    id: u32,
    from: Source,
    origin: PoseSample,
    track: Track,
    fit: Rc<Fitted>,
    crossings: Vec<Crossing>,
    /// Metres paved left and right of the path, every [`GRID`] of the band.
    width: Widths,
    bays: Vec<kerb::Bay>,
    beside: Beside,
    /// The map there, and the version of it last looked at.
    streets: Option<Rc<Streets>>,
    asked: Option<u64>,
    /// [`Mapped::coarse`](streets::Mapped::coarse) when it last told more.
    coarse: usize,
    /// What this band draws, once its neighbours are there to meet.
    laid: Option<Laying>,
}

struct Laying {
    /// Whether each side has a neighbour.
    joined: [bool; 2],
    /// A file-backed kerb mask that wasn't resident when we drew the lines.
    pending_area: Option<u64>,
    /// The log ended too soon to tell its cycle lanes.
    early: bool,
    /// Metres paved at least, for paint the car could reach.
    width: Widths,
    strokes: Vec<Stroke>,
    stripes: Vec<Stripe>,
    /// Bars only one scan's mask shows.
    doubtful: Vec<Stripe>,
    /// Paved ground beside the road.
    court: Option<Court>,
    /// What stands at its kerbs.
    lined: Lined,
    /// What the map said about zebras and streets here.
    zebras: Vec<Zebra>,
    streets: Option<Rc<Streets>>,
}

impl Band {
    /// Which curves are the lines of cycle lanes.
    fn cycling(&self, marked: &[CycleLine]) -> Vec<bool> {
        let close = |c: &Curve, p: [f64; 2]| c.iter().filter(|n| n.alpha > 0.4)
            .map(|n| (n.p[0] - p[0]).hypot(n.p[1] - p[1])).fold(f64::INFINITY, f64::min);
        // Its place beside the path in this band.
        let here = |c: &Curve| {
            let n = c.iter().filter(|n| n.alpha > 0.4).min_by(|a, b| a.p[1].abs().total_cmp(&b.p[1].abs())).filter(|n| n.p[1].abs() < 0.5 * BAND)?;
            Some(self.track.locate(to_plane(&self.origin, n.p)))
        };
        let curves = &self.fit.curves;
        curves.iter().map(|c| marked.iter().any(|line| {
            if close(c, to_scene(&self.origin, line.at)) > 0.6 { return false; }
            // Before it parts from the centre line it is the centre line.
            !line.outer || here(c).is_some_and(|own| curves.iter().filter_map(here).any(|q| q.right == own.right && q.off < own.off - 0.2))
        })).collect()
    }

    /// The band a crossing lies in.
    fn owns(&self, c: &Crossing, owner: impl Fn(f64) -> i64) -> i64 {
        let (a, b) = (c.bars[0], c.bars[c.bars.len() - 1]);
        owner(self.track.station(to_plane(&self.origin, [(a.x + b.x) / 2.0, (a.z + b.z) / 2.0])))
    }
}

/// Poses every few metres of a stretch, however long the car stood there.
fn marks<P: Pose>(run: &[P], stretch: std::ops::Range<f64>) -> impl Iterator<Item = usize> + '_ {
    let count = ((stretch.end - stretch.start) / EVERY) as i32;
    (0..count).map(move |i| run.partition_point(|p| p.meters() < stretch.start + f64::from(i) * EVERY)).filter(|&i| i > 0 && i < run.len())
}

/// The lines seen in short dashes from a stretch of `run`.
pub(super) fn short_dashes<P: Pose>(log: &Log, run: &[P], stretch: std::ops::Range<f64>) -> ShortDashes {
    ShortDashes::new(&log.points, marks(run, stretch).filter_map(|i| log.points.packets.index_at(run[i].time())))
}

/// The bicycles painted along `run`, in the pose plane. Seen from a single
/// place is not enough.
fn bicycles<P: Pose>(log: &Log, run: &[P], marks: impl Iterator<Item = usize>) -> Vec<[f64; 2]> {
    let mut found: Vec<([f64; 2], f64, u32)> = vec![];
    for i in marks {
        let p = &run[i];
        let Some(packet) = log.landmarks.index_at(p.time()).filter(|&k| p.time() - log.landmarks.time(k) < 0.3) else { continue };
        let (s, c) = p.heading().sin_cos();
        for item in log.landmarks.items(packet).iter().filter(|m| m.kind == BICYCLE && m.x.abs() < 30.) {
            let (x, y) = (f64::from(item.x), f64::from(item.y));
            let at = [p.east() + x * c - y * s, p.north() + x * s + y * c];
            // Reports from afar are the least exact.
            let weight = 1. / (1. + (x / 8.).powi(2));
            match found.iter_mut().find(|(q, ..)| (at[0] - q[0]).hypot(at[1] - q[1]) < 3.) {
                Some((q, sum, n)) => {
                    *sum += weight;
                    for k in 0..2 { q[k] += (at[k] - q[k]) * weight / *sum; }
                    *n += 1;
                }
                None => found.push((at, weight, 1)),
            }
        }
    }
    found.into_iter().filter(|f| f.2 >= 3).map(|f| f.0).collect()
}

/// The line of a cycle lane abreast of a painted bicycle, in the pose plane.
struct CycleLine {
    at: [f64; 2],
    /// Beyond the road's centre line.
    outer: bool,
}

/// Which line divides the lane with a bicycle at `there` from the traffic,
/// by what was traced beside it while the car went past. To the right that
/// is the last line before the bicycle. To the left the centre line comes
/// first, which stays white.
fn cycle_line<P: Pose>(log: &Log, run: &[P], track: &Track, there: [f64; 2]) -> Option<CycleLine> {
    const ABREAST: f64 = 16.0;
    // A bicycle further from the line is on a shared lane.
    const LANE: f64 = 1.3;
    let own = track.locate(there);
    let (along, side) = (own.unit(), if own.right { -1. } else { 1. });
    // Distance of each point beyond the path, on the bicycle's side.
    let mut offs = vec![];
    let mut seen = 0;
    for i in marks(run, own.at - ABREAST..own.at + ABREAST) {
        let p = &run[i];
        let Some(packet) = log.points.packets.index_at(p.time()) else { continue };
        seen += 1;
        let (s, c) = p.heading().sin_cos();
        for g in log.points.packets.items(packet).iter().filter(|g| line_style(g.kind).is_some()) {
            for q in log.points.points(g) {
                let (x, y) = (f64::from(q.x) * 0.01, f64::from(q.y) * 0.01);
                let d = [p.east() + x * c - y * s - there[0], p.north() + x * s + y * c - there[1]];
                if (d[0] * along[0] + d[1] * along[1]).abs() > 1. { continue; }
                let off = own.off + side * (along[0] * d[1] - along[1] * d[0]);
                if (0.2..own.off + 2.).contains(&off) { offs.push(off); }
            }
        }
    }
    offs.sort_by(f64::total_cmp);
    // About six points of a line per packet. Strays are fewer.
    let lines: Vec<f64> = offs.chunk_by(|a, b| b - a < 0.12).filter(|l| l.len() > 2 * seen).map(|l| l[l.len() / 2]).collect();
    let inside = lines.partition_point(|&l| l < own.off);
    let near = |k: usize| lines.get(k).copied().filter(|l| (0.3..LANE).contains(&(l - own.off).abs()));
    let before = inside.checked_sub(1).and_then(near);
    let off = if own.right || inside > 1 { before } else { near(inside).or(before) }?;
    let d = side * (off - own.off);
    Some(CycleLine { at: [there[0] - along[1] * d, there[1] + along[0] * d], outer: !own.right && lines[0] < off })
}

/// Poses `first..=last` without a gap.
#[derive(Clone, Copy, PartialEq, Debug)]
struct Span {
    first: usize,
    last: usize,
}

/// What a band is made from. A log that is still loading changes it for the
/// bands at its end.
#[derive(Clone, Copy, PartialEq, Debug)]
struct Source {
    /// Poses halfway and [`HINDSIGHT`] later.
    poses: [usize; 2],
    /// The first scan there, if the recording has any.
    scan: Option<u32>,
}

fn streets_of(log: &Log, index: i64, from: &Source, track: &Track, map: &Map) -> Option<Rc<Streets>> {
    let middle = all_poses!(log, route => PoseSample::of(&route[from.poses[0]]));
    (map.streets)(&middle).map(|mapped| Rc::new(Streets::new(mapped, index, &middle, track)))
}

/// Whether the masks of a scan are in memory. Asks for them if not.
fn loaded(log: &Log, raster: usize) -> bool {
    let scan = log.raster.value(raster);
    [Some(scan.value), scan.area].into_iter().flatten().filter_map(|b| b.record())
        .fold(true, |all, (offset, _)| log.raster_cache.get_or_want(offset, |_| ()).is_some() && all)
}

/// Runs `$body` with `$p` bound to all poses of a log.
macro_rules! all_poses {
    ($log:expr, $p:ident => $body:expr) => {
        with_poses!(drive_poses(&$log.poses, &$log.route), $p => $body)
    };
}
use all_poses;

#[derive(Default)]
pub struct Laid {
    timeline: Timeline,
    /// Lengths of the log's streams the timeline covers.
    known: [usize; 4],
    spans: Vec<Span>,
    span: Option<Span>,
    ends: [i64; 2],
    /// In order along the path.
    bands: Vec<Band>,
    history: LaneHistory,
    crossings: Crossings,
    zebras: Zebras,
    walks: Walks,
    world: World,
    section: Option<Section>,
    rules: PaintRules,
    scratch: Vec<u8>,
    /// Bands made so far.
    made: u32,
    /// Bumps whenever a band is laid or dropped.
    version: u32,
    /// No work left while the car stays in this band on the same log.
    settled: Option<i64>,
    deferred: bool,
    by_hand: Nudge,
}

/// The lines of a section as curves in its frame. Weak ones fade out.
fn painted(section: &Section) -> Vec<Curve> {
    lane_road::lines(section).into_iter().filter_map(|line| {
        let points: Vec<_> = line.iter().map(|&(p, l, motorway)| {
            let dash = match (l.kind, motorway) {
                (Kind::Solid, _) => 0.0,
                (_, true) => 6.0,
                _ => 3.0,
            };
            let look = Look { style: Style { dash, gap: 2.0 * dash, width: 0.12 }, yellow: false };
            (p, look, smoothstep(l.confidence, 0.25, 0.45))
        }).collect();
        crate::analysis::lane_fit::follow(&points)
    }).collect()
}

impl Laid {
    fn index(&mut self, log: &Log) {
        let known = [log.raster.len(), log.poses.len() + log.route.len(), log.points.packets.len(), log.lanes.packets.len()];
        if self.known == known {
            return;
        }
        self.known = known;
        self.settled = None;
        self.timeline.update(log);
        self.spans.clear();
        all_poses!(log, route => for (i, p) in route.iter().enumerate().filter(|(_, p)| p.heading().is_finite()) {
            match self.spans.last_mut() {
                Some(span) if !p.gap() && span.last + 1 == i => span.last = i,
                _ => self.spans.push(Span { first: i, last: i }),
            }
        });
    }

    /// The stretch of poses the car is on.
    fn span_at(&self, log: &Log, pose: &PoseSample) -> Option<Span> {
        all_poses!(log, route => {
            let after = self.spans.partition_point(|s| route[s.first].time() <= pose.time);
            let span = self.spans[after.checked_sub(1)?];
            (pose.time - route[span.last].time() < 0.5).then_some(span)
        })
    }

    /// First and last band of a span. They reach on without limit.
    fn ends(log: &Log, span: Span) -> [i64; 2] {
        all_poses!(log, route => [span.first, span.last].map(|i| (route[i].meters() / BAND).floor() as i64))
    }

    fn source(&self, log: &Log, span: Span, index: i64) -> Source {
        all_poses!(log, route => {
            let middle = (index as f64 + 0.5) * BAND;
            let run = &route[span.first..=span.last];
            let poses = [0.0, HINDSIGHT].map(|d| span.first + run.partition_point(|p| p.meters() < middle + d).min(run.len() - 1));
            let time = route[poses[0]].time();
            let scans = &self.timeline.scans;
            let at = scans.partition_point(|s| s.time < time);
            let near = |s: &crate::analysis::terrain::ScanRef| {
                s.points.is_some() && s.pose.is_some() && (s.time - time).abs() < 1.0 && (run[0].time()..=run[run.len() - 1].time()).contains(&s.time)
            };
            let scan = (at..scans.len()).take(4).chain((0..at).rev().take(4)).find(|&i| near(&scans[i])).map(|i| i as u32);
            Source { poses, scan }
        })
    }

    fn key(&self, scan: u32) -> Key {
        let keys = &self.timeline.keys;
        keys[keys.partition_point(|k| k.first <= scan) - 1]
    }

    #[cfg(test)]
    pub fn advance(&mut self, log: &Log, pose: &PoseSample, rules: PaintRules) -> Option<bool> {
        self.step(log, pose, rules, true, &Map { sides: &|_| Some([Side::Town; 2]), ..Map::NONE })
    }

    /// Works on the road around `pose`. The bands next to the car are laid
    /// before this returns, which takes one long frame after a seek; the
    /// rest a little per frame. Returns whether this frame did any of that,
    /// or None where the poses have a gap.
    pub fn step(&mut self, log: &Log, pose: &PoseSample, rules: PaintRules, idle: bool, map: &Map) -> Option<bool> {
        self.index(log);
        let span = self.span_at(log, pose)?;
        if self.span != Some(span) || self.rules != rules {
            self.settled = None;
            // A log that is still loading extends its last span.
            if self.span.is_none_or(|s| s.first != span.first) || self.rules != rules {
                self.bands.clear();
                self.walks = Walks::default();
            }
            (self.span, self.rules) = (Some(span), rules);
            self.version += 1;
        }
        let ends = Self::ends(log, span);
        self.ends = ends;
        let now = ((pose.meters / BAND).floor() as i64).clamp(ends[0], ends[1]);
        if self.zebras.renew(map) { self.settled = None; }
        if self.by_hand != map.by_hand {
            self.by_hand = map.by_hand;
            self.settled = None;
            for b in &mut self.bands { b.asked = None; }
        }
        let told = self.walks.ask(log, span, (now - BEHIND - walks::SAY).max(ends[0])..=(now + course::DRAWN + walks::SAY).min(ends[1]), map);
        if self.settled == Some(now) && !told { return Some(false); }
        let before = self.version;
        self.settled = None;
        self.zebras.find(log, span, now - BEHIND - 2..=now + AHEAD + 2, map);
        let wanted = |k: i64| (ends[0]..=ends[1]).contains(&k) && (now - BEHIND..=now + AHEAD).contains(&k);
        let count = self.bands.len();
        let mut bands = std::mem::take(&mut self.bands);
        bands.retain(|b| (now - BEHIND - 1..=now + AHEAD + 1).contains(&b.index) && b.from == self.source(log, span, b.index));
        self.bands = bands;
        if self.bands.len() != count {
            self.version += 1;
        }
        let abreast = self.ask(log, now, map);
        let mut order: Vec<i64> = (now - BEHIND..=now + AHEAD).filter(|&k| wanted(k)).collect();
        // The road ahead matters most.
        order.sort_by_key(|k| (!NEAR.contains(&(k - now)), if *k < now { 2 * (now - k) } else { k - now }));
        // Avoid stacking distant road work on a surface average. At high
        // playback rates every frame can be busy, so defer at most once.
        self.deferred = !idle && !self.deferred;
        let missing = order.iter().filter(|&&k| k >= now && self.band(k).is_none_or(|b| b.laid.is_none())).count();
        let mut pieces = if self.deferred { 0 } else { (1 + missing / BACKLOG).min(MOST) };
        // What was surveyed is laid before more is, or at speed nothing is.
        let mut ready = self.lay_some(log, now, &order, &mut pieces, false);
        let mut waiting = 0;
        for &k in &order {
            if self.band(k).is_some() {
                continue;
            }
            let near = NEAR.contains(&(k - now));
            if !near && pieces == 0 {
                ready = false;
                break;
            }
            let from = self.source(log, span, k);
            let key = from.scan.map(|s| self.key(s));
            // Far ahead there is time to read all of its scan first.
            if !near && key.is_some_and(|key| !loaded(log, self.timeline.scan(&key).raster as usize)) {
                waiting += 1;
                if waiting < 6 { continue; } else { break; }
            }
            let mut fitted = |samples| key.is_none_or(|key| self.history.advance(log, &self.timeline, &key, samples));
            let mut done = fitted(if near { usize::MAX } else { 0 });
            while !done && pieces > 0 {
                pieces -= 1;
                done = fitted(PIECE);
            }
            if !done {
                ready = false;
                break;
            }
            let later = all_poses!(log, route => route[from.poses[1]].time());
            while !near && pieces > 0 && !self.world.approach(log, later, &self.section) {
                pieces -= 1;
            }
            if !near && pieces == 0 {
                ready = false;
                break;
            }
            self.world.section(log, later, &mut self.section);
            pieces = pieces.saturating_sub(1);
            let band = self.survey(log, span, k, from, map);
            self.bands.insert(self.bands.partition_point(|b| b.index < k), band);
        }
        ready &= self.lay_some(log, now, &order, &mut pieces, true);
        ready &= abreast;
        if told || self.version != before {
            let mut walks = std::mem::take(&mut self.walks);
            // Bands behind the last one laid never come.
            let kerbs = |k: i64| match self.band(k).and_then(|b| b.laid.as_ref()) {
                Some(l) => Some(l.lined.foot),
                None => (k < now - BEHIND).then_some([[0.5; walks::EACH]; 2]),
            };
            let changed = walks.settle(ends, kerbs);
            self.version += u32::from(changed);
            self.walks = walks;
        }
        if ready && waiting == 0 && !self.bands.iter().any(|b| b.laid.as_ref().is_some_and(|l| l.pending_area.is_some())) {
            self.settled = Some(now);
        }
        Some(!ready)
    }

    /// Asks a few bands at a time for their streets again after the map got
    /// more tiles or moved. What the car is near stays as it was drawn,
    /// unless no map was there or street details have come since. Returns
    /// whether all have.
    fn ask(&mut self, log: &Log, now: i64, map: &Map) -> bool {
        let mut left = 4;
        for b in &mut self.bands {
            if b.asked == Some(map.version) { continue; }
            let stays = b.asked.is_some() && b.streets.is_some() && b.index - now < SETTLED;
            if stays && (b.coarse == 0 || map.guess) {
                b.asked = Some(map.version);
                continue;
            }
            if left == 0 { return false; }
            left -= 1;
            b.asked = Some(map.version);
            let Some(new) = streets_of(log, b.index, &b.from, &b.track, map).filter(|new| !stays || new.coarse < b.coarse) else { continue };
            b.coarse = new.coarse;
            if b.streets.as_ref().is_none_or(|old| !old.agrees(&new)) { b.streets = Some(new); }
        }
        true
    }

    /// Lays the bands of `order` that can be, as far as the work for this frame
    /// goes, and changes one at most, unless one has `changed` in this frame.
    /// Returns whether that was all.
    fn lay_some(&mut self, log: &Log, now: i64, order: &[i64], pieces: &mut usize, mut changed: bool) -> bool {
        let until = all_poses!(log, route => route[self.span.unwrap().last].meters());
        let mut all = true;
        for &k in order {
            let Ok(i) = self.bands.binary_search_by_key(&k, |b| b.index) else { continue };
            let joined = [k > self.ends[0], k < self.ends[1]];
            let previous = self.bands[i].laid.as_ref().filter(|l| l.joined == joined);
            if let Some(l) = previous {
                // A read may still be queued behind other blocks. Request
                // it again without making a paused scene spin while waiting.
                let arrived = l.pending_area.is_some_and(|offset| log.raster_cache.get_or_want(offset, |_| ()).is_some());
                let longer = l.early && until >= self.bands[i].origin.meters + KNOWN;
                let mapped = l.streets.as_ref().map(Rc::as_ptr) != self.bands[i].streets.as_ref().map(Rc::as_ptr)
                    || !agree(&l.zebras, &self.zebras.near(k).copied().collect::<Vec<_>>());
                if !arrived && !longer && !mapped { continue; }
            }
            if joined[0] && self.band(k - 1).is_none() || joined[1] && self.band(k + 1).is_none() { continue; }
            let (near, again) = (NEAR.contains(&(k - now)), previous.is_some());
            if again && changed || *pieces == 0 && !near {
                all = false;
                continue;
            }
            changed |= again;
            *pieces = pieces.saturating_sub(1);
            let laying = self.lay(log, i, joined);
            if self.bands[i].laid.is_some() {
                // Pavement protects the actual dashes, which can change
                // when the kerb arrives.
                self.made += 1;
                self.bands[i].id = self.made;
            }
            self.bands[i].laid = Some(laying);
            self.version += 1;
        }
        all
    }

    fn band(&self, index: i64) -> Option<&Band> {
        self.bands.binary_search_by_key(&index, |b| b.index).ok().map(|i| &self.bands[i])
    }

    /// Everything seen at band `index`, before it is cut to size.
    fn survey(&mut self, log: &Log, span: Span, index: i64, from: Source, map: &Map) -> Band {
        self.scratch.resize(COUNT, 0);
        let (middle, track) = all_poses!(log, route => {
            let middle = PoseSample::of(&route[from.poses[0]]);
            (middle, Track::around(&route[span.first..=span.last], middle.meters, WINDOW))
        });
        let key = from.scan.map(|s| self.key(s));
        let scan = key.map(|k| *self.timeline.scan(&k));
        let origin = scan.and_then(|s| s.pose).unwrap_or(middle);
        let fit = key.and_then(|k| self.history.ready(&self.timeline, &k)).unwrap_or_else(|| {
            let curves = self.section.as_ref().map_or(vec![], |s| {
                let r = relative(Some(&s.origin), Some(&origin));
                painted(s).into_iter().map(|c| c.into_iter().map(|n| Node { p: moved(&r, n.p), dir: turned(&r, n.dir), ..n }).collect()).collect()
            });
            Rc::new(Fitted::new(curves))
        });
        let mut crossings = vec![];
        if scan.is_some_and(|s| unpack_channel(log, s.raster as usize, ScanChannel::Feature, &mut self.scratch) == Ok(true)) {
            let path: Vec<_> = track.points.iter().map(|&(p, _)| to_scene(&origin, p)).filter(|p| p[0].hypot(p[1]) < 45.0).collect();
            let painted: Vec<Line> = fit.curves.iter().flat_map(lines).collect();
            let own = framed(&fit.curves, &self.scratch, &path);
            let masked = self.crossings.stripes(&self.scratch, &painted);
            crossings = masked.chunk_by(|a, b| a.c == b.c && a.s == b.s).filter_map(|bars| {
                let bars: Vec<_> = bars.iter().filter(|b| !own.iter().flatten().any(|k| k.covers(b))).copied().collect();
                (!bars.is_empty()).then(|| Crossing { bars: upright(bars, &path), framed: false })
            }).collect();
            crossings.extend(own.into_iter().map(|bars| Crossing { bars, framed: true }));
        }
        let (width, bays) = self.widths(log, span, index, &middle, &track, (&fit, &origin));
        let beside = Beside::look(log, span, index, &middle, &track);
        let streets = streets_of(log, index, &from, &track, map);
        self.made += 1;
        Band { index, id: self.made, from, origin, track, fit, crossings, width, bays, beside, coarse: streets.as_ref().map_or(0, |s| s.coarse), streets, asked: Some(map.version), laid: None }
    }

    /// Cuts a band's lines to its own ground and meets the next ones.
    fn lay(&mut self, log: &Log, i: usize, joined: [bool; 2]) -> Laying {
        let ends = self.ends;
        let band = &self.bands[i];
        let sides = [0, 1].map(|s| {
            let other = joined[s].then(|| self.band(band.index + 2 * s as i64 - 1)).flatten()?;
            Some((other, relative(Some(&band.origin), Some(&other.origin))))
        });
        let roads = |b: &Band| b.streets.as_ref().map_or([[0.; 2]; kerb::CELLS], |s| s.width);
        let widths = [0, 1].map(|s| sides[s].as_ref().map(|(other, _)| (other.index, other.width, roads(other))));
        let owner = |at: f64| ((at / BAND).floor() as i64).clamp(ends[0], ends[1]);
        let mut curves: Vec<Curve> = band.fit.curves.iter().map(|curve| {
            let mut out = curve.clone();
            let start = band.index as f64 * BAND;
            let stations: Vec<_> = curve.iter().map(|n| band.track.station(to_plane(&band.origin, n.p))).collect();
            // One offset per seam, not a fresh match at each node (which
            // can leave little tails where a displaced stripe fades out).
            let corrections = [0, 1].map(|side| {
                let (other, r) = sides[side].as_ref()?;
                let edge = start + side as f64 * BAND;
                let (i, at) = stations.iter().enumerate()
                    .min_by(|(_, a), (_, b)| (*a - edge).abs().total_cmp(&(*b - edge).abs()))?;
                if (at - edge).abs() > 0.8 { return None; }
                let n = curve[i];
                let d = parallel(&band.fit, &other.fit, r, &n)?;
                if d.abs() < STEADY { return None; }
                // Meet halfway. A whole displaced scan leaves the edge
                // nearest the driven path where it is instead.
                if d.abs() < NEXT { return Some(0.5 * d); }
                let off = |p| band.track.locate(to_plane(&band.origin, p)).off;
                let q = [n.p[0] + n.dir[1] * d, n.p[1] - n.dir[0] * d];
                Some(if off(q) < off(n.p) { d } else { 0. })
            });
            for (n, &at) in out.iter_mut().zip(&stations) {
                let past = [at - start, start + BAND - at];
                let side = usize::from(past[1] < past[0]);
                // Lean over along the whole band: faster would show as a bend.
                let mut d: f64 = (0..2).filter_map(|s| Some(corrections[s]? * (1. - smoothstep(past[s], 0., BAND)))).sum();
                if let Some((other, r)) = sides[side].as_ref().filter(|_| corrections[side].is_none() && past[side] < EASE) {
                    match other.fit.at(moved(r, n.p), turned(r, n.dir), PAIR) {
                        Some((near, _)) => d += near * smoothstep(-past[side], -EASE, EASE),
                        None => n.alpha *= smoothstep(past[side], 0.0, 2.0),
                    }
                }
                n.p = [n.p[0] + n.dir[1] * d, n.p[1] - n.dir[0] * d];
            }
            cut(&out, &stations, [start, start + BAND], |at| owner(at) == band.index)
        }).collect();
        let cycling = self.rules.yellow_cycle_lanes;
        let mut early = cycling && self.span.is_some_and(|s| all_poses!(log, route => route[s.last].meters()) < band.origin.meters + KNOWN);
        let bikes = self.span.filter(|_| cycling).map_or(vec![], |span| all_poses!(log, route => {
            let run = &route[span.first..=span.last];
            let seen = bicycles(log, run, marks(run, band.origin.meters - KNOWN..band.origin.meters + KNOWN));
            seen.into_iter().filter_map(|p| cycle_line(log, run, &band.track, p)).collect()
        }));
        let mut cyclists = band.cycling(&bikes);
        let mut whole: Vec<&Curve> = band.fit.curves.iter().collect();
        if let [Some((left, a)), Some((right, b))] = &sides {
            let through: Vec<_> = curves.iter().filter(|c| c.iter().filter(|n| n.alpha >= 0.5).count() >= 11).collect();
            if (1..=12).contains(&through.len()) {
                let drop: Vec<_> = curves.iter().enumerate().filter_map(|(i, c)|
                    spur(c, &through, [(&left.fit, a), (&right.fit, b)]).then_some(i)
                ).collect();
                for i in drop.into_iter().rev() { curves.remove(i); cyclists.remove(i); whole.remove(i); }
            }
        }
        thin(&mut curves);
        // The map knows some crossings, by metres driven.
        let zebras: Vec<Zebra> = self.zebras.near(band.index).copied().collect();
        let known: Vec<f64> = zebras.iter().map(|z| band.track.station(z.at)).collect();
        let mapped = |bars: &[Stripe]| band.crossed(bars).is_some_and(|at| known.iter().any(|k| (k - at).abs() < SAME));
        // The crossings of either neighbour in this band's frame.
        let theirs = sides.each_ref().map(|side| side.as_ref().map_or(vec![], |(other, _)| {
            let to = relative(Some(&other.origin), Some(&band.origin));
            other.crossings.iter().map(|c| {
                let bars: Vec<_> = c.bars.iter().map(|s| s.placed(to)).collect();
                let sure = c.framed || mapped(&bars);
                (bars, other.owns(c, owner), sure)
            }).collect()
        }));
        // Who a neighbour that sees it as well thinks owns it.
        let same = |c: &Crossing, side: usize| theirs[side].iter()
            .find(|(bars, ..)| bars.iter().any(|b| c.bars.iter().any(|a| a.covers(b)))).map(|t| t.1);
        // Two scans twelve metres apart don't imagine the same crossing.
        let sure = |c: &Crossing| c.framed || (0..2).any(|side| same(c, side).is_some()) || mapped(&c.bars);
        // From a bend the same crossing can be reported metres apart. The
        // better report of the two counts.
        let report = |bars: &[Stripe], framed: bool, by: &Band| band.crossed(bars).map(|at| Seen { at, framed, off: (at - by.origin.meters).abs() });
        let reports: Vec<_> = band.crossings.iter().map(|c| (report(&c.bars, c.framed, band), sure(c)))
            .chain(sides.iter().zip(&theirs).filter_map(|(side, t)| Some((side.as_ref()?.0, t)))
                .flat_map(|(other, t)| other.crossings.iter().zip(t).map(move |(c, t)| (report(&t.0, c.framed, other), t.2)))).collect();
        let beaten: Vec<bool> = reports.iter().map(|(own, _)| own.is_some_and(|own| {
            reports.iter().filter(|other| other.1).filter_map(|other| other.0).any(|other| rivals(&other, &own))
        })).collect();
        let first = band.crossings.len();
        let next = first + theirs[0].len();
        let (mut stripes, mut doubtful) = (vec![], vec![]);
        for (c, _) in band.crossings.iter().zip(&beaten).filter(|(_, beaten)| !**beaten) {
            // One band draws it. The one before its place does if they
            // disagree on that, or if it was the only one to see it.
            let mine = match band.owns(c, owner) - band.index {
                0 => same(c, 0) != Some(band.index - 1),
                1 => same(c, 1).is_none_or(|own| own == band.index),
                _ => false,
            };
            if mine { if sure(c) { &mut stripes } else { &mut doubtful }.extend_from_slice(&c.bars); }
        }
        // Only the band after saw it: this is its place all the same.
        let covered = |bars: &[Stripe]| band.crossings.iter().map(|c| &c.bars).chain(theirs[0].iter().map(|t| &t.0))
            .any(|own| own.iter().any(|a| bars.iter().any(|b| a.covers(b))));
        for ((bars, ..), _) in theirs[1].iter().zip(&beaten[next..]).filter(|(t, beaten)| !**beaten && t.1 == band.index && t.2 && !covered(&t.0)) {
            stripes.extend_from_slice(bars);
        }
        // Lanes stop at a crossing, and the lines along its ends are its own.
        let mut bars: Vec<Stripe> = band.crossings.iter().zip(&beaten).filter(|(c, beaten)| !**beaten && sure(c)).flat_map(|(c, _)| c.bars.iter().copied())
            .chain(theirs.iter().flatten().zip(&beaten[first..]).filter(|(t, beaten)| !**beaten && t.2).flat_map(|(t, _)| t.0.iter().copied()))
            .filter(|s| s.x.hypot(s.z) < BAND + 20.0).collect();
        let raster = band.from.scan.map(|s| self.timeline.scan(&self.key(s)).raster as usize);
        let motorway = self.rules.yellow_cycle_lanes && log.speed.sample(band.origin.time).is_some_and(|&v| v >= 70.0);
        let mut pending_area = None;
        let area = raster.is_some_and(|i| {
            let result = unpack_channel(log, i, ScanChannel::Area, &mut self.scratch);
            if result.is_err() {
                if let Some((offset, _)) = log.raster.value(i).area.and_then(|a| a.record()) {
                    if log.raster_cache.get_or_want(offset, |_| ()).is_none() {
                        pending_area = Some(offset);
                    }
                }
            }
            result == Ok(true)
        });
        let area = area.then_some(&self.scratch[..]);
        let mut width = kerb::NARROW;
        if let Some(area) = area { band.reach(&curves, area, &mut width); }
        let court = area.and_then(|a| band.beside.court(&band.origin, a));
        let lined = self.span.map_or_else(Lined::default, |span| lined::look(log, span, band, |at| {
            let next = || widths[usize::from(at > (band.index as f64 + 0.5) * BAND)];
            std::iter::once((band.index, width, roads(band))).chain(next())
                .find_map(|(k, w, m)| kerb::cell(k, at).map(|c| [w[c], m[c]])).unwrap_or([kerb::NARROW[0]; 2])
        }, area));
        let seen: Vec<f64> = band.crossings.iter().map(|c| &c.bars).chain(theirs.iter().flatten().map(|t| &t.0)).filter_map(|b| band.crossed(b)).collect();
        for (zebra, &at) in zebras.iter().zip(&known).filter(|(_, at)| !seen.iter().any(|s| (s - *at).abs() < SAME)) {
            let missed = band.zebra(zebra, [&band.width, &width], &roads(band));
            if owner(at) == band.index { stripes.extend_from_slice(&missed); }
            bars.extend(missed);
        }
        let here = band.origin.meters;
        // Behind and ahead on their own: a cycle lane starts and ends.
        let dashes = area.filter(|_| cycling && !motorway).zip(self.span).map(|(_, span)| all_poses!(log, route => {
            let run = &route[span.first..=span.last];
            [here - KNOWN..here + HINDSIGHT, here - HINDSIGHT..here + KNOWN].map(|stretch| short_dashes(log, run, stretch))
        }));
        if motorway { early = false; cyclists.fill(false); }
        let setting = Setting { rules: self.rules, motorway, meters: band.origin.meters, area, dashes: dashes.as_ref().map_or(&[], |d| &d[..]), bicycles: &cyclists, whole: &whole };
        let mut strokes = paint(&curves, &setting);
        if let Some((area, span)) = area.zip(self.span) {
            let dashed = |stretch, left| all_poses!(log, route => short_dashes(log, &route[span.first..=span.last], stretch).share(left));
            strokes.extend(band.hatch(&whole, area, self.rules, |at| owner(at) == band.index, dashed));
        }
        strokes.retain(|s| !bars.iter().any(|b| b.absorbs(s.a, s.b)));
        Laying { joined, pending_area, early, width, strokes, stripes, doubtful, court, lined, zebras, streets: band.streets.clone() }
    }

    /// The band under the car, whose frame [`Self::paint`] uses.
    #[cfg(test)]
    fn anchor(&self, pose: &PoseSample) -> Option<&Band> {
        self.band(self.under(pose)?)
    }

    fn under(&self, pose: &PoseSample) -> Option<i64> {
        let ends = self.span.map(|_| self.ends)?;
        Some(((pose.meters / BAND).floor() as i64).clamp(ends[0], ends[1]))
    }

    /// The bands with paint around `pose` by their ids, 0 for none. Each has
    /// the same of the [`ROOMS`] for as long as it is among them.
    pub fn painted(&self, pose: &PoseSample) -> Option<[u32; ROOMS]> {
        let now = self.under(pose)?;
        let mut rooms = [0; ROOMS];
        for b in self.bands.iter().filter(|b| b.laid.is_some() && PAINTED.contains(&(b.index - now))) {
            rooms[b.index.rem_euclid(ROOMS as i64) as usize] = b.id;
        }
        Some(rooms)
    }

    /// Lines, crossing stripes and those in doubt of a band in the frame of
    /// `origin`.
    pub fn ink(&self, band: u32, origin: &PoseSample) -> (Vec<Stroke>, [Vec<Stripe>; 2]) {
        let Some((band, laid)) = self.bands.iter().find(|b| b.id == band).and_then(|b| Some((b, b.laid.as_ref()?))) else { return Default::default() };
        let r = relative(Some(&band.origin), Some(origin));
        let strokes = laid.strokes.iter().map(|s| Stroke { a: moved(&r, s.a), b: moved(&r, s.b), normals: s.normals.map(|n| turned(&r, n)), ..*s });
        (strokes.collect(), [&laid.stripes, &laid.doubtful].map(|own| own.iter().map(|s| s.placed(r)).collect()))
    }

    /// All of it at once, in the frame of the band under the car.
    #[cfg(test)]
    pub fn paint(&self, pose: &PoseSample) -> Option<(PoseSample, Vec<Stroke>, [Vec<Stripe>; 2])> {
        let origin = self.anchor(pose)?.origin;
        let (mut strokes, mut stripes) = (vec![], [vec![], vec![]]);
        let mut bands: Vec<_> = self.painted(pose)?.into_iter().filter(|b| *b != 0).collect();
        bands.sort_by_key(|id| self.bands.iter().position(|b| b.id == *id));
        for (own, bars) in bands.into_iter().map(|b| self.ink(b, &origin)) {
            strokes.extend(own);
            for (all, own) in stripes.iter_mut().zip(bars) { all.extend(own); }
        }
        Some((origin, strokes, stripes))
    }
}

#[cfg(test)]
mod tests {
    use super::course::Course;
    use super::*;
    use crate::analysis::terrain::tests::recording;
    use crate::log::{BevPoint, PointGroup};

    /// 200 m at 13 m/s between two lines whose trace wanders by a few
    /// centimetres and stops short in every other scan.
    pub(super) fn drive() -> Log {
        drive_past(|_| 180)
    }

    /// The same with the left line where each scan puts it, in centimetres.
    fn drive_past(left: impl Fn(i32) -> i16) -> Log {
        drive_for(78, left)
    }

    fn drive_for(scans: i32, left: impl Fn(i32) -> i16) -> Log {
        let mut log = recording(&(0..scans).map(|i| f64::from(i) * 2.6).collect::<Vec<_>>());
        for i in 0..scans {
            // Now and then the right one reads as short dashes.
            for (y, kind) in [(left(i), 12), (-180, if i % 5 == 0 { 11 } else { 12 })] {
                let start = log.points.points.len() as u32;
                let n = if i % 2 == 0 { 150 } else { 60 };
                for k in 0..n {
                    log.points.points.push(BevPoint { x: k * 33 - 1000, y: y + (i % 3 - 1) as i16 * 4, direction: 0 });
                }
                log.points.packets.stage(PointGroup { kind, color: 1, start, len: n as u32 }).unwrap();
            }
            log.points.packets.commit(f64::from(i) * 0.2 + 0.16, ());
        }
        log
    }

    /// All of the road around `pose`, made at once.
    pub(super) fn whole(log: &Log, pose: &PoseSample) -> Course {
        let (mut laid, mut course) = (Laid::default(), Course::default());
        while laid.advance(log, pose, PaintRules::default()) == Some(true) {}
        while course.follow(&laid, pose).unwrap() {}
        course
    }

    pub(super) fn at(log: &Log, time: f64) -> PoseSample {
        all_poses!(log, route => crate::analysis::pose::pose_at(route, time)).unwrap()
    }

    #[test]
    fn the_road_by_the_car_moves_with_the_map_only_as_street_details_come() {
        use crate::render::layers::street_map::raster::Segment;
        let log = drive();
        let pose = at(&log, 5.);
        let now = (pose.meters / BAND).floor() as i64;
        let (mut laid, mut version) = (Laid::default(), 0);
        // Metres to the kerb beside the car and far ahead.
        let mut wide = |half: f32, coarse: usize, guess: bool| {
            version += 1;
            let road = Segment { a: [0., 60.].into(), b: [0., -60.].into(), half, ends: [true; 2], structure: false, class: crate::scenery::details::Class::Residential };
            let map = Map { version, streets: &|_| Some(streets::Mapped { roads: vec![road], coarse, ..Default::default() }), guess, ..Map::NONE };
            while laid.step(&log, &pose, PaintRules::default(), true, &map) == Some(true) {}
            [now, now + 10].map(|k| laid.band(k).unwrap().streets.as_ref().unwrap().width[0][1].round() as i32)
        };
        assert_eq!([wide(4., 2, true), wide(5., 2, true), wide(6., 2, false)], [[4, 4], [4, 5], [4, 6]]);
        assert_eq!([wide(7., 1, false), wide(8., 0, false)], [[7, 7], [8, 8]], "with the details of each tile");
        assert_eq!([wide(9., 0, false), wide(10., 1, true)], [[8, 9], [8, 10]], "and never again");
    }

    #[test]
    fn a_mapped_traffic_island_rises_out_of_the_road() {
        use crate::render::layers::street_map::raster::Segment;
        let log = drive();
        let pose = at(&log, 5.);
        let past = |east: f32| {
            let map = Map { version: 1, streets: &|of| {
                // Twenty metres ahead of the car, wherever the map is asked for.
                let ahead = (pose.meters + 20. - of.meters) as f32;
                let road = Segment { a: [0., 60.].into(), b: [0., -60.].into(), half: 7., ends: [true; 2], structure: false, class: crate::scenery::details::Class::Residential };
                Some(streets::Mapped { roads: vec![road], refuges: vec![[[east, -ahead].into(), [east, -ahead - 2.].into()]], ..Default::default() })
            }, ..Map::NONE };
            let (mut laid, mut course) = (Laid::default(), Course::default());
            while laid.step(&log, &pose, PaintRules::default(), true, &map) == Some(true) {}
            while course.follow(&laid, &pose).unwrap() {}
            [0., 2.].map(|by| course.past(to_plane(&pose, [f64::from(east) + by, -21.])))
        };
        // Its middle is land and beside it one can drive.
        let [middle, beside] = past(3.4);
        assert!(middle > 0.6 && beside < -0.8, "{middle} {beside}");
        // Not on our line, nor in our way.
        assert!(past(0.4)[0] < -1.);
    }

    /// The ground a line covers: its ends in the pose plane.
    fn ground(laid: &Laid, pose: &PoseSample) -> Vec<[f64; 4]> {
        let (origin, strokes, _) = laid.paint(pose).unwrap();
        let mut out: Vec<_> = strokes.iter().map(|s| {
            let ([a, b], [c, d]) = (to_plane(&origin, s.a), to_plane(&origin, s.b));
            [a, b, c, d]
        }).filter(|s| {
            let [x, z] = to_scene(pose, [s[0], s[1]]);
            x.hypot(z) < 60.0 && z < 30.0
        }).collect();
        out.sort_by(|a, b| a.partial_cmp(b).unwrap());
        out
    }

    #[test]
    fn late_kerbs_repaint_one_band_per_frame_without_refitting_the_road() {
        use crate::analysis::terrain::{tests::raster, COL, SCALE, WIDTH};
        use crate::log::model::Blob;
        let mut log = drive();
        let mut area = raster(0, None);
        let start = area.len() - COUNT;
        for row in area[start..].chunks_mut(WIDTH) {
            row[(COL + 3. * SCALE) as usize..].fill(200);
        }
        for (time, scan) in std::mem::take(&mut log.raster).iter() {
            let len = area.len() as u32;
            let blob = Blob::Record { offset: 7, size: len, start: 0, len };
            log.raster.push(time, crate::log::model::Scan { area: Some(blob), ..*scan });
        }
        let pose = at(&log, 5.);
        let rules = PaintRules { yellow_cycle_lanes: true, ..Default::default() };
        let mut laid = Laid::default();
        while laid.advance(&log, &pose, rules) == Some(true) {}
        assert_eq!(log.raster_cache.take_wanted(), [7]);
        let painted = laid.painted(&pose);
        let fits: Vec<_> = laid.bands.iter().map(|b| (b.index, b.fit.clone())).collect();
        let yellow = |l: &Laid| l.bands.iter().filter_map(|b| b.laid.as_ref())
            .filter(|b| b.strokes.iter().any(|s| s.paint == crate::analysis::markings::Paint::Yellow)).count();
        assert_eq!(yellow(&laid), 0);
        log.raster_cache.insert(7, &area);
        assert_eq!(laid.advance(&log, &pose, rules), Some(true));
        assert_ne!(laid.painted(&pose), painted);
        assert_eq!(yellow(&laid), 1);
        while laid.advance(&log, &pose, rules) == Some(true) {}
        assert!(yellow(&laid) > 1);
        // Those further ahead waited for the whole of their scans.
        assert!(fits.len() == NEAR.count() && laid.bands.len() > fits.len());
        assert!(fits.iter().all(|(k, fit)| Rc::ptr_eq(&laid.band(*k).unwrap().fit, fit)));
    }

    /// Every scan of `log` with these channels: drivable up to `right`
    /// metres, and a crosswalk around `at` metres along the drive.
    pub(super) fn channels(log: &mut Log, right: impl Fn(f64) -> f64, at: f64) {
        use crate::analysis::terrain::{tests::raster, COL, ROW, SCALE, WIDTH};
        let poses: Vec<_> = log.poses.iter().map(|p| p.meters()).collect();
        for (i, (time, scan)) in std::mem::take(&mut log.raster).iter().enumerate() {
            let mut planes = [raster(0, None), raster(0, None)];
            let start = planes[0].len() - COUNT;
            for n in 0..COUNT {
                let (x, z) = (((n % WIDTH) as f64 - COL) / SCALE, ((n / WIDTH) as f64 - ROW) / SCALE);
                let m = poses[i] - z;
                planes[0][start + n] = if x < -2.5 || x > right(m) { 200 } else { 0 };
                planes[1][start + n] = if x.abs() < 3.5 && (m - at).abs() < 1.9 { 200 } else { 0 };
            }
            let [area, feature] = planes.map(|p| Some(log.blobs.add(&p)));
            log.raster.push(time, crate::log::model::Scan { area, feature, ..*scan });
        }
    }

    /// Adds a line of points to every packet, in metres along and left of
    /// the drive.
    pub(super) fn line(log: &mut Log, from: [f64; 2], to: [f64; 2]) {
        let old = std::mem::take(&mut log.points);
        for i in 0..old.packets.len() {
            let mut stage = |points: &[BevPoint], kind| {
                let start = log.points.points.len() as u32;
                for p in points { log.points.points.push(*p); }
                log.points.packets.stage(PointGroup { kind, color: 1, start, len: points.len() as u32 }).unwrap();
            };
            for g in old.packets.items(i) { stage(old.points(g), g.kind); }
            let n = ((to[0] - from[0]).hypot(to[1] - from[1]) / 0.33) as usize;
            let at = |k: usize, d: usize| from[d] + (to[d] - from[d]) * k as f64 / n as f64;
            let ahead = |m: f64| m - i as f64 * 2.6;
            let direction = ((to[1] - from[1]).atan2(to[0] - from[0]) * 1000.) as i16;
            let points: Vec<_> = (0..=n).filter(|&k| ahead(at(k, 0)).abs() < 40.)
                .map(|k| BevPoint { x: (ahead(at(k, 0)) * 100.) as i16, y: (at(k, 1) * 100.) as i16, direction }).collect();
            if points.len() > 2 { stage(&points, 12); }
            log.points.packets.commit(old.packets.time(i), ());
        }
    }

    #[test]
    fn a_bay_the_car_could_drive_into_is_paved_to_its_line() {
        let mut log = drive();
        // Eight metres long, too short for a lane.
        line(&mut log, [80., -5.], [88., -5.]);
        let pose = at(&log, 5.);
        let width = |log: &Log| {
            let road = whole(log, &pose);
            (0..90).map(|i| f64::from(i) * 0.1).take_while(|&x| road.past([84., -x]) < 0.).last().unwrap()
        };
        channels(&mut log, |m| if (79.0..89.0).contains(&m) { 5.4 } else { 2.5 }, -500.);
        assert!((5.2..6.2).contains(&width(&log)), "{}", width(&log));
        // Beyond a kerb the line belongs to something else.
        channels(&mut log, |_| 2.5, -500.);
        assert!(width(&log) < 3.5, "{}", width(&log));
    }

    #[test]
    fn a_line_seen_forty_centimetres_off_leans_over_gently() {
        let log = drive_past(|scan| if scan < 32 { 180 } else { 220 });
        let pose = at(&log, 6.);
        let mut laid = Laid::default();
        while laid.advance(&log, &pose, PaintRules::default()) == Some(true) {}
        let mut left: Vec<_> = ground(&laid, &pose).into_iter().filter(|s| s[1] > 0.).collect();
        left.sort_by(|a, b| a[0].total_cmp(&b[0]));
        let ends = [left[0][1], left[left.len() - 1][1]];
        assert!((ends[0] - 1.8).abs() < 0.1 && (ends[1] - 2.2).abs() < 0.1, "{ends:?}");
        for s in &left { assert!(((s[3] - s[1]) / (s[2] - s[0])).abs() < 0.09, "{s:?}"); }
        // One line all along: pieces that overlap agree.
        for w in left.windows(2) { assert!((w[1][1] - w[0][1]).abs() < 0.12, "{w:?}"); }
    }

    #[test]
    fn a_painted_bicycle_colours_the_line_between_it_and_the_traffic() {
        use crate::analysis::markings::Paint;
        // Yellow lines, by their distance to the left, with a bicycle
        // painted there halfway.
        let yellow = |bicycle: f32, extra: Option<f64>| {
            let mut log = drive();
            if let Some(left) = extra { line(&mut log, [70., left], [150., left]); }
            for i in 0..log.poses.len() {
                let (time, x) = (log.poses[i].time(), 100. - log.poses[i].meters() as f32);
                log.landmarks.stage(crate::log::Landmark { kind: BICYCLE, x, y: bicycle, dimensions: [0.; 3], height: 0., yaw: 0., value: 0, id: 0 }).unwrap();
                log.landmarks.commit(time, ());
            }
            let pose = at(&log, 6.);
            let mut laid = Laid::default();
            let rules = PaintRules { yellow_cycle_lanes: true, ..Default::default() };
            while laid.advance(&log, &pose, rules) == Some(true) {}
            let (origin, strokes, _) = laid.paint(&pose).unwrap();
            let mut at: Vec<_> = strokes.iter().filter(|s| s.paint == Paint::Yellow && s.alpha[0] > 0.5)
                .map(|s| (to_plane(&origin, s.a)[1] * 10.).round() / 10.).collect();
            at.sort_by(f64::total_cmp);
            at.dedup();
            at
        };
        assert_eq!(yellow(-2.8, None), [-1.8]);
        // Beyond the centre line, which stays white.
        assert_eq!(yellow(3., Some(4.2)), [4.2]);
        // With nothing beyond it, the line before it is the cycle lane's.
        assert_eq!(yellow(3., None), [1.8]);
        // In the middle of a lane it is for everyone.
        assert!(yellow(3.5, None).is_empty());
        assert!(yellow(12., None).is_empty());
    }

    #[test]
    fn a_crossing_framed_by_lines_replaces_them_once() {
        let mut log = drive();
        for m in [82.2, 85.8] { line(&mut log, [m, 3.4], [m, -3.4]); }
        let pose = at(&log, 5.);
        let laid = |log: &Log| {
            let mut laid = Laid::default();
            while laid.advance(log, &pose, PaintRules::default()) == Some(true) {}
            laid.paint(&pose).unwrap()
        };
        let across = |strokes: &[Stroke]| strokes.iter().filter(|s| (s.a[0] - s.b[0]).abs() > (s.a[1] - s.b[1]).abs() && s.alpha[0] > 0.3).count();
        channels(&mut log, |_| 4., -500.);
        let (_, strokes, stripes) = laid(&log);
        assert!(across(&strokes) >= 10 && stripes[0].is_empty());
        channels(&mut log, |_| 4., 84.);
        let (origin, strokes, stripes) = laid(&log);
        assert_eq!(across(&strokes), 0);
        assert!((6..=8).contains(&stripes[0].len()) && stripes[1].is_empty(), "{stripes:?}");
        for s in &stripes[0] {
            let [e, _] = to_plane(&origin, [s.x, s.z]);
            assert!((e - 84.).abs() < 0.3 && (s.span - 3.6).abs() < 0.3, "{s:?}");
        }
    }

    #[test]
    fn paint_stays_on_its_spot_while_the_car_drives_past() {
        let log = drive();
        let mut laid = Laid::default();
        let rules = PaintRules::default();
        let mut last: Vec<[f64; 4]> = vec![];
        for i in 0..240 {
            let pose = at(&log, 5.0 + f64::from(i) / 60.0);
            assert!(laid.advance(&log, &pose, rules).is_some());
            let now = ground(&laid, &pose);
            // Everything drawn a frame ago and still in range is unchanged.
            let kept = last.iter().filter(|s| {
                let [x, z] = to_scene(&pose, [s[0], s[1]]);
                x.hypot(z) < 59.0 && z < 29.0
            });
            for s in kept {
                assert!(now.iter().any(|q| (0..4).all(|k| (q[k] - s[k]).abs() < 1e-6)), "{i} {s:?}");
            }
            last = now;
        }
        // A seek straight there draws the same road.
        let pose = at(&log, 5.0 + 239.0 / 60.0);
        let mut fresh = Laid::default();
        fresh.advance(&log, &pose, rules);
        assert!(ground(&fresh, &pose).iter().all(|q| last.iter().any(|s| (0..4).all(|k| (q[k] - s[k]).abs() < 1e-6))));
        assert!((0..200).any(|_| fresh.advance(&log, &pose, rules) == Some(false)));
    }

    #[test]
    fn a_crossing_vehicle_does_not_pave_a_side_street() {
        let has_apron = |movement: f32| {
            let mut log = drive();
            for (i, y) in [(24, 5.), (25, 5. - movement)] {
                let p = &log.poses[i];
                let t = crate::analysis::velocity::test_track(1, 9, 84. - p.meters() as f32, y, std::f32::consts::FRAC_PI_2);
                log.tracks.stage(crate::log::Track { length: 10., width: 2.5, ..t }).unwrap();
                log.tracks.commit(p.time(), ());
            }
            let mut laid = Laid::default();
            laid.advance(&log, &at(&log, 5.), PaintRules::default());
            laid.bands.iter().any(|b| !b.bays.is_empty())
        };
        assert!(!has_apron(0.));
        assert!(!has_apron(2.));
        assert!(!has_apron(10.));
    }

    #[test]
    fn a_parked_car_has_pavement_only_at_its_footprint() {
        let mut log = drive();
        for p in &log.poses {
            let t = crate::analysis::velocity::test_track(1, 1, 84. - p.meters() as f32, 3.6, 0.);
            log.tracks.stage(crate::log::Track { length: 4., width: 1.8, ..t }).unwrap();
            log.tracks.commit(p.time(), ());
        }
        let pose = at(&log, 5.);
        let road = whole(&log, &pose);
        let coverage = |m: f64| road.texel([m, 3.6])[2];
        assert!(coverage(84.) > 200);
        // Up to 176 is outside.
        assert!([coverage(78.), coverage(90.)].iter().all(|c| *c < 150));
    }

    /// Metres to either side where the kerb is, `m` along the drive.
    pub(super) fn kerb(road: &Course, m: f64) -> [f64; 2] {
        [1., -1.].map(|side| (0..160).map(|i| f64::from(i) * 0.05).find(|w| road.past([m, side * w]) > 0.).unwrap_or(8.))
    }

    /// The whole promise of a laid road: its kerb is there before anyone can
    /// look closely, and stays where it is.
    #[test]
    fn no_kerb_moves_as_the_car_drives_up_to_it_and_past() {
        // It gets wider, a row of cars stands along it and a line wanders.
        let mut log = drive_for(400, |scan| if scan < 200 { 180 } else { 420 + (scan % 7) as i16 * 3 });
        for p in &log.poses {
            for (k, along) in (0..7).map(|k| (k, 420. + 9. * f64::from(k))) {
                let t = crate::analysis::velocity::test_track(k, 1, (along - p.meters()) as f32, -4., 0.);
                log.tracks.stage(crate::log::Track { length: 4.5, width: 1.8, ..t }).unwrap();
            }
            log.tracks.commit(p.time(), ());
        }
        let (mut laid, mut road) = (Laid::default(), Course::default());
        let marks: Vec<f64> = (0..30).map(|i| 400. + 10. * f64::from(i)).collect();
        let mut seen: Vec<Option<[f64; 2]>> = vec![None; marks.len()];
        let mut widths = [f64::INFINITY, 0.];
        // 26 frames a second at twice the speed.
        let mut pose = at(&log, 1.);
        for i in 0..840 {
            pose = at(&log, 1. + f64::from(i) / 13.);
            laid.advance(&log, &pose, PaintRules::default()).unwrap();
            road.follow(&laid, &pose).unwrap();
            for (seen, &m) in seen.iter_mut().zip(&marks).filter(|(_, m)| (-150. ..250.).contains(&(*m - pose.meters))) {
                let now = kerb(&road, m);
                widths = [widths[0].min(now[0]), widths[1].max(now[0])];
                assert!(*seen.get_or_insert(now) == now, "{m} from {:.0}: {seen:?} {now:?}", pose.meters);
            }
        }
        assert!(widths[0] < 3. && widths[1] > 4., "{widths:?}");
        // It is the same road as after a seek.
        let (played, sought) = (road, whole(&log, &pose));
        for m in (0..56).map(|i| pose.meters - 100. + 5. * f64::from(i)) { assert_eq!(kerb(&played, m), kerb(&sought, m), "{m}"); }
        // Behind, the shader filters the last of it with more of the same road.
        let texel = |m: f64| sought.texel([m, 0.]);
        let end = (1..700).map(|i| pose.meters - 0.5 * f64::from(i)).find(|&m| texel(m)[1] == 0).unwrap();
        assert!(end < pose.meters - 200. && texel(end)[0].abs_diff(texel(end + 0.5)[0]) < 3 && texel(end - 3.) == [0; 4], "{end} {:?}", texel(end));
    }

    #[test]
    fn a_path_of_one_point_has_a_place() {
        assert_eq!(Track::new(vec![([3., 4.], 7.)]).place(9.), ([3., 4.], [1., 0.]));
    }

    #[test]
    fn the_nearest_point_of_the_path_is_found_through_the_circles() {
        // A roundabout driven once and a bit, then left.
        let points: Vec<_> = (0..200).map(|i| {
            let (m, turn) = (f64::from(i) * 1.5, (f64::from(i) * 1.5 / 20.0).min(7.0));
            let out = m - turn * 20.0;
            ([20.0 * turn.sin() + out * turn.cos(), 20.0 - 20.0 * turn.cos() + out * turn.sin()], m)
        }).collect();
        let near = Track::new(points.clone());
        let all = Track { circles: vec![([0.0; 2], 1e6)], points };
        let runs = |t: &Track, p: [f64; 2]| t.points.windows(2).map(|w| {
            let one = Track::new(w.to_vec()).locate(p);
            one.off
        }).fold(f64::INFINITY, f64::min);
        for i in 0..900 {
            let p = [f64::from(i % 30) * 5.0 - 60.0, f64::from(i / 30) * 5.0 - 60.0];
            let place = near.locate(p);
            assert!(place.off <= runs(&all, p) + 1.0 + 1e-9, "{p:?} {}", place.off);
        }
    }

    #[test]
    fn wider_pairing_rejects_a_fork_a_second_line_and_a_change_of_colour() {
        let line = |x: f64, slope: f64, yellow| (-5..=5).map(|z| Node {
            p: [x + f64::from(z) * slope, f64::from(z)], dir: [0., 1.], alpha: 1.,
            look: Look { style: Style { dash: 0., gap: 0., width: 0.13 }, yellow },
        }).collect::<Curve>();
        let normal = line(0., 0., false);
        let n = normal[5];
        let one = Fitted::new(vec![normal.clone()]);
        let two = Fitted::new(vec![normal, line(1.2, 0., false)]);
        let other = |slope, yellow| Fitted::new(vec![line(1.2, slope, yellow)]);
        let r = crate::analysis::pose::Relative::default();
        assert_eq!(parallel(&one, &other(0., false), &r, &n), Some(1.2));
        assert_eq!(parallel(&one, &other(0.25, false), &r, &n), None);
        assert_eq!(parallel(&one, &other(0., true), &r, &n), None);
        assert_eq!(parallel(&two, &other(0., false), &r, &n), None);
        // Closer, being each other's nearest is enough.
        let near = Fitted::new(vec![line(0.6, 0.05, true)]);
        assert!((parallel(&one, &near, &r, &n).unwrap() - 0.6).abs() < 0.02);
        let double = Fitted::new(vec![line(0., 0., false), line(0.6, 0., false)]);
        assert_eq!(parallel(&double, &near, &r, &n), None);
    }

    #[test]
    fn a_short_tail_needs_corroboration_but_real_splits_survive() {
        let line = |x: f64, n: i32| (0..n).map(|i| Node {
            p: [x, -f64::from(i)], dir: [0., -1.], alpha: 1.,
            look: Look { style: Style { dash: 0., gap: 0., width: 0.13 }, yellow: false },
        }).collect::<Curve>();
        let main = line(1.3, 14);
        let tail = line(2.4, 7);
        let one = Fitted::new(vec![main.clone()]);
        let two = Fitted::new(vec![main.clone(), tail.clone()]);
        let r = crate::analysis::pose::Relative::default();
        let alone = [(&one, &r); 2];
        assert!(spur(&tail, &[&main], alone));
        let mut faded = main.clone();
        for n in &mut faded[..2] { n.alpha = 0.; }
        assert!(spur(&line(2.4, 8), &[&faded], alone));
        assert!(!spur(&line(2.4, 5), &[&faded], alone));
        assert!(!spur(&tail, &[&main], [(&one, &r), (&two, &r)]));
        assert!(!spur(&line(1.6, 7), &[&main], alone));
        let mut fork = tail;
        for n in &mut fork { n.p[0] -= n.p[1] * 0.15; }
        assert!(!spur(&fork, &[&main], alone));
    }

    #[test]
    fn a_line_reported_twice_is_drawn_once() {
        let line = |x: [f64; 2], n: i32, dash: f64| (0..n).map(|i| Node {
            p: [x[0] + (x[1] - x[0]) * f64::from(i), -f64::from(i)], dir: [0., -1.], alpha: 1.,
            look: Look { style: Style { dash, gap: dash, width: 0.13 }, yellow: false },
        }).collect::<Curve>();
        let shown = |c: &Curve| c.iter().filter(|n| n.alpha > 0.).count();
        // Dashes on a solid line, the other line of a double one, and one
        // that leaves the first after two metres.
        let mut all = [line([1.35, 1.35], 8, 1.), line([1.3, 1.3], 14, 0.), line([1.55, 1.55], 13, 0.), line([1.3, 1.25], 10, 0.)];
        thin(&mut all);
        assert_eq!(all.each_ref().map(shown), [0, 14, 13, 7]);
    }

    #[test]
    fn a_line_never_runs_beside_itself() {
        // Neighbouring scans disagree on its place.
        let log = drive_past(|scan| 180 + 12 * (scan / 5 % 2) as i16);
        let mut laid = Laid::default();
        let pose = at(&log, 7.);
        while laid.advance(&log, &pose, PaintRules::default()) == Some(true) {}
        let left: Vec<_> = ground(&laid, &pose).into_iter().filter(|s| s[1] > 0.).collect();
        let covered = |x: f64| left.iter().filter(|s| s[0].min(s[2]) < x && x < s[0].max(s[2])).count();
        let (mut twice, mut all) = (0, 0);
        for x in (400..1000).map(|x| f64::from(x) * 0.1) {
            all += usize::from(covered(x) > 0);
            twice += usize::from(covered(x) > 1);
        }
        assert!(all > 350 && twice < 8, "{twice} of {all}");
    }

    #[test]
    fn bands_join_without_holes() {
        let log = drive();
        let mut laid = Laid::default();
        let pose = at(&log, 7.0);
        while laid.advance(&log, &pose, PaintRules::default()) == Some(true) {}
        let (_, strokes, _) = laid.paint(&pose).unwrap();
        for side in [-1.8, 1.8] {
            for z in -50..20 {
                let z = f64::from(z) + 0.5;
                let on = strokes.iter().any(|s| {
                    let near = |v: f64| (v - side).abs() < 0.1;
                    s.a[1].min(s.b[1]) <= z && s.a[1].max(s.b[1]) >= z && near(s.a[0]) && near(s.b[0]) && s.alpha[0].max(s.alpha[1]) > 0.9
                });
                assert!(on, "{side} {z}");
            }
        }
    }

    /// Run in release: `FSDVIZ_FSDLOG=clip cargo test --release --lib laid_cost
    /// -- --ignored --nocapture`.
    #[test]
    #[ignore = "needs FSDVIZ_FSDLOG recording"]
    fn laid_cost() {
        let mut builder = crate::log::LogBuilder::new();
        builder.push(&std::fs::read(std::env::var("FSDVIZ_FSDLOG").unwrap()).unwrap());
        let log = builder.finish().unwrap();
        println!("{} scans, {} poses, {} fixes, {} points, {:.0} s", log.raster.len(), log.poses.len(), log.route.len(), log.points.packets.len(), log.duration);
        // Seconds of the recording per frame: double speed on a slow phone.
        let step = std::env::var("FSDVIZ_STEP").map_or(2. / 26., |v| v.parse().unwrap());
        // The same work every time, so the quickest of a few runs is what a
        // frame takes on an idle machine.
        let mut frames: Vec<(f64, bool, usize)> = vec![];
        let mut ahead = vec![];
        for run in 0..3 {
            let (mut laid, mut road, mut n) = (Laid::default(), Course::default(), 0);
            for i in 0..(log.duration / step) as usize {
                let Some(pose) = all_poses!(log, route => crate::analysis::pose::pose_at(route, i as f64 * step)) else { continue };
                let started = std::time::Instant::now();
                let Some(worked) = laid.advance(&log, &pose, PaintRules::default()) else { continue };
                road.follow(&laid, &pose);
                let ms = started.elapsed().as_secs_f64() * 1e3;
                if run == 0 {
                    frames.push((ms, worked, i));
                    ahead.push(road.ahead(&laid, &pose));
                } else { frames[n].0 = frames[n].0.min(ms); }
                n += 1;
            }
        }
        println!("first frame {:.2} ms", frames[0].0);
        frames.drain(..60);
        println!("on average {:.3} ms", frames.iter().map(|f| f.0).sum::<f64>() / frames.len() as f64);
        frames.sort_by(|a, b| a.0.total_cmp(&b.0));
        let at = |q: f64| frames[(q * (frames.len() - 1) as f64) as usize].0;
        println!("median {:.2} p99 {:.2} p99.9 {:.2} worst {:.2} ms", at(0.5), at(0.99), at(0.999), at(1.0));
        println!("worst (ms, on a band, frame): {:.2?}", &frames[frames.len() - 6..]);
        println!("frames until the road reaches the haze: {:?}", ahead.iter().position(|&m| m > 300.));
        ahead.drain(..600.min(ahead.len()));
        ahead.sort_by(f64::total_cmp);
        println!("metres of road ahead: least {:.0} p1 {:.0} p10 {:.0} median {:.0}", ahead[0], ahead[ahead.len() / 100], ahead[ahead.len() / 10], ahead[ahead.len() / 2]);
    }

    /// What the road of a recording looks like around every second, as text to
    /// plot over a map: `FSDVIZ_FSDLOG=drive FSDVIZ_OUT=/tmp/x cargo test
    /// --release --features native --lib laid_dump -- --ignored`.
    ///
    /// - `P time east north heading metres`: the pose.
    /// - `B time band widths least`: metres paved left and right.
    /// - `S time band start end opacities area around off at right paint`: a
    ///   stroke in the pose plane, channel 107 under it (999: unknown) and the
    ///   least within 0.8 m, and its place beside the path.
    /// - `Z` and `D`, time and corners: bars of a crossing, sure or in doubt.
    #[test]
    #[ignore = "needs FSDVIZ_FSDLOG recording"]
    fn laid_dump() {
        use crate::analysis::terrain::{COL, HEIGHT, ROW, SCALE, WIDTH};
        use std::fmt::Write;
        let mut builder = crate::log::LogBuilder::new();
        for chunk in std::fs::read(std::env::var("FSDVIZ_FSDLOG").unwrap()).unwrap().chunks(1 << 20) { builder.push(chunk); }
        let log = builder.finish().unwrap();
        let (mut laid, mut out, mut area) = (Laid::default(), String::new(), vec![0; COUNT]);
        for t in (1..log.duration as usize).map(|t| t as f64) {
            let Some(pose) = all_poses!(log, route => crate::analysis::pose::pose_at(route, t)) else { continue };
            let rules = crate::analysis::road_paint::at_time(&log.route, t);
            while laid.advance(&log, &pose, rules) == Some(true) {}
            for band in &laid.bands {
                let Some(l) = &band.laid else { continue };
                let plane = |p| to_plane(&band.origin, p);
                writeln!(out, "B {t} {} {:?} {:?}", band.index, band.width, l.width).unwrap();
                for (s, kind) in l.stripes.iter().map(|s| (s, "Z")).chain(l.doubtful.iter().map(|s| (s, "D"))) {
                    let c = s.corners().map(plane);
                    writeln!(out, "{kind} {t} {:.2?} {:.2?} {:.2?} {:.2?}", c[0], c[1], c[3], c[2]).unwrap();
                }
                let known = band.from.scan.is_some_and(|s| unpack_channel(&log, laid.timeline.scan(&laid.key(s)).raster as usize, ScanChannel::Area, &mut area) == Ok(true));
                let at = |x: f64, z: f64| {
                    let (u, v) = ((COL + x * SCALE).round() as usize, (ROW + z * SCALE).round() as usize);
                    if known && u < WIDTH && v < HEIGHT { u16::from(area[v * WIDTH + u]) } else { 999 }
                };
                for s in &l.strokes {
                    let [x, z] = [0, 1].map(|k| (s.a[k] + s.b[k]) / 2.);
                    let around = (0..8).map(|k| (f64::from(k) * 0.785).sin_cos()).map(|(c, d)| at(x + 0.8 * c, z + 0.8 * d)).min().unwrap();
                    let Place { off, at: station, right, .. } = band.track.locate(plane([x, z]));
                    let kind = if s.width > 0.5 { "H" } else { "S" };
                    writeln!(out, "{kind} {t} {} {:.2?} {:.2?} {:.2?} {} {around} {off:.2} {station:.1} {} {:?}", band.index, plane(s.a), plane(s.b), s.alpha, at(x, z), u8::from(right), s.paint).unwrap();
                }
            }
            writeln!(out, "P {t} {:.2} {:.2} {:.4} {:.1}", pose.east, pose.north, pose.heading, pose.meters).unwrap();
        }
        std::fs::write(std::env::var("FSDVIZ_OUT").unwrap(), out).unwrap();
    }
}
