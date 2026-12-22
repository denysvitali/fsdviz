//! The road of a recording, laid once: the driven path is cut into bands,
//! and the paint, crossings and pavement of each come from the scans taken
//! there, or from the lanes reported there in recordings without scans. A
//! point on the ground belongs to one band, so what is drawn there never
//! depends on the playhead. Live has no such future and keeps drawing its
//! newest scan.
mod kerb;
pub mod tile;

use self::kerb::Widths;
use super::lane_road;
use crate::analysis::crossings::{Crossings, Stripe};
use crate::analysis::lane_fit::{lines, moved, turned, Curve, Look, Node};
use crate::analysis::lane_history::{Fitted, LaneHistory};
use crate::analysis::lane_strokes::{paint, Setting};
use crate::analysis::markings::{Line, Stroke, Style};
use crate::analysis::pose::{drive_poses, relative, with_poses, PoseSample};
use crate::analysis::road_paint::PaintRules;
use crate::analysis::route::{Pose, Timed};
use crate::analysis::terrain::{smoothstep, unpack_channel, Key, ScanAverages, ScanChannel, Timeline, COUNT};
use crate::analysis::world::{Kind, Section, World, DRIVEN_HALF_WIDTH};
use crate::log::model::Log;
use std::rc::Rc;

/// Metres of path per band. Its scan is taken halfway, so every line is
/// drawn as the car saw it from a few metres away.
const BAND: f64 = 12.0;
/// Lanes are judged this far past the middle of the band: by then every
/// station in it has been seen from both sides.
const HINDSIGHT: f64 = 14.0;
/// Bands kept ready behind the car and ahead: past the paint's fade and
/// the pavement tile after next.
const BEHIND: i64 = 4;
const AHEAD: i64 = 12;
/// Without these a frame would show a hole next to the car.
const NEAR: std::ops::RangeInclusive<i64> = -2..=4;
/// Two bands meet halfway between their fits, eased in over this far.
const EASE: f64 = 5.0;
/// Fits of one line this close are the same line.
const PAIR: f64 = 0.45;
/// A crossing found from two bands is one crossing within this distance.
const SAME: f64 = 4.0;
/// Path considered around a band. Longer than all bands drawn at once.
const WINDOW: f64 = 200.0;
/// Fitting per frame in samples, about 0.7 ms on a desktop core.
const FRAME: usize = 2600;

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

impl Track {
    const RUN: usize = 12;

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

    /// The point of the path nearest to `p`. Of two passes the first wins
    /// unless the other is clearly closer.
    fn locate(&self, p: [f64; 2]) -> Place {
        const CLEARLY: f64 = 1.0;
        // A centre is itself on the path, giving an upper bound on
        // the nearest distance. Work in squared metres until we need
        // the margin. Coordinates here are local and bounded.
        let away = |c: &([f64; 2], f64)| (p[0] - c.0[0]).powi(2) + (p[1] - c.0[1]).powi(2);
        let near = self.circles.iter().map(away).fold(f64::INFINITY, f64::min).sqrt() + CLEARLY;
        let mut best = Place { off: f64::INFINITY, at: self.points.first().map_or(0.0, |s| s.1), right: false, along: [1.0, 0.0] };
        for (i, _) in self.circles.iter().enumerate().filter(|(_, c)| away(c) <= (near + c.1).powi(2)) {
            let from = i * Self::RUN;
            for w in self.points[from..=(from + Self::RUN).min(self.points.len() - 1)].windows(2) {
                let ((a, from), (b, to)) = (w[0], w[1]);
                let (d, q) = ([b[0] - a[0], b[1] - a[1]], [p[0] - a[0], p[1] - a[1]]);
                let t = ((q[0] * d[0] + q[1] * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-9)).clamp(0.0, 1.0);
                let (off, at) = (((q[0] - t * d[0]).powi(2) + (q[1] - t * d[1]).powi(2)).sqrt(), from + (to - from) * t);
                if off < best.off - if at - best.at > 40.0 { CLEARLY } else { 0.0 } {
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

/// A whole scan can be displaced by more than PAIR. Only relax the
/// limit for an isolated solid with the same parallel counterpart on
/// both sides of the seam. A branch, double line or end fails this test.
fn parallel(own: &Fitted, other: &Fitted, r: &crate::analysis::pose::Relative, n: &Node) -> Option<f64> {
    if n.look.style.dash != 0. || n.alpha < 0.5 { return None; }
    let dir = turned(r, n.dir);
    let offset = |along: f64| {
        let p = [n.p[0] + along * n.dir[0], n.p[1] + along * n.dir[1]];
        let d = other.solid(moved(r, p), dir, n.look)?;
        let q = [p[0] + d * n.dir[1], p[1] - d * n.dir[0]];
        let back = own.solid(q, n.dir, n.look)?;
        ((d + back).abs() < 0.15).then_some(d)
    };
    let d = offset(0.)?;
    ((offset(-2.)? - d).abs() < 0.3 && (offset(2.)? - d).abs() < 0.3).then_some(d)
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

struct Band {
    index: i64,
    /// Never reused, so tiles know what they were made from.
    id: u32,
    from: Source,
    origin: PoseSample,
    track: Track,
    fit: Rc<Fitted>,
    crossings: Vec<Vec<Stripe>>,
    /// Metres paved left and right of the path, every [`GRID`] of the band.
    width: Widths,
    bays: Vec<kerb::Bay>,
    /// What this band draws, once its neighbours are there to meet.
    laid: Option<Laying>,
}

#[derive(Default)]
struct Laying {
    /// Whether each side has a neighbour.
    joined: [bool; 2],
    /// A file-backed kerb mask that wasn't resident when we drew the lines.
    pending_area: Option<u64>,
    strokes: Vec<Stroke>,
    stripes: Vec<Stripe>,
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
    bands: Vec<Band>,
    history: LaneHistory,
    averages: Option<ScanAverages>,
    crossings: Crossings,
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
        self.step(log, pose, rules, true)
    }

    /// Works on the road around `pose`. The bands next to the car are laid
    /// before this returns, which takes one long frame after a seek; the
    /// rest a little per frame. Returns whether this frame did any of that,
    /// or None where the poses have a gap.
    pub fn step(&mut self, log: &Log, pose: &PoseSample, rules: PaintRules, idle: bool) -> Option<bool> {
        self.index(log);
        let span = self.span_at(log, pose)?;
        if self.span != Some(span) || self.rules != rules {
            self.settled = None;
            // A log that is still loading extends its last span.
            if self.span.is_none_or(|s| s.first != span.first) || self.rules != rules {
                self.bands.clear();
            }
            (self.span, self.rules) = (Some(span), rules);
            self.version += 1;
        }
        let ends = Self::ends(log, span);
        self.ends = ends;
        let now = ((pose.meters / BAND).floor() as i64).clamp(ends[0], ends[1]);
        if self.settled == Some(now) { return Some(false); }
        self.settled = None;
        let wanted = |k: i64| (ends[0]..=ends[1]).contains(&k) && (now - BEHIND..=now + AHEAD).contains(&k);
        let count = self.bands.len();
        let mut bands = std::mem::take(&mut self.bands);
        bands.retain(|b| (now - BEHIND - 1..=now + AHEAD + 1).contains(&b.index) && b.from == self.source(log, span, b.index));
        self.bands = bands;
        if self.bands.len() != count {
            self.version += 1;
        }
        let mut order: Vec<i64> = (now - BEHIND..=now + AHEAD).filter(|&k| wanted(k)).collect();
        order.sort_by_key(|k| (!NEAR.contains(&(k - now)), (k - now).abs()));
        // Avoid stacking distant road work on a surface average. At high
        // playback rates every frame can be busy, so defer at most once.
        self.deferred = !idle && !self.deferred;
        let mut budget = if self.deferred { 0 } else { FRAME };
        let mut ready = true;
        for k in order {
            if self.band(k).is_some() {
                continue;
            }
            let near = NEAR.contains(&(k - now));
            if !near && budget == 0 {
                ready = false;
                break;
            }
            let from = self.source(log, span, k);
            let key = from.scan.map(|s| self.key(s));
            if key.is_some_and(|key| !self.history.advance(log, &self.timeline, &key, if near { usize::MAX } else { budget })) {
                ready = false;
                break;
            }
            // The lane estimate and the rest of a band are a frame's work
            // each. Asked again, the estimate is there.
            budget = 0;
            let later = all_poses!(log, route => route[from.poses[1]].time());
            if self.world.section(log, later, &mut self.section) && !near {
                ready = false;
                break;
            }
            let band = self.survey(log, span, k, from);
            self.bands.push(band);
        }
        for i in 0..self.bands.len() {
            let k = self.bands[i].index;
            let joined = [k > ends[0], k < ends[1]];
            let sides = [k - 1, k + 1];
            let previous = self.bands[i].laid.as_ref().filter(|l| l.joined == joined);
            if let Some(l) = previous {
                // A read may still be queued behind other blocks. Request
                // it again without making a paused scene spin while waiting.
                let Some(offset) = l.pending_area else { continue };
                if log.raster_cache.get_or_want(offset, |_| ()).is_none() { continue; }
            }
            if (0..2).any(|s| joined[s] && self.band(sides[s]).is_none()) {
                continue;
            }
            if budget == 0 && (previous.is_some() || !NEAR.contains(&(k - now))) {
                ready = false;
                continue;
            }
            budget = 0;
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
        if ready && !self.bands.iter().any(|b| b.laid.as_ref().is_some_and(|l| l.pending_area.is_some())) {
            self.settled = Some(now);
        }
        Some(!ready)
    }

    fn band(&self, index: i64) -> Option<&Band> {
        self.bands.iter().find(|b| b.index == index)
    }

    /// Everything seen at band `index`, before it is cut to size.
    fn survey(&mut self, log: &Log, span: Span, index: i64, from: Source) -> Band {
        self.scratch.resize(COUNT, 0);
        let (middle, track) = all_poses!(log, route => {
            let middle = PoseSample::of(&route[from.poses[0]]);
            let mut track: Vec<([f64; 2], f64)> = vec![];
            let run = &route[span.first..=span.last];
            let near = |m: f64| run.partition_point(|p| p.meters() < m);
            for p in &run[near(middle.meters - WINDOW)..near(middle.meters + WINDOW)] {
                if track.last().is_none_or(|l| p.meters() - l.1 >= 1.5) {
                    track.push(([p.east(), p.north()], p.meters()));
                }
            }
            (middle, Track::new(track))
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
        let averages = self.averages.get_or_insert_with(|| ScanAverages::new(false));
        if key.zip(scan).is_some_and(|(key, scan)| log.raster.value(scan.raster as usize).feature.is_some()
            && averages.read(ScanChannel::Feature, log, &self.timeline, &key, &mut self.scratch).is_ok()) {
            let painted: Vec<Line> = fit.curves.iter().flat_map(lines).collect();
            for stripe in self.crossings.stripes(&self.scratch, &painted) {
                match crossings.last_mut() {
                    Some(group @ Vec::<Stripe> { .. }) if group[0].c == stripe.c && group[0].s == stripe.s => group.push(stripe),
                    _ => crossings.push(vec![stripe]),
                }
            }
        }
        let (width, bays) = self.widths(log, span, index, &middle, &track, (&fit, &origin));
        self.made += 1;
        Band { index, id: self.made, from, origin, track, fit, crossings, width, bays, laid: None }
    }

    /// Cuts a band's lines to its own ground and meets the next ones.
    fn lay(&mut self, log: &Log, i: usize, joined: [bool; 2]) -> Laying {
        let ends = self.ends;
        let band = &self.bands[i];
        let sides = [0, 1].map(|s| {
            let other = joined[s].then(|| self.band(band.index + 2 * s as i64 - 1)).flatten()?;
            Some((other, relative(Some(&band.origin), Some(&other.origin))))
        });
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
                if d.abs() < PAIR { return None; }
                // Keep the edge nearest the driven path. When both ends
                // agree on the displacement this corrects the whole band.
                let off = |p| band.track.locate(to_plane(&band.origin, p)).off;
                let q = [n.p[0] + n.dir[1] * d, n.p[1] - n.dir[0] * d];
                Some(if off(q) < off(n.p) { d } else { 0. })
            });
            for (n, at) in out.iter_mut().zip(stations) {
                let spare = if n.look.style.dash == 0.0 { 1.0 } else { 0.0 };
                if ![at, at - spare, at + spare].iter().any(|&m| owner(m) == band.index) {
                    n.alpha = 0.0;
                }
                let past = [at - start, start + BAND - at];
                let side = usize::from(past[1] < past[0]);
                let d = if let [Some(a), Some(b)] = corrections {
                    a + (b - a) * smoothstep(at, start, start + BAND)
                } else if let Some(d) = corrections[side] {
                    d * (1. - smoothstep(past[side], 0., EASE))
                } else {
                    let Some((other, r)) = sides[side].as_ref().filter(|_| past[side] < EASE) else { continue };
                    let Some((d, _)) = other.fit.at(moved(r, n.p), turned(r, n.dir), PAIR) else {
                        n.alpha *= smoothstep(past[side], 0.0, 2.0);
                        continue;
                    };
                    d * smoothstep(-past[side], -EASE, EASE)
                };
                n.p = [n.p[0] + n.dir[1] * d, n.p[1] - n.dir[0] * d];
            }
            out
        }).collect();
        if let [Some((left, a)), Some((right, b))] = &sides {
            let through: Vec<_> = curves.iter().filter(|c| c.iter().filter(|n| n.alpha >= 0.5).count() >= 11).collect();
            if (1..=12).contains(&through.len()) {
                let drop: Vec<_> = curves.iter().enumerate().filter_map(|(i, c)|
                    spur(c, &through, [(&left.fit, a), (&right.fit, b)]).then_some(i)
                ).collect();
                for i in drop.into_iter().rev() { curves.remove(i); }
            }
        }
        let centre = |group: &[Stripe], at: &PoseSample| {
            let n = group.len() as f64;
            to_plane(at, [group.iter().map(|s| s.x).sum::<f64>() / n, group.iter().map(|s| s.z).sum::<f64>() / n])
        };
        // Where a neighbour also found the crossing, and who it thinks owns it.
        let twin = |side: usize, p: [f64; 2]| sides[side].as_ref().and_then(|(o, _)| {
            o.crossings.iter().map(|g| centre(g, &o.origin)).find(|q| (p[0] - q[0]).hypot(p[1] - q[1]) < SAME).map(|q| owner(o.track.station(q)))
        });
        let stripes = band.crossings.iter().filter(|group| {
            let p = centre(group, &band.origin);
            let own = owner(band.track.station(p));
            let claimed = own == band.index && twin(0, p) != Some(band.index - 1);
            // Each of two bands can place it in the other: the first keeps it.
            claimed || (own == band.index + 1 && twin(1, p) == Some(band.index))
        }).flatten().copied().collect();
        let raster = band.from.scan.map(|s| self.timeline.scan(&self.key(s)).raster as usize);
        let motorway = self.rules.yellow_cycle_lanes && log.speed.sample(band.origin.time).is_some_and(|&v| v >= 70.0);
        let mut pending_area = None;
        let area = raster.filter(|_| self.rules.yellow_cycle_lanes && !motorway).is_some_and(|i| {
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
        let setting = Setting { rules: self.rules, motorway, meters: band.origin.meters, area: area.then_some(&self.scratch[..]) };
        Laying { joined, pending_area, strokes: paint(&curves, &setting), stripes }
    }

    /// The band under the car, whose frame [`Self::paint`] uses.
    fn anchor(&self, pose: &PoseSample) -> Option<&Band> {
        self.band(self.under(pose)?)
    }

    fn under(&self, pose: &PoseSample) -> Option<i64> {
        let ends = self.span.map(|_| self.ends)?;
        Some(((pose.meters / BAND).floor() as i64).clamp(ends[0], ends[1]))
    }

    /// Changes when [`Self::paint`] would return something else. The second
    /// number identifies the frame.
    pub fn revision(&self, pose: &PoseSample) -> Option<[u32; 2]> {
        Some([self.version, self.anchor(pose)?.from.poses[0] as u32])
    }

    /// Lines and crossing stripes, and the frame they are in.
    pub fn paint(&self, pose: &PoseSample) -> Option<(PoseSample, Vec<Stroke>, Vec<Stripe>)> {
        let origin = self.anchor(pose)?.origin;
        let (mut strokes, mut stripes) = (vec![], vec![]);
        for band in &self.bands {
            let Some(laid) = &band.laid else { continue };
            let r = relative(Some(&band.origin), Some(&origin));
            strokes.extend(laid.strokes.iter().map(|s| Stroke {
                a: moved(&r, s.a),
                b: moved(&r, s.b),
                normals: s.normals.map(|n| turned(&r, n)),
                ..*s
            }));
            stripes.extend(laid.stripes.iter().map(|s| {
                let ([x, z], [c, d]) = (moved(&r, [s.x, s.z]), turned(&r, [s.c, s.s]));
                Stripe { x, z, c, s: d, ..*s }
            }));
        }
        Some((origin, strokes, stripes))
    }
}

#[cfg(test)]
mod tests {
    use super::tile::Tiles;
    use super::*;
    use crate::analysis::terrain::tests::recording;
    use crate::log::{BevPoint, PointGroup};

    /// 200 m at 13 m/s between two lines whose trace wanders by a few
    /// centimetres and stops short in every other scan.
    fn drive() -> Log {
        let scans = 78;
        let mut log = recording(&(0..scans).map(|i| f64::from(i) * 2.6).collect::<Vec<_>>());
        for i in 0..scans {
            for (y, kind) in [(180, 12), (-180, 12)] {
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

    fn at(log: &Log, time: f64) -> PoseSample {
        all_poses!(log, route => crate::analysis::pose::pose_at(route, time)).unwrap()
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
        let revision = laid.revision(&pose);
        let fits: Vec<_> = laid.bands.iter().map(|b| b.fit.clone()).collect();
        let yellow = |l: &Laid| l.bands.iter().filter_map(|b| b.laid.as_ref())
            .filter(|b| b.strokes.iter().any(|s| s.paint == crate::analysis::markings::Paint::Yellow)).count();
        assert_eq!(yellow(&laid), 0);
        log.raster_cache.insert(7, &area);
        assert_eq!(laid.advance(&log, &pose, rules), Some(true));
        assert_ne!(laid.revision(&pose), revision);
        assert_eq!(yellow(&laid), 1);
        while laid.advance(&log, &pose, rules) == Some(true) {}
        assert!(yellow(&laid) > 1);
        assert_eq!(laid.bands.len(), fits.len());
        assert!(laid.bands.iter().zip(fits).all(|(b, fit)| Rc::ptr_eq(&b.fit, &fit)));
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
        use crate::analysis::terrain::{COL, ROW, SCALE, WIDTH};
        let mut log = drive();
        for p in &log.poses {
            let t = crate::analysis::velocity::test_track(1, 1, 84. - p.meters() as f32, 3.6, 0.);
            log.tracks.stage(crate::log::Track { length: 4., width: 1.8, ..t }).unwrap();
            log.tracks.commit(p.time(), ());
        }
        let pose = at(&log, 5.);
        let mut laid = Laid::default();
        while laid.advance(&log, &pose, PaintRules::default()) == Some(true) {}
        let mut tiles = Tiles::default();
        let (tile, _) = tiles.follow(&laid, &pose, true).unwrap();
        let coverage = |m: f64| {
            let [x, z] = to_scene(&tile.origin, [m, 3.6]);
            let pixel = (ROW + z * SCALE).round() as usize * WIDTH + (COL + x * SCALE).round() as usize;
            tile.pixels[4 * pixel + 2]
        };
        assert!(coverage(84.) > 200);
        assert_eq!([coverage(78.), coverage(90.)], [0, 0]);
    }

    /// Spread over frames or made at once, a tile is the same.
    #[test]
    fn tiles_are_ready_in_time_and_equal_those_made_at_once() {
        let log = drive();
        let (mut laid, mut tiles) = (Laid::default(), Tiles::default());
        let mut checked = 0;
        for i in 0..300 {
            let pose = at(&log, 3.0 + f64::from(i) / 30.0);
            let idle = laid.advance(&log, &pose, PaintRules::default()) == Some(false);
            let (tile, _) = tiles.follow(&laid, &pose, idle).unwrap();
            // The first tile is partial, its bands still being laid.
            if i < 75 || i % 25 != 24 { continue; }
            let mut whole = Laid::default();
            while whole.advance(&log, &pose, PaintRules::default()) == Some(true) {}
            let mut once = Tiles::default();
            let (other, _) = once.follow(&whole, &pose, false).unwrap();
            assert!(tile.origin == other.origin && tile.pixels == other.pixels, "{i} {}", tiles.rushed);
            checked += 1;
        }
        assert_eq!(checked, 9);
        assert!(tiles.rushed <= 2, "only the first tiles take a frame: {}", tiles.rushed);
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
        // The same work every time, so the quickest of a few runs is what a
        // frame takes on an idle machine.
        let mut frames: Vec<(f64, bool, usize)> = vec![];
        let mut rushed = 0;
        for run in 0..5 {
            let (mut laid, mut tiles, mut n) = (Laid::default(), Tiles::default(), 0);
            for i in 0..(log.duration * 30.0) as usize {
                let Some(pose) = all_poses!(log, route => crate::analysis::pose::pose_at(route, i as f64 / 30.0)) else { continue };
                let started = std::time::Instant::now();
                let version = laid.version;
                let Some(worked) = laid.advance(&log, &pose, PaintRules::default()) else { continue };
                if laid.version != version {
                    std::hint::black_box(laid.paint(&pose));
                }
                tiles.follow(&laid, &pose, !worked);
                let ms = started.elapsed().as_secs_f64() * 1e3;
                if run == 0 { frames.push((ms, worked, i)); } else { frames[n].0 = frames[n].0.min(ms); }
                n += 1;
            }
            rushed = tiles.rushed;
        }
        println!("first frame {:.2} ms, {rushed} tiles rushed", frames[0].0);
        frames.drain(..60);
        frames.sort_by(|a, b| a.0.total_cmp(&b.0));
        let at = |q: f64| frames[(q * (frames.len() - 1) as f64) as usize].0;
        println!("then median {:.2} p99 {:.2} p99.9 {:.2} worst {:.2} ms", at(0.5), at(0.99), at(0.999), at(1.0));
        println!("worst (ms, on a band, frame): {:.2?}", &frames[frames.len() - 6..]);
        println!("worst tile step: {:.2?}", frames.iter().rfind(|f| !f.1));
    }
}
