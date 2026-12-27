//! Fitted lane paint per scan, with the recent scans it pools. Results
//! depend only on the scan, so a seek redraws the same lines.
//! render/layers/laid.rs picks the scans and joins their lines.
use super::lane_field::{Field, Seg};
use super::lane_fit::{Curve, Fitting, Source, Traced};
use super::markings::{trace_lines, Line};
use super::pose::{relative, Relative};
use super::terrain::{Key, ScanRef, Timeline};
use crate::log::model::Log;
use std::rc::Rc;

/// Scans pooled per fit, no closer together than `SPACING` seconds and no
/// older than `WINDOW`.
const SCANS: usize = 5;
const SPACING: f64 = 0.15;
const WINDOW: f64 = 1.6;

/// The curves of one scan, in its car frame.
pub struct Fitted {
    pub curves: Vec<Curve>,
    /// Segments of all curves in order, for matching another fit to this.
    field: Field,
    alphas: Vec<f64>,
}

impl Fitted {
    pub fn new(curves: Vec<Curve>) -> Fitted {
        let pairs = || curves.iter().flat_map(|c| c.windows(2));
        let segs = pairs().map(|w| {
            let d = [w[1].p[0] - w[0].p[0], w[1].p[1] - w[0].p[1]];
            let length = d[0].hypot(d[1]);
            Seg { a: w[0].p, dir: d.map(|v| v / length.max(1e-9)), length }
        });
        Fitted { field: Field::new(segs.collect()), alphas: pairs().map(|w| 0.5 * (w[0].alpha + w[1].alpha)).collect(), curves }
    }

    /// Wider search for parallel solid paint across a replay band seam.
    #[cfg(any(feature = "native", target_arch = "wasm32"))]
    pub(crate) fn solid(&self, p: [f64; 2], dir: [f64; 2], look: super::lane_fit::Look) -> Option<f64> {
        let (d, mut index) = self.field.nearest(p, dir, 1.45)?;
        if self.alphas[index] < 0.5 { return None; }
        for c in &self.curves {
            let count = c.len().saturating_sub(1);
            if index < count {
                let other = c[index].look;
                return (look.yellow == other.yellow && other.style.dash == 0.).then_some(d);
            }
            index -= count;
        }
        None
    }

    /// The visible line closest to `p`, whatever its look.
    #[cfg(any(feature = "native", target_arch = "wasm32"))]
    pub(crate) fn nearest(&self, p: [f64; 2], dir: [f64; 2], reach: f64) -> Option<f64> {
        self.field.nearest(p, dir, reach).filter(|&(_, k)| self.alphas[k] >= 0.5).map(|(d, _)| d)
    }

    /// Sideways shift onto the matching line and that line's opacity.
    pub fn at(&self, p: [f64; 2], dir: [f64; 2], reach: f64) -> Option<(f64, f64)> {
        self.field.at(p, dir, reach).map(|(d, k)| (d, self.alphas[k]))
    }
}

type Id = (u32, u32);

fn id(tl: &Timeline, key: &Key) -> Id {
    (key.first, tl.scan(key).points.unwrap_or(u32::MAX))
}

/// Recently traced packets and fitted scans, and the fit under way.
#[derive(Default)]
pub struct LaneHistory {
    traced: Vec<(u32, Rc<Traced>)>,
    fitted: Vec<(Id, Rc<Fitted>)>,
    job: Option<(Id, Job)>,
}

enum Job {
    /// Packets to trace, then the part of one traced so far.
    Trace { plan: Vec<Pooled>, at: usize, group: usize, lines: Vec<Line> },
    Fit(Fitting),
    Index(Vec<Curve>),
}

/// The caller keeps the fits it draws.
const FITTED: usize = 2;
/// Enough for the marks, which successive fits share.
const TRACED: usize = 24;

fn keep<K, V>(list: &mut Vec<(K, V)>, entry: (K, V), cap: usize) {
    if list.len() >= cap {
        list.remove(0);
    }
    list.push(entry);
}

fn recall<K: PartialEq, V: Clone>(list: &mut Vec<(K, V)>, key: &K) -> Option<V> {
    let i = list.iter().position(|(k, _)| k == key)?;
    // Most recently used last.
    let hit = list.remove(i);
    let value = hit.1.clone();
    list.push(hit);
    Some(value)
}

/// The next step's size, roughly. Only a trace varies much.
fn size(log: &Log, job: &Job) -> usize {
    match job {
        Job::Trace { plan, at, group, .. } => plan.get(*at)
            .and_then(|p| log.points.packets.items(p.packet as usize).get(*group))
            .map_or(400, |g| g.len as usize),
        _ => 400,
    }
}

/// One scan to pool: its packet and what [`Source`] adds.
#[derive(Clone, Copy)]
struct Pooled {
    packet: u32,
    place: Relative,
    back: Relative,
    weight: f64,
    trail: bool,
}

/// The road behind the car, past the raster's end, comes from scans taken
/// on the way: the last one before each mark. Marks stand still on the
/// ground, so successive fits pool the same scans.
const TRAIL: usize = 3;
const MARK: f64 = 14.0;
/// The closest one is at least this far back.
const NEAREST: f64 = 10.0;

/// The scans one fit pools, newest first, then those of the trail.
fn plan(tl: &Timeline, key: &Key) -> Vec<Pooled> {
    let scan = *tl.scan(key);
    let pooled = |s: &ScanRef, packet, weight, trail| Pooled {
        packet,
        place: relative(s.pose.as_ref(), scan.pose.as_ref()),
        back: relative(scan.pose.as_ref(), s.pose.as_ref()),
        weight,
        trail,
    };
    let (mut out, mut trail) = (vec![], vec![]);
    let mut last = f64::INFINITY;
    let mut mark = scan.pose.map(|p| ((p.meters - NEAREST) / MARK).floor() * MARK);
    for s in tl.scans[..=key.first as usize].iter().rev().take(900) {
        let recent = scan.time - s.time <= WINDOW && out.len() < SCANS;
        if let Some(packet) = s.points {
            if recent && last - s.time >= SPACING {
                last = s.time;
                out.push(pooled(s, packet, 0.88f64.powi(out.len() as i32), false));
            }
            if let (Some(m), Some(p)) = (mark, s.pose) {
                if p.meters <= m {
                    trail.push(pooled(s, packet, 0.6, true));
                    mark = Some(((p.meters / MARK).ceil() - 1.0) * MARK).filter(|_| trail.len() < TRAIL);
                }
            }
        }
        if s.gap || s.pose.is_none() || (!recent && mark.is_none()) {
            break;
        }
    }
    // A slow car's recent scans can include a mark's.
    trail.retain(|t| !out.iter().any(|o| o.packet == t.packet));
    out.extend(trail);
    out
}

impl LaneHistory {
    /// The fit of a scan, once `advance` has completed it.
    pub fn ready(&mut self, tl: &Timeline, key: &Key) -> Option<Rc<Fitted>> {
        recall(&mut self.fitted, &id(tl, key))
    }

    /// Works toward the fit of `key` for about `budget` samples. Returns
    /// whether it is ready.
    pub fn advance(&mut self, log: &Log, tl: &Timeline, key: &Key, budget: usize) -> bool {
        let goal = id(tl, key);
        let mut spent = 0;
        while !self.fitted.iter().any(|(i, _)| *i == goal) {
            if spent >= budget {
                return false;
            }
            // Another scan replaces the one under way.
            let job = match self.job.take() {
                Some((i, job)) if i == goal => job,
                _ => Job::Trace { plan: plan(tl, key), at: 0, group: 0, lines: vec![] },
            };
            // Start a long step on a fresh frame.
            if spent > 0 && size(log, &job).saturating_add(spent) > budget {
                self.job = Some((goal, job));
                return false;
            }
            let (work, next) = self.step(log, job);
            spent += work;
            match next {
                Ok(job) => self.job = Some((goal, job)),
                Err(fitted) => keep(&mut self.fitted, (goal, Rc::new(fitted)), FITTED),
            }
        }
        true
    }

    fn step(&mut self, log: &Log, job: Job) -> (usize, Result<Job, Fitted>) {
        match job {
            Job::Trace { plan, mut at, group, mut lines } => {
                while plan.get(at).is_some_and(|p| recall(&mut self.traced, &p.packet).is_some()) {
                    at += 1;
                }
                let Some(&Pooled { packet, .. }) = plan.get(at) else {
                    let sources = plan.iter().filter_map(|&Pooled { packet, place, back, weight, trail }| {
                        Some(Source { scan: recall(&mut self.traced, &packet)?, place, back, weight, trail })
                    });
                    return (0, Ok(Job::Fit(Fitting::new(sources.collect()))));
                };
                let groups = log.points.packets.items(packet as usize);
                if group == groups.len() {
                    keep(&mut self.traced, (packet, Rc::new(Traced::new(&lines))), TRACED);
                    return (lines.len(), Ok(Job::Trace { plan, at: at + 1, group: 0, lines: vec![] }));
                }
                let g = &groups[group];
                let points = log.points.points(g);
                lines.extend(trace_lines([(g.kind, g.color, points)]));
                (points.len(), Ok(Job::Trace { plan, at, group: group + 1, lines }))
            }
            Job::Fit(mut fitting) => match fitting.step() {
                (work, Some(curves)) => (work, Ok(Job::Index(curves))),
                (work, None) => (work, Ok(Job::Fit(fitting))),
            },
            Job::Index(curves) => (curves.iter().map(Vec::len).sum::<usize>() / 2, Err(Fitted::new(curves))),
        }
    }

    /// The packets one fit pools and where they lie.
    #[cfg(test)]
    pub fn pooled(tl: &Timeline, key: &Key) -> Vec<(u32, Relative)> {
        plan(tl, key).iter().map(|p| (p.packet, p.place)).collect()
    }

    /// Fits anew and reports every step: its stage, size and milliseconds.
    #[cfg(test)]
    pub fn steps(&mut self, log: &Log, tl: &Timeline, key: &Key, mut seen: impl FnMut(&'static str, usize, f64)) {
        let mut job = Job::Trace { plan: plan(tl, key), at: 0, group: 0, lines: vec![] };
        loop {
            let name = match &job {
                Job::Trace { .. } => "trace group",
                Job::Fit(f) => f.name(),
                Job::Index(_) => "index",
            };
            let started = std::time::Instant::now();
            let (units, next) = self.step(log, job);
            seen(name, units, started.elapsed().as_secs_f64() * 1e3);
            match next {
                Ok(next) => job = next,
                Err(_) => return,
            }
        }
    }

    /// The whole fit at once.
    #[cfg(test)]
    pub fn fit(&mut self, log: &Log, tl: &Timeline, key: &Key) -> Rc<Fitted> {
        self.advance(log, tl, key, usize::MAX);
        self.ready(tl, key).unwrap()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::terrain::tests::recording;
    use crate::log::{BevPoint, PointGroup};

    #[test]
    fn small_steps_reach_the_same_fit() {
        // Two solid lines beside a car at 13 m/s.
        let mut log = recording(&(0..12).map(|i| f64::from(i) * 2.6).collect::<Vec<_>>());
        for i in 0..12 {
            for y in [180, -180] {
                let start = log.points.points.len() as u32;
                for k in 0..150 {
                    log.points.points.push(BevPoint { x: k * 33 - 1000, y, direction: 0, score: 0 });
                }
                log.points.packets.stage(PointGroup { kind: 12, color: 1, start, len: 150 }).unwrap();
            }
            log.points.packets.commit(f64::from(i) * 0.2 + 0.16, ());
        }
        let tl = Timeline::new(&log);
        let key = tl.keys[9];
        let mut stepped = LaneHistory::default();
        let frames = (0..200).position(|_| stepped.advance(&log, &tl, &key, 200)).expect("completes");
        assert!(frames > 0);
        let lines = stepped.ready(&tl, &key).unwrap();
        assert!(LaneHistory::default().fit(&log, &tl, &key).curves == lines.curves);
        assert_eq!(lines.curves.len(), 2);
        assert!(lines.curves.iter().flatten().all(|n| (n.p[0].abs() - 1.8).abs() < 0.01));
    }
}
