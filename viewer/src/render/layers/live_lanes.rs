//! Lane paint at the live edge. One scan's trace wanders by centimetres and
//! its lines come and go, so each new scan is pooled with those before it
//! (`analysis::lane_history`), as in a recording's laid road. Only scans
//! already taken count. A new fit eases in over the last one.
use crate::analysis::lane_history::{Fitted, LaneHistory};
use crate::analysis::pose::{relative, PoseSample};
use crate::analysis::terrain::{smoothstep, Key, Timeline};
use crate::log::model::Log;
use std::rc::Rc;

/// Samples per 60 Hz frame, about 0.7 ms on a desktop core.
const PIECE: usize = 2600;
/// Seconds in which a new fit takes over: about a scan interval.
const EASE: f64 = 0.18;
/// Lines of a scan taken this far back say nothing about the road here.
const STALE: f64 = 25.;

/// At slower rates a fixed slice per frame leaves the visible fit several
/// scans behind at busy junctions. Keep the same work per second from
/// 20 to 60 Hz. Cap a single frame even after a long pause or a gap.
fn budget(dt: f64) -> usize {
    (PIECE as f64 * (dt * 60.).clamp(1., 3.)).round() as usize
}

/// Fits agree to a few centimetres, less so far ahead. Farther off is
/// another line, such as the one it parts from.
pub fn same(p: [f64; 2]) -> f64 {
    0.25 + 0.008 * p[0].hypot(p[1])
}

#[derive(Clone)]
pub struct Fit {
    pub curves: Rc<Fitted>,
    pub origin: PoseSample,
    /// None once the live window it belongs to was replaced.
    pub key: Option<Key>,
    /// When it was first drawn.
    since: f64,
}

#[derive(Default)]
pub struct LiveLanes {
    history: LaneHistory,
    last_frame: Option<f64>,
    /// The scan being fitted. Newer ones wait until it is done, or a slow
    /// frame rate would never finish one.
    goal: Option<Key>,
    shown: Option<Fit>,
    before: Option<Fit>,
}

impl LiveLanes {
    /// Packets were renumbered. What is drawn stays until the next fit.
    pub fn reset_history(&mut self) {
        (self.history, self.goal, self.last_frame) = (Default::default(), None, None);
        for fit in self.shown.iter_mut().chain(&mut self.before) { fit.key = None; }
    }

    /// Works towards the newest scan's lines. Returns those to draw now and
    /// whether they are new, or None where there are none for this place.
    pub fn follow(&mut self, log: &Log, tl: &Timeline, newest: &Key, pose: &PoseSample, time: f64, playing: bool) -> Option<(&Fit, bool)> {
        let dt = time - self.last_frame.replace(time).unwrap_or(time);
        let near = |f: &Fit| f.since <= time && f.origin.time <= time && time - f.since < 5.
            && (f.origin.east - pose.east).hypot(f.origin.north - pose.north) < STALE;
        self.shown = self.shown.take().filter(near);
        self.before = self.before.take().filter(near);
        let scan = |k: &Key| tl.scan(k);
        let done = self.shown.as_ref().is_some_and(|f| f.origin.time == scan(newest).pose.map_or(f64::NAN, |p| p.time));
        let mut new = false;
        if !done && scan(newest).points.is_some() {
            // A key's number changes with its average, its first scan doesn't.
            let known = self.goal.and_then(|g| tl.keys.iter().rev().take(12).find(|k| k.first == g.first && k.time == g.time)).copied();
            let goal = known.filter(|_| playing && self.shown.is_some()).unwrap_or(*newest);
            self.goal = Some(goal);
            let slice = if playing && self.shown.is_some() { budget(dt) } else { usize::MAX };
            // After a late scan two fits can come at once. Cutting the first
            // ease short would snap what it has only half drawn.
            let settled = !playing || self.left(time) < 0.05;
            if self.history.advance(log, tl, &goal, slice) && settled {
                self.goal = None;
                if let (Some(curves), Some(origin)) = (self.history.ready(tl, &goal), scan(&goal).pose) {
                    // Paused, show the result and not the way there.
                    let since = if playing { time } else { time - EASE };
                    self.before = self.shown.replace(Fit { curves, origin, key: Some(goal), since });
                    new = true;
                }
            }
        }
        self.shown.as_ref().map(|f| (f, new))
    }

    /// The curves uploaded for the front paint slot.
    pub fn shown(&self) -> Option<&Fit> {
        self.shown.as_ref()
    }

    /// The fit drawn before, to start from.
    pub fn before(&self) -> Option<&Fit> {
        self.before.as_ref()
    }

    /// How much of the last fit's shape is left.
    pub fn left(&self, time: f64) -> f64 {
        self.shown.as_ref().filter(|_| self.before.is_some()).map_or(0., |f| 1. - smoothstep(time - f.since, 0., EASE))
    }
}

impl Fit {
    /// How far each end of a stroke lies from the same line of an `older`
    /// fit, or None where that had no such line.
    pub fn shift(&self, older: &Fit, p: [f64; 2], normal: [f64; 2]) -> Option<f64> {
        let r = relative(Some(&self.origin), Some(&older.origin));
        let dir = [-normal[1], normal[0]];
        older.curves.at(crate::analysis::lane_fit::moved(&r, p), crate::analysis::lane_fit::turned(&r, dir), same(p))
            .filter(|&(_, alpha)| alpha > 0.3).map(|(d, _)| d)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::terrain::tests::recording;
    use crate::log::{BevPoint, PointGroup};

    #[test]
    fn slower_frames_keep_up_without_a_burst_after_a_gap() {
        for hz in [20, 24, 30, 40, 60] {
            assert_eq!(hz * budget(1. / hz as f64), 60 * PIECE);
        }
        assert_eq!(budget(1. / 120.), PIECE);
        assert_eq!(budget(0.), PIECE);
        assert_eq!(budget(-4.), PIECE);
        assert_eq!(budget(4.), 3 * PIECE);
    }

    #[test]
    fn a_fit_right_after_a_late_one_waits_for_its_ease() {
        use crate::analysis::terrain::tests::{push_raster, raster};
        use crate::analysis::route::add_pose;
        let mut log = Log::default();
        for i in 0..24 {
            let t = f64::from(i) * 0.2;
            add_pose(&mut log.poses, t, 0, 2.6 * i as f32, 0., 0.);
            // Every third scan is late, and the next on its heels.
            let received = t + if i % 3 == 1 { 0.3 } else { 0.16 };
            push_raster(&mut log, received, &raster(i as u8, None), None);
            let start = log.points.points.len() as u32;
            for k in 0..150 { log.points.points.push(BevPoint { x: k * 33 - 1000, y: 180, direction: 0, score: 0 }); }
            log.points.packets.stage(PointGroup { kind: 12, color: 1, start, len: 150 }).unwrap();
            log.points.packets.commit(received, ());
        }
        let (mut lanes, mut tl, mut since) = (LiveLanes::default(), Timeline::default(), vec![]);
        for frame in 0..240 {
            let time = f64::from(frame) * 0.02;
            tl.update_at(&log, time);
            let (Some(newest), Some(pose)) = (tl.keys.last().copied(), crate::analysis::pose::pose_at(&log.poses, time)) else { continue };
            if lanes.follow(&log, &tl, &newest, &pose, time, true).is_some_and(|(_, new)| new) { since.push(time); }
        }
        assert!(since.len() > 15, "{since:?}");
        assert!(since.windows(2).all(|w| w[1] - w[0] > 0.15), "{since:?}");
        // It never falls behind for longer than one ease.
        assert!(lanes.shown().unwrap().origin.time >= tl.scan(tl.keys.last().unwrap()).time - 0.21);
    }

    #[test]
    fn a_line_holds_still_while_its_traces_wander() {
        let mut log = recording(&(0..24).map(|i| f64::from(i) * 2.6).collect::<Vec<_>>());
        let off = |i: i32| ((f64::from(i) * 12.9898).sin() * 9.).round() as i16;
        for i in 0..24 {
            let start = log.points.points.len() as u32;
            for k in 0..150 { log.points.points.push(BevPoint { x: k * 33 - 1000, y: 180 + off(i), direction: 0, score: 0 }); }
            log.points.packets.stage(PointGroup { kind: 12, color: 1, start, len: 150 }).unwrap();
            log.points.packets.commit(f64::from(i) * 0.2 + 0.16, ());
        }
        let mut lanes = LiveLanes::default();
        let (mut tl, mut seen) = (Timeline::default(), Vec::<f64>::new());
        for frame in 0..240 {
            let time = f64::from(frame) * 0.02;
            tl.update_at(&log, time);
            let (Some(newest), Some(pose)) = (tl.keys.last().copied(), crate::analysis::pose::pose_at(&log.poses, time)) else { continue };
            // What is drawn at 10 m, as the shader blends it.
            if lanes.follow(&log, &tl, &newest, &pose, time, true).is_none() { continue; }
            let (left, before) = (lanes.left(time), lanes.before().cloned());
            let fit = lanes.shown.clone().unwrap();
            let Some(n) = fit.curves.curves.first().and_then(|c| c.iter().min_by(|a, b| (a.p[1] + 10.).abs().total_cmp(&(b.p[1] + 10.).abs()))) else { continue };
            let shift = before.and_then(|b| fit.shift(&b, n.p, [n.dir[1], -n.dir[0]])).unwrap_or(0.);
            if time > 2. { seen.push(n.p[0] + n.dir[1] * shift * left); }
        }
        let (lo, hi) = seen.iter().fold((9f64, -9f64), |(l, h), v| (l.min(*v), h.max(*v)));
        // The traces are up to 18 cm apart.
        assert!(seen.len() > 80 && hi - lo < 0.16 && (lo + 1.8).abs().max((hi + 1.8).abs()) < 0.09, "{} {lo} {hi}", seen.len());
        // And nothing jumps from one frame to the next.
        assert!(seen.windows(2).all(|w| (w[1] - w[0]).abs() < 0.025));
    }
}
