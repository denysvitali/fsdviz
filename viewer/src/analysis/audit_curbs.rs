//! Probe the live roadside before map corrections and GPU shading. The
//! renderer blends two remembered outlines. Measure their weighted position
//! across fixed normal sections, never distances to the moving car.
use super::barriers::memory::{Memory, Roadside, EASE};
use super::pose::{display_pose, poses_at, PoseSample};
use crate::log::Log;
use glam::DVec2;
use serde_json::{json, Value};
use std::rc::Rc;

const CHANGE: f64 = 0.5;
const REACH: f64 = 2.0;

#[derive(Default)]
pub struct Curbs {
    probes: Vec<Probe>,
    last: Option<f64>,
    frames: usize,
    comparisons: usize,
    peak: f64,
    peak_time: Option<f64>,
    jumps: Vec<f64>,
    reversals: Vec<f64>,
    traces: Vec<Value>,
    peak_trace: Option<Value>,
}

struct Probe {
    // East and south in the chained local pose frame, as in outline::Lip.
    at: DVec2,
    tangent: DVec2,
    offset: f64,
    low: f64,
    high: f64,
    direction: i8,
    samples: Vec<[f64; 2]>,
}

type States = [Option<(Rc<Roadside>, f32)>; 2];

fn edges(side: &Roadside) -> impl Iterator<Item = (DVec2, DVec2)> + '_ {
    let origin = DVec2::new(side.origin.east, -side.origin.north);
    side.outline.lines.iter().flat_map(|line| line.windows(2))
        .filter(|pair| pair.iter().all(|p| p.sure >= 0.5 && p.height <= 0.3))
        .map(move |pair| (origin + pair[0].at.as_dvec2(), origin + pair[1].at.as_dvec2()))
}

impl Probe {
    // Intersect the same normal with a similarly oriented segment, ignoring
    // the other side of islands. Resampling along a line costs no motion.
    fn sample(&self, states: &States) -> Option<f64> {
        let mut sum = 0.;
        let mut weight = 0.;
        for (side, alpha) in states.iter().flatten() {
            let closest = edges(side).filter_map(|(a, b)| {
                let d = b - a;
                let along = d.dot(self.tangent);
                if along <= 0.8 * d.length() { return None; }
                let t = (self.at - a).dot(self.tangent) / along;
                if !(0. ..=1.).contains(&t) { return None; }
                let offset = self.tangent.perp_dot(a + d * t - self.at);
                (offset.abs() <= REACH).then_some(offset)
            }).min_by(|a, b| (a - self.offset).abs().total_cmp(&(b - self.offset).abs()));
            if let Some(x) = closest {
                weight += f64::from(*alpha);
                sum += x * f64::from(*alpha);
            }
        }
        (weight >= 0.5).then(|| sum / weight)
    }

    // Hysteresis counts a slow back-and-forth even when every step is
    // small. A single monotone correction never counts as a reversal.
    fn moved(&mut self, x: f64) -> bool {
        self.offset = x;
        self.low = self.low.min(x);
        self.high = self.high.max(x);
        let previous = self.direction;
        if x - self.low >= CHANGE {
            self.direction = 1;
            self.low = x;
        } else if self.high - x >= CHANGE {
            self.direction = -1;
            self.high = x;
        }
        previous != 0 && previous != self.direction
    }
}

impl Curbs {
    pub fn push(&mut self, log: &Log, time: f64, memory: &mut Memory) {
        let poses = poses_at(&log.poses, &log.route, time);
        let Some(car) = display_pose(log, poses, time, false) else {
            self.probes.clear();
            return;
        };
        if self.last == Some(time) { return; }
        if self.last.replace(time).is_some_and(|t| {
            time < t || time - t > 0.15 || log.poses.iter().rev().take_while(|p| p.time > t).any(|p| p.gap)
        }) {
            self.probes.clear();
        }
        memory.follow(log, time);
        self.frame(time, car, memory.at(time, EASE));
    }

    fn frame(&mut self, time: f64, car: PoseSample, states: States) {
        let near = |p: DVec2| {
            let [x, z] = car.to_scene([p.x, -p.y]);
            x.abs() <= 14. && (-30. ..=3.).contains(&z)
        };
        let mut peak: f64 = 0.;
        let mut retained = 0;
        let mut jump = None;
        let mut turn = None;
        self.probes.retain_mut(|probe| {
            if !near(probe.at) { return false; }
            let Some(x) = probe.sample(&states) else { return false };
            self.comparisons += 1;
            let step = (probe.offset - x).abs();
            let back = probe.moved(x);
            probe.samples.push([time, x]);
            if step > peak { jump = Some(retained); }
            if back && turn.is_none() { turn = Some(retained); }
            peak = peak.max(step);
            retained += 1;
            true
        });
        // The largest jump and the first reversal can be on different
        // edges. Capture each section once, through the event only.
        // Keep the peak even below the flag threshold for comparisons.
        if peak > self.peak { self.peak_trace = None; }
        let jump = jump.filter(|_| peak >= CHANGE || peak > self.peak);
        for i in jump.into_iter().chain(turn.filter(|&i| Some(i) != jump)) {
            let p = &self.probes[i];
            let point = p.at + p.tangent.perp() * p.offset;
            let [right, behind] = car.to_scene([point.x, -point.y]);
            let step = (p.offset - p.samples[p.samples.len() - 2][1]).abs();
            let trace = json!({
                "time_s": time, "right_m": right, "ahead_m": -behind,
                "reversal": turn == Some(i), "step_m": step, "samples": p.samples,
            });
            if step >= CHANGE || turn == Some(i) {
                self.traces.push(trace);
            } else {
                self.peak_trace = Some(trace);
            }
        }
        if peak > self.peak {
            self.peak = peak;
            self.peak_time = Some(time);
        }
        if peak >= CHANGE { self.jumps.push(time); }
        if turn.is_some() { self.reversals.push(time); }

        // Add sections as the car drives into view. Initialise at the
        // blended position so a probe born mid-transition has no fake jump.
        for (side, _) in states.iter().flatten().filter(|(_, w)| *w >= 0.5) {
            for (a, b) in edges(side) {
                let at = (a + b) * 0.5;
                if !near(at) || self.probes.iter().any(|p| p.at.distance_squared(at) < 4.) { continue; }
                let Some(tangent) = (b - a).try_normalize() else { continue };
                let mut p = Probe { at, tangent, offset: 0., low: 0., high: 0., direction: 0, samples: vec![] };
                if let Some(x) = p.sample(&states) {
                    (p.offset, p.low, p.high) = (x, x, x);
                    p.samples.push([time, x]);
                    self.probes.push(p);
                }
            }
        }
        self.frames += usize::from(!self.probes.is_empty());
    }

    pub fn finish(mut self) -> Value {
        self.traces.extend(self.peak_trace);
        json!({
            "traces": self.traces,
            "frames": self.frames, "comparisons": self.comparisons,
            "peak_m": (self.comparisons > 0).then_some(self.peak), "peak_time_s": self.peak_time,
            "jumps": self.jumps.len(), "jump_times_s": self.jumps,
            "reversals": self.reversals.len(), "reversal_times_s": self.reversals,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::barriers::{memory::test_roadside, outline::{Lip, Outline}};
    use glam::Vec2;

    fn edge(x: f32, shift: f32) -> Rc<Roadside> {
        let line = [0., -12. + shift * 0.5, -24.].map(|y| Lip { at: Vec2::new(x - shift, y), sure: 1., kerb: 1., ..Lip::default() });
        let origin = PoseSample { east: shift.into(), ..PoseSample::default() };
        Rc::new(test_roadside(origin, Outline { lines: vec![line.to_vec()], ..Outline::default() }))
    }

    #[test]
    fn moving_car_grid_and_resampling_do_not_move_a_stationary_edge() {
        let mut c = Curbs::default();
        for i in 0..10 {
            let pose = PoseSample { heading: std::f64::consts::FRAC_PI_2 + 0.01 * i as f64, north: i as f64, ..PoseSample::default() };
            c.frame(i as f64 * 0.1, pose, [None, Some((edge(4., i as f32), 1.))]);
        }
        assert!(c.comparisons > 0);
        assert_eq!(c.peak, 0.);
    }

    #[test]
    fn small_steps_keep_one_peak_without_a_flag() {
        let mut c = Curbs::default();
        for (i, x) in [4., 4.1, 4.4, 4.5].into_iter().enumerate() {
            c.frame(i as f64 * 0.1, PoseSample { heading: std::f64::consts::FRAC_PI_2, ..PoseSample::default() }, [None, Some((edge(x, 0.), 1.))]);
        }
        let summary = c.finish();
        assert_eq!(summary["jumps"], 0);
        assert_eq!(summary["traces"].as_array().unwrap().len(), 1);
        assert_eq!(summary["traces"][0]["time_s"], 0.2);
    }

    #[test]
    fn an_eased_move_is_no_jump_but_a_snap_is() {
        let car = PoseSample { heading: std::f64::consts::FRAC_PI_2, ..PoseSample::default() };
        let play = |hz: f64, ease: f64| {
            let mut c = Curbs::default();
            for i in 0..=(hz * 0.5) as i32 {
                let t = f64::from(i) / hz;
                let w = ((t - 0.1) / ease).clamp(0., 1.) as f32;
                c.frame(t, car, [Some((edge(4., 0.), 1. - w)), Some((edge(5.5, 0.), w))]);
            }
            (c.jumps.len(), c.peak)
        };
        // A metre and a half over one scan interval, as the audit steps and
        // as it once did.
        let (jumps, peak) = play(60., EASE);
        assert!(jumps == 0 && peak < 0.2, "{jumps} {peak}");
        assert!(play(10., EASE).0 > 0);
        // Without the ease it is one, at any rate.
        assert_eq!(play(60., 1e-6), (1, 1.5));
    }

    #[test]
    fn gradual_reversal_jump_then_gap() {
        let car = PoseSample { heading: std::f64::consts::FRAC_PI_2, ..PoseSample::default() };
        let mut c = Curbs::default();
        for (i, w) in [0., 0.25, 0.5, 0.75, 1., 0.75, 0.5, 1.].into_iter().enumerate() {
            c.frame(i as f64 * 0.1, car, [Some((edge(4., 0.), 1. - w)), Some((edge(5., 0.), w))]);
        }
        c.frame(0.8, car, [None, None]);
        c.frame(0.9, car, [None, Some((edge(4., 0.), 1.))]);
        assert_eq!(c.frames, 9);
        assert_eq!(c.jumps.len(), 1);
        assert_eq!(c.reversals.len(), 2);
        assert_eq!(c.peak, 0.5);
        let event = &c.traces[0];
        assert_eq!(event["reversal"], true);
        assert!((event["right_m"].as_f64().unwrap() - 4.5).abs() < 1e-8);
        let samples = event["samples"].as_array().unwrap();
        assert_eq!(samples.len(), 7);
        assert_eq!(samples[0][1], 0.);
        assert_eq!(samples[6][1].as_f64().unwrap().abs(), 0.5);
        assert!(c.traces.iter().all(|e| e["time_s"].as_f64().unwrap() < 0.8));
        assert!(Curbs::default().finish()["peak_m"].is_null());
    }
}
