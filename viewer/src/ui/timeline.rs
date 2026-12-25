//! Footer timeline and playback math (Replay.tsx).
use crate::analysis::autopilot::Span;
use crate::log::model::Stream;
use crate::render::trace::Slowest;

/// Bins across the speed chart (`viewBox="0 0 799 40"`).
const BINS: usize = 800;

/// Rebin exactly when a growing drive changes the chart scale. Most
/// completed groups fall entirely inside one pixel on long recordings.
#[derive(Default)]
pub(crate) struct SpeedChart {
    peaks: Vec<f32>,
}

impl SpeedChart {
    pub fn graph(&mut self, speed: &Stream<f32>, duration: f64) -> String {
        const GROUP: usize = 16;
        let mut bins = [-1f32; BINS];
        let span = if duration > 0. { duration } else { 1. };
        let bin = |i| ((speed.time(i) * (BINS - 1) as f64) / span).floor();
        let mut add = |i: f64, v: f32| {
            if (0.0..BINS as f64).contains(&i) {
                let b = &mut bins[i as usize];
                *b = b.max(v);
            }
        };
        for start in (0..speed.len()).step_by(GROUP) {
            let end = (start + GROUP).min(speed.len());
            if end - start == GROUP {
                if start / GROUP == self.peaks.len() {
                    self.peaks.push((start..end).fold(0f32, |v, i| v.max(speed.value(i).abs())));
                }
                let first = bin(start);
                if first == bin(end - 1) {
                    add(first, self.peaks[start / GROUP]);
                    continue;
                }
            }
            for i in start..end {
                add(bin(i), speed.value(i).abs());
            }
        }
        points(&bins)
    }
}

/// Empty bins correspond to missing samples.
fn points(bins: &[f32; BINS]) -> String {
    let max = bins.iter().copied().fold(1f32, f32::max);
    use std::fmt::Write;
    let mut out = String::with_capacity(10 * BINS);
    for (i, &v) in bins.iter().enumerate() {
        if v >= 0.0 {
            if !out.is_empty() {
                out.push(' ');
            }
            write!(out, "{i},{:.2}", 38.0 - v * 36.0 / max).unwrap();
        }
    }
    out
}

/// Traffic-light approaches for the timeline, from (time, a light 0–60 m
/// ahead) per signal update: runs closer than 0.5 s join, flickers under
/// 0.4 s drop, and approaches within 5 s merge.
#[derive(Default)]
pub(crate) struct Approaches {
    pub packets: usize,
    current: Option<Span>,
    pub merged: Vec<Span>,
}

impl Approaches {
    pub fn extend(&mut self, updates: impl IntoIterator<Item = (f64, bool)>) {
        for (time, ahead) in updates {
            self.packets += 1;
            if !ahead { continue; }
            let run = match self.current.as_mut() {
                Some(r) if time - r.end < 0.5 => r,
                _ => self.current.insert(Span { start: time, end: time }),
            };
            run.end = time;
            if time - run.start < 0.4 { continue; }
            match self.merged.last_mut() {
                Some(last) if run.start - last.end < 5. => last.end = time,
                _ => self.merged.push(*run),
            }
        }
    }
}

/// Previous/next speed update from `time`, or a 1/30 s step without one.
pub fn step(speed: &Stream<f32>, time: f64, direction: f64) -> f64 {
    let at = speed.index_at(time);
    let entry = if direction > 0.0 {
        Some(at.map_or(0, |i| i + 1)).filter(|&i| i < speed.len())
    } else {
        // Equal times step back past the playhead.
        let mut i = at;
        while let Some(j) = i.filter(|&j| speed.time(j) >= time) {
            i = j.checked_sub(1);
        }
        i
    };
    entry.map_or(time + direction / 30.0, |i| speed.time(i))
}

/// Position on the timeline as a CSS percentage.
pub fn percent(t: f64, duration: f64) -> f64 {
    100.0 * t / if duration > 0.0 { duration } else { 1.0 }
}

/// Where the playhead shows. During playback it holds until `t` is a visible
/// step from `shown`: moving it repaints the whole chart.
pub fn playhead(shown: Option<f64>, t: f64, duration: f64, playing: bool) -> f64 {
    const STEP: f64 = 1. / 5000.;
    shown.filter(|s| playing && (t - s).abs() < duration * STEP).unwrap_or(t)
}

/// A paused replay can be sitting at the first junction while the decoder
/// adds miles of road. Refresh its layer caches on substantial growth, as
/// for registering the map. Always use the latest data when reading stops.
#[cfg(any(test, target_arch = "wasm32"))]
#[derive(Default)]
pub(crate) struct FileUpdates {
    shown: u64,
    latest: u64,
    changed: f64,
}

#[cfg(any(test, target_arch = "wasm32"))]
impl FileUpdates {
    /// `ahead` is the lead in seconds while paused in a file still loading.
    /// Time, camera, map and asset changes still update independently.
    pub fn revision(&mut self, now: f64, records: u64, ahead: f64) -> u64 {
        if records != self.latest {
            self.latest = records;
            self.changed = now;
        }
        // Near the loading edge, new packets can still fill in the scene.
        let grew = records >= self.shown.saturating_add(self.shown / 2);
        if ahead < 10. || records < self.shown || grew || now - self.changed >= 500. {
            self.shown = records;
        }
        self.shown
    }
}

/// Turns Fast rendering on when a replay keeps stalling, once: a manual
/// switch back to Full stays. Measures the time between actual draws.
#[derive(Default)]
pub struct Playback {
    last: Option<f64>,
    /// Time lost to slow frames. Smooth playback works it off.
    stalled: f64,
    fell_back: bool,
}

impl Playback {
    /// At four frames per second the regular adaptive budget may take
    /// several seconds to react.
    const SLOW_MS: f64 = 250.;
    /// The most one frame counts. New shaders or a new part of the map can
    /// hold one up for seconds on hardware that then runs at full speed.
    const HITCH_MS: f64 = 1000.;
    const STALLED_MS: f64 = 3000.;
    const STUCK_MS: f64 = 6000.;

    pub fn elapsed(ms: f64) -> f64 {
        ms.clamp(0., Self::SLOW_MS) / 1000.
    }

    pub fn reset(&mut self) {
        *self = Self { fell_back: self.fell_back, ..Self::default() };
    }

    /// Chromium can stop delivering animation callbacks when graphics
    /// work backs up. A separate timer still runs while the tab is visible.
    pub fn check(&mut self, now: f64) -> bool {
        let last = *self.last.get_or_insert(now);
        self.fall_back(now - last >= Self::STUCK_MS)
    }

    /// True only on the transition to Fast rendering.
    pub fn drawn(&mut self, now: f64) -> bool {
        let gap = self.last.replace(now).map_or(0., |last| now - last);
        self.stalled = if gap < Self::SLOW_MS { (self.stalled - gap).max(0.) } else { self.stalled + gap.min(Self::HITCH_MS) };
        self.fall_back(self.stalled >= Self::STALLED_MS)
    }

    fn fall_back(&mut self, slow: bool) -> bool {
        slow && !std::mem::replace(&mut self.fell_back, true)
    }
}

/// Which graphics the scene runs on. A browser can take the GPU away (its
/// process crashed, the driver reset, memory ran out) and a WebGPU
/// completion can fail to arrive. Each recovery needs a fresh canvas.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Graphics {
    /// Canvases replaced so far.
    pub restarts: u32,
    /// Only WebGL2 from here on, which has no such completion.
    pub webgl: bool,
    lost: Option<f64>,
}

impl Graphics {
    /// A second loss this soon means the same graphics won't last.
    const AGAIN_MS: f64 = 60_000.;

    /// After losing the GPU: the same graphics once more, then WebGL2,
    /// then None. Losses far apart each start over.
    pub fn lost(self, now: f64) -> Option<Self> {
        let again = self.lost.is_some_and(|t| now - t < Self::AGAIN_MS);
        (!(again && self.webgl)).then_some(Self { restarts: self.restarts + 1, webgl: self.webgl || again, lost: Some(now) })
    }

    /// After a continuous wait in the foreground for one WebGPU frame.
    pub fn stalled(self, pending_ms: f64) -> Option<Self> {
        (!self.webgl && pending_ms >= 10_000.).then_some(Self { restarts: self.restarts + 1, webgl: true, ..self })
    }
}

/// WebGPU frames submitted and not yet finished. A frame takes the main
/// thread, then the browser's GPU process, then the GPU, so the next ones
/// start while the last is still on its way. But the browser accepts frames
/// faster than a slow GPU draws them, and they all still have to run after
/// a switch to Fast: what waits for the GPU stays under `AHEAD_MS`.
pub struct InFlight {
    submitted: std::collections::VecDeque<f64>,
    finished: f64,
    /// How long the last two took, each from its submission or from the
    /// frame before it, whichever came later. The page may only hear of a
    /// frame after some long work of its own, which delays one, not two.
    costs: [f64; 2],
    behind: bool,
}

impl Default for InFlight {
    fn default() -> Self {
        Self { submitted: Default::default(), finished: 0., costs: [f64::INFINITY; 2], behind: false }
    }
}

impl InFlight {
    const MAX: usize = 3;
    /// Leaves room for two that each seem to take a 60 Hz refresh, as they
    /// do when the page is too busy to hear of them any sooner.
    const AHEAD_MS: f64 = 40.;
    /// A GPU this slow has little of a 60 Hz refresh to spare.
    const STRAINED_MS: f64 = 12.;

    pub fn submit(&mut self, now: f64) {
        self.submitted.push_back(now);
    }

    pub fn finish(&mut self, now: f64) {
        if let Some(start) = self.since() {
            self.submitted.pop_front();
            self.costs = [now - start, self.costs[0]];
            self.finished = now;
        }
    }

    /// When the GPU turned to the frame it is drawing.
    pub fn since(&self) -> Option<f64> {
        self.submitted.front().map(|&t| t.max(self.finished))
    }

    /// Whether another frame may start.
    pub fn room(&mut self) -> bool {
        let (n, cost) = (self.submitted.len(), self.costs[0].min(self.costs[1]));
        let room = n == 0 || (n < Self::MAX && n as f64 * cost < Self::AHEAD_MS);
        self.behind |= !room && cost.is_finite() && cost > Self::STRAINED_MS;
        room
    }

    /// Whether the GPU held up the frame that now starts because it is slow
    /// frame after frame. Uploads and new shaders hold up single ones.
    pub fn take_behind(&mut self) -> bool {
        std::mem::take(&mut self.behind)
    }
}

/// Measured frames per second while playing: drawn frames over a rolling
/// two-second window, read every 500 ms.
#[derive(Clone, Debug, Default)]
pub struct FpsMeter {
    since: f64,
    read: f64,
    frames: std::collections::VecDeque<f64>,
}

impl FpsMeter {
    pub fn start(now_ms: f64) -> Self {
        FpsMeter { since: now_ms, read: now_ms, frames: Default::default() }
    }
    /// Counts an animation frame (`drew`: the scene drew); returns the rate
    /// every 500 ms.
    pub fn frame(&mut self, now_ms: f64, drew: bool) -> Option<f64> {
        if drew {
            self.frames.push_back(now_ms);
        }
        while self.frames.front().is_some_and(|&t| t <= now_ms - 2000.0) {
            self.frames.pop_front();
        }
        if now_ms - self.read < 500.0 {
            return None;
        }
        self.read = now_ms;
        let span = (now_ms - self.since).min(2000.0);
        Some(self.frames.len() as f64 * 1000.0 / span)
    }
}

/// Average drawn frames only. GPU results arrive asynchronously and may
/// take several refreshes. Expire the last sample if the driver stops reporting.
#[derive(Default)]
pub struct FrameCosts {
    cpu: (f64, usize),
    gpu: Option<(f64, f64)>,
}

impl FrameCosts {
    pub fn record(&mut self, now: f64, cpu_ms: Option<f64>, gpu_ms: Option<f64>) {
        if let Some(ms) = cpu_ms {
            self.cpu.0 += ms;
            self.cpu.1 += 1;
        }
        if let Some(ms) = gpu_ms.filter(|ms| ms.is_finite() && *ms >= 0.) {
            self.gpu = Some((now, ms));
        }
    }

    /// Names the stage behind the slowest recent frame if that missed 60 Hz.
    pub fn label(&mut self, now: f64, fps: f64, bytes: f64, slowest: Option<Slowest>) -> String {
        let time = |ms: Option<f64>| ms.map_or_else(|| "—".into(), |v| format!("{v:.1} ms"));
        let (sum, n) = std::mem::take(&mut self.cpu);
        let cpu = (n > 0).then(|| sum / n as f64);
        let gpu = self.gpu.filter(|(t, _)| now - t < 2500.).map(|(_, ms)| ms);
        let slowest = slowest.filter(|s| s.ms > 1000. / 60.).map_or_else(String::new, |s| format!(", max {:.0} {}", s.ms, s.stage));
        format!("{} · CPU {}{slowest} · GPU {} · WASM {:.0} MiB",
            fps_label(Some(fps)), time(cpu), time(gpu), bytes / 1048576.)
    }
}

/// "24", or "7.5" under 10 FPS.
pub fn fps_label(fps: Option<f64>) -> String {
    match fps {
        None => "— FPS".into(),
        Some(f) if f < 10.0 => format!("{f:.1} FPS"),
        Some(f) => format!("{f:.0} FPS"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn s(items: &[(f64, f32)]) -> Stream<f32> {
        crate::analysis::pose::test_stream(items)
    }

    #[test]
    fn paused_file_revisits_distant_data_on_growth_stall_and_completion() {
        let mut f = FileUpdates::default();
        assert_eq!(f.revision(0., 100, 12.), 100);
        assert_eq!(f.revision(20., 120, 15.), 100);
        assert_eq!(f.revision(40., 150, 16.), 150);
        assert_eq!(f.revision(60., 160, 18.), 150);
        assert_eq!(f.revision(559., 160, 18.), 150);
        assert_eq!(f.revision(560., 160, 18.), 160);
        assert_eq!(f.revision(600., 170, 19.), 160);
        assert_eq!(f.revision(601., 170, 0.), 170);
    }

    #[test]
    fn revisions_follow_the_loading_edge_and_a_replacement_file() {
        let mut f = FileUpdates::default();
        for count in 200..220 {
            assert_eq!(f.revision(0., count, 1.), count);
        }
        assert_eq!(f.revision(50., 250, 30.), 219);
        assert_eq!(f.revision(60., 125, 20.), 125);
        assert_eq!(f.revision(80., 140, 2.), 140);
    }

    #[test]
    fn playhead_skips_invisible_steps_while_playing() {
        assert_eq!(playhead(None, 5., 100., true), 5.);
        assert_eq!(playhead(Some(5.), 5.01, 100., true), 5.);
        assert_eq!(playhead(Some(5.), 5.03, 100., true), 5.03);
        assert_eq!(playhead(Some(5.), 4.9, 100., true), 4.9);
        // Pausing and seeking show the exact time.
        assert_eq!(playhead(Some(5.), 5.01, 100., false), 5.01);
    }

    #[test]
    fn graph_skips_empty_bins_and_scales_to_peak() {
        let g = SpeedChart::default().graph(&s(&[(0.0, 10.0), (10.0, -20.0)]), 10.0);
        assert_eq!(g, "0,20.00 799,2.00");
        assert_eq!(SpeedChart::default().graph(&s(&[]), 0.0), "");
    }

    #[test]
    fn changing_duration_preserves_peaks_on_both_sides_of_bin_edges() {
        let mut speed = Stream::default();
        let mut graph = SpeedChart::default();
        for i in 0..320 {
            speed.push(i as f64 / 100., -((i * 37) % 101) as f32);
            if i % 17 != 0 { continue; }
            let duration = 240. + i as f64;
            let mut expected = [-1f32; BINS];
            for (time, v) in speed.iter() {
                let k = (time * (BINS - 1) as f64 / duration) as usize;
                expected[k] = expected[k].max(v.abs());
            }
            assert_eq!(graph.graph(&speed, duration), points(&expected));
        }
    }

    #[test]
    fn lights_drop_flicker_and_merge_approaches() {
        let mut u: Vec<(f64, bool)> = (0..10).map(|i| (i as f64 * 0.1, true)).collect();
        u.push((1.5, true)); // flicker on its own
        u.extend((0..6).map(|i| (5.0 + i as f64 * 0.1, true)));
        u.push((5.6, false));
        u.extend((0..6).map(|i| (20.0 + i as f64 * 0.1, true)));
        let mut lights = Approaches::default();
        for update in u { lights.extend([update]); }
        let l = lights.merged;
        assert_eq!(l.len(), 2);
        assert_eq!(l[0].start, 0.0);
        assert!((l[0].end - 5.5).abs() < 1e-9);
        assert_eq!(l[1].start, 20.0);
    }

    #[test]
    fn steps_between_updates() {
        let sp = s(&[(1.0, 0.0), (2.0, 0.0)]);
        assert_eq!(step(&sp, 1.5, 1.0), 2.0);
        assert_eq!(step(&sp, 1.5, -1.0), 1.0);
        assert_eq!(step(&sp, 2.0, -1.0), 1.0);
        assert_eq!(step(&sp, 0.0, 1.0), 1.0);
        assert!((step(&sp, 1.0, -1.0) - (1.0 - 1.0 / 30.0)).abs() < 1e-9);
        assert!((step(&sp, 3.0, 1.0) - (3.0 + 1.0 / 30.0)).abs() < 1e-9);
        assert_eq!(percent(5.0, 0.0), 500.0);
    }

    #[test]
    fn replay_recovers_from_repeated_stalls_without_skipping_seconds_or_flapping() {
        let mut p = Playback::default();
        assert_eq!(Playback::elapsed(16.), 0.016);
        assert_eq!(Playback::elapsed(6700.), 0.25);
        for t in [0., 1869., 3230.] {
            assert!(!p.drawn(t));
        }
        p.reset(); // pause, hidden tab or buffering
        for t in [50_000., 51_869., 53_230.] {
            assert!(!p.drawn(t));
        }
        assert!(p.drawn(54_600.));
        p.reset();
        for t in 0..20 {
            assert!(!p.drawn(60_000. + f64::from(t) * 1000.));
        }
    }

    #[test]
    fn loading_hitches_keep_full_detail_but_steady_stalls_do_not() {
        // The fall back, if any, within ten seconds of these gaps in turn.
        let falls = |gaps: &[f64]| {
            let (mut p, mut t) = (Playback::default(), 0.);
            gaps.iter().cycle().find_map(|gap| {
                t += gap;
                (p.drawn(t) || t > 10_000.).then_some(t)
            }).filter(|&t| t <= 10_000.)
        };
        // A start: shaders, then the map, then 60 Hz.
        let mut start = vec![5000., 900., 16.7, 16.7, 400., 300., 16.7, 300.];
        start.extend([16.7; 600]);
        assert_eq!(falls(&start), None);
        // A seek every second.
        let mut seeks = vec![600.];
        seeks.extend([16.7; 40]);
        assert_eq!(falls(&seeks), None);
        for slow in [260., 650., 1500.] {
            assert!(falls(&[slow]).is_some_and(|t| t <= 6000.), "{slow}");
        }
        // Slow for most of the time counts too.
        assert!(falls(&[600., 16.7, 16.7]).is_some_and(|t| t < 5000.));
    }

    #[test]
    fn stalled_animation_callbacks_cannot_disable_the_fallback() {
        for started in [false, true] {
            let mut p = Playback::default();
            assert!(!p.check(10_000.));
            if started {
                assert!(!p.drawn(10_000.));
            }
            assert!(!p.check(15_999.));
            assert!(p.check(16_000.));
            assert!(!p.check(25_000.));
        }
    }

    #[test]
    fn frames_overlap_only_while_the_gpu_keeps_up() {
        // The most frames on their way when the page always wants another.
        let most = |gpu: f64| {
            let (mut frames, mut done, mut most) = (InFlight::default(), std::collections::VecDeque::new(), 0);
            for t in (0..2000).map(f64::from) {
                while done.front().is_some_and(|&at| at <= t) {
                    frames.finish(done.pop_front().unwrap());
                }
                if frames.room() {
                    frames.submit(t);
                    done.push_back(done.back().map_or(t, |&last| f64::max(last, t)) + gpu);
                    most = most.max(done.len());
                }
            }
            most
        };
        assert_eq!([5., 15., 25., 40., 400.].map(most), [3, 3, 2, 1, 1]);
        // A page too busy to hear of light frames before its next callback
        // must not take them for slow ones.
        let mut frames = InFlight::default();
        for t in (0..10).map(|i| f64::from(i) * 16.7) {
            frames.submit(t);
            if t > 0. { frames.finish(t + 1.); }
        }
        frames.submit(167.);
        assert!(frames.room() && !frames.take_behind());
    }

    #[test]
    fn the_wait_for_a_frame_starts_when_the_gpu_gets_to_it() {
        let mut frames = InFlight::default();
        assert_eq!(frames.since(), None);
        frames.submit(10.);
        // The first can hide shader compiles: nothing joins it.
        assert!(!frames.room());
        frames.finish(1000.);
        frames.submit(1010.);
        frames.finish(1015.);
        frames.submit(1020.);
        assert!(frames.room());
        frames.submit(1025.);
        assert_eq!(frames.since(), Some(1020.));
        frames.finish(1030.);
        assert_eq!(frames.since(), Some(1030.));
        // A single long one doesn't count as a slow GPU. Two do.
        frames.finish(1130.);
        frames.submit(1130.);
        assert!(frames.room() && !frames.take_behind());
        frames.finish(1230.);
        frames.submit(1230.);
        assert!(!frames.room() && frames.take_behind() && !frames.take_behind());
    }

    #[test]
    fn a_long_graphics_wait_switches_to_webgl_only_once() {
        let g = Graphics::default();
        assert_eq!(g.stalled(9999.), None);
        let next = g.stalled(10_000.).unwrap();
        assert!(next.webgl && next.restarts == 1);
        assert_eq!(next.stalled(20_000.), None);
    }

    #[test]
    fn repeated_graphics_losses_fall_back_and_then_give_up() {
        let first = Graphics::default().lost(1000.).unwrap();
        assert!(!first.webgl && first.restarts == 1);
        let second = first.lost(5000.).unwrap();
        assert!(second.webgl && second.restarts == 2);
        assert_eq!(second.lost(9000.), None);
        // Hours of a phone switching apps never run out of attempts.
        let mut g = Graphics::default();
        for i in 0..50 {
            g = g.lost(f64::from(i) * 60_000.).unwrap();
        }
        assert!(!g.webgl);
        assert!(second.lost(65_000.).is_some_and(|g| g.webgl));
    }

    #[test]
    fn frame_costs_count_draws_only_and_expire_missing_gpu_samples() {
        let mut costs = FrameCosts::default();
        costs.record(0., Some(2.), None);
        costs.record(10., Some(4.), None);
        assert_eq!(costs.label(500., 30., 3145728., None), "30 FPS · CPU 3.0 ms · GPU — · WASM 3 MiB");
        costs.record(700., None, Some(7.));
        assert_eq!(costs.label(1000., 8., 4194304., None), "8.0 FPS · CPU — · GPU 7.0 ms · WASM 4 MiB");
        assert!(costs.label(3500., 8., 4194304., None).contains("GPU —"));
        let mut slow = |ms| {
            costs.record(3600., Some(3.), None);
            costs.label(4000., 58., 4194304., Some(Slowest { ms, stage: "road" }))
        };
        assert_eq!(slow(21.4), "58 FPS · CPU 3.0 ms, max 21 road · GPU — · WASM 4 MiB");
        assert_eq!(slow(16.), "58 FPS · CPU 3.0 ms · GPU — · WASM 4 MiB");
    }

    #[test]
    fn fps_meter_reports_every_half_second() {
        let mut m = FpsMeter::start(0.0);
        assert_eq!(m.frame(250.0, true), None);
        assert_eq!(m.frame(500.0, true), Some(4.0));
        for i in 1..=100 {
            m.frame(500.0 + f64::from(i) * 30.0, i % 2 == 0);
        }
        assert_eq!(m.frame(3600.0, false), Some(16.0));
        assert_eq!(fps_label(Some(4.0)), "4.0 FPS");
        assert_eq!(fps_label(Some(30.2)), "30 FPS");
    }
}
