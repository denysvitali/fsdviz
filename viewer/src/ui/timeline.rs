//! Footer timeline and playback math (Replay.tsx).
use crate::analysis::autopilot::Span;
use crate::log::model::Stream;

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
}
