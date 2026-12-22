//! Real scenery opens the distance haze (docs/scenery.md § Haze).
//! The scenery layers report how much of them is drawn near the car
//! ([`SceneryHaze::report`]); the renderer eases the strongest report
//! over about a second ([`SceneryHaze::step`]) into `FrameUniform::scenery`,
//! which scene.wgsl `scenery_haze` uses to blend the stock haze (complete
//! at 106 m) toward one complete at [`HAZE_END`].

/// Metres where the opened haze is complete (scene.wgsl `scenery_haze`).
/// Imagery reaches it (aerial.rs `REACH`); Near buildings stop here.
pub const HAZE_END: f64 = 320.0;
/// Full swings per second: tiles streaming in never pop.
const RATE: f32 = 1.0;
/// Longer gaps between frames (a stalled loop) count as this much.
const MAX_STEP: f64 = 0.25;

/// A layer that can open the haze.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    Buildings,
    Imagery,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct SceneryHaze {
    /// Last report per [`Source`], 0..1; kept until the layer reports again.
    reports: [f32; 2],
    /// Eased presence, linear in time.
    value: f32,
    /// Last step, milliseconds.
    at: Option<f64>,
}

/// How much content whose nearest part is `distance` metres away counts:
/// fully within 150 m, nothing once the opened haze hides it.
pub fn nearness(distance: f64) -> f32 {
    1.0 - crate::analysis::terrain::smoothstep(distance, 150.0, HAZE_END) as f32
}

impl SceneryHaze {
    /// `presence` 0..1: how much of the layer is drawn near the car,
    /// already scaled by the registration quality.
    pub fn report(&mut self, source: Source, presence: f32) {
        self.reports[source as usize] = if presence.is_finite() { presence.clamp(0.0, 1.0) } else { 0.0 };
    }

    fn target(&self) -> f32 {
        self.reports[0].max(self.reports[1])
    }

    /// Advances to `now` (milliseconds). True while still moving.
    pub fn step(&mut self, now: f64) -> bool {
        let dt = self.at.map_or(0.0, |at| ((now - at) / 1000.0).clamp(0.0, MAX_STEP)) as f32;
        self.at = Some(now);
        let target = self.target();
        let delta = (target - self.value).clamp(-RATE * dt, RATE * dt);
        self.value += delta;
        self.value != target
    }

    /// The haze opening 0..1, eased in and out.
    pub fn opening(&self) -> f32 {
        let v = self.value.clamp(0.0, 1.0);
        v * v * (3.0 - 2.0 * v)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(h: &mut SceneryHaze, from: f64, ms: f64) -> f64 {
        let mut t = from;
        while t < from + ms {
            t += 16.0;
            h.step(t);
        }
        t
    }

    #[test]
    fn opens_over_about_a_second_without_popping() {
        let mut h = SceneryHaze::default();
        assert!(!h.step(0.0));
        assert_eq!(h.opening(), 0.0);
        h.report(Source::Imagery, 1.0);
        // The first frame after a report moves, but only by a frame's worth.
        assert!(h.step(16.0));
        assert!(h.opening() > 0.0 && h.opening() < 0.01);
        let mut last = h.opening();
        let mut t = 16.0;
        while t < 500.0 {
            t += 16.0;
            h.step(t);
            assert!(h.opening() >= last && h.opening() - last < 0.03, "{last} → {}", h.opening());
            last = h.opening();
        }
        assert!(last > 0.4 && last < 0.6, "{last}");
        let t = run(&mut h, t, 600.0);
        assert_eq!(h.opening(), 1.0);
        assert!(!h.step(t + 16.0));
    }

    #[test]
    fn follows_the_strongest_layer_and_closes_when_both_go() {
        let mut h = SceneryHaze::default();
        h.step(0.0);
        h.report(Source::Buildings, 0.4);
        h.report(Source::Imagery, 0.8);
        let t = run(&mut h, 0.0, 2000.0);
        assert!((h.value - 0.8).abs() < 1e-6);
        h.report(Source::Imagery, 0.0);
        let t = run(&mut h, t, 2000.0);
        assert!((h.value - 0.4).abs() < 1e-6);
        h.report(Source::Buildings, f32::NAN);
        run(&mut h, t, 2000.0);
        assert_eq!(h.opening(), 0.0);
    }

    #[test]
    fn a_stalled_frame_loop_still_eases() {
        let mut h = SceneryHaze::default();
        h.step(0.0);
        h.report(Source::Buildings, 1.0);
        h.step(5000.0);
        assert!((h.value - MAX_STEP as f32).abs() < 1e-6);
        // Clocks that go backwards change nothing.
        h.step(4000.0);
        assert!((h.value - MAX_STEP as f32).abs() < 1e-6);
    }

    #[test]
    fn near_content_counts_and_hidden_content_does_not() {
        assert_eq!(nearness(0.0), 1.0);
        assert_eq!(nearness(150.0), 1.0);
        assert!(nearness(240.0) > 0.3 && nearness(240.0) < 0.7);
        assert_eq!(nearness(HAZE_END), 0.0);
        assert_eq!(nearness(f64::INFINITY), 0.0);
    }
}
