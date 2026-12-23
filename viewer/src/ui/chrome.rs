//! Car mode's auto-hiding overlays (docs/replay.md § Camera): the
//! scene comes first while playing. Times are performance.now() ms, the
//! pointer events' clock.
use crate::render::touch::DOUBLE_TAP_MS;

/// Overlays fade after this long without interaction.
pub const IDLE_MS: f64 = 3000.;
/// Longer than the CSS fade (replay.css), which can start a frame late.
const FADE_MS: f64 = 1000.;

/// Whether the stage overlays show.
#[derive(Debug, Default)]
pub struct Chrome {
    awake_at: f64,
    /// A tap on the hidden scene, waiting out the double-tap window
    /// (a double tap resets the camera instead).
    tap: Option<f64>,
    hidden: bool,
}

impl Chrome {
    pub fn hidden(&self) -> bool {
        self.hidden
    }

    /// Hidden and done fading: nothing of them shows.
    pub fn faded(&self, now: f64) -> bool {
        self.hidden && now - self.awake_at >= IDLE_MS + FADE_MS
    }

    /// Pointer movement, a key or focus: show and restart the timer.
    pub fn wake(&mut self, now: f64) {
        (self.awake_at, self.tap, self.hidden) = (now, None, false);
    }

    /// A single tap on the scene. Returns whether it was for the overlays
    /// (they were hidden), so it must not also pick a road user.
    pub fn tap(&mut self, now: f64) -> bool {
        if self.hidden {
            self.tap = Some(now);
        } else {
            self.awake_at = now;
        }
        self.hidden
    }

    /// The tap was the first half of a double tap.
    pub fn double_tap(&mut self) {
        self.tap = None;
    }

    /// Advances to `now`. `auto`: car mode is playing with nothing open or
    /// focused; otherwise the overlays stay. Returns whether they hide.
    pub fn tick(&mut self, now: f64, auto: bool) -> bool {
        if !auto || self.tap.is_some_and(|t| now - t >= DOUBLE_TAP_MS) {
            self.wake(now);
        } else if now - self.awake_at >= IDLE_MS {
            self.hidden = true;
        }
        self.hidden
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hides_after_idle_playback_and_returns_on_interaction() {
        let mut c = Chrome::default();
        c.wake(0.);
        // Paused, or a panel open: never hides.
        assert!(!c.tick(10_000., false));
        assert!(!c.tick(12_000., true));
        assert!(c.tick(13_000., true));
        assert!(!c.faded(13_600.) && c.faded(14_000.));
        // Movement, keys and focus show it at once and restart the timer.
        c.wake(13_500.);
        assert!(!c.hidden() && !c.faded(20_000.));
        assert!(!c.tick(16_000., true));
        assert!(c.tick(16_500., true));
        // Pausing shows it.
        assert!(!c.tick(16_600., false));
        assert!(!c.tick(19_000., true));
    }

    #[test]
    fn a_single_tap_shows_after_the_double_tap_window() {
        let mut c = Chrome::default();
        assert!(c.tick(IDLE_MS, true));
        assert!(c.tap(5000.));
        assert!(c.tick(5000. + DOUBLE_TAP_MS - 1., true));
        assert!(!c.tick(5000. + DOUBLE_TAP_MS, true));
        // Fresh timer from the reveal.
        assert!(!c.tick(5000. + DOUBLE_TAP_MS + IDLE_MS - 1., true));
        assert!(c.tick(5000. + DOUBLE_TAP_MS + IDLE_MS, true));
        // A double tap resets the camera and leaves the scene clear.
        assert!(c.tap(20_000.));
        c.double_tap();
        assert!(c.tick(21_000., true));
    }

    #[test]
    fn taps_on_visible_overlays_keep_them_and_still_pick() {
        let mut c = Chrome::default();
        c.wake(0.);
        assert!(!c.tap(2500.));
        assert!(!c.tick(5000., true));
        assert!(c.tick(5500., true));
    }
}
