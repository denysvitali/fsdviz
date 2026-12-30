//! Pointer gestures shared by the browser's orbit and car input
//! (`render/input.rs`) and the way back after a drag of the car's cameras,
//! which the native AP pane uses too. Tap and pinch
//! limits match the controller's panel reader (Go `display.gesture`).
use super::camera::{CameraRig, View};

/// A tap lifts within this time (ms) after moving at most `TAP_SLOP` px.
const TAP_MS: f64 = 250.;
const TAP_SLOP: f32 = 12.;
/// A second tap within this time (ms) and distance (px) resets the camera.
pub const DOUBLE_TAP_MS: f64 = 350.;
const DOUBLE_TAP_SLOP: f32 = 48.;
/// Pinch spreads below this (px) are too noisy to zoom with.
const PINCH_MIN_SPREAD: f32 = 24.;

/// One pointer move: centroid motion and finger spread before and after.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Motion {
    pub dx: f32,
    pub dy: f32,
    pub fingers: usize,
    pub spread: (f32, f32),
}

impl Motion {
    /// Car pinch: previous / current spread, at most 2x per move.
    pub fn pinch(&self) -> Option<f32> {
        let (before, after) = self.spread;
        (self.fingers >= 2 && before >= PINCH_MIN_SPREAD && after >= PINCH_MIN_SPREAD && before != after)
            .then(|| (before / after).clamp(0.5, 2.))
    }
}

/// What lifting the last finger completed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tap {
    None,
    /// A quick still tap; it may be the first half of a double tap.
    Single,
    /// The second tap of a pair: resets the camera.
    Double,
}

/// Active pointers (id, last CSS position) and tap tracking.
#[derive(Debug, Default)]
pub struct Gesture {
    pointers: Vec<(i32, f32, f32)>,
    /// Orbit input: this drag pans (right button or a modifier).
    pub pan: bool,
    /// Press time and position while the current touch can still be a tap.
    tap: Option<(f64, f32, f32)>,
    /// Release time and position of the previous tap.
    last_tap: Option<(f64, f32, f32)>,
}

impl Gesture {
    fn centre_and_spread(&self) -> (f32, f32, f32) {
        match self.pointers.as_slice() {
            [(_, x, y)] => (*x, *y, 0.0),
            [(_, ax, ay), (_, bx, by), ..] => ((ax + bx) * 0.5, (ay + by) * 0.5, (ax - bx).hypot(ay - by)),
            [] => (0.0, 0.0, 0.0),
        }
    }

    pub fn held(&self) -> bool {
        !self.pointers.is_empty()
    }

    pub fn down(&mut self, id: i32, x: f32, y: f32, now: f64) {
        self.pointers.retain(|p| p.0 != id);
        self.tap = self.pointers.is_empty().then_some((now, x, y));
        if self.tap.is_none() {
            self.last_tap = None;
        }
        self.pointers.push((id, x, y));
    }

    /// Moves pointer `id`; `None` for pointers that aren't pressed.
    pub fn moved(&mut self, id: i32, x: f32, y: f32) -> Option<Motion> {
        let (cx, cy, spread) = self.centre_and_spread();
        let p = self.pointers.iter_mut().find(|p| p.0 == id)?;
        (p.1, p.2) = (x, y);
        if self.tap.is_some_and(|(_, tx, ty)| (x - tx).hypot(y - ty) > TAP_SLOP) {
            (self.tap, self.last_tap) = (None, None);
        }
        let (nx, ny, after) = self.centre_and_spread();
        Some(Motion { dx: nx - cx, dy: ny - cy, fingers: self.pointers.len(), spread: (spread, after) })
    }

    /// Lifts pointer `id`.
    pub fn up(&mut self, id: i32, now: f64) -> Tap {
        self.pointers.retain(|p| p.0 != id);
        if self.held() {
            return Tap::None;
        }
        let Some((start, x, y)) = self.tap.take() else { return Tap::None };
        if now - start > TAP_MS {
            return Tap::None;
        }
        if self.last_tap.is_some_and(|(t, lx, ly)| now - t <= DOUBLE_TAP_MS && (x - lx).hypot(y - ly) <= DOUBLE_TAP_SLOP) {
            self.last_tap = None;
            return Tap::Double;
        }
        self.last_tap = Some((now, x, y));
        Tap::Single
    }

    /// The browser took the pointer (scroll, system gesture): never a tap.
    pub fn cancel(&mut self, id: i32) {
        self.pointers.retain(|p| p.0 != id);
        (self.tap, self.last_tap) = (None, None);
    }
}

/// The car's cameras keep a dragged angle while held. After release they
/// pause and ease back: in Park soon, to the preset under QtCar's fixed
/// labels, and on the road behind the car, so that it doesn't drive on out
/// of view. There it waits while the car stands or a replay is paused.
/// Elapsed time drives it, so the return takes the same time at any frame
/// rate.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Settle {
    held: bool,
    /// Release time (ms) and the progress already applied.
    returning: Option<(f64, f32)>,
    duration: f64,
}

impl Settle {
    /// Milliseconds it pauses and eases in Park and on the road.
    const PARK: [f64; 2] = [750., 500.];
    // Returning to a high preset faster than it lowers after Reverse
    // pitches the camera up and then down in the same movement.
    const ROAD: [f64; 2] = [3000., 2000.];

    /// A finger (or button) is down: keep the current angle.
    pub fn hold(&mut self) {
        self.held = true;
        self.returning = None;
    }

    /// The last finger lifted at `now` (ms). Starts the return if held.
    pub fn release(&mut self, now: f64) {
        if std::mem::take(&mut self.held) {
            self.returning = Some((now, 0.));
        }
    }

    /// A reset, a change of gear or a hidden warm-up: stop without moving.
    pub fn cancel(&mut self) {
        *self = Self::default();
    }

    pub fn held(&self) -> bool {
        self.held
    }

    /// Whether a return is pending or running.
    pub fn returning(&self) -> bool {
        self.returning.is_some()
    }

    /// Advances the return to `now` (ms). Returns whether that needs a frame:
    /// not while it waits for the car to be `driving`.
    pub fn step(&mut self, now: f64, camera: &mut CameraRig, driving: bool) -> bool {
        let Some((released, previous)) = self.returning else { return false };
        let [pause, ease] = match camera.view() {
            View::Orbit if !camera.exploring() => Self::PARK,
            View::Follow => Self::ROAD,
            _ => {
                self.returning = None;
                return false;
            }
        };
        if camera.view() == View::Follow && !driving && previous == 0. {
            self.returning = Some((now, 0.));
            return false;
        }
        let elapsed = now - released - pause;
        if elapsed <= 0. { return true; }
        if previous == 0. {
            // A wide orbit needs longer to come home. Smoothstep peaks
            // at 1.5 times the mean rate. Keep it below 60 degrees/s.
            self.duration = match camera.view() {
                View::Follow => ease.max(1500. * f64::from(camera.turn_home().to_degrees()) / 60.),
                _ => ease,
            };
        }
        let t = (elapsed / self.duration).min(1.) as f32;
        let progress = t * t * (3. - 2. * t);
        if progress > previous {
            camera.settle((progress - previous) / (1. - previous));
        }
        self.returning = (progress < 1.).then_some((released, progress));
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn double_tap_needs_two_quick_still_taps_close_together() {
        let mut g = Gesture::default();
        let tap = |g: &mut Gesture, at: f64, x: f32| {
            g.down(1, x, 100., at);
            g.up(1, at + 50.) == Tap::Double
        };
        g.down(1, 100., 100., 0.);
        assert_eq!(g.up(1, 50.), Tap::Single);
        g = Gesture::default();
        assert!(!tap(&mut g, 0., 100.));
        assert!(tap(&mut g, 200., 110.));
        // A third tap starts a new pair.
        assert!(!tap(&mut g, 400., 110.));
        // Too late, too far, too slow or dragged: no reset.
        assert!(!tap(&mut g, 1000., 110.));
        assert!(!tap(&mut g, 1100., 200.));
        g.down(1, 200., 100., 1200.);
        assert_eq!(g.up(1, 1500.), Tap::None);
        assert!(!tap(&mut g, 1600., 200.));
        g.down(1, 200., 100., 1700.);
        g.moved(1, 220., 100.);
        assert_eq!(g.up(1, 1720.), Tap::None);
        assert!(!tap(&mut g, 1800., 200.));
        // A second finger turns the touch into a pinch.
        assert!(!tap(&mut g, 2500., 200.));
        g.down(1, 200., 100., 2600.);
        g.down(2, 260., 100., 2610.);
        assert_eq!(g.up(2, 2650.), Tap::None);
        assert_eq!(g.up(1, 2660.), Tap::None);
        assert!(!tap(&mut g, 2700., 200.));
        // A cancelled pointer is never a tap.
        g.down(1, 200., 100., 3000.);
        g.cancel(1);
        assert!(!g.held());
        assert!(!tap(&mut g, 3100., 200.));
    }

    #[test]
    fn one_finger_rotates_and_two_pinch_within_limits() {
        let mut g = Gesture::default();
        assert_eq!(g.moved(1, 5., 5.), None); // hover
        g.down(1, 100., 100., 0.);
        let m = g.moved(1, 110., 95.).unwrap();
        assert_eq!((m.dx, m.dy, m.fingers, m.pinch()), (10., -5., 1, None));
        g.down(2, 150., 95., 10.);
        let m = g.moved(2, 210., 95.).unwrap();
        assert_eq!(m.fingers, 2);
        assert_eq!(m.pinch(), Some(0.5)); // 40 → 100 px, capped at 2x
        let m = g.moved(2, 200., 95.).unwrap();
        assert_eq!(m.pinch(), Some(1.1111112));
        let m = g.moved(2, 120., 95.).unwrap();
        assert_eq!(m.pinch(), None); // 10 px spread is noise
    }

    #[test]
    fn park_returns_after_release_at_any_frame_rate() {
        let aspect = 740. / 1100.;
        let rig = || {
            let mut rig = CameraRig::new(View::Orbit, aspect);
            rig.frame_live(aspect);
            rig
        };
        let home = rig().eye();
        for step in [16.7, 33.3, 100.] {
            let mut cam = rig();
            let mut settle = Settle::default();
            settle.release(0.); // never held: nothing to return from
            assert!(!settle.returning());
            settle.hold();
            cam.jump(|o| o.rotate(300., 40., 1100.));
            let turned = cam.eye();
            assert!(!settle.step(10., &mut cam, false));
            settle.release(1000.);
            let paused = settle;
            let mut now = 1000.;
            while settle.step(now, &mut cam, false) {
                if now <= 1750. {
                    assert_eq!(settle, paused);
                    assert_eq!(cam.eye(), turned, "paused at {now}");
                }
                now += step;
                assert!(now < 3000.);
            }
            assert!(now >= 2250.);
            assert!(cam.eye().distance(home) < 1e-3);
        }
        // Holding again or another view stops the return in place.
        let mut cam = rig();
        let mut settle = Settle::default();
        settle.hold();
        cam.jump(|o| o.rotate(300., 0., 1100.));
        settle.release(0.);
        assert!(settle.step(1000., &mut cam, false));
        settle.hold();
        let held = cam.eye();
        assert!(!settle.step(1100., &mut cam, false));
        assert_eq!(cam.eye(), held);
        settle.release(1200.);
        cam.set_view(View::Wide);
        assert!(!settle.step(2500., &mut cam, false));
        assert!(!settle.returning());
    }

    #[test]
    fn on_the_road_it_turns_back_behind_the_car_and_keeps_the_zoom() {
        let mut cam = CameraRig::new(View::Follow, 0.7);
        cam.frame_live(0.7);
        let home = cam.eye() - cam.target();
        let mut settle = Settle::default();
        settle.hold();
        cam.jump(|o| { o.swing(260., 90., 640.); o.dolly(1.5); });
        let turned = cam.eye();
        settle.release(0.);
        // Paused or at a light it stays, without asking for frames.
        for now in [100., 5000., 60000.] { assert!(!settle.step(now, &mut cam, false) && cam.eye() == turned); }
        assert!(settle.step(62900., &mut cam, true) && cam.eye() == turned);
        let mut last = turned;
        for i in 0..=240 {
            settle.step(63000. + f64::from(i) * 10., &mut cam, true);
            assert!(cam.eye().distance(last) < 0.5, "{i}");
            if i == 200 { assert!(settle.returning(), "a long turn takes longer"); }
            last = cam.eye();
        }
        assert!(!settle.returning() && !cam.trailing());
        let out = cam.eye() - cam.target();
        assert!(out.normalize().dot(home.normalize()) > 0.99999 && out.length() > 1.4 * home.length(), "{out} {home}");
        // One that has begun is finished, even if the car stops now.
        settle.hold();
        cam.jump(|o| o.swing(100., 0., 640.));
        settle.release(0.);
        assert!(settle.step(3700., &mut cam, true) && settle.step(3800., &mut cam, false));
    }

    #[test]
    fn returning_from_a_drag_as_the_car_leaves_does_not_nod_up_then_down() {
        use crate::{analysis::clearance::park_view, log::{ape, Log}};
        let mut log = Log::default();
        log.gears.change(0., ape::REVERSE);
        log.gears.change(2., ape::DRIVE);
        for i in 0..100 { log.speed.push(f64::from(i) / 10., if i < 57 { 4. } else { 10. }); }
        let pitch = |cam: &CameraRig| (cam.eye() - cam.target()).normalize().y.asin().to_degrees();
        let check = |hz: i32, aspect, drag| {
            let mut cam = CameraRig::new(View::Follow, aspect).on_page();
            cam.frame_live(aspect);
            let goal = pitch(&cam);
            cam.frame_park(park_view(&log, 3.));
            let mut settle = Settle::default();
            settle.hold();
            cam.jump(|o| o.swing(40., drag, 640.));
            settle.release(3000.);
            let mut previous = (pitch(&cam) - goal).abs();
            let mut reversal = 0.;
            for i in 0..6 * hz {
                let t = 3. + f64::from(i) / f64::from(hz);
                settle.step(t * 1000., &mut cam, true);
                cam.frame_park(park_view(&log, t));
                let now = (pitch(&cam) - goal).abs();
                reversal += (now - previous).max(0.);
                previous = now;
            }
            assert!(!settle.returning() && reversal < 0.1 && previous < 0.01,
                "{reversal} degrees back, {previous} to go at {hz} Hz, aspect {aspect}, drag {drag}");
        };
        for hz in [30, 60, 120] {
            for aspect in [0.5, 0.67, 1.7] {
                for drag in [-180., -72., -20., 50.] { check(hz, aspect, drag); }
            }
        }
    }
}
