//! When the live view draws, and at what detail.
use crate::render::quality::{LiveBudget, LiveDetail, Quality};

/// Coalesce arrivals until the next display slot. Arrival and presentation
/// share a monotonic clock in ms. Scene times are in log seconds.
pub struct Clock {
    latest: f64,
    pending: bool,
    deadline: f64,
    #[cfg(any(test, target_arch = "wasm32"))]
    last_callback: Option<f64>,
    pub budget: LiveBudget,
    pub parked: bool,
    other_budget: LiveBudget,
    /// Screenshot tooling: keep the top detail whatever frames cost.
    #[cfg(any(test, target_arch = "wasm32"))]
    pinned: bool,
}

impl Clock {
    pub fn new(quality: Quality) -> Self {
        Self {
            latest: 0., pending: false, deadline: 0.,
            #[cfg(any(test, target_arch = "wasm32"))]
            last_callback: None,
            budget: LiveBudget::new(quality),
            parked: false,
            other_budget: LiveBudget::new(quality),
            #[cfg(any(test, target_arch = "wasm32"))]
            pinned: false,
        }
    }

    #[cfg(any(test, feature = "native"))]
    pub fn native(quality: Quality) -> Self {
        Self { budget: LiveBudget::driving(quality), ..Self::new(quality) }
    }

    /// Car mode in a replay, which keeps its scenery on slow frames.
    #[cfg(target_arch = "wasm32")]
    pub fn for_replay(quality: Quality) -> Self {
        Self { budget: LiveBudget::replay(quality), other_budget: LiveBudget::replay(quality), ..Self::new(quality) }
    }

    /// Never adapt: headless SwiftShader frames cost hundreds of ms and
    /// would blur the picture and drop shadows (replay `?pin-detail`).
    #[cfg(any(test, target_arch = "wasm32"))]
    pub fn pin(&mut self) {
        self.pinned = true;
    }

    // A still studio and a busy junction cost very different amounts.
    // Preserve each camera's measurements without interrupting the feed.
    pub fn set_parked(&mut self, parked: bool) {
        if self.parked != parked {
            self.parked = parked;
            std::mem::swap(&mut self.budget, &mut self.other_budget);
            #[cfg(any(test, target_arch = "wasm32"))]
            { self.last_callback = None; }
        }
    }

    pub fn receive(&mut self, latest: f64, _now: f64) {
        // History swaps keep the same epoch. Never rewind on a late packet.
        self.latest = self.latest.max(latest);
        #[cfg(any(test, target_arch = "wasm32"))]
        if !self.pending && self.last_callback.is_some_and(|t| _now - t > 20.) {
            self.last_callback = None;
        }
        self.pending = true;
    }

    pub fn pending(&self) -> bool {
        self.pending
    }

    /// The camera moved without new data: draw the latest scene again.
    #[cfg(target_arch = "wasm32")]
    pub fn redraw(&mut self) {
        self.pending = true;
    }

    /// In visible replay, even multi-second frame gaps are real overload.
    /// Live packets and background tabs can go quiet for unrelated reasons.
    /// `behind`: the GPU was late, not the main thread. Fewer pixels only
    /// help the GPU, so without it the frame counts as on time.
    #[cfg(any(test, target_arch = "wasm32"))]
    pub fn replay(&mut self, now: f64, active: bool, behind: bool) -> Option<f64> {
        self.pending = true;
        if active {
            let most = if behind { 500. } else { 1000. / f64::from(LiveBudget::TARGET_HZ) };
            self.last_callback = self.last_callback.map(|last| last.max(now - most));
            // The browser already paces playback at display refresh, and
            // the player waits for a slow GPU (`InFlight`). The live input
            // coalescer would throw away frames (even at 60 Hz with jitter).
            self.deadline = now;
        }
        self.callback(now)
    }

    /// At rest the studio can refine one full-size image at its own pace.
    /// Alternating cheap frames and slow samples would keep changing
    /// resolution and discarding the average. Save the budget for motion.
    pub fn detail(&self, still: bool) -> LiveDetail {
        let detail = self.budget.detail();
        if still { LiveDetail { scale: 1., ..detail } } else { detail }
    }

    /// Until the next callback passes no time that motion should learn from.
    #[cfg(any(test, target_arch = "wasm32"))]
    pub fn skip(&mut self) {
        self.last_callback = None;
    }

    /// [`Self::callback`] for a picture that stands still.
    #[cfg(any(test, target_arch = "wasm32"))]
    pub fn still(&mut self, now: f64) -> Option<f64> {
        self.skip();
        self.tick(now)
    }

    // Browser GPU work is asynchronous. Sample active display callbacks
    // including high refresh displays, excluding time waiting for data.
    #[cfg(any(test, target_arch = "wasm32"))]
    pub fn callback(&mut self, now: f64) -> Option<f64> {
        if let Some(last) = self.last_callback.take() {
            // A background tab can suspend the animation loop. Native
            // EGL measures the active draw directly and has no such gap.
            if now - last <= 500. && !self.pinned {
                self.budget.observe(now - last);
            }
        }
        self.last_callback = Some(now);
        self.tick(now)
    }

    /// An overloaded draw (over the 50 Hz budget even after adapting)
    /// spaces out the next one, so the optional renderer leaves the shared
    /// APU at least a fifth of its time for QtCar and the stock renderer.
    /// Running back to back instead slowed the whole MCU until the pane
    /// stalled (car 2026-12-19).
    #[cfg(any(test, feature = "native"))]
    pub fn spent(&mut self, start: f64, draw_ms: f64) -> f64 {
        if draw_ms > LiveBudget::FRAME_MS {
            let cost = draw_ms / Self::MAX_DUTY;
            self.deadline = self.deadline.max(start + cost);
            cost
        } else {
            draw_ms
        }
    }

    #[cfg(any(test, feature = "native"))]
    const MAX_DUTY: f64 = 0.8;

    // Benchmark the same pacing and detail decisions the pane uses.
    // Hidden warm-up costs time but must not bias steady-state quality.
    #[cfg(any(test, feature = "native"))]
    pub fn native_draw(&mut self, size: (u32, u32), start: f64, draw_ms: f64, measure: bool) {
        // A slow draw also costs the mandatory yield. Otherwise a mix of
        // fast and slow frames can look sustainable while missing 50 Hz.
        let cost = self.spent(start, draw_ms);
        if measure {
            self.budget.drawn(size);
            self.budget.observe_paced(cost, self.deadline - start);
        }
    }

    #[cfg(feature = "native")]
    pub fn wait_ms(&self, now: f64) -> f64 {
        (self.deadline - now).max(0.)
    }

    pub fn tick(&mut self, now: f64) -> Option<f64> {
        if !self.pending || now + 0.5 < self.deadline {
            return None;
        }
        let period = 1000. / f64::from(LiveBudget::TARGET_HZ);
        // Preserve phase at fractional refresh rates, never queue catch-up draws.
        self.deadline = if now - self.deadline >= period {
            now + period
        } else {
            self.deadline + period
        };
        self.pending = false;
        Some(self.latest)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::render::quality::LiveLighting;
    use crate::ui::pacing::InFlight;

    #[test]
    fn overloaded_draws_leave_the_gpu_idle_time() {
        let mut c = Clock::new(Quality::Fast);
        c.receive(1., 0.);
        assert!(c.tick(0.).is_some());
        // A budget-sized draw keeps 60 Hz pacing.
        c.native_draw((740, 1100), 0., 15., true);
        c.receive(2., 15.);
        assert!(c.tick(16.7).is_some());
        // A 40 ms draw waits until 50 ms after its start: 80% duty.
        c.native_draw((740, 1100), 16.7, 40., true);
        c.receive(3., 56.7);
        assert!(c.tick(56.7).is_none());
        assert!(c.tick(66.7).is_some());
    }

    #[test]
    fn drive_holds_a_sustainable_setting_without_repeated_shadow_probes() {
        let mut c = Clock::native(Quality::Full);
        let mut done = 0_f64;
        let mut draw = |c: &mut Clock, ms: f64| {
            let start = done.max(c.deadline);
            c.receive(start / 1000., start);
            assert!(c.tick(start).is_some());
            c.native_draw((740, 1100), start, ms, true);
            done = start + ms;
        };
        // The worst frame alone cannot force a lighting change.
        draw(&mut c, 100.);
        for _ in 1..24 { draw(&mut c, 16.); }
        assert_eq!(c.budget.detail().lighting, LiveLighting::Full);
        // Under 20 ms but only 53 FPS.
        for _ in 0..24 { draw(&mut c, 18.8); }
        for _ in 0..480 {
            assert_eq!(c.budget.detail().lighting, LiveLighting::Compact);
            draw(&mut c, 16.);
        }
        for _ in 0..120 { draw(&mut c, 14.); }
        assert_eq!(c.budget.detail().lighting, LiveLighting::Full);
    }

    #[test]
    fn recurring_overruns_count_both_display_slots_and_the_yield_to_qtcar() {
        // 17 and 21.8 ms average 19.4 ms, but yielding after the
        // second draw leaves only 45 Hz. Even counting that yield,
        // 8 and 25.6 ms appear to fit (8 + 32 ms). Waiting for the
        // next display slot makes it 16.7 + 32 ms, or just 41 Hz.
        for pair in [[17., 21.8], [8., 25.6]] {
            let mut c = Clock::native(Quality::Full);
            let mut done = 0_f64;
            for i in 0..8 {
                let start = done.max(c.deadline);
                c.receive(start / 1000., start);
                assert!(c.tick(start).is_some());
                let draw = pair[i % 2];
                c.native_draw((740, 1100), start, draw, true);
                done = start + draw;
            }
            assert_eq!(c.budget.detail().lighting, LiveLighting::Compact);
            assert_eq!(c.budget.detail().scale, 1.);

            // A full window of genuinely cheap draws still buys back
            // the sun pass even though the display paces them at 60 Hz.
            for _ in 0..24 {
                let start = c.deadline;
                c.receive(start / 1000., start);
                assert!(c.tick(start).is_some());
                c.native_draw((740, 1100), start, 8., true);
            }
            assert_eq!(c.budget.detail().lighting, LiveLighting::Full);
        }
    }

    #[test]
    fn park_and_drive_keep_independent_quality_but_share_pending_observations() {
        let mut c = Clock::new(Quality::Fast);
        let native = c.budget.detail();
        for _ in 0..8 { c.budget.observe(31.); }
        let driving = c.budget.detail();
        assert_ne!(native, driving);
        c.receive(1., 0.);
        c.set_parked(true);
        assert_eq!(c.budget.detail(), native);
        assert_eq!(c.callback(1.), Some(1.));
        c.set_parked(true);
        assert_eq!(c.budget.detail(), native);
        c.set_parked(false);
        assert_eq!(c.budget.detail(), driving);
        assert!(!c.pending());
        assert_eq!(c.last_callback, None);
    }

    #[test]
    fn first_draw_is_current_and_bursts_coalesce_without_rewind() {
        let mut c = Clock::new(Quality::Full);
        c.receive(9., 0.);
        assert_eq!(c.callback(0.), Some(9.));
        c.receive(9.004, 4.);
        assert_eq!(c.callback(8.), None);
        c.receive(9.012, 12.);
        c.receive(8., 15.);
        assert_eq!(c.callback(17.), Some(9.012));
        assert!(!c.pending());
        assert_eq!(c.tick(34.), None);
    }

    #[test]
    fn pace_fast_input_at_sixty_on_a_fast_display() {
        let mut c = Clock::new(Quality::Full);
        let mut frames = 0;
        for i in 0..120 {
            let now = i as f64 * 1000. / 120.;
            c.receive(1. + now / 1000., now);
            if let Some(t) = c.callback(now) {
                assert_eq!(t, c.latest);
                frames += 1;
            }
        }
        assert_eq!(frames, 60);
        assert_eq!(c.budget.detail().lighting, LiveLighting::Full);
    }

    #[test]
    fn paused_studio_keeps_full_size_without_unlearning_the_moving_budget() {
        let mut clock = Clock::new(Quality::Full);
        clock.set_parked(true);
        clock.budget = LiveBudget::replay(Quality::Full);
        for i in 0..25 {
            clock.replay(f64::from(i) * 40., true, true);
        }
        let moving = clock.budget.detail();
        assert!(moving.scale < 1.);
        let full = LiveBudget::replay(Quality::Full).detail();
        for i in 0..60 {
            let t = 4000. + f64::from(i) * 200.;
            clock.receive(t / 1000., t);
            assert!(clock.still(t).is_some());
            assert_eq!(clock.detail(true), full);
            clock.receive(t / 1000., t + 2.);
            assert_eq!(clock.still(t + 2.), None);
        }
        assert!(clock.replay(16000., true, true).is_some());
        assert_eq!(clock.budget.detail(), moving);
    }

    #[test]
    fn playing_replay_uses_every_display_callback() {
        for hz in [60, 90, 120, 144] {
            let mut clock = Clock::new(Quality::Full);
            for i in 0..hz {
                let now = f64::from(i) * 1000. / f64::from(hz) + f64::from(i % 2);
                assert!(clock.replay(now, true, false).is_some());
                assert!(!clock.pending());
            }
            // Paused camera easing still observes the live limit.
            assert!(clock.replay(1100., false, false).is_some());
            assert!(clock.replay(1108., false, false).is_none());
        }
    }

    /// The player's loop on a phone. Times in ms, the GPU's at full
    /// resolution. The page hears of a finished frame 3 ms later.
    struct Phone { hz: f64, cpu: f64, gpu: f64 }

    impl Phone {
        /// Ten seconds of playback: frames per second, resolution steps and
        /// the last scale. `hitch`: extra ms on the main thread and the GPU
        /// for the nth frame.
        fn play(&self, hitch: impl Fn(u32) -> (f64, f64)) -> (f64, u32, f64) {
            let mut clock = Clock { budget: LiveBudget::replay(Quality::Full), ..Clock::new(Quality::Full) };
            let (mut flight, mut replies) = (InFlight::default(), std::collections::VecDeque::new());
            let (mut drawn, mut steps, mut scale) = (0, 0, 1.);
            let (mut idle, mut done) = (0_f64, 0_f64);
            for i in 0..(10. * self.hz) as u32 {
                let t = f64::from(i) * 1000. / self.hz;
                if t < idle { continue; }
                while let Some(&at) = replies.front().filter(|&&at| at <= t) {
                    flight.finish(f64::max(at, idle));
                    replies.pop_front();
                }
                if !flight.room() { continue; }
                clock.replay(t, true, flight.take_behind()).unwrap();
                let now = clock.budget.detail().scale;
                steps += u32::from(now != scale);
                scale = now;
                let (cpu, gpu) = hitch(drawn);
                drawn += 1;
                idle = t + self.cpu + cpu;
                flight.submit(idle);
                done = done.max(idle) + self.gpu * scale * scale + gpu;
                replies.push_back(done + 3.);
            }
            (f64::from(drawn) / 10., steps, scale)
        }
    }

    #[test]
    fn replay_draws_at_every_refresh_that_cpu_and_gpu_each_fit_in() {
        for hz in [60., 90., 120.] {
            for (cpu, gpu) in [(0.2, 0.9), (0.6, 0.6), (0.9, 0.4), (0.85, 0.85)] {
                let phone = Phone { hz, cpu: cpu * 1000. / hz, gpu: gpu * 1000. / hz };
                let (fps, steps, _) = phone.play(|_| (0., 0.));
                assert!(fps > 0.98 * hz && steps == 0, "{hz} Hz, {cpu} + {gpu}: {fps} FPS, {steps} steps");
            }
        }
    }

    #[test]
    fn only_a_gpu_short_of_time_lowers_a_replays_resolution() {
        let phone = Phone { hz: 60., cpu: 4., gpu: 8. };
        // Slow frames on the main thread, then uploads while a clip loads.
        assert_eq!(phone.play(|n| (if n % 9 == 0 { 25. } else { 0. }, 0.)).1, 0);
        assert_eq!(phone.play(|n| (0., if n % 6 == 0 && n < 180 { 40. } else { 0. })).1, 0);
        let (fps, steps, scale) = Phone { gpu: 20., ..phone }.play(|_| (0., 0.));
        assert!(fps > 55. && steps < 5 && scale < 1., "{fps} FPS, {steps} steps to {scale}");
    }

    #[test]
    fn heavy_load_does_not_cap_recovery_at_thirty() {
        let mut c = Clock::new(Quality::Fast);
        for _ in 0..240 {
            c.budget.observe(47.);
        }
        let count = (0..60).filter(|i| {
            let now = f64::from(*i) * 1000. / 60.;
            c.receive(now / 1000., now);
            c.tick(now).is_some()
        }).count();
        assert_eq!(count, 60);
    }

    #[test]
    fn waiting_for_data_does_not_reduce_quality() {
        let mut c = Clock::new(Quality::Full);
        for i in 0..200 {
            let now = i as f64 * 400.;
            c.receive(now / 1000., now);
            c.callback(now + 100.);
            assert!(!c.pending());
        }
        assert_eq!(c.budget.detail().lighting, LiveLighting::Full);
    }

    #[test]
    fn a_pinned_clock_keeps_full_detail_on_a_software_renderer() {
        for pinned in [false, true] {
            let mut c = Clock::new(Quality::Full);
            if pinned {
                c.pin();
            }
            // Replay car mode redraws every frame (SwiftShader: 300 ms each).
            for i in 0..60 {
                c.pending = true;
                if c.callback(f64::from(i) * 300.).is_some() {
                    c.budget.drawn((740, 1100));
                }
            }
            assert_eq!(c.budget.detail().lighting == LiveLighting::Full, pinned);
        }
    }

    #[test]
    fn even_fast_replay_scales_down_on_repeated_multi_second_frames() {
        let mut c = Clock::new(Quality::Fast);
        for i in 0..4 {
            assert!(c.replay(f64::from(i) * 1500., true, true).is_some());
            // Report the scaled draw size, as Scene::draw_live does.
            let scale = c.budget.detail().scale;
            c.budget.drawn(((1280. * scale) as u32, (800. * scale) as u32));
        }
        assert!(c.budget.detail().scale < 1.);
    }

    #[test]
    fn background_tab_gaps_do_not_count_as_draws() {
        let mut c = Clock::new(Quality::Full);
        for i in 0..12 {
            let now = i as f64 * 1000.;
            c.receive(1. + now / 1000., now);
            assert!(c.callback(now).is_some());
            assert!(!c.pending());
        }
        assert_eq!(c.budget.detail().lighting, LiveLighting::Full);
    }
}
