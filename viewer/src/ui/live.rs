//! Keep the recent scene and overlap windows to retain sparse observations.
use super::model::Drive;
use crate::log::frame::Framer;
use crate::render::quality::{LiveBudget, Quality};

#[derive(Default)]
pub(super) struct Window {
    wire: Framer,
    pub drive: Drive,
    since: f64,
    next: Option<(Drive, f64)>,
    changed: bool,
}

impl Window {
    pub fn take_rollover(&mut self) -> bool {
        std::mem::take(&mut self.changed)
    }

    pub fn push(&mut self, mut bytes: &[u8]) -> Result<bool, &'static str> {
        let mut updated = false;
        while let Some(item) = self.wire.next_in(&mut bytes) {
            let r = item.map_err(|_| "Invalid live frame")?;
            let Ok((now, bytes, count)) = self.drive.reading(|b| {
                b.live_record(r).map(|()| (b.log().duration, b.live_bytes(), b.log().records))
            }) else {
                continue;
            };
            updated = true;
            if let Some((next, start)) = &self.next {
                let ready = next.reading(|b| {
                    b.live_record(r).map(|()| {
                        now - start >= 1. || b.live_bytes() >= 2 << 20 || b.log().records >= 2048
                    })
                })?;
                if ready {
                    next.inherit(&self.drive);
                    (self.drive, self.since) = self.next.take().unwrap();
                    self.changed = true;
                }
            } else if now - self.since >= 9. || bytes >= 8 << 20 || count >= 8192 {
                let next = Drive::new();
                self.drive.reading(|old| next.reading(|b| b.continue_live(old)));
                self.next = Some((next, now));
            }
        }
        Ok(updated)
    }
}

#[test]
fn fragmented_live_feed_rolls_over_without_losing_the_current_sample() {
    use crate::log::{block::Block, frame::crc32};
    let file = include_bytes!("../../testdata/speed.fsdv2");
    let mut bytes = Block::parse(&file[8..20], 8, 0)
        .unwrap()
        .expand(&file[20..])
        .unwrap();
    // The fixture holds two equal-length speed records. Replay only the first.
    bytes.truncate(bytes.len() / 2);
    let mut live = Window::default();
    let mut swaps = 0;
    for i in 0..300 {
        bytes[..8].copy_from_slice(&(i as i64 * 100_000_000).to_le_bytes());
        let crc = crc32(&[&bytes[..14], &bytes[18..]].concat());
        bytes[14..18].copy_from_slice(&crc.to_le_bytes());
        assert!(!live.push(&bytes[..17]).unwrap());
        assert!(live.push(&bytes[17..]).unwrap());
        swaps += usize::from(live.take_rollover());
        assert!(!live.take_rollover());
        assert!((live.drive.duration() - i as f64 * 0.1).abs() < 1e-8);
        // At 10 Hz, at most 20 s of speed history plus this window.
        assert!(live.drive.log().speed.len() <= 301);
        assert!(live.drive.speed_at(live.drive.duration()).is_some());
    }
    assert_eq!(swaps, 3);
    bytes[20] ^= 1;
    assert!(live.push(&bytes).is_err());
}

/// Feed the exact same checksummed records through both decoders. Sample
/// across window boundaries, including the newest observations.
#[test]
#[ignore = "needs FSDVIZ_FSDLOG recording"]
fn live_window_parity() {
    use crate::analysis::parking::feed::Feed;
    use crate::log::block::{Block, HEADER, MAGIC};
    use std::io::{Read, ErrorKind};
    fn ground(log: &crate::log::model::Log, time: f64) -> Vec<crate::log::model::Landmark> {
        use crate::analysis::{landmark_hold::held, pose::{display_pose, poses_at}};
        let poses = poses_at(&log.poses, &log.route, time);
        let now = display_pose(log, poses, time, false);
        held(&log.landmarks, poses, time, now.as_ref(), |k| !(2..=27).contains(&k))
    }
    fn road_grid(log: &crate::log::model::Log, time: f64) -> Option<f64> {
        let mut shown = None;
        crate::analysis::world::World::default().section(log, time, &mut shown);
        shown.map(|s| s.samples[0].pose.meters)
    }
    fn registration(log: &crate::log::Log, time: f64) -> Option<crate::analysis::geo::GeoFrame> {
        use crate::analysis::{geo::Registration, pose::{display_pose, poses_at}};
        let poses = poses_at(&log.poses, &log.route, time);
        let now = display_pose(log, poses, time, false);
        Registration::default().at(&log.route, poses, now.as_ref(), time)
    }
    fn roadside(drive: &Drive, time: f64) -> Option<Vec<Vec<crate::analysis::barriers::outline::Lip>>> {
        let mut memory = drive.roadside.borrow_mut();
        memory.follow(&drive.log(), time);
        let [_, known] = memory.at(time, crate::analysis::barriers::memory::EASE);
        known.map(|(side, _)| side.outline.lines.clone())
    }
    let mut file = std::fs::File::open(std::env::var("FSDVIZ_FSDLOG").unwrap()).unwrap();
    let mut magic = [0; 8];
    file.read_exact(&mut magic).unwrap();
    assert_eq!(&magic, MAGIC);
    let archive = Drive::new();
    archive.push(&magic);
    let mut live = Window::default();
    let (mut samples, mut swaps, mut peak) = (0, 0, 0);
    let mut min_overlap = f64::INFINITY;
    let mut paint = Feed::default();
    let mut prev = 0.;
    let mut header = [0; HEADER];
    loop {
        if let Err(e) = file.read_exact(&mut header) {
            assert_eq!(e.kind(), ErrorKind::UnexpectedEof);
            break;
        }
        let block = Block::parse(&header, 8, 0).unwrap();
        let mut data = vec![0; block.stored];
        file.read_exact(&mut data).unwrap();
        let records = block.expand(&data).unwrap();
        let base = live.wire.offset();
        let mut sent = 0;
        for part in records.chunks(64 << 10) {
            let updated = live.push(part).unwrap();
            // Replay votes on object classes using future reports too.
            // Give both decoders the same prefix, including at rollovers
            // inside a block. Repack only complete records as a raw block.
            let end = (live.wire.offset() - base) as usize;
            if end > sent {
                let batch = &records[sent..end];
                let size = batch.len() as u32;
                let crc = crate::log::frame::crc32(batch);
                archive.push(&[size, size, crc].map(u32::to_le_bytes).concat());
                archive.push(batch);
                sent = end;
            }
            if !updated { continue; }
            let now = live.drive.duration();
            assert_eq!(now, archive.duration());
            assert!(now >= prev);
            prev = now;
            let rolled = live.take_rollover();
            let log = live.drive.log();
            paint.follow(&log, now, true);
            if rolled {
                swaps += 1;
                min_overlap = min_overlap.min(now - live.since);
                peak = peak.max(log.heap().iter().map(|v| v.1).sum::<usize>());
                assert_eq!(ground(&log, now), ground(&archive.log(), now), "ground objects changed at {now:.3}");
                assert!(roadside(&live.drive, now) == roadside(&archive, now), "roadside changed at {now:.3}");
                assert!(registration(&log, now) == registration(&archive.log(), now), "map registration changed at {now:.3}");
                let mut sought = Feed::default();
                sought.follow(&archive.log(), now, false);
                assert!(paint == sought, "remembered paint changed at {now:.3}");
                let camera = |l: &crate::log::Log| crate::analysis::clearance::park_view(&l.gears, now, l.speed.sample(now).copied());
                assert_eq!(camera(&log), camera(&archive.log()), "park view changed at {now:.3}");
                if log.raster.sample(now).is_none() && log.lanes.packets.index_at(now).is_some() {
                    assert_eq!(road_grid(&log, now), road_grid(&archive.log(), now), "road grid shifted at {now:.3}");
                }
            }
            let time = now;
            let expected = archive.turn_signal(time);
            let shown = live.drive.turn_signal(time);
            assert_eq!(shown.map(|x| x.0), expected.map(|x| x.0), "at {time}");
            if let (Some(a), Some(b)) = (shown, expected) {
                assert!((a.1 - b.1).abs() < 1e-6, "blink restarted at {time}");
            }
            if let Some(p) = log.poses.last() {
                let all = archive.log();
                let i = all.poses.partition_point(|a| a.time < p.time);
                assert!(all.poses[i..].iter().take_while(|a| a.time == p.time).any(|a| a == p));
            }
            if let Some((_, tile)) = log.parking.last() {
                assert!(log.blob(tile.surface.jpeg).is_some());
            }
            samples += 1;
        }
        assert_eq!(sent, records.len());
    }
    assert!(samples > 0);
    eprintln!("{samples} samples, {swaps} swaps, minimum overlap {min_overlap:.3} s, peak new history {peak} bytes");
}

/// Coalesce arrivals until the next display slot. Arrival and presentation
/// share a monotonic clock in ms. Scene times are in log seconds.
pub(super) struct Clock {
    latest: f64,
    pending: bool,
    deadline: f64,
    #[cfg(any(test, target_arch = "wasm32"))]
    last_callback: Option<f64>,
    pub budget: LiveBudget,
    pub(super) parked: bool,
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
    /// Alternating idle callbacks and slow samples would keep changing
    /// resolution and discarding the average. Save the budget for motion.
    #[cfg(any(test, target_arch = "wasm32"))]
    pub fn still_park(&mut self, now: f64) -> Option<crate::render::quality::LiveDetail> {
        self.pending = true;
        self.last_callback = None;
        self.tick(now)?;
        let mut detail = self.budget.detail();
        detail.scale = 1.;
        Some(detail)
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
        self.budget.drawn(size);
        // A slow draw also costs the mandatory yield. Otherwise a mix of
        // fast and slow frames can look sustainable while missing 50 Hz.
        let cost = self.spent(start, draw_ms);
        if measure {
            self.budget.observe(cost);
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
mod clock_tests {
    use super::{Clock, LiveBudget, Quality};
    use crate::ui::timeline::InFlight;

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
    use crate::render::quality::LiveLighting;

    #[test]
    fn recurring_overruns_count_the_time_reserved_for_qtcar() {
        let mut c = Clock::new(Quality::Full);
        // 19.4 ms of drawing on average appears to clear 50 Hz. Every
        // other draw must yield another 5.45 ms, leaving only 45 Hz.
        let mut done = 0_f64;
        for i in 0..8 {
            let start = done.max(c.deadline);
            c.receive(start / 1000., start);
            assert!(c.tick(start).is_some());
            let draw = if i % 2 == 0 { 17. } else { 21.8 };
            c.native_draw((740, 1100), start, draw, true);
            done = start + draw;
        }
        assert_eq!(c.budget.detail().lighting, LiveLighting::Compact);
        assert_eq!(c.budget.detail().scale, 1.);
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
            assert_eq!(clock.still_park(t), Some(full));
            assert_eq!(clock.still_park(t + 2.), None);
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
