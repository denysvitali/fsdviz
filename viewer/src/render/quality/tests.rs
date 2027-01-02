use super::*;

#[test]
fn software_detection() {
    assert!(software_renderer("Google SwiftShader"));
    assert!(software_renderer("llvmpipe (LLVM 17.0, 256 bits)"));
    assert!(!software_renderer("ANGLE (Apple, Apple M1, OpenGL 4.1)"));
    assert_eq!(Quality::for_adapter("SwiftShader Device"), Quality::Fast);
    assert_eq!(Quality::for_adapter(""), Quality::Full);
    assert_eq!(Quality::parse("FULL"), Some(Quality::Full));
}

#[test]
fn budgets() {
    assert_eq!(Quality::Fast.budget().shadow_map, 0);
    assert_eq!(Quality::Fast.budget().msaa, 1);
    assert_eq!(Quality::Full.budget().shadow_map, 2048);
    assert!(Quality::Full.budget().tone_map);
}

#[test]
fn pixel_ratio_caps_pixel_count() {
    assert_eq!(pixel_ratio(1280.0, 800.0, 3.0, Quality::Full, false, 0), 2.0);
    assert_eq!(pixel_ratio(400.0, 300.0, 2.0, Quality::Fast, false, 0), 2.0);
    assert_eq!(pixel_ratio(396.0, 570.0, 1.0, Quality::Fast, false, 0), 2.0);
    assert_eq!(pixel_ratio(396.0, 570.0, 1.0, Quality::Fast, true, 0), 1.0);
    // Just over the 2× limit, fill the available budget without
    // dropping all the way to 1.5×.
    let phone = pixel_ratio(432., 620., 2., Quality::Fast, false, 0);
    assert!(phone > 1.95 && phone * phone * 432. * 620. <= 1_048_577.);
    let r = pixel_ratio(1280.0, 800.0, 2.0, Quality::Fast, false, 0);
    assert!((r - (1_048_576.0f64 / 1_024_000.0).sqrt()).abs() < 1e-12);
    let playing = pixel_ratio(1280.0, 800.0, 2.0, Quality::Fast, true, 0);
    let slow = pixel_ratio(1280.0, 800.0, 2.0, Quality::Fast, true, 3);
    assert!(slow < playing && playing < r);
}

fn window(b: &mut LiveBudget, ms: f64) {
    for _ in 0..24 {
        b.observe(ms);
        if b.samples == 0 {
            break;
        }
    }
}

#[test]
fn live_reacts_early_to_sustained_misses_but_waits_at_the_threshold() {
    let mut b = LiveBudget::new(Quality::Full);
    for _ in 0..8 {
        b.observe(19.8);
    }
    assert_eq!(b.detail().lighting, LiveLighting::Full);
    for _ in 0..8 {
        b.observe(24.);
    }
    assert_eq!(b.detail().lighting, LiveLighting::Compact);
    window(&mut b, 11.);
    assert_eq!(b.detail().lighting, LiveLighting::Full);
    for _ in 0..8 {
        b.observe(20.5);
    }
    assert_eq!(b.detail().lighting, LiveLighting::Compact);
}

#[test]
fn live_does_not_average_missed_deadlines_into_an_earlier_easy_scene() {
    for easy in [8, 16] {
        let mut b = LiveBudget::new(Quality::Full);
        for _ in 0..easy { b.observe(11.); }
        for _ in 0..7 { b.observe(20.8); }
        assert_eq!(b.detail().lighting, LiveLighting::Full);
        b.observe(20.8);
        assert_eq!(b.detail().lighting, LiveLighting::Compact);
        assert_eq!(b.detail().scale, 1.);
    }
}

#[test]
fn severe_overload_steps_down_after_three_but_one_compile_does_not() {
    let mut b = LiveBudget::new(Quality::Full);
    for ms in [430., 14., 17.] { b.observe(ms); }
    assert_eq!(b.detail().lighting, LiveLighting::Full);
    for _ in 3..24 { b.observe(16.); }
    for ms in [760., 810., 900.] { b.observe(ms); }
    assert_eq!(b.detail().lighting, LiveLighting::Compact);
}

#[test]
fn sustained_overruns_at_handoff_reduce_detail_before_the_first_eight_draws() {
    let mut b = LiveBudget::new(Quality::Fast);
    b.drawn((740, 1100));
    for ms in [33., 28., 27.] { b.observe(ms); }
    assert_eq!(b.detail().scale, 0.875);
    for ms in [32., 17., 30.] { b.observe(ms); }
    assert_eq!(b.detail().scale, 0.875);
}

#[test]
fn two_slow_draws_at_handoff_need_a_third_over_budget() {
    for (middle, scale) in [(19.5, 1.), (19.8, 0.625)] {
        let mut b = LiveBudget::new(Quality::Fast);
        b.drawn((1920, 1100));
        for ms in [36.75, middle, 28.] { b.observe(ms); }
        assert_eq!(b.detail().scale, scale);
    }
    let mut b = LiveBudget::new(Quality::Full);
    for ms in [300., 19.9, 19.8] { b.observe(ms); }
    assert_eq!(b.detail().lighting, LiveLighting::Full);
}

#[test]
fn wide_software_handoff_keeps_the_sharpest_size_likely_to_fit() {
    for (ms, scale) in [(19.8, 0.875), (20.5, 0.75), (26., 0.625), (31., 0.625), (74., 0.625)] {
        let mut b = LiveBudget::new(Quality::Fast);
        b.drawn((1920, 1100));
        window(&mut b, ms);
        assert_eq!(b.detail().scale, scale);
        window(&mut b, 11.);
        assert_eq!(b.detail().scale, scale + 0.125);
    }
}

#[test]
fn wide_start_observes_a_full_group_but_respects_the_measured_best_size() {
    let mut b = LiveBudget::new(Quality::Fast);
    b.drawn((1920, 1100));
    for ms in [18., 31., 32., 36., 35., 33., 34., 38.] { b.observe(ms); }
    assert_eq!(b.detail().scale, 0.625);
    // Scaling didn't help. The handoff shortcut must not keep
    // discarding the best measured size on a CPU-bound display.
    for _ in 0..2 { window(&mut b, 31.); }
    for _ in 0..8 {
        assert_eq!(b.detail().scale, 1.);
        window(&mut b, 31.);
    }
}

#[test]
fn expensive_retries_preserve_a_rolling_second_and_recover_full_detail() {
    for (full, compact) in [(40., 14.), (75., 14.), (84., 12.), (43., 19.)] {
        let mut b = LiveBudget::new(Quality::Full);
        window(&mut b, full);
        let mut elapsed = 0.;
        let mut probes = 0;
        let mut times = std::collections::VecDeque::new();
        while elapsed < 12_000. {
            let ms = if b.detail().lighting == LiveLighting::Full {
                probes += 1;
                full
            } else { compact };
            b.observe(ms);
            elapsed += ms.max(1000. / f64::from(LiveBudget::TARGET_HZ));
            while times.front().is_some_and(|&t| elapsed - t > 1000.) { times.pop_front(); }
            if elapsed > 1000. { assert!(times.len() >= 50, "{full} / {compact} at {elapsed}"); }
            times.push_back(elapsed);
        }
        assert!(probes > 0);
        for _ in 0..1000 { b.observe(10.); }
        assert_eq!(b.detail().lighting, LiveLighting::Full);
    }
}

#[test]
fn catastrophic_probes_wait_for_a_change_in_cost() {
    let mut b = LiveBudget::new(Quality::Full);
    for _ in 0..2 {
        window(&mut b, 300.);
        for _ in 0..40 {
            if b.detail().lighting == LiveLighting::Full { break; }
            window(&mut b, 14.);
        }
        assert_eq!(b.detail().lighting, LiveLighting::Full);
    }
    window(&mut b, 300.);
    for _ in 0..100 { window(&mut b, 14.); }
    assert_eq!(b.detail().lighting, LiveLighting::Compact);
    window(&mut b, 10.);
    assert_eq!(b.detail().lighting, LiveLighting::Full);
}

#[test]
fn live_starts_native_even_with_software_shading() {
    for quality in [Quality::Full, Quality::Fast] {
        let b = LiveBudget::new(quality);
        let d = b.detail();
        assert_eq!(d.lighting, if quality == Quality::Full { LiveLighting::Full } else { LiveLighting::Fast });
        for size in [(740., 1100.), (1920., 1100.)] {
            assert_eq!(d.ratio(size.0, size.1, 1.), 1.);
        }
        assert_eq!(d.ratio(350., 480., 3.), 2.);
        assert!(d.ratio(4096., 4096., 1.) < 0.4);
    }
}

#[test]
fn live_retests_full_detail_on_panel_resize_only() {
    for quality in [Quality::Fast, Quality::Full] {
        let mut b = LiveBudget::new(quality);
        b.drawn((1920, 1100));
        for ms in [90., 80., 70., 60., 55., 48., 44., 40.] {
            let ratio = b.detail().scale;
            b.drawn(((1920. * ratio).round() as u32, (1100. * ratio).round() as u32));
            b.adapt(ms);
        }
        assert!(b.detail().scale < 1.);
        let scale = b.detail().scale;
        b.drawn(((740. * scale).round() as u32, (1100. * scale).round() as u32));
        assert_eq!(b.detail(), LiveBudget::new(quality).detail());
    }
}

#[test]
fn live_drops_shadows_before_resolution_and_ignores_isolated_hitches() {
    let mut b = LiveBudget::new(Quality::Full);
    for _ in 0..10 {
        b.observe(310.);
        for _ in 1..24 {
            b.observe(16.7);
        }
    }
    assert_eq!(b.detail().lighting, LiveLighting::Full);
    window(&mut b, 25.);
    assert_eq!(b.detail().lighting, LiveLighting::Compact);
    assert_eq!(b.detail().scale, 1.);
    window(&mut b, 25.);
    assert_eq!(b.detail().lighting, LiveLighting::Unshadowed);
    assert_eq!(b.detail().scale, 1.);
    window(&mut b, 25.);
    assert_eq!(b.detail().scale, 0.875);
    window(&mut b, 12.);
    assert_eq!(b.detail().scale, 1.);
    assert_eq!(b.detail().lighting, LiveLighting::Unshadowed);
    window(&mut b, 12.);
    window(&mut b, 16.7);
    assert_eq!(b.detail().lighting, LiveLighting::Compact);
    window(&mut b, 16.7);
    assert_eq!(b.detail().lighting, LiveLighting::Full);
}

#[test]
fn live_retries_detail_when_near_the_target() {
    for quality in [Quality::Full, Quality::Fast] {
        let mut b = LiveBudget::new(quality);
        let top = b.detail();
        window(&mut b, 24.);
        let lower = b.detail();
        assert_ne!(top, lower);
        for _ in 0..7 {
            window(&mut b, 19.);
            assert_eq!(b.detail(), lower);
        }
        window(&mut b, 19.);
        assert_eq!(b.detail(), top);
        // A failed probe needs real headroom before another try.
        window(&mut b, 24.);
        for _ in 0..40 {
            window(&mut b, 19.);
            assert_eq!(b.detail(), lower);
        }
        for _ in 0..10 {
            window(&mut b, 16.7);
        }
        assert_eq!(b.detail(), top);
    }
}

#[test]
fn live_avoids_oscillation_after_a_failed_probe() {
    let mut b = LiveBudget::new(Quality::Fast);
    window(&mut b, 23.);
    window(&mut b, 16.);
    window(&mut b, 16.);
    assert_eq!(b.detail().scale, 1.);
    window(&mut b, 23.);
    for _ in 0..9 {
        window(&mut b, 16.);
        assert_eq!(b.detail().scale, 0.875);
    }
    window(&mut b, 16.);
    assert_eq!(b.detail().scale, 1.);
}

#[test]
fn a_single_quick_window_after_a_marginal_one_does_not_trigger_an_upgrade() {
    let mut b = LiveBudget::new(Quality::Fast);
    window(&mut b, 23.);
    for ms in [18.4, 17.2, 18.6, 17.5, 18.8, 17.8, 19.] {
        window(&mut b, ms);
        assert_eq!(b.detail().scale, 0.875);
    }
    window(&mut b, 18.4);
    assert_eq!(b.detail().scale, 1.);
}

#[test]
fn recovering_one_step_does_not_forget_a_failed_higher_resolution() {
    let mut b = LiveBudget::new(Quality::Fast);
    b.drawn((1920, 1100));
    window(&mut b, 31.);
    // The 1200px render can briefly afford a trial at 1440px.
    for _ in 0..2 { window(&mut b, 17.4); }
    assert_eq!(b.detail().scale, 0.75);
    // Both sizes miss budget. Recover from 960px to 1200px.
    for ms in [22., 23., 16., 16.] { window(&mut b, ms); }
    assert_eq!(b.detail().scale, 0.625);
    for _ in 0..9 {
        window(&mut b, 17.4);
        assert_eq!(b.detail().scale, 0.625);
    }
    window(&mut b, 17.4);
    assert_eq!(b.detail().scale, 0.75);
    for _ in 0..3 { window(&mut b, 11.); }
    assert_eq!(b.detail().scale, 1.);
}

#[test]
fn live_buys_back_detail_after_cold_start_but_remembers_a_failed_step() {
    let mut b = LiveBudget::new(Quality::Fast);
    for ms in [59., 54., 48., 25.] {
        b.adapt(ms);
    }
    assert_eq!(b.detail().scale, 0.625);
    for _ in 0..8 {
        window(&mut b, 25.);
    }
    assert_eq!(b.detail().scale, 0.75);
    for _ in 0..8 {
        window(&mut b, 25.5);
    }
    assert_eq!(b.detail().scale, 0.875);
    window(&mut b, 35.);
    for _ in 0..100 {
        window(&mut b, 25.5);
        assert_eq!(b.detail().scale, 0.75);
    }
    window(&mut b, 10.);
    assert_eq!(b.detail().scale, 0.875);
}

#[test]
fn costly_sun_retries_end_early_and_back_off() {
    let mut b = LiveBudget::new(Quality::Full);
    window(&mut b, 26.);
    window(&mut b, 11.);
    for delay in [10, 18, 26, 26] {
        for _ in 0..8 {
            assert_eq!(b.detail().lighting, LiveLighting::Full);
            b.observe(26.);
        }
        for _ in 1..delay {
            window(&mut b, 11.);
            assert_eq!(b.detail().lighting, LiveLighting::Compact);
            assert_eq!(b.detail().scale, 1.);
        }
        window(&mut b, 11.);
    }
    assert_eq!(b.detail().lighting, LiveLighting::Full);
    window(&mut b, 16.7); // successful trial clears the backoff
    window(&mut b, 26.);
    window(&mut b, 11.);
    assert_eq!(b.detail().lighting, LiveLighting::Full);
}

#[test]
fn lighter_scene_can_skip_backoff_without_repeated_probes() {
    let mut b = LiveBudget::new(Quality::Full);
    for ms in [23., 16.7, 16.7, 23., 16.7] {
        window(&mut b, ms);
    }
    assert_eq!(b.detail().lighting, LiveLighting::Compact);
    window(&mut b, 11.);
    assert_eq!(b.detail().lighting, LiveLighting::Full);
    window(&mut b, 23.);
    window(&mut b, 11.);
    assert_eq!(b.detail().lighting, LiveLighting::Compact);
}

#[test]
fn live_stays_legible_and_recovers_from_severe_overload() {
    for q in [Quality::Full, Quality::Fast] {
        let mut b = LiveBudget::new(q);
        for ms in [90., 80., 70., 60., 55., 48., 44., 40.] {
            b.adapt(ms);
            assert!(b.detail().scale >= 0.625);
        }
        for _ in 0..8 {
            window(&mut b, 10.);
        }
        assert_eq!(b.detail(), LiveBudget::new(q).detail());
    }
}

#[test]
fn wide_panels_can_spend_fewer_pixels_without_blurring_the_small_pane() {
    for (panel, floor) in [((740, 1100), 0.625), ((1920, 1100), 0.5)] {
        let mut b = LiveBudget::new(Quality::Fast);
        b.drawn(panel);
        for ms in [37., 32., 26., 22.] {
            b.adapt(ms);
        }
        assert_eq!(b.detail().scale, floor);
        // An overloaded wide pane must regain detail on a lighter scene.
        for _ in 0..5 { window(&mut b, 10.); }
        assert_eq!(b.detail().scale, 1.);
    }
}

#[test]
fn half_size_must_actually_help_on_a_wide_pane() {
    let mut b = LiveBudget::new(Quality::Fast);
    b.drawn((1920, 1100));
    for ms in [31., 27., 23., 21., 21.] { b.adapt(ms); }
    assert_eq!(b.detail().scale, 0.625);
}

#[test]
fn a_failed_trial_does_not_immediately_win_the_next_sweep() {
    let mut b = LiveBudget::new(Quality::Fast);
    b.drawn((1920, 1100));
    for ms in [33., 30., 27., 24., 17., 17.] { window(&mut b, ms); }
    assert_eq!(b.detail().scale, 0.625);
    window(&mut b, 22.);
    assert_eq!(b.detail().scale, 0.5);
    window(&mut b, 22.5);
    assert_eq!(b.detail().scale, 0.5);
    for _ in 0..8 { window(&mut b, 21.); }
    assert_eq!(b.detail().scale, 0.625);
}

#[test]
fn a_lighter_scene_that_still_misses_fifty_does_not_trigger_a_one_frame_upgrade() {
    let mut b = LiveBudget::new(Quality::Fast);
    b.drawn((1920, 1100));
    for ms in [36., 33., 31., 27., 29.] { b.adapt(ms); }
    assert_eq!(b.detail().scale, 0.625);
    window(&mut b, 21.);
    assert_eq!(b.detail().scale, 0.625);
    window(&mut b, 11.);
    assert_eq!(b.detail().scale, 0.75);
}

#[test]
fn live_preserves_throughput_if_no_size_reaches_fifty() {
    let mut b = LiveBudget::new(Quality::Fast);
    for ms in [40., 31., 21., 28.] {
        b.adapt(ms);
    }
    // The smallest target was slower. Don't buy sharpness at 31 ms.
    assert_eq!(b.detail().scale, 0.75);
    for _ in 0..80 {
        b.adapt(21.);
        assert!(b.detail().scale >= 0.75);
    }
    b.adapt(11.);
    assert!(b.detail().scale > 0.75);
}

#[test]
fn live_leaves_headroom_for_input_and_frame_pacing_at_fifty() {
    let mut b = LiveBudget::new(Quality::Full);
    window(&mut b, 19.4);
    assert_eq!(b.detail().lighting, LiveLighting::Full);
    window(&mut b, 19.9);
    assert_eq!(b.detail().lighting, LiveLighting::Compact);
}

#[test]
fn live_keeps_native_resolution_if_scaling_only_wastes_detail() {
    let mut b = LiveBudget::new(Quality::Full);
    for _ in 0..80 {
        b.adapt(25.);
    }
    assert_eq!(b.detail().lighting, LiveLighting::Full);
    assert_eq!(b.detail().scale, 1.);
    b.adapt(35.);
    assert_eq!(b.detail().lighting, LiveLighting::Compact);
}

#[test]
fn fast_budget_steps_down_without_losing_paused_detail() {
    let mut b = FrameBudget::default();
    let mut t = 1.;
    b.adapt(t, Quality::Fast);
    for pixels in [320_000., 180_000., 96_000., 60_000., 60_000.] {
        let r = b.ratio(1280., 800., 1., Quality::Fast, true);
        assert_eq!((r * r * 1280. * 800.).round(), pixels);
        assert_eq!(b.ratio(1280., 800., 1., Quality::Fast, false), 1.);
        for _ in 0..32 {
            t += 50.;
            b.adapt(t, Quality::Fast);
        }
    }
}

#[test]
fn sustained_fast_overload_drops_extra_geometry_early() {
    let mut b = FrameBudget::default();
    for i in 0..8 {
        assert!(!b.adapt(1. + 80. * f64::from(i), Quality::Fast));
    }
    assert!(!b.constrained());
    assert!(b.adapt(641., Quality::Fast));
    assert!(b.constrained());
    for i in 1..=96 {
        b.adapt(641. + 16. * f64::from(i), Quality::Fast);
    }
    assert!(!b.constrained());
}

#[test]
fn fast_responds_to_overload_after_a_quick_start_and_rechecks_each_step() {
    let mut b = FrameBudget::default();
    let mut t = 1.;
    b.adapt(t, Quality::Fast);
    for ms in [16., 16., 80., 80., 80., 80., 80., 80., 80.] {
        t += ms;
        assert!(!b.adapt(t, Quality::Fast));
    }
    // Two quick draws, then eight capped at 66 ms, average 56 ms.
    t += 80.;
    assert!(b.adapt(t, Quality::Fast));
    for i in 1..=8 {
        t += 80.;
        assert_eq!(b.adapt(t, Quality::Fast), i == 8);
    }
    assert_eq!(b.level, 2);
}

#[test]
fn frame_budget_recovers_after_sustained_headroom() {
    let mut b = FrameBudget::default();
    let full = Quality::Full;
    let ratio = |b: &FrameBudget| b.ratio(1920.0, 1080.0, 2.0, full, true);
    assert_eq!(ratio(&b), 1.0);
    let mut t = 1.0;
    b.adapt(t, full);
    for _ in 0..32 {
        t += 40.0;
        b.adapt(t, full);
    }
    assert_eq!(ratio(&b), 0.85);
    assert_eq!(b.ratio(1920.0, 1080.0, 2.0, full, false), 2.0);
    t += 5000.0;
    assert!(!b.adapt(t, full));
    for _ in 0..95 {
        t += 16.0;
        assert!(!b.adapt(t, full));
    }
    assert!(b.adapt(t + 16.0, full));
    assert_eq!(ratio(&b), 1.0);
}

#[test]
fn frame_budget_rarely_retries_a_size_that_keeps_failing() {
    let (mut b, mut now, mut steps) = (FrameBudget::default(), 1., 0);
    // Five minutes in a scene that only fits the first step down.
    while now < 300_000. {
        now += if b.level == 0 { 28. } else { 16.7 };
        steps += u32::from(b.adapt(now, Quality::Full));
    }
    assert!(steps < 20, "{steps} steps");
    // A lighter scene gets its pixels back.
    for _ in 0..32 * 100 {
        now += 12.;
        b.adapt(now, Quality::Full);
    }
    assert_eq!((b.level, b.wait), (0, 0));
}

#[test]
fn frame_rate() {
    let mut r = FrameRate::new(0.0);
    for _ in 0..30 {
        r.complete();
    }
    assert!((r.read(500.0) - 60.0).abs() < 1e-9);
}

#[test]
fn scenery_is_the_first_thing_adaptive_quality_drops() {
    let mut live = LiveBudget::new(Quality::Full);
    assert_eq!(live.detail().scenery(false), SceneryDetail::Full);
    // Slow frames step down; scenery goes before the resolution does.
    for _ in 0..64 {
        live.observe(40.);
        if live.detail().scale < 1. {
            break;
        }
    }
    assert!(live.detail().scale < 1. && live.detail().scenery(false) == SceneryDetail::Off);
    assert_eq!(LiveBudget::new(Quality::Fast).detail().scenery(false), SceneryDetail::Off);
    assert!(SceneryDetail::Off.radius() == 0. && SceneryDetail::Near.radius() < SceneryDetail::Full.radius());
}

#[test]
fn slow_frames_never_take_the_road_off_the_map() {
    let mut live = LiveBudget::new(Quality::Full);
    let mut lightings = vec![];
    for i in 0..4096 {
        // Overload, recovery and trials pass through every step.
        live.observe(if i / 256 % 2 == 0 { 45. } else { 12. });
        let detail = live.detail();
        assert_ne!(detail.scenery(true), SceneryDetail::Off, "{detail:?}");
        lightings.push(detail.lighting);
    }
    assert!(lightings.contains(&LiveLighting::Unshadowed) && lightings.contains(&LiveLighting::Full));
}

#[test]
fn replay_reacts_to_recurring_missed_refreshes_but_tolerates_a_few_hitches() {
    let mut b = LiveBudget::replay(Quality::Full);
    for i in 0..240 { b.observe(if i % 24 == 4 || i % 48 < 10 { 34. } else { 16.7 }); }
    assert_eq!(b.detail().scale, 1.);
    for i in 0..48 { b.observe(if i % 8 == 4 { 34. } else { 16.7 }); }
    assert!(b.detail().scale < 1.);
    assert_eq!(b.detail().lighting, LiveLighting::Full);
}

#[test]
fn a_replay_rarely_retries_a_resolution_that_keeps_failing() {
    let mut b = LiveBudget::replay(Quality::Full);
    let (mut steps, mut scale) = (0, 1.);
    // Five minutes at 60 Hz.
    for i in 0..5 * 60 * 60 {
        b.observe(if scale == 1. && i % 8 == 4 { 34. } else { 16.7 });
        steps += u32::from(b.detail().scale != scale);
        scale = b.detail().scale;
    }
    assert!(scale == 0.94 && steps < 20, "{steps} steps to {scale}");
}

#[test]
fn a_replay_keeps_its_world_however_slow_the_frames_are() {
    for (quality, scenery) in [(Quality::Full, SceneryDetail::Full), (Quality::Fast, SceneryDetail::Near)] {
        for ms in [25., 40., 90., 400.] {
            let mut b = LiveBudget::replay(quality);
            b.drawn((1920, 1080));
            let mut last = b.detail();
            for i in 0..2000 {
                // A slow stretch, then an easy one.
                b.observe(if i < 1000 { ms } else { 12. });
                let now = b.detail();
                assert_eq!(now.scenery(false), scenery, "{quality:?} {ms} {i}");
                assert_eq!(now.lighting, last.lighting);
                last = now;
            }
            assert_eq!(last, LiveBudget::replay(quality).detail());
            // A resized window starts over without turning live.
            b.drawn((640, 480));
            assert!(b.detail().replay);
        }
    }
}

#[test]
fn both_ladders_reach_their_smallest_scale_together() {
    let steps = LiveBudget::SCALES.iter().zip(LiveBudget::REPLAY);
    assert!(steps.clone().all(|(&live, scale)| (live <= 0.5) == (scale <= 0.5)));
    assert!(LiveBudget::REPLAY.windows(2).all(|w| w[1] < w[0]));
}

#[test]
fn a_hot_computer_gets_no_trials_of_more_detail() {
    let mut b = LiveBudget::driving(Quality::Full);
    b.hold(1);
    for _ in 0..40 { window(&mut b, 8.); }
    assert_eq!(b.detail().lighting, LiveLighting::Compact);
    // It still gives way to a heavy scene, then climbs back on its own.
    for _ in 0..2 { window(&mut b, 24.); }
    assert!(b.detail().lighting != LiveLighting::Compact);
    b.hold(0);
    for _ in 0..80 { window(&mut b, 8.); }
    assert_eq!(b.detail().lighting, LiveLighting::Full);
}
