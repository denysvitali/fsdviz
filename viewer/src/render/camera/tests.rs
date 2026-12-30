use super::{shots::*, *};

#[test]
fn the_camera_stays_above_a_crest_and_flat_roads_leave_it_alone() {
    for view in [View::Follow, View::Chase, View::Wide, View::Orbit] {
        let mut rig = CameraRig::new(view, 0.6);
        let level = (rig.eye(), rig.target());
        assert!(!rig.climb(0., |_| 0.) && (rig.eye(), rig.target()) == level);
        // The road behind the car is higher than the car.
        let hill = |p: Vec2| 0.5 * p.y;
        rig.climb(0., hill);
        assert!(rig.eye().y > hill(rig.eye().xz()) + 1., "{view:?}");
        rig.climb(0., |_| 0.);
        assert_eq!((rig.eye(), rig.target()), level);
    }
}

#[test]
fn long_vehicle_only_reaches_the_view_when_turned() {
    let view = Frustum::new(Mat4::IDENTITY);
    let body = Mat4::from_translation(Vec3::X * 4.);
    let half = Vec3::new(1., 1., 2.);
    let turned = body * Mat4::from_rotation_y(std::f32::consts::FRAC_PI_2);
    assert!(!view.intersects(body, Vec3::ZERO, half));
    assert!(!view.intersects(turned, Vec3::ZERO, half));
    assert!(view.intersects(turned * Mat4::from_scale(Vec3::new(1., 1., 1.6)), Vec3::ZERO, half));
    assert!(view.intersects(turned, -Vec3::Z, half));
}

#[test]
fn keep_partly_visible_traffic() {
    let f = Frustum::new(Mat4::IDENTITY);
    assert!(f.visible(Vec3::ZERO, 0.1));
    assert!(f.visible(Vec3::X * 1.5, 0.6));
    assert!(!f.visible(-Vec3::Y * 1.5, 0.4));
}

fn close(a: Vec3, b: Vec3) -> bool {
    (a - b).length() < 1e-3
}

struct Straight {
    speed: f64,
    turn_rate: f64,
}

impl Drive for Straight {
    fn duration(&self) -> f64 {
        100.0
    }
    fn speed(&self, t: f64) -> Option<f64> {
        (0.0..=100.0).contains(&t).then_some(self.speed)
    }
    fn heading(&self, _from: f64, t: f64) -> Option<f64> {
        Some(t * self.turn_rate)
    }
}

#[test]
fn view_names_round_trip() {
    for v in View::ALL {
        assert_eq!(View::parse(v.name()), Some(v));
    }
    assert_eq!(View::parse("overhead"), Some(View::Overhead));
    assert_eq!(View::parse("nope"), None);
}

#[test]
fn glides_from_above_into_the_untouched_preset() {
    let mut rig = CameraRig::new(View::Follow, 1.6);
    rig.frame_live(1.6);
    let home = (rig.eye(), rig.target());
    assert!(rig.glide(0.));
    let mut last = rig.eye();
    assert!(last.y > 30. && rig.target() == home.1);
    for i in 1..=200 {
        assert!(rig.glide(i as f32 / 200.) || i > 195);
        let eye = rig.eye();
        assert!(eye.y <= last.y + 1e-4 && (eye - last).length() < 1.2);
        last = eye;
    }
    assert_eq!((rig.eye(), rig.target()), home);
    assert!(!rig.glide(1.));
    // Picking a view ends it.
    rig.glide(0.3);
    rig.set_view(View::Wide);
    assert_eq!(rig.eye(), CameraRig::new(View::Wide, 1.6).eye());
}

#[test]
fn wide_reframes_on_rotation_until_the_user_moves_it() {
    let mut rig = CameraRig::new(View::Wide, 1.6);
    rig.set_aspect(0.65);
    let portrait = CameraRig::new(View::Wide, 0.65);
    assert_eq!(rig.view_projection(), portrait.view_projection());
    rig.jump(|o| o.rotate(70., 0., 500.));
    let eye = rig.eye();
    rig.set_aspect(1.6);
    assert_eq!(rig.eye(), eye);
}

#[test]
fn chase_keeps_the_skyline_above_the_roof_and_the_bumper_clear_of_controls() {
    for aspect in [0.5, 0.75, 1., 1.6, 2.1] {
        let mut rig = CameraRig::new(View::Chase, 1.6).on_page();
        rig.set_aspect(aspect);
        let vp = rig.view_projection();
        let row = |y, z| (1. - vp.project_point3(Vec3::new(0., y, z)).y) * 0.5;
        assert!((0.36..0.45).contains(&row(0., -500.)));
        assert!(row(1.6, 0.) > 0.48);
        assert!((0.63..0.79).contains(&row(0., 2.5)));
        assert!(rig.lean(0.1));
        assert_car_in_frame(&rig);
    }
}

#[test]
fn camera_presets() {
    for aspect in [0.65, 1.6, 2.1] {
        let camera = CameraRig::new(View::Wide, aspect);
        let screen = |z| (1.0 - camera.view_projection().project_point3(Vec3::new(0., 0., z)).y) * 0.5;
        assert!((0.64..0.78).contains(&screen(0.0)));
        assert!(screen(2.5) < 0.86);
        assert!(screen(-40.0) > 0.26);
        assert!(screen(0.0) - screen(-40.0) > 0.21);
        if aspect >= 1.35 {
            assert!((0.29..0.34).contains(&screen(-500.)));
            let roof = camera.view_projection().project_point3(Vec3::new(0., 1.42, 0.));
            assert!((0.58..0.64).contains(&((1. - roof.y) * 0.5)));
        }
    }
    let driver = preset(View::Driver, 1.6);
    assert_eq!(driver.zoom, 0.77);
    assert_eq!(preset(View::Follow, 1.6).target.z, -5.4);
    let portrait = CameraRig::new(View::Follow, 0.69);
    let rear = portrait.view_projection().project_point3(Vec3::new(0., 0., 2.4));
    assert!((0.65..0.76).contains(&((1. - rear.y) * 0.5)));
    // Portrait screens back the detail camera off.
    assert!(close(preset(View::Detail, 0.5).eye, Vec3::new(8.2, 3.3, -9.7)));
    assert_eq!(preset(View::Detail, 2.0).eye, Vec3::new(4.1, 1.65, -4.85));
}

#[test]
fn connection_frames_the_port_once_and_unplugging_restores_park() {
    for aspect in [0.55, 1., 1.75] {
        let mut rig = CameraRig::new(View::Orbit, aspect);
        rig.frame_live(aspect);
        let studio = rig.eye();
        rig.frame_charger(true);
        assert!(rig.eye().x < 0. && rig.eye().z > 0.);
        for point in [Vec3::new(-1.36, 2.04, 3.98), Vec3::new(-0.9, 0.8, 1.9), Vec3::new(0.91, 0.6, -2.35)] {
            let clip = rig.view_projection().project_point3(point);
            assert!(clip.x.abs() < 1. && clip.y.abs() < 1.);
        }
        rig.jump(|o| o.rotate(100., 20., 1100.));
        let moved = rig.eye();
        rig.frame_charger(true);
        assert_eq!(rig.eye(), moved);
        rig.frame_charger(false);
        assert_eq!(rig.eye(), studio);
    }
}

#[test]
fn park_frames_the_car_under_the_controls_and_keeps_drag_across_scaling() {
    let aspect = 1920. / 1100.;
    let mut rig = CameraRig::new(View::Orbit, aspect);
    rig.frame_live(aspect);
    // Normalized leader endpoints measured on the full-width QtCar
    // pane. Allow space between each line and the bodywork.
    let check_labels = |rig: &CameraRig| {
        for (point, x, y) in [
            (Vec3::new(0., 0.77, -2.), 0.323, 0.479), // frunk
            (Vec3::new(0., 1.44, 0.), 0.530, 0.325), // roof lock
            (Vec3::new(0., 1., 2.), 0.682, 0.400), // trunk
        ] {
            let p = rig.view_projection().project_point3(point);
            assert!(((1. + p.x) * 0.5 - x).abs() < 0.02);
            assert!(((1. - p.y) * 0.5 - y).abs() < 0.05);
        }
    };
    check_labels(&rig);
    // A rear three-quarter shot also puts the nose on the left.
    // Check the driver's front wheel is closer and the lens is low.
    let initial = rig.eye();
    assert!(initial.x < -5. && initial.z < -6.);
    assert!((1.1..1.5).contains(&initial.y));
    rig.jump(|o| o.rotate(100., 20., 1100.));
    let turned = rig.eye();
    assert_ne!(initial, turned);
    rig.frame_live(aspect);
    assert_eq!(turned, rig.eye());
    rig.settle(0.5);
    assert!(rig.eye().distance(initial) < turned.distance(initial));
    rig.settle(1.);
    check_labels(&rig);
    rig.set_view(View::Follow);
    rig.frame_live(aspect);
    let mut driving = CameraRig::new(View::Follow, aspect);
    driving.frame_live(aspect);
    assert_eq!(rig.view_projection(), driving.view_projection());
}

#[test]
fn reversing_looks_down_on_the_car_and_the_ground_behind_it() {
    for aspect in [0.55, 0.85, 1.25, 1.9] {
        let mut rig = CameraRig::new(View::Follow, aspect);
        rig.frame_live(aspect);
        let drive = rig.eye();
        let reverse = ParkView { lift: 1., forward: 0. };
        assert!(rig.frame_park(reverse) && !rig.frame_park(reverse));
        let vp = rig.view_projection();
        // Nose to 2.5 m behind the bumper, mirrors included, on screen.
        for x in [-1.1, 1.1] {
            for z in [-2.4, 2.4 + 2.5] {
                let p = vp.project_point3(Vec3::new(x, 0., z));
                assert!(p.x.abs() < 0.95 && p.y.abs() < 0.95, "{aspect}: {z} {p}");
            }
        }
        // Steep: the eye sits well above its distance behind the target.
        let offset = rig.eye() - rig.target();
        assert!(offset.y > 2.0 * offset.z.abs(), "{aspect}: {offset}");
        // Only the return after release takes back a dragged angle.
        rig.jump(|o| o.rotate(40., 0., 800.));
        let turned = rig.eye();
        rig.frame_park(reverse);
        assert_eq!(rig.eye(), turned);
        rig.frame_park(ParkView::default());
        assert!(rig.eye().x.abs() > 1.);
        rig.settle(1.);
        assert!(rig.eye().distance(drive) < 1e-4);
    }
}

#[test]
fn parking_transition_keeps_a_drag_and_zoom_until_release() {
    let mut rig = CameraRig::new(View::Follow, 0.66).on_page();
    rig.frame_live(0.66);
    rig.frame_park(ParkView { lift: 1., forward: 1. });
    rig.jump(|o| { o.swing(45., -75., 640.); o.dolly(1.4); });
    let (yaw, scale) = (rig.orbit.theta, rig.orbit.scale);
    let mut last = rig.eye();
    for i in 1..=120 {
        rig.frame_park(ParkView { lift: 1. - i as f32 / 120., forward: 1. });
        assert_eq!((rig.orbit.theta, rig.orbit.scale), (yaw, scale));
        assert!(rig.eye().distance(last) < 0.15);
        last = rig.eye();
    }
    rig.settle(1.);
    assert_eq!((rig.orbit.theta, rig.orbit.scale), (0., scale));
}

#[test]
fn forward_correction_frames_the_rear_and_three_metres_ahead() {
    for aspect in [0.55, 0.85, 1.25, 1.9] {
        let mut rig = CameraRig::new(View::Follow, aspect);
        rig.frame_live(aspect);
        rig.frame_park(ParkView { lift: 1., forward: 1. });
        for z in [-5.4, 2.4] {
            let p = rig.view_projection().project_point3(Vec3::new(1.1, 0., z));
            assert!(p.x.abs() < 0.95 && p.y.abs() < 0.95, "{aspect}: {z} {p}");
        }
    }
}

#[test]
fn portrait_replay_leaves_room_for_cross_traffic_and_the_manoeuvre() {
    let mut rig = CameraRig::new(View::Follow, 0.66).on_page();
    rig.frame_live(0.66);
    let project = |r: &CameraRig, x, z| r.view_projection().project_point3(Vec3::new(x, 0., z));
    for lift in [0., 0.25, 0.5, 0.75, 1.] {
        rig.frame_park(ParkView { lift, forward: 1. });
        assert!(project(&rig, 4.5, 0.).x < 1.);
        assert!(project(&rig, 5.8, -5.).x < 1.);
        assert!(project(&rig, 1.1, 2.4).y > -0.7);
    }
    assert!(project(&rig, 0., -15.).y < 0.8);
    rig.frame_park(ParkView { lift: 1., forward: 0. });
    assert!(project(&rig, 1.1, 4.9).y > -0.95);
    assert!(project(&rig, 1.1, -2.4).y < 0.85);
}

#[test]
fn a_turning_bumper_fits_inside_the_portrait_view_without_panning() {
    for aspect in [0.5, 0.55, 0.6, 0.66, 0.72, 0.8, 0.9, 1.] {
        let mut rig = CameraRig::new(View::Follow, aspect).on_page();
        rig.frame_live(aspect);
        let vp = rig.view_projection();
        for x in [-7.5, 7.5] {
            // Include a steep uphill bend. A corner on higher
            // ground projects closer to the edge of the screen.
            for y in [0.05, 1.56] {
                let point = vp.project_point3(Vec3::new(x, y, -6.));
                assert!(point.x.abs() < 0.96, "{aspect} {point:?}");
            }
        }
        let side = vp.project_point3(Vec3::new(1., 0.8, 0.));
        assert!(side.x > 0.16, "car too small at {aspect}");
    }
}

#[test]
fn a_cropped_wide_surface_shows_the_narrow_pane_framing() {
    // QtCar shows the middle 740 px of the 1920 px AP surface when
    // the pane collapses. That middle must match a real 740 px pane.
    let (wide, narrow) = (1920. / 1100., 740. / 1100.);
    for view in [View::Orbit, View::Follow] {
        let mut pane = CameraRig::new(view, narrow);
        pane.frame_live(narrow);
        let mut rig = CameraRig::new(view, wide);
        rig.frame_live(wide);
        let expanded = rig.view_projection();
        assert!(rig.set_crop(740. / 1920.));
        assert!(!rig.set_crop(740. / 1920.));
        rig.set_view(View::Follow);
        rig.set_view(view);
        rig.frame_live(wide);
        for point in [Vec3::new(0., 0.77, -2.), Vec3::new(1., 1.44, 0.), Vec3::new(-1., 0.3, 2.4), Vec3::new(3., 0., -20.)] {
            let a = pane.view_projection().project_point3(point);
            let b = rig.view_projection().project_point3(point);
            assert!((a.x * 740. / 1920. - b.x).abs() < 1e-3 && (a.y - b.y).abs() < 1e-3, "{view:?} {point}: {a} {b}");
        }
        assert!(rig.set_crop(1.));
        assert_eq!(rig.view_projection(), expanded);
    }
}

#[test]
fn narrow_studio_fills_the_pane_without_clipping_the_body() {
    for aspect in [0.5, 740. / 1100., 0.85, 1.] {
        let mut rig = CameraRig::new(View::Orbit, aspect);
        rig.frame_live(aspect);
        let vp = rig.view_projection();
        let mut bounds = (1_f32, -1_f32);
        for x in [-1., 1.] {
            for z in [-2.4, 2.4] {
                let p = vp.project_point3(Vec3::new(x, 0.75, z));
                bounds = (bounds.0.min(p.x), bounds.1.max(p.x));
            }
        }
        assert!(bounds.0 > -1. && bounds.1 < 1. && bounds.1 - bounds.0 > 1.3, "{aspect}: {bounds:?}");
    }
}

#[test]
fn live_framing_keeps_traffic_and_car_clear_of_screen_edges() {
    let mut rig = CameraRig::new(View::Follow, 1.);
    for aspect in [740. / 1100., 0.85, 1., 1920. / 1100.] {
        rig.frame_live(aspect);
        let vp = rig.view_projection();
        let y = |z| (1. - vp.project_point3(Vec3::Z * z).y) * 0.5;
        assert!((0.65..0.73).contains(&y(2.4)));
        assert!((0.22..0.31).contains(&y(-80.)));
        assert!(y(-6.) - y(-30.) > 0.13);
        assert!(vp.project_point3(Vec3::new(4.55, 0., -3.)).x < 1.);
    }
}

/// On a phone's page most of the picture is the road ahead.
#[test]
fn a_page_shows_little_behind_the_car_and_spreads_the_road_ahead() {
    for aspect in [0.55, 432. / 640., 1., 1.78] {
        let (mut rig, mut pane) = (CameraRig::new(View::Follow, aspect).on_page(), CameraRig::new(View::Follow, aspect));
        for rig in [&mut rig, &mut pane] {
            rig.set_center_z(-1.42);
            rig.frame_live(aspect);
        }
        let y = |rig: &CameraRig, z: f32| (1. - rig.view_projection().project_point3(Vec3::new(0., 0., -1.42 + z)).y) * 0.5;
        assert!((0.77..0.84).contains(&y(&rig, 2.4)), "{aspect}: {}", y(&rig, 2.4));
        assert!((0.12..0.2).contains(&y(&rig, -400.)), "{aspect}: {}", y(&rig, -400.));
        let ahead = |rig: &CameraRig| y(rig, -20.) - y(rig, -80.);
        assert!(ahead(&rig) > 1.2 * ahead(&pane), "{aspect}: {} {}", ahead(&rig), ahead(&pane));
    }
}

#[test]
fn a_touch_starts_gently_and_catches_up_at_the_same_time_on_fast_displays() {
    let sample = |hz: i32| {
        let mut rig = CameraRig::new(View::Follow, 0.7).on_page();
        rig.frame_live(0.7);
        rig.catch_up(0.);
        let start = rig.eye();
        rig.gesture(|o| o.swing(115., 32., 640.));
        let distance = start.distance(rig.orbit.eye());
        let mut previous = start;
        for i in 1..=hz / 10 {
            rig.catch_up(f64::from(i) * 1000. / f64::from(hz));
            if i == 1 { assert!(previous.distance(rig.eye()) < 0.07 * distance); }
            previous = rig.eye();
        }
        assert!(previous.distance(start) > 0.6 * distance);
        previous
    };
    assert!(sample(60).distance(sample(120)) < 1e-4);
}

#[test]
fn a_drag_eases_and_never_drops_below_the_roofs() {
    let mut rig = CameraRig::new(View::Follow, 0.7).on_page();
    rig.frame_live(0.7);
    rig.catch_up(0.);
    // Back and forth, a move every other frame.
    let (mut eyes, mut now) = (vec![rig.eye()], 0.);
    for i in 0..40 {
        if i % 2 == 0 { rig.gesture(|o| o.swing(if i < 20 { 24. } else { -36. }, -30., 640.)); }
        now += 16.7;
        assert!(rig.catch_up(now));
        eyes.push(rig.eye());
    }
    let moves: Vec<_> = eyes.windows(2).map(|w| w[1] - w[0]).collect();
    let jolt = moves.windows(2).map(|w| (w[1] - w[0]).length()).fold(0., f32::max);
    let most = moves.iter().map(|m| m.length()).fold(0., f32::max);
    assert!(jolt < 0.45 * most, "{jolt} {most}");
    // Above a van beside it, however far down the finger goes.
    assert!(eyes.iter().all(|e| e.y > 2.3), "{:?}", eyes.iter().map(|e| e.y).fold(9., f32::min));
    // Let go of, it comes to rest where the finger left it.
    let end = rig.orbit.eye();
    for _ in 0..90 { now += 16.7; rig.catch_up(now); }
    assert!(!rig.trailing() && rig.eye() == end && !rig.catch_up(now + 16.7));
    // A reset glides back the short way instead of cutting.
    rig.reset_live();
    assert!(rig.trailing() && close(rig.eye(), end));
    for _ in 0..90 { now += 16.7; rig.catch_up(now); }
    assert!(close(rig.eye(), eyes[0]));
}

#[test]
fn the_chase_camera_looks_into_turns_on_a_page_only() {
    let mut rig = CameraRig::new(View::Follow, 0.7);
    rig.frame_live(0.7);
    assert!(!rig.lean(0.1));
    let mut rig = rig.on_page();
    assert!(rig.lean(0.1) && !rig.lean(0.1));
    // To the left, with the car where it was.
    let ahead = rig.view_projection().project_point3(Vec3::new(0., 0., -40.));
    let car = rig.view_projection().project_point3(Vec3::new(0., 0.8, 0.));
    assert!(ahead.x > 0.1 && car.x.abs() < 1e-4, "{ahead} {car}");
    rig.set_view(View::Wide);
    assert!(!rig.lean(0.1));
}

#[test]
fn dragging_keeps_body_centre_fixed_on_screen() {
    let mut rig = CameraRig::new(View::Follow, 0.67);
    rig.set_center_z(-1.42);
    let centre = Vec3::new(0., 0.8, -1.42);
    for live in [false, true] {
        if live { rig.frame_live(0.67); }
        let before = rig.view_projection().project_point3(centre);
        for (dx, dy) in [(150., 0.), (0., 65.), (300., -40.)] {
            rig.jump(|o| o.rotate(dx, dy, 600.));
            assert!(close(rig.view_projection().project_point3(centre), before));
        }
    }
}

#[test]
fn axle_placement_preserves_zoom_and_resize_and_leaves_track_coordinates_alone() {
    let mut rig = CameraRig::new(View::Wide, 0.66);
    let offset = Vec3::Z * -1.42;
    rig.set_center_z(offset.z);
    rig.set_aspect(1.6);
    for view in [View::Wide, View::Follow, View::Chase, View::Detail, View::Driver] {
        rig.set_view(view);
        let base = CameraRig::new(view, 1.6);
        assert!(close(rig.eye(), base.eye() + offset));
        assert!(close(rig.target(), base.target() + offset));
    }
    rig.set_view(View::Wide);
    rig.jump(|o| o.dolly(0.01));
    assert!(close(rig.target(), offset + Vec3::Y * 0.8));
    rig.set_center_z(0.);
    let target = chase(&TrackBox { x: 15., y: 4., height: 1.6, ..Default::default() });
    rig.aim(0.5, |_| Some(target));
    assert!(close(rig.target(), target.focus));
}

#[test]
fn orbit_reproduces_presets_within_limits() {
    for v in View::ALL {
        let shot = preset(v, 1.6);
        let orbit = Orbit::framed(&shot, v, 1.6, 1.);
        assert!(close(orbit.eye(), shot.eye), "{v:?}: {:?} vs {:?}", orbit.eye(), shot.eye);
    }
}

fn assert_car_in_frame(rig: &CameraRig) {
    let vp = rig.view_projection();
    for x in [-1.05, 1.05] {
        for y in [0., 1.6] {
            for z in [-2.5, 2.5] {
                let p = vp.project_point3(Vec3::new(x, y, z));
                assert!(p.x.abs().max(p.y.abs()) <= 0.921, "{rig:?} {p:?}");
            }
        }
    }
}

#[test]
fn wide_replay_holds_bearing_across_north_and_releases_it_on_zoom_or_seek() {
    let mut rig = CameraRig::new(View::Follow, 0.5);
    let home = rig.eye();
    rig.jump(|o| o.dolly(5.));
    let wide = rig.eye();
    rig.overview(0., Some(3.1), None);
    assert!(rig.overview(0.2, Some(-3.1), None));
    let turned = Quat::from_rotation_y(-6.2) * rig.eye();
    assert!(wide.distance(turned) < 0.0001);
    assert!(!rig.overview(0.2, Some(-3.1), None));
    assert!(rig.overview(8., Some(1.), None));
    assert!(wide.distance(rig.eye()) < 0.0001);
    rig.overview(8.1, Some(1.2), None);
    rig.jump(|o| o.dolly(0.2));
    rig.overview(8.1, Some(1.2), None);
    assert!(home.distance(rig.eye()) < 0.0001);
}

#[test]
fn overview_holds_geographic_bearing_through_small_changes_of_registration() {
    let mut rig = CameraRig::new(View::Overhead, 0.5);
    let eye = rig.eye();
    rig.overview(0., Some(1.), Some(0.));
    rig.overview(0.5, Some(1.1), Some(0.01));
    assert!(eye.distance(Quat::from_rotation_y(0.09) * rig.eye()) < 1e-4);
    assert!(!rig.overview(0.5, Some(1.1), Some(0.02)));
    assert!(!rig.overview(0.6, Some(1.1), None));
    assert!(!rig.overview(0.7, Some(1.1), Some(-0.6)));
}

#[test]
fn intermediate_zoom_does_not_flip_at_a_half_turn() {
    let mut rig = CameraRig::new(View::Follow, 0.5);
    let factor = 42. / rig.orbit.radius();
    rig.jump(|o| o.dolly(factor));
    for i in 0..=80 {
        let previous = rig.eye();
        rig.overview(f64::from(i) / 10., Some(f64::from(i) / 20.), None);
        assert!(previous.distance(rig.eye()) < 1.2);
    }
}

#[test]
fn zoom_brings_the_car_into_focus_and_reverses_without_drift() {
    for aspect in [0.5, 0.75, 1.0, 1.6, 2.1] {
        for view in [View::Wide, View::Follow, View::Chase, View::Overhead, View::Orbit] {
            let mut rig = CameraRig::new(view, aspect);
            let (eye, target) = (rig.eye(), rig.target());
            for _ in 0..6 {
                rig.jump(|o| o.wheel(-100.));
            }
            assert!(rig.target().z.abs() < target.z.abs());
            for _ in 0..6 {
                rig.jump(|o| o.wheel(100.));
            }
            assert!(close(rig.eye(), eye) && close(rig.target(), target));
            rig.jump(|o| o.dolly(0.01));
            assert!(close(rig.target(), Vec3::new(0., 0.8, 0.)));
            assert_car_in_frame(&rig);
            rig.set_aspect(0.5);
            assert_car_in_frame(&rig);
            rig.jump(|o| o.rotate(150., 0., 600.));
            assert_car_in_frame(&rig);
        }
    }
}

#[test]
fn pinch_does_not_pan_and_chase_keeps_zoom_on_the_selected_track() {
    let mut rig = CameraRig::new(View::Wide, 1.6);
    let track = |x| chase(&TrackBox { x, y: -4., height: 1.4, length: 4.7, yaw: 0.4 });
    rig.aim(1., |_| Some(track(30.)));
    let lens = rig.lens();
    for dx in [-60., 60.] {
        rig.jump(|orbit| {
            orbit.dolly(0.25);
            orbit.pan(dx, 0., 600., lens.fov_y());
        });
    }
    assert!(close(rig.target(), Vec3::new(4., 0.7, -30.)));
    rig.aim(2., |_| Some(track(34.)));
    assert!(close(rig.target(), Vec3::new(4., 0.7, -34.)));
    rig.set_view(View::Wide);
    assert!(close(rig.target(), preset(View::Wide, 1.6).target));
}

#[test]
fn orbit_clamps_polar_and_distance() {
    let mut orbit = CameraRig::new(View::Orbit, 1.6).orbit;
    orbit.rotate(0.0, -10_000.0, 800.0);
    assert!(orbit.phi <= Orbit::MAX_POLAR + 1e-6);
    assert!(orbit.eye().y >= orbit.target().y);
    orbit.rotate(0.0, 10_000.0, 800.0);
    assert!(orbit.phi > 0.0);
    for _ in 0..200 {
        orbit.wheel(500.0);
    }
    assert!((orbit.radius() - Orbit::MAX_DISTANCE).abs() < 1e-3);
    for _ in 0..200 {
        orbit.wheel(-500.0);
    }
    assert!((orbit.radius() - orbit.min_radius).abs() < 1e-3);
    // Below the ground is clamped to just above the horizon.
    let low = Orbit::framed(&Shot::new([0.0, -5.0, 10.0], [0.0, 0.0, 0.0]), View::Orbit, 1.6, 1.);
    assert!((low.phi - Orbit::MAX_POLAR).abs() < 1e-6);
}

#[test]
fn drag_right_turns_like_orbit_controls() {
    let mut orbit = CameraRig::new(View::Wide, 1.6).orbit;
    let before = orbit.theta;
    orbit.rotate(100.0, 0.0, 800.0);
    assert!((before - orbit.theta - 2.0 * PI * 100.0 / 800.0).abs() < 1e-5);
    // One wheel notch out is 1/0.95 farther.
    let r = orbit.radius();
    orbit.wheel(100.0);
    assert!((orbit.radius() - r / 0.95).abs() < 1e-3);
}

#[test]
fn pan_moves_target_in_screen_plane() {
    let mut orbit = CameraRig::new(View::Overhead, 1.0).orbit;
    let t = orbit.target();
    orbit.pan(100.0, 0.0, 800.0, 0.8);
    // Looking straight down from the north-facing preset: drag right
    // moves the target left (-X), height unchanged.
    assert!(orbit.target().x < t.x);
    assert!((orbit.target().y - t.y).abs() < 1e-4);
}

#[test]
fn lens_widens_on_portrait() {
    let land = Lens { aspect: 1.6, zoom: 1.0 };
    assert!((land.fov_y() - 44f32.to_radians()).abs() < 1e-5);
    let portrait = Lens { aspect: 0.5, zoom: 1.0 };
    assert!((portrait.fov_y() - 62f32.to_radians()).abs() < 1e-5);
    let zoomed = Lens { aspect: 1.6, zoom: 0.77 };
    assert!(zoomed.fov_y() > land.fov_y());
    // A point straight ahead projects to the centre, near plane to depth 0.
    let p = land.projection() * glam::Vec4::new(0.0, 0.0, -Lens::NEAR, 1.0);
    assert!((p.z / p.w).abs() < 1e-5);
}

#[test]
fn director_matches_typescript() {
    // Reference values from director.ts with speed 50 km/h, no turn,
    // aspect 1.6 at t = 10 s.
    let drive = Straight { speed: 50.0, turn_rate: 0.0 };
    let shot = director(&drive, 10.0, 1.6);
    let fast = 50.0 / 85.0;
    let sweep = 0.58 * (10.0f64 * 0.152).sin() + 0.2 * (10.0f64 * 0.057).sin();
    let angle = (sweep * (1.0 - fast * 0.26)).clamp(-1.02, 1.02);
    let distance = 11.8 - 3.6 * fast;
    assert!((f64::from(shot.eye.x) - distance * angle.sin()).abs() < 1e-4);
    assert!((f64::from(shot.eye.z) - distance * angle.cos()).abs() < 1e-4);
    let y = 3.5 - 1.34 * fast + 0.72 * (10.0f64 * 0.23).sin();
    assert!((f64::from(shot.eye.y) - y).abs() < 1e-4);
    assert!((f64::from(shot.target.z) - (-3.5 - fast * 2.0)).abs() < 1e-5);
}

#[test]
fn director_never_queries_future_motion() {
    struct Live;
    impl Drive for Live {
        fn duration(&self) -> f64 { 100.0 }
        fn speed(&self, t: f64) -> Option<f64> {
            assert!(t <= 10.0);
            Some(50.0)
        }
        fn heading(&self, from: f64, t: f64) -> Option<f64> {
            assert!(from <= t && t <= 10.0);
            Some(t * 0.2)
        }
    }
    director(&Live, 10.0, 1.6);
}

#[test]
fn director_leans_into_turns() {
    // Heading increasing = turning left in track yaw: camera swings right
    // of the sweep and lifts.
    let straight = director(&Straight { speed: 30.0, turn_rate: 0.0 }, 20.0, 1.6);
    let left = director(&Straight { speed: 30.0, turn_rate: 0.3 }, 20.0, 1.6);
    assert!(left.eye.x > straight.eye.x);
    assert!(left.eye.y > straight.eye.y);
    assert!(left.target.x < 0.0);
}

#[test]
fn chase_sits_behind_the_track() {
    let shot = chase(&TrackBox { x: 20.0, y: 0.0, yaw: 0.0, length: 4.5, height: 1.5 });
    assert!(close(shot.eye, Vec3::new(0.0, 5.0, -20.0 + 11.5)));
    assert!(close(shot.target, Vec3::new(0.0, 0.75, -22.0)));
}

#[test]
fn roadside_anchor_and_shot() {
    let meters = |i: usize| i as f64 * 2.0;
    // Pose 30 is at 60 m: its pass starts at 48 m, pose 24.
    assert_eq!(roadside_anchor(meters, |_| false, 30), 24);
    // A gap at pose 27 starts the pass there instead.
    assert_eq!(roadside_anchor(meters, |i| i == 27, 30), 27);
    // An anchor 10 m behind on a straight road sits 10 m down +Z.
    let (h, d) = (0.7f64, 10.0);
    let car = GroundPose { east: 100.0, north: 50.0, heading: h };
    let anchor = GroundPose { east: 100.0 - d * h.cos(), north: 50.0 - d * h.sin(), heading: h };
    let rel = Relative::between(anchor, car);
    assert!(rel.dx.abs() < 1e-4 && (rel.dz - 10.0).abs() < 1e-4 && (rel.c - 1.0).abs() < 1e-6);
    let shot = roadside(Relative { c: 1.0, s: 0.0, dx: 0.0, dz: 0.0 }, 1.6);
    assert!(close(shot.eye, Vec3::new(9.0, 2.05, -30.0)));
    assert!(shot.zoom > 1.0 && shot.zoom <= 2.7);
}

#[test]
fn rig_aims_once_per_time_and_keeps_driver_fixed() {
    let mut rig = CameraRig::new(View::Driver, 1.6);
    assert!(!rig.gesture(|orbit| orbit.dolly(2.)));
    assert!(close(rig.eye(), Vec3::new(-0.34, 1.42, -0.32)));
    assert_eq!(rig.lens().zoom, 0.77);
    rig.set_view(View::Director);
    let drive = Straight { speed: 40.0, turn_rate: 0.0 };
    assert!(rig.aim(5.0, |lens| Some(director(&drive, 5.0, lens.aspect))));
    assert!(!rig.aim(5.0, |_| unreachable!()));
    let eye = rig.eye();
    rig.jump(|o| o.rotate(50.0, 0.0, 800.0));
    assert!(!close(rig.eye(), eye));
    assert!(rig.aim(5.1, |lens| Some(director(&drive, 5.1, lens.aspect))));
    rig.set_aspect(0.8);
    assert!(rig.aim(5.1, |lens| Some(director(&drive, 5.1, lens.aspect))));
    let vp = rig.view_projection();
    assert!(vp.is_finite());
}

#[test]
fn follow_keeps_below_the_ceiling_and_returns_to_its_framing() {
    for aspect in [0.5, 1., 1.8] {
        let mut rig = CameraRig::new(View::Follow, aspect).on_page();
        rig.frame_live(aspect);
        rig.frame_junction(JunctionView { pull: 0.8, aim: Vec2::new(0., -12.) });
        let home = (rig.eye(), rig.target());
        for grade in [-0.1, 0., 0.1] {
            let road = |p: Vec2| grade * p.y;
            rig.climb(1., road);
            assert!((1.5..3.3).contains(&(rig.eye().y - road(rig.eye().xz()))));
            assert!(!rig.climb(1., road));
        }
        rig.climb(0., |_| 0.);
        assert_eq!((rig.eye(), rig.target()), home);
    }
}

#[test]
fn explore_only_from_park_and_leave_it_on_reset_or_drive() {
    use crate::render::touch::Settle;
    let mut rig = CameraRig::new(View::Orbit, 1.6);
    rig.frame_live(1.6);
    rig.jump(|o| o.dolly(1.4));
    assert!(!rig.exploring());
    rig.gesture(|o| o.dolly(1.2));
    assert!(rig.exploring() && !rig.trailing());
    let start = rig.target();
    rig.jump(|o| o.swing(200., 100., 800.));
    let panned = rig.target();
    assert!(panned.x < start.x && panned.z < start.z && panned.y == start.y);
    let mut settle = Settle::default();
    settle.hold();
    settle.release(0.);
    assert!(!settle.step(3000., &mut rig, false));
    rig.jump(|o| o.dolly(0.5));
    rig.set_crop(0.4);
    assert_eq!(rig.target(), panned);
    rig.jump(|o| o.swing(100_000., 0., 800.));
    assert!((rig.target().distance(start) - 180.).abs() < 0.001);
    rig.reset_live();
    assert!(!rig.exploring() && !rig.trailing());
    rig.frame_charger(true);
    let connected = rig.eye();
    rig.jump(|o| o.dolly(2.));
    assert!(rig.exploring());
    rig.frame_charger(false);
    assert!(rig.exploring());
    rig.frame_charger(true);
    rig.reset_live();
    assert_eq!(rig.eye(), connected);
    rig.jump(|o| o.dolly(2.));
    assert!(rig.exploring());
    rig.set_view(View::Follow);
    rig.frame_live(1.6);
    rig.jump(|o| o.dolly(100.));
    assert!(!rig.exploring());
    assert_eq!(rig.orbit.radius(), 260.);
    rig.jump(|o| o.swing(100., 0., 800.));
    assert_eq!(rig.orbit.pan, Vec3::ZERO);
}
