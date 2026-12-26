use super::*;
use crate::analysis::pose::Poses;
use crate::analysis::route::LocalPose;
use crate::render::camera::{CameraRig, View};
use crate::render::layers::street_map::junctions::Near;
use crate::render::layers::street_map::network::tests::{build, road, roundabout};
use crate::scenery::details::Road;
use glam::{Affine2, Vec3, Vec3Swizzles};

/// The pane, the collapsed pane, a phone and a desktop page.
const SHAPES: [(f32, f32, bool); 5] = [(714. / 1080., 1., false), (1920. / 1100., 1., false), (1920. / 1100., 0.36, false), (0.5, 1., true), (1.78, 1., true)];

fn rig((aspect, crop, page): (f32, f32, bool)) -> CameraRig {
    let rig = CameraRig::new(View::Follow, aspect);
    let mut rig = if page { rig.on_page() } else { rig };
    rig.set_crop(crop);
    rig.frame_live(aspect);
    rig
}

fn near(roads: &[Road]) -> Near {
    Near::gather([(Vec2::ZERO, &build(roads, &[]))].into_iter(), |_, _| false)
}

/// A drive along a line at so many km/h: poses 50 times a second.
fn drive(line: &[[f32; 2]], kmh: impl Fn(f64) -> f64) -> Vec<LocalPose> {
    let line: Vec<Vec2> = line.iter().map(|&p| p.into()).collect();
    let (mut out, mut done, mut from, mut i): (Vec<LocalPose>, f64, f64, usize) = (vec![], 0., 0., 0);
    let mut heading: Option<Vec2> = None;
    while i + 1 < line.len() {
        let long = f64::from(line[i].distance(line[i + 1]));
        let at = line[i].lerp(line[i + 1], ((done - from) / long) as f32);
        // No car turns on the spot.
        let to = (line[i + 1] - line[i]) / long as f32;
        let dir = heading.map_or(to, |h| h.lerp(to, 0.06).normalize());
        heading = Some(dir);
        let time = out.len() as f64 * 0.02;
        out.push(LocalPose { time, frame: 0, east: at.x.into(), north: at.y.into(), ox: 0., oy: 0., heading: dir.to_angle(), gap: out.is_empty(), meters: done });
        done += kmh(done) / 3.6 * 0.02;
        while i + 1 < line.len() && done - from >= f64::from(line[i].distance(line[i + 1])) {
            from += f64::from(line[i].distance(line[i + 1]));
            i += 1;
        }
        assert!(out.len() < 20_000);
    }
    out
}

fn at(poses: &[LocalPose], time: f64) -> PoseSample {
    crate::analysis::pose::pose_at(poses, time).unwrap()
}

fn place(pose: PoseSample) -> Place {
    let car = Vec2::new(pose.east as f32, pose.north as f32);
    let ahead = Vec2::from_angle(pose.heading as f32);
    // Scene x is right of the car, z behind it.
    Place { pose, to_map: Affine2::from_cols(-ahead.perp(), -ahead, car) }
}

fn look(out: &mut Lookout, near: &Near, poses: &[LocalPose], kmh: &impl Fn(f64) -> f64, rig: &CameraRig, time: f64) -> JunctionView {
    let Poses::Local(known) = crate::analysis::pose::poses_at(poses, &[], time) else { unreachable!() };
    let speed = |t: f64| kmh(at(poses, t.max(0.)).meters) as f32;
    out.at(time, known, speed, near, &place(at(poses, time)), |points, aim| rig.fit(points, aim))
}

/// The view every 60th of a second.
fn play(near: &Near, poses: &[LocalPose], kmh: impl Fn(f64) -> f64, rig: &CameraRig) -> Vec<(f64, JunctionView)> {
    let mut out = Lookout::default();
    (0..(poses.last().unwrap().time * 60.) as i32).map(|i| f64::from(i) / 60.).map(|t| (t, look(&mut out, near, poses, &kmh, rig, t))).collect()
}

fn crossing(side: Class) -> Vec<Road> {
    vec![road(Class::Secondary, false, &[[-300., 0.], [0., 0.], [300., 0.]]), road(side, false, &[[0., -90.], [0., 0.], [0., 90.]])]
}

const STRAIGHT: [[f32; 2]; 2] = [[-250., -1.6], [250., -1.6]];

/// In at the east, three quarters around, out to the north-west.
fn around() -> Vec<[f32; 2]> {
    let ring = (0..=20).map(|i| 0.15 + i as f32 / 20. * 2.2f32).map(|a| [14. * a.cos(), 14. * a.sin()]);
    std::iter::once([115., 1.5]).chain([[24., 2.]]).chain(ring).chain([[-28., 23.], [-110., 75.]]).collect()
}

#[test]
fn all_of_a_roundabout_is_in_the_picture_from_the_stop_line_to_the_exit() {
    let near = near(&roundabout());
    let kmh = |m: f64| if (60. ..160.).contains(&m) { 24. } else { 45. };
    let poses = drive(&around(), kmh);
    for shape in SHAPES {
        let mut rig = rig(shape);
        let (mut out, mut inside) = (Lookout::default(), 0);
        for i in 0..(poses.last().unwrap().time * 20.) as i32 {
            let t = f64::from(i) / 20.;
            rig.frame_junction(look(&mut out, &near, &poses, &kmh, &rig, t));
            let place = place(at(&poses, t));
            let car = place.to_map.translation;
            let see = |p: Vec2| rig.view_projection().project_point3(p.extend(0.).xzy());
            let own = see(Vec2::ZERO);
            assert!(own.x.abs() < 0.8 * shape.1 && own.y.abs() < 0.8, "our car at {own} in {shape:?}, {t}");
            if car.length() > 14.6 { continue; }
            inside += 1;
            let ring = (0..12).map(|i| Vec2::from_angle(i as f32 * std::f32::consts::FRAC_PI_6) * 14.).map(|p| see(place.to_map.inverse().transform_point2(p)));
            // A phone is narrow: there our car would get too small.
            for p in ring { assert!(p.x.abs() < 1.05 * shape.1 && p.y.abs() < 1., "{p} in {shape:?} at {t}"); }
        }
        assert!(inside > 60, "{inside}");
    }
}

#[test]
fn it_pulls_out_before_a_crossing_and_comes_back_without_a_jerk() {
    let kmh = |_| 50.;
    let poses = drive(&STRAIGHT, kmh);
    for shape in SHAPES {
        let mut rig = rig(shape);
        let home = (rig.eye(), rig.target());
        let views = play(&near(&crossing(Class::Primary)), &poses, kmh, &rig);
        let mut eyes = vec![];
        for (_, v) in &views { rig.frame_junction(*v); eyes.push(rig.eye()); }
        let when = |m: f32| views.iter().position(|v| at(&poses, v.0).east as f32 >= m).unwrap();
        assert!(eyes[when(-90.)] == home.0 && eyes[when(130.)] == home.0, "{shape:?}");
        assert!(eyes[when(-10.)].y > 1.4 * home.0.y && views[when(0.)].1.pull > 0.35, "{shape:?} {:?}", views[when(0.)]);
        // Once out and once back.
        let pulls: Vec<f32> = views.iter().map(|v| v.1.pull).collect();
        let top = pulls.iter().copied().fold(0., f32::max);
        let climb: f32 = pulls.windows(2).map(|w| (w[1] - w[0]).max(0.)).sum();
        assert!(climb < top + 0.02, "{climb} {top}");
        let speed: Vec<Vec3> = eyes.windows(2).map(|w| (w[1] - w[0]) * 60.).collect();
        let force: Vec<Vec3> = speed.windows(2).map(|w| (w[1] - w[0]) * 60.).collect();
        let most = |v: &[Vec3]| v.iter().map(|v| v.length()).fold(0., f32::max);
        assert!(most(&speed) < 24. && most(&force) < 40., "{} m/s {} m/s² in {shape:?}", most(&speed), most(&force));
    }
}

#[test]
fn seeking_shows_what_playing_does() {
    let near = near(&roundabout());
    let kmh = |m: f64| if m > 60. { 24. } else { 45. };
    let poses = drive(&around(), kmh);
    let rig = rig(SHAPES[0]);
    let played = play(&near, &poses, kmh, &rig);
    // Placed on the map from another moment, to within its rounding.
    let same = |a: JunctionView, b: JunctionView| assert!((a.pull - b.pull).abs() < 5e-3 && a.aim.distance(b.aim) < 0.1, "{a:?} {b:?}");
    for &(t, view) in played.iter().skip(200).step_by(37) {
        same(look(&mut Lookout::default(), &near, &poses, &kmh, &rig, t), view);
    }
    // Backwards as well, and from one place to another close by.
    let mut out = Lookout::default();
    for k in [600, 590, 300, 420, 421] {
        let (t, view) = played[k];
        same(look(&mut out, &near, &poses, &kmh, &rig, t), view);
    }
}

#[test]
fn waiting_at_the_line_keeps_the_view_and_the_motorway_has_none() {
    let near = near(&crossing(Class::Primary));
    let rig = rig(SHAPES[0]);
    let kmh = |m: f64| (14. * (240. - m).max(0.)).sqrt().clamp(0.05, 50.);
    let poses = drive(&[[-250., -1.6], [-9.5, -1.6]], kmh);
    let views = play(&near, &poses, kmh, &rig);
    let last = views.last().unwrap();
    assert!(last.0 > 30. && last.1.pull > 0.35, "{last:?}");
    let fast = drive(&STRAIGHT, |_| 110.);
    assert!(play(&near, &fast, |_| 110., &rig).iter().all(|v| v.1.pull == 0.));
}

#[test]
fn side_streets_matter_little_and_a_row_of_them_does_not_pump() {
    let rig = rig(SHAPES[0]);
    let top = |roads: &[Road]| play(&near(roads), &drive(&STRAIGHT, |_| 40.), |_| 40., &rig).iter().map(|v| v.1.pull).fold(0., f32::max);
    let (small, large) = (top(&crossing(Class::Residential)), top(&crossing(Class::Primary)));
    assert!(small < 0.4 * large, "{small} {large}");
    let line: Vec<_> = (-5..=5).map(|i| [i as f32 * 60., 0.]).collect();
    let mut row = vec![road(Class::Secondary, false, &line)];
    row.extend((-2..=2).map(|i| i as f32 * 60.).map(|x| road(Class::Tertiary, false, &[[x, -60.], [x, 0.], [x, 60.]])));
    let views = play(&near(&row), &drive(&[[-290., -1.6], [290., -1.6]], |_| 40.), |_| 40., &rig);
    let pulls: Vec<f32> = views.iter().map(|v| v.1.pull).collect();
    let (most, climb) = (pulls.iter().copied().fold(0., f32::max), pulls.windows(2).map(|w| (w[1] - w[0]).max(0.)).sum::<f32>());
    assert!(most > 0.3 && climb < 1.35 * most, "{climb} {most} {:?}", pulls.iter().step_by(30).collect::<Vec<_>>());
}

#[test]
fn without_a_map_or_a_pose_it_stays() {
    let poses = drive(&STRAIGHT, |_| 50.);
    let rig = rig(SHAPES[0]);
    assert!(play(&Near::default(), &poses, |_| 50., &rig).iter().all(|v| v.1 == JunctionView::default()));
}

#[test]
fn the_users_own_view_wins() {
    let shape = SHAPES[0];
    let wide = JunctionView { pull: 0.8, aim: Vec2::new(-6., -14.) };
    let mut plain = rig(shape);
    plain.frame_junction(wide);
    let (out, home) = (plain.eye(), rig(shape).eye());
    assert!(out.y > 3. * home.y && !plain.frame_junction(wide));
    // Turned, tilted and zoomed, and back where it was afterwards.
    let mut rig = rig(shape);
    rig.jump(|o| { o.swing(300., 40., 900.); o.dolly(0.8); });
    let mine = rig.eye();
    let bearing = |e: Vec3, t: Vec3| (e - t).xz().to_angle();
    let before = bearing(rig.eye(), rig.target());
    for i in 1..=20 { rig.frame_junction(JunctionView { pull: 0.04 * i as f32, ..wide }); }
    assert!((bearing(rig.eye(), rig.target()) - before).abs() < 1e-3);
    assert!(rig.eye().y < out.y, "zoomed in it stays nearer");
    for i in (0..20).rev() { rig.frame_junction(JunctionView { pull: 0.04 * i as f32, ..wide }); }
    assert!(rig.eye().distance(mine) < 0.02, "{} {mine}", rig.eye());
    // Who has already zoomed out that far sees no more of it.
    rig.jump(|o| o.dolly(8.));
    let far = rig.eye();
    rig.frame_junction(wide);
    assert_eq!(rig.eye(), far);
    // Parking comes first.
    let mut reversing = self::rig(shape);
    let park = crate::analysis::clearance::ParkView { lift: 1., forward: 0. };
    reversing.frame_park(park);
    let eye = reversing.eye();
    reversing.frame_junction(wide);
    assert_eq!(reversing.eye(), eye);
}
