//! A replay never hides the car it follows: road users, signs and traffic
//! lights that come between it and the camera turn to glass.
use glam::Vec3;

/// The car's rear bumper. The scene's origin is the rear axle.
pub const BUMPER: Vec3 = Vec3::new(0., 0.3, 1.);

/// How solid to draw something with `car` behind it. It turns to glass on its
/// way in between, and is gone before the camera is inside it. `gap`: metres
/// from a point to its convex shape, 0 or less inside. The line of sight
/// widens to `room` metres on either side of the car.
pub fn clearance(eye: Vec3, car: Vec3, room: f32, gap: impl Fn(Vec3) -> f32) -> f32 {
    const GOLDEN: f32 = 0.618_034;
    // Along a straight line the way to a convex shape has a single dip.
    let at = |k: f32| gap(eye.lerp(car, k)) - room * k;
    let (mut from, mut to) = (0f32, 1f32);
    let (mut left, mut right) = (1. - GOLDEN, GOLDEN);
    let (mut near, mut far) = (at(left), at(right));
    for _ in 0..16 {
        if near < far {
            to = right;
            (right, far) = (left, near);
            left = to - GOLDEN * (to - from);
            near = at(left);
        } else {
            from = left;
            (left, near) = (right, far);
            right = from + GOLDEN * (to - from);
            far = at(right);
        }
    }
    let smooth = |k: f32| { let k = k.clamp(0., 1.); k * k * (3. - 2. * k) };
    (0.2 + 0.8 * smooth(near.min(far) + 0.1)) * smooth(gap(eye) - 0.2)
}

/// The same for a post, an arm or a sign: a rod from `a` to `b`. The middle
/// of the car is at `body_z`.
pub fn rod(eye: Vec3, body_z: f32, [a, b]: [Vec3; 2], radius: f32) -> f32 {
    let along = b - a;
    clearance(eye, Vec3::new(0., 1., body_z), 1., |p| {
        let k = (p - a).dot(along) / along.length_squared().max(1e-6);
        p.distance(a + along * k.clamp(0., 1.)) - radius
    })
}

#[test]
fn a_post_turns_to_glass_only_between_the_camera_and_the_car() {
    let post = |x: f32, z: f32| [Vec3::new(x, 0., z), Vec3::new(x, 3., z)];
    let shown = |eye: Vec3, x: f32, z: f32| rod(eye, -1.35, post(x, z), 0.1);
    let chase = Vec3::new(0., 3.4, 9.);
    assert_eq!(shown(chase, 2.6, -1.), 1., "on the kerb beside the car");
    assert_eq!(shown(chase, 0.5, -9.), 1., "ahead");
    assert_eq!(shown(chase, 1., 14.), 1., "behind the camera");
    assert_eq!(shown(Vec3::new(9., 9., -1.), 7.5, -1.), 1., "below the line of sight");
    assert!((0.19..0.3).contains(&shown(Vec3::new(9., 2.6, -2.), 4., -2.)));
    assert_eq!(shown(Vec3::new(4.1, 2., -2.), 4., -2.), 0., "at the camera");
    // Driving past one with the camera far off to the side, in small steps.
    let eye = Vec3::new(40., 9., 12.);
    let pass: Vec<f32> = (0..200u8).map(|i| shown(eye, 5., 10. - 0.1 * f32::from(i))).collect();
    let lowest = pass.iter().copied().fold(1., f32::min);
    assert!(pass[0] == 1. && pass[199] == 1. && lowest < 0.21, "{pass:?}");
    assert!(pass.windows(2).all(|w| (w[0] - w[1]).abs() < 0.14), "{pass:?}");
    // It dips once: no flicker from how finely the line is searched.
    let turns = pass.windows(3).filter(|w| (w[1] - w[0]) * (w[2] - w[1]) < 0.).count();
    assert!(turns <= 1, "{turns} {pass:?}");
}
