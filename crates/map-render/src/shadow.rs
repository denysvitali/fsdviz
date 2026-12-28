//! Shadows of the sun in two squares about the viewer, a sharp one and a wide
//! one, and in a third what hides the sky, seen from straight above. Nothing moves in a map, so they are drawn again only once the viewer
//! has left the middle.
use crate::view::{Pose, View};
use glam::{DVec3, Mat4, Vec3, Vec4};

pub const CASCADES: usize = 2;
/// The square of the sky, after those of the sun.
pub const COVER: usize = CASCADES;
/// No longer worth it from up there, metres.
const CEILING: f32 = 2500.;
/// How dark shadows are from so far up: they fade before they end.
pub fn strength(above: f32) -> f32 {
    (2. - above * 2. / CEILING).clamp(0., 1.)
}

/// How far up-sun a roof or tree may still throw a shadow into the square.
const TALL: f32 = 350.;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cascade {
    /// The middle, with the axes of the anchor.
    pub pose: Pose,
    pub radius: f32,
}

/// Where the light looks from: right and up of its picture, and the way to
/// the sun.
pub fn light_axes(sun: Vec3) -> [Vec3; 3] {
    let right = Vec3::Y.cross(sun).normalize_or(Vec3::X);
    [right, sun.cross(right), sun]
}

impl Cascade {
    /// The square this view needs, about what is `reach` ahead on the ground.
    /// `size` in texels: it moves by whole ones, or edges would crawl.
    pub fn new(view: &View, index: usize, anchor: &Pose, sun: Vec3, size: u32) -> Option<Self> {
        if view.above > CEILING { return None; }
        let above = view.above.max(1.);
        let radius = [(above * 0.75).max(34.), (above * 2.6).max(210.), (above * 1.5).max(80.)][index];
        // Steps, so that climbing doesn't redraw them each frame.
        let radius = 1.25f32.powf(radius.log(1.25).ceil());
        let forward = view.forward();
        let flat = Vec3::new(forward.x, 0., forward.z).normalize_or(Vec3::NEG_Z);
        let ahead = if forward.y < -0.05 { (above / -forward.y * (1. - forward.y * forward.y).sqrt()).min(radius * 0.72) } else { radius * 0.72 };
        let middle = view.pose.world((flat * ahead - Vec3::Y * view.above).as_dvec3());
        let local = middle - anchor.origin;
        let local = DVec3::from_array(anchor.axes.map(|a| a.dot(local)));
        let texel = f64::from(2. * radius / size as f32);
        let snapped = light_axes(sun).map(|a| {
            let a = a.as_dvec3();
            a * (a.dot(local) / texel).round() * texel
        });
        Some(Self { pose: Pose { origin: anchor.world(snapped[0] + snapped[1] + snapped[2]), axes: anchor.axes }, radius })
    }

    /// Whether this square still serves a view that would like `want`.
    pub fn serves(&self, want: &Self) -> bool {
        self.radius == want.radius && self.pose.axes == want.pose.axes && self.pose.origin.distance(want.pose.origin) < f64::from(self.radius) * 0.2
    }

    /// Metres between depth 0 and 1.
    pub fn depth(&self) -> f32 {
        2. * self.radius + TALL
    }

    /// From places relative to the middle to clip space. Depth 0 is sunward.
    pub fn light(&self, sun: Vec3) -> Mat4 {
        let [right, up, toward] = light_axes(sun);
        let depth = self.depth();
        Mat4::from_cols_array_2d(&[
            (right / self.radius).extend(0.).to_array(),
            (up / self.radius).extend(0.).to_array(),
            (-toward / depth).extend((self.radius + TALL) / depth).to_array(),
            Vec4::W.to_array(),
        ]).transpose()
    }

    /// From places relative to the eye to the atlas, where the squares lie
    /// side by side. That of the sky has a picture of its own.
    pub fn atlas(&self, index: usize, sun: Vec3, eye: &Pose) -> Mat4 {
        let (at, count) = if index == COVER { (0., 1.) } else { (index as f32, CASCADES as f32) };
        let into = Mat4::from_cols_array_2d(&[
            [0.5 / count, 0., 0., (at + 0.5) / count],
            [0., -0.5, 0., 0.5],
            [0., 0., 1., 0.],
            [0., 0., 0., 1.],
        ]).transpose();
        into * self.light(sun) * eye.to(&self.pose)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SUN: Vec3 = Vec3::new(-0.48, 0.64, 0.6);

    fn view(lat: f64) -> View {
        View { pose: Pose::new(lat, 0.15, 402.), heading: 1.2, pitch: -0.1, fov: 1., size: [800, 600], above: 1.6 }
    }

    #[test]
    fn small_steps_keep_the_square_and_long_ones_move_it() {
        let anchor = Pose::new(0.8001, 0.1501, 0.);
        let at = |lat: f64| Cascade::new(&view(lat), 0, &anchor, SUN, 1024).unwrap();
        assert!(at(0.8).serves(&at(0.8 + 0.5e-6)) && !at(0.8).serves(&at(0.8 + 4e-6)));
        // Moves are whole texels across the light.
        let texel = 2. * at(0.8).radius / 1024.;
        let step = anchor.direction(at(0.8 + 4e-6).pose.origin - at(0.8).pose.origin).dot(light_axes(SUN)[0]) / texel;
        assert!((step - step.round()).abs() < 1e-2, "{step}");
        assert_eq!(Cascade::new(&View { above: 9000., ..view(0.8) }, 0, &anchor, SUN, 1024), None);
    }

    #[test]
    fn what_blocks_the_sun_is_nearer_at_the_same_texel() {
        let anchor = Pose::new(0.8001, 0.1501, 0.);
        let v = view(0.8);
        let c = Cascade::new(&v, 1, &anchor, SUN, 1024).unwrap();
        let m = c.atlas(1, SUN, &v.pose);
        let foot = v.forward() * 20.;
        let (a, b) = (m.transform_point3(foot), m.transform_point3(foot + SUN * 15.));
        assert!((a.truncate() - b.truncate()).length() < 1e-4 && b.z < a.z);
        assert!((0.5..1.).contains(&a.x) && (0. ..1.).contains(&a.y) && (0. ..1.).contains(&a.z));
    }
}
