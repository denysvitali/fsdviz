//! The camera, and what it can see.
use glam::{DVec3, Mat4, Vec3, Vec4};
use map_format::geo;

/// A place with its own axes: x east, y up, z south.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    /// Earth-centred, Earth-fixed.
    pub origin: DVec3,
    pub axes: [DVec3; 3],
}

impl Pose {
    /// Radians, and metres above the ellipsoid.
    pub fn new(lat: f64, lon: f64, height: f64) -> Self {
        Self { origin: geo::ecef(lat, lon, height), axes: geo::axes(lat, lon) }
    }

    pub fn direction(&self, d: DVec3) -> Vec3 {
        Vec3::from_array(self.axes.map(|a| a.dot(d) as f32))
    }

    pub fn relative(&self, p: DVec3) -> Vec3 {
        self.direction(p - self.origin)
    }

    pub fn world(&self, p: DVec3) -> DVec3 {
        self.origin + self.axes[0] * p.x + self.axes[1] * p.y + self.axes[2] * p.z
    }

    /// Takes places relative to `self` to places relative to `other`.
    pub fn to(&self, other: &Pose) -> Mat4 {
        let [x, y, z] = self.axes.map(|a| other.direction(a).extend(0.));
        Mat4::from_cols(x, y, z, other.relative(self.origin).extend(1.))
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct View {
    pub pose: Pose,
    /// Clockwise from north and up from the horizon, radians.
    pub heading: f32,
    pub pitch: f32,
    /// Vertical, radians.
    pub fov: f32,
    pub size: [u32; 2],
    /// Metres from the eye down to the ground, for the clip planes, shadows
    /// and the land beyond the last tile.
    pub above: f32,
}

impl View {
    pub fn forward(&self) -> Vec3 {
        let ((sh, ch), (sp, cp)) = (self.heading.sin_cos(), self.pitch.sin_cos());
        Vec3::new(sh * cp, sp, -ch * cp)
    }

    pub fn right(&self) -> Vec3 {
        Vec3::new(self.heading.cos(), 0., self.heading.sin())
    }

    /// Of a camera that never rolls, looking along `forward`.
    pub fn toward(pose: Pose, forward: Vec3, fov: f32, size: [u32; 2], above: f32) -> Self {
        Self { pose, heading: forward.x.atan2(-forward.z), pitch: forward.y.clamp(-1., 1.).asin(), fov, size, above }
    }

    /// Pixels a metre covers at a distance of one metre.
    pub fn focal(&self) -> f32 {
        self.size[1] as f32 * 0.5 / (self.fov * 0.5).tan()
    }

    /// Nothing is close to a high eye, and far surfaces need the precision.
    pub fn near(&self) -> f32 {
        (0.12 + (self.above - 90.).max(0.) * 0.25).min(200.)
    }

    /// Whether the same close-up depth image still covers these streets.
    pub(crate) fn serves(&self, want: &Self) -> bool {
        self.forward().dot(want.forward()) > 0.998 && self.right().dot(want.right()) > 0.998 && (self.fov - want.fov).abs() < 0.05
            && self.size == want.size && self.pose.origin.distance(want.pose.origin) < 0.85
    }

    /// As for a shadow, with zero nearest the light.
    pub(crate) fn depth_clip(&self) -> Mat4 {
        let mut clip = self.clip().transpose();
        clip.z_axis = clip.w_axis - clip.z_axis;
        clip.transpose()
    }

    /// From places relative to the eye to clip space. Depth is 1 at the near
    /// plane and 0 at infinity, which spreads f32's precision evenly.
    pub fn clip(&self) -> Mat4 {
        let (right, forward) = (self.right(), self.forward());
        let up = right.cross(forward);
        let y = 1. / (self.fov * 0.5).tan();
        let x = y * self.size[1] as f32 / self.size[0] as f32;
        let rows = [(right * x).extend(0.), (up * y).extend(0.), Vec4::new(0., 0., 0., self.near()), forward.extend(0.)];
        Mat4::from_cols_array_2d(&rows.map(|r| r.to_array())).transpose()
    }
}

/// The half-spaces a clip matrix keeps, for culling.
#[derive(Clone, Copy, Debug)]
pub struct Frustum([Vec4; 4]);

impl Frustum {
    pub fn new(clip: Mat4) -> Self {
        let [x, y, w] = [0, 1, 3].map(|i| clip.row(i));
        Self([w + x, w - x, w + y, w - y].map(|p| p / p.truncate().length()))
    }

    pub fn bounds(&self, centre: Vec3, half: Vec3) -> bool {
        self.0.iter().all(|p| p.dot(centre.extend(1.)) > -p.truncate().abs().dot(half))
    }

    pub fn sphere(&self, centre: Vec3, radius: f32) -> bool {
        self.0.iter().all(|p| p.dot(centre.extend(1.)) > -radius)
    }

    /// Whether any of a convex body with these corners may be inside.
    pub fn hull(&self, corners: &[Vec3]) -> bool {
        self.0.iter().all(|p| corners.iter().any(|c| p.dot(c.extend(1.)) > 0.))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn view() -> View {
        View { pose: Pose::new(0.8, 0.15, 400.), heading: 0.7, pitch: -0.2, fov: 1., size: [1600, 900], above: 1.6 }
    }

    #[test]
    fn depth_matches_the_contact_filter_and_turning_overhead_updates_it() {
        let v = View { pitch: -std::f32::consts::FRAC_PI_2, ..view() };
        let clip = v.depth_clip();
        for distance in [0.14, 2., 20., 60.] {
            let q = clip * (v.forward() * distance).extend(1.);
            let metres = v.near() / (1. - q.z / q.w);
            assert!((metres - distance).abs() < 0.002);
        }
        assert!(v.serves(&View { heading: v.heading + 0.01, ..v }));
        assert!(!v.serves(&View { heading: v.heading + 1., ..v }));
    }

    #[test]
    fn clip_centres_what_lies_ahead() {
        let v = view();
        let p = v.clip() * (v.forward() * 50.).extend(1.);
        assert!(p.x.abs() < 1e-4 && p.y.abs() < 1e-4 && (p.w - 50.).abs() < 1e-3);
        assert!((p.z / p.w - v.near() / 50.).abs() < 1e-7);
        let right = v.clip() * (v.forward() * 50. + v.right()).extend(1.);
        assert!(right.x > 0.);
        // A metre at one metre.
        assert!((right.x / right.w * 800. * 50. - v.focal()).abs() < 0.1);
    }

    #[test]
    fn poses_convert_without_drift() {
        let (a, b) = (Pose::new(0.8, 0.15, 400.), Pose::new(0.8004, 0.1503, 20.));
        let p = DVec3::new(120., -30., 77.);
        let direct = b.relative(a.world(p));
        assert!((a.to(&b).transform_point3(p.as_vec3()) - direct).length() < 2e-3);
        let north = a.relative(geo::ecef(0.8 + 1e-5, 0.15, 400.));
        assert!(north.z < -60. && north.x.abs() < 1e-3 && north.y.abs() < 1e-3);
    }

    #[test]
    fn culls_what_is_behind() {
        let v = view();
        let f = Frustum::new(v.clip());
        assert!(f.sphere(v.forward() * 900., 1.) && !f.sphere(v.forward() * -20., 5.) && f.sphere(v.forward() * -20., 30.));
        assert!(!f.sphere(v.right() * 100., 5.));
        let square = [-1., 1.].map(|s| v.forward() * 10. + v.right() * 300. * s);
        assert!(f.hull(&square) && !f.hull(&square.map(|p| p + v.right() * 700.)));
    }
}
