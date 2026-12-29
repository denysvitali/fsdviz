//! What lights the map. The host fills it in, or takes [`Light::DAY`].
use glam::Vec3;

/// Colours are linear: what a white surface sends back.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Light {
    /// The way to the sun or moon: x east, y up, z south. Any length.
    pub toward: Vec3,
    /// From there, onto a surface that faces it.
    pub sun: Vec3,
    /// From the open sky, and from sunlit ground below.
    pub sky: Vec3,
    pub ground: Vec3,
    /// What walls send into the shade.
    pub bounce: Vec3,
    /// Of the air, and the metres after which about two thirds of what lies
    /// behind are gone.
    pub haze: Vec3,
    pub sight: f32,
    /// Tints the photographed sky, also in mirrors.
    pub dome: Vec3,
    pub exposure: f32,
    /// Whether to open up in narrow streets.
    pub adapt: bool,
    /// How many windows and street lamps are lit, 0 to 1.
    pub lamps: f32,
    /// 1 keeps what is dark apart, as eyes do that got used to it.
    pub dark: f32,
}

impl Light {
    /// A clear afternoon. Keep open pavement nearly neutral, with four to five
    /// times as much light in the sun as in open shade. The warm light off
    /// the ground matters most on the lower faces of buildings.
    pub const DAY: Self = Self {
        toward: Vec3::new(-0.405, 0.59, 0.698), sun: Vec3::new(1.90, 1.72, 1.50), sky: Vec3::new(0.253, 0.334, 0.465), ground: Vec3::new(0.30, 0.251, 0.192),
        bounce: Vec3::new(0.123, 0.113, 0.106), haze: Vec3::new(0.27, 0.45, 0.71), sight: 8300., dome: Vec3::ONE, exposure: 1., adapt: true, lamps: 0., dark: 0.,
    };
    /// Low western sun. Vertical faces still catch direct light while
    /// most of the light on horizontal surfaces comes from the sky.
    pub const SUNSET: Self = Self {
        toward: Vec3::new(-0.964, 0.166, 0.207), sun: Vec3::new(2.32, 1.25, 0.56), sky: Vec3::new(0.161, 0.218, 0.329), ground: Vec3::new(0.155, 0.114, 0.094),
        bounce: Vec3::new(0.113, 0.087, 0.071), haze: Vec3::new(0.36, 0.34, 0.42), sight: 7050., dome: Vec3::new(0.83, 0.63, 0.58), exposure: 1.15, adapt: true, lamps: 0.16, dark: 0.09,
    };
    /// A town under a moon.
    pub const NIGHT: Self = Self {
        toward: Vec3::new(-0.45, 0.75, -0.48), sun: Vec3::new(0.10, 0.12, 0.16), sky: Vec3::new(0.072, 0.082, 0.106), ground: Vec3::new(0.024, 0.024, 0.028),
        bounce: Vec3::new(0.056, 0.060, 0.070), haze: Vec3::new(0.010, 0.015, 0.027), sight: 6000., dome: Vec3::new(0.030, 0.040, 0.066), exposure: 1., adapt: false, lamps: 1., dark: 1.,
    };
    /// What the lamps of a whole town send back down from its walls and air.
    const TOWN: Vec3 = Vec3::new(0.060, 0.057, 0.053);

    /// Only the light baked into the overhead and mirrored views counts.
    /// Reapplying exposure or turning the camera can use the same colours.
    pub(crate) fn same_colours(self, other: Self) -> bool {
        self.sun.abs_diff_eq(other.sun, 0.03) && self.sky.abs_diff_eq(other.sky, 0.015)
            && self.ground.abs_diff_eq(other.ground, 0.015) && self.haze.abs_diff_eq(other.haze, 0.025)
            && (self.lamps - other.lamps).abs() < 0.025 && (self.sight - other.sight).abs() < 0.04 * self.sight.max(1.)
    }

    /// As `Frame` in common.wgsl ends, for an eye so many metres up: most of
    /// the haze lies on the ground, so a town is clear also from far above.
    /// `town` is 1 in the middle of one.
    pub(crate) fn uniform(&self, above: f32, town: f32, wide: bool) -> [[f32; 4]; 6] {
        let glow = Self::TOWN * (self.lamps * town);
        let up = above.max(1.) / 2500.;
        let thin = (1. - (-up).exp()) / up;
        [
            self.sun.extend(self.lamps), (self.sky + glow).extend(thin / self.sight.max(1.)), (self.ground + glow * 0.4).extend(0.), (self.bounce + glow).extend(if wide { self.lamps } else { 0. }), self.haze.extend(0.), self.dome.extend(self.dark),
        ].map(|v| v.to_array())
    }
}

impl Default for Light {
    fn default() -> Self {
        Self::DAY
    }
}
