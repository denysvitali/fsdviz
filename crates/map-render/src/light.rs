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
    /// A clear morning.
    pub const DAY: Self = Self {
        toward: Vec3::new(0.66, 0.68, 0.31), sun: Vec3::new(1.16, 1.055, 0.94), sky: Vec3::new(0.515, 0.62, 0.755), ground: Vec3::new(0.32, 0.285, 0.252),
        bounce: Vec3::new(0.315, 0.32, 0.33), haze: Vec3::new(0.42, 0.53, 0.64), sight: 8700., dome: Vec3::ONE, exposure: 1., adapt: true, lamps: 0., dark: 0.,
    };
    /// A town under a moon.
    pub const NIGHT: Self = Self {
        toward: Vec3::new(-0.45, 0.75, -0.48), sun: Vec3::new(0.10, 0.12, 0.16), sky: Vec3::new(0.072, 0.082, 0.106), ground: Vec3::new(0.024, 0.024, 0.028),
        bounce: Vec3::new(0.056, 0.060, 0.070), haze: Vec3::new(0.010, 0.015, 0.027), sight: 6000., dome: Vec3::new(0.030, 0.040, 0.066), exposure: 1., adapt: false, lamps: 1., dark: 1.,
    };
    /// What the lamps of a whole town send back down from its walls and air.
    const TOWN: Vec3 = Vec3::new(0.060, 0.057, 0.053);

    /// As `Frame` in common.wgsl ends, for an eye so many metres up: most of
    /// the haze lies on the ground, so a town is clear also from far above.
    /// `town` is 1 in the middle of one.
    pub(crate) fn uniform(&self, above: f32, town: f32) -> [[f32; 4]; 6] {
        let glow = Self::TOWN * (self.lamps * town);
        let up = above.max(1.) / 2500.;
        let thin = (1. - (-up).exp()) / up;
        [
            self.sun.extend(self.lamps), (self.sky + glow).extend(thin / self.sight.max(1.)), (self.ground + glow * 0.4).extend(0.), (self.bounce + glow).extend(0.), self.haze.extend(0.), self.dome.extend(self.dark),
        ].map(|v| v.to_array())
    }
}

impl Default for Light {
    fn default() -> Self {
        Self::DAY
    }
}
