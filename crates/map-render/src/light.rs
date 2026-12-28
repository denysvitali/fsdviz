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
}

impl Light {
    /// A clear morning.
    pub const DAY: Self = Self {
        toward: Vec3::new(0.66, 0.68, 0.31), sun: Vec3::new(1.18, 1.01, 0.79), sky: Vec3::new(0.60, 0.62, 0.66), ground: Vec3::new(0.36, 0.29, 0.21),
        bounce: Vec3::new(0.42, 0.40, 0.37), haze: Vec3::new(0.42, 0.53, 0.64), sight: 8700., dome: Vec3::ONE, exposure: 1., adapt: true, lamps: 0.,
    };
    /// A town under a moon.
    pub const NIGHT: Self = Self {
        toward: Vec3::new(-0.45, 0.75, -0.48), sun: Vec3::new(0.035, 0.042, 0.055), sky: Vec3::new(0.050, 0.058, 0.080), ground: Vec3::new(0.040, 0.034, 0.028),
        bounce: Vec3::new(0.085, 0.066, 0.046), haze: Vec3::new(0.016, 0.021, 0.034), sight: 5000., dome: Vec3::new(0.030, 0.040, 0.066), exposure: 1.4, adapt: false, lamps: 1.,
    };

    /// As `Frame` in common.wgsl ends, for an eye so many metres up: most of
    /// the haze lies on the ground, so a town is clear also from far above.
    pub(crate) fn uniform(&self, above: f32) -> [[f32; 4]; 6] {
        let up = above.max(1.) / 2500.;
        let thin = (1. - (-up).exp()) / up;
        [
            self.sun.extend(self.lamps), self.sky.extend(thin / self.sight.max(1.)), self.ground.extend(0.), self.bounce.extend(0.), self.haze.extend(0.), self.dome.extend(0.),
        ].map(|v| v.to_array())
    }
}

impl Default for Light {
    fn default() -> Self {
        Self::DAY
    }
}
