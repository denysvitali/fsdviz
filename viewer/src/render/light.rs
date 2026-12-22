//! Sun, sky fill and the sun's shadow camera. Pure, tested natively.
use glam::{Mat4, Vec3};

/// sRGB hex (as three.js `Color.set(0x…)`) to linear RGB.
pub fn linear(hex: u32) -> Vec3 {
    // A dense voxel overlay can submit 20,000 colours per frame.
    static LINEAR: std::sync::LazyLock<[f32; 256]> = std::sync::LazyLock::new(|| std::array::from_fn(|i| {
        let c = i as f32 / 255.0;
        if c <= 0.04045 {
            c / 12.92
        } else {
            ((c + 0.055) / 1.055).powf(2.4)
        }
    }));
    let channel = |shift: u32| LINEAR[((hex >> shift) & 0xff) as usize];
    Vec3::new(channel(16), channel(8), channel(0))
}

/// Where the key light stands for a time of day: bearing offset from the
/// car's heading and slope (height over horizontal distance).
struct Sun {
    angle: f32,
    slope: f32,
}

// The evening key stands higher than the drawn disk (14° against 5°) so
// the roof's shadow doesn't run past the chase camera.
const NOON: Sun = Sun { angle: 2.78, slope: 0.9 };
const EVENING: Sun = Sun { angle: 2.26, slope: 0.25 };
/// Distance of the light from the scene origin (three.js light position).
const SUN_DISTANCE: f32 = 52.0;
/// Shadow camera: ±32 m square, 0.3–122 m deep (daylight.ts).
const SHADOW_HALF: f32 = 32.0;
const SHADOW_NEAR: f32 = 0.3;
const SHADOW_FAR: f32 = 122.0;

/// The light rig for one frame, in linear RGB and three.js intensities.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lighting {
    /// Sun position (scene frame); the light shines toward the origin.
    pub sun_position: Vec3,
    pub sun_color: Vec3,
    pub sun_intensity: f32,
    /// Hemisphere fill: sky and ground colours, intensity.
    pub sky: Vec3,
    pub ground: Vec3,
    pub fill_intensity: f32,
    /// Scale of the sky reflections and ambient sky light (environment).
    pub environment: f32,
    /// Atmosphere (render/layers/env_light.rs sets these per frame): the
    /// distance haze colour, the reflected sky gradient (horizon, zenith).
    pub haze: Vec3,
    pub horizon: Vec3,
    pub zenith: Vec3,
    /// Covered parking 0..1: the haze closes in to an illustrative garage.
    pub indoor: f32,
    /// The valley terrain is drawn (Full): the haze thins to 82% by 172 m
    /// so distant buildings stand against the hills (daylight.ts).
    pub valley: f32,
    /// Cloud shadows: the pose (east, north, heading) whose road
    /// coordinates fix the pattern, and its strength (0 = none).
    pub clouds: [f32; 4],
}

impl Lighting {
    /// Daylight for the car's `heading` (radians); `golden` is the
    /// evening rig.
    pub fn daylight(heading: f32, golden: bool) -> Lighting {
        let sun = if golden { EVENING } else { NOON };
        let bearing = heading + sun.angle;
        Lighting {
            sun_position: Vec3::new(bearing.sin(), sun.slope, -bearing.cos()) * SUN_DISTANCE,
            sun_color: linear(if golden { 0xffba6b } else { 0xffe7c4 }),
            sun_intensity: if golden { 4.3 } else { 4.65 },
            sky: linear(if golden { 0xb3ceef } else { 0xc4deff }),
            ground: linear(if golden { 0x806b6b } else { 0xb8b3aa }),
            fill_intensity: if golden { 1.24 } else { 0.82 },
            environment: if golden { 0.77 } else { 0.93 },
            // daylight.ts's Fast haze ("mist") and canvas sky gradient.
            haze: linear(0xa5b6c3),
            horizon: linear(0xd6e5ef),
            zenith: linear(0x6497c9),
            indoor: 0.0,
            valley: 0.0,
            clouds: [0.0; 4],
        }
    }

    /// An oblique key separates the illuminated shoulder from the glass.
    /// This is display lighting, independent of compass heading and GPS.
    /// Shadow projection and material response must use the same source.
    pub fn live(night: bool) -> Self {
        let mut rig = Self::daylight(0., false);
        rig.sun_position = Vec3::new(-0.83, 0.72, -0.57) * SUN_DISTANCE;
        if night {
            rig.sun_color = linear(0xc2dfff);
            rig.sun_intensity = 1.54;
            rig.sky = linear(0xa4c6f2);
            rig.ground = linear(0x696270);
            rig.fill_intensity = 0.61;
            rig.environment = 0.86;
            rig.haze = linear(0x384b65);
            rig.horizon = linear(0x7895b8);
            rig.zenith = linear(0x050c1c);
        } else {
            rig.sun_color = linear(0xffe5c5);
            rig.sun_intensity = 4.9;
            rig.sky = linear(0xc9e2ff);
            rig.ground = linear(0xb1a69d);
            rig.haze = linear(0xb7c9d8);
            rig.horizon = linear(0xfff3de);
            rig.zenith = linear(0x3d83c1);
        }
        rig
    }

    /// Unit vector toward the sun.
    pub fn to_sun(&self) -> Vec3 {
        self.sun_position.normalize()
    }

    /// World → shadow clip space (orthographic from the sun to the origin),
    /// wgpu depth 0..1.
    pub fn shadow_matrix(&self) -> Mat4 {
        let up = if self.to_sun().y.abs() > 0.999 { Vec3::Z } else { Vec3::Y };
        let view = glam::camera::rh::view::look_at_mat4(self.sun_position, Vec3::ZERO, up);
        let proj = glam::camera::rh::proj::directx::orthographic(
            -SHADOW_HALF,
            SHADOW_HALF,
            -SHADOW_HALF,
            SHADOW_HALF,
            SHADOW_NEAR,
            SHADOW_FAR,
        );
        proj * view
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn srgb_to_linear() {
        assert_eq!(linear(0xffffff), Vec3::ONE);
        assert_eq!(linear(0), Vec3::ZERO);
        assert!((linear(0x808080).x - 0.2158605).abs() < 1e-5);
    }

    #[test]
    fn sun_follows_heading() {
        let a = Lighting::daylight(0.0, false);
        let b = Lighting::daylight(std::f32::consts::FRAC_PI_2, false);
        assert!((a.sun_position.length() - (1.0f32 + 0.81).sqrt() * 52.0).abs() < 1e-3);
        assert!((a.sun_position.y - b.sun_position.y).abs() < 1e-4);
        assert!((a.sun_position.x - b.sun_position.x).abs() > 1.0);
        // Evening sun is low.
        assert!(Lighting::daylight(0.0, true).to_sun().y < a.to_sun().y);
    }

    #[test]
    fn shadow_box_covers_the_car_surroundings() {
        let m = Lighting::daylight(0.4, false).shadow_matrix();
        for p in [Vec3::ZERO, Vec3::new(20.0, 0.0, -20.0), Vec3::new(-20.0, 3.0, 20.0)] {
            let c = m.project_point3(p);
            assert!(c.x.abs() <= 1.0 && c.y.abs() <= 1.0, "{p:?} -> {c:?}");
            assert!((0.0..=1.0).contains(&c.z), "{p:?} -> {c:?}");
        }
        // Points nearer the sun are nearer in depth.
        let lighting = Lighting::daylight(0.4, false);
        let toward = m.project_point3(lighting.to_sun() * 5.0);
        assert!(toward.z < m.project_point3(Vec3::ZERO).z);
    }
}
