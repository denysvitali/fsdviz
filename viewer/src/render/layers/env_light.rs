//! The light rig and sky alignment for one frame (daylight.ts `update`
//! and `skyAlignment`): golden hour or daylight. Pure, tested natively.
//!
//! The evening key lights the scene from 14° (slope 0.25) while the disk
//! drawn in the sky sits at 5°: at the disk's own height the car's roof
//! cast a 16 m shadow that ran past the chase camera.
use crate::render::light::{linear, Lighting};
use glam::Vec3;
use std::f32::consts::{PI, TAU};

/// A time of day: where the photo's sun is, where the key light stands.
#[derive(Clone, Copy, Debug)]
pub struct Sun {
    /// Equirect u of the photographed sun.
    pub u: f32,
    /// Bearing offset from the car's heading, radians.
    pub angle: f32,
    /// Key light height over horizontal distance.
    pub slope: f32,
    /// Drawn disk height (tangent).
    pub disk: f32,
}

pub const NOON: Sun = Sun { u: 0.6, angle: 2.78, slope: 0.9, disk: 0.9 };
/// The Kiara panorama puts its disk at pixel (5050, 1968) of 8192 × 4096.
pub const EVENING: Sun = Sun { u: 5050.0 / 8192.0, angle: 2.26, slope: 0.25, disk: 0.09 };
/// The photographed disk's equirect v (three.js convention, 1 = up).
pub const EVENING_DISK_V: f32 = 1.0 - 1968.0 / 4096.0;
const SUN_DISTANCE: f32 = 52.0;
/// Which panorama the sky shows (and reflections lean toward).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Panorama {
    Day,
    Evening,
}

/// How the panorama is turned and lifted (equirect offsets added to the
/// view direction's uv) and graded.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SkyState {
    pub panorama: Panorama,
    pub rotation: f32,
    pub lift: f32,
    /// 1 with the evening photo (sunset grading, solar disk), else 0.
    pub warmth: f32,
    /// Sky and horizon shown (0 = neutral haze background).
    pub scenery: f32,
    /// Built-up share outdoors: the town skyline replaces the mountains.
    pub urban: f32,
    pub landscape: bool,
}

/// Inputs of one frame.
#[derive(Clone, Copy, Debug)]
pub struct Conditions {
    /// Car heading, radians counterclockwise from east (the sun keeps
    /// its compass bearing as the car turns).
    pub heading: f32,
    /// Camera height above the road (lifts the day photo for high views).
    pub height: f32,
    /// Sky and horizon on (and not hidden by the view).
    pub scenery: bool,
    /// The Golden hour toggle.
    pub golden: bool,
    /// The evening panorama is available (Full, loaded).
    pub sunset: bool,
    /// Additional illustrative geometry was explicitly enabled.
    pub landscape: bool,
    /// Built-up share 0..1 (settlement.rs), already zero indoors.
    pub urban: f32,
    /// Full rendering: the atmosphere matches the valley's air light.
    pub full: bool,
    /// The pose that fixes cloud shadows in road coordinates.
    pub east: f64,
    pub north: f64,
}

/// One frame's light, sky and the sun used for baked farmhouse shadows.
#[derive(Clone, Copy, Debug)]
pub struct Rig {
    pub lighting: Lighting,
    pub sky: SkyState,
    pub sun: Sun,
}

/// daylight.ts `skyAlignment`: equirect rotation and lift of the photo.
pub fn sky_alignment(heading: f32, height: f32, golden: bool) -> (f32, f32, f32) {
    let sun = if golden { EVENING } else { NOON };
    let bearing = heading + sun.angle;
    let rotation = sun.u - 0.25 - bearing / TAU;
    let lift = if golden {
        0.5 - 1968.0 / 4096.0 - sun.disk.atan() / PI
    } else {
        (height.min(22.0) / 110.0).atan() / PI
    };
    (bearing, rotation, lift)
}

fn mix(a: Vec3, b: Vec3, k: f32) -> Vec3 {
    a + (b - a) * k
}

fn lerp(a: f32, b: f32, k: f32) -> f32 {
    a + (b - a) * k
}

/// A sky backdrop on its own leaves road lighting and shadows unchanged.
pub fn rig(c: &Conditions) -> Rig {
    let warm = c.sunset && c.golden && c.scenery;
    let panorama = if warm { Panorama::Evening } else { Panorama::Day };
    let warmth = if warm { 1.0 } else { 0.0 };
    let sun = if warm { EVENING } else { NOON };
    let (bearing, rotation, lift) = sky_alignment(c.heading, c.height, warm);
    let outside = Vec3::new(bearing.sin(), sun.slope, -bearing.cos()) * SUN_DISTANCE;
    let pick = |w: u32, d: u32| linear(if warm { w } else { d });

    let open_air = if !c.landscape {
        pick(0xf4d6c2, 0xe9eaf1)
    } else if c.full {
        mix(linear(0xaabccc), linear(0xc8abba), warmth)
    } else {
        mix(linear(0xa5b6c3), linear(0x9c9bad), warmth)
    };
    // The reflected sky gradient (no panorama in reflections yet).
    let (horizon, zenith) = match panorama {
        Panorama::Evening => (linear(0xe6c4a4), linear(0x6d86a8)),
        _ => (linear(0xd6e5ef), linear(0x6497c9)),
    };
    let lighting = Lighting {
        sun_position: outside,
        sun_color: pick(0xffba6b, 0xfff6ec),
        sun_intensity: if warm { 4.3 } else if c.landscape { 4.65 } else { 2.65 },
        sky: pick(0xb3ceef, 0xc4deff),
        ground: pick(0x806b6b, 0xb8b3aa),
        fill_intensity: if warm { 1.24 } else { 0.82 },
        environment: if warm { 0.77 } else { 0.93 },
        haze: open_air,
        horizon,
        zenith,
        indoor: 0.0,
        valley: 0.0,
        clouds: [
            c.east as f32,
            c.north as f32,
            c.heading,
            if c.landscape { lerp(0.76, 0.34, warmth) } else { 0.0 },
        ],
    };
    let sky = SkyState {
        panorama,
        rotation,
        lift,
        warmth,
        scenery: if c.scenery { 1.0 } else { 0.0 },
        urban: c.urban,
        landscape: c.landscape,
    };
    Rig { lighting, sky, sun }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn conditions() -> Conditions {
        Conditions {
            heading: 0.4,
            height: 3.0,
            scenery: true,
            golden: true,
            sunset: true,
            landscape: false,
            urban: 0.0,
            full: true,
            east: 10.0,
            north: -4.0,
        }
    }

    #[test]
    fn golden_key_stands_higher_than_the_drawn_disk() {
        let r = rig(&conditions());
        assert_eq!(r.sky.panorama, Panorama::Evening);
        let elevation = r.lighting.to_sun().y.asin().to_degrees();
        assert!((elevation - 14.0).abs() < 0.1, "{elevation}");
        // The photo is lifted so its disk sits at atan(0.09) ≈ 5° above the horizon.
        let disk = (EVENING_DISK_V - r.sky.lift - 0.5) * 180.0;
        assert!((disk - 0.09f32.atan().to_degrees()).abs() < 0.01, "{disk}");
        // Light and photo turn together with the car.
        let turned = rig(&Conditions { heading: 1.4, ..conditions() });
        assert!((turned.sky.rotation - r.sky.rotation + 1.0 / TAU).abs() < 1e-5);
    }

    #[test]
    fn daylight_without_the_sunset_photo_or_scenery() {
        for c in [Conditions { sunset: false, ..conditions() }, Conditions { golden: false, ..conditions() }] {
            let r = rig(&c);
            assert_eq!((r.sky.panorama, r.sky.warmth), (Panorama::Day, 0.0));
            assert!((r.lighting.sun_intensity - 2.65).abs() < 1e-6);
            let landscape = rig(&Conditions { landscape: true, ..c });
            assert!((landscape.lighting.sun_intensity - 4.65).abs() < 1e-6);
        }
        let hidden = rig(&Conditions { scenery: false, ..conditions() });
        assert_eq!((hidden.sky.scenery, hidden.lighting.clouds[3]), (0.0, 0.0));
    }

    #[test]
    fn sky_alone_leaves_daylight_and_road_contrast_unchanged() {
        let c = Conditions { golden: false, ..conditions() };
        let a = rig(&c);
        let b = rig(&Conditions { scenery: false, ..c });
        assert_ne!(a.sky.scenery, b.sky.scenery);
        assert_eq!(a.lighting.haze, b.lighting.haze);
        assert_eq!(a.lighting.sun_position, b.lighting.sun_position);
        assert_eq!(a.lighting.clouds[3], 0.);
    }
}
