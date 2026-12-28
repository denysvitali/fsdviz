//! Light for a real time of day (docs/scenery.md § Light): the sun's
//! altitude picks the palette, its azimuth and the car's heading aim the
//! shadows. Replay only. The car's AP pane keeps its fixed display light.
//! Pure, tested natively.
use crate::analysis::celestial::{Bearing, Sky};
use crate::render::light::{linear, Lighting};
use crate::ui::layers::Light;
use glam::Vec3;

/// Everything the shaders need beyond [`Lighting`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Daylight {
    pub lighting: Lighting,
    /// Scene directions of the drawn disks (below the horizon included).
    pub sun: Vec3,
    pub moon: Vec3,
    pub phase: f32,
    /// Light scattered around the sun, added to haze and sky toward it.
    pub glow: Vec3,
    /// Brightness of unlit surfaces relative to a clear midday.
    pub tint: Vec3,
    /// 0 day … 1 night: windows, stars, lamp halos.
    pub night: f32,
    /// How far headlights are on (they lead the darkness).
    pub lamps: f32,
    /// Heading, radians counterclockwise from east: stars, clouds.
    pub heading: f32,
}

/// Colours at one solar altitude (degrees), sRGB.
struct Key {
    altitude: f32,
    sun: (u32, f32),
    /// Hemisphere fill: sky side, ground side, intensity.
    fill: (u32, u32, f32),
    haze: u32,
    horizon: u32,
    zenith: u32,
    glow: (u32, f32),
}

#[rustfmt::skip]
const KEYS: [Key; 7] = [
    Key { altitude: -14., sun: (0xff7a3c, 0.0), fill: (0x8ea6d6, 0x4c4c60, 0.260), haze: 0x141f33, horizon: 0x263654, zenith: 0x060c1c, glow: (0x000000, 0.0) },
    Key { altitude: -7.,  sun: (0xff7a3c, 0.0), fill: (0x8ea8e0, 0x585a70, 0.330), haze: 0x2e3f61, horizon: 0x546a9a, zenith: 0x11234c, glow: (0xb0503c, 0.18) },
    Key { altitude: -2.5, sun: (0xff7a3c, 0.0), fill: (0xa6b8e2, 0x7a7488, 0.430), haze: 0x6e7898, horizon: 0xb89094, zenith: 0x264a86, glow: (0xff6a34, 0.60) },
    Key { altitude: 1.5,  sun: (0xffaa76, 3.3), fill: (0xc4cce0, 0x928884, 0.620), haze: 0xa8aeb8, horizon: 0xdccfcc, zenith: 0x4a76ab, glow: (0xff8c42, 0.74) },
    Key { altitude: 7.,   sun: (0xffcf9e, 6.1), fill: (0xd2dae4, 0xaca294, 0.660), haze: 0xb2c4d8, horizon: 0xbdd0e6, zenith: 0x3f74b6, glow: (0xffc890, 0.22) },
    Key { altitude: 16.,  sun: (0xffe8cc, 7.8), fill: (0xcbdaf0, 0xb5aa98, 0.650), haze: 0xa4c0de, horizon: 0xa2c6ef, zenith: 0x2f63b6, glow: (0xffe2b8, 0.11) },
    Key { altitude: 35.,  sun: (0xfff2de, 7.6), fill: (0xc9daf2, 0xbab0a0, 0.650), haze: 0xa2bfdf, horizon: 0x9ec4f0, zenith: 0x2c60b8, glow: (0xfff4e0, 0.10) },
];

/// The key light never drops below this altitude (radians): at the drawn
/// disk's height shadows would run past the shadow map.
const KEY_FLOOR: f32 = 0.24;

fn smoothstep(a: f32, b: f32, x: f32) -> f32 {
    let t = ((x - a) / (b - a)).clamp(0., 1.);
    t * t * (3. - 2. * t)
}

/// A compass bearing in the scene frame (car facing −Z) at `heading`.
pub fn direction(b: Bearing, heading: f64) -> Vec3 {
    // Clockwise from north, against a heading counterclockwise from east.
    let (sin, cos) = (std::f64::consts::FRAC_PI_2 - b.azimuth - heading).sin_cos();
    let flat = b.altitude.cos();
    Vec3::new((-sin * flat) as f32, b.altitude.sin() as f32, (-cos * flat) as f32)
}

/// Where the display light comes from on the map, a late morning in the
/// south-east, for a car heading there.
pub fn over_town(heading: f64) -> Vec3 {
    direction(Bearing { azimuth: 2.27, altitude: 0.72 }, heading)
}

fn lifted(d: Vec3, floor: f32) -> Vec3 {
    let flat = Vec3::new(d.x, 0., d.z).normalize_or(Vec3::NEG_Z);
    let altitude = d.y.clamp(-1., 1.).asin().max(floor);
    flat * altitude.cos() + Vec3::Y * altitude.sin()
}

impl Daylight {
    pub fn new(sky: &Sky, heading: f64) -> Daylight {
        // Colours move in invisible steps, about one a minute at dusk, so
        // the cached car body isn't drawn again on every frame.
        let step = |a: f64| (a.to_degrees() * 10.).round() as f32 / 10.;
        let altitude = step(sky.sun.altitude);
        let next = KEYS.iter().position(|k| k.altitude > altitude).unwrap_or(KEYS.len());
        let (a, b) = (&KEYS[next.saturating_sub(1)], &KEYS[next.min(KEYS.len() - 1)]);
        let t = if a.altitude == b.altitude { 0. } else { (altitude - a.altitude) / (b.altitude - a.altitude) };
        let mix = |pick: fn(&Key) -> u32| linear(pick(a)).lerp(linear(pick(b)), t);
        let scale = |pick: fn(&Key) -> f32| pick(a) + (pick(b) - pick(a)) * t;

        let phase = (sky.phase * 200.).round() as f32 / 200.;

        let sun = direction(sky.sun, heading);
        let moon = direction(sky.moon, heading);
        // The moon takes over once the sun has faded out, so the key can
        // change direction unseen. A moonless night keeps a faint skylight
        // to model the car's shape.
        let moonlit = altitude < -4.;
        let up = smoothstep(-1., 7., step(sky.moon.altitude));
        let moonlight = smoothstep(-4., -10., altitude) * (0.30 + 0.80 * up * phase);
        let (toward, color, power) = if moonlit {
            let from = if up > 0. { moon } else { Vec3::new(-0.62, 0.7, -0.35) };
            (lifted(from, 0.5), linear(0xa9c4ff), moonlight)
        } else {
            (lifted(sun, KEY_FLOOR), mix(|k| k.sun.0), scale(|k| k.sun.1))
        };
        let fill = scale(|k| k.fill.2);
        let lighting = Lighting {
            sun_position: toward * 52.,
            sun_color: color,
            sun_intensity: power,
            sky: mix(|k| k.fill.0),
            ground: mix(|k| k.fill.1),
            fill_intensity: fill,
            // The sky reflection follows the fill it is a mirror of.
            environment: 0.93,
            haze: mix(|k| k.haze),
            horizon: mix(|k| k.horizon),
            zenith: mix(|k| k.zenith),
            indoor: 0.,
            valley: 0.,
            clouds: [0.; 4],
        };
        let light = |l: &Lighting| l.sky * l.fill_intensity + l.sun_color * l.sun_intensity * 0.075;
        Daylight {
            lighting,
            sun,
            moon,
            phase,
            glow: mix(|k| k.glow.0) * scale(|k| k.glow.1),
            tint: neutralized(light(&lighting) / light(&midday())).min(Vec3::splat(1.1)),
            night: 1. - smoothstep(-7.5, 0.5, altitude),
            lamps: 1. - smoothstep(-2., 4., altitude),
            heading: heading as f32,
        }
    }
}

/// Half the saturation: a painted road keeps some of its own colour.
fn neutralized(c: Vec3) -> Vec3 {
    c.lerp(Vec3::splat(c.dot(Vec3::new(0.2126, 0.7152, 0.0722))), 0.5)
}

/// The rig the unlit palettes (road, paint) were chosen under.
pub fn midday() -> Lighting {
    let key = &KEYS[KEYS.len() - 2];
    Lighting {
        sun_color: linear(key.sun.0),
        sun_intensity: key.sun.1,
        sky: linear(key.fill.0),
        fill_intensity: key.fill.2,
        ..Lighting::live(false)
    }
}

/// The sky a fixed [`Light`] choice stands for; None follows the recording.
fn posed(light: Light) -> Option<Sky> {
    let at = |altitude: f64, azimuth: f64| Bearing { altitude: altitude.to_radians(), azimuth: azimuth.to_radians() };
    let moon = at(38., 150.);
    match light {
        Light::Display | Light::Recorded => None,
        Light::Day => Some(Sky { sun: at(30., 205.), moon: at(-30., 20.), phase: 0.2 }),
        Light::Dusk => Some(Sky { sun: at(0.8, 238.), moon, phase: 0.5 }),
        Light::Night => Some(Sky { sun: at(-24., 300.), moon, phase: 0.8 }),
    }
}

/// Eases between choices, so switching to Night makes the sun set.
#[derive(Clone, Debug, Default)]
pub struct Dial {
    choice: Option<Light>,
    from: Option<Sky>,
    shown: Option<Sky>,
    start: f64,
}

const EASE_MS: f64 = 1600.;

fn blend(a: Bearing, b: Bearing, t: f64) -> Bearing {
    Bearing {
        altitude: a.altitude + (b.altitude - a.altitude) * t,
        azimuth: a.azimuth + crate::analysis::pose::angle(b.azimuth - a.azimuth) * t,
    }
}

impl Dial {
    /// The sky to draw at `now` (ms). `recorded` is the drive's own sky,
    /// midday when it has none.
    pub fn turn(&mut self, choice: Light, recorded: Option<Sky>, now: f64) -> Option<Sky> {
        if choice == Light::Display {
            *self = Self::default();
            return None;
        }
        let target = posed(choice).or(recorded).or_else(|| posed(Light::Day)).expect("day is posed");
        if self.choice != Some(choice) {
            self.from = self.choice.and(self.shown);
            self.choice = Some(choice);
            self.start = now;
        }
        let t = ((now - self.start) / EASE_MS).clamp(0., 1.);
        let sky = match self.from.filter(|_| t < 1.) {
            Some(from) => {
                let t = t * t * (3. - 2. * t);
                Sky {
                    sun: blend(from.sun, target.sun, t),
                    moon: blend(from.moon, target.moon, t),
                    phase: from.phase + (target.phase - from.phase) * t,
                }
            }
            None => {
                self.from = None;
                target
            }
        };
        self.shown = Some(sky);
        self.shown
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI};

    fn sun(altitude: f64) -> Sky {
        Sky { sun: Bearing { altitude: altitude.to_radians(), azimuth: 4. }, moon: Bearing { altitude: 0.6, azimuth: 2. }, phase: 0.5 }
    }

    #[test]
    fn compass_bearings_land_around_the_car() {
        let at = |azimuth, heading| direction(Bearing { altitude: 0., azimuth }, heading);
        let close = |a: Vec3, b: Vec3| assert!((a - b).length() < 1e-6, "{a} {b}");
        // Driving north: north ahead, east to the right.
        close(at(0., FRAC_PI_2), Vec3::NEG_Z);
        close(at(FRAC_PI_2, FRAC_PI_2), Vec3::X);
        // Driving east: east ahead, south to the right.
        close(at(FRAC_PI_2, 0.), Vec3::NEG_Z);
        close(at(PI, 0.), Vec3::X);
        close(direction(Bearing { altitude: FRAC_PI_2, azimuth: 1. }, 2.), Vec3::Y);
    }

    #[test]
    fn dusk_darkens_steadily_without_a_jump() {
        let mut last = Daylight::new(&sun(40.), 0.);
        for i in 1..=1200 {
            let d = Daylight::new(&sun(40. - f64::from(i) * 0.05), 0.);
            let step = |a: Vec3, b: Vec3| (a - b).abs().max_element();
            assert!(step(d.lighting.haze, last.lighting.haze) < 0.01);
            assert!(step(d.tint, last.tint) < 0.02 && step(d.glow, last.glow) < 0.02);
            assert!((d.lighting.sun_intensity - last.lighting.sun_intensity).abs() < 0.09);
            assert!((d.night - last.night).abs() < 0.02 && d.night >= last.night && d.lamps >= last.lamps);
            // The key swings to the moon only while it gives no light.
            if step(d.lighting.sun_position, last.lighting.sun_position) > 1. {
                assert!(d.lighting.sun_intensity.max(last.lighting.sun_intensity) < 0.01);
            }
            last = d;
        }
        assert_eq!((last.night, last.lamps), (1., 1.));
        assert!(last.tint.max_element() < 0.3 && last.tint.min_element() > 0.02);
        let noon = Daylight::new(&sun(30.), 0.);
        assert_eq!((noon.night, noon.lamps), (0., 0.));
        assert!((noon.tint - Vec3::ONE).abs().max_element() < 0.12, "{}", noon.tint);
    }

    #[test]
    fn a_low_sun_keeps_shadows_inside_the_map() {
        let d = Daylight::new(&sun(1.), 0.3);
        assert!(d.sun.y < 0.02 && d.lighting.to_sun().y > 0.23);
        let flat = |v: Vec3| Vec3::new(v.x, 0., v.z).normalize();
        assert!((flat(d.sun) - flat(d.lighting.to_sun())).length() < 1e-5);
    }

    #[test]
    fn the_dial_opens_on_the_recording_and_eases_between_choices() {
        let mut dial = Dial::default();
        assert_eq!(dial.turn(Light::Display, Some(sun(9.)), 0.), None);
        // A drive opens in its own light, without an animation.
        assert_eq!(dial.turn(Light::Recorded, Some(sun(9.)), 10.), Some(sun(9.)));
        let first = dial.turn(Light::Night, Some(sun(9.)), 20.).unwrap();
        assert!((first.sun.altitude - sun(9.).sun.altitude).abs() < 1e-9);
        let half = dial.turn(Light::Night, Some(sun(9.)), 20. + EASE_MS / 2.).unwrap();
        assert!(half.sun.altitude < first.sun.altitude && half.sun.altitude > -0.4);
        assert_eq!(dial.turn(Light::Night, None, 20. + EASE_MS), posed(Light::Night));
        // No clock or position: daylight.
        assert_eq!(Dial::default().turn(Light::Recorded, None, 0.), posed(Light::Day));
    }
}
