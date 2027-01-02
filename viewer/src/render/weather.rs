//! What clouds and snow do to the light (docs/scenery.md § Weather).
use crate::analysis::weather::Weather;
use crate::render::daylight::Daylight;
use crate::render::light::Lighting;
use glam::Vec3;

/// The grey of clouds as bright as `c`, a little blue.
pub fn grey(c: Vec3) -> Vec3 {
    c.dot(Vec3::new(0.2126, 0.7152, 0.0722)) * Vec3::new(0.94, 1., 1.07)
}

impl Weather {
    /// Clouds spread the sun's light over the whole sky: shadows go, and the
    /// eye opens up for most of what is lost.
    pub fn shade(&self, light: &mut Lighting) {
        let o = self.overcast();
        light.sun_intensity *= 1. - 0.96 * o;
        light.fill_intensity *= 1. + 0.75 * o;
        light.sky = light.sky.lerp(grey(light.sky), o);
        light.ground = light.ground.lerp(grey(light.ground), o);
        let (horizon, zenith) = (grey(light.horizon), grey(light.zenith));
        light.haze = light.haze.lerp(grey(light.haze) * 0.88, o);
        light.horizon = light.horizon.lerp(horizon * 0.84, o);
        // No deep blue overhead, but the underside of a grey sheet.
        light.zenith = light.zenith.lerp(zenith.lerp(horizon, 0.5) * 0.84, o);
        // Snow throws the light back up.
        light.ground = light.ground.lerp(grey(light.sky), 0.7 * self.cover);
    }

    pub fn shade_day(&self, day: &mut Daylight) {
        let o = self.overcast();
        self.shade(&mut day.lighting);
        day.glow *= 1. - o;
        day.tint *= 1. - 0.16 * o;
        // Wipers on, lights on.
        day.lamps = day.lamps.max(0.45 * self.rain.max(self.snow).min(0.4) / 0.4);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_grey_sky_takes_the_shadows_but_not_the_light_and_a_fair_one_nothing() {
        let clear = Lighting::live(false);
        let under = |w: Weather| { let mut l = clear; w.shade(&mut l); l };
        assert_eq!(under(Weather::default()), clear);
        let rain = under(Weather::RAIN.weather(0.));
        assert!(rain.sun_intensity < 0.05 * clear.sun_intensity && rain.fill_intensity > clear.fill_intensity);
        for c in [rain.haze, rain.horizon, rain.zenith] { assert!(c.z / c.x < 1.2 && c.max_element() < 1., "{c}"); }
        assert!(under(Weather::SNOW.weather(0.)).ground.y > rain.ground.y);
        let mut night = Lighting::live(true);
        let before = night.zenith;
        Weather::RAIN.weather(0.).shade(&mut night);
        assert!(night.zenith.max_element() < 0.25, "{before} {}", night.zenith);
    }
}
