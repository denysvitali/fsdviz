//! A small lighting probe for Park. No map requests, camera imagery or
//! obstacle geometry. Observation colours are labels, not albedo.
use super::{Daylight, FrameUniform, Lighting, Renderer};
use crate::analysis::{celestial, route::route_index};
use crate::log::Log;
use glam::Vec3;

#[derive(Clone, Copy, PartialEq)]
pub(super) struct Probe {
    light: Lighting,
    blocked: [f32; 4],
    night: bool,
}

fn sky_light(log: &Log, time: f64, night: bool) -> Option<Lighting> {
    // Replay can already contain the next fix. Don't let it turn the
    // light before the car turns. Snap bearings to keep idle frames equal.
    let route = &log.route[..=route_index(&log.route, time)?];
    let mut sky = celestial::over(route, log.start_ms, time)?;
    let snap = |angle: f64| angle.to_degrees().round().to_radians();
    let heading = snap(celestial::heading(route, time)?);
    if night != (sky.sun.altitude < -0.05) { return None; }
    for source in [&mut sky.sun, &mut sky.moon] {
        source.azimuth = snap(source.azimuth);
        source.altitude = snap(source.altitude);
    }
    Some(Daylight::new(&sky, heading).lighting)
}

// Four quadrants around the centre of the car, right, rear, left, front.
// Take the second highest skyline angle in each of 16 sectors. Neither a
// stray high point nor a dense cluster in one direction should dim a side.
fn shelter(log: &Log, time: f64, center_z: f32) -> [f32; 4] {
    let Some(i) = log.edges.sample(time) else { return [0.; 4] };
    let points = log.edges.items(i);
    let mut sectors = [[0_f32; 2]; 16];
    for p in points.iter().step_by(points.len().div_ceil(1024).max(1)) {
        let (x, z) = (-p.y, -p.x - center_z);
        let d2 = x * x + z * z;
        if !(1.2..100.).contains(&d2) || !(0.7..8.).contains(&p.z) { continue; }
        // Start the right quadrant at −45°. Add a whole turn before
        // truncation so the negative half of atan2 wraps the same way.
        let sector = (z.atan2(x) * (8. / std::f32::consts::PI) + 18.) as usize % 16;
        let pair = &mut sectors[sector];
        let slope = ((p.z - 0.7) * 1.9 / d2.sqrt()).min(1.);
        pair[1] = pair[1].max(slope.min(pair[0]));
        pair[0] = pair[0].max(slope);
    }
    std::array::from_fn(|i| sectors[4*i..4*i+4].iter().map(|s| s[1]).sum::<f32>().round() * 0.25)
}

impl Probe {
    fn sample(log: &Log, time: f64, center_z: f32, night: bool) -> Self {
        let light = sky_light(log, time, night).unwrap_or_else(|| Lighting::live(night));
        Self { light, blocked: shelter(log, time, center_z), night }
    }

    /// Keeps the shade of `last` while no side changed by more than a step.
    /// Every other scan of a car in the next bay would dim the studio a little,
    /// and each time it starts its picture over.
    fn steady(mut self, last: Option<Self>) -> Self {
        if let Some(last) = last.filter(|last| last.blocked.iter().zip(self.blocked).all(|(a, b)| (a - b).abs() <= 0.25)) {
            self.blocked = last.blocked;
        }
        self
    }

    fn cover(self) -> f32 {
        ((self.blocked.iter().sum::<f32>() - 1.) * 0.5).clamp(0., 1.)
    }

    pub(super) fn studio(self) -> Lighting {
        let mut l = self.light;
        let cover = self.cover();
        let d = l.to_sun();
        let shaded: f32 = [d.x, d.z, -d.x, -d.z].into_iter().zip(self.blocked)
            .map(|(x, b)| x.max(0.).powi(2) * b).sum();
        l.sun_position = d.lerp(Vec3::new(-0.4, 0.85, -0.3), cover);
        l.sun_color = l.sun_color.lerp(Vec3::new(1., 0.86, 0.72), cover);
        let power = if self.night { 0.82 } else { 2.25 };
        l.sun_intensity = power * (1. - 0.75 * shaded) * (1. - cover) + 1.15 * cover;
        l.sky = l.sky.lerp(Vec3::new(0.33, 0.39, 0.46), cover);
        l.ground = l.ground * 0.18 + Vec3::splat(0.025);
        l.fill_intensity = if self.night { 0.46 } else { 0.68 };
        l
    }

    pub(super) fn backdrop(self, frame: &mut FrameUniform) {
        // Reserve the street-light uniforms for the car's directional shading.
        frame.street[0] = self.blocked;
        frame.scenery[0] = self.cover();
        frame.scenery[3] = f32::from(self.night);
    }
}

impl Renderer {
    pub(crate) fn sheltered(&self) -> bool {
        self.probe.is_some_and(|p| p.cover() >= 0.875)
    }

    pub(crate) fn light_park(&mut self, log: &Log, time: f64, garage: bool) {
        let next = self.parked.map(|_| {
            let mut probe = Probe::sample(log, time, self.camera.center_z(), self.night);
            if garage { probe.blocked = [1.; 4]; }
            probe.steady(self.probe)
        });
        self.dirty |= self.probe != next;
        self.probe = next;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::log::model::{Fix, ObsPoint};

    #[test]
    fn park_uses_only_earlier_fixes_and_respects_the_display() {
        let mut log = Log { start_ms: 1_781_524_800_000, ..Log::default() };
        let fix = Fix { time: 1., lat: 0.82, lon: 0.15, ..Fix::default() };
        log.route.extend([fix, Fix { time: 2., heading: 1.6, ..fix }]);
        assert!(sky_light(&log, 0., false).is_none());
        assert!(sky_light(&log, 1., true).is_none());
        let day = sky_light(&log, 1., false).unwrap();
        assert_eq!(sky_light(&log, 1.2, false), Some(day));
        assert_ne!(day.to_sun(), sky_light(&log, 2., false).unwrap().to_sun());
        log.start_ms = 0;
        assert!(sky_light(&log, 1., false).is_none());
        assert_ne!(Probe::sample(&log, 1., 0., true).studio(), Probe::sample(&log, 1., 0., false).studio());
    }

    #[test]
    fn a_flickering_edge_leaves_the_shade_alone() {
        let probe = |blocked| Probe { light: Lighting::live(false), blocked, night: false };
        let first = probe([0.5, 0., 0., 0.]).steady(None);
        assert_eq!(probe([0.75, 0.25, 0., 0.]).steady(Some(first)).blocked, first.blocked);
        assert_eq!(probe([1., 0., 0., 0.]).steady(Some(first)).blocked, [1., 0., 0., 0.]);
    }

    #[test]
    fn only_fresh_upper_surfaces_shade_their_side() {
        let mut log = Log::default();
        for x in -18..18 {
            for (y, z) in [(-2., 2.5), (2., 0.1), (f32::NAN, 2.)] {
                log.edges.stage(ObsPoint { x: x as f32 * 0.1, y, z, color: 0 }).unwrap();
            }
        }
        log.edges.commit(1., ());
        assert_eq!(shelter(&log, 0., 0.), [0.; 4]);
        assert_eq!(shelter(&log, 1., 0.), [1., 0., 0., 0.]);
        assert_eq!(shelter(&log, 2., 0.), [0.; 4]);
    }
}
