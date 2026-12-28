//! How well the car stands on the map, in numbers (docs/viewer.md § How the
//! map lies).
use super::*;
use crate::analysis::velocity::ground_velocity;

/// Of one moment.
#[derive(Clone, Copy, Debug, Default)]
pub struct Survey {
    /// The map has streets here.
    pub covered: bool,
    pub shown: bool,
    /// It has no road here ([`track::lost`]), or ground in the way.
    pub lost: bool,
    /// Metres above the ellipsoid.
    pub level: Option<f64>,
    pub enclosed: f32,
    /// Metres right of the middle of the nearest mapped lane.
    pub aside: Option<f64>,
    /// Metres between the lines the car sees and the map's.
    pub gap: Option<f32>,
    /// How sure it is of where they belong, 0 to 1.
    pub sure: f64,
    /// How far the map was moved from where GPS has it, metres to the right and
    /// ahead of the car.
    pub moved: Option<DVec2>,
    /// Moving vehicles near the car, those of them more than a metre off
    /// anything to drive on, and those inside a wall or a hill.
    pub others: [usize; 3],
    /// Metres of ground between the usual camera behind the car and the car.
    pub buried: f64,
}

impl World {
    /// Whether it waits for something here, and couldn't show without.
    pub fn lacks(&self) -> [bool; 2] {
        [self.busy() && !self.looked.is_nan(), !self.shown && !self.ends]
    }

    pub fn survey(&self, geo_frame: &GeoFrame, astray: Vec2, log: &Log, pose: &PoseSample) -> Survey {
        let car = geo_frame.car();
        let unit = TileId::containing(car.0, car.1, UNIT);
        let matched = self.matched.as_ref();
        let mut out = Survey {
            covered: self.map.detailed(unit).unwrap_or(true),
            shown: self.shown, lost: self.hidden || matched.is_some_and(|m| m.lost), level: matched.and_then(|m| m.level), enclosed: self.enclosed(),
            ..Default::default()
        };
        let Some(field) = self.field.as_ref().filter(|_| self.shown) else { return out };
        let heading = pose.heading - geo_frame.map_rotation();
        let along = DVec2::new(heading.cos(), heading.sin());
        let right = DVec2::new(along.y, -along.x);
        let turned = |d: DVec2| DVec2::new(d.dot(right), d.dot(along));
        let by_gps = geo_frame.corrected(0., 0., 0.).moved(-f64::from(astray.x), -f64::from(astray.y)).car();
        out.moved = Some(turned(DVec2::from(local_position(by_gps, car))));
        out.gap = self.watch.gap;
        out.aside = track::aside(&self.towns.ways(car, 60.), along, beside(&log.lanes, pose.time));

        let at16 = |p: DVec2| { let (lat, lon) = geographic(car, p.x, p.y); geo::mercator(lat, lon, LAID) };
        let here = field.at({ let (e, n) = local_position(field.middle, car); Vec2::new(e as f32, n as f32) });
        let speed = log.speed.sample(pose.time).map(|v| f64::from(*v));
        for t in log.tracks.index_at(pose.time).filter(|i| pose.time - log.tracks.time(*i) < 0.5).map_or(&[][..], |i| log.tracks.items(i)) {
            let (x, y) = (f64::from(t.x), f64::from(t.y));
            // Cars, lorries and buses.
            if !matches!(t.kind, 1..=4 | 8..=13 | 15..=18) || x.hypot(y) > 35. { continue; }
            if ground_velocity(t, speed, Some(0.)).is_none_or(|v| v.0.hypot(v.1) < 3.) { continue; }
            let p = along * x - right * y;
            out.others[0] += 1;
            let around = [DVec2::ZERO, DVec2::X, DVec2::Y, DVec2::NEG_X, DVec2::NEG_Y];
            out.others[1] += usize::from(around.iter().all(|d| self.ground.paved(at16(p + *d), LAID) == Some(false)));
            // No road climbs so much on so few metres.
            let level = self.ground.beside(at16(p), LAID, here);
            out.others[2] += usize::from(level.is_some_and(|h| (h - here).abs() > 1. + 0.2 * p.length()));
        }
        out.buried = self.buried(car, along, here);
        out.sure = self.watch.estimate.map_or(0., |e| e.confidence);
        out
    }
}
