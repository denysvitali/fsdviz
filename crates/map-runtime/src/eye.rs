use crate::View;
use glam::DVec3;
use map_format::geo::{geographic, mercator, TileId};
use map_format::LEVELS;

/// Geometry reaches this far out of its tile's box, metres.
const OVERHANG: f64 = 60.;

pub type Corners = [DVec3; 8];

pub fn corners(id: TileId, [low, high]: [f32; 2]) -> Corners {
    let c = id.corners();
    std::array::from_fn(|i| {
        let (p, up) = c[i / 2];
        p + up * f64::from(if i % 2 == 0 { low } else { high })
    })
}

/// A view, and where on the map it is from.
#[derive(Clone)]
pub struct Eye {
    pub view: View,
    pub place: (f64, f64),
    height: f64,
    /// In a world of size 1.
    at: [f64; 2],
    /// The world's circumference at this latitude, metres.
    around: f64,
}

impl Eye {
    pub fn new(view: &View) -> Option<Self> {
        let (lat, lon, height) = geographic(view.eye);
        let sane = view.eye.is_finite() && view.eye.length() > 1e6 && view.forward.is_finite()
            && [lat, lon, height].iter().all(|v| v.is_finite()) && view.far.is_finite() && view.detail.is_finite();
        sane.then(|| Self {
            view: view.clone(),
            place: (lat, lon),
            height,
            at: mercator(lat, lon, 0),
            around: TileId::containing(lat, lon, 10).metres() * 1024.,
        })
    }

    pub fn metres(&self, z: u8) -> f64 {
        self.around / f64::from(1u32 << z)
    }

    pub fn distance(&self, id: TileId, range: Option<[f32; 2]>) -> f64 {
        let [flat, up] = self.apart(id, range);
        flat.hypot(up)
    }

    /// Metres to its nearest edge, 0 above it, and down to its highest point.
    fn apart(&self, id: TileId, range: Option<[f32; 2]>) -> [f64; 2] {
        let n = f64::from(1u32 << id.z);
        let outside = |v: f64| (v - 1.).max(-v).max(0.);
        let x = self.at[0] * n - f64::from(id.x);
        let x = x - n * ((x - 0.5) / n).round();
        let flat = outside(x).hypot(outside(self.at[1] * n - f64::from(id.y))) * self.metres(id.z);
        let up = range.map_or(0., |[low, high]| (f64::from(low) - self.height).max(self.height - f64::from(high)).max(0.));
        [flat, up]
    }

    /// How far full detail reaches, metres.
    pub fn sharp(&self) -> f64 {
        0.7 * self.metres(LEVELS[2]) * self.view.detail
    }

    /// Whether a tile is near enough to be drawn instead of a coarser one, and
    /// how near, from 0 to 1. `slack` of 1 is the rule. Full detail shows from
    /// the street, a unit's houses also from a bird's eye view.
    pub fn close(&self, id: TileId, range: [f32; 2], slack: f64) -> Option<f64> {
        let ([flat, up], size) = (self.apart(id, Some(range)), self.metres(id.z));
        let reach = if id.z == LEVELS[2] { self.sharp() } else { (1.5 * (size + up)).min(3. * size) * self.view.detail } * slack;
        let d = flat.hypot(up);
        (d < reach).then(|| d / reach)
    }

    pub fn sees(&self, corners: &Corners) -> bool {
        self.view.planes.iter().all(|p| corners.iter().any(|c| {
            let inside = p.truncate().dot(*c) + p.w;
            inside.is_nan() || inside > -OVERHANG
        }))
    }

    /// 0 straight ahead to 1 behind.
    pub fn aside(&self, corners: &Corners) -> f64 {
        let to = (corners.iter().sum::<DVec3>() / 8. - self.view.eye).normalize_or_zero();
        (1. - to.dot(self.view.forward)).clamp(0., 2.) / 2.
    }
}
