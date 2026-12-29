//! The wide end of a measured white triangle faces a payment island.
//! Match rows to the actual payment channels, independently on each side.
use super::{Axis, Canopy, Evidence, Island, Marking, Material, Paint, Passage, Site};

/// Keep the ends on the straight portion of the apron.
pub(super) const LIMIT: f64 = 28.;

pub(super) fn measure(axis: Axis, pitch: f64, channels: u32, paint: &[Paint]) -> Vec<[f64; 2]> {
    let mut tips = vec![[0.; 2]; channels as usize - 1];
    if channels < 4 { return tips; }
    let m = axis.unit.length();
    for p in paint {
        if p.kind != Marking::Hatch || p.evidence != Evidence::Detected || p.deck.is_some()
            || p.material != Material::PaintWhite || p.polygon.rings.len() != 1 { continue; }
        let Ok(mut points) = <[_; 3]>::try_from(p.polygon.rings[0].as_slice()) else { continue };
        let station = |q| axis.unit.dot(q - axis.centre) / (m * m);
        points.sort_by(|&a, &b| station(a).abs().total_cmp(&station(b).abs()));
        let [a, b, end] = points;
        let mid = (a + b) * 0.5;
        let s = station(mid);
        if !(12. ..=36.).contains(&s.abs()) || !(4. ..=16.).contains(&((station(end) - s) * s.signum()))
            || (station(a) - station(b)).abs() > 0.5 || !(0.65..=2.6).contains(&(a.distance(b) / m))
            || axis.unit.perp_dot(end - mid).abs() > 1.25 * m * m { continue; }
        let lane = f64::from(channels) / 2. - axis.unit.perp_dot(mid - axis.centre) / (m * m * pitch);
        let k = lane.round();
        if k < 1. || k >= f64::from(channels) || (lane - k).abs() > 0.25 { continue; }
        let value = &mut tips[k as usize - 1][usize::from(s > 0.)];
        if *value == 0. || *value > s.abs() { *value = s.abs(); }
    }
    // A partial or isolated hatch must not put hardware on the road.
    let raw = tips.clone();
    for pair in &mut tips {
        for (side, d) in pair.iter_mut().enumerate() {
            if *d > 0. && raw.iter().filter(|other| (other[side] - *d).abs() < 4.).count() < 3 { *d = 0.; }
        }
    }
    tips
}

impl Island {
    pub(super) fn extend(&mut self, site: &Site, path: &Passage, roof: Option<Canopy>, tips: [f64; 2]) {
        for (side, tip) in tips.into_iter().enumerate() {
            let mut lengths = self.lengths;
            let end = (tip - 0.4).min(path.lengths[side]);
            // A curved approach or rising grade can make the full
            // extension unsafe. Try a shorter one before giving up.
            for d in [end, 0.7 * end, 0.45 * end] {
                if d <= self.lengths[side] + 1. { break; }
                lengths[side] = d;
                if let Some(long) = Self::check(site, self.axis, self.width, Some(path), lengths).filter(|i| i.clear(site, roof)) {
                    *self = long;
                    break;
                }
            }
        }
    }
}
