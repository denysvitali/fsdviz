//! The wide end of a measured triangle or the first of several white Vs
//! faces a payment island. Match each approach to its own row of gates.
use super::{Axis, Canopy, Evidence, Island, Marking, Material, Paint, Passage, Site};
use map_core::P;

/// Keep the ends on the straight portion of the apron.
pub(super) const LIMIT: f64 = 28.;

/// Locate the point of an open V. Clipped hatching, lettering and
/// transverse bars must not lengthen a physical island.
fn chevron(axis: Axis, mut vertices: [P; 6]) -> Option<P> {
    let m = axis.unit.length();
    let y = |p| axis.unit.perp_dot(p - axis.centre) / (m * m);
    vertices.sort_by(|&a, &b| y(a).total_cmp(&y(b)));
    let mut mid = [P::ZERO; 3];
    for (end, pair) in mid.iter_mut().zip(vertices.chunks_exact(2)) {
        if (y(pair[0]) - y(pair[1])).abs() > 0.12 || !(0.35..=0.9).contains(&(pair[0].distance(pair[1]) / m)) { return None; }
        *end = (pair[0] + pair[1]) / 2.;
    }
    let [a, tip, b] = mid;
    let rise = |p| axis.unit.dot(p - tip) / (m * m);
    ((0.9..=2.7).contains(&(y(b) - y(a))) && ((y(a) + y(b)) / 2. - y(tip)).abs() < 0.15
        && (rise(a) - rise(b)).abs() < 0.2 && (0.32..=1.35).contains(&rise(a).abs())).then_some(tip)
}

pub(super) fn measure(axis: Axis, pitch: f64, channels: u32, paint: &[Paint]) -> Vec<[f64; 2]> {
    let mut tips = vec![[0.; 2]; channels as usize + 1];
    if channels < 4 { return tips; }
    let m = axis.unit.length();
    let mut rows = vec![[vec![], vec![]]; tips.len()];
    let station = |q| axis.unit.dot(q - axis.centre) / (m * m);
    let divider = |q| {
        let lane = f64::from(channels) / 2. - axis.unit.perp_dot(q - axis.centre) / (m * m * pitch);
        let k = lane.round();
        (k >= 0. && k <= f64::from(channels) && (lane - k).abs() <= 0.25).then_some(k as usize)
    };
    for p in paint {
        if p.kind != Marking::Hatch || p.evidence != Evidence::Detected || p.deck.is_some()
            || p.material != Material::PaintWhite || p.rgb != 0 || p.polygon.rings.len() != 1 { continue; }
        if let Ok(v) = <[_; 6]>::try_from(p.polygon.rings[0].as_slice()) {
            let Some(tip) = chevron(axis, v) else { continue };
            let Some(k) = divider(tip) else { continue };
            let s = station(tip);
            if (14. ..=48.).contains(&s.abs()) { rows[k][usize::from(s > 0.)].push(s.abs()); }
            continue;
        }
        let Ok(mut points) = <[_; 3]>::try_from(p.polygon.rings[0].as_slice()) else { continue };
        points.sort_by(|&a, &b| station(a).abs().total_cmp(&station(b).abs()));
        let [a, b, end] = points;
        let mid = (a + b) * 0.5;
        let s = station(mid);
        if !(12. ..=36.).contains(&s.abs()) || !(4. ..=16.).contains(&((station(end) - s) * s.signum()))
            || (station(a) - station(b)).abs() > 0.5 || !(0.65..=2.6).contains(&(a.distance(b) / m))
            || axis.unit.perp_dot(end - mid).abs() > 1.25 * m * m { continue; }
        let Some(k) = divider(mid) else { continue };
        let value = &mut tips[k][usize::from(s > 0.)];
        if *value == 0. || *value > s.abs() { *value = s.abs(); }
    }
    for (tips, pair) in tips.iter_mut().zip(rows) {
        for (tip, mut row) in tips.iter_mut().zip(pair) {
            row.sort_by(f64::total_cmp);
            let spaced = |s: &&[f64]| s.windows(2).all(|w| (1.7..=3.4).contains(&(w[1] - w[0])));
            if let Some(group) = row.windows(3).find(spaced) {
                let end = group[0] - 2.;
                if *tip == 0. || *tip > end { *tip = end; }
            }
        }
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
