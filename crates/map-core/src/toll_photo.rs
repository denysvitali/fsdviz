//! Local evidence of painted boundaries on the open approach to a toll plaza.
//! Lines can fan out here. Fit a direction to each ridge independently, then
//! classify its cross sections together. Never complete a set of lanes or
//! extrapolate through a gap, a vehicle or a canopy.

mod rows;
pub use rows::{islands, paired, Channels};

use crate::{Photo, P};
use glam::DVec3;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Divider {
    /// Metres from the supplied centre, positive towards `along.perp()`.
    pub left: f64,
    /// Paint classifier score from 0.95 to 1. It says nothing about
    /// whether the lane is open.
    pub confidence: f64,
    /// Positive evidence of yellow pigment relative to the adjacent surface.
    /// Blue, white and indeterminate markings all return false.
    pub yellow: bool,
}

/// Visible longitudinal paint, including edge lines, in increasing order of
/// offset. `along` is the unit forward vector and `width` the full road width
/// in local metres. Call on the approach, away from the booths. Each sample
/// stands alone and needs evidence at the requested station. Samples extend
/// 5 m forward and back and about 5 m beyond either edge for context.
/// Invalid directions, nonpositive widths and widths over [`crate::MARGIN`]
/// yield no evidence. Missing detections leave the lane layout unknown.
pub fn dividers(photo: &Photo, centre: P, along: P, width: f64) -> Vec<Divider> {
    let Some(along) = along.try_normalize() else { return vec![] };
    if !(centre.is_finite() && width > 0. && width <= crate::MARGIN) { return vec![]; }
    classify(&candidates(photo, centre, along, width / 2.), &MODEL)
}

const STEP: f64 = 0.1;
const ROW: f64 = 0.25;
const MID: usize = 20; // 5 m each way
const FLANK: usize = 10;
const ALIGN: f64 = 0.19;

fn station(i: usize) -> f64 { (i as f64 - MID as f64) * ROW }

struct Peak {
    left: f64,
    contrast: f64,
    width: f64,
    dip: f64,
    bias: f64,
    texture: f64,
    light: f64,
    colour: f64,
    blue: f64,
    warm: f64,
    tint: f64,
}

struct Row {
    peaks: Vec<Peak>,
    light: Vec<Option<f64>>,
}

fn light(c: DVec3) -> f64 { (c.x + c.y) * 0.5 }

impl Row {
    // How much brighter a half metre to either side than a metre out.
    fn broad(&self, left: f64) -> Option<f64> {
        // The furthest fit moves 0.24 * 5 m from the centre row. The
        // extra samples on either side also cover these 1 m flanks.
        let i = (left / STEP + (self.light.len() / 2) as f64).round() as usize;
        let side = |a, b| Some(self.light[a]? - self.light[b]?);
        Some(side(i - 5, i - 10)?.min(side(i + 5, i + 10)?))
    }

    fn neighbours(&self, left: f64, contrast: f64) -> [f64; 2] {
        let mut sides = [0_f64; 2];
        let first = self.peaks.partition_point(|p| p.left < left - 2.6);
        for p in &self.peaks[first..] {
            let d = p.left - left;
            if d >= 2.6 { break; }
            if (0.6..2.6).contains(&d.abs()) {
                let v = &mut sides[usize::from(d > 0.)];
                *v = v.max((p.contrast / contrast.max(20.)).min(1.));
            }
        }
        sides
    }
}

// Look for light returning to pavement on *both* sides, without reading
// missing pixels as dark pavement. Red and green also find yellow paint.
fn peaks(photo: &Photo, centre: P, left: P, half: f64) -> Row {
    let n = (half / STEP).ceil() as i32 + 40 + FLANK as i32;
    let row: Vec<_> = (-n..=n).map(|i| {
        photo.at(centre + left * (f64::from(i) * STEP)).map(|c| DVec3::from(c.map(f64::from)))
    }).collect();
    let yellow = |c: DVec3| c.x.min(c.y) - c.z;
    let mut out = vec![];
    'peak: for i in FLANK..row.len() - FLANK {
        let [Some(a), Some(p), Some(b)] = [row[i - 1], row[i], row[i + 1]] else { continue };
        let [Some(l), Some(r)] = [row[i - 5], row[i + 5]] else { continue };
        let base = (l + r) * 0.5;
        // Blue paint can take as much out of red as it adds to green.
        // Only switch channels for a local increase in blue chroma.
        let delta = p - base;
        let blue = p.z > p.x + 6. && delta.z > light(delta) + 5.;
        let value = |c: DVec3| if blue { c.z } else { light(c) };
        let (a, v, b) = (value(a), value(p), value(b));
        if v < a || v <= b || v - value(l).max(value(r)) < 5. { continue; }
        let [Some(u), Some(w)] = [row[i - FLANK], row[i + FLANK]] else { continue };
        let mut area = 0.;
        let mut dip = 0_f64;
        for (j, c) in row[i - 4..=i + 4].iter().enumerate() {
            let Some(c) = c else { continue 'peak };
            let delta = value(*c) - value(if j < 4 { l } else if j > 4 { r } else { base });
            area += delta.max(0.);
            dip = dip.max(-delta);
        }
        let contrast = v - value(base);
        // Sub-pixel maximum of the parabola through the three samples.
        let shift = (b - a) * 0.5 / (2. * v - a - b);
        out.push(Peak {
            left: (i as f64 - f64::from(n) + shift) * STEP,
            contrast,
            width: area * STEP / contrast,
            dip,
            bias: value(l) - value(r),
            texture: ((value(u) - value(l)).abs() + (value(w) - value(r)).abs()) * 0.5,
            light: light(base),
            colour: base.max_element() - base.min_element(),
            blue: base.z - base.y,
            warm: yellow(p),
            tint: yellow(p) - yellow(base),
        });
    }
    Row { peaks: out, light: row.iter().map(|c| c.map(light)).collect() }
}

fn nearest(row: &[Peak], at: f64) -> Option<&Peak> {
    let i = row.partition_point(|p| p.left < at);
    row[i.saturating_sub(1)..(i + 1).min(row.len())].iter()
        .min_by(|a, b| (a.left - at).abs().total_cmp(&(b.left - at).abs()))
        .filter(|p| (p.left - at).abs() < ALIGN)
}

struct Candidate {
    left: f64,
    paint: [f64; INPUTS],
    yellow: [f64; 3],
}

fn candidate(rows: &[Row], seed: &Peak, resolution: f64) -> Option<Candidate> {
    let trace = |slope: f64| rows.iter().enumerate().filter_map(move |(i, row)| {
        let s = station(i);
        let prediction = seed.left + s * slope;
        let p = nearest(&row.peaks, prediction)?;
        let weight = (1. - ((p.left - prediction) / ALIGN).powi(2)) * p.contrast.min(25.);
        Some((s, p, weight))
    });
    // Vote for a slope, then refine both slope and intercept by weighted
    // least squares. Cap each row's contribution so a glint cannot win
    // alone. At 5 m adjacent slope trials are 20 cm apart.
    let slope = (-5..=5).map(|i| {
        let m = f64::from(i) * 0.04;
        (m, trace(m).map(|t| t.2).sum::<f64>())
    }).max_by(|a, b| a.1.total_cmp(&b.1))?.0;
    let hits: Vec<_> = trace(slope).collect();
    if hits.len() < 8 { return None; }
    let (mut n, mut x, mut y, mut xx, mut xy) = (0., 0., 0., 0., 0.);
    for &(s, p, w) in &hits {
        n += w;
        x += w * s;
        y += w * p.left;
        xx += w * s * s;
        xy += w * s * p.left;
    }
    let slope = (xy * n - x * y) / (xx * n - x * x);
    let left = (y - slope * x) / n;
    if slope.abs() > 0.24 || (left - seed.left).abs() > 0.12 { return None; }

    let mean = |f: fn(&Peak) -> f64| hits.iter().map(|t| f(t.1)).sum::<f64>() / hits.len() as f64;
    let contrast = mean(|p| p.contrast);
    // A glint in the gap between two dashes can vote for the same line.
    // Require a continuous 1.25 m of visible paint through this station.
    if !hits.windows(6).any(|h| h[0].0 <= 0. && h[5].0 >= 0.
        && h[5].0 - h[0].0 <= 5. * ROW
        && h.iter().all(|t| t.1.contrast >= 0.2 * contrast))
    {
        return None;
    }
    let scatter = hits.iter().map(|(s, p, _)| (left + slope * s - p.left).abs()).sum::<f64>();
    let count = hits.len() as f64;
    let close = hits.iter().filter(|t| t.0.abs() <= 1.5).count();
    let width = mean(|p| p.width);
    let light = mean(|p| p.light);
    let mut neighbours = [0., 0.];
    let mut broad = 0_f64;
    for (i, row) in rows.iter().enumerate() {
        let at = left + slope * station(i);
        let [a, b] = row.neighbours(at, contrast);
        neighbours[0] += a;
        neighbours[1] += b;
        broad = broad.max(row.broad(at).unwrap_or(0.));
    }
    let [a, b] = neighbours.map(|v| v / rows.len() as f64);
    Some(Candidate {
        left,
        paint: [
            // Bias, longitudinal support, and residual to the fitted line.
            1., count / rows.len() as f64, close as f64 / 13.,
            scatter / count / STEP,
            // Contrast and transverse shape. Width is area / peak, which
            // varies smoothly as a stripe falls between sensor pixels.
            contrast / 80., (contrast / 20.).min(1.), (seed.contrast / contrast).min(1.),
            width / 0.4, mean(|p| p.dip) / 20.,
            mean(|p| p.bias.abs() / (p.contrast + 10.)), mean(|p| p.bias).abs() / 25.,
            mean(|p| p.texture / (p.contrast + 10.)),
            // Surroundings, including repeated ribs and broad objects.
            light / 160., mean(|p| p.colour) / 30.,
            a.max(b), a.min(b), broad / 80.,
            mean(|p| p.blue) / 12., (mean(|p| p.tint) / 12.).clamp(-1., 2.),
            // Image scale and two saturation features for weak ridges.
            resolution / 0.2,
            (contrast * width / 6.4).min(1.), ((light + contrast) / 160.).min(1.),
        ],
        yellow: [1., mean(|p| p.warm) / 30., mean(|p| p.tint) / 30.],
    })
}

fn candidates(photo: &Photo, centre: P, along: P, half: f64) -> Vec<Candidate> {
    let row = |i| peaks(photo, centre + along * station(i), along.perp(), half);
    let middle = row(MID);
    if middle.peaks.is_empty() { return vec![]; }
    let rows: Vec<_> = (0..MID).map(row).chain([middle]).chain((MID + 1..=2 * MID).map(row)).collect();
    rows[MID].peaks.iter().filter(|p| p.left.abs() <= half + STEP).filter_map(|p| {
        // At a border Photo::resolution may be that of a finer sheet
        // elsewhere in the tile. Match Photo::at's first-covered rule.
        let resolution = if photo.sheets.len() > 1 {
            let at = centre + along.perp() * p.left;
            let sheet = photo.sheets.iter().find(|s| s.at(at).is_some())?;
            sheet.matrix.determinant().abs().sqrt().recip()
        } else { photo.resolution };
        candidate(&rows, p, resolution)
    }).collect()
}

const INPUTS: usize = 22;
const HIDDEN: usize = 8;
const ACCEPT: f64 = 0.95;

#[derive(Default)]
struct Model {
    units: [[f64; INPUTS]; HIDDEN],
    paint: [f64; HIDDEN + 1],
    yellow: [f64; 3],
}

// Eight tanh units feed a logistic paint classifier. A separate logistic
// classifier learns yellow on the positive samples. Both use a leading
// bias of 1. Refit with scripts/maps-train-toll.rs on these same features.
const MODEL: Model = Model {
    units: [
        [1.09858, 0.90558, -1.34637, 0.0368, -1.62778, -0.09251, 1.15904, 2.18787, 1.11631, 0.26513, 0.57051, 1.54129, 0.1196, -0.54342, 1.37182, -0.20496, 1.22866, 0.35582, 0.04788, -1.13372, -0.385, -0.59252],
        [-1.39438, -0.29767, -0.94189, 0.7442, -2.29337, 0.0267, -0.88983, 0.71742, 0.26923, -0.09707, -0.09173, 1.98599, 0.54301, 0.33619, -0.95898, -1.54808, -0.28616, -0.45648, 2.82466, -0.16659, 0.30593, 0.4956],
        [0.07352, -0.18579, -0.47861, 0.70477, 1.46288, 0.24436, 0.46919, 0.72587, 0.96382, 0.19854, 0.82949, 2.40001, -0.55337, 0.04876, -5.28484, 0.07838, 0.9541, 0.08431, -0.0793, -0.1048, -0.43522, -0.91855],
        [-0.6964, -0.0093, 0.67759, -0.71282, 0.60719, -0.74368, -1.09134, 0.35535, -1.79741, 1.93116, 0.743, 1.00675, 2.0218, 0.13513, -2.42317, 0.05163, 5.10931, -0.09673, 0.14422, 0.08281, -0.07591, -0.43809],
        [1.47005, -0.63719, -0.20491, -0.12902, -0.95507, 0.32151, 1.86731, -0.46477, -2.88482, -1.10953, -2.92368, -3.07316, -0.35193, -0.62639, 0.21887, -0.50359, 2.22837, -0.16253, -0.0753, -1.03803, 1.84979, 0.66385],
        [-0.46449, 1.76717, 1.95629, -0.3833, -1.61159, -0.11686, 0.07958, -0.07306, 1.84837, -0.23913, 0.50862, 0.07856, -2.41611, -0.37077, -2.31612, -0.32339, -3.32646, 0.16139, 0.0935, 0.18025, 1.19922, 0.72492],
        [1.01804, 0.00332, 1.03768, -1.45628, -0.42058, -0.85848, 0.69152, 0.05734, -0.34921, -0.29446, -1.00029, -0.3482, -0.99903, -1.30288, 1.21326, 0.78349, 3.00196, 0.64406, 2.32645, 0.231, -0.81204, -0.47516],
        [0.24799, -1.25073, 0.05927, -0.29378, -0.80716, 1.20757, 0.34184, -1.50038, -1.1613, -0.02195, -1.01253, 0.09622, -1.59138, -0.42685, -0.33857, -0.40947, -0.357, 0.52201, -2.64819, -0.06124, 2.48368, 0.94538],
    ],
    paint: [-0.84619, -4.22364, 4.67184, -4.0808, 4.35409, 4.5807, 5.92548, -2.62349, 3.82679],
    yellow: [-4.71369, 3.78421, 16.86781],
};

fn dot<const N: usize>(x: &[f64; N], w: &[f64; N]) -> f64 {
    x.iter().zip(w).map(|(v, w)| v * w).sum()
}

fn score<const N: usize>(x: &[f64; N], w: &[f64; N]) -> f64 {
    1. / (1. + (-dot(x, w)).exp())
}

impl Model {
    fn hidden(&self, c: &Candidate) -> [f64; HIDDEN + 1] {
        let mut h = [1.; HIDDEN + 1]; // bias first
        for (z, w) in h[1..].iter_mut().zip(&self.units) { *z = dot(&c.paint, w).tanh(); }
        h
    }
}

fn classify(candidates: &[Candidate], model: &Model) -> Vec<Divider> {
    let mut found: Vec<_> = candidates.iter().filter_map(|c| {
        let confidence = score(&model.hidden(c), &model.paint);
        (confidence >= ACCEPT).then(|| Divider {
            left: c.left, confidence, yellow: score(&c.yellow, &model.yellow) > 0.5,
        })
    }).collect();
    found.sort_by(|a, b| b.confidence.total_cmp(&a.confidence));
    let mut out: Vec<Divider> = vec![];
    for d in found {
        if out.iter().all(|a| (a.left - d.left).abs() > 0.5) { out.push(d); }
    }
    out.sort_by(|a, b| a.left.total_cmp(&b.left));
    out
}

#[cfg(test)]
#[path = "../../../scripts/maps-train-toll.rs"]
mod training;

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DMat2;

    // Around the motorway of fixture::town in central Zurich. These photos
    // integrate a drawing at 5x resolution, independently of the trainer.
    const CENTRE: P = P::new(65., 441.);
    const ASPHALT: [u8; 3] = [124, 122, 119];
    const WHITE: [u8; 3] = [232, 234, 228];
    const YELLOW: [u8; 3] = [238, 194, 54];

    fn raster(step: f64, along: P, pixel: impl Fn(f64, f64) -> [u8; 3]) -> Photo {
        let n = (24. / step).ceil() as usize;
        let matrix = DMat2::from_diagonal(P::new(1., -1.) / step);
        let origin = P::splat(n as f64 * 0.5) - matrix * CENTRE;
        let mut pixels = Vec::with_capacity(n * n);
        for i in 0..n * n {
            let corner = P::new((i % n) as f64, (i / n) as f64) - n as f64 * 0.5;
            let mut sum = [0_u32; 3];
            for k in 0..25 {
                let q = corner + (P::new(f64::from(k % 5), f64::from(k / 5)) + 0.5) / 5.;
                let p = P::new(q.x, -q.y) * step;
                let rgb = pixel(along.dot(p), along.perp().dot(p));
                for j in 0..3 { sum[j] += u32::from(rgb[j]); }
            }
            pixels.push(sum.map(|v| (v / 25) as u8));
        }
        Photo::new(n, &pixels, origin, matrix, step, 0)
    }

    #[test]
    fn fanning_lanes_and_edges_in_both_directions() {
        let along = P::from_angle(0.61);
        for res in [0.1, 0.2, 0.3] {
            let photo = raster(res, along, |s, l| {
                for (offset, slope, colour) in [
                    (-6., 0.16, WHITE), (-1.95, 0.06, YELLOW), (2.22, -0.05, [169, 167, 162]), (6., -0.13, WHITE),
                    (9.5, 0., WHITE), // outside the supplied width
                ] {
                    if (l - offset - slope * s).abs() < 0.115 { return colour; }
                }
                ASPHALT
            });
            for sign in [-1., 1.] {
                let ds = dividers(&photo, CENTRE, along * sign, 12.);
                assert_eq!(ds.len(), 4, "{res} {sign} {ds:?}");
                assert!(ds.windows(2).all(|w| w[0].left < w[1].left));
                for (offset, yellow) in [(-6., false), (-1.95, true), (2.22, false), (6., false)] {
                    assert!(ds.iter().any(|d| (d.left - sign * offset).abs() < 0.15
                        && d.yellow == yellow && (ACCEPT..=1.).contains(&d.confidence)), "{res} {ds:?}");
                }
            }
        }
    }

    #[test]
    fn see_blue_paint_between_blue_chevrons_and_a_queued_car() {
        let along = P::from_angle(0.72);
        for res in [0.1, 0.2, 0.3] {
            let photo = raster(res, along, |s, l| {
                let blue = [55, 160, 215];
                let x = l - 0.12 + 0.033 * s;
                let q = s + 1.2 * (x.abs() - 2.5).abs();
                if (x - 2.5).abs() < 0.95 && s.abs() < 2.1 {
                    if (s.abs() - 1.).abs() < 0.3 { [64; 3] } else { blue }
                } else if (q - (q / 5.).round() * 5.).abs() < 0.33 && (x.abs() - 2.5).abs() < 1.5 {
                    blue
                } else if x.abs() < 0.13 {
                    [150, 177, 191] // darker than the road in red + green
                } else {
                    [169, 166, 157]
                }
            });
            let ds = dividers(&photo, CENTRE, along, 10.);
            assert_eq!(ds.len(), 1, "{res} {ds:?}");
            assert!((ds[0].left - 0.12).abs() < 0.1 && !ds[0].yellow);
        }
    }

    #[test]
    fn see_the_dash_but_never_bridge_a_gap() {
        let along = P::from_angle(0.22);
        for res in [0.1, 0.2, 0.3] {
            let photo = raster(res, along, |s, l| {
                if s.abs() > 1. && s.abs() < 4.5 && (l - 0.47).abs() < 0.11 { WHITE } else { ASPHALT }
            });
            assert!(dividers(&photo, CENTRE, along, 10.).is_empty());
            let ds = dividers(&photo, CENTRE - along * 2.7, along, 10.);
            assert_eq!(ds.len(), 1, "{res} {ds:?}");
            assert!((ds[0].left - 0.47).abs() < 0.15 && !ds[0].yellow);

            // A specular fleck between two aligned dashes votes for
            // the same direction and can be as bright as the paint.
            let glint = raster(res, along, |s, l| {
                if (s.abs() < 0.2 || s.abs() > 1.4) && (l - 0.47).abs() < 0.11 { WHITE }
                else { ASPHALT }
            });
            assert!(dividers(&glint, CENTRE, along, 10.).is_empty());
        }
    }

    #[test]
    fn use_the_resolution_of_the_covering_sheet() {
        let along = P::from_angle(0.65);
        let coarse = raster(0.3, along, |_, l| if l.abs() < 0.12 { WHITE } else { ASPHALT });
        let expected = dividers(&coarse, CENTRE, along, 6.);
        assert_eq!(expected.len(), 1);
        let mut mixed = raster(0.1, along, |_, _| [0; 3]);
        mixed.sheets.extend(coarse.sheets);
        let found = dividers(&mixed, CENTRE, along, 6.);
        assert_eq!(found.len(), 1);
        assert!((found[0].confidence - expected[0].confidence).abs() < 1e-12);
        // A covered area of the first sheet takes precedence, even if
        // a bright marking is visible in a different flight underneath.
        mixed.sheets[0] = raster(0.1, along, |_, _| ASPHALT).sheets.remove(0);
        assert!(dividers(&mixed, CENTRE, along, 6.).is_empty());
    }

    #[test]
    fn no_paint_through_occlusions_or_missing_image() {
        let along = P::from_angle(-0.37);
        for cover in [[0; 3], [212, 213, 216], [42, 53, 72]] {
            let photo = raster(0.2, along, |s, l| {
                if s.abs() < 1.8 && l.abs() < 1.2 { cover }
                else if l.abs() < 0.12 { WHITE }
                else { ASPHALT }
            });
            assert!(dividers(&photo, CENTRE, along, 8.).is_empty());
        }
    }

    #[test]
    fn reject_clutter() {
        let along = P::from_angle(0.42);
        let check = |what, pixel: fn(f64, f64) -> [u8; 3]| {
            for res in [0.1, 0.2, 0.3] {
                let ds = dividers(&raster(res, along, pixel), CENTRE, along, 12.);
                assert!(ds.is_empty(), "{what} {res} {ds:?}");
            }
        };
        check("blank", |_, _| ASPHALT);
        check("kerb", |_, l| if l < -0.13 { ASPHALT } else if l < 0.13 { WHITE } else { [167; 3] });
        check("roof ribs", |_, l| if l.rem_euclid(1.55) < 0.25 { WHITE } else { [143, 154, 169] });
        check("sun in a shadow", |_, l| if l.abs() < 0.15 { ASPHALT } else { [50, 53, 67] });
        check("cars", |s, l| {
            if (l.abs() - 2.).abs() < 0.92 && s.abs() < 2.3 {
                if (s.abs() - 1.).abs() < 0.38 { [56; 3] } else { WHITE }
            } else { ASPHALT }
        });
        check("chevrons", |s, l| if (s + l.abs()).rem_euclid(3.) < 0.28 { YELLOW } else { ASPHALT });
    }

    #[test]
    fn wide_bank_does_not_fill_in_missing_boundaries() {
        // Twenty-two lanes on one centreline. One stripe is missing, one
        // hidden at this station and the outermost two sit on the edges.
        let (cols, rows) = (80, 620);
        let mut pixels = vec![];
        for i in 0..rows * cols {
            let s = ((i % cols) as f64 + 0.5 - cols as f64 / 2.) * 0.2;
            let l = (rows as f64 / 2. - (i / cols) as f64 - 0.5) * 0.2;
            let line = (l / 5.).round() * 5.;
            let d = (l - line - 0.002 * line * s).abs();
            let coverage = ((0.21 - d) / 0.2).clamp(0., 1.);
            let colour = if line == 15. && s.abs() < 2. && d < 0.98 { WHITE }
                else if line == -25. { ASPHALT }
                else { [(120. + 110. * coverage) as u8; 3] };
            pixels.push(colour);
        }
        let matrix = DMat2::from_diagonal(P::new(5., -5.));
        let origin = P::new(cols as f64, rows as f64) * 0.5 - matrix * CENTRE;
        let photo = Photo::new(cols, &pixels, origin, matrix, 0.2, 0);
        let found = dividers(&photo, CENTRE, P::X, 110.);
        let offsets = (-11..=11).filter(|i| !matches!(i, -5 | 3)).map(|i| 5. * f64::from(i));
        assert_eq!(found.len(), 21, "{found:?}");
        for (d, l) in found.iter().zip(offsets) {
            assert!((d.left - l).abs() < 0.12 && !d.yellow, "{d:?} {l}");
        }
    }

    #[test]
    fn invalid_inputs_abstain() {
        let photo = raster(0.2, P::X, |_, l| if l.abs() < 0.12 { WHITE } else { ASPHALT });
        assert_eq!(dividers(&photo, CENTRE, P::X, 3.).len(), 1);
        for w in [f64::NAN, f64::INFINITY, f64::MAX, 0., -1.] {
            assert!(dividers(&photo, CENTRE, P::X, w).is_empty());
        }
        assert!(dividers(&photo, CENTRE, P::ZERO, 3.).is_empty());
        assert!(dividers(&photo, P::NAN, P::X, 3.).is_empty());
    }
}
