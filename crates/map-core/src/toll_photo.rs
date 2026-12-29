//! Local evidence of painted boundaries on the open approach to a toll plaza.
//! Lines can fan out here. Fit a direction to each ridge independently, then
//! classify its cross sections together. Never complete a set of lanes or
//! extrapolate through a gap, a vehicle or a canopy.

mod curbs;
mod rows;
mod shared;
pub use curbs::median;
pub use shared::shared;
pub use rows::{islands, paired, single_approaches, Channels, Pair};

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
    shadow: f64,
    margin: f64,
    red_blue: f64,
    pigment: f64,
    far_bias: f64,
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
        let blue = p.z > p.x + 4. && delta.z > light(delta) + 3.5;
        let value = |c: DVec3| if blue { c.z } else { light(c) };
        let (a, v, b) = (value(a), value(p), value(b));
        if v < a || v <= b || v - value(l).max(value(r)) < 2.5 || v - value(base) < 4. { continue; }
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
            // A narrow shadow beside a kerb or median gives a
            // different profile to a light stripe on flat asphalt.
            margin: (1..FLANK).map(|k| {
                let a = value(u) - value(row[i - k].unwrap_or(u));
                let b = value(w) - value(row[i + k].unwrap_or(w));
                a.max(b)
            }).fold(0., f64::max),
            red_blue: delta.x - delta.z,
            shadow: (value(u) - value(l)).max(value(w) - value(r)),
            pigment: delta.max_element() - delta.min_element(),
            far_bias: value(u) - value(w),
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
    yellow: [f64; 5],
}

fn candidate(rows: &[Row], seed: &Peak, resolution: f64) -> Option<Candidate> {
    let trace = |origin: f64, slope: f64| rows.iter().enumerate().filter_map(move |(i, row)| {
        let s = station(i);
        let prediction = origin + s * slope;
        let p = nearest(&row.peaks, prediction)?;
        let weight = (1. - ((p.left - prediction) / ALIGN).powi(2)) * p.contrast.min(25.);
        Some((s, p, weight))
    });
    // Vote for a slope, then refine both slope and intercept by weighted
    // least squares. Cap each row's contribution so a glint cannot win
    // alone. At 5 m adjacent slope trials are 10 cm apart.
    let slope = (-10..=10).map(|i| {
        let m = f64::from(i) * 0.02;
        (m, trace(seed.left, m).map(|t| t.2).sum::<f64>())
    }).max_by(|a, b| a.1.total_cmp(&b.1))?.0;
    // A blurred stripe can put the centre peak on the wrong pixel.
    // Re-centre the search on the first pass before the final fit.
    let (sum, weight) = trace(seed.left, slope).fold((0., 0.), |(sum, n), (s, p, w)| {
        (sum + (p.left - s * slope) * w, n + w)
    });
    if weight <= 0. { return None; }
    let hits: Vec<_> = trace(sum / weight, slope).collect();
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
    // Require six strong samples through this station, allowing at most
    // one missing row of paint over the 1.5 m run.
    if !hits.windows(6).any(|h| h[0].0 <= 0. && h[5].0 >= 0.
        && h[5].0 - h[0].0 <= 6. * ROW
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
    let stdev = (hits.iter().map(|t| (t.1.contrast - contrast).powi(2)).sum::<f64>() / count).sqrt();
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
            // Across the row of peaks, test consistency of contrast,
            // shadows, pigment and the change from inner to outer flanks.
            stdev / (contrast + 5.),
            mean(|p| p.shadow) / 15.,
            mean(|p| p.margin) / 15.,
            mean(|p| p.red_blue).abs() / 20.,
            mean(|p| p.red_blue) / (contrast + 5.),
            mean(|p| p.far_bias).abs() / 15.,
            (mean(|p| p.pigment) / 15.).min(3.),
            mean(|p| (p.bias - p.far_bias).abs()) / 15.,
        ],
        // Contrast ratios keep faded yellow distinct from a warm cast
        // on the whole road in the aerial mosaic.
        yellow: [
            1., mean(|p| p.warm) / 30., mean(|p| p.tint) / 30.,
            mean(|p| p.red_blue) / (contrast + 5.), mean(|p| p.tint) / (contrast + 5.),
        ],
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

const INPUTS: usize = 30;
const HIDDEN: usize = 8;
const ACCEPT: f64 = 0.95;

#[derive(Default)]
struct Model {
    units: [[f64; INPUTS]; HIDDEN],
    paint: [f64; HIDDEN + 1],
    yellow: [f64; 5],
}

// Eight tanh units feed a logistic paint classifier. A separate logistic
// classifier learns yellow on the positive samples. Both use a leading
// bias of 1. Refit with scripts/maps-train-toll.rs on these same features.
const MODEL: Model = Model {
    units: [
        [1.70056, 0.74513, 1.04685, -0.75746, 1.949, 1.69928, -0.34077, -1.19761, 0.35635, 0.02162, -0.92217, 0.11555, -0.45557, -0.16547, 1.63304, -1.35073, -0.61198, 0.19164, 0.89574, -0.15627, 0.50398, -0.87681, 0.35832, 0.05806, -0.56247, -1.88111, -4.16427, 0.21841, -1.36572, 0.59717],
        [-0.40132, 0.39782, -0.17858, -1.03603, 0.71735, 0.06303, 0.59636, -0.48308, -0.85017, -1.40275, -1.7961, -0.95886, -0.94869, 1.09447, -0.86377, 1.22429, 0.13813, -0.77693, -0.65479, -0.07723, -0.46177, -0.63238, -0.45073, 0.17757, 0.11486, 0.15041, 0.74156, 0.67242, 0.43, 0.84128],
        [0.5961, 0.69076, 1.07184, 0.27867, 1.64043, -0.30983, 0.14296, -0.24894, 0.60948, 1.17637, 0.61166, -0.09654, 0.01648, 0.24627, -0.71701, 2.58769, -3.84024, 0.17256, 0.44586, -0.01903, -1.12066, -1.74121, -4.22876, -1.53237, 1.30173, -1.09528, -0.42159, 0.0096, 0.33018, 0.54278],
        [-0.1626, -0.10222, -0.57326, -0.49469, 1.72162, -1.12108, -0.55105, -0.74463, -1.84107, -1.60159, -1.15053, 0.25205, 1.05617, -0.88335, -0.56768, -1.25135, -0.25966, 0.08624, -0.46238, 0.71362, -0.38687, 0.68774, -2.30489, 1.10347, 0.56591, 0.01433, -3.02956, 0.16431, 0.82964, 0.20858],
        [-1.02642, 0.11443, -0.32756, -0.84124, -0.55983, 0.40386, 0.16106, -1.20062, 0.24787, -0.00811, -0.06153, 1.29745, -0.09675, 0.45676, -1.24027, 0.56505, 2.4616, 0.20531, 0.01666, 0.34166, 2.17957, 0.80742, 1.09228, 0.4976, -1.55158, 0.4999, -4.62787, 0.94975, -3.66554, 0.03568],
        [-0.43187, 0.83158, 1.6202, 0.44062, -1.17274, 0.77205, 0.30661, 0.00107, 2.56867, -0.1114, 0.40544, 0.56374, -2.07094, -0.2633, -3.5786, 0.56344, -3.68303, 0.01535, -0.44426, -0.07584, 1.78247, 0.27139, -2.669, 0.44126, -0.24472, -0.13524, 0.74006, 0.00117, -0.06883, -0.08548],
        [1.20958, 0.9811, 1.21055, -0.27734, 0.41071, -0.16878, 0.64307, 0.01268, 0.56657, 1.16823, -0.9493, -0.16669, -0.71517, -0.30954, 1.18382, 1.36402, -1.06404, -0.07964, 0.86885, -0.84607, -0.47695, 0.85014, -2.19738, -1.09996, -2.53482, -0.10927, -0.76407, -1.48867, -0.11591, 0.28523],
        [1.06344, -0.11793, -0.03878, -0.29606, -0.4818, -0.23268, 1.12583, 1.09758, 0.72579, 1.13545, 0.42386, 1.27186, -0.85215, 0.0071, -5.49853, -0.70829, 1.17821, 0.09278, -0.28893, -0.09292, -0.71472, -1.22496, -0.89702, -1.37132, 1.42805, -0.12969, 0.16876, -0.33956, 0.35487, -0.05346],
    ],
    paint: [-0.30514, -4.33566, 1.87088, -4.60948, 2.79892, 4.43695, 6.78895, 3.86868, -3.0692],
    yellow: [-5.42053, 2.71687, 5.17521, 8.96481, 7.7859],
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
    fn faded_yellow_and_white_share_the_same_pavement() {
        let along = P::from_angle(0.61);
        for res in [0.1, 0.2, 0.3] {
            let photo = raster(res, along, |s, l| {
                let x = l - s * 0.1;
                if (x + 2.4).abs() < 0.12 { [175, 166, 159] }
                else if (x - 2.4).abs() < 0.12 { [172, 169, 168] }
                else { [155, 152, 151] }
            });
            for sign in [-1., 1.] {
                let ds = dividers(&photo, CENTRE, along * sign, 8.);
                assert_eq!(ds.len(), 2, "{res} {ds:?}");
                for d in ds {
                    assert!((d.left.abs() - 2.4).abs() < 0.10, "{d:?}");
                    assert_eq!(d.yellow, d.left * sign < 0., "{res} {d:?}");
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
