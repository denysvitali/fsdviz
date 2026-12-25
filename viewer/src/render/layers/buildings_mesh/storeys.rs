//! Heights nobody mapped (docs/scenery.md § Buildings): typical for the size
//! and use of the building, times how much taller than typical the buildings
//! around it are. The same outline is a bungalow in one town and a block of
//! eight storeys in another, and only its neighbours tell: those of its own
//! kind, as small houses stay low between towers. Fitted to 120,000 buildings
//! of known height in 65 places.
use super::style::{draw, seed};
use super::{bounds, Part, BUCKET};
use crate::scenery::mvt::overture::{Height, Use};

/// Neighbours count for this far, metres (Gaussian).
const REACH: f32 = 90.;
/// Beyond them the average of the tile counts, as much as this share of one
/// neighbour next door. It starts from typical, as if so many said so.
const TOWN: f32 = 0.1;
const TYPICAL: f32 = 5.;
/// Below the first a footprint is that of a house, from the second that of a
/// block, square metres. They only hear their own kind.
const BLOCK: [f32; 2] = [150., 300.];
/// A tall one counts for so many times the middle of its kind in the tile, so
/// that a lone tower doesn't lift the houses around it.
const FREAK: f32 = 2.;
/// Smaller than the first it is a garage or a shed wherever it stands, from
/// the second a house. Square metres.
const SHED: [f32; 2] = [35., 60.];
/// A model reads heights off aerial photos too low, by how much depends on
/// the region. A tile's buildings with a storey count as well tell. Before
/// them the region's own counts, as much as so many of them, and never more
/// than the last.
const SHORT: (f32, f32) = (3., 1.8);
/// How much of a height is the building's own modelled one, in logarithms.
const OWN: f32 = 0.8;
const LIKELY: std::ops::RangeInclusive<f32> = 2.4..=80.;

fn between(area: f32, [from, to]: [f32; 2]) -> f32 {
    let t = ((area - from) / (to - from)).clamp(0., 1.);
    t * t * (3. - 2. * t)
}

/// 0 for a garage or a shed, 1 for a building people live or work in.
fn grown(area: f32, usage: Use) -> f32 {
    if usage == Use::Shed { 0. } else { between(area, SHED) }
}

/// Of one with this footprint, metres.
fn typical(area: f32, usage: Use) -> f32 {
    let of = match usage {
        Use::Apartments => 1.6,
        Use::Commercial | Use::Industrial => 0.78,
        Use::Shed | Use::House | Use::Unknown | Use::Canopy | Use::Barn => 1.,
    };
    2.2 * of * area.max(20.).powf(0.235) * (0.66 + 0.34 * grown(area, usage))
}

/// How far a tile's modelled heights fall short.
fn short(parts: &[Part], start: f32) -> f32 {
    let (weight, most) = SHORT;
    let counted = parts.iter().filter(|p| p.design.model > 0. && p.design.floors > 0 && p.min_height == 0.);
    let (sum, n) = counted.fold((weight * start.ln(), weight), |(s, n), p| (s + (p.height / p.design.model).ln(), n + 1.));
    (sum / n).exp().clamp(1., most)
}

/// How much taller than typical houses are, as a logarithm times how many say
/// so, and how many. Then the same of blocks.
type Votes = [f32; 4];

/// What `votes` say about a footprint of `area`.
fn heard(votes: &Votes, area: f32) -> [f32; 2] {
    let block = between(area, BLOCK);
    [votes[0] * (1. - block) + votes[2] * block, votes[1] * (1. - block) + votes[3] * block]
}

/// Sums over the tile in cells of [`BUCKET`] metres.
struct Field {
    from: [f32; 2],
    side: usize,
    cells: Vec<Votes>,
}

impl Field {
    fn cell(&self, p: &Part) -> usize {
        let at = |k: usize| ((((p.min[k] + p.max[k]) * 0.5 - self.from[k]) / BUCKET).max(0.) as usize).min(self.side - 1);
        at(1) * self.side + at(0)
    }

    /// Share of the ground that buildings cover in the 3 by 3 cells around.
    fn built(&self, ground: &[f32], cell: usize) -> f32 {
        let (x, y) = (cell % self.side, cell / self.side);
        let near = |v: usize| v.saturating_sub(1)..=(v + 1).min(self.side - 1);
        near(y).flat_map(|y| near(x).map(move |x| y * self.side + x)).map(|i| ground[i]).sum::<f32>() / (9. * BUCKET * BUCKET)
    }

    fn blur(&mut self) {
        let steps = (2.5 * REACH / BUCKET) as usize;
        let weights: Vec<f32> = (0..=steps).map(|i| (-0.5 * (i as f32 * BUCKET / REACH).powi(2)).exp()).collect();
        // Each pass goes along the rows and transposes.
        for _ in 0..2 {
            let mut out = vec![[0.; 4]; self.cells.len()];
            for (i, v) in self.cells.iter().enumerate().filter(|(_, v)| v[1] + v[3] > 0.) {
                let (x, y) = (i % self.side, i / self.side);
                for to in x.saturating_sub(steps)..=(x + steps).min(self.side - 1) {
                    let o = &mut out[to * self.side + y];
                    for k in 0..4 { o[k] += v[k] * weights[to.abs_diff(x)]; }
                }
            }
            self.cells = out;
        }
    }
}

/// Fills in the heights of `parts` that nobody mapped or counted. `areas`:
/// their footprints without courtyards. `region`: how far short modelled
/// heights fall there. Notes how built up it is around each, too.
pub fn guess(parts: &mut [Part], areas: &[f32], region: f32) {
    let unknown = |p: &Part| p.design.height != Height::Mapped && p.design.usage != Use::Canopy && p.min_height == 0.;
    if parts.is_empty() { return; }
    let short = short(parts, region);
    let (lo, hi) = bounds(&parts.iter().flat_map(|p| [p.min, p.max]).collect::<Vec<_>>());
    let side = (((hi[0] - lo[0]).max(hi[1] - lo[1]) / BUCKET) as usize + 1).min(256);
    let mut field = Field { from: lo, side, cells: vec![[0.; 4]; side * side] };
    let mut ground = vec![0.; side * side];
    for (p, &area) in parts.iter().zip(areas) { ground[field.cell(p)] += area; }
    // By cell: what one says, its weight and how much of a block it is.
    let mut said: Vec<(usize, f32, f32, f32)> = vec![];
    for (p, &area) in parts.iter().zip(areas) {
        let weight = grown(area, p.design.usage);
        if weight == 0. || p.min_height > 0. || p.design.usage == Use::Canopy { continue; }
        let taller = |height: f32| (height / typical(area, p.design.usage)).ln();
        let says = match p.design.height {
            Height::Mapped => taller(p.height),
            // A low reading proves nothing.
            Height::Estimated => taller(p.design.model * short).max(0.),
            Height::Missing => continue,
        };
        said.push((field.cell(p), says, weight, between(area, BLOCK)));
    }
    let middle = [false, true].map(|blocks| {
        let mut kind: Vec<f32> = said.iter().filter(|s| (s.3 > 0.5) == blocks).map(|s| s.1).collect();
        let at = kind.len() / 2;
        if kind.len() < 3 { 0. } else { *kind.select_nth_unstable_by(at, f32::total_cmp).1 }
    });
    for (i, says, weight, block) in said {
        let [house, tall] = middle.map(|m| says.min(m + FREAK.ln()));
        for (sum, v) in field.cells[i].iter_mut().zip([house * (1. - block), 1. - block, tall * block, block]) { *sum += v * weight; }
    }
    let town = field.cells.iter().fold([0.; 4], |a, c| std::array::from_fn(|k| a[k] + c[k]));
    field.blur();
    for (p, &area) in parts.iter_mut().zip(areas) {
        p.built = field.built(&ground, field.cell(p));
        if !unknown(p) { continue; }
        let ([says, n], [all, of]) = (heard(&field.cells[field.cell(p)], area), heard(&town, area));
        let around = (TOWN * all / (TYPICAL + of) + says) / (TOWN + n) * grown(area, p.design.usage);
        // No two houses in a street are quite alike.
        let own = 0.94 + 0.12 * draw(seed(p), 0);
        let guess = typical(area, p.design.usage) * around.exp() * own;
        // Its own reading tells more than all of these.
        p.height = if p.design.model > 0. { (p.design.model * short).powf(OWN) * guess.powf(1. - OWN) } else { guess }.clamp(*LIKELY.start(), *LIKELY.end());
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenery::mvt::overture::Design;

    /// A building in the middle of plot `at`, 30 m apart.
    fn part(at: [i32; 2], height: f32, design: Design) -> Part {
        let min = at.map(|v| v as f32 * 30.);
        Part { rings: 0..1, height, min_height: 0., colour: None, design, chunk: 0, built: 0., min, max: min.map(|v| v + 15.) }
    }

    const BLANK: Design = Design { usage: Use::Unknown, roof: crate::scenery::mvt::overture::Roof::Unknown, across: false, rise: 0., roof_colour: None, floors: 0, height: Height::Missing, model: 0. };
    const MAPPED: Design = Design { height: Height::Mapped, ..BLANK };

    fn modelled(model: f32) -> Design {
        Design { height: Height::Estimated, model, ..BLANK }
    }

    /// Ten by ten plots of `area`, every `nth` of them as `given`, the rest
    /// blank. Heights of those, lowest first.
    fn town(area: f32, nth: i32, given: impl Fn(i32) -> (f32, Design), extra: &[Part]) -> Vec<f32> {
        let mut parts: Vec<Part> = (0..100).map(|i| {
            let (height, design) = if i % nth == 0 { given(i) } else { (5., BLANK) };
            part([i % 10, i / 10], height, design)
        }).chain(extra.iter().cloned()).collect();
        let areas: Vec<f32> = parts.iter().map(|_| area).collect();
        guess(&mut parts, &areas, 1.25);
        let mut heights: Vec<f32> = parts.iter().take(100).filter(|p| p.design.height == Height::Missing).map(|p| p.height).collect();
        heights.sort_by(f32::total_cmp);
        heights
    }

    #[test]
    fn a_blank_block_among_tall_ones_is_tall_and_a_house_among_low_ones_is_low() {
        // The same footprint. One in seven is mapped.
        let city = town(280., 7, |_| (23., MAPPED), &[]);
        assert!(city[0] > 18. && city[84] < 27., "{city:?}");
        let suburb = town(280., 7, |_| (4.4, MAPPED), &[]);
        assert!(suburb[0] > 3.8 && suburb[84] < 5.5, "{suburb:?}");
        // Beside a lone tower nothing gets more than twice as tall as the rest.
        let suburb = town(280., 7, |_| (4.4, MAPPED), &[part([5, 5], 60., MAPPED)]);
        assert!(suburb[84] < 8.8 && suburb[42] < 5.5, "{suburb:?}");
    }

    #[test]
    fn houses_between_towers_stay_houses() {
        // Every other plot has a mapped tower. One house in five is mapped, or none.
        for (mapped, most) in [(5, 7.), (1000, 7.5)] {
            let mut parts: Vec<Part> = (0..100).map(|i| {
                let (height, design) = if i % 2 == 0 { (90., MAPPED) } else if i % mapped == 1 { (6., MAPPED) } else { (5., BLANK) };
                part([i % 10, i / 10], height, design)
            }).collect();
            let areas: Vec<f32> = (0..100).map(|i| if i % 2 == 0 { 450. } else { 110. }).collect();
            guess(&mut parts, &areas, 1.25);
            let tallest = parts.iter().filter(|p| p.design.height == Height::Missing).map(|p| p.height).fold(0., f32::max);
            assert!((5. ..most).contains(&tallest), "{tallest}");
        }
    }

    #[test]
    fn low_readings_of_the_model_prove_nothing_and_tall_ones_do() {
        let blank = town(220., 101, |_| (5., BLANK), &[]);
        assert!(blank[0] > 6.5 && blank[98] < 9., "{blank:?}");
        let low = town(220., 3, |_| (4., modelled(4.)), &[]);
        assert!(low[0] > 6.5 && low[65] < 9., "{low:?}");
        let tall = town(220., 3, |_| (14., modelled(14.)), &[]);
        assert!(tall[0] > 14. && tall[65] < 21., "{tall:?}");
        // One tall reading among many low ones is a church, not a town.
        let village = town(220., 3, |i| if i == 45 { (15., modelled(15.)) } else { (4., modelled(4.)) }, &[]);
        assert!(village[65] < 10., "{village:?}");
    }

    #[test]
    fn counted_storeys_tell_how_far_the_model_falls_short() {
        let counted = |model: f32| Part { design: Design { floors: 6, model, ..MAPPED }, ..part([0, 0], 21., MAPPED) };
        let own = |model: f32| {
            let mut parts: Vec<Part> = (0..20).map(|_| counted(model)).collect();
            parts.push(part([9, 9], 10., modelled(10.)));
            guess(&mut parts, &[300.; 21], 1.25);
            parts[20].height
        };
        assert!((own(14.) - 14.5).abs() < 0.8 && (own(20.) - 10.6).abs() < 0.8, "{} {}", own(14.), own(20.));
        // Never lower than the model, nor much more than it says.
        assert!(own(30.) >= 10. && own(5.) <= 18.01);
    }

    #[test]
    fn garages_stay_low_and_what_is_mapped_stays_as_it_is() {
        let garage = Design { usage: Use::Shed, ..BLANK };
        let mut parts: Vec<Part> = (0..9).map(|i| part([i, 0], 30., MAPPED)).collect();
        parts.push(part([4, 1], 5., garage));
        parts.push(Part { min_height: 12., ..part([5, 1], 17., BLANK) });
        let mut areas = vec![400.; 11];
        areas[9] = 30.;
        guess(&mut parts, &areas, 1.25);
        assert!((2.4..3.4).contains(&parts[9].height), "{}", parts[9].height);
        assert!(parts[10].height == 17. && parts[..9].iter().all(|p| p.height == 30.));
    }
}
