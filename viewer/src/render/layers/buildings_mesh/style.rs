//! How a mapped building looks in the 3D map: plaster, tiles, roof and
//! storeys. Mapped values win; the rest is drawn from the position, so a
//! building keeps its look when its tile is replaced or reloaded.
use super::roof::End;
use super::Part;
use crate::scenery::mvt::overture::{Height, Roof, Use};
use crate::scenery::mvt::DEFAULT_HEIGHT;

type Colour = [u8; 3];

/// Ticino and Swiss plaster. Off-whites twice: they are the most common.
const PLASTER: [Colour; 14] = [
    [240, 235, 224], [238, 228, 206], [226, 200, 152], [223, 188, 158], [240, 235, 224], [221, 186, 174], [234, 215, 170],
    [212, 204, 190], [238, 228, 206], [203, 206, 188], [208, 209, 206], [230, 220, 202], [214, 180, 136], [226, 222, 214],
];
const OFFICE: [Colour; 6] = [[204, 204, 199], [182, 187, 191], [218, 211, 199], [170, 122, 100], [224, 222, 216], [160, 166, 170]];
const WORKS: [Colour; 6] = [[190, 196, 199], [166, 175, 181], [212, 209, 200], [168, 112, 90], [200, 204, 204], [178, 178, 170]];
/// Clay first, then brown concrete and slate.
const TILES: [Colour; 10] = [
    [150, 98, 76], [136, 87, 70], [162, 114, 90], [146, 102, 82], [126, 82, 68], [154, 106, 80],
    [112, 84, 71], [100, 80, 72], [92, 94, 100], [78, 79, 84],
];
/// Gravel, membrane and a planted roof.
const DECKS: [Colour; 5] = [[168, 163, 152], [150, 149, 145], [182, 178, 168], [134, 136, 138], [128, 138, 100]];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Top {
    Flat,
    /// Ridged wings where the plan allows them, else slopes to a flat top.
    Pitched(End),
    /// Slopes along every wall to a flat top: city blocks.
    Block,
}

#[derive(Clone, Copy, Debug)]
pub struct Style {
    pub height: f32,
    pub top: Top,
    /// Roof rise per metre of run.
    pub pitch: f32,
    pub walls: Colour,
    pub roof: Colour,
    pub usage: Use,
    seed: u32,
}

/// Independent stable draws, 0..1.
fn draw(seed: u32, k: u32) -> f32 {
    let mut h = seed ^ k.wrapping_mul(0x9e37_79b9);
    h = (h ^ (h >> 16)).wrapping_mul(0x7feb_352d);
    h = (h ^ (h >> 15)).wrapping_mul(0x846c_a68b);
    ((h ^ (h >> 16)) >> 8) as f32 / (1 << 24) as f32
}

fn pick<const N: usize>(from: &[Colour; N], at: f32) -> Colour {
    from[((at * N as f32) as usize).min(N - 1)]
}

/// `share` of `b` in `a`.
fn blend(a: Colour, b: Colour, share: f32) -> Colour {
    std::array::from_fn(|k| (f32::from(a[k]) + (f32::from(b[k]) - f32::from(a[k])) * share).round() as u8)
}

fn seed(part: &Part) -> u32 {
    // Two metres absorb the difference between the two tile sources.
    let cell = |k: usize| ((part.min[k] + part.max[k]) * 0.25).round() as i32 as u32;
    cell(0).wrapping_mul(73_856_093) ^ cell(1).wrapping_mul(19_349_663)
}

impl Style {
    /// `area` is the footprint's, square metres.
    pub fn of(part: &Part, area: f32) -> Style {
        let seed = seed(part);
        let roll = |k| draw(seed, k);
        let design = &part.design;
        let height = part.height;
        let usage = match design.usage {
            Use::Unknown if area < 260. && height < 12. => Use::House,
            Use::Unknown if height >= 8.5 && area < 1500. => Use::Apartments,
            Use::Unknown if area >= 1500. => Use::Commercial,
            u => u,
        };
        let walls = match usage {
            Use::Commercial => pick(&OFFICE, roll(1)),
            Use::Industrial => pick(&WORKS, roll(1)),
            _ => pick(&PLASTER, roll(1)),
        };
        // OSM tags are often pure colours: keep half of the hue.
        let walls = part.colour.map_or(walls, |c| blend(walls, c, 0.5));
        let top = top(part, usage, area, height, roll(2));
        let roof = match top {
            Top::Flat => pick(&DECKS, roll(3)),
            _ => pick(&TILES, roll(3)),
        };
        let roof = design.roof_colour.map_or(roof, |c| blend(roof, c, 0.6));
        Style { height, top, pitch: 0.42 + 0.2 * roll(4), walls, roof, usage, seed }
    }

    pub fn roll(&self, k: u32) -> f32 {
        draw(self.seed, 16 + k)
    }

    /// Storeys below eaves `walls` metres up. Mapped counts can include the attic.
    pub fn floors(&self, part: &Part, walls: f32) -> u8 {
        let storey = if self.usage == Use::Commercial { 3.6 } else { 2.95 };
        let fitted = (walls / storey).round().clamp(1., 60.) as u8;
        match part.design.floors {
            0 => fitted,
            n => n.min((walls / 2.45) as u8).clamp(1, 60),
        }
    }
}

/// A height nobody mapped: a garage, a house or a block by its size. A model's
/// estimate can only raise that.
pub(super) fn height(part: &Part, area: f32) -> f32 {
    let least = match part.design.height {
        Height::Mapped => return part.height,
        Height::Estimated => part.height,
        Height::Missing if part.height != DEFAULT_HEIGHT => return part.height,
        Height::Missing => 0.,
    };
    if part.min_height > 0. || part.design.floors > 0 { return part.height; }
    let roll = draw(seed(part), 0);
    least.max(match area {
        a if a < 40. => 2.9,
        a if a < 80. => 4.6 + roll,
        a if a < 260. => 6.9 + 2. * roll,
        a if a < 900. => 8.4 + 3. * roll,
        _ => 7.5 + 2. * roll,
    })
}

fn top(part: &Part, usage: Use, area: f32, height: f32, roll: f32) -> Top {
    let end = if roll * 7. % 1. < 0.62 { End::Gable } else { End::Hip };
    match part.design.roof {
        Roof::Flat => return Top::Flat,
        Roof::Gable => return Top::Pitched(End::Gable),
        Roof::Hip => return Top::Pitched(End::Hip),
        Roof::Unknown => {}
    }
    if part.min_height > 0. || !(3.6..=26.).contains(&height) {
        return Top::Flat;
    }
    let pitched = match usage {
        Use::Industrial | Use::Commercial => if area < 350. { 0.4 } else { 0. },
        Use::Apartments => if area < 700. { 0.7 } else { 0.5 },
        _ => if area < 320. { 0.9 } else { 0.7 },
    };
    if roll >= pitched {
        Top::Flat
    } else if area > 480. {
        Top::Block
    } else {
        Top::Pitched(end)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn part(height: f32, at: f32) -> Part {
        Part {
            rings: 0..1, height, min_height: 0., colour: None, design: Default::default(), chunk: 0,
            min: [at, 0.], max: [at + 10., 10.],
        }
    }

    #[test]
    fn mapped_values_win_and_only_unmapped_heights_are_guessed() {
        assert_eq!(height(&part(12.3, 0.), 100.), 12.3);
        let mut missing = part(DEFAULT_HEIGHT, 0.);
        assert_eq!(height(&missing, 100.), DEFAULT_HEIGHT);
        missing.design.height = Height::Missing;
        assert!(height(&missing, 100.) > 6.);
        assert!(height(&missing, 20.) < 3.);
        // A model saw a house as tall as a garage, and a tower.
        let (mut low, mut tower) = (part(3.4, 0.), part(24., 0.));
        (low.design.height, tower.design.height) = (Height::Estimated, Height::Estimated);
        assert_eq!((height(&low, 100.), height(&tower, 100.)), (height(&missing, 100.), 24.));
        let mut p = part(9., 0.);
        for (roof, top) in [(Roof::Flat, Top::Flat), (Roof::Gable, Top::Pitched(End::Gable)), (Roof::Hip, Top::Pitched(End::Hip))] {
            p.design.roof = roof;
            assert_eq!(Style::of(&p, 100.).top, top);
        }
        p.design.floors = 3;
        assert_eq!((Style::of(&p, 100.).floors(&p, 6.), Style::of(&p, 100.).floors(&p, 9.)), (2, 3));
    }

    #[test]
    fn a_street_mixes_colours_and_roofs_but_each_house_keeps_its_own() {
        let street: Vec<Style> = (0..60).map(|i| Style::of(&part(8., 13. * i as f32), 120.)).collect();
        let walls: std::collections::HashSet<Colour> = street.iter().map(|s| s.walls).collect();
        assert!(walls.len() > 6);
        let flat = street.iter().filter(|s| s.top == Top::Flat).count();
        assert!((1..20).contains(&flat), "{flat}");
        // The other source's outline is a few centimetres off.
        let moved = (0..60).filter(|&i| Style::of(&part(8., 13. * i as f32 + 0.05), 118.).walls != street[i].walls).count();
        assert!(moved < 8, "{moved}");
    }
}
