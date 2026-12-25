//! How a mapped building looks in the 3D map: plaster, tiles, roof and
//! storeys. Mapped values win; the rest is drawn from the position, so a
//! building keeps its look when its tile is replaced or reloaded.
use super::region::{Colour, Palette};
use super::roof::End;
use super::Part;
use crate::scenery::mvt::overture::{Roof, Use};

const OFFICE: &[Colour] = &[
    [206, 205, 200], [186, 189, 191], [216, 211, 202], [158, 160, 160], [224, 222, 217], [174, 170, 162], [148, 151, 154], [196, 188, 174],
];
const WORKS: &[Colour] = &[
    [190, 196, 199], [170, 177, 181], [210, 208, 201], [200, 203, 203], [178, 178, 172], [150, 158, 164], [196, 190, 178], [132, 138, 142],
];
/// Share of the ground that buildings cover in a village or a suburb at most.
const LOOSE: f32 = 0.2;
/// Weathered boards, some over a plastered ground floor.
const TIMBER: &[Colour] = &[[122, 98, 76], [104, 84, 68], [138, 112, 86], [150, 138, 122], [196, 186, 168]];
/// Gravel, membrane and a planted roof.
const DECKS: &[Colour] = &[[168, 163, 152], [150, 149, 145], [182, 178, 168], [134, 136, 138], [128, 138, 100]];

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
    /// Whether homes there have any.
    pub shutters: bool,
    seed: u32,
}

/// Independent stable draws, 0..1.
pub(super) fn draw(seed: u32, k: u32) -> f32 {
    let mut h = seed ^ k.wrapping_mul(0x9e37_79b9);
    h = (h ^ (h >> 16)).wrapping_mul(0x7feb_352d);
    h = (h ^ (h >> 15)).wrapping_mul(0x846c_a68b);
    ((h ^ (h >> 16)) >> 8) as f32 / (1 << 24) as f32
}

fn pick(from: &[Colour], at: f32) -> Colour {
    from[((at * from.len() as f32) as usize).min(from.len() - 1)]
}

/// `share` of `b` in `a`.
fn blend(a: Colour, b: Colour, share: f32) -> Colour {
    std::array::from_fn(|k| (f32::from(a[k]) + (f32::from(b[k]) - f32::from(a[k])) * share).round() as u8)
}

pub(super) fn seed(part: &Part) -> u32 {
    // Two metres absorb the difference between the two tile sources.
    let cell = |k: usize| ((part.min[k] + part.max[k]) * 0.25).round() as i32 as u32;
    cell(0).wrapping_mul(73_856_093) ^ cell(1).wrapping_mul(19_349_663)
}

impl Style {
    /// `area` is the footprint's, square metres.
    pub fn of(part: &Part, area: f32, palette: &Palette) -> Style {
        let seed = seed(part);
        let roll = |k| draw(seed, k);
        let design = &part.design;
        let height = part.height;
        let usage = match design.usage {
            Use::Unknown if area < 260. && height < 12. => Use::House,
            // In the open a farm or two homes under one roof, not flats.
            Use::Unknown if area < 600. && height < 11. && part.built < LOOSE => Use::House,
            Use::Unknown if height >= 8.5 && area < 1500. => Use::Apartments,
            Use::Unknown if area >= 1500. || (area >= 600. && height < 8.5) => Use::Commercial,
            // Works of several storeys are offices and workshops.
            Use::Industrial if height > 9.5 && (design.floors > 2 || roll(6) < 0.8) => Use::Commercial,
            // A village shop, a town hall or a school looks like the houses
            // around it. Only big ones look like offices.
            Use::Commercial if area < 700. && height < 20. => Use::Unknown,
            u => u,
        };
        let walls = match usage {
            Use::Commercial if height > 16. || roll(5) < 0.4 => pick(OFFICE, roll(1)),
            Use::Industrial => pick(WORKS, roll(1)),
            Use::Barn => pick(TIMBER, roll(1)),
            _ => pick(palette.walls, roll(1)),
        };
        // OSM tags are often pure colours: keep half of the hue.
        let walls = part.colour.map_or(walls, |c| blend(walls, c, 0.5));
        let top = top(part, usage, area, height, roll(2), palette.hips);
        let roof = match top {
            Top::Flat => pick(DECKS, roll(3)),
            _ => pick(palette.roofs, roll(3)),
        };
        let roof = design.roof_colour.map_or(roof, |c| blend(roof, c, 0.6));
        Style { height, top, pitch: palette.pitch[0] + (palette.pitch[1] - palette.pitch[0]) * roll(4), walls, roof, usage, shutters: palette.shutters, seed }
    }

    pub fn roll(&self, k: u32) -> f32 {
        draw(self.seed, 16 + k)
    }

    /// Storeys below eaves `walls` metres up. Mapped counts can include the attic.
    pub fn floors(&self, part: &Part, walls: f32) -> u8 {
        let storey = if self.usage == Use::Commercial { 3.6 } else { 2.95 };
        // Below a flat roof there are a parapet and the slab.
        let top = if self.top == Top::Flat && self.usage != Use::Commercial { 0.9 } else { 0. };
        let fitted = ((walls - top) / storey).round().clamp(1., 60.) as u8;
        match part.design.floors {
            0 => fitted,
            n => n.min((walls / 2.45) as u8).clamp(1, 60),
        }
    }
}

fn top(part: &Part, usage: Use, area: f32, height: f32, roll: f32, hips: f32) -> Top {
    let end = if roll * 7. % 1. < hips { End::Hip } else { End::Gable };
    match part.design.roof {
        Roof::Flat => return Top::Flat,
        Roof::Gable => return Top::Pitched(End::Gable),
        Roof::Hip => return Top::Pitched(End::Hip),
        Roof::Mansard => return Top::Block,
        Roof::Unknown => {}
    }
    if part.min_height > 0. || !(3.6..=26.).contains(&height) {
        return Top::Flat;
    }
    let pitched = match usage {
        Use::Industrial | Use::Commercial => if area < 350. { 0.4 } else { 0. },
        // From five storeys most are flat, from seven nearly all.
        Use::Apartments | Use::Unknown if usage == Use::Apartments || height > 12. => (0.7 - 0.045 * (height - 9.)).clamp(0.1, if area < 700. { 0.7 } else { 0.5 }),
        Use::Barn => 0.95,
        // Village houses hardly ever have a flat one.
        _ if part.built < LOOSE => 0.96,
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

    const PALETTE: Palette = Palette { walls: &[[1; 3], [2; 3], [3; 3], [4; 3], [5; 3], [6; 3], [7; 3], [8; 3]], roofs: &[[9; 3]], pitch: [0.42, 0.62], hips: 0.38, shutters: true };

    fn part(height: f32, at: f32) -> Part {
        Part {
            rings: 0..1, height, min_height: 0., colour: None, design: Default::default(), chunk: 0, built: 0.,
            min: [at, 0.], max: [at + 10., 10.],
        }
    }

    #[test]
    fn mapped_roofs_and_storeys_win() {
        let mut p = part(9., 0.);
        for (roof, top) in [(Roof::Flat, Top::Flat), (Roof::Gable, Top::Pitched(End::Gable)), (Roof::Hip, Top::Pitched(End::Hip))] {
            p.design.roof = roof;
            assert_eq!(Style::of(&p, 100., &PALETTE).top, top);
        }
        p.design.floors = 3;
        assert_eq!((Style::of(&p, 100., &PALETTE).floors(&p, 6.), Style::of(&p, 100., &PALETTE).floors(&p, 9.)), (2, 3));
    }

    #[test]
    fn tall_blocks_are_mostly_flat_and_low_houses_mostly_pitched() {
        let flat = |height: f32, area: f32| (0..400).filter(|&i| Style::of(&part(height, 13. * i as f32), area, &PALETTE).top == Top::Flat).count();
        assert!(flat(24., 320.) > 340 && flat(7., 120.) < 80);
        assert!((160..280).contains(&flat(14., 320.)));
    }

    #[test]
    fn a_big_house_in_the_open_is_no_block_of_flats_and_tall_works_have_offices() {
        let of = |usage: Use, area: f32, height: f32, built: f32| {
            let mut p = part(height, 0.);
            (p.design.usage, p.built) = (usage, built);
            Style::of(&p, area, &PALETTE).usage
        };
        assert_eq!([of(Use::Unknown, 360., 9., 0.1), of(Use::Unknown, 360., 9., 0.4), of(Use::Unknown, 360., 15., 0.1)], [Use::House, Use::Apartments, Use::Apartments]);
        assert_eq!(of(Use::Industrial, 2000., 7., 0.3), Use::Industrial);
        let mut works = part(18., 0.);
        (works.design.usage, works.design.floors) = (Use::Industrial, 5);
        assert_eq!(Style::of(&works, 2000., &PALETTE).usage, Use::Commercial);
    }

    #[test]
    fn a_small_shop_is_painted_like_the_houses_around_it_and_an_office_is_not() {
        let walls = |area: f32, height: f32| {
            let mut p = part(height, 0.);
            p.design.usage = Use::Commercial;
            let style = Style::of(&p, area, &PALETTE);
            (style.usage, PALETTE.walls.contains(&style.walls))
        };
        assert_eq!([walls(300., 9.), walls(300., 30.), walls(2000., 30.)], [(Use::Unknown, true), (Use::Commercial, false), (Use::Commercial, false)]);
    }

    #[test]
    fn a_street_mixes_colours_and_roofs_but_each_house_keeps_its_own() {
        let street: Vec<Style> = (0..60).map(|i| Style::of(&part(8., 13. * i as f32), 120., &PALETTE)).collect();
        let walls: std::collections::HashSet<Colour> = street.iter().map(|s| s.walls).collect();
        assert!(walls.len() > 6);
        let flat = street.iter().filter(|s| s.top == Top::Flat).count();
        assert!((1..20).contains(&flat), "{flat}");
        // The other source's outline is a few centimetres off.
        let moved = (0..60).filter(|&i| Style::of(&part(8., 13. * i as f32 + 0.05), 118., &PALETTE).walls != street[i].walls).count();
        assert!(moved < 8, "{moved}");
    }
}
