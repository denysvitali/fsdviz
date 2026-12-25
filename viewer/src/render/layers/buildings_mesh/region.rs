//! How a town is painted, roofed and shuttered, by its place on earth. Coarse
//! boxes, the first that fits: a neighbour's palette across a border is still
//! closer to the street than one palette for the whole world.

pub type Colour = [u8; 3];

#[derive(Debug)]
pub struct Palette {
    /// Homes and small shops, evenly likely. Repeated ones are common.
    pub walls: &'static [Colour],
    /// Pitched roofs.
    pub roofs: &'static [Colour],
    /// Their rise per metre of run, from and to.
    pub pitch: [f32; 2],
    /// Share with hipped ends.
    pub hips: f32,
    pub shutters: bool,
}

/// Off-white and grey render under brown clay and fibre cement.
static ALPINE: Palette = Palette {
    walls: &[
        [238, 236, 230], [230, 228, 222], [240, 238, 233], [216, 214, 208], [232, 228, 216], [198, 197, 193],
        [236, 234, 227], [222, 216, 202], [206, 203, 195], [224, 212, 190], [180, 179, 176], [210, 200, 186],
        [238, 236, 230], [190, 186, 178], [150, 150, 148], [226, 222, 210],
    ],
    roofs: &[
        [124, 84, 68], [112, 80, 68], [134, 90, 72], [100, 78, 70], [92, 80, 75], [84, 84, 87], [74, 75, 79], [118, 88, 74],
    ],
    pitch: [0.45, 0.72],
    hips: 0.35,
    shutters: true,
};
/// Cream, ochre and rose under terracotta.
static SOUTHERN: Palette = Palette {
    walls: &[
        [236, 231, 219], [230, 219, 196], [240, 237, 228], [220, 202, 170], [226, 213, 196], [214, 194, 178],
        [234, 227, 209], [212, 205, 191], [226, 210, 180], [238, 234, 225], [204, 200, 192], [232, 226, 214],
    ],
    roofs: &[[160, 110, 84], [148, 98, 76], [170, 122, 96], [140, 98, 80], [156, 112, 90], [132, 92, 78]],
    pitch: [0.28, 0.42],
    hips: 0.65,
    shutters: true,
};
/// Limestone and pale render under slate and zinc.
static FRENCH: Palette = Palette {
    walls: &[
        [226, 217, 196], [218, 208, 186], [232, 225, 208], [210, 200, 180], [236, 231, 220], [222, 211, 188],
        [204, 194, 176], [228, 222, 210], [176, 124, 102],
    ],
    roofs: &[[96, 100, 108], [86, 89, 97], [110, 114, 120], [78, 81, 88], [122, 88, 74]],
    pitch: [0.7, 1.05],
    hips: 0.45,
    shutters: true,
};
/// Brick, with some render, under slate and dark concrete tiles.
static BRICK: Palette = Palette {
    walls: &[
        [150, 98, 78], [164, 112, 88], [138, 90, 74], [176, 142, 108], [186, 156, 122], [232, 229, 220],
        [156, 104, 84], [218, 212, 198], [128, 86, 74], [240, 238, 232],
    ],
    roofs: &[[88, 82, 80], [80, 81, 86], [104, 76, 66], [94, 90, 90], [120, 80, 66]],
    pitch: [0.6, 0.9],
    hips: 0.3,
    shutters: false,
};
/// Pale render and red brick under red and grey tiles.
static NORTHERN: Palette = Palette {
    walls: &[
        [234, 230, 219], [226, 218, 200], [240, 237, 230], [158, 100, 80], [208, 203, 194], [222, 204, 164],
        [172, 118, 94], [214, 208, 198], [232, 226, 212], [190, 188, 184],
    ],
    roofs: &[[136, 80, 64], [122, 74, 62], [98, 78, 72], [82, 83, 88], [112, 82, 72]],
    pitch: [0.7, 1.],
    hips: 0.3,
    shutters: false,
};
/// Painted boards under sheet metal and dark tiles.
static NORDIC: Palette = Palette {
    walls: &[
        [234, 231, 222], [222, 198, 142], [146, 70, 58], [208, 206, 200], [214, 200, 172], [160, 166, 168],
        [240, 238, 232], [196, 168, 130], [178, 108, 84],
    ],
    roofs: &[[74, 75, 79], [90, 88, 88], [124, 72, 60], [60, 62, 66], [104, 76, 68]],
    pitch: [0.5, 0.8],
    hips: 0.2,
    shutters: false,
};
/// Siding, stucco and some brick under asphalt shingles.
static AMERICAN: Palette = Palette {
    walls: &[
        [228, 225, 216], [208, 200, 184], [190, 188, 182], [238, 236, 230], [172, 178, 180], [198, 184, 160],
        [156, 104, 86], [180, 172, 158], [148, 158, 164], [168, 122, 98],
    ],
    roofs: &[[104, 100, 96], [88, 86, 86], [120, 110, 100], [96, 86, 78], [74, 75, 78], [132, 122, 110]],
    pitch: [0.35, 0.65],
    hips: 0.4,
    shutters: false,
};
/// Sand and off-white.
static DESERT: Palette = Palette {
    walls: &[[226, 212, 186], [214, 198, 170], [234, 226, 208], [204, 186, 158], [222, 206, 180], [238, 234, 224]],
    roofs: &[[176, 140, 112], [156, 132, 112], [150, 144, 134]],
    pitch: [0.25, 0.4],
    hips: 0.6,
    shutters: false,
};
/// Everywhere else: pale walls, muted roofs.
static WORLD: Palette = Palette {
    walls: &[
        [234, 230, 220], [222, 214, 198], [240, 237, 230], [208, 204, 196], [226, 210, 180], [192, 190, 186],
        [214, 202, 182], [186, 146, 122],
    ],
    roofs: &[[132, 92, 76], [104, 84, 76], [92, 92, 96], [120, 100, 88], [80, 82, 87]],
    pitch: [0.4, 0.62],
    hips: 0.4,
    shutters: false,
};

/// (south, west, north, east), degrees.
static PLACES: [([f64; 4], &Palette); 16] = [
    // Ticino and the lakes, before the Alps.
    ([44., 8.35, 46.45, 9.35], &SOUTHERN),
    ([45.75, 5.9, 48.6, 17.2], &ALPINE),
    // Italy, Provence, Iberia and Greece.
    ([36., 6.7, 47.1, 14.1], &SOUTHERN),
    ([42., 3., 44.8, 7.7], &SOUTHERN),
    ([35.9, -9.6, 43.4, 3.4], &SOUTHERN),
    ([34.5, 13.5, 46., 28.4], &SOUTHERN),
    ([43.3, -5., 50.2, 7.6], &FRENCH),
    ([50.2, 1.8, 50.8, 3.], &FRENCH),
    ([50.2, -10.8, 60.9, 1.9], &BRICK),
    ([49.8, -6.5, 50.9, 1.5], &BRICK),
    ([50.2, 2.5, 53.6, 7.1], &BRICK),
    ([57., 4.4, 71.5, 31.6], &NORDIC),
    ([48., 5.9, 58., 24.2], &NORTHERN),
    ([24., -169., 72., -52.], &AMERICAN),
    ([-47.5, 112., -10., 179.], &AMERICAN),
    ([12., -17.5, 35.9, 60.], &DESERT),
];

/// How far short Overture's modelled heights fall there, before a tile's own
/// buildings tell more (storeys.rs). Mountains confuse the model.
pub fn shortfall(at: (f64, f64)) -> f32 {
    let (lat, lon) = (at.0.to_degrees(), at.1.to_degrees());
    if (45.0..47.9).contains(&lat) && (5.6..15.).contains(&lon) && !(lat < 45.8 && lon > 7.9) { 1.6 } else { 1.25 }
}

/// `at`: latitude and longitude as tiles give them, radians.
pub fn palette(at: (f64, f64)) -> &'static Palette {
    let (lat, lon) = (at.0.to_degrees(), at.1.to_degrees());
    let within = |[south, west, north, east]: [f64; 4]| (south..north).contains(&lat) && (west..east).contains(&lon);
    PLACES.iter().find(|(place, _)| within(*place)).map_or(&WORLD, |(_, palette)| palette)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn modelled_heights_are_shorter_in_the_alps() {
        let at = |lat: f64, lon: f64| shortfall((lat.to_radians(), lon.to_radians()));
        assert_eq!([at(46.0, 8.95), at(47.05, 8.3), at(45.19, 5.73)], [1.6; 3]);
        assert_eq!([at(45.46, 9.19), at(48.14, 11.58), at(41.88, -87.63)], [1.25; 3]);
    }

    #[test]
    fn towns_get_the_palette_of_their_country() {
        for (name, at, expected) in [
            ("Zurich", (47.37, 8.54), &ALPINE), ("Innsbruck", (47.27, 11.4), &ALPINE), ("Geneva", (46.2, 6.14), &ALPINE),
            ("Lugano", (46.0, 8.95), &SOUTHERN), ("Milan", (45.46, 9.19), &SOUTHERN), ("Rome", (41.9, 12.5), &SOUTHERN),
            ("Lisbon", (38.72, -9.14), &SOUTHERN), ("Marseille", (43.3, 5.4), &SOUTHERN), ("Athens", (37.98, 23.7), &SOUTHERN),
            ("Paris", (48.86, 2.35), &FRENCH), ("Bordeaux", (44.84, -0.58), &FRENCH), ("London", (51.5, -0.1), &BRICK),
            ("Brighton", (50.82, -0.14), &BRICK), ("Dublin", (53.35, -6.26), &BRICK), ("Amsterdam", (52.37, 4.9), &BRICK),
            ("Hamburg", (53.55, 10.), &NORTHERN), ("Berlin", (52.52, 13.4), &NORTHERN), ("Oslo", (59.91, 10.75), &NORDIC),
            ("Denver", (39.74, -104.99), &AMERICAN), ("Sydney", (-33.87, 151.2), &AMERICAN), ("Cairo", (30.04, 31.24), &DESERT),
            ("Tokyo", (35.68, 139.7), &WORLD), ("Lima", (-12.05, -77.04), &WORLD),
        ] {
            let tile = crate::scenery::TileId::containing(f64::to_radians(at.0), f64::to_radians(at.1), 14);
            assert!(std::ptr::eq(palette(tile.center()), expected), "{name}");
        }
    }
}
