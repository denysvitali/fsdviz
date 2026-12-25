//! Whether a stand of a wood has needles or leaves, where the map doesn't
//! say. The share of conifers comes from the altitude where the survey of the
//! horizon has it, otherwise from a table of regions: round figures after
//! national forest inventories (Switzerland's LFI, Germany's BWI, France's
//! IFN) and vegetation zones. It says what a region looks like, not a place.
use super::plant::random;
use crate::render::layers::horizon;

/// Degrees north and the share at sea level, linear in between.
const LATITUDE: [(f64, f64); 9] = [(15., 0.03), (30., 0.3), (38., 0.35), (43., 0.25), (47., 0.25), (52., 0.3), (56., 0.55), (60., 0.8), (68., 0.8)];
/// South of the equator most are planted.
const SOUTH: f64 = 0.15;

/// Metres above the sea and the share north of the Alps and south of them,
/// where chestnut and beech reach higher.
const NORTH_SIDE: [(f64, f64); 5] = [(350., 0.25), (550., 0.4), (900., 0.62), (1300., 0.8), (1700., 0.95)];
const SOUTH_SIDE: [(f64, f64); 4] = [(500., 0.03), (900., 0.12), (1300., 0.55), (1700., 0.95)];
/// The main ridge, and west of it the inner valleys: degrees.
const RIDGE: (f64, f64) = (46.5, 8.3);

/// Middle (north, east), half its extent, all in degrees, and the share.
/// Later ones lie on top.
const REGIONS: [([f64; 4], f64); 38] = [
    // Britain, Ireland.
    ([52.3, -1.0, 2.0, 3.0], 0.2), ([52.4, -3.7, 0.9, 0.7], 0.5), ([56.6, -4.3, 1.9, 1.5], 0.75), ([53.3, -8.0, 1.8, 2.0], 0.65),
    // France.
    ([47.8, 1.5, 2.2, 4.0], 0.15), ([44.3, -0.8, 0.8, 0.5], 0.85), ([45.2, 3.4, 1.0, 1.0], 0.45), ([48.1, 7.0, 0.5, 0.25], 0.6),
    ([46.7, 6.3, 0.6, 0.5], 0.5), ([45.2, 6.6, 1.0, 0.5], 0.65), ([50.1, 5.7, 0.4, 0.7], 0.5),
    // Germany and around it.
    ([50.5, 8.8, 0.9, 1.1], 0.35), ([48.2, 10.9, 0.7, 2.0], 0.65), ([49.3, 13.0, 0.9, 1.9], 0.75), ([48.25, 8.25, 0.75, 0.35], 0.72),
    ([51.75, 10.6, 0.2, 0.4], 0.65), ([50.6, 12.0, 0.3, 1.7], 0.7), ([52.9, 10.1, 0.4, 0.8], 0.65), ([52.3, 13.8, 1.0, 1.8], 0.72),
    ([52.5, 19.0, 1.8, 3.5], 0.68), ([49.3, 20.0, 0.4, 1.8], 0.7), ([46.8, 25.6, 0.9, 0.7], 0.5),
    // The Alps beyond the survey, and what lies south of them.
    ([47.2, 12.9, 0.6, 2.6], 0.8), ([46.4, 11.8, 0.4, 1.0], 0.8), ([45.1, 9.9, 0.6, 2.4], 0.04), ([43.5, 11.8, 1.3, 1.6], 0.12),
    ([41.2, -3.0, 1.8, 2.5], 0.5),
    // The North.
    ([56.0, 9.8, 1.0, 1.2], 0.5), ([57.6, 14.6, 1.3, 2.0], 0.8),
    // North America.
    ([41.0, -88.0, 3.0, 8.0], 0.08), ([39.0, -79.5, 2.5, 3.0], 0.12), ([33.0, -86.0, 2.6, 8.0], 0.5), ([45.0, -70.0, 1.6, 2.5], 0.5),
    ([47.5, -88.0, 1.3, 5.0], 0.5), ([46.0, -119.0, 7.0, 6.0], 0.93), ([39.0, -107.0, 4.0, 4.0], 0.85), ([37.5, -120.0, 3.0, 3.5], 0.6),
    // Japan's cedars.
    ([36.0, 137.0, 3.5, 4.5], 0.42),
];

/// Cells of [`super::plant::CELLS`] between the middles of two stands, 50 m.
const STAND: i32 = 8;
/// Trees that don't follow their stand.
const STRAYS: f32 = 0.1;

fn along(table: &[(f64, f64)], x: f64) -> f64 {
    let i = table.partition_point(|p| p.0 <= x);
    if i == 0 { return table[0].1; }
    let Some(&(b, q)) = table.get(i) else { return table[i - 1].1 };
    let (a, p) = table[i - 1];
    p + (q - p) * (x - a) / (b - a)
}

/// The share of conifers in the woods about a place, radians.
pub fn share((lat, lon): (f64, f64)) -> f32 {
    let (lat, lon) = (lat.to_degrees(), lon.to_degrees());
    if let Some(metres) = horizon::altitude(lat, lon) {
        let south = lat < RIDGE.0 && lon > RIDGE.1;
        return along(if south { &SOUTH_SIDE } else { &NORTH_SIDE }, metres) as f32;
    }
    let base = if lat < 0. { SOUTH } else { along(&LATITUDE, lat) };
    REGIONS.iter().fold(base, |share, &([n, e, high, wide], own)| {
        // In full up to its border, gone half as far again from the middle.
        let off = ((lat - n) / high).hypot((lon - e) / wide);
        share + (own - share) * (3. - 2. * off).clamp(0., 1.)
    }) as f32
}

/// The number, 0..1, that the stand at a cell of the world's grid shares. Its
/// borders are irregular.
pub fn stand([x, y]: [u32; 2]) -> f32 {
    let (x, y) = (x as i32, y as i32);
    let mut best = (f32::MAX, 0.);
    for (i, j) in (-1..=1).flat_map(|i| (-1..=1).map(move |j| (x.div_euclid(STAND) + i, y.div_euclid(STAND) + j))) {
        let r = random(i as u32 ^ 0x3c6e, j as u32);
        let [dx, dy] = [(i, r[0], x), (j, r[1], y)].map(|(k, r, at)| ((k * STAND - at) as f32) + r * STAND as f32 - 0.5);
        let off = dx * dx + dy * dy;
        if off < best.0 { best = (off, r[2]); }
    }
    best.1
}

/// Whether a tree of a stand is a conifer. `r` is its own number, 0..1.
pub fn grows(share: f32, stand: f32, r: f32) -> bool {
    (if r < STRAYS { r / STRAYS } else { stand }) < share
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(lat: f64, lon: f64) -> f32 {
        share((lat.to_radians(), lon.to_radians()))
    }

    #[test]
    fn needles_go_by_region_and_altitude() {
        // The Black Forest and the plain beside it, the Po valley.
        assert!(at(48.5, 8.3) > 0.65 && at(48.5, 7.6) < 0.4 && at(45.2, 9.5) < 0.1);
        // Zurich, and the high valleys of the Engadine.
        assert!((0.2..0.45).contains(&at(47.37, 8.54)) && at(46.5, 9.88) > 0.9);
        assert!(at(62., 15.) > 0.75 && at(5., 10.) < 0.05 && at(-30., 20.) < 0.2);
        assert!(REGIONS.iter().all(|r| (0. ..=1.).contains(&at(r.0[0], r.0[1]))));
    }

    #[test]
    fn stands_are_patches_with_the_share_asked_for() {
        let cells = || (0..200_u32).flat_map(|i| (0..200_u32).map(move |j| [137_000 + i, 92_000 + j]));
        for wanted in [0.1, 0.5, 0.9] {
            let needles = cells().filter(|&c| grows(wanted, stand(c), random(c[0], c[1])[1])).count() as f32 / 40_000.;
            assert!((needles - wanted).abs() < 0.06, "{needles} of {wanted}");
        }
        let alike = cells().filter(|&[x, y]| stand([x, y]) == stand([x + 1, y])).count();
        assert!((0.75..0.92).contains(&(alike as f32 / 40_000.)), "{alike}");
    }
}
