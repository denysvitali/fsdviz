//! Where Switzerland ends. Half of its towns lie near a border, and the rules
//! for paint change there.
use map_core::{Frame, Polygon, Shape, MARGIN, P};

/// Rings of latitude and longitude, from swissBOUNDARIES3D © swisstopo,
/// simplified to 30 m (docs/scenery.md). Holes are foreign enclaves.
fn rings() -> Vec<Vec<[f64; 2]>> {
    let pairs = include_bytes!("../../../assets/landscape/swiss-border.bin").chunks_exact(4).map(|p| {
        [0, 2].map(|i| u32::from(u16::from_le_bytes([p[i], p[i + 1]])))
    });
    let mut rings = vec![vec![]];
    for [x, y] in pairs {
        if [x, y] == [0, 0] { rings.push(vec![]); continue; }
        if let Some(ring) = rings.last_mut() { ring.push([45. + f64::from(y) * 1e-4, 5. + f64::from(x) * 1e-4]); }
    }
    rings.retain(|r| r.len() > 2);
    rings
}

/// The part of a ring within a square. A whole country is too large for the
/// overlay's grid. May leave double edges along the square, without area.
fn cut(mut ring: Vec<P>, half: f64) -> Vec<P> {
    for side in [P::X, -P::X, P::Y, -P::Y] {
        let within = |p: P| half - p.dot(side);
        ring = (0..ring.len()).flat_map(|i| {
            let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
            let (da, db) = (within(a), within(b));
            [(da >= 0.).then_some(a), (da * db < 0.).then(|| a.lerp(b, da / (da - db)))]
        }).flatten().collect();
    }
    ring
}

/// All that is abroad, for asking about places anywhere: a road belongs where
/// its middle is, which may be far beyond a unit that knows its end.
pub fn outside(frame: &Frame) -> Polygon {
    // More than the country is wide. Every ring turns home into abroad or back.
    let far = P::splat(1e6);
    let rings = rings().into_iter().map(|r| r.iter().map(|p| frame.project(p[0], p[1])).collect());
    Polygon::new(std::iter::once(Polygon::rectangle([-far, far]).rings.remove(0)).chain(rings).collect())
}

/// All that is in Switzerland, for asking about places anywhere from a
/// neighbouring country.
pub fn inside(frame: &Frame) -> Polygon {
    Polygon::new(rings().into_iter().map(|r| r.iter().map(|p| frame.project(p[0], p[1])).collect()).collect())
}

/// What is abroad of a unit and its margin.
pub fn abroad(frame: &Frame) -> Shape {
    let reach = P::splat(frame.side / 2. + MARGIN);
    let mut out = Shape::from(Polygon::rectangle([-reach, reach]));
    let mut home = Shape::default();
    // An enclave comes after the ring around it.
    for ring in rings() {
        let ring = cut(ring.iter().map(|p| frame.project(p[0], p[1])).collect(), 2. * reach.x);
        if ring.len() < 3 { continue; }
        let ring = Shape::from(Polygon::new(vec![ring])).and(&out);
        if ring.is_empty() { continue; }
        home = if ring.minus(&home).is_empty() { home.minus(&ring) } else { home.or(&ring) };
    }
    out = out.minus(&home);
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_format::TileId;

    #[test]
    fn units_agree_on_the_country_of_places_far_away() {
        for (lat, lon, is) in [(46.948, 7.447, false), (46.005, 8.952, false), (45.9698, 8.9716, true), (46.0885, 8.8187, true), (46.0960, 8.8246, false)] {
            for (dx, dy) in [(0, 0), (0, 1), (0, -1), (7, 3)] {
                let t = TileId::containing(f64::to_radians(lat), f64::to_radians(lon), 14);
                let frame = Frame::new(TileId { x: t.x.strict_add_signed(dx), y: t.y.strict_add_signed(dy), ..t });
                let p = frame.project(lat, lon);
                assert_eq!(outside(&frame).contains(p), is, "{lat} {lon} from {}", frame.tile);
                assert_eq!(inside(&frame).contains(p), !is, "{lat} {lon} from {}", frame.tile);
            }
        }
    }

    #[test]
    fn knows_both_sides_and_the_enclave() {
        let at = |lat: f64, lon: f64| {
            let frame = Frame::new(TileId::containing(lat.to_radians(), lon.to_radians(), 14));
            abroad(&frame).contains(frame.project(lat, lon))
        };
        // Bern, Lugano and Chiasso. Como, Campione and Konstanz.
        for (lat, lon) in [(46.948, 7.447), (46.005, 8.952), (45.836, 9.025)] { assert!(!at(lat, lon), "{lat} {lon}"); }
        for (lat, lon) in [(45.810, 9.085), (45.9698, 8.9716), (47.668, 9.180)] { assert!(at(lat, lon), "{lat} {lon}"); }
    }
}
