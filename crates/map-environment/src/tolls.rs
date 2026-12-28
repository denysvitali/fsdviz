//! A toll node marks where the driver stops. The cabin stands beside it.
use crate::{index::Points, street::is_street, tags::hidden, Site};
use map_core::geom::{at, project};
use map_core::{Geometry, Material, Platform, Polygon, P};

pub fn build(site: &mut Site) -> Vec<Platform> {
    let mut out = vec![];
    let mut seen = Points::default();
    for f in &site.inputs.features {
        let Geometry::Point(p) = f.geometry else { continue };
        if !f.is("barrier", "toll_booth") || hidden(f) || !site.owns_near(p) || seen.any(p, 1.) { continue; }
        let Some((_, i, _)) = site.lines.nearest_of(p, 0.6, |i| is_street(site.road(i))) else { continue };
        let road = site.road(i);
        let station = project(&road.line, p).0;
        let Some((centre, along)) = at(&road.line, station) else { continue };
        let across = along.perp();

        // Try the driver's side first and a narrower booth in tight plazas.
        // Discs every half metre cover even the corners of the island, so
        // neither end can stick into a lane where the approaches converge.
        let place = |(side, width): (f64, f64)| {
            let radius = (width / 2.).hypot(0.25);
            let q = centre + across * side * (road.width / 2. + radius + 0.04);
            (-5..=5).all(|n| {
                let a = q + along * (f64::from(n) * 0.5);
                !site.asphalt.within(a, radius) && !site.built(a, radius, 3.) && !site.wet.within(a, radius) && !site.keep.within(a, radius)
            }).then_some((q, width))
        };
        let mut cabins: Vec<_> = [(1., 1.2), (1., 0.8), (-1., 1.2), (-1., 0.8)].into_iter().find_map(place).into_iter().collect();

        // A single toll node under a canopy often represents the whole
        // bank. Only infer islands between lanes on a straight, undivided
        // OSM way. Keep at least three metres clear per lane, even at
        // the ends of each island. Separate mapped lanes use the verge.
        let pitch = road.width / f64::from(road.lanes);
        if road.oneway && road.lanes >= 3 && road.class == "motorway" && road.speed <= 60
            && (3.7..=5.5).contains(&pitch) && station > 3. && station + 3. < map_core::geom::length(&road.line)
            && site.inputs.features.iter().any(|w| w.id == road.id && w.is("covered", "yes"))
        {
            let width = (pitch - 3.).min(1.2);
            for k in 1..road.lanes {
                let by = road.width / 2. - f64::from(k) * pitch;
                let q = centre + across * by;
                let clear = (-5..=5).all(|j| {
                    let d = f64::from(j) * 0.5;
                    let a = q + along * d;
                    let Some((point, direction)) = at(&road.line, station + d) else { return false };
                    a.distance(point + direction.perp() * by) < 0.08 && site.asphalt.contains(a)
                        && !site.built(a, 0.7, 3.) && !site.keep.within(a, 0.7) && !site.wet.contains(a)
                        && site.lines.nearest_of(a, 3., |other| other != i).is_none()
                });
                if clear { cabins.push((q, width)); }
            }
        }
        if cabins.is_empty() { continue; }
        seen.push(p, 0);
        for (q, width) in cabins {
            let rect = |at: P, length: f64, width: f64| {
                let (u, v) = (along * (length / 2.), across * (width / 2.));
                Polygon::quad([at - u - v, at + u - v, at + u + v, at - u + v])
            };
            let island = rect(q, 5., width);
            let heights = island.rings[0].iter().map(|&p| site.ground.floor(p));
            let low = heights.clone().fold(f64::INFINITY, f64::min);
            let base = heights.fold(f64::NEG_INFINITY, f64::max) + 0.16;
            site.keep.area(&island.rings, u32::MAX - out.len() as u32);
            let mut add = |polygon, bottom, top, rgb| out.push(Platform {
                id: f.id, material: Material::Concrete, rgb, polygon, bottom, top, piles: None,
            });
            add(island, low - 0.1, base, 0xbab8ae);
            add(rect(q, 2.2, width - 0.16), base, base + 1., 0xe3dfd1);
            add(rect(q, 2.2, width - 0.16), base + 1., base + 2.1, 0x365569);
            add(rect(q, 2.6, width), base + 2.1, base + 2.32, 0x346898);
            for end in [-1., 1.] {
                add(rect(q + along * end, 0.12, width - 0.08), base + 1., base + 2.1, 0xe3dfd1);
                add(rect(q + along * end * 2., 0.45, width - 0.2), base, base + 0.75, 0xe8b237);
            }
        }
    }
    out
}
