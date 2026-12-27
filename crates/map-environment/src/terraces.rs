//! Tables outside cafes and restaurants whose tags say that there are some.
use crate::crowd::Crowd;
use crate::index::{hash, yaw};
use crate::tags::{hidden, one_of, yes};
use crate::{prop, Site};
use map_core::geom::bounds;
use map_core::{Evidence, Feature, Geometry, Model, Polygon, P};

/// Left for people who walk past.
const WALK: f64 = 1.5;
/// Sides of a parasol with its tables, and of a small table with two chairs.
const SET: P = P::new(2.95, 2.95);
const TABLE: P = P::new(1.9, 0.9);

pub fn build(site: &Site, crowd: &mut Crowd) {
    let features = &site.inputs.features;
    // Mapped areas say exactly where.
    for f in features.iter().filter(|f| f.is("leisure", "outdoor_seating") && !hidden(f)) {
        if let Geometry::Area(a) = &f.geometry { fill(site, a, crowd); }
    }
    for f in features {
        let food = one_of(f, "amenity", &crate::buildings::FOOD) || one_of(f, "shop", &["bakery", "pastry", "coffee", "wine", "kiosk"]);
        if !food && !f.is("leisure", "outdoor_seating") || hidden(f) { continue; }
        if !yes(f, "outdoor_seating") && !f.is("leisure", "outdoor_seating") || one_of(f, "outdoor_seating", &["roof", "garden", "patio", "balcony", "terrace"]) { continue; }
        let p = match &f.geometry {
            Geometry::Point(p) => *p,
            Geometry::Area(a) if food => a.centroid(),
            _ => continue,
        };
        front(site, f, p, crowd);
    }
}

/// Whether a table of a size stands clear, seen along `u`.
fn clear(site: &Site, at: P, u: P, size: P, gap: f64) -> bool {
    let (a, b) = (u * size.x / 2.1, u.perp() * size.y / 2.1);
    site.free(at, gap.min(1.), 0.4, 2.6) && [a + b, a - b, -a - b, b - a].iter().all(|d| site.free(at + d, gap, 0.05, 2.6) && site.paved(at + d))
}

fn put(site: &Site, crowd: &mut Crowd, at: P, n: P, model: Model) -> bool {
    let size = if model == Model::CafeSet { [2.85, 3.] } else { [0.88, 1.7] };
    site.owns_near(at) && crowd.try_add(prop(model, at, yaw(n), size, Evidence::Inferred))
}

fn fill(site: &Site, area: &Polygon, crowd: &mut Crowd) {
    let ring = &area.rings[0];
    if !(4. ..1500.).contains(&area.area()) { return; }
    let edge = |i: usize| ring[(i + 1) % ring.len()] - ring[i];
    let Some(u) = (0..ring.len()).map(edge).max_by(|a, b| a.length().total_cmp(&b.length())).and_then(P::try_normalize) else { return };
    let turned: Vec<P> = ring.iter().map(|p| P::new((p - ring[0]).dot(u), (p - ring[0]).dot(u.perp()))).collect();
    let [lo, hi] = bounds(&turned);
    let size = hi - lo;
    let (model, cell) = if size.min_element() >= 2.9 { (Model::CafeSet, SET) } else { (Model::CafeTable, TABLE) };
    let count = (size / cell).floor().max(P::ONE).min(P::splat(12.));
    for y in 0..count.y as u32 {
        for x in 0..count.x as u32 {
            let q = lo + size * (P::new(f64::from(x), f64::from(y)) + 0.5) / count;
            let at = ring[0] + u * q.x + u.perp() * q.y;
            if area.contains(at) && clear(site, at, u, cell * 0.9, 0.65) { put(site, crowd, at, u.perp(), model); }
        }
    }
}

/// The wall that a cafe has to the street: its foot nearest to `p`, the
/// direction along it, its reach either way, and the direction out of it.
fn wall(site: &Site, p: P) -> Option<(P, P, [f64; 2], P)> {
    let inside = site.solids.containing(p).into_iter().find(|&i| site.buildings[i as usize].min_height < 0.5);
    let owner = inside.or_else(|| site.solids.nearest(p, 8.).map(|n| n.1))?;
    let ring = &site.buildings[owner as usize].polygon.rings[0];
    (0..ring.len()).filter_map(|i| {
        let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
        let length = a.distance(b);
        if length < 2.2 { return None; }
        let u = (b - a) / length;
        // The outer ring runs counterclockwise.
        let out = -u.perp();
        let s = (p - a).dot(u).clamp(1., length - 1.);
        let foot = a + u * s;
        let far = foot.distance(p) + if inside.is_none() && (p - foot).dot(out) < 0. { 6. } else { 0. };
        let open = [0.5, 1.4].iter().all(|&d| site.paved(foot + out * d) && !site.built(foot + out * d, 0., 2.6));
        (far < 16. && open).then_some((far, (foot, u, [s, length - s], out)))
    }).min_by(|a, b| a.0.total_cmp(&b.0)).map(|w| w.1)
}

fn front(site: &Site, f: &Feature, p: P, crowd: &mut Crowd) {
    if p.abs().max_element() > site.half + 25. { return; }
    let Some((foot, u, reach, out)) = wall(site, p) else { return };
    // Paving from the wall to the road or the next thing.
    let deep = (1..=40).map(|i| f64::from(i) * 0.25).find(|&d| {
        let q = foot + out * d;
        site.asphalt.contains(q) || !site.paved(q) || d > 0.3 && site.built(q, 0., 2.6) || site.wet.contains(q)
    }).unwrap_or(10.);
    let (model, cell, rows) = if deep >= SET.y + WALK + 0.3 {
        (Model::CafeSet, SET, ((deep - WALK - 0.3) / SET.y).floor().min(2.))
    } else if deep >= TABLE.y + WALK { (Model::CafeTable, TABLE, 1.) } else { return };
    let seed = hash(f.id.0, 70);
    let most = 3 + seed % 4;
    let mut placed = 0;
    for row in 0..rows as u32 {
        // Outwards from the door, which stays free.
        for k in 0..6u32 {
            let side = if k % 2 == (seed >> 8) as u32 % 2 { 1. } else { -1. };
            let along = side * (f64::from(k / 2) * cell.x + cell.x / 2. + 0.5);
            if placed >= most || along + cell.x / 2. > reach[1] + 0.3 || -along + cell.x / 2. > reach[0] + 0.3 { continue; }
            let at = foot + u * along + out * (0.3 + cell.y * (f64::from(row) + 0.5));
            if clear(site, at, u, cell * 0.95, WALK) && put(site, crowd, at, out, model) { placed += 1; }
        }
    }
}
