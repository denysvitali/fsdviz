//! The whole dispenser has to fit. Also check places not in the compiled
//! asphalt or raised sidewalks, such as unpaved paths and individual bays.
use super::{rectangle, unavailable, Device};
use crate::index::{Points, Segments};
use crate::tags::{hidden, length, one_of, yes};
use crate::{land, Crowd, Site, CLEAR};
use map_core::{geom, Barrier, Feature, Geometry, Platform, Polygon, P};

pub(super) struct Room {
    /// Feature indices for mapped areas. Other owners cannot be bays.
    areas: Segments,
    edges: Segments,
    spans: Vec<([P; 2], f64)>,
}

fn bay(f: &Feature) -> bool {
    f.is("amenity", "parking_space") || f.is("parking_space", "charging")
}

fn path_width(f: &Feature) -> Option<f64> {
    if land::is_track(f) || f.is("railway", "tram") { return Some(4.4); }
    if let Some((_, w)) = land::path(f) { return Some(w); }
    if one_of(f, "highway", &["footway", "cycleway", "path", "steps", "pedestrian"]) {
        return Some(length(f, "width").unwrap_or(2.).clamp(0.8, 12.));
    }
    None
}

/// Posts along a long edge of a narrow station or carport face into
/// the row, even when another aisle runs behind them.
pub(super) fn parking_row(a: &Polygon, p: P, m: f64, posts: Option<&Points>) -> Option<P> {
    let (centre, along, size) = rectangle(a)?;
    if !(3.5..=9.).contains(&(size.y / m)) || size.x < size.y * 1.1 || size.x > 60. * m { return None; }
    let across = along.perp();
    let offset = (centre - p).dot(across);
    // A post away from the edge or near a corner is ambiguous on its
    // own. Require two others on the same line within this station.
    if offset.abs() < size.y * 0.25 || (centre - p).dot(along).abs() >= size.x * 0.45 {
        if offset.abs() < 0.7 * m { return None; }
        let aligned = |(q, _): &(P, u32)| (*q - p).dot(along).abs() > 1.7 * m
            && (*q - p).dot(across).abs() < 0.5 * m && a.contains(*q);
        posts?.within(p, super::NEAR * m).filter(aligned).nth(1)?;
    }
    Some(across * offset.signum())
}

impl Room {
    fn edge(&mut self, a: P, b: P, gap: f64) {
        self.edges.push(a, b, self.spans.len() as u32);
        self.spans.push(([a, b], gap));
    }

    pub(super) fn new(site: &Site, barriers: &[Barrier], platforms: &[Platform]) -> Self {
        let frame = &site.inputs.frame;
        let mut room = Self { areas: Segments::new(frame), edges: Segments::new(frame), spans: vec![] };
        room.areas.area(site.roads.island.0.iter().flat_map(|p| &p.rings), u32::MAX);
        for (i, f) in site.inputs.features.iter().enumerate() {
            let blocked_station = f.is("amenity", "charging_station") && unavailable(f);
            if !blocked_station && (hidden(f) || yes(f, "bridge")) { continue; }
            let hazard = yes(f, "hazard") || yes(f, "emergency") || f.is("natural", "cliff");
            match &f.geometry {
                Geometry::Area(a) if hazard || bay(f) || blocked_station || yes(f, "area:highway")
                    || one_of(f, "survey:surface", &["road", "walk", "island", "crossing", "rail", "bus", "lake"])
                    || yes(f, "highway") && !one_of(f, "highway", &["rest_area", "services"])
                    || f.is("public_transport", "platform") || f.is("railway", "platform") || f.is("place", "square") =>
                {
                    room.areas.area(&a.rings, i as u32);
                }
                Geometry::Point(p) => {
                    let gap = if hazard || yes(f, "entrance") || yes(f, "door") || bay(f) || f.is("highway", "crossing")
                        || f.is("amenity", "parking_entrance")
                        || one_of(f, "barrier", &["gate", "lift_gate", "swing_gate", "toll_booth"]) { 1.6 }
                    else if f.is("man_made", "street_cabinet") { length(f, "width").unwrap_or(1.1).clamp(0.5, 3.) / 2. }
                    else if yes(f, "barrier") || one_of(f, "power", &["pole", "tower", "transformer"]) { 0.35 }
                    else { continue };
                    room.edge(*p, *p, gap);
                }
                Geometry::Line(nodes) => {
                    let gap = if let Some(width) = path_width(f) { width / 2. }
                        else if hazard { 1. }
                        else if one_of(f, "barrier", &["gate", "lift_gate", "swing_gate"]) { 1.6 }
                        else if one_of(f, "barrier", &["railing", "chain", "bollard"]) { 0.15 }
                        else { continue };
                    for w in nodes.windows(2) { room.edge(w[0].1, w[1].1, gap); }
                }
                _ => {}
            }
        }
        for b in barriers {
            for w in b.line.windows(2) { room.edge(w[0], w[1], b.thickness / 2.); }
        }
        for (i, p) in platforms.iter().enumerate() { room.areas.area(&p.polygon.rings, u32::MAX - 1 - i as u32); }
        room
    }

    /// Face the nearest stall down its long axis, including angled parking.
    pub(super) fn bay(&self, site: &Site, p: P, m: f64) -> Option<P> {
        let feature = |i: u32| site.inputs.features.get(i as usize);
        if let Some((_, i, _)) = self.areas.nearest_of(p, 2.5 * m, |i| feature(i).is_some_and(bay)) {
            let Geometry::Area(a) = &feature(i)?.geometry else { return None };
            let (centre, along, size) = rectangle(a)?;
            if !(3.5..=8.).contains(&(size.x / m)) || !(1.7..=3.8).contains(&(size.y / m)) { return None; }
            let offset = (centre - p).dot(along);
            if offset.abs() >= size.x * 0.45 { return Some(along * offset.signum()); }
        }
        site.solids.containing(p).into_iter().find_map(|i| {
            let b = &site.buildings[i as usize];
            if b.usage != "carport" { return None; }
            parking_row(&b.polygon, p, m, None)
        })
    }

    pub(super) fn base(&self, site: &Site, crowd: &Crowd, d: &Device, front: P, m: f64) -> Option<[f64; 2]> {
        let p = d.at;
        let radius = d.radius() + 0.1 * m;
        if !crowd.room(p, radius) { return None; }
        // A charger can stand between the two near corners of adjacent
        // bays. Cover its rectangle with overlapping discs across its
        // width, each reaching the corners of its slice plus 10 cm.
        let n = (d.size.x / (0.2 * m)).ceil();
        let r = (d.size.x / n).hypot(d.size.y) / 2. + 0.1 * m;
        for i in 0..n as u32 {
            let q = p + front.perp() * d.size.x * ((f64::from(i) + 0.5) / n - 0.5);
            if !site.free(q, (r + 0.15 * m).max(CLEAR * m), r, d.height)
                || site.walks.within(q, r) || site.keep.within(q, r) || self.areas.within(q, r) { return None; }
        }
        let reach = radius + 6. * m;
        if self.edges.around([p - reach, p + reach]).into_iter().any(|i| {
            let (line, gap) = self.spans[i as usize];
            geom::project(&line, p).1 < radius + gap * m
        }) { return None; }

        let (u, v) = (front.perp() * (d.size.x / 2.), front * (d.size.y / 2.));
        let heights = [p, p + u + v, p + u - v, p - u - v, p - u + v].map(|q| site.ground.floor(q));
        let lo = heights.into_iter().fold(f64::INFINITY, f64::min);
        let hi = heights.into_iter().fold(f64::NEG_INFINITY, f64::max);
        if hi - lo > 0.18 { return None; }

        // The builder starts the underside at the lowest corner of a
        // canopy. On a slope its nominal clearance alone is not enough.
        let low = |i: u32| {
            let b = &site.buildings[i as usize];
            b.min_height == 0. || b.polygon.rings[0].iter().any(|&q| q.distance(p) > 120.
                || site.ground.at(q) + b.min_height < hi + d.height + 0.15)
        };
        if site.solids.containing(p).into_iter().any(low) || site.solids.nearest_of(p, radius, low).is_some() { return None; }
        Some([lo - 0.06, hi])
    }
}
