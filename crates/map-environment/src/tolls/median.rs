//! The highway rails stop before a toll bank. Where opposing banks
//! leave a continuous gap, separate them up to the first opening.
use super::{hidden, yes, Axis, Site};
use crate::index::Segments;
use map_core::{geom, Barrier, Geometry, Id, Material, P};

#[derive(Clone, Copy)]
pub(super) struct Edge {
    pub roof: u32,
    pub axis: Axis,
    pub road: u32,
    /// Straight lengths before and after a measured row with both end islands.
    pub reach: Option<[f64; 2]>,
    pub divided: bool,
}

/// Cover the half-metre between successive samples including the base
/// of a concrete divider. Check against the full road and its flare.
fn clear(site: &Site, other: &Segments, roads: &[u32], p: P, m: f64, shared: Option<[u32; 2]>) -> bool {
    let radius = 0.44 * m;
    if site.keep.within(p, radius) || site.built(p, radius, 1.) || site.wet.within(p, radius)
        || site.walks.within(p, radius) || other.nearest(p, 1.5 * m).is_some()
        || (site.ground.floor(p) - site.ground.at(p)).abs() > 0.1 { return false; }
    if site.roads.toll_fans.iter().any(|f| {
        let margin = if f.edges != map_core::TollEdges::InteriorOnly { 1.51 * m } else { f.pitch / 2. };
        f.paths().any(|path| geom::project(&path, p).1 < margin + radius)
    }) { return false; }
    for &i in roads {
        let r = site.road(i);
        let (s, d) = geom::project(&r.line, p);
        let taper = site.roads.toll_tapers.get(&(i as usize));
        let flare = taper.map_or(0., |t| {
            t.extra(s / geom::length(&r.line).max(0.01))
        });
        // At a measured end island the pitch includes half the island
        // on each side. Reserve the swept lane as well as every payment
        // path above. Adjacent roads still need their complete width.
        let belongs = |j| {
            let bank = site.road(j);
            i == j || taper.is_some_and(|t| t.bank.is_some()) && r.oneway && r.lanes == bank.lanes
                && r.class == bank.class && r.layer == bank.layer && (r.from == bank.to || r.to == bank.from)
        };
        let spare = if shared.is_some_and(|pair| pair.into_iter().any(belongs)) {
            (r.toll_width(s, taper) / (2. * f64::from(r.lanes)) - 1.51 * m).max(0.)
        } else { 0. };
        if d < r.width / 2. + flare + radius - spare { return false; }
    }
    true
}

pub(super) fn build(site: &mut Site, edges: &[Edge]) -> Vec<Barrier> {
    let mut out = vec![];
    if edges.len() < 2 { return out; }
    let mut obstacles = Segments::new(&site.inputs.frame);
    for f in &site.inputs.features {
        if !yes(f, "barrier") || hidden(f) { continue; }
        match &f.geometry {
            Geometry::Point(p) => obstacles.push(*p, *p, 0),
            Geometry::Line(line) => for w in line.windows(2) { obstacles.push(w[0].1, w[1].1, 0); },
            Geometry::Area(area) => obstacles.area(&area.rings, 0),
        }
    }
    for (i, &first) in edges.iter().enumerate() {
        let (roof, a) = (first.roof, first.axis);
        let m = a.unit.length();
        for &second in edges[i + 1..].iter().filter(|e| e.roof == roof) {
            let b = second.axis;
            // Only the two facing, left-hand edges of one-way banks.
            if a.unit.dot(b.unit) > -0.985 * m * m { continue; }
            let delta = (b.centre - a.centre) / m;
            let along = (a.unit - b.unit).normalize();
            let gap = along.perp_dot(delta);
            let shared = first.reach.zip(second.reach).filter(|_| gap.abs() < 0.1);
            let centre = (a.centre + b.centre) / 2.;
            let wide = gap > 6. && gap <= 10. && site.roads.toll_slabs.contains(centre);
            if !(shared.is_some() || wide || (1. ..=6.).contains(&gap)) || along.dot(delta).abs() > 6. { continue; }
            if !site.buildings[roof as usize].polygon.contains(centre) { continue; }
            let near = site.lines.around([centre - 145. * m, centre + 145. * m]);
            for sign in [-1., 1.] {
                // Start beyond the islands and stop at the first side
                // road, mapped barrier, crossing, or converging lane.
                let dir = along * sign;
                let trace = if first.divided && second.divided {
                    site.inputs.photo.as_ref().and_then(|photo| map_core::toll_photo::median(photo, centre, dir))
                } else { None };
                let start = centre + dir * (7. * m);
                let straight = [start, centre + dir * (72. * m)];
                let curve = trace.map(|[a, b]| [start, centre + dir * (20. * m), a, b]);
                let path = curve.as_ref().map_or(straight.as_slice(), |line| line.as_slice());
                let length = geom::length(path);
                let station = |k| f64::from(k - 14) * 0.5 * m;
                let point = |k| geom::at(path, station(k)).unwrap().0;
                let Some(last) = (14..=144).take_while(|&k| {
                    if station(k) > length + 1e-6 { return false; }
                    let p = point(k);
                    let inside = |axis: Axis, [before, after]: [f64; 2]| {
                        (-before..=after).contains(&(p - axis.centre).dot(axis.unit / m))
                    };
                    let measured = shared.filter(|&(x, y)| inside(a, x) && inside(b, y))
                        .map(|_| [first.road, second.road]);
                    (!wide || site.roads.toll_slabs.contains(p)) && clear(site, &obstacles, &near, p, m, measured)
                }).last() else { continue };
                if last < 38 { continue; }
                let mut line = vec![start];
                for i in 1..path.len() - 1 {
                    if geom::length(&path[..=i]) < station(last) - 0.1 * m { line.push(path[i]); }
                }
                line.push(point(last));
                let (lat, lon) = site.inputs.frame.unproject(line[0]);
                let id = Id::derived("toll_median", lat, lon);
                let reserved = geom::stroke(&line, 0.7 * m, geom::Cap::Butt);
                site.keep.area(reserved.0.iter().flat_map(|p| &p.rings), u32::MAX - out.len() as u32);
                for (thickness, height) in [(0.58, 0.22), (0.3, 0.86)] {
                    out.push(Barrier { id, line: line.clone(), material: Material::Concrete, thickness, height, tops: vec![] });
                }
            }
        }
    }
    out
}
