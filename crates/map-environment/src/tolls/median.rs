//! The highway rails stop before a toll bank. Where opposing banks
//! leave a continuous gap, separate them up to the first opening.
use super::{hidden, yes, Axis, Site};
use crate::index::Segments;
use map_core::{geom, Barrier, Geometry, Id, Material, P};

/// Cover the half-metre between successive samples including the base
/// of a concrete divider. Check against the full road and its flare.
fn clear(site: &Site, other: &Segments, roads: &[u32], p: P, m: f64) -> bool {
    let radius = 0.44 * m;
    if site.keep.within(p, radius) || site.built(p, radius, 1.) || site.wet.within(p, radius)
        || site.walks.within(p, radius) || other.nearest(p, 1.5 * m).is_some()
        || (site.ground.floor(p) - site.ground.at(p)).abs() > 0.1 { return false; }
    if site.roads.toll_fans.iter().any(|f| {
        let margin = if f.outer_islands { 1.51 * m } else { f.pitch / 2. };
        f.paths().any(|path| geom::project(&path, p).1 < margin + radius)
    }) { return false; }
    for &i in roads {
        let r = site.road(i);
        let (s, d) = geom::project(&r.line, p);
        let flare = site.roads.toll_tapers.get(&(i as usize)).map_or(0., |t| {
            t.extra(s / geom::length(&r.line).max(0.01))
        });
        if d < r.width / 2. + flare + radius { return false; }
    }
    true
}

pub(super) fn build(site: &mut Site, edges: &[(u32, Axis, bool)]) -> Vec<Barrier> {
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
    for (i, &(roof, a, measured)) in edges.iter().enumerate() {
        let m = a.unit.length();
        for &(_, b, facing) in edges[i + 1..].iter().filter(|e| e.0 == roof) {
            // Only the two facing, left-hand edges of one-way banks.
            if a.unit.dot(b.unit) > -0.985 * m * m { continue; }
            let delta = (b.centre - a.centre) / m;
            let along = (a.unit - b.unit).normalize();
            let gap = along.perp_dot(delta);
            let shared = measured && facing && gap.abs() < 0.1;
            let centre = (a.centre + b.centre) / 2.;
            let wide = gap > 6. && gap <= 10. && site.roads.toll_slabs.contains(centre);
            if !(shared || wide || (1. ..=6.).contains(&gap)) || along.dot(delta).abs() > 6. { continue; }
            if !site.buildings[roof as usize].polygon.contains(centre) { continue; }
            let near = site.lines.around([centre - 145. * m, centre + 145. * m]);
            for sign in [-1., 1.] {
                // Start beyond the islands and stop at the first side
                // road, mapped barrier, crossing, or converging lane.
                let point = |k| centre + along * (sign * m * f64::from(k) * 0.5);
                let Some(last) = (14..=144).take_while(|&k| {
                    (!wide || site.roads.toll_slabs.contains(point(k))) && clear(site, &obstacles, &near, point(k), m)
                }).last() else { continue };
                if last < 38 { continue; }
                let line = vec![point(14), point(last)];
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
