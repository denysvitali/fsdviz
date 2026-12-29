//! Low concrete dividers in a common highway opening.
use super::{block, mesh, Builder, Local, Material, Meshes, Surface};
use map_core::{geom, Environment, Geometry, Inputs, Road, Roads, Structure, P};

fn strip(out: &mut Builder, local: &Local, line: &[P], a: &Road, b: &Road, height: impl Fn(P) -> f64) {
    for part in local.shape().clip(line, true) {
        for w in part.windows(2) {
            let ends = [w[0], w[1]];
            let Some(along) = (w[1] - w[0]).try_normalize() else { continue };
            // Reserve three clear metres at each lane axis, including
            // on a bend where the middle of the chord cuts the corner.
            if [ends[0], ends[0].midpoint(ends[1]), ends[1]].iter().any(|&p|
                geom::project(&a.line, p).1.min(geom::project(&b.line, p).1) < 1.71) { continue; }
            let floor = ends.map(&height);
            let step = floor.map(|z| z + 0.24);
            block(out, local, ends, along.perp() * 0.20, floor.map(|z| z - 0.06), step, 0);
            block(out, local, ends, along.perp() * 0.13, step, floor.map(|z| z + 0.78), 0);
        }
    }
}

/// Opposing single lanes have one low divider inside the common roof.
/// Only its first road builds the divider. Sample both ways in travel
/// order, independently of the direction the deck was assembled in.
pub(super) fn inside(out: &mut Builder, local: &Local, deck: &super::Deck, roads: &Roads) {
    for &[i, j] in &roads.shared_bores {
        if !deck.roads.contains(&i) { continue; }
        let (a, b) = (&roads.roads[i], &roads.roads[j]);
        if a.lanes != 1 || b.lanes != 1 { continue; }
        let (x, y) = (geom::length(&a.line), geom::length(&b.line));
        let n = (x.max(y) / 2.).ceil() as usize;
        let line: Vec<_> = (0..=n).filter_map(|k| {
            let t = k as f64 / n as f64;
            Some(geom::at(&a.line, x * t)?.0.midpoint(geom::at(&b.line, y * (1. - t))?.0))
        }).collect();
        strip(out, local, &line, a, b, |p| deck.height(p));
    }
}

/// A divider can follow a matched pair of single lanes out of the
/// tunnel. Stop at the first fork or change of use, even on the same way.
fn continuation<'a>(inputs: &Inputs, roads: &'a Roads, tube: &Road, exit: bool) -> Option<&'a Road> {
    let node = if exit { tube.to } else { tube.from };
    let mut other = roads.roads.iter().filter(|r| !std::ptr::eq(*r, tube) && (r.from == node || r.to == node));
    let r = other.next()?;
    if other.next().is_some() || (r.from == node) != exit || !r.oneway || r.lanes != 1
        || r.structure != Structure::Ground || r.class != tube.class || r.unpaved || r.roundabout
        || r.left.sidewalk + r.left.cycle > 0. { return None; }
    let f = inputs.features.iter().find(|f| f.id == r.id)?;
    let tunnel = inputs.features.iter().find(|f| f.id == tube.id)?;
    (f.tag("ref") == tunnel.tag("ref") && !f.is("divider", "no") && !f.is("dual_carriageway", "yes")
        && f.tag("placement").is_none_or(|s| s == "left_of:1")
        && f.tag("placement:start").is_none() && f.tag("placement:end").is_none()).then_some(r)
}

/// Only infer the immediate throat of a known opening. Beyond that,
/// aligned one-way roads alone cannot tell us whether there is a wall.
const REACH: f64 = 40.;

pub fn approaches(meshes: &mut Meshes, local: &Local, surface: &Surface, inputs: &Inputs, roads: &Roads, env: &Environment) {
    for &[i, j] in &roads.shared_bores {
        for (exit, entry) in [(i, j), (j, i)] {
            let tube = &roads.roads[exit];
            let mouth = *tube.line.last().unwrap();
            if !geom::overlaps([mouth - (REACH + 4.), mouth + (REACH + 4.)], local.bounds) { continue; }
            let Some(a) = continuation(inputs, roads, tube, true) else { continue };
            let Some(b) = continuation(inputs, roads, &roads.roads[entry], false) else { continue };
            if a.layer != b.layer || !inputs.features.iter().any(|f| {
                (f.id == a.id || f.id == b.id) && f.is("placement", "left_of:1")
            }) { continue; }
            let conflicts: Vec<_> = roads.roads.iter().filter(|r| {
                !std::ptr::eq(*r, a) && !std::ptr::eq(*r, b) && r.structure == Structure::Ground
                    && r.layer == a.layer && geom::project(&r.line, mouth).1 < REACH + 5. + r.width * 0.5
            }).collect();
            // Gates and rails centred on the pavement may be omitted by
            // the scenery pass. Respect their original footprints too.
            let mut barriers: Vec<_> = inputs.features.iter().filter_map(|f| {
                if !matches!(f.tag("barrier"), Some("gate" | "lift_gate" | "swing_gate" | "guard_rail" | "bollard")) {
                    return None;
                }
                Some(match &f.geometry {
                    Geometry::Point(p) => vec![*p],
                    Geometry::Line(l) => l.iter().map(|n| n.1).collect(),
                    Geometry::Area(_) => return None,
                })
            }).collect();
            barriers.extend(env.barriers.iter().filter(|r| geom::project(&r.line, mouth).1 < REACH + 4.).map(|r| r.line.clone()));
            let mut line = vec![];
            let y = geom::length(&b.line);
            let n = REACH.min(geom::length(&a.line)).min(y).floor() as usize;
            for k in 0..=n {
                let Some((p, u)) = geom::at(&a.line, k as f64) else { break };
                let Some((q, v)) = geom::at(&b.line, y - k as f64) else { break };
                let m = p.midpoint(q);
                let distance = u.perp_dot(q - p);
                if u.dot(v) > -0.99 || u.dot(q - p).abs() > 1.2 || distance < 3.45
                    || !(-0.1..=0.9).contains(&(distance - (a.width + b.width) / 2.))
                    || conflicts.iter().any(|r| geom::project(&r.line, m).1 < r.width * 0.5 + 1.5)
                    || barriers.iter().any(|l| geom::project(l, m).1 < 2.5) { break; }
                line.push(m);
            }
            if line.len() >= 5 {
                strip(mesh(meshes, Material::Concrete), local, &line, a, b, |p| surface.ground.floor(p));
            }
        }
    }
}
