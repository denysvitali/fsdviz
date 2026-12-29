//! Overhead lines along streets and railways, and the wires that carry lamps.
use crate::crowd::Crowd;
use crate::index::{yaw, Lattice, Segments};
use crate::street::right;
use crate::tags::{hidden, one_of, yes};
use crate::{prop, Site, CLEAR};
use map_core::geom::{at, offset, project, simplify};
use map_core::{Evidence, Feature, Geometry, Material, Model, Platform, Structure, Wire, WireBase, WireKind, P};
mod poles;

/// Above the rails, or the road.
const CONTACT: f64 = 5.5;
const MAST: f64 = 8.;
/// Of a mast from the middle of a track, at least.
const TRACK: f64 = 1.9;
/// Cells along a unit's edge that hold one support at most, about 27 m each.
const CELLS: i64 = 64;

/// The nearest wall from `p` along `d`, and how high up a wire can end there.
pub fn wall(site: &Site, p: P, d: P, reach: f64) -> Option<(P, f64)> {
    let far = (1..=(reach / 0.25) as i32).map(|i| f64::from(i) * 0.25).find(|&s| site.solids.contains(p + d * s))?;
    let i = site.solids.containing(p + d * far).into_iter().find(|&i| site.buildings[i as usize].min_height < 4. && site.buildings[i as usize].height > 7.)?;
    let b = &site.buildings[i as usize];
    Some((p + d * (far - 0.1), (b.height - b.roof_height - 0.8).min(9.)))
}

/// Where a mast can stand from `p` along `d`.
fn mast(site: &Site, tracks: &Segments, crowd: &Crowd, p: P, d: P) -> Option<P> {
    (6..=60).map(|i| p + d * (f64::from(i) * 0.25)).take_while(|&q| !site.solids.contains(q))
        .find(|&q| site.free(q, CLEAR, 0.25, MAST) && tracks.nearest(q, TRACK).is_none() && crowd.room(q, 0.25))
}

/// Contact wires along one way, and what they follow.
struct Run {
    /// The middle of the track or road.
    axis: Vec<P>,
    wires: Vec<Vec<P>>,
}

fn runs<'a>(site: &Site<'a>, railway: bool) -> Vec<(&'a Feature, Run)> {
    let near = |line: &[P]| { let [lo, hi] = map_core::geom::bounds(line); lo.max(-hi).max_element() < site.half + 60. };
    site.inputs.features.iter().filter_map(|f| {
        let Geometry::Line(nodes) = &f.geometry else { return None };
        if nodes.len() < 2 { return None; }
        if railway {
            if !one_of(f, "railway", &["rail", "light_rail", "narrow_gauge"]) || !f.is("electrified", "contact_line")
                || hidden(f) || yes(f, "tunnel") || yes(f, "covered") || one_of(f, "service", &["yard", "spur", "siding"]) { return None; }
        } else if !f.is("railway", "tram") && f.tag("trolley_wire").is_none() { return None; }
        let axis: Vec<P> = nodes.iter().map(|n| n.1).collect();
        if !near(&axis) || f.tag("tunnel").is_some_and(|t| t != "no" && t != "building_passage") { return None; }
        if railway || f.is("railway", "tram") {
            if one_of(f, "electrified", &["no", "rail", "ground-level_power_supply"]) || one_of(f, "service", &["yard"]) { return None; }
            return Some((f, Run { wires: vec![axis.clone()], axis }));
        }
        let ways = match f.tag("trolley_wire")? { "forward" => [true, false], "backward" => [false, true], "no" => return None, _ => [true, true] };
        let road = site.roads.roads.iter().find(|r| r.id == f.id)?;
        // The kerb lane, two wires above each.
        let lane = |i: usize| road.carriageway()[i].abs() - (road.width / f64::from(road.lanes.max(1))).clamp(2.6, 3.6) / 2.;
        let mut middles = vec![];
        if road.oneway { middles.push(-lane(1)); } else {
            if ways[0] { middles.push(-lane(1)); }
            if ways[1] { middles.push(lane(0)); }
        }
        let wires = middles.iter().flat_map(|m| [m - 0.3, m + 0.3]).map(|by| offset(&axis, by)).filter(|l| l.len() > 1).collect();
        Some((f, Run { axis, wires }))
    }).collect()
}

/// Straight for 20 m at most, so that it follows the street up and down.
fn pieces(line: &[P]) -> Vec<P> {
    let line = simplify(line, 0.04);
    let mut out = vec![line[0]];
    for w in line.windows(2) {
        let n = (w[0].distance(w[1]) / 20.).ceil().max(1.);
        out.extend((1..=n as u32).map(|i| w[0].lerp(w[1], f64::from(i) / n)));
    }
    out
}

pub fn build(site: &Site, crowd: &mut Crowd, platforms: &[Platform]) -> Vec<Wire> {
    let mut out = vec![];
    poles::build(site, crowd, &mut out);
    for railway in [false, true] {
        let runs = runs(site, railway);
        if !runs.is_empty() { connect(site, crowd, platforms, &runs, railway, &mut out); }
    }
    out
}

// Separate the two networks. A tram crossing a station must not carry the
// railway's contact wires, nor hang them from the nearest house.
fn connect(site: &Site, crowd: &mut Crowd, platforms: &[Platform], runs: &[(&Feature, Run)], railway: bool, out: &mut Vec<Wire>) {
    let (mut axes, mut contacts) = (Segments::new(&site.inputs.frame), Segments::new(&site.inputs.frame));
    for (i, (f, run)) in runs.iter().enumerate() {
        let bridge = f.tag("bridge").is_some_and(|b| b != "no");
        let base = if bridge {
            let Some((p, _)) = at(&run.axis, map_core::geom::length(&run.axis) / 2.) else { continue };
            if railway {
                let Some(span) = platforms.iter().find(|s| s.material == Material::Ballast && s.polygon.contains(p)) else { continue };
                WireBase::Span(span.top)
            } else {
                let Some(index) = site.roads.decks.iter().position(|d| d.structure == Structure::Bridge && d.outline.contains(p)) else { continue };
                WireBase::Road(index)
            }
        } else {
            axes.line(&run.axis, i as u32);
            WireBase::Ground
        };
        for wire in &run.wires {
            contacts.line(wire, i as u32);
            let points = pieces(wire);
            // Not through what the map has built over the street.
            for part in points.windows(2).collect::<Vec<_>>().chunk_by(|a, b| [a, b].iter().all(|w| !site.built((w[0] + w[1]) / 2., 0., CONTACT))) {
                if site.built((part[0][0] + part[0][1]) / 2., 0., CONTACT) { continue; }
                let line: Vec<P> = part[0][..1].iter().copied().chain(part.iter().map(|w| w[1])).collect();
                if railway {
                    out.push(Wire { heights: vec![CARRIER; line.len()], line: line.clone(), kind: WireKind::Cable, evidence: Evidence::Inferred, base });
                }
                out.push(Wire { heights: vec![CONTACT; line.len()], line, kind: WireKind::Contact, evidence: Evidence::Inferred, base });
            }
        }
    }
    let lattice = Lattice { frame: site.inputs.frame, n: if railway { CELLS / 2 } else { CELLS } };
    let half = P::splat(site.half + 20.);
    // At most one in a cell, and of two neighbours too close together only one.
    let candidate = |x: i64, y: i64| {
        let (q, i, _) = axes.nearest(lattice.middle(x, y), lattice.step() * 0.75)?;
        (lattice.cell(q) == (x, y)).then_some((q, i))
    };
    for (x, y) in lattice.cells([-half, half], half.x - site.inputs.frame.side / 2. + lattice.step()) {
        let Some((q, i)) = candidate(x, y) else { continue };
        let rank = |x, y| lattice.seed(x, y);
        let close = (-1..=1).flat_map(|dy| (-1..=1).map(move |dx| (x + dx, y + dy))).filter(|c| *c != (x, y))
            .any(|(a, b)| rank(a, b) < rank(x, y) && candidate(a, b).is_some_and(|c| c.0.distance(q) < lattice.step() * 0.52));
        if close || site.keep.within(q, 0.5) { continue; }
        let Some((_, along)) = at(&runs[i as usize].1.axis, project(&runs[i as usize].1.axis, q).0) else { continue };
        if railway { cantilever(site, &axes, crowd, q, along, out); }
        else { support(site, &axes, &contacts, crowd, q, along, out); }
    }
}

/// Measured upwards from the rail bed, in metres.
const CARRIER: f64 = 6.85;

/// A braced arm over one track. On a pair the poles go on the two
/// outsides, never between trains. Only plant them on solid ground.
fn cantilever(site: &Site, axes: &Segments, crowd: &mut Crowd, q: P, along: P, out: &mut Vec<Wire>) {
    let side = along.perp();
    let other = [side, -side].into_iter().find_map(|d| axes.nearest(q + d * 4.4, 1.25).map(|(p, _, _)| (p, d)));
    let mut stand = |at: P, d: P| {
        let level = site.ground.floor(at);
        let Some(p) = (10..=17).map(|i| at + d * (f64::from(i) * 0.25)).find(|&p| {
            axes.nearest(p, 2.45).is_none() && site.free(p, CLEAR, 0.3, MAST) && crowd.room(p, 0.35)
                && !matches!(site.land.at(p), Some(Material::Rail | Material::Ballast))
                && (site.ground.floor(p) - level).abs() < 1.5
        }) else { return false };
        if site.built(at.lerp(p, 0.5), 0.1, MAST) { return false; }
        let base = site.ground.floor(p);
        crowd.add(prop(Model::Mast, p, yaw(-d), [MAST + level - base, 0.32], Evidence::Procedural));
        let mut arm = |kind, a, ha, b, hb| out.push(Wire {
            kind, line: vec![a, b], heights: vec![level + ha - site.ground.floor(a), level + hb - site.ground.floor(b)],
            evidence: Evidence::Procedural, base: WireBase::Ground,
        });
        arm(WireKind::Arm, p, CARRIER + 0.08, at - d * 0.35, CARRIER + 0.08);
        arm(WireKind::Arm, p, CONTACT - 0.15, at + d * 0.6, CARRIER + 0.08);
        arm(WireKind::Cable, at + d * 0.04, CARRIER + 0.08, at, CONTACT);
        true
    };
    if let Some((p, d)) = other {
        stand(q, -d);
        stand(p, d);
    } else if !stand(q, side) {
        stand(q, -side);
    }
}

/// A wire across the street that holds the contact wires, between walls or
/// masts, or an arm from the only mast there is room for.
fn support(site: &Site, axes: &Segments, contacts: &Segments, crowd: &mut Crowd, q: P, along: P, out: &mut Vec<Wire>) {
    let ends = [right(along), -right(along)].map(|d| {
        if let Some((p, h)) = wall(site, q, d, 14.).filter(|w| w.1 > 6.3) { return Some((p, h.min(MAST), false)); }
        mast(site, axes, crowd, q, d).map(|p| (p, MAST - 0.4, true))
    });
    let near = |e: &Option<(P, f64, bool)>| e.map_or(f64::INFINITY, |e| e.0.distance(q));
    let (first, second) = if near(&ends[0]) <= near(&ends[1]) { (ends[0], ends[1]) } else { (ends[1], ends[0]) };
    let Some(first) = first else { return };
    // A wall on one side alone has nothing to pull against.
    if second.is_none() && !first.2 { return; }
    for e in [Some(first), second].into_iter().flatten().filter(|e| e.2) {
        crowd.add(prop(Model::Mast, e.0, yaw((q - e.0).normalize_or(P::Y)), [MAST, 0.28], Evidence::Procedural));
    }
    let last = second.map_or_else(|| {
        // As far as the last wire above this side.
        let d = (q - first.0).normalize_or_zero();
        let beyond = (0..16).map(|i| q + d * (f64::from(i) * 0.25)).filter(|&p| contacts.nearest(p, 0.2).is_some()).next_back().unwrap_or(q);
        (beyond + d * 0.3, CONTACT + 0.25, false)
    }, |e| e);
    let length = first.0.distance(last.0);
    let mut points: Vec<(P, f64)> = vec![(first.0, first.1)];
    let mut held = f64::NEG_INFINITY;
    for i in 1..(length / 0.25) as i32 {
        let s = f64::from(i) * 0.25;
        let Some((p, _, d)) = contacts.nearest(first.0.lerp(last.0, s / length), 0.3) else { continue };
        if d < 0.3 && s - held > 1. {
            points.push((first.0.lerp(last.0, first.0.distance(p) / length), CONTACT + 0.12));
            held = s;
        }
    }
    points.push((last.0, last.1));
    let (line, heights) = points.into_iter().unzip();
    out.push(Wire { line, heights, kind: WireKind::Cable, evidence: Evidence::Procedural, base: WireBase::Ground });
}

/// Between the houses on both sides of `p`, if there are any near enough.
pub fn between_walls(site: &Site, p: P, along: P, reach: f64) -> Option<[(P, f64); 2]> {
    Some([wall(site, p, right(along), reach)?, wall(site, p, -right(along), reach)?])
}

/// The wire a lamp hangs from.
pub fn hanger([a, b]: [(P, f64); 2], p: P, height: f64) -> Wire {
    let middle = a.0.lerp(b.0, a.0.distance(p) / a.0.distance(b.0).max(1e-6));
    Wire { line: vec![a.0, middle, b.0], heights: vec![a.1.min(height + 1.2), height, b.1.min(height + 1.2)], kind: WireKind::Cable, evidence: Evidence::Procedural, base: WireBase::Ground }
}
