//! Signals, signs, benches and whatever else stands beside a road, and barriers.
use crate::index::{stations, yaw, Points, Segments};
use crate::tags::{direction, hidden, length, one_of, yes};
use crate::{edges, prop, Site, CLEAR};
use map_core::geom::{at, project, simplify, slice};
use map_core::{Barrier, Evidence, Feature, Geometry, Material, Model, Prop, Road, Structure, P};

pub fn props(site: &Site) -> Vec<Prop> {
    let mut out = vec![];
    signals(site, &mut out);
    crossing_signs(site, &mut out);
    furniture(site, &mut out);
    out
}

/// Clockwise from the direction of travel.
pub fn right(d: P) -> P {
    -d.perp()
}

/// A post for drivers who go `sign` (1 or -1) along the road, on their right
/// before a station. Moves back until there is room.
fn post(site: &Site, road: &Road, station: f64, sign: f64, height: f64) -> Option<(P, P)> {
    (0..6).find_map(|i| {
        let s = station - sign * f64::from(i);
        if s < 0. || s > map_core::geom::length(&road.line) { return None; }
        let (p, along) = at(&road.line, s)?;
        let d = along * sign;
        let q = site.beside(p + right(d) * (road.width / 2. + CLEAR + 0.1), CLEAR, 1.6)?;
        site.free(q, CLEAR - 0.01, 0.25, height).then_some((q, d))
    })
}

fn directions(road: &Road) -> &'static [f64] {
    if road.oneway { &[1.] } else { &[1., -1.] }
}

pub fn is_street(road: &Road) -> bool {
    road.structure == Structure::Ground && !matches!(road.class.as_str(), "footway" | "path" | "cycleway" | "steps" | "track" | "pedestrian" | "bridleway" | "corridor")
}

/// Where people cross, sorted so that what gives way to what is the same in
/// every unit.
fn crossings<'a>(site: &'a Site) -> Vec<(&'a map_core::Site, &'a Road)> {
    let mut all: Vec<_> = site.roads.sites.iter().filter_map(|s| Some((s, site.roads.roads.get(s.road)?))).filter(|s| is_street(s.1)).collect();
    all.sort_by_key(|s| s.0.id);
    all
}

fn signals(site: &Site, out: &mut Vec<Prop>) {
    let mut placed: Vec<P> = vec![];
    let mut seen = Points::default();
    let mut add = |found: Option<(P, P)>| {
        let Some((p, d)) = found else { return };
        if seen.within(p, 12.).any(|(_, i)| placed[i as usize].dot(d) > 0.6) { return; }
        seen.push(p, placed.len() as u32);
        placed.push(d);
        out.push(prop(Model::TrafficLight, p, yaw(-d), [3.4, 0.4], Evidence::Inferred));
    };
    for (s, road) in crossings(site).into_iter().filter(|s| s.0.signals) {
        for &sign in directions(road) { add(post(site, road, s.station - sign * 3., sign, 3.4)); }
    }
    for f in &site.inputs.features {
        let Geometry::Point(p) = f.geometry else { continue };
        if !f.is("highway", "traffic_signals") { continue; }
        // Each road once, whichever of its segments is nearest.
        let mut near: Vec<u32> = site.lines.around([p - 1., p + 1.]);
        near.retain(|&i| is_street(site.road(i)) && project(&site.road(i).line, p).1 < 0.6);
        near.sort_by_key(|&i| (site.road(i).id, site.road(i).from, site.road(i).to));
        let junction = near.len() > 2;
        for i in near {
            let road = site.road(i);
            let (station, _) = project(&road.line, p);
            let total = map_core::geom::length(&road.line);
            for &sign in directions(road) {
                let before = if sign > 0. { station } else { total - station };
                // At a junction only those who drive towards it.
                if before < 1. { continue; }
                let meant = match f.tag("traffic_signals:direction").or_else(|| f.tag("direction")) {
                    _ if junction || road.oneway || f.is("crossing", "traffic_signals") => true,
                    Some("forward") => sign > 0.,
                    Some("backward") => sign < 0.,
                    // On the way to the nearer junction.
                    _ => total - before <= before,
                };
                if meant { add(post(site, road, station - sign * if junction { 5. } else { 1. }, sign, 3.4)); }
            }
        }
    }
}

fn crossing_signs(site: &Site, out: &mut Vec<Prop>) {
    for (s, road) in crossings(site).into_iter().filter(|s| s.0.zebra && !s.0.signals) {
        for &sign in directions(road) {
            if let Some((p, d)) = post(site, road, s.station - sign * 3., sign, 2.6) {
                out.push(prop(Model::SignCrossing, p, yaw(-d), [2.6, 0.6], Evidence::Inferred));
            }
        }
    }
}

/// A point feature, or the middle of an area.
fn place(f: &Feature) -> Option<P> {
    match &f.geometry {
        Geometry::Point(p) => Some(*p),
        Geometry::Area(a) => Some(a.centroid()),
        Geometry::Line(_) => None,
    }
}

/// Whether a wide thing that looks along `d` fits between its ends.
fn fits(site: &Site, p: P, d: P, width: f64, depth: f64, height: f64) -> bool {
    [-0.5, 0., 0.5].iter().all(|t| site.free(p + d.perp() * width * *t, CLEAR.max(depth / 2. + 0.2), depth / 2., height))
}

fn furniture(site: &Site, out: &mut Vec<Prop>) {
    let mut shelters = Points::default();
    let features = &site.inputs.features;
    // Mapped shelters first: a stop next to one means the same.
    let shelter = |f: &Feature| f.is("amenity", "shelter") && f.is("shelter_type", "public_transport");
    let stop = |f: &Feature| yes(f, "shelter") && (f.is("highway", "bus_stop") || f.is("public_transport", "platform"));
    for f in features.iter().filter(|f| shelter(f)).chain(features.iter().filter(|f| stop(f))) {
        let Some(p) = place(f).filter(|_| !hidden(f)) else { continue };
        // A drawn shelter roof can be several metres along the platform
        // from the stop sign. Count it even though it needs no prop.
        if site.solids.containing(p).into_iter().any(|i| {
            let b = &site.buildings[i as usize];
            b.usage == "roof" || b.id == f.id
        }) {
            if shelter(f) { shelters.push(p, 0); }
            continue;
        }
        let Some(q) = site.beside(p, 1.6, 3.5) else { continue };
        // A shelter across the carriageway serves the opposite direction.
        if shelters.within(q, 14.).any(|(other, _)| !site.asphalt.contains(q.midpoint(other))) { continue; }
        let d = f.tag("direction").and_then(direction).map(|a| P::new(a.sin(), a.cos())).or_else(|| site.to_road(q, 25.));
        let Some(d) = d.filter(|&d| fits(site, q, d, 3.2, 1.4, 2.5)) else { continue };
        shelters.push(q, 0);
        out.push(prop(Model::BusShelter, q, yaw(d), [2.5, 3.2], f.evidence));
    }
    for f in features {
        if hidden(f) { continue; }
        if f.is("amenity", "bicycle_parking") && !one_of(f, "bicycle_parking", &["building", "shed", "lockers", "multi-storey", "underground"]) {
            racks(site, f, out);
            continue;
        }
        if f.is("barrier", "bollard") {
            if let Geometry::Line(nodes) = &f.geometry {
                let line: Vec<P> = nodes.iter().map(|n| n.1).collect();
                for s in stations(&site.inputs.frame, &line, 1.8) {
                    if let Some((p, d)) = at(&line, s).filter(|a| site.free(a.0, CLEAR, 0.1, 0.9)) {
                        out.push(prop(Model::Bollard, p, yaw(d.perp()), [0.9, 0.16], Evidence::Inferred));
                    }
                }
                continue;
            }
        }
        let Geometry::Point(p) = f.geometry else { continue };
        let known = f.tag("direction").and_then(direction).map(|a| P::new(a.sin(), a.cos()));
        if f.is("barrier", "bollard") {
            if let Some(q) = site.beside(p, CLEAR, 0.8).filter(|&q| site.free(q, CLEAR - 0.01, 0.1, 0.9)) {
                out.push(prop(Model::Bollard, q, 0., [length(f, "height").unwrap_or(0.9).min(1.5), 0.16], f.evidence));
            }
        } else if f.is("amenity", "bench") {
            // Towards the water if there is any to look at, else the path.
            let view = || site.wet.nearest(p, 25.).filter(|w| w.2 > 0.5).and_then(|w| (w.0 - p).try_normalize());
            let d = known.or_else(view).or_else(|| site.to_road(p, 60.)).unwrap_or(P::Y);
            let q = site.beside(p, 0.9, 1.5).filter(|&q| fits(site, q, d, 1.7, 0.6, 0.9));
            if let Some(q) = q { out.push(prop(Model::Bench, q, yaw(d), [0.85, 1.7], f.evidence)); }
        }
    }
}

/// Stands in rows along the longer side of a mapped area, or one at a point.
fn racks(site: &Site, f: &Feature, out: &mut Vec<Prop>) {
    let capacity = f.tag("capacity").and_then(|c| c.parse::<f64>().ok()).filter(|c| (1.0..500.).contains(c));
    let mut add = |p: P, d: P, width: f64, evidence| {
        if fits(site, p, d, width, 1., 1.) { out.push(prop(Model::BicycleRack, p, yaw(d), [0.85, width], evidence)); }
    };
    match &f.geometry {
        Geometry::Point(p) => {
            let width = (capacity.unwrap_or(8.) * 0.4).clamp(1., 6.);
            if let Some(q) = site.beside(*p, 1.2, 1.5) { add(q, site.to_road(q, 40.).unwrap_or(P::Y), width, f.evidence); }
        }
        Geometry::Area(a) if a.area() > 2. && a.area() < 600. => {
            let ring = &a.rings[0];
            let edge = |i: usize| ring[(i + 1) % ring.len()] - ring[i];
            let Some(along) = (0..ring.len()).map(edge).max_by(|a, b| a.length().total_cmp(&b.length())).and_then(P::try_normalize) else { return };
            let turned: Vec<P> = ring.iter().map(|p| P::new((p - ring[0]).dot(along), (p - ring[0]).dot(along.perp()))).collect();
            let [lo, hi] = map_core::geom::bounds(&turned);
            let size = hi - lo;
            if size.x < 1.2 { return; }
            let columns = (size.x / 3.).floor().clamp(1., 30.);
            let rows = (size.y / 3.4).floor().clamp(1., 6.);
            let width = (size.x / columns - 0.4).min(2.8);
            for r in 0..rows as u32 {
                for c in 0..columns as u32 {
                    let q = lo + size * P::new((f64::from(c) + 0.5) / columns, (f64::from(r) + 0.5) / rows);
                    let p = ring[0] + along * q.x + along.perp() * q.y;
                    if a.contains(p) { add(p, along.perp(), width, Evidence::Inferred); }
                }
            }
        }
        _ => {}
    }
}

/// Explicit acoustic screen tags shared by placement and the mesh builder.
/// Some ways have just the wall subtype. A gate in such a wall can carry
/// the same subtype, and a noise tag on a road doesn't locate a screen.
pub fn is_noise_screen(f: &Feature) -> bool {
    let acoustic = |key| one_of(f, key, &["noise_barrier", "sound_barrier", "noise_wall", "sound_wall", "noise_protection", "acoustic_barrier"]);
    if acoustic("barrier") { return true; }
    match f.tag("barrier") {
        None => acoustic("wall") && f.tag("highway").is_none() && f.tag("railway").is_none() && !yes(f, "building"),
        Some("wall" | "retaining_wall" | "jersey_barrier" | "fence" | "yes") => {
            acoustic("wall") || f.is("noise_barrier", "yes") || f.is("man_made", "noise_reduction")
                || f.is("barrier", "fence") && acoustic("fence_type")
        }
        _ => false,
    }
}

pub(super) fn is_gate(f: &Feature) -> bool {
    (yes(f, "entrance") || yes(f, "door") || one_of(f, "barrier", &[
        "entrance", "gate", "lift_gate", "swing_gate", "sliding_gate", "kissing_gate", "wicket_gate", "stile", "cycle_barrier", "sally_port", "door",
    ])) && !hidden(f) && !yes(f, "bridge") && !f.is("location", "bridge")
}

fn lines(f: &Feature) -> Vec<Vec<P>> {
    match &f.geometry {
        Geometry::Line(nodes) => vec![nodes.iter().map(|n| n.1).collect()],
        Geometry::Area(a) => a.rings.iter().map(|r| r.iter().chain(r.first()).copied().collect()).collect(),
        Geometry::Point(_) => vec![],
    }
}

/// A wall or rail drawn along the screen would duplicate it. Check both
/// sides of the sample so features can still meet at a corner or a joint.
pub(super) fn coincides(screens: Option<&Segments>, p: P, along: P) -> bool {
    screens.is_some_and(|walls| [-0.3, 0.3].iter().all(|s| walls.nearest(p + along * *s, 0.12).is_some()))
}

mod screens {
    use super::*;
    use map_core::geom::{self, stroke, Cap};

    /// Maximum spacing of checks along the wall and the most a mapped
    /// screen may move, one typical paved motorway shoulder in true metres.
    const STEP: f64 = 0.4;
    const SHIFT: f64 = 2.5;

    /// Gates, and paths like unpaved tracks and flights of steps which
    /// aren't in the road stage's sidewalks. Only build this with screens.
    struct Openings {
        gates: Points,
        paths: Segments,
    }

    impl Openings {
        fn new(site: &Site, [lo, hi]: [P; 2]) -> Self {
            let mut out = Self { gates: Points::default(), paths: Segments::new(&site.inputs.frame) };
            for (i, f) in site.inputs.features.iter().enumerate() {
                if let Geometry::Point(p) = f.geometry {
                    if is_gate(f) { out.gates.push(p, i as u32); }
                    continue;
                }
                let Geometry::Line(nodes) = &f.geometry else { continue };
                let width = if is_gate(f) {
                    0.1
                } else if let Some((_, w)) = crate::land::path(f) {
                    w
                } else if !hidden(f) && !yes(f, "bridge") && (f.is("footway", "crossing") || f.is("cycleway", "crossing")) {
                    length(f, "width").unwrap_or(2.).clamp(0.8, 12.)
                } else {
                    continue;
                };
                let pad = P::splat(width / 2. + SHIFT + 2.);
                if !geom::overlaps([lo - pad, hi + pad], geom::bounds(nodes.iter().map(|n| &n.1))) { continue; }
                let line: Vec<_> = nodes.iter().map(|n| n.1).collect();
                let shape = stroke(&line, width, Cap::Butt);
                out.paths.area(shape.0.iter().flat_map(|p| &p.rings), i as u32);
            }
            out
        }

        /// Only gates actually on the mapped line. Use the original
        /// station even where the asphalt has pushed the screen out.
        fn gate(&self, site: &Site, line: &[P], p: P, m: f64) -> bool {
            self.gates.within(p, 6.5 * m).any(|(q, i)| {
                let f = &site.inputs.features[i as usize];
                let width = length(f, "width").unwrap_or(if one_of(f, "barrier", &["gate", "lift_gate", "swing_gate", "sliding_gate"]) { 3. } else { 1.5 });
                q.distance(p) < (width.min(12.) + STEP) * 0.5 * m && project(line, q).1 < 0.1 * m
            })
        }
    }

    /// Where a screen runs in the extra asphalt outside the moving lanes,
    /// keep it just clear of that edge. Never go through a lane, round a
    /// corner at a ramp, or from one level to another to make it fit.
    fn beside(site: &Site, f: &Feature, p: P, along: P, half: f64, m: f64) -> Option<P> {
        let gap = half + 0.08 * m;
        if f.evidence != Evidence::Mapped || !site.asphalt.within(p, gap) { return Some(p); }
        let mainline = |i| matches!(site.road(i).class.as_str(), "motorway" | "trunk") && !site.road(i).unpaved;
        let Some((centre, i, d)) = site.lines.nearest_of(p, 45. * m, mainline) else { return Some(p) };
        let road = site.road(i);
        if d > road.width / 2. + 5. * m { return Some(p); }
        // A screen touching the inferred lane edge can follow the shoulder.
        // Never relax a tagged or surveyed width.
        let tolerance = if road.width_evidence == Evidence::Inferred { half.min(0.1 * m) } else { 0. };
        if d + tolerance < road.width / 2. { return None; }
        let out = (p - centre).try_normalize()?;
        if out.dot(along).abs() > 0.25 { return None; }
        // A parallel frontage road can be closer. Do not let a ramp or
        // another carriageway supply the shoulder.
        if let Some((_, j, near)) = site.lines.nearest(p, d) {
            let other = site.road(j);
            if near < other.width / 2. || other.class.ends_with("_link") { return None; }
        }
        let (edge, _, distance) = site.asphalt.nearest(p, SHIFT * m)?;
        let q = if distance > 0.001 && !site.asphalt.contains(p) {
            // Already outside. Make just enough room for the panel's
            // thickness, even between two parallel streets.
            let normal = (p - edge) / distance;
            if normal.dot(along).abs() > 0.25 { return Some(p); }
            edge + normal * gap
        } else {
            // Follow the same side through a change in lane count. The
            // nearest edge can point along the road at a width transition.
            if (edge - p).dot(out) < -0.05 * m { return None; }
            let mut by = distance + gap;
            if by > SHIFT * m { return None; }
            if site.asphalt.within(p + out * by, gap - 0.005) {
                let mut lo = by;
                by = SHIFT * m;
                if site.asphalt.within(p + out * by, gap) { return None; }
                for _ in 0..8 {
                    let mid = (lo + by) / 2.;
                    if site.asphalt.within(p + out * mid, gap) { lo = mid; } else { by = mid; }
                }
            }
            p + out * by
        };
        ((site.ground.floor(q) - site.ground.floor(p)).abs() < 0.6).then_some(q)
    }

    /// A disc enclosing both ends and corners, including simplification
    /// error. Close to an edge, use smaller discs so a parallel sidewalk
    /// can run right beside the screen. Also check the space it moved over.
    fn clear(site: &Site, openings: &Openings, [a, b]: [P; 2], from: P, half: f64, height: f64) -> bool {
        let offset = (a + b) / 2. - from;
        let shift = offset.length();
        let check = |p: P, span: f64| {
            let radius = half.hypot(span / 2.) + 0.02;
            if site.asphalt.within(p, radius) { return false; }
            let (mid, reach) = (p - offset / 2., radius + shift / 2.);
            if site.walks.within(mid, reach) || site.keep.within(mid, reach) || openings.paths.within(mid, reach) || site.built(mid, reach, height) {
                return false;
            }
            // A screen can itself be the mapped riverbank. The two lines
            // can differ by centimetres. Require a dry face on one side.
            if !site.wet.within(mid, reach) { return true; }
            if shift > 1e-6 { return false; }
            let normal = (b - a).normalize_or_zero().perp() * half.min(0.1);
            !site.wet.contains(p + normal) || !site.wet.contains(p - normal)
        };
        let length = a.distance(b);
        check((a + b) / 2., length) || (0..4).all(|i| check(a.lerp(b, (f64::from(i) + 0.5) / 4.), length / 4.))
    }

    fn place(site: &Site, openings: &Openings, f: &Feature, line: &[P], placed: &Segments, out: &mut Vec<Barrier>) {
        let height = length(f, "height").or_else(|| length(f, "est_height")).unwrap_or(3.).clamp(0.3, 25.);
        let thickness = length(f, "width").or_else(|| length(f, "thickness")).unwrap_or(0.2).clamp(0.04, 3.);
        let mut run = vec![];
        let finish = |run: &mut Vec<P>, out: &mut Vec<Barrier>| {
            if run.len() > 1 && geom::length(run) > 0.6 * site.inputs.frame.metre(run[0]) {
                out.push(Barrier { id: f.id, material: Material::Concrete, line: simplify(run, 0.01), height, thickness, tops: vec![] });
            }
            run.clear();
        };
        // Restart at each source vertex. Even a very long segment is
        // sampled only where it can touch this unit.
        for w in line.windows(2) {
            let Some(along) = (w[1] - w[0]).try_normalize() else { continue };
            let length = w[0].distance(w[1]);
            let m = site.inputs.frame.metre(w[0]);
            let count = (length / (STEP * m)).ceil().max(1.);
            let step = length / count;
            let reach = (site.half + 10.) * std::f64::consts::SQRT_2;
            let centre = -w[0].dot(along);
            let from = ((centre - reach) / step).floor().clamp(0., count) as usize;
            let to = ((centre + reach) / step).ceil().clamp(0., count) as usize;
            if from >= to { continue; }
            let half = thickness * m / 2.;
            let at = |k| {
                let p = w[0].lerp(w[1], k as f64 / count);
                if p.abs().max_element() > site.half + 10. { return None; }
                beside(site, f, p, along, half, m)
            };
            let mut last = at(from);
            for k in from + 1..=to {
                let next = at(k);
                if let (Some(a), Some(b)) = (last, next) {
                    let p = w[0].lerp(w[1], (k as f64 - 0.5) / count);
                    if a.distance(b) < step * 1.2 && !openings.gate(site, line, p, m)
                        && ![a, b].iter().all(|&q| placed.nearest(q, 0.12 * m).is_some())
                        && !coincides(Some(placed), p, along) && clear(site, openings, [a, b], p, half, height)
                    {
                        if run.last().is_none_or(|prev: &P| prev.distance(a) > 0.001) { finish(&mut run, out); run.push(a); }
                        run.push(b);
                    }
                }
                last = next;
            }
        }
        finish(&mut run, out);
    }

    pub(super) fn build(site: &Site, out: &mut Vec<Barrier>) -> Option<Segments> {
        let mut screens: Vec<_> = site.inputs.features.iter()
            .filter(|f| is_noise_screen(f) && !hidden(f) && !yes(f, "bridge") && !f.is("location", "bridge") && !yes(f, "tunnel"))
            .flat_map(|f| lines(f).into_iter().filter(|line| line.len() > 1).map(move |line| (f, line))).collect();
        if screens.is_empty() { return None; }
        // In coincident mapping, prefer the survey and the better tags.
        screens.sort_by_key(|(f, _)| {
            let survey = matches!(f.evidence, Evidence::Surveyed | Evidence::Measured);
            let material = f.tag("material").or_else(|| f.tag("wall:material"));
            (!survey, length(f, "height").is_none(), material.is_none(), f.id)
        });
        let openings = Openings::new(site, geom::bounds(screens.iter().flat_map(|(_, line)| line)));
        let mut placed = Segments::new(&site.inputs.frame);
        for (f, line) in screens {
            let start = out.len();
            place(site, &openings, f, &line, &placed, out);
            // A coincident fence mustn't fill a gate back in.
            placed.line(&line, 0);
            for b in &out[start..] { placed.line(&b.line, 0); }
        }
        Some(placed)
    }
}

/// Material, height and thickness.
fn barrier(f: &Feature) -> Option<(Material, f64, f64)> {
    let (material, height, thickness) = match f.tag("barrier")? {
        "hedge" => (Material::Woodland, 1.4, 0.8),
        "fence" if one_of(f, "fence_type", &["wood", "split_rail", "pole"]) => (Material::Wall, 1.2, 0.06),
        "fence" => (Material::Metal, 1.4, 0.04),
        "wall" => (Material::Wall, 1.5, 0.25),
        "retaining_wall" => (Material::Concrete, 1., 0.35),
        "city_wall" => (Material::Wall, 6., 1.4),
        "guard_rail" => (Material::Metal, 0.75, 0.12),
        "jersey_barrier" => (Material::Concrete, 0.85, 0.45),
        _ => return None,
    };
    Some((material, length(f, "height").unwrap_or(height).clamp(0.3, 14.), length(f, "width").unwrap_or(thickness).clamp(0.04, 3.)))
}

pub fn barriers(site: &Site, props: &mut Vec<Prop>) -> Vec<Barrier> {
    let mut out = vec![];
    let screens = screens::build(site, &mut out);
    for f in &site.inputs.features {
        if hidden(f) || yes(f, "bridge") || yes(f, "tunnel") || is_noise_screen(f) { continue; }
        if let (true, Geometry::Area(basin)) = (f.is("amenity", "fountain"), &f.geometry) {
            // Around the water of a larger one.
            let line: Vec<P> = basin.rings[0].iter().chain(basin.rings[0].first()).copied().collect();
            if basin.area() > 6. && site.wet.within(line[0], 0.1) && line.iter().all(|&p| p.abs().max_element() < site.half + 60. && !site.asphalt.contains(p)) {
                out.push(Barrier { id: f.id, material: Material::Concrete, line, height: 0.5, thickness: 0.4, tops: vec![] });
            }
            continue;
        }
        if edges::is_railing(f) {
            edges::mapped(site, f, screens.as_ref(), props);
            continue;
        }
        let Some((material, height, thickness)) = barrier(f) else { continue };
        for line in lines(f) {
            if line.len() < 2 { continue; }
            if f.is("barrier", "retaining_wall") && edges::retaining(site, f, &line, thickness, screens.as_ref(), props, &mut out) { continue; }
            // About a metre each, from the line's own start.
            let total = map_core::geom::length(&line);
            let n = (total * site.inputs.frame.scale(line[0])).ceil().max(1.);
            let ok = |i: u32| {
                let Some((p, d)) = at(&line, (f64::from(i) + 0.5) / n * total) else { return false };
                // A rail drawn on the same line as a screen is already there.
                if coincides(screens.as_ref(), p, d) { return false; }
                p.abs().max_element() < site.half + 5. && !site.asphalt.within(p, thickness / 2. + 0.2) && !site.keep.within(p, 0.1)
                    && !site.wet.contains(p) && !site.built(p, 0., height)
            };
            let mut start = None;
            for i in 0..=n as u32 {
                let free = i < n as u32 && ok(i);
                match (free, start) {
                    (true, None) => start = Some(i),
                    (false, Some(from)) => {
                        let part = simplify(&slice(&line, f64::from(from) / n * total, f64::from(i) / n * total), 0.04);
                        if part.len() > 1 && map_core::geom::length(&part) > 0.6 { out.push(Barrier { id: f.id, material, line: part, height, thickness, tops: vec![] }); }
                        start = None;
                    }
                    _ => {}
                }
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    use map_core::geom::{self, stroke, Cap};
    use map_core::{fixture, Bore, Country, Cut, Deck, Ground, Id, Inputs, Kind, Polygon, Roads, Shape};

    fn town() -> Inputs {
        let mut inputs = fixture::town();
        inputs.features.clear();
        inputs
    }

    fn add(inputs: &mut Inputs, tags: &str, points: &[[f64; 2]]) -> Id {
        let line: Vec<_> = points.iter().map(|&[x, y]| (Id::derived("node", x, y).number(), P::new(x, y))).collect();
        let (id, geometry) = if let [(node, p)] = line[..] {
            (Id::new(Kind::OsmNode, node), Geometry::Point(p))
        } else {
            (Id::new(Kind::OsmWay, inputs.features.len() as u64 + 1), Geometry::Line(line))
        };
        let tags = tags.split_whitespace().filter_map(|t| t.split_once('=')).map(|(k, v)| (k.into(), v.into())).collect();
        inputs.features.push(Feature { id, source: 0, evidence: Evidence::Mapped, geometry, tags });
        inputs.features.sort_by_key(|f| f.id);
        id
    }

    fn barriers(inputs: &Inputs, roads: &Roads, ground: &mut Ground) -> Vec<Barrier> {
        crate::build(inputs, roads, ground).barriers
    }

    #[test]
    fn noise_screens_need_their_own_geometry_and_leave_the_gate_open() {
        let screen = |tags: &str| {
            let mut inputs = town();
            add(&mut inputs, tags, &[[0., 0.], [20., 0.]]);
            crate::is_noise_screen(&inputs.features[0])
        };
        for tags in ["barrier=wall wall=noise_barrier", "barrier=noise_barrier", "wall=noise_barrier", "barrier=sound_barrier",
            "wall=noise_protection", "barrier=retaining_wall wall=noise_barrier", "barrier=fence fence_type=sound_barrier",
            "barrier=wall noise_barrier=yes", "barrier=wall man_made=noise_reduction"] {
            assert!(screen(tags), "{tags}");
        }
        for tags in ["barrier=wall", "noise_barrier=hedge_bank", "barrier=gate wall=noise_barrier", "barrier=construction wall=noise_barrier",
            "highway=motorway noise_barrier=yes", "highway=motorway wall=noise_barrier", "barrier=no wall=noise_barrier"] {
            assert!(!screen(tags), "{tags}");
        }
    }

    #[test]
    fn screen_tags_keep_the_way_and_dimensions_once() {
        let mut inputs = town();
        let line = |y| [[0., y], [12., y]];
        let first = add(&mut inputs, "barrier=wall wall=noise_barrier height=3,75m est_height=2 width=18cm material=glass", &line(0.));
        add(&mut inputs, "barrier=noise_barrier", &[[12., 0.], [0., 0.]]);
        add(&mut inputs, "barrier=guard_rail", &line(0.));
        add(&mut inputs, "barrier=railing", &line(0.));
        let mut expected = vec![(first, 3.75, 0.18)];
        for (i, tags) in ["wall=noise_barrier", "barrier=noise_barrier", "barrier=sound_barrier", "barrier=wall wall=noise_wall",
            "wall=noise_protection", "barrier=fence fence_type=sound_barrier", "barrier=retaining_wall wall=noise_barrier"].iter().enumerate() {
            expected.push((add(&mut inputs, &format!("{tags} est_height=2.5 thickness=30cm"), &line((i + 1) as f64 * 4.)), 2.5, 0.3));
        }
        expected.push((add(&mut inputs, "barrier=wall wall=noise_barrier height=18 material=glass", &line(36.)), 18., 0.2));
        for tags in ["noise_barrier=yes", "barrier=no wall=noise_barrier", "wall=noise_barrier tunnel=yes", "barrier=noise_barrier bridge=yes", "wall=noise_barrier location=bridge",
            "wall=noise_barrier location=underground", "wall=noise_barrier level=2"] {
            add(&mut inputs, tags, &line(-8.));
        }
        let ordinary = add(&mut inputs, "barrier=wall", &line(-4.));
        let env = crate::build(&inputs, &Roads::default(), &mut Ground::new(&inputs.frame, &inputs.terrain));
        assert!(!env.props.iter().any(|p| p.model == Model::Railing));
        let all = env.barriers;
        assert_eq!(all.len(), expected.len() + 1, "{all:?}");
        assert!(all.iter().any(|b| b.id == ordinary && b.material == Material::Wall));
        for (id, height, thickness) in expected {
            let wall = all.iter().find(|b| b.id == id).unwrap();
            assert_eq!((wall.material, wall.height, wall.thickness), (Material::Concrete, height, thickness));
            assert!((geom::length(&wall.line) - 12.).abs() < 0.001);
        }
    }

    #[test]
    fn a_wall_can_form_the_riverbank_but_cannot_cross_open_water() {
        let mut inputs = town();
        let bank = [[-70., 9.247], [-12., 6.45], [83., 19.989]];
        let river = add(&mut inputs, "natural=water water=river", &bank);
        let mut ring: Vec<_> = bank.into_iter().map(P::from_array).collect();
        ring.extend([P::new(83., 40.), P::new(-70., 40.)]);
        inputs.features.iter_mut().find(|f| f.id == river).unwrap().geometry = Geometry::Area(Polygon::new(vec![ring]));
        let screen = add(&mut inputs, "barrier=wall wall=noise_barrier", &bank);
        add(&mut inputs, "barrier=noise_barrier", &[[-50., 26.], [45., 26.]]);
        let walls = barriers(&inputs, &Roads::default(), &mut Ground::new(&inputs.frame, &inputs.terrain));
        let screens: Vec<_> = walls.iter().filter(|b| b.id != river).collect();
        assert_eq!(screens.len(), 1, "{screens:?}");
        assert_eq!(screens[0].id, screen);
        for (&p, q) in screens[0].line.iter().zip(bank) { assert!(p.distance(P::from_array(q)) < 0.001); }
        assert_eq!(screens[0].line.len(), bank.len());
    }

    #[test]
    fn leave_room_for_access_and_a_close_parallel_sidewalk() {
        let mut inputs = town();
        let line = [[-40., 2.], [40., 2.]];
        let id = add(&mut inputs, "barrier=noise_barrier", &line);
        add(&mut inputs, "barrier=fence", &line);
        add(&mut inputs, "barrier=gate wall=noise_barrier", &[[-15., 2.], [-9., 2.]]);
        add(&mut inputs, "barrier=sally_port width=2", &[[12., 2.]]);
        let roads = Roads { sidewalk: Polygon::rectangle([P::new(-45., 2.16), P::new(45., 5.)]).into(), ..Roads::default() };
        let walls = barriers(&inputs, &roads, &mut Ground::new(&inputs.frame, &inputs.terrain));
        assert_eq!(walls.len(), 3, "{walls:?}");
        assert!(walls.iter().all(|b| b.id == id && stroke(&b.line, b.thickness, Cap::Butt).and(&roads.sidewalk).is_empty()));
        let distance = |x| walls.iter().map(|b| project(&b.line, P::new(x, 2.)).1).fold(f64::INFINITY, f64::min);
        assert!(distance(-12.) >= 3. && distance(12.) >= 1.);
        for x in [-40., -16., -8., 10., 14., 40.] { assert!(distance(x) < 0.001, "{x}"); }
    }

    #[test]
    fn a_screen_follows_the_shoulder_without_losing_the_ends_or_adding_a_rail() {
        for country in [Country::CH, Country::IT, Country::AT, Country::SI] {
            let mut inputs = town();
            inputs.country = country;
            add(&mut inputs, "highway=motorway lanes=2", &[[-160., 0.], [160., 0.]]);
            add(&mut inputs, "highway=motorway lanes=2", &[[160., 12.], [-160., 12.]]);
            let id = add(&mut inputs, "wall=noise_barrier", &[[-100., -8.], [-70., -5.25], [70., -5.25], [100., -8.]]);
            let lane = add(&mut inputs, "barrier=noise_barrier", &[[-100., -2.], [100., -2.]]);
            let (roads, mut ground) = map_roads::build(&inputs);
            let all = barriers(&inputs, &roads, &mut ground);
            let screens: Vec<_> = all.iter().filter(|b| b.id == id).collect();
            let [wall] = screens[..] else { panic!("{screens:?}"); };
            assert_eq!(wall.line[0], P::new(-100., -8.));
            assert_eq!(wall.line.last(), Some(&P::new(100., -8.)));
            assert!(wall.tops.is_empty() && wall.height == 3.);
            assert!(project(&wall.line, P::new(0., -6.43)).1 < 0.1);
            assert!(stroke(&wall.line, wall.thickness, Cap::Butt).and(&roads.asphalt).is_empty());
            assert!(!all.iter().any(|b| b.id == lane || b.material == Material::Metal && project(&b.line, P::new(0., -7.)).1 < 1.));
            assert!(all.iter().any(|b| b.material == Material::Metal && project(&b.line, P::new(130., -7.)).1 < 1.));
        }
    }

    #[test]
    fn a_frontage_road_leaves_room_only_without_its_sidewalk() {
        let mut inputs = town();
        add(&mut inputs, "highway=motorway lanes=2", &[[-170., 0.], [170., 0.]]);
        let side = add(&mut inputs, "highway=residential width=5 sidewalk=both", &[[-170., -9.3], [170., -9.3]]);
        let id = add(&mut inputs, "barrier=noise_barrier", &[[-120., -4.25], [-60., -5.5], [20., -5.5], [120., -6.76]]);
        let (roads, mut ground) = map_roads::build(&inputs);
        assert!(!barriers(&inputs, &roads, &mut ground).iter().any(|b| b.id == id));
        inputs.features.iter_mut().find(|f| f.id == side).unwrap().tags.insert("sidewalk".into(), "no".into());
        let (roads, mut ground) = map_roads::build(&inputs);
        let all = barriers(&inputs, &roads, &mut ground);
        let screens: Vec<_> = all.iter().filter(|b| b.id == id).collect();
        let [wall] = screens[..] else { panic!("{screens:?}"); };
        assert!((geom::length(&wall.line) - 240.).abs() < 0.05, "{wall:?}");
        assert!(wall.line.iter().all(|p| (-6.7..=-6.35).contains(&p.y)));
        assert!(stroke(&wall.line, wall.thickness, Cap::Butt).and(&roads.asphalt).is_empty());
    }

    #[test]
    fn a_lane_change_does_not_tear_a_screen_or_close_its_gate() {
        let mut inputs = town();
        add(&mut inputs, "highway=motorway lanes=2", &[[-150., 0.], [0., 0.]]);
        add(&mut inputs, "highway=motorway lanes=3", &[[0., 0.], [150., 0.]]);
        add(&mut inputs, "highway=motorway lanes=2", &[[150., 14.], [-150., 14.]]);
        add(&mut inputs, "barrier=gate width=12", &[[-85., -4.7]]);
        let id = add(&mut inputs, "wall=noise_barrier", &[[-125., -4.7], [-65., -4.7], [-5., -7.7], [120., -7.7]]);
        let (roads, mut ground) = map_roads::build(&inputs);
        let all = barriers(&inputs, &roads, &mut ground);
        let screens: Vec<_> = all.iter().filter(|b| b.id == id).collect();
        assert_eq!(screens.len(), 2, "{screens:?}");
        assert!(screens[1].line.last().unwrap().x > 119.);
        for b in all {
            assert!(project(&b.line, P::new(-85., -6.43)).1 >= 6., "{b:?}");
            if b.id == id { assert!(stroke(&b.line, b.thickness, Cap::Butt).and(&roads.asphalt).is_empty()); }
        }
    }

    #[test]
    fn gates_paths_and_a_ramp_stay_open_across_a_screen() {
        let mut inputs = town();
        add(&mut inputs, "highway=motorway lanes=2", &[[-180., 0.], [0., 0.], [180., 0.]]);
        add(&mut inputs, "highway=motorway_link", &[[0., 0.], [100., -30.]]);
        add(&mut inputs, "highway=steps width=2", &[[-30., -3.], [-30., -18.]]);
        add(&mut inputs, "highway=footway footway=sidewalk width=2", &[[80., -4.], [80., -22.]]);
        add(&mut inputs, "highway=footway footway=crossing width=3", &[[120., -4.], [120., -22.]]);
        add(&mut inputs, "barrier=gate width=5", &[[-100., -5.8]]);
        add(&mut inputs, "entrance=emergency", &[[-65., -5.8]]);
        add(&mut inputs, "barrier=gate", &[[-80., -7.]]);
        let id = add(&mut inputs, "barrier=noise_barrier", &[[-140., -5.8], [-100., -5.8], [-65., -5.8], [140., -5.8]]);
        let (roads, mut ground) = map_roads::build(&inputs);
        let all = barriers(&inputs, &roads, &mut ground);
        let screens: Vec<_> = all.iter().filter(|b| b.id == id).collect();
        let distance = |x| screens.iter().map(|b| project(&b.line, P::new(x, -6.43)).1).fold(f64::INFINITY, f64::min);
        for x in [-120., -80., -50., -12., 60., 105.] { assert!(distance(x) < 0.15, "{x} {screens:?}"); }
        for (x, gap) in [(-100., 2.5), (-65., 0.75), (-30., 1.), (22., 3.), (80., 1.), (120., 1.5)] {
            assert!(distance(x) >= gap, "{x} {screens:?}");
        }
        for wall in screens {
            let foot = stroke(&wall.line, wall.thickness, Cap::Butt);
            assert!(foot.and(&roads.asphalt).is_empty() && foot.and(&roads.sidewalk).is_empty());
        }
    }

    #[test]
    fn never_move_a_survey_or_push_a_screen_over_a_cut_or_through_a_deck() {
        let mut inputs = town();
        add(&mut inputs, "highway=motorway lanes=2", &[[-150., 0.], [150., 0.]]);
        add(&mut inputs, "barrier=noise_barrier", &[[-120., -5.6], [-80., -5.6]]);
        inputs.features.last_mut().unwrap().evidence = Evidence::Surveyed;
        let id = add(&mut inputs, "barrier=noise_barrier", &[[-70., -5.6], [120., -5.6]]);
        let (mut roads, mut ground) = map_roads::build(&inputs);
        let cut = Polygon::rectangle([P::new(-40., -6.35), P::new(0., 4.)]).into();
        let heights = ground.heights.iter().enumerate().map(|(i, &h)| (i, h - 3.)).collect();
        ground.cuts.push(Cut::new(0, cut, heights));
        let outline = Shape::from(Polygon::rectangle([P::new(40., -25.), P::new(50., 25.)]));
        roads.decks.push(Deck { structure: Structure::Bridge, layer: 1, line: vec![P::new(45., -25.), P::new(45., 25.)],
            heights: vec![412.; 2], outline: outline.clone(), asphalt: outline, roads: vec![], bore: Bore::STREET });
        let walls = barriers(&inputs, &roads, &mut ground);
        assert_eq!(walls.len(), 3, "{walls:?}");
        assert!(walls.iter().all(|b| b.id == id));
        for x in [-20., 45.] { assert!(walls.iter().all(|b| project(&b.line, P::new(x, -6.43)).1 > 4.)); }
    }

    #[test]
    fn a_long_screen_and_its_emergency_door_match_across_tile_rows() {
        let here = town().frame;
        let mut tile = here.tile;
        tile.y -= 1;
        let north = map_core::Frame::new(tile);
        let edge = here.side / 2.;
        let over = |frame: map_core::Frame| {
            let mut inputs = town();
            inputs.frame = frame;
            let to = |x, y| {
                let (lat, lon) = here.unproject(P::new(x, edge + y));
                frame.project(lat, lon).to_array()
            };
            add(&mut inputs, "highway=motorway lanes=2", &[to(0., -160.), to(0., 160.)]);
            add(&mut inputs, "entrance=emergency width=1.8", &[to(5.7, 2.)]);
            let wall = add(&mut inputs, "barrier=noise_barrier", &[to(5.7, -2500.), to(5.7, 2.), to(5.7, 2500.)]);
            let (roads, mut ground) = map_roads::build(&inputs);
            let all = barriers(&inputs, &roads, &mut ground);
            let mut ends = vec![];
            for b in all.iter().filter(|b| b.id == wall) {
                for p in [b.line.first().unwrap(), b.line.last().unwrap()] {
                    assert!(p.abs().max_element() <= frame.side / 2. + 12.);
                    let (lat, lon) = frame.unproject(*p);
                    let q = here.project(lat, lon) - P::Y * edge;
                    if q.y.abs() < 6. { ends.push(q); }
                }
            }
            assert_eq!(ends.len(), 2, "{ends:?}");
            assert!(ends[0].y > 0. && ends[0].y <= 1.11 && ends[1].y >= 2.89);
            ends
        };
        for (a, b) in over(here).into_iter().zip(over(north)) { assert!(a.distance(b) < 0.01, "{a} {b}"); }
    }
}
