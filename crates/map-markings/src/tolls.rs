//! A toll plaza often has a single centreline for the whole bank of gates.
//! Follow its tagged lanes over way splits on either side of the canopy.
mod chevrons;
mod measured;
mod noses;
mod registered;
mod rumble;

use crate::{Canvas, Evidence, Geometry, Ink, Marking, Material, Scene, Structure, Track};
use map_core::{geom, Divider, Feature, Road, Shape};

const REACH: f64 = 66.;
const FLARE: f64 = 86.;

/// On a bank the same lane coordinate covers less asphalt as the
/// approach narrows. A mitre at a bend alone must never widen the search.
fn scale(track: &Track, station: f64) -> f64 {
    track.at(station, 1.).distance(track.at(station, 0.)).clamp(0.25, 1.)
}

pub fn paint(scene: &Scene, canvas: &mut Canvas) {
    let roads = &scene.roads.roads;
    let approach = |r: &Road| (r.oneway || r.lanes >= 3) && r.structure == Structure::Ground && !r.unpaved
        && (matches!(r.class.as_str(), "motorway" | "motorway_link" | "trunk" | "trunk_link")
            || r.class == "service" && r.lanes == 1 && scene.feature(r.id).is_some_and(|w| w.is("toll", "yes")))
        && (r.divider != Divider::None || r.lanes == 1
            && !scene.feature(r.id).is_some_and(|w| w.is("lane_markings", "no")));
    for f in &scene.inputs.features {
        let Geometry::Point(p) = f.geometry else { continue };
        if !f.toll_stop() { continue; }
        let p = scene.roads.toll_point(f.id, p);
        let mut ways = scene.locate(p, 0.6).into_iter();
        let Some((mut start, mut at)) = ways.next() else { continue };
        // A split exactly at the toll stop can put the faster exit
        // first in the spatial lookup. Start on the slow entry either way.
        if roads[start].speed > 80 {
            let Some((i, s)) = ways.next() else { continue };
            if ways.next().is_some() || !departure(&roads[i], &roads[start], at) { continue; }
            (start, at) = (i, s);
        }
        let road = &roads[start];
        // Truck parking can have a pair of payment gates on service
        // roads without a toll tag on the roads themselves. Keep the
        // inferred edges local to the booths and stop before any fork.
        if road.class == "service" && scene.feature(road.id).is_some_and(|w| w.tag("toll").is_none()) {
            if let Some(track) = &scene.tracks[start] {
                if paired_service(scene, start, f, track.along(at)) {
                    for (side, reach) in [(-1., at), (1., track.length() - at)] {
                        if reach > 0. { guides(scene, canvas, track, road, [at, side], [0., reach.min(24.)], None); }
                    }
                }
            }
            continue;
        }
        if !approach(road) { continue; }
        if let Some(fan) = scene.roads.toll_fans.iter().find(|bank| bank.booth == f.id) {
            // The graph still describes the through lanes. The additional
            // guides are confined to their measured, paved approaches.
            let bank = Road {
                width: fan.pitch * f64::from(fan.channels), lanes: fan.channels, forward: fan.channels,
                ..road.clone()
            };
            let delta = fan.along * REACH;
            if let Some(track) = Track::new(&[fan.centre - delta, fan.centre + delta]) {
                for (bar, confidence) in &fan.bars {
                    let ink = Ink { material: Material::PaintWhite, kind: Marking::Hatch, evidence: Evidence::Detected, confidence: *confidence, deck: None };
                    canvas.put(ink, bar.clone(), 0.9);
                }
                for (i, (sign, reach)) in [-1., 1.].into_iter().zip(fan.approach).enumerate() {
                    if let (Some(record), Some(join)) = (fan.register.and_then(|id| scene.feature(id)), fan.merges[i]) {
                        registered::paint(canvas, fan, join, i == 0, record.is("colour:left", "green"));
                        continue;
                    }
                    // At a nearby fork the straight guides end where
                    // the measured apron narrows back to through lanes.
                    let far = if reach < map_core::TollFan::REACH || sign < 0. && !fan.bars.is_empty() { reach } else { 54. };
                    guides(scene, canvas, &track, &bank, [REACH, sign], [0., far], Some(fan));
                }
                canvas.block(None, fan.apron.clone().into());
                continue;
            }
        }
        let width = road.toll_width(at, scene.roads.toll_tapers.get(&start));
        let widened;
        let road = if width > road.width {
            widened = Road { width, ..road.clone() };
            &widened
        } else { road };
        // Classify the approach in one pass. A row of chevrons or an
        // island tip may straddle the join of two collinear OSM ways.
        let Some(first) = &scene.tracks[start] else { continue };
        for side in [-1., 1.] {
            let (mut i, mut gate, mut sign) = (start, at, side);
            let mut tapers = vec![];
            let mut limit = REACH;
            let mut line = road.line.clone();
            if side < 0. { line.reverse(); }
            let mut seen = vec![];
            while !seen.contains(&i) {
                seen.push(i);
                let Some(track) = &scene.tracks[i] else { break };
                let r = &roads[i];
                let end = if sign > 0. { track.length() } else { 0. };
                let distance = sign * (end - gate);
                if let Some(&t) = scene.roads.toll_tapers.get(&i).filter(|t| t.bank.is_some()) {
                    tapers.push((r.width, track.length(), gate, sign, t));
                    limit = FLARE;
                }
                if distance >= limit { break; }
                let node = if sign > 0. { r.to } else { r.from };
                let mut next = roads.iter().enumerate().filter(|&(j, o)| j != i && (o.from == node || o.to == node) && o.layer == r.layer);
                let Some((j, other)) = next.next() else { break };
                let join = if other.from == node { 0. } else { geom::length(&other.line) };
                let other_width = other.toll_width(join, scene.roads.toll_tapers.get(&j));
                let fast = other.speed > 80 && !(sign > 0. && i == start && departure(r, other, distance));
                if fast || next.next().is_some() || !approach(other) || other.oneway != r.oneway || other.lanes != r.lanes
                    || (other_width - road.width).abs() > 0.25 { break; }
                let Some(t) = &scene.tracks[j] else { break };
                // A two-way approach can be mapped in the opposite order
                // after a cut. Keep the traffic split in the same place.
                let direction = if other.from == node { 1. } else { -1. };
                let forward = if direction == sign { other.forward } else { other.lanes - other.forward };
                if r.forward != forward || track.along(end).dot(t.along(join)) * sign * direction < 0.9 { break; }
                if seen.contains(&j) { break; }
                if direction > 0. { line.extend(other.line.iter().skip(1)); }
                else { line.extend(other.line.iter().rev().skip(1)); }
                i = j;
                sign = direction;
                gate = join - sign * distance;
            }
            if side < 0. { line.reverse(); }
            let Some(mut track) = Track::new(&line) else { continue };
            let gate = if side < 0. { at + track.length() - first.length() } else { at };
            let reach = if side < 0. { gate } else { track.length() - gate };
            if reach <= 0. { continue; }
            if !tapers.is_empty() {
                // Each way stores its own fraction in its own direction.
                // Convert the joined track back to that fraction. Scale
                // the paint mask and the dividers with the same pavement.
                track.taper(|s| {
                    let d = side * (s - gate);
                    tapers.iter().find_map(|&(base, length, stop, direction, t)| {
                        let f = (stop + d * direction) / length;
                        (-0.001..=1.001).contains(&f).then(|| (base + 2. * t.extra(f)) / width)
                    }).unwrap_or(1.)
                });
            }
            guides(scene, canvas, &track, road, [gate, side], [0., reach.min(limit)], None);
        }
    }
}

fn paired_service(scene: &Scene, start: usize, gate: &Feature, along: map_core::P) -> bool {
    let road = &scene.roads.roads[start];
    let attached = |r: &Road, f: &Feature| {
        r.class == "service" && r.oneway && r.lanes == 1 && r.layer == road.layer && r.speed <= 50
            && !r.unpaved && r.structure == Structure::Ground && f.evidence == Evidence::Mapped
            && scene.feature(r.id).is_some_and(|w| {
                !w.is("toll", "no") && !w.is("lane_markings", "no") && !w.is("access", "no")
                    && matches!(&w.geometry, Geometry::Line(nodes) if nodes.iter().any(|&(n, _)| n == f.id.number()))
            })
    };
    let Geometry::Point(p) = gate.geometry else { return false };
    attached(road, gate) && scene.inputs.features.iter().any(|f| {
        let Geometry::Point(q) = f.geometry else { return false };
        let delta = q - p;
        (4. ..=24.).contains(&along.perp_dot(delta).abs()) && along.dot(delta).abs() <= 10.
            && f.toll_stop() && scene.locate(q, 0.6).iter().any(|&(j, s)| {
                attached(&scene.roads.roads[j], f) && scene.tracks[j].as_ref().is_some_and(|t| t.along(s).dot(along) < -0.94)
            })
    })
}

fn departure(entry: &Road, exit: &Road, distance: f64) -> bool {
    distance <= 0.6 && entry.speed <= 80 && entry.oneway && exit.oneway
        && entry.lanes >= 3 && entry.lanes == exit.lanes && entry.to == exit.from && entry.layer == exit.layer
}

fn guides(scene: &Scene, canvas: &mut Canvas, track: &Track, road: &Road, [gate, sign]: [f64; 2],
          [near, far]: [f64; 2], fan: Option<&map_core::TollFan>) {
    let pitch = road.width / f64::from(road.lanes);
    if !(2.8..=6.01).contains(&pitch) { return; }
    let half = road.width / 2.;
    let station = |d| gate + sign * d;
    let ink = Ink { material: Material::PaintWhite, kind: Marking::Lane, evidence: Evidence::Inferred, confidence: 0., deck: None };
    let measured = fan.map_or(&[][..], |f| f.noses.as_slice());
    let noses = if measured.iter().any(|n| n.start * sign > 0.) {
        noses::divided(canvas, track, road, [gate, sign], far, measured)
    } else {
        scene.inputs.photo.as_ref().map_or_else(Vec::new, |photo| noses::paint(photo, canvas, track, road, gate, sign, [near, far]))
    };
    let detections = scene.inputs.photo.as_ref().map(|photo| {
        let mut lines = measured::lines(photo, track, road, gate, sign, [near, far]);
        // Where island tips are visible, keep the chevron detector on
        // the open approach, clear of repeated yellow equipment.
        let mut starts: Vec<_> = noses.iter().flatten().map(|n| n.start).collect();
        starts.sort_by(f64::total_cmp);
        let apron = if starts.len() >= 3 { near.max(starts[starts.len() / 2] - 1.) } else { near };
        if sign < 0. { rumble::paint(photo, canvas, track, road, gate, [apron, far]); }
        // An arrow can remain visible after the straight portion of a
        // short payment lane. Keep inferred lines out of the merge.
        let taper = fan.filter(|f| f.edges == map_core::TollEdges::Median).map(|f| &f.apron);
        let guides = chevrons::paint(photo, canvas, (track, road), [gate, sign], [apron, far], &lines, taper);
        for (strokes, guide) in lines.iter_mut().zip(guides) {
            if let Some(g) = guide { measured::overlay(strokes, g); }
        }
        lines
    });
    let mut stripe = |a: f64, b: f64, colour: Ink, rgb: u32, offset: &dyn Fn(f64) -> f64| {
        let (mut start, end) = (near.max(a), far.min(b));
        while end - start >= 0.05 {
            let next = (start + crate::canvas::PIECE).min(end);
            let (u, v) = (station(start), station(next));
            canvas.tinted(colour, track.ribbon(u.min(v), u.max(v), 0.16 / scale(track, (u + v) * 0.5), offset), 0., rgb);
            start = next;
        }
    };
    for side in [-1., 1.] {
        stripe(near, far, Ink { kind: Marking::Edge, ..ink }, 0, &|_| side * (half - 0.22));
    }
    for k in 1..road.lanes {
        let left = half - f64::from(k) * pitch;
        let strokes = detections.as_ref().map_or(&[][..], |lines| &lines[k as usize - 1]);
        // Separate the two lane edges around each island, taper to one
        // solid line, then use short dashes in the lane selection area.
        let spread = ((pitch - 3.) / 2.).clamp(0., 0.6);
        let first = strokes.first().filter(|s| s.start <= 24.);
        let join = first.map_or(left, |s| s.left);
        let taper = |s: f64| ((14. - (s - gate).abs()) / 10.).clamp(0., 1.);
        let nose = noses.get(k as usize - 1).copied().flatten();
        if let Some(nose) = nose {
            for side in [-1., 1.] {
                stripe(0., nose.start, ink, 0, &|_| left + side * (nose.half - 0.08));
            }
        } else if spread > 0.1 && road.lanes >= 3 {
            for side in [-1., 1.] {
                stripe(0., 14., ink, 0, &|s| join + (left + side * spread - join) * taper(s));
            }
        } else {
            stripe(0., 14., ink, 0, &|s| join + (left - join) * taper(s));
        }
        if nose.is_none() { stripe(14., first.map_or(24., |s| s.start), ink, 0, &|_| join); }
        let after = nose.map_or(0., |n| n.end);
        for s in strokes { stripe(s.start.max(after), s.end, s.ink, s.rgb, &|_| s.left); }
        // Retain the gaps beside measured dashes. Where the image gives
        // no usable evidence, keep the usual lane selection guides.
        for d in (26..far.ceil() as usize).step_by(5).map(|d| d as f64) {
            if d > after && !strokes.iter().any(|s| s.start < d + 2.5 + 3. && s.end > d - 3.) {
                stripe(d, d + 2.5, ink, 0, &|_| left);
            }
        }
    }
    // Keep ordinary motorway dashes from crossing the island noses.
    let (a, b) = (station(near), station(far));
    canvas.block(None, Shape::from(track.ribbon(a.min(b), a.max(b), road.width, &|_| 0.)));
}
