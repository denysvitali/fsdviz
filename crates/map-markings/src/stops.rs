//! Where one stops or gives way, and the arrows before it.
use crate::photo::{arrow, stop, Patch};
use crate::{canvas::Canvas, canvas::Ink, rules, symbols, track::Spot, Scene};
use map_core::{Country, Evidence, Feature, Geometry, Marking, Material, Structure};

/// A stop already painted: road, direction and station.
pub type Stops = Vec<(usize, f64, f64)>;

fn ink(scene: &Scene, road: usize, kind: Marking, evidence: Evidence) -> Ink {
    Ink { material: Material::PaintWhite, kind, evidence, confidence: 0., deck: scene.decks[road] }
}

/// The metres from `station` on until the road ends, for traffic in that
/// direction, and the length of the junction there.
pub fn ahead(scene: &Scene, road: usize, sign: f64, station: f64) -> (f64, f64) {
    let length = scene.tracks[road].as_ref().map_or(0., |t| t.length());
    let [start, end] = scene.junctions.cuts[road];
    if sign > 0. { (length - station, end) } else { (station, start) }
}

/// A bar across the lanes of one direction. Its near edge is at `station`.
pub fn bar(scene: &Scene, canvas: &mut Canvas, road: usize, sign: f64, station: f64, evidence: Evidence) {
    let (Some(track), Some([a, b])) = (&scene.tracks[road], scene.approach(road, sign)) else { return };
    let spot = Spot { at: track.at(station, 0.), along: track.along(station) * sign };
    let (lo, hi) = ((a * sign).min(b * sign) + 0.09, (a * sign).max(b * sign) - 0.09);
    let ink = ink(scene, road, Marking::Stop, evidence);
    if scene.countries[road] == Country::FR {
        let count = (hi - lo + 0.5).floor();
        for i in 0..count as usize {
            let x = (lo + hi) / 2. + i as f64 - (count - 1.) / 2.;
            canvas.put(ink, spot.rectangle([-0.15, 0.], [x - 0.25, x + 0.25]), 0.5);
        }
    } else {
        canvas.put(ink, spot.rectangle([-0.5, 0.], [lo, hi]), 0.3);
    }
}

/// Paints the stop lines a photo shows before a place, for one direction. True
/// also if it clearly shows none. `before` tells how many metres before the
/// place something is.
pub fn seen(scene: &Scene, canvas: &mut Canvas, road: usize, sign: f64, spot: Spot, before: &dyn Fn(f64, f64) -> f64) -> bool {
    let (Some(track), Some([a, b]), Some(photo)) = (&scene.tracks[road], scene.approach(road, sign), &scene.inputs.photo) else { return false };
    let r = &scene.roads.roads[road];
    if r.structure == Structure::Tunnel { return false; }
    let middle = track.locate(spot.at).1;
    // To the kerb: cyclists stop too. The middle may be painted elsewhere
    // than expected, and this side of the place is for this direction only.
    let span = if sign > 0. { [-r.width / 2., a] } else { [b, r.width / 2.] }.map(|x| x - middle);
    // The approach may flare into a turn lane before the tags change.
    // Search beyond the nominal kerbs, then require support inside them.
    let half = r.width / 2. + 1.2;
    let wide = [-half - middle, half - middle];
    let patch = Patch::of(photo, spot, [stop::ALONG, half + middle.abs() + 0.5]);
    if patch.known() < 0.9 { return false; }
    let mut found = stop::find(&patch, wide, before);
    let opposite = r.width - (span[1] - span[0]);
    found.retain(|s| {
        let own = s.span[1].min(span[1]) - s.span[0].max(span[0]);
        let beyond = s.span[1] - s.span[0] - own;
        // A bar across both directions is a gantry above the road.
        own > 0.5 * (s.span[1] - s.span[0]).min(span[1] - span[0]) && (opposite < 1. || beyond < 0.6 * opposite)
    });
    for s in &found {
        let end = |left: f64, by: f64| [s.along + s.skew * left + by * s.thickness / 2., left];
        let ink = Ink { material: if s.yellow { Material::PaintYellow } else { Material::PaintWhite }, confidence: s.confidence, ..ink(scene, road, Marking::Stop, Evidence::Detected) };
        if !canvas.put(ink, spot.polygon(&[end(s.span[0], -1.), end(s.span[1], -1.), end(s.span[1], 1.), end(s.span[0], 1.)]), 0.3) { continue; }
        // A parked car may occlude part of the stop bar; search across the full
        // approach width for white arrows while keeping yellow bus bars tight.
        let search = if s.yellow { s.span } else { [s.span[0].min(span[0]), s.span[1].max(span[1])] };
        let centre = (search[0] + search[1]) / 2.;
        let width = search[1] - search[0];
        let bar = spot.point(s.along + s.skew * centre, centre);
        let frame = Spot { at: bar - spot.along * sign * 10.5, along: spot.along * sign };
        measured_arrows(scene, canvas, road, frame, 10.5, width, s.yellow, 0., None);
    }
    !found.is_empty() || stop::clear(&patch, span, before) > 0.6
}

fn give_way(scene: &Scene, canvas: &mut Canvas, road: usize, sign: f64, station: f64, evidence: Evidence) {
    let (Some(track), Some([a, b])) = (&scene.tracks[road], scene.approach(road, sign)) else { return };
    let spot = Spot { at: track.at(station, 0.), along: track.along(station) * sign };
    let half = (a - b).abs() / 2.;
    let centre = Spot { at: track.at(station, (a + b) / 2.), ..spot };
    // A crossing may already have supplied the row, or the mapped sign
    // may stand several metres back from the inferred edge of a roundabout.
    // Test the whole approach before drawing any more individual triangles.
    let existing = canvas.paint.iter().filter(|p| {
        if p.kind != Marking::GiveWay || p.deck != scene.decks[road] { return false; }
        let offset = p.polygon.centroid() - centre.at;
        offset.dot(spot.along).abs() < 5. && offset.perp_dot(spot.along).abs() < half
    });
    if existing.take(2).count() == 2 || crate::islands::give_way(scene, canvas, road, centre, half) { return; }
    for t in symbols::give_way(scene.countries[road], spot, [a * sign, b * sign]) {
        canvas.put(ink(scene, road, Marking::GiveWay, evidence), t, 0.7);
    }
}

/// Every approach of a roundabout gives way.
pub fn roundabouts(scene: &Scene, canvas: &mut Canvas) {
    for arms in scene.junctions.arms.values() {
        if !arms.iter().any(|a| scene.roads.roads[a.0].roundabout) { continue; }
        for &(i, start) in arms {
            let road = &scene.roads.roads[i];
            let Some(track) = &scene.tracks[i] else { continue };
            if road.roundabout || rules::access(road) { continue; }
            let cut = scene.junctions.cuts[i][usize::from(!start)];
            let (sign, station) = if start { (-1., cut + 0.3) } else { (1., track.length() - cut - 0.3) };
            if cut > 0. && scene.near(track.at(station, 0.)) { give_way(scene, canvas, i, sign, station, Evidence::Inferred); }
        }
    }
}

/// Signals and signs mapped as points.
pub fn mapped(scene: &Scene, canvas: &mut Canvas, stops: &mut Stops) {
    for f in &scene.inputs.features {
        let kind = f.tag("highway").filter(|k| matches!(*k, "traffic_signals" | "stop" | "give_way"));
        let (Some(kind), Geometry::Point(at)) = (kind, &f.geometry) else { continue };
        if !scene.near(*at) { continue; }
        for (road, sign, station) in facing(scene, f, kind, *at) {
            // A give-way line can follow a signal-controlled crossing.
            // Only merge those at the same place.
            let distance = if kind == "give_way" { 3. } else { 20. };
            let near = |s: &(usize, f64, f64)| s.0 == road && s.1 == sign && (s.2 - station).abs() < distance;
            if stops.iter().any(near) { continue; }
            stops.push((road, sign, station));
            if kind == "give_way" {
                give_way(scene, canvas, road, sign, station, Evidence::Mapped);
            } else if let Some(track) = &scene.tracks[road] {
                // Signals stand up to a few metres from their line.
                let spot = Spot { at: track.at(station + sign * 3., 0.), along: track.along(station) };
                if !seen(scene, canvas, road, sign, spot, &|along, _| -sign * along) { bar(scene, canvas, road, sign, station, Evidence::Mapped); }
            }
        }
    }
}

/// The roads a point stops, with the direction and place.
fn facing(scene: &Scene, f: &Feature, kind: &str, at: map_core::P) -> Vec<(usize, f64, f64)> {
    let Some(roads) = scene.junctions.arms.get(&f.id.number()).filter(|a| a.len() > 2) else {
        let found = scene.locate(at, 1.);
        let direction = f.tag("direction").or(f.tag("traffic_signals:direction"));
        return found.into_iter().take(1).filter_map(|(road, station)| {
            let r = &scene.roads.roads[road];
            let to = |sign| { let (left, cut) = ahead(scene, road, sign, station); if cut > 0. { left } else { f64::INFINITY } };
            let sign = match direction {
                Some("backward") if !r.oneway => -1.,
                Some("forward") => 1.,
                _ if r.oneway => 1.,
                _ if to(1.).min(to(-1.)) > 40. => return None,
                _ => if to(1.) <= to(-1.) { 1. } else { -1. },
            };
            let (left, cut) = ahead(scene, road, sign, station);
            let back = if cut > 0. { (cut + 0.6 - left).max(0.) } else { 0. };
            Some((road, sign, station - sign * back))
        }).collect();
    };
    // On the junction itself, signals hold for all who reach it.
    if kind != "traffic_signals" { return vec![]; }
    roads.iter().filter_map(|&(i, start)| {
        let r = &scene.roads.roads[i];
        let length = scene.tracks[i].as_ref()?.length();
        let cut = scene.junctions.cuts[i][usize::from(!start)];
        if start && r.oneway || rules::access(r) || r.roundabout || cut == 0. || length < cut + 6. { return None; }
        Some(if start { (i, -1., cut + 1.) } else { (i, 1., length - cut - 1.) })
    }).collect()
}

#[allow(clippy::too_many_arguments)]
fn measured_arrows(
    scene: &Scene,
    canvas: &mut Canvas,
    road: usize,
    frame: Spot,
    reach: f64,
    width: f64,
    yellow: bool,
    min_conf: f64,
    sights: Option<&[Option<crate::lines::Sight>]>,
) {
    let (Some(photo), Some(track)) = (&scene.inputs.photo, &scene.tracks[road]) else { return };
    let patch = Patch::of(photo, frame, [reach, width / 2. + 2.]);
    let deck = scene.decks[road];
    let symbol = if scene.countries[road] == Country::CH { symbols::swiss_arrow } else { symbols::arrow };
    for a in arrow::find(&patch, width, yellow) {
        if a.confidence < min_conf { continue; }
        let mut at = frame.point(a.along, a.left);
        let along = (frame.along + frame.along.perp() * a.slope).normalize();
        // Overlapping patches can spot the same arrow twice; skip near-duplicates.
        if canvas.paint.iter().any(|p| p.kind == Marking::Arrow && p.deck == deck && p.evidence == Evidence::Detected && {
            let d = p.polygon.centroid() - at;
            d.dot(along).abs() < 5.5 && d.perp_dot(along).abs() < 1.6
        }) { continue; }
        // Never place a detected arrow directly on top of a detected lane divider or tram rail.
        let (s, off) = track.locate_extended(at);
        if let Some(sight) = sights.and_then(|all| all[road].as_ref()) {
            if sight.lines.iter().any(|l| {
                l.path[0][0] <= s + 2. && l.path[l.path.len() - 1][0] >= s - 2. && (l.left(s) - off).abs() < 0.45
            }) { continue; }
            // A standard-size turn head needs more room than a narrow
            // painted one. Keep it inside the bus lane on the outside bend.
            if yellow && a.turns != "through" {
                let normal = track.along(s).perp() * off.signum();
                let room = |d: f64| canvas.paved(deck, at + normal * d);
                if !room(1.5) && room(0.) {
                    if let Some(edge) = sight.lines.iter().filter(|l| l.yellow && l.covers(s))
                        .map(|l| (off - l.left(s)) * off.signum()).filter(|d| (1.6..3.5).contains(d)).min_by(f64::total_cmp) {
                        let kerb = (1..=6).map(|j| f64::from(j) * 0.25).find(|&d| !room(d)).unwrap_or(1.5);
                        at -= normal * ((edge - kerb) / 2.).clamp(0., 0.8);
                    }
                }
            }
        }
        if scene.rails(track).iter().any(|rail| map_core::geom::project(rail, at).1 < 1.2) { continue; }
        let material = if yellow { Material::PaintYellow } else { Material::PaintWhite };
        let paint = Ink { material, confidence: a.confidence, ..ink(scene, road, Marking::Arrow, Evidence::Detected) };
        let surface = crate::crossings::Surface::new(scene, road, s, track.length());
        for p in symbol(a.turns, Spot { at, along }) { surface.put(canvas, paint, p, 0.9); }
    }
}

/// Detected white lane-line offsets (left of `road` at `station`) and whether
/// each is solid near `station`, including straight continuations at nearby ends.
fn seen_dividers(scene: &Scene, road: usize, station: f64, sights: &[Option<crate::lines::Sight>]) -> Vec<(f64, bool)> {
    let Some(track) = &scene.tracks[road] else { return vec![] };
    let mut out: Vec<(f64, bool)> = vec![];
    let solid_at = |l: &crate::photo::ridges::Line, s: f64| l.pieces.iter().any(|p| p.from <= s + 4. && p.to >= s - 4. && p.to - p.from >= 7.);
    let push = |out: &mut Vec<(f64, bool)>, left: f64, is_solid: bool| {
        if let Some(e) = out.iter_mut().find(|e| (e.0 - left).abs() < 0.45) {
            e.1 |= is_solid;
        } else {
            out.push((left, is_solid));
        }
    };
    if let Some(sight) = &sights[road] {
        for l in &sight.lines {
            if !l.yellow && l.path[0][0] <= station + 12. && l.path[l.path.len() - 1][0] >= station - 12. {
                push(&mut out, l.left(station), solid_at(l, station));
            }
        }
    }
    let r = &scene.roads.roads[road];
    let (at, along) = (track.at(station, 0.), track.along(station));
    for (node, near) in [(r.from, station < 14.), (r.to, track.length() - station < 14.)] {
        if !near { continue; }
        for &(other, start) in scene.junctions.arms.get(&node).into_iter().flatten() {
            if other == road { continue; }
            let (Some(sight), Some(ot)) = (&sights[other], &scene.tracks[other]) else { continue };
            let end_s = if start { 0. } else { ot.length() };
            let odir = ot.along(end_s);
            if odir.dot(along).abs() < 0.85 { continue; }
            let os = end_s + (at - ot.at(end_s, 0.)).dot(odir);
            for l in &sight.lines {
                if !l.yellow && l.path[0][0] <= os + 12. && l.path[l.path.len() - 1][0] >= os - 12. {
                    let q = ot.at(os, l.left(os));
                    push(&mut out, along.perp_dot(q - at), solid_at(l, os));
                }
            }
        }
    }
    out.sort_by(|a, b| b.0.total_cmp(&a.0));
    out
}

/// Aligns lane borders at `station` to photo-detected lane lines so arrows sit
/// inside the painted lanes rather than on top of dividers or bus bays.
fn aligned_borders(scene: &Scene, canvas: &Canvas, road: usize, sign: f64, station: f64, turns: &[String], sights: &[Option<crate::lines::Sight>]) -> Vec<f64> {
    let r = &scene.roads.roads[road];
    let base = crate::lines::borders(r);
    let lanes = r.lanes as usize;
    let Some(track) = &scene.tracks[road] else { return base };
    if lanes < 2 { return base; }
    let seen = seen_dividers(scene, road, station, sights);
    if seen.is_empty() { return base; }

    let mut gaps: Vec<f64> = seen.windows(2).map(|w| w[0].0 - w[1].0).filter(|g| (2.4..=4.0).contains(g)).collect();
    gaps.sort_by(f64::total_cmp);
    let nom_w = (base[0] - base[lanes]) / lanes as f64;
    let lane_w = if !gaps.is_empty() {
        gaps[gaps.len() / 2]
    } else if !rules::fast(r) && nom_w > 3.5 {
        3.15
    } else {
        nom_w
    };

    let deck = scene.decks[road];
    let lane_indices: Vec<usize> = (0..turns.len()).map(|j| if sign > 0. { lanes - turns.len() + j } else { turns.len() - 1 - j }).collect();
    let mut lane_turn = vec![""; lanes];
    for (&i, text) in lane_indices.iter().zip(turns) { lane_turn[i] = text.as_str(); }
    let split = |k: usize| {
        crate::lines::middle(r) == Some(k as u32)
            || !lane_turn[k - 1].is_empty() && !lane_turn[k].is_empty() && lane_turn[k - 1] != lane_turn[k]
    };
    let ahead_s = station + sign * 14.;
    let check_ahead = canvas.paved(deck, track.at(ahead_s, 0.));
    let through_lanes: Vec<usize> = lane_indices.iter().copied().filter(|&i| lane_turn[i].split(';').any(|t| t.trim() == "through")).collect();
    // Detected white arrows already sitting in this row give direct lane-centre evidence.
    let row_arrows: Vec<f64> = canvas.paint.iter()
        .filter(|p| p.kind == Marking::Arrow && p.deck == deck && p.evidence == Evidence::Detected && p.material == Material::PaintWhite)
        .filter_map(|p| {
            let (s, off) = track.locate(p.polygon.centroid());
            ((s - station).abs() < 6. && (off - (base[0] + base[lanes]) / 2.).abs() < r.width / 2. + 4.).then_some(off)
        })
        .collect();
    let base_mid = (base[0] + base[lanes]) / 2.;

    let max_shift = (r.width * 0.25).max(2.6);
    let mut candidates = vec![base.clone()];
    for m in 1..lanes {
        for &(x, _) in &seen {
            let mut g: Vec<f64> = (0..=lanes).map(|k| x + (m as f64 - k as f64) * lane_w).collect();
            for item in &mut g[1..lanes] {
                if let Some(&(s, _)) = seen.iter().min_by(|a, b| (a.0 - *item).abs().total_cmp(&(b.0 - *item).abs())) {
                    if (s - *item).abs() < 0.55 { *item = s; }
                }
            }
            g[0] = g[1] + lane_w;
            g[lanes] = g[lanes - 1] - lane_w;
            let shift = ((g[0] + g[lanes]) / 2. - base_mid).abs();
            // A large shift needs strong evidence (at least two matched dividers,
            // a matched solid split, or detected arrows in this row), so one stray
            // line can't pull a road sideways onto a neighbouring tramway or plaza.
            let matches = (1..lanes).filter(|&k| seen.iter().any(|&(s, _)| (s - g[k]).abs() < 0.45)).count();
            let solid = (1..lanes).any(|k| split(k) && seen.iter().any(|&(s, sol)| sol && (s - g[k]).abs() < 0.45));
            let arrow_fits = row_arrows.iter().filter(|&&a| lane_indices.iter().any(|&i| (a - (g[i] + g[i + 1]) / 2.).abs() < 1.1)).count();
            if shift <= if matches >= 2 || solid || arrow_fits >= 2 { max_shift } else { 1.2 } { candidates.push(g); }
        }
    }

    candidates.into_iter().max_by_key(|g| {
        let paved_now = lane_indices.iter().filter(|&&i| canvas.paved(deck, track.at(station, (g[i] + g[i + 1]) / 2.))).count() as i32;
        // All internal borders between lanes must also lie on asphalt so a road
        // never jumps across a kerb, median or barrier onto a neighbouring track.
        let paved_borders = (1..lanes).filter(|&k| canvas.paved(deck, track.at(station, g[k]))).count() as i32;
        let paved_ahead = if check_ahead {
            through_lanes.iter().filter(|&&i| canvas.paved(deck, track.at(ahead_s, (g[i] + g[i + 1]) / 2.))).count() as i32
        } else {
            0
        };
        let arrow_fits = row_arrows.iter().filter(|&&a| lane_indices.iter().any(|&i| (a - (g[i] + g[i + 1]) / 2.).abs() < 1.1)).count() as i32;
        let hits = lane_indices.iter().filter(|&&i| {
            let c = (g[i] + g[i + 1]) / 2.;
            seen.iter().any(|&(s, _)| (s - c).abs() < 0.75)
        }).count() as i32;
        let matches = (1..lanes).filter(|&k| seen.iter().any(|&(s, _)| (s - g[k]).abs() < 0.45)).count() as i32;
        let solid_matches = (1..lanes).filter(|&k| split(k) && seen.iter().any(|&(s, sol)| sol && (s - g[k]).abs() < 0.45)).count() as i32;
        let shift = (((g[0] + g[lanes]) / 2. - base_mid).abs() * 100.).round() as i32;
        (paved_now + paved_borders, arrow_fits, paved_ahead, matches + solid_matches - hits, -hits, -shift)
    }).unwrap_or(base)
}

/// Complete measured rows of arrows from lane tags, or place one row without a photo.
pub fn arrows(scene: &Scene, canvas: &mut Canvas, road: usize, crossings: &[(f64, bool)], sights: &[Option<crate::lines::Sight>]) {
    let r = &scene.roads.roads[road];
    let Some(track) = scene.tracks[road].as_ref().filter(|t| t.length() >= 8.) else { return };
    let base = crate::lines::borders(r);
    if base[0] - base[1] < 2.1 { return; }
    let lanes = r.lanes as usize;
    // Reserved lanes repeat their arrows beyond the signals. Overlap
    // patches by a whole arrow so that even a symbol at the seam fits.
    if scene.inputs.photo.is_some() && r.structure != Structure::Tunnel && !r.unpaved && !rules::access(r) {
        if rules::bus_ink(scene.countries[road]) == Material::PaintYellow {
            let has_yellow_line = sights[road].as_ref().is_some_and(|s| s.lines.iter().any(|l| l.yellow));
            if r.left.bus || r.right.bus {
                for (bus, lane, sign) in [(r.left.bus, 0, if r.oneway { 1. } else { -1. }), (r.right.bus, lanes - 1, 1.)] {
                    if !bus { continue; }
                    let width = base[lane] - base[lane + 1];
                    let left = (base[lane] + base[lane + 1]) / 2.;
                    let steps = (track.length() / 7.).ceil() as usize;
                    for k in 0..steps {
                        let s = (k as f64 + 0.5) * track.length() / steps as f64;
                        if !scene.near(track.at(s, left)) { continue; }
                        // A median or a wide bend can push the bus lane beyond
                        // the nominal carriageway. Follow contiguous asphalt
                        // to the outside kerb, never across an island or side street.
                        let side = if lane == 0 { 1. } else { -1. };
                        let paved = |d: f64| canvas.paved(scene.decks[road], track.at(s, left + side * d));
                        let edge = (0..=20).map(|j| f64::from(j) * 0.25).find(|&d| !paved(d));
                        let shift = edge.map_or(0., |d| (d - width / 2. - 0.125).max(0.));
                        let at = track.at(s, left + side * shift);
                        measured_arrows(scene, canvas, road, Spot { at, along: track.along(s) * sign }, 9., width, true, 0., Some(sights));
                    }
                }
            } else if has_yellow_line && !r.roundabout {
                // Even if OSM omitted bus:lanes, a detected yellow bus line marks a bus lane.
                for sign in [1., -1.] {
                    if sign < 0. && r.oneway { continue; }
                    let Some([a, b]) = scene.approach(road, sign) else { continue };
                    let width = a - b;
                    let mid = (a + b) / 2.;
                    let steps = (track.length() / 9.).ceil().max(1.) as usize;
                    let step = track.length() / steps as f64;
                    let reach = (step / 2. + 4.5).min(10.5);
                    for k in 0..steps {
                        let s = (k as f64 + 0.5) * step;
                        let at = track.at(s, mid);
                        if scene.near(at) { measured_arrows(scene, canvas, road, Spot { at, along: track.along(s) * sign }, reach, width, true, 0.74, Some(sights)); }
                    }
                }
            }
        }
        // Scan multi-lane or turn-tagged approaches along the track for white arrows
        // (catching pre-sorting rows, curved approaches, and lanes beyond a partial stop bar).
        if !r.roundabout {
            for (sign, turns) in [(1., &r.turns), (-1., &r.turns_back)] {
                if sign < 0. && r.oneway { continue; }
                let Some([a, b]) = scene.approach(road, sign) else { continue };
                let has_turns = !turns.is_empty();
                let end_cut = scene.junctions.cuts[road][usize::from(sign > 0.)];
                let multi = a - b >= 4.5 && (end_cut > 0. || !crossings.is_empty());
                if !has_turns && !multi { continue; }
                // Pad slightly toward the kerb (never across the centre line on two-way
                // roads) so arrows in an outer lane stay inside the search margin.
                let (lo, hi) = if r.oneway { (b - 1.2, a + 1.2) } else if sign > 0. { (b - 0.6, a) } else { (b, a + 0.6) };
                let width = hi - lo;
                let mid = (lo + hi) / 2.;
                let len = track.length();
                let span_len = if has_turns { len } else { len.min(36.) };
                // At a fork or lane-count split (cut == 0), real arrows often sit a few
                // metres past the split node while still aligned with the incoming road.
                let over = if end_cut == 0. { 10. } else { 0. };
                let from = if sign > 0. { len - span_len } else { -over };
                let total = span_len + over;
                let steps = (total / 9.).ceil().max(1.) as usize;
                let step = total / steps as f64;
                let reach = (step / 2. + 4.5).min(10.5);
                for k in 0..steps {
                    let s = from + (k as f64 + 0.5) * step;
                    let clamped = s.clamp(0., len);
                    let along = track.along(clamped);
                    let at = track.at(clamped, mid) + along * (s - clamped);
                    if scene.near(at) {
                        measured_arrows(scene, canvas, road, Spot { at, along: along * sign }, reach, width, false, 0.74, Some(sights));
                    }
                }
            }
        }
    }
    if track.length() < 15. { return; }
    let symbol = if scene.countries[road] == Country::CH { symbols::swiss_arrow } else { symbols::arrow };
    for (sign, turns) in [(1., &r.turns), (-1., &r.turns_back)] {
        if turns.is_empty() || turns.len() > lanes { continue; }
        // Metres before the end, for this direction.
        let mut marks: Vec<f64> = crossings.iter().map(|c| if sign > 0. { track.length() - c.0 } else { c.0 }).collect();
        marks.sort_by(f64::total_cmp);
        let cut = scene.junctions.cuts[road][usize::from(sign < 0.)];
        let cut = if sign > 0. { scene.junctions.cuts[road][1] } else { cut.min(scene.junctions.cuts[road][0]) };
        let last = marks.iter().copied().filter(|&m| m < cut + 16.).fold(None, |a: Option<f64>, m| Some(a.map_or(m, |a| a.max(m))));
        // Keep arrows clear of any stop line near the road's end, even when
        // a skewed crossing pushes the bar well upstream of the zebra centre.
        let stop_back = canvas.paint.iter()
            .filter(|p| p.kind == Marking::Stop && p.deck == scene.decks[road])
            .filter_map(|p| {
                let (s, off) = track.locate(p.polygon.centroid());
                let b = if sign > 0. { track.length() - s } else { s };
                (off.abs() < r.width / 2. + 1.5 && b < cut + 22.).then(|| {
                    p.polygon.rings[0].iter().map(|&v| {
                        let s = track.locate(v).0;
                        if sign > 0. { track.length() - s } else { s }
                    }).fold(b, f64::max)
                })
            })
            .fold(0f64, f64::max);
        let back = last.map_or(cut + 6., |m| m + 9.).max(if stop_back > 0. { stop_back + 8.5 } else { 0. });
        if track.length() - back < 5. || marks.iter().any(|m| (m - back).abs() < 7.) { continue; }
        // A queue or overhanging roof can hide the same lane in several
        // rows. Keep the rows separate and fill only their missing lanes.
        let mut stations = vec![];
        if let Some([a, b]) = scene.approach(road, sign) {
            let pad = if r.oneway { 2.5 } else { 0.5 };
            let mut seen_s: Vec<f64> = canvas.paint.iter()
                .filter(|p| p.kind == Marking::Arrow && p.deck == scene.decks[road] && p.evidence == Evidence::Detected && p.material == Material::PaintWhite)
                .filter_map(|p| {
                    let (s, off) = track.locate(p.polygon.centroid());
                    (s > 2. && s < track.length() - 2. && off >= b - pad && off <= a + pad).then_some(s)
                })
                .collect();
            seen_s.sort_by(|x, y| (x * sign).total_cmp(&(y * sign)));
            while let Some(&lead) = seen_s.last() {
                let start = seen_s.partition_point(|&s| (lead - s) * sign >= 6.);
                let row = &seen_s[start..];
                let station = row.iter().sum::<f64>() / row.len() as f64;
                seen_s.truncate(start);
                if stations.last().is_some_and(|prev: &f64| (prev - station).abs() < 12.) { continue; }
                let before = if sign > 0. { track.length() - station } else { station };
                if marks.iter().any(|m| (m - before).abs() < 5.) { continue; }
                stations.push(station);
            }
        }
        if stations.is_empty() { stations.push(if sign > 0. { track.length() - back } else { back }); }
        for station in stations {
            if !scene.near(track.at(station, 0.)) || track.at(station - 3., 0.).distance(track.at(station + 3., 0.)) < 5.9 { continue; }
            let borders = aligned_borders(scene, canvas, road, sign, station, turns, sights);
            for (j, text) in turns.iter().enumerate() {
                // A lane ending in a merge is not a turn at a junction.
                if matches!(text.as_str(), "merge_to_left" | "merge_to_right") { continue; }
                // Reverse tags run from the opposite kerb.
                let i = if sign > 0. { lanes - turns.len() + j } else { turns.len() - 1 - j };
                if i == 0 && r.left.bus || i == lanes - 1 && r.right.bus { continue; }
                let spot = Spot { at: track.at(station, (borders[i] + borders[i + 1]) / 2.), along: track.along(station) * sign };
                if canvas.paint.iter().any(|p| p.kind == Marking::Arrow && p.deck == scene.decks[road] && p.evidence == Evidence::Detected && {
                    let d = p.polygon.centroid() - spot.at;
                    d.dot(spot.along).abs() < 10. && d.perp_dot(spot.along).abs() < 1.4
                }) { continue; }
                for p in symbol(text, spot) { canvas.put(ink(scene, road, Marking::Arrow, Evidence::Mapped), p, 0.8); }
            }
        }
    }
}
