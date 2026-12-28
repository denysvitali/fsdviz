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
        let centre = (s.span[0] + s.span[1]) / 2.;
        let width = s.span[1] - s.span[0];
        let bar = spot.point(s.along + s.skew * centre, centre);
        let frame = Spot { at: bar - spot.along * sign * 8., along: spot.along * sign };
        measured_arrows(scene, canvas, road, frame, width, s.yellow);
    }
    !found.is_empty() || stop::clear(&patch, span, before) > 0.6
}

fn give_way(scene: &Scene, canvas: &mut Canvas, road: usize, sign: f64, station: f64, evidence: Evidence) {
    let (Some(track), Some([a, b])) = (&scene.tracks[road], scene.approach(road, sign)) else { return };
    let spot = Spot { at: track.at(station, 0.), along: track.along(station) * sign };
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

fn measured_arrows(scene: &Scene, canvas: &mut Canvas, road: usize, frame: Spot, width: f64, yellow: bool) {
    let (Some(photo), Some(track)) = (&scene.inputs.photo, &scene.tracks[road]) else { return };
    let patch = Patch::of(photo, frame, [7., width / 2. + 2.]);
    for a in arrow::find(&patch, width, yellow) {
        let at = frame.point(a.along, a.left);
        let along = (frame.along + frame.along.perp() * a.slope).normalize();
        let material = if yellow { Material::PaintYellow } else { Material::PaintWhite };
        let paint = Ink { material, confidence: a.confidence, ..ink(scene, road, Marking::Arrow, Evidence::Detected) };
        let surface = crate::crossings::Surface::new(scene, road, track.locate(at).0, track.length());
        let symbol = if scene.countries[road] == Country::CH { symbols::swiss_arrow } else { symbols::arrow };
        for p in symbol(a.turns, Spot { at, along }) { surface.put(canvas, paint, p, 0.9); }
    }
}

/// One row of arrows where the lanes are tagged with their turns.
pub fn arrows(scene: &Scene, canvas: &mut Canvas, road: usize, crossings: &[(f64, bool)]) {
    let r = &scene.roads.roads[road];
    let Some(track) = scene.tracks[road].as_ref().filter(|t| t.length() >= 15.) else { return };
    let borders = crate::lines::borders(r);
    if borders[0] - borders[1] < 2.1 { return; }
    let lanes = r.lanes as usize;
    // Reserved lanes repeat their arrows beyond the signals. Overlap
    // patches by a whole arrow so that even a symbol at the seam fits.
    if scene.inputs.photo.is_some() && r.structure != Structure::Tunnel && rules::bus_ink(scene.countries[road]) == Material::PaintYellow {
        for (bus, lane, sign) in [(r.left.bus, 0, if r.oneway { 1. } else { -1. }), (r.right.bus, lanes - 1, 1.)] {
            if !bus { continue; }
            let width = borders[lane] - borders[lane + 1];
            let left = (borders[lane] + borders[lane + 1]) / 2.;
            let steps = (track.length() / 7.).ceil() as usize;
            for k in 0..steps {
                let s = (k as f64 + 0.5) * track.length() / steps as f64;
                let at = track.at(s, left);
                if scene.near(at) { measured_arrows(scene, canvas, road, Spot { at, along: track.along(s) * sign }, width, true); }
            }
        }
    }
    for (sign, turns) in [(1., &r.turns), (-1., &r.turns_back)] {
        if turns.is_empty() || turns.len() > lanes { continue; }
        // Metres before the end, for this direction.
        let mut marks: Vec<f64> = crossings.iter().map(|c| if sign > 0. { track.length() - c.0 } else { c.0 }).collect();
        marks.sort_by(f64::total_cmp);
        let cut = scene.junctions.cuts[road][usize::from(sign < 0.)];
        let cut = if sign > 0. { scene.junctions.cuts[road][1] } else { cut.min(scene.junctions.cuts[road][0]) };
        let last = marks.iter().copied().filter(|&m| m < cut + 16.).fold(None, |a: Option<f64>, m| Some(a.map_or(m, |a| a.max(m))));
        let back = last.map_or(cut + 6., |m| m + 9.);
        if track.length() - back < 5. || marks.iter().any(|m| (m - back).abs() < 7.) { continue; }
        let station = if sign > 0. { track.length() - back } else { back };
        if !scene.near(track.at(station, 0.)) || track.at(station - 3., 0.).distance(track.at(station + 3., 0.)) < 5.9 { continue; }
        for (j, text) in turns.iter().enumerate() {
            // Reverse tags run from the opposite kerb.
            let i = if sign > 0. { lanes - turns.len() + j } else { turns.len() - 1 - j };
            if i == 0 && r.left.bus || i == lanes - 1 && r.right.bus { continue; }
            let spot = Spot { at: track.at(station, (borders[i] + borders[i + 1]) / 2.), along: track.along(station) * sign };
            if canvas.paint.iter().any(|p| p.kind == Marking::Arrow && p.deck == scene.decks[road] && p.evidence == Evidence::Detected && {
                let d = p.polygon.centroid() - spot.at;
                d.dot(spot.along).abs() < 9. && d.perp_dot(spot.along).abs() < 1.6
            }) { continue; }
            for p in symbols::arrow(text, spot) { canvas.put(ink(scene, road, Marking::Arrow, Evidence::Mapped), p, 0.8); }
        }
    }
}
