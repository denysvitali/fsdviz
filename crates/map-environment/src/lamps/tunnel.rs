//! One row per bore. The roads of a deck follow one another, even across a
//! junction or where the mapper drew a short way in the opposite direction.
use super::{carries_street, one_of, prop, yaw, Points, Site};
use map_core::geom::{length, Rows};
use map_core::{Deck, Evidence, Model, Prop, Road, Structure, P};

/// Length of a bore that merits lighting, in metres.
const MINIMUM: f64 = 70.;

/// Spacing and length of a suspended fixture, metres. A single row even
/// across several lanes, about 125 lights per kilometre of motorway.
fn fixtures(site: &Site, road: &Road) -> Option<[f64; 2]> {
    let features = &site.inputs.features;
    let f = &features[features.binary_search_by_key(&road.id, |f| f.id).ok()?];
    if one_of(f, "lit", &["no", "false", "0", "disused"]) { return None; }
    Some(match road.class.trim_end_matches("_link") {
        "motorway" | "trunk" => [8., 1.6],
        _ => [14., 1.2],
    })
}

pub(super) fn build(site: &Site, out: &mut Vec<Prop>) {
    let mut placed = Points::default();
    for deck in &site.roads.decks {
        if deck.structure != Structure::Tunnel || !carries_street(site, deck) { continue; }
        row(site, deck, &mut placed, out);
    }
}

/// Stations of the vertices and of crossings of a shared grid. Both units
/// know the same local centre line, but perhaps neither knows both portals.
/// Fit whole spacings between grid lines well inside the input margin.
fn grid(line: &[P], step: f64) -> (Vec<f64>, Vec<f64>) {
    let mut crossings = vec![];
    let mut stations = vec![0.];
    for (i, w) in line.windows(2).enumerate() {
        let len = w[0].distance(w[1]);
        let (from, to) = (w[0] / step, w[1] / step);
        for (a, b) in [(from.x, to.x), (from.y, to.y)] {
            for k in a.min(b).floor() as i32 + 1..=a.max(b).floor() as i32 {
                crossings.push(stations[i] + len * ((f64::from(k) - a) / (b - a)));
            }
        }
        stations.push(stations[i] + len);
    }
    // Clipping a grid corner can leave a span too short for even one lamp.
    // Take the middle of nearby crossings, the same in either direction.
    crossings.sort_unstable_by(f64::total_cmp);
    let last = stations[line.len() - 1];
    let mut cuts = vec![0.];
    for group in crossings.chunk_by(|a, b| b - a < step / 3.) {
        let s = (group[0] + group[group.len() - 1]) / 2.;
        if s.min(last - s) >= step / 3. { cuts.push(s); }
    }
    cuts.push(last);
    (stations, cuts)
}

fn row(site: &Site, deck: &Deck, placed: &mut Points, out: &mut Vec<Prop>) {
    let frame = &site.inputs.frame;
    let line = &deck.line;
    if line.len() < 2 || length(line) * frame.scale(line[0]) < MINIMUM { return; }
    let (stations, mut cuts) = grid(line, frame.side / 16.); // z18, about 100 m

    // Only a change in the lighting interrupts the row. Distances on the
    // roads and the deck agree: its extra vertices only subdivide segments.
    let mut runs = vec![];
    let mut end = 0.;
    for &i in &deck.roads {
        let road = &site.roads.roads[i];
        let lights = fixtures(site, road);
        if runs.last().is_some_and(|&(_, prev)| prev != lights) { cuts.push(end); }
        end += length(&road.line);
        runs.push((end, lights));
    }
    if runs.iter().all(|(_, lights)| lights.is_none()) { return; }
    cuts.sort_unstable_by(f64::total_cmp);

    // Interpolate on the deck itself, without searching the entire bore for
    // the foot of each lamp. The outline already parts at a fork.
    let sample = |s: f64| {
        let i = stations.partition_point(|&d| d < s).clamp(1, line.len() - 1);
        let t = (s - stations[i - 1]) / (stations[i] - stations[i - 1]);
        let h = deck.heights[i - 1] + t * (deck.heights[i] - deck.heights[i - 1]);
        (line[i - 1].lerp(line[i], t), line[i] - line[i - 1], h)
    };
    let outline = Rows::new(&deck.outline);
    let roofed = |s| {
        let (p, _, floor) = sample(s);
        outline.contains(p) && deck.bore.buried(site.ground.at(p) - floor)
    };
    for w in cuts.windows(2) {
        let middle = (w[0] + w[1]) / 2.;
        let run = runs.partition_point(|&(end, _)| end < middle);
        let Some(&(_, Some([apart, size]))) = runs.get(run) else { continue };
        let metres = frame.scale(sample(middle).0);
        let count = ((w[1] - w[0]) * metres / apart).round() as u32;
        for i in 0..count {
            let s = w[0] + (f64::from(i) + 0.5) / f64::from(count) * (w[1] - w[0]);
            let (p, along, floor) = sample(s);
            if !site.owns_near(p) || !outline.contains(p) { continue; }
            let depth = site.ground.at(p) - floor;
            if !deck.bore.buried(depth) || !roofed(s - 2.) || !roofed(s + 2.) { continue; }
            // Two arms can meet under the same roof. A stacked bore keeps
            // its own lights.
            if placed.within(p, 4. / metres).any(|(_, i)| out[i as usize].foot.is_some_and(|h| (h - floor).abs() < 2.)) { continue; }
            placed.push(p, out.len() as u32);
            let height = deck.bore.height(depth) - 0.02;
            out.push(Prop { foot: Some(floor), ..prop(Model::LampSuspended, p, yaw(along), [height, size], Evidence::Inferred) });
        }
    }
}
