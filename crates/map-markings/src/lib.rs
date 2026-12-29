//! Road paint. What a photo shows, or else what tags and local rules ask for.
//!
//! Paint is laid in order of importance and never overlaps: a zebra's bars,
//! their background, measured islands and give-way teeth, stop lines, arrows,
//! then measured lines and finally inferred lines outside junctions.
mod bores;
mod canvas;
mod crossings;
mod curves;
mod cycle_paths;
mod hatching;
mod islands;
mod junctions;
mod legends;
mod lines;
mod motorway;
mod parking;
mod photo;
mod rules;
mod stops;
mod symbols;
mod tolls;
mod track;

use canvas::{Canvas, Ink};
use junctions::Junctions;
use map_core::{geom, Country, Crossing, Evidence, Feature, Geometry, Id, Inputs, Marking, Markings, Material, Note, Polygon, Roads, Site, Structure, P};
use track::{Spot, Track};

/// Paint that far outside the unit is still made, for what overhangs its edge.
const APRON: f64 = 40.;

/// The inputs with what all steps look up.
struct Scene<'a> {
    inputs: &'a Inputs,
    roads: &'a Roads,
    tracks: Vec<Option<Track>>,
    junctions: Junctions,
    motorway: motorway::Network,
    /// Of each road.
    decks: Vec<Option<usize>>,
    countries: Vec<Country>,
    within: [P; 2],
    rails: Vec<Vec<P>>,
    /// Buildings with their bounds.
    houses: Vec<(&'a Polygon, [P; 2])>,
}

impl<'a> Scene<'a> {
    fn new(inputs: &'a Inputs, roads: &'a Roads) -> Self {
        let mut tracks: Vec<Option<Track>> = roads.roads.iter().map(|r| Track::new(&r.line)).collect();
        let junctions = Junctions::new(&roads.roads, &tracks);
        let mut decks = vec![None; roads.roads.len()];
        for (i, deck) in roads.decks.iter().enumerate() {
            for &r in &deck.roads {
                if roads.roads[r].structure != Structure::Ground { decks[r] = Some(i); }
            }
        }
        let countries: Vec<_> = tracks.iter().map(|t| t.as_ref().map_or(inputs.country, |t| inputs.country_at(t.at(t.length() / 2., 0.)))).collect();
        let motorway = motorway::Network::new(&roads.roads, &countries, &junctions, &mut tracks);
        let [lo, hi] = inputs.frame.bounds(inputs.frame.tile);
        let rails = inputs.features.iter().filter(|f| f.tag("railway").is_some()).filter_map(|f| match &f.geometry {
            Geometry::Line(line) => Some(line.iter().map(|n| n.1).collect()),
            _ => None,
        }).collect();
        let houses = inputs.features.iter().filter(|f| f.tag("building").is_some()).filter_map(|f| match &f.geometry {
            Geometry::Area(area) => Some((area, area.bounds())),
            _ => None,
        }).collect();
        Self { inputs, roads, rails, houses, tracks, motorway, junctions, decks, countries, within: [lo - APRON, hi + APRON] }
    }

    fn near(&self, p: P) -> bool {
        geom::overlaps(self.within, [p, p])
    }

    fn feature(&self, id: Id) -> Option<&Feature> {
        self.inputs.features.binary_search_by_key(&id, |f| f.id).ok().map(|i| &self.inputs.features[i])
    }

    /// Roads within `reach` of a point with the station there, nearest first.
    fn locate(&self, p: P, reach: f64) -> Vec<(usize, f64)> {
        let mut found: Vec<(usize, f64, f64)> = self.roads.roads.iter().enumerate()
            .filter(|(_, r)| { let [lo, hi] = geom::bounds(&r.line); geom::overlaps([lo - reach, hi + reach], [p, p]) })
            .map(|(i, r)| { let (station, off) = geom::project(&r.line, p); (i, station, off) })
            .filter(|f| f.2 <= reach).collect();
        found.sort_by(|a, b| a.2.total_cmp(&b.2));
        found.into_iter().map(|f| (f.0, f.1)).collect()
    }

    /// Tram and railway tracks near a road: steel shines like a thin line.
    fn rails(&self, track: &Track) -> Vec<&Vec<P>> {
        let [lo, hi] = track.bounds();
        self.rails.iter().filter(|r| geom::overlaps(geom::bounds(r.iter()), [lo - 10., hi + 10.])).collect()
    }

    /// Offsets of the lanes that run in a direction. None without any.
    fn approach(&self, road: usize, sign: f64) -> Option<[f64; 2]> {
        let r = &self.roads.roads[road];
        let borders = lines::borders(r);
        let (a, b) = (borders[0], borders[borders.len() - 1]);
        let split = match lines::middle(r) {
            Some(i) => borders[i as usize],
            None if r.oneway => a,
            // One lane for both directions: whoever comes keeps to the right.
            None => (a + b) / 2.,
        };
        let span = if sign > 0. { [split, b] } else { [a, split] };
        (span[0] - span[1] > 1.2).then_some(span)
    }
}

/// One entry in `crossings` per site, in the same order.
pub fn build(inputs: &Inputs, roads: &Roads) -> Markings {
    let scene = Scene::new(inputs, roads);
    let mut canvas = Canvas::new(roads, scene.within);
    let mut notes = vec![];
    let mut stops = vec![];
    let crossings = sites(&scene, &mut canvas, &mut stops, &mut notes);
    // By road: where its crossings are, and whether they have signals.
    let mut on: Vec<Vec<(f64, bool)>> = vec![vec![]; roads.roads.len()];
    for (site, c) in roads.sites.iter().zip(&crossings) {
        let station = scene.tracks[site.road].as_ref().map_or(site.station, |t| t.locate(c.at).0);
        if c.zebra || site.signals || site.island { on[site.road].push((station, site.signals)); }
    }
    stops::mapped(&scene, &mut canvas, &mut stops);
    stops::roundabouts(&scene, &mut canvas);
    islands::rims(&scene, &mut canvas);
    legends::paint(&scene, &mut canvas);
    cycle_paths::paint(&scene, &mut canvas);
    for (i, crossings) in on.iter().enumerate() {
        for &(station, _) in crossings { curves::paint(&scene, &mut canvas, i, station); }
    }
    hatching::paint(&scene, &mut canvas);
    let sights: Vec<Option<lines::Sight>> = roads.roads.iter().enumerate().map(|(i, road)| {
        let track = scene.tracks[i].as_ref()?;
        geom::overlaps(geom::bounds(&road.line), scene.within).then(|| lines::look(&scene, &canvas, i, track, &on[i])).flatten()
    }).collect();
    let arrow_rows: Vec<_> = on.iter().enumerate().map(|(i, crossings)| {
        let start = canvas.paint.len();
        stops::arrows(&scene, &mut canvas, i, crossings, &sights);
        start..canvas.paint.len()
    }).collect();
    // A junction interrupts inferred lane lines. A measured divider can
    // continue past the mouth of a side road.
    for (i, sight) in sights.iter().enumerate() {
        if scene.junctions.cuts[i] == [0.; 2] { continue; }
        if let (Some(track), Some(sight)) = (&scene.tracks[i], sight) {
            lines::paint_seen(&mut canvas, &scene, i, track, sight, arrow_rows[i].clone(), true);
        }
    }
    for (roads, zone) in &scene.junctions.zones {
        for deck in [scene.decks[roads[0]], scene.decks[roads[1]]] { canvas.block(deck, zone.clone()); }
    }
    tolls::paint(&scene, &mut canvas);
    for (i, road) in roads.roads.iter().enumerate() {
        let Some(track) = &scene.tracks[i] else { continue };
        if !geom::overlaps(geom::bounds(&road.line), scene.within) { continue; }
        let sight = sights[i].as_ref();
        if let Some(sight) = sight { lines::paint_seen(&mut canvas, &scene, i, track, sight, arrow_rows[i].clone(), false); }
        for line in lines::expected(scene.countries[i], road, bores::double(&scene, i)) {
            let solid = lines::approaches(scene.countries[i], road, &line, &on[i], track.length());
            let mut runs = lines::runs(&line, track.length(), &solid);
            let path = sight.map_or(vec![], |s| s.like(&line));
            let left = |s: f64| lines::between(&path, s).unwrap_or_else(|| {
                let offset = scene.motorway.offset(i, &line, s);
                if road.structure == Structure::Tunnel && !roads.shared_bores.is_empty() {
                    return bores::offset(&scene, i, s, &line, offset);
                }
                if let Some(taper) = roads.toll_tapers.get(&i) {
                    let extra = taper.extra(s / track.length());
                    if line.kind == Marking::Edge { return offset + line.left.signum() * extra; }
                    if taper.bank.is_some() { return offset * (1. + 2. * extra / road.width); }
                }
                offset
            });
            scene.motorway.trim(i, &line, &mut runs);
            if let Some(sight) = sight { runs = sight.open(&line, track.length(), runs, &left); }
            lines::paint(&mut canvas, &scene, i, track, &line, &runs, &left);
        }
        lines::bays(&mut canvas, &scene, i, track, &on[i]);
    }
    parking::paint(&scene, &mut canvas.paint);
    Markings { paint: canvas.paint, crossings, notes }
}

fn sites(scene: &Scene, canvas: &mut Canvas, stops: &mut stops::Stops, notes: &mut Vec<Note>) -> Vec<Crossing> {
    let mut done: Vec<(Spot, P)> = vec![];
    let mut approaches = vec![];
    let mut out = vec![];
    for site in &scene.roads.sites {
        let Some(track) = &scene.tracks[site.road] else {
            out.push(Crossing { along: P::X, evidence: Evidence::Unknown, ..Default::default() });
            continue;
        };
        let road = &scene.roads.roads[site.road];
        let surface = crossings::Surface::new(scene, site.road, site.station, track.length());
        let spot = Spot { at: track.at(site.station, 0.), along: track.along(site.station) };
        let (middle, half) = crossings::width(scene, site);
        let spans = if scene.near(spot.at) { crossings::spans(canvas, &surface, spot, road.width / 2. + 0.5) } else { vec![] };
        let spans = crossings::divided(crossings::clip(spans, middle, half + 0.5), site);
        let mut layout = crossings::layout(scene, site, spot, &spans);
        if !spans.is_empty() {
            match crossings::measure(scene, site, spot, &spans, &layout) {
                Some(measured) => layout = measured,
                None if site.zebra && inputs_show(scene, spot.at) => notes.push(Note { at: spot.at, stage: "markings", text: "no zebra found in the photo".into() }),
                None => {}
            }
        }
        if scene.near(spot.at) && !layout.bars.is_empty() && !crossings::repeats(&done, layout.crossing.at) {
            if crossings::paint(&surface, canvas, &layout) == 0 {
                notes.push(Note { at: spot.at, stage: "markings", text: format!("no room for the bars of {}", site.id.describe()) });
            }
            done.push((spot, layout.crossing.at));
            crossings::table(scene, canvas, site, spot);
            out.push(layout.crossing.clone());
            approaches.push((site, spot, track.locate(layout.crossing.at).0, layout));
        } else {
            out.push(layout.crossing);
        }
    }
    // Neighbouring crossings can see the same paint from different angles.
    // Lay down all the measured islands before looking for stop bars.
    for (site, spot, _, layout) in &approaches {
        if layout.crossing.evidence == Evidence::Detected { islands::paint(scene, canvas, site.road, *spot); }
    }
    for (site, _, station, layout) in approaches {
        if site.signals || layout.crossing.evidence == Evidence::Detected { signals(scene, canvas, stops, site, station, &layout); }
        if site.island { wedges(scene, canvas, site.road, site.station); }
    }
    out
}

fn inputs_show(scene: &Scene, p: P) -> bool {
    scene.inputs.photo.as_ref().is_some_and(|photo| photo.at(p).is_some())
}

/// Stop lines before a crossing, for those who don't come out of a junction
/// right behind it. Without signals only those in the photo.
fn signals(scene: &Scene, canvas: &mut Canvas, stops: &mut stops::Stops, site: &Site, station: f64, layout: &crossings::Layout) {
    let road = site.road;
    for sign in [1., -1.] {
        if sign < 0. && scene.roads.roads[road].oneway { continue; }
        let at = station - sign * (layout.half + 1.25);
        let (behind, cut) = stops::ahead(scene, road, -sign, at);
        if behind < if cut > 0. { cut + 4. } else { 0.6 } { continue; }
        let spot = Spot { at: layout.crossing.at, along: layout.crossing.along };
        let before = |along: f64, left: f64| -sign * (along - layout.skew * left) - layout.reach;
        let bars = canvas.paint.len();
        let seen = stops::seen(scene, canvas, road, sign, spot, &before);
        if !seen && site.signals { stops::bar(scene, canvas, road, sign, at, Evidence::Inferred); }
        if site.signals || canvas.paint.len() > bars { stops.push((road, sign, at)); }
    }
}

/// Hatching on both sides of a refuge, as R-FGÜ asks for in Germany.
fn wedges(scene: &Scene, canvas: &mut Canvas, road: usize, station: f64) {
    let r = &scene.roads.roads[road];
    let Some(track) = &scene.tracks[road] else { return };
    let [a, b] = r.carriageway();
    if scene.countries[road] != Country::DE || r.oneway || r.lanes != 2 || a - b < 5.6 { return; }
    let ink = Ink { material: Material::PaintWhite, kind: Marking::Hatch, evidence: Evidence::Procedural, confidence: 0., deck: scene.decks[road] };
    for sign in [1., -1.] {
        let (ahead, cut) = stops::ahead(scene, road, sign, station);
        let others = scene.roads.sites.iter().any(|s| s.road == road && (0.1..18.).contains(&((s.station - station) * sign)));
        let base = station + sign * 4.;
        // A straight wedge on a bend would reach into a lane.
        if ahead - cut < 16. || others || track.at(station, 0.).distance(track.at(station + sign * 15., 0.)) < 14.9 { continue; }
        let spot = Spot { at: track.at(base, (a + b) / 2.), along: track.along(base + sign * 5.) * sign };
        for p in symbols::wedge(spot, 0.815, 10.) { canvas.put(ink, p, 0.8); }
        canvas.block(scene.decks[road], spot.rectangle([0., 10.1], [-1., 1.]).into());
    }
}

#[cfg(test)]
mod tests;
