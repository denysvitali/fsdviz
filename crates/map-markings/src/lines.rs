//! Lines along a road, and the bays beside it.
use crate::photo::ridges::{self, Strip};
use crate::{canvas::Canvas, canvas::Ink, canvas::PIECE, rules, track::Track, Scene};
use map_core::{geom, Country, Divider, Evidence, Marking, Material, Road, Structure};

#[derive(Clone, Debug)]
pub struct Line {
    pub material: Material,
    pub kind: Marking,
    pub evidence: Evidence,
    pub width: f64,
    /// Offset to the left.
    pub left: f64,
    /// Paint and gap. Unbroken without.
    pub dash: Option<[f64; 2]>,
    /// Between opposite directions.
    pub divider: bool,
}

/// A stretch of a line painted in one way.
#[derive(Clone, Debug, PartialEq)]
pub struct Run {
    pub from: f64,
    pub to: f64,
    /// Paint and gap, counted from the road's start.
    pub dash: Option<[f64; 2]>,
}

/// Offsets of the lanes' borders, the left one first. A motorway's lanes
/// leave room for its shoulders.
pub fn borders(road: &Road) -> Vec<f64> {
    let [a, b] = road.carriageway();
    let n = f64::from(road.lanes.max(1));
    let lane = (a - b) / n;
    let (first, lane) = if rules::fast(road) && lane > 3.9 {
        let spare = a - b - 3.75 * n;
        (a - if road.oneway { (spare / 4.).min(1.) } else { spare / 2. }, 3.75)
    } else {
        (a, lane)
    };
    (0..=road.lanes.max(1)).map(|i| first - lane * f64::from(i)).collect()
}

/// Leave at least 30 cm between each edge stripe and the asphalt boundary.
pub fn edges(road: &Road, borders: &[f64]) -> [f64; 2] {
    let outer = road.width / 2. - 0.3;
    [outer.min(borders[0]), (-outer).max(borders[borders.len() - 1])]
}

/// The border between opposite directions, counted from the left.
pub fn middle(road: &Road) -> Option<u32> {
    (!road.oneway && road.lanes > 1).then(|| if road.forward > 0 { road.lanes.saturating_sub(road.forward) } else { road.lanes / 2 })
}

/// What a road's tags and local rules ask for.
pub fn expected(country: Country, road: &Road, double: bool) -> Vec<Line> {
    let mut lines = vec![];
    if road.unpaved { return lines; }
    let borders = borders(road);
    let white = Line {
        material: Material::PaintWhite, kind: Marking::Lane, evidence: Evidence::Inferred, width: rules::line_width(road), left: 0.,
        dash: Some(rules::dash(country, road)), divider: false,
    };
    let [a, b] = road.carriageway();
    for (cycle, left) in [(road.left.cycle, a), (road.right.cycle, b)] {
        if cycle > 0. {
            lines.push(Line { material: rules::cycle_ink(country), kind: Marking::Cycle, evidence: Evidence::Mapped, width: 0.13, left, dash: Some([1., 1.]), ..white });
        }
    }
    if road.roundabout || borders[0] - borders[1] < LANE { return lines; }
    if rules::fast(road) {
        for left in edges(road, &borders) {
            lines.push(Line { kind: Marking::Edge, left, dash: None, ..white });
        }
    }
    for i in 1..road.lanes {
        let left = borders[i as usize];
        let divider = middle(road) == Some(i);
        if i == 1 && road.left.bus || i == road.lanes - 1 && road.right.bus {
            let dash = (country == Country::FR).then_some([3., 1.33]);
            lines.push(Line { material: rules::bus_ink(country), kind: Marking::Bus, evidence: Evidence::Mapped, width: if dash.is_some() { 0.25 } else { 0.16 }, left, dash, divider });
        } else if divider && road.divider != Divider::None && double {
            for delta in [-0.16, 0.16] {
                lines.push(Line { left: left + delta, dash: None, divider: true, ..white });
            }
        } else if road.divider != Divider::None {
            let solid = divider && road.divider == Divider::Solid;
            lines.push(Line { left, dash: white.dash.filter(|_| !solid), divider, ..white });
        }
    }
    lines
}

/// Swiss practice on faster roads: the line is unbroken before a crossing.
pub fn approaches(country: Country, road: &Road, line: &Line, crossings: &[(f64, bool)], length: f64) -> Vec<[f64; 2]> {
    if country != Country::CH || line.kind != Marking::Lane || line.dash.is_none() || road.speed < 40 { return vec![]; }
    crossings.iter().filter(|c| line.divider || road.oneway && c.1).map(|&(at, _)| {
        [(at - 15.).max(0.), if line.divider { (at + 15.).min(length) } else { at }]
    }).collect()
}

/// The line as expected, unbroken in `solid`.
pub fn runs(line: &Line, length: f64, solid: &[[f64; 2]]) -> Vec<Run> {
    let run = |from, to, dash| Run { from, to, dash };
    if line.dash.is_none() { return vec![run(0., length, None)]; }
    let mut out: Vec<Run> = solid.iter().map(|s| run(s[0], s[1], None)).collect();
    // The canvas leaves out what is already there.
    out.push(run(0., length, line.dash));
    out
}

/// Metres judged at once, counted from the road's start.
const HOP: f64 = 12.;
/// As many of them tell about one out of view.
const FAR: usize = 5;
/// Minimum spacing between independent motor lane dividers in metres.
const LANE: f64 = 2.2;
/// How far off its expected place a measured line may be.
const ALIKE: f64 = 1.1;

/// What the photo shows of a road's lines.
pub struct Sight {
    mainline: bool,
    strip: Strip,
    pub lines: Vec<ridges::Line>,
    /// Lines of building sites. They hide what is usually there.
    sites: Vec<ridges::Line>,
}

/// Looks for lines over the whole width. None without a photo or where the
/// road is hidden for good.
pub fn look(scene: &Scene, canvas: &Canvas, index: usize, track: &Track, crossings: &[(f64, bool)]) -> Option<Sight> {
    // Lines cross the junctions at both ends and tell those of a short road.
    const BEYOND: f64 = 15.;
    let photo = scene.inputs.photo.as_ref()?;
    let road = &scene.roads.roads[index];
    // A single motorway ramp can be narrower than a town street but its
    // paint often continues alongside the main lanes through the merge.
    if road.structure == Structure::Tunnel || road.roundabout || road.unpaved || rules::access(road) || road.width < 4.5 && !rules::fast(road) { return None; }
    let length = track.length();
    let near = |s: f64| scene.near(track.at(s, 0.));
    let all = (length / 10.) as i64;
    let (first, last) = ((0..=all).find(|&k| near(k as f64 * 10.))?, (0..=all).rev().find(|&k| near(k as f64 * 10.))?);
    let (from, to) = ((first as f64 * 10. - 40.).max(-BEYOND), (last as f64 * 10. + 50.).min(length + BEYOND));
    let paved = |s: f64, left: f64| canvas.paved(scene.decks[index], track.at(s, left));
    // The road may be wider than its tags say, or run off its line.
    let half = road.width / 2. + 0.3;
    let wide = (1..=8).map(|i| half + 0.5 * f64::from(i)).take_while(|left| {
        (first..=last).filter(|&k| [-left, *left].iter().any(|l| paved(k as f64 * 10., *l))).count() as i64 * 4 > last - first
    }).last().unwrap_or(half);
    let gauge = rules::fast(road).then(|| rules::dash(scene.countries[index], road));
    let strip = Strip::new(from, to, wide, gauge, |s, left| photo.at(track.at(s, left)));
    let rails = scene.rails(track);
    let ignore = |s: f64| crossings.iter().any(|c| (c.0 - s).abs() < 3.4);
    // Light stones along the edge are no line. A motorway has none.
    let kerb = |s: f64, left: f64| !rules::fast(road) && [-0.4, 0.4].iter().any(|by| !paved(s, left + by));
    let steel = |s: f64, left: f64| { let p = track.at(s, left); rails.iter().any(|r| geom::project(r, p).1 < 1.) };
    // Eaves and balconies reach a bit beyond a building's walls.
    let [lo, hi] = track.bounds();
    let houses: Vec<_> = scene.houses.iter().filter(|h| geom::overlaps(h.1, [lo - wide, hi + wide])).collect();
    let roof = |s: f64, left: f64| [-0.9, 0., 0.9].iter().any(|by| {
        let p = track.at(s, left + by);
        houses.iter().any(|h| geom::overlaps(h.1, [p, p]) && h.0.contains(p))
    });
    let divider = middle(road).filter(|_| road.divider != Divider::None).map(|i| borders(road)[i as usize]);
    let expected = |s: f64, left: f64, yellow: bool| {
        if !yellow { return divider.is_some_and(|d| (left - d).abs() < 0.6); }
        // A bus divider must have room for traffic on both sides.
        let bus = if left > 0. { road.left.bus } else { road.right.bus };
        bus && paved(s, left + 2.) && paved(s, left - 2.)
    };
    let mut lines = strip.lines(&expected, &ignore, &|s, left, yellow| roof(s, left) || steel(s, left) || !yellow && kerb(s, left));
    // A solid lane line hidden just before a crossing (e.g. by a tent, tree or
    // waiting queue) continues up to the crossing rather than stopping dead.
    for l in &mut lines {
        if l.temporary || !l.pieces.iter().any(|p| p.seen && p.to > 0. && p.from < length) { continue; }
        if let Some(last) = l.pieces.last() {
            let end = last.to;
            if ridges::solid(l.pieces.iter().rev()) >= 6. {
                if let Some(&(cx, _)) = crossings.iter().find(|&&(cx, _)| cx > end + 2.5 && cx - end < 16.) {
                    let to = cx - 2.2;
                    let left = l.left(end);
                    if to - end > 0.5 && strip.clear(end, to, left, l.yellow) < 0.35 {
                        l.pieces.push(ridges::Piece { from: end, to, seen: false });
                    }
                }
            }
        }
        if let Some(first) = l.pieces.first() {
            let start = first.from;
            if ridges::solid(l.pieces.iter()) >= 6. {
                if let Some(&(cx, _)) = crossings.iter().find(|&&(cx, _)| start > cx + 2.5 && start - cx < 16.) {
                    let from = cx + 2.2;
                    let left = l.left(start);
                    if start - from > 0.5 && strip.clear(from, start, left, l.yellow) < 0.35 {
                        l.pieces.insert(0, ridges::Piece { from, to: start, seen: false });
                    }
                }
            }
        }
    }
    lines.retain(|l| l.pieces.iter().any(|p| p.to > 0. && p.from < length));
    check_spacing(road, length, &mut lines);
    let (sites, lines) = lines.into_iter().partition(|l| l.temporary);
    let mainline = road.class == "motorway" && road.oneway && road.lanes >= 2 && (road.speed == 0 || road.speed >= 80);
    Some(Sight { strip, lines, sites, mainline })
}

/// In shade, repeated arrow shafts can pass the dash test even when the
/// heads disappear. Resolve competing white lines before they can veto
/// arrows or pull inferred paint into a lane. Require sustained conflict
/// on the way itself, not a brief convergence at a taper.
fn check_spacing(road: &Road, length: f64, lines: &mut Vec<ridges::Line>) {
    if lines.len() < 2 || rules::fast(road) || road.lanes < 2 || road.divider == Divider::None { return; }
    let borders = borders(road);
    let inside = &borders[1..borders.len() - 1];
    let error = |left: f64| inside.iter().map(|b| (left - b).abs()).fold(f64::INFINITY, f64::min);
    let mut reject = vec![];
    for (i, line) in lines.iter().enumerate() {
        if line.yellow { continue; }
        let mut seen = 0.;
        let mut conflict = 0.;
        for piece in line.pieces.iter().filter(|p| p.seen) {
            let (a, b) = (piece.from.max(0.), piece.to.min(length));
            if b <= a { continue; }
            seen += b - a;
            let steps = (b - a).ceil() as usize;
            let step = (b - a) / steps as f64;
            for k in 0..steps {
                let s = a + (k as f64 + 0.5) * step;
                let left = line.left(s);
                // Leave edge stripes, cycle lanes and close double lines alone.
                if left > borders[0] - 1.2 || left < borders[borders.len() - 1] + 1.2 { continue; }
                // Prefer measured geometry unless the road layout clearly
                // favours the neighbour. Both lines can drift on a bend.
                let off = error(left);
                if off < 0.8 { continue; }
                if lines.iter().any(|other| {
                    if other.yellow || !other.covers(s) { return false; }
                    let beside = other.left(s);
                    (0.8..LANE).contains(&(beside - left).abs()) && error(beside) + 0.5 < off
                }) { conflict += step; }
            }
        }
        if conflict >= 4. && conflict * 2. > seen { reject.push(i); }
    }
    for i in reject.into_iter().rev() { lines.remove(i); }
}

/// What the photo says about an expected line at one place.
#[derive(Clone, Copy, PartialEq)]
enum Answer {
    Like,
    None,
    Unknown,
}

impl Sight {
    fn answer(&self, line: &Line, from: f64, to: f64, left: f64) -> Answer {
        let yellow = line.material == Material::PaintYellow;
        let near = |l: &&ridges::Line| l.covers((from + to) / 2.);
        if self.lines.iter().filter(near).any(|l| l.yellow == yellow && (l.left((from + to) / 2.) - left).abs() < ALIKE) { return Answer::Like; }
        let taken = self.lines.iter().filter(near).any(|l| (l.left((from + to) / 2.) - left).abs() < LANE);
        if self.sites.iter().any(|l| l.covers((from + to) / 2.)) { return Answer::Unknown; }
        // Narrow white stripes can disappear across an entire carriageway
        // in an orthophoto. Prefer measured paint wherever it was resolved.
        let fallback = self.mainline && matches!(line.kind, Marking::Lane | Marking::Edge);
        if taken || (!fallback && self.strip.clear(from, to, left, yellow) > 0.6) { Answer::None } else { Answer::Unknown }
    }

    /// The offsets of the measured line that an expected one stands for.
    pub fn like(&self, line: &Line) -> Vec<[f64; 2]> {
        let yellow = line.material == Material::PaintYellow;
        let same: Vec<_> = self.lines.iter().filter(|l| l.yellow == yellow).collect();
        let off = |left: f64| (left - line.left).abs();
        let mut path: Vec<[f64; 2]> = same.iter().flat_map(|l| &l.path).copied()
            .filter(|p| off(p[1]) < ALIKE && same.iter().all(|o| !o.covers(p[0]) || off(o.left(p[0])) > off(p[1]) - 0.01)).collect();
        path.sort_by(|a, b| a[0].total_cmp(&b[0]));
        path
    }

    /// The parts of expected runs that the photo leaves open: out of view,
    /// and with nothing in view nearby that speaks against the line.
    pub fn open(&self, line: &Line, length: f64, runs: Vec<Run>, left: &dyn Fn(f64) -> f64) -> Vec<Run> {
        let answers: Vec<Answer> = (0..(length / HOP).ceil() as usize).map(|k| {
            // Even a very short approach must be judged on its own asphalt.
            let from = k as f64 * HOP;
            let to = (from + HOP).min(length);
            self.answer(line, from, to, left((from + to) / 2.))
        }).collect();
        let nearest = |hops: &mut dyn Iterator<Item = &Answer>| hops.take(FAR).find(|a| **a != Answer::Unknown).copied();
        let open = |k: usize| answers[k] == Answer::Unknown
            && nearest(&mut answers[..k].iter().rev()) != Some(Answer::None) && nearest(&mut answers[k..].iter()) != Some(Answer::None);
        let mut out = vec![];
        for r in runs {
            for k in (r.from / HOP) as usize..(r.to / HOP).ceil() as usize {
                let (from, to) = ((k as f64 * HOP).max(r.from), ((k + 1) as f64 * HOP).min(r.to));
                if to > from && open(k) { out.push(Run { from, to, ..r }); }
            }
        }
        out
    }
}

/// A stripe crossing a road split must be visible on both sides along
/// a through road. Never use a gap filled under a car as evidence.
fn through(scene: &Scene, index: usize, track: &Track, line: &ridges::Line, start: bool) -> bool {
    let road = &scene.roads.roads[index];
    let (node, s, sign) = if start { (road.from, 0., -1.) } else { (road.to, track.length(), 1.) };
    let visible = |a: f64, b: f64| line.pieces.iter().filter(|p| p.seen)
        .map(|p| (p.to.min(b) - p.from.max(a)).max(0.)).sum::<f64>();
    if visible(s - 12., s) < 3. || visible(s, s + 12.) < 3. { return false; }
    let heading = track.along(s) * sign;
    scene.junctions.arms[&node].iter().any(|&(j, first)| {
        let Some(next) = &scene.tracks[j] else { return false };
        let away = if first { next.along(0.) } else { -next.along(next.length()) };
        j != index && scene.decks[j] == scene.decks[index] && heading.dot(away) > 0.95
    })
}

/// Paint each measured piece once, either before or after blocking junctions.
pub fn paint_seen(canvas: &mut Canvas, scene: &Scene, index: usize, track: &Track, sight: &Sight, arrows: std::ops::Range<usize>, junction: bool) {
    let road = &scene.roads.roads[index];
    // Roof edges can look like another white line through a turn lane.
    // Reject one only where a neighbouring divider and an arrow agree.
    let arrows: Vec<_> = canvas.paint[arrows].iter().filter(|p| p.evidence == Evidence::Mapped)
        .map(|p| track.locate(p.polygon.centroid())).collect();
    for line in &sight.lines {
        if !line.yellow && arrows.iter().any(|&(s, off)| {
            line.covers(s) && (line.left(s) - off).abs() < 0.7 && sight.lines.iter().any(|other| {
                !other.yellow && other.covers(s) && (1. ..1.6).contains(&(other.left(s) - line.left(s)).abs())
                    && (other.left(s) - off).abs() > 1.2
            })
        }) { continue; }
        // At its median place.
        let mut lefts: Vec<f64> = line.path.iter().map(|p| p[1]).collect();
        lefts.sort_by(f64::total_cmp);
        let left = lefts[lefts.len() / 2];
        let kind = if line.yellow {
            let inner = (road.left.inner_bus || road.right.inner_bus) && left.abs() < road.width / 2. - 2.;
            if inner || road.left.bus || road.right.bus {
                Marking::Bus
            } else if rules::fast(road) && road.left.cycle == 0. && road.right.cycle == 0. {
                // Payment lanes and temporary works can both use yellow.
                if left.abs() > road.width / 2. - 1.2 { Marking::Edge } else { Marking::Lane }
            } else {
                Marking::Cycle
            }
        } else if left.abs() > road.width / 2. - 1.2 { Marking::Edge } else { Marking::Lane };
        // A deck inferred from lane widths often ends on the stripe itself.
        // Keep the whole stripe just inside it when it follows that edge.
        // Never drag paint in from a neighbouring carriageway.
        let width = rules::line_width(road);
        let limit = (road.width - width).max(0.) / 2.;
        // A measured deck can include the shoulder even when the tagged
        // width only counts the lanes. Respect its actual paved extent.
        let room = || line.pieces.iter().any(|p| {
            let (a, b) = (p.from.max(0.), p.to.min(track.length()));
            let s = (a + b) / 2.;
            let l = line.left(s);
            b > a && l.abs() > limit && canvas.paved(scene.decks[index], track.at(s, l + l.signum() * width / 2.))
        });
        let fit = kind == Marking::Edge && rules::fast(road) && road.structure == Structure::Bridge
            && road.width_evidence == Evidence::Inferred && line.path.iter().all(|p| p[1].abs() < road.width / 2. + 0.3) && !room();
        let offset = |s| if fit { line.left(s).clamp(-limit, limit) } else { line.left(s) };
        let ink = |seen: bool| Ink {
            material: if line.yellow { Material::PaintYellow } else { Material::PaintWhite }, kind, deck: scene.decks[index],
            evidence: if seen { Evidence::Detected } else { Evidence::Inferred }, confidence: line.confidence * if seen { 1. } else { 0.5 },
        };
        let [start, end] = scene.junctions.cuts[index];
        let strong = kind == Marking::Lane && !line.yellow && line.confidence >= 0.9 && !rules::fast(road);
        let at_start = strong && start > 0. && through(scene, index, track, line, true);
        let at_end = strong && end > 0. && through(scene, index, track, line, false);
        for p in &line.pieces {
            let (from, to) = (p.from.max(0.), p.to.min(track.length()));
            let enters = start > 0. && from < start;
            let exits = end > 0. && to > track.length() - end;
            let early = p.seen && (enters || exits) && (!enters || at_start) && (!exits || at_end);
            if early != junction { continue; }
            for k in (from / PIECE).floor() as i64..=(to / PIECE).floor() as i64 {
                let (a, b) = ((k as f64 * PIECE).max(from), ((k + 1) as f64 * PIECE).min(to));
                if b - a < 0.3 || !scene.near(track.at((a + b) / 2., 0.)) { continue; }
                // Two roads side by side may both have seen it.
                let shifted = fit && [a, b].iter().any(|&s| line.left(s).abs() > limit);
                canvas.put(ink(p.seen && !shifted), track.ribbon(a, b, width, &offset), 0.6);
            }
        }
    }
}

/// Between places as [station, offset], sorted. None without any.
pub fn between(lefts: &[[f64; 2]], station: f64) -> Option<f64> {
    let i = lefts.partition_point(|l| l[0] < station);
    let (a, b) = (lefts.get(i.max(1) - 1)?, lefts.get(i).or(lefts.last())?);
    Some(if b[0] - a[0] < 1e-6 { a[1] } else { a[1] + (b[1] - a[1]) * ((station - a[0]) / (b[0] - a[0])).clamp(0., 1.) })
}

pub fn paint(canvas: &mut Canvas, scene: &Scene, road: usize, track: &Track, line: &Line, runs: &[Run], left: &dyn Fn(f64) -> f64) {
    let mut runs: Vec<&Run> = runs.iter().collect();
    runs.sort_by_key(|r| r.dash.is_some());
    let motorway = scene.motorway.origin(road).filter(|_| matches!(line.kind, Marking::Edge | Marking::Lane));
    let shared = crate::bores::inner(line) && scene.roads.shared_bores.iter().any(|pair| pair.contains(&road));
    let minimum = if motorway.is_some() { 0.05 } else { 0.3 };
    for run in runs {
        let ink = Ink { material: line.material, kind: line.kind, evidence: line.evidence, confidence: 0., deck: scene.decks[road] };
        let span = if shared { 4. } else { PIECE };
        let (piece, pitch) = run.dash.map_or((span, span), |[on, off]| (on, on + off));
        let phase = if run.dash.is_some() { motorway.unwrap_or_default().rem_euclid(pitch) } else { 0. };
        for k in ((run.from + phase) / pitch).floor() as i64..=((run.to + phase) / pitch).ceil() as i64 {
            let start = k as f64 * pitch - phase;
            // Keep ordinary dashes whole. On a motorway the midpoint may
            // belong to an adjoining piece, so each paints its own part.
            let (from, to) = if run.dash.is_some() && motorway.is_none() {
                if !(run.from..run.to).contains(&(start + piece / 2.)) { continue; }
                (start.max(0.), (start + piece).min(track.length()))
            } else {
                (start.max(run.from), (start + piece).min(run.to))
            };
            if to - from < minimum || !scene.near(track.at((from + to) / 2., 0.)) { continue; }
            // A ramp and a through road can share asphalt for tens of
            // metres. Their nominal edges can even cross. Where a lane
            // continues outside this edge, leave it to measured paint.
            if line.kind == Marking::Edge && scene.roads.roads[road].class == "motorway_link" && scene.roads.roads[road].oneway {
                let outside = |s| track.at(s, line.left.signum() * (scene.roads.roads[road].width / 2. + 1.));
                if [0.2, 0.5, 0.8].iter().all(|t| canvas.paved(ink.deck, outside(from + t * (to - from)))) { continue; }
            }
            let least = if run.dash.is_some() { 0.35 } else { 0. };
            let polygon = track.ribbon(from, to, line.width, left);
            if let Some((other, _)) = shared.then(|| crate::bores::opposite(scene, road, (from + to) * 0.5)).flatten() {
                canvas.across_decks(ink, polygon, other);
            } else {
                canvas.put(ink, polygon, least);
            }
        }
    }
}

/// Bays along the kerb, clear of junctions and crossings.
pub fn bays(canvas: &mut Canvas, scene: &Scene, index: usize, track: &Track, crossings: &[(f64, bool)]) {
    const CLEAR: f64 = 5.;
    let road = &scene.roads.roads[index];
    let ink = Ink { material: Material::PaintWhite, kind: Marking::Parking, evidence: Evidence::Procedural, confidence: 0., deck: scene.decks[index] };
    let cuts = scene.junctions.cuts[index];
    let ends = [if cuts[0] > 0. { cuts[0] + CLEAR } else { 0. }, track.length() - if cuts[1] > 0. { cuts[1] + CLEAR } else { 0. }];
    for (sign, depth) in [(1., road.left.parking), (-1., road.right.parking)] {
        if depth < 1.5 || road.unpaved { continue; }
        // Cars stand along the kerb, or at a right angle to it.
        let pitch = if depth > 3.5 { 2.5 } else { 5.5 };
        let inner = sign * (road.width / 2. - depth);
        let clear = |from: f64, to: f64| from >= ends[0] && to <= ends[1] && crossings.iter().all(|c| to < c.0 - CLEAR || from > c.0 + CLEAR);
        let mut before = false;
        for k in 0..(track.length() / pitch) as usize {
            let from = k as f64 * pitch;
            let bay = clear(from, from + pitch) && scene.near(track.at(from, 0.));
            if bay || before {
                let middle = sign * (road.width / 2. - depth / 2. - 0.05);
                canvas.put(ink, track.ribbon(from - 0.05, from + 0.05, depth - 0.1, &|_| middle), 0.5);
            }
            if bay { canvas.put(ink, track.ribbon(from + 0.05, from + pitch - 0.05, 0.1, &|_| inner), 0.5); }
            before = bay;
        }
    }
}
