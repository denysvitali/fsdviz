//! Which decks we drive on and which pass overhead, from the driven route
//! and the roads on the map. A viaduct and the street below it can lie
//! within a metre of each other, and the map several metres off both.
use super::tunnel::{self, Beside, BACK, STRAYS};
use super::{apart, bounds, foot, length, lines::{self, Street}, nearest, Deck, Flow, Stand, Works, ALONGSIDE, LEVEL};
use glam::Vec2;

/// Metres between samples of the route.
pub const STEP: f32 = 4.;
/// Map and GPS disagree by about this much, sideways and in direction.
const SPREAD: [f32; 2] = [4., 0.25];
/// Farther off, or more askew, a road is no candidate.
const LIMITS: [f32; 2] = [14., 0.5];
/// The disagreement lasts for about this many samples (160 m), so they are
/// one piece of evidence, not many.
const LASTING: f32 = 40.;
/// Cost of driving against the traffic, as a sample.
const AGAINST: f32 = 25.;
/// Cost of a sample on no mapped road, of turning into a road that meets
/// this one, and of changing to one that doesn't.
const ASTRAY: f32 = 6.;
const TURN: f32 = 0.4;
const LEAP: f32 = 15.;
/// Two roads meet where an end of one is this near the other, metres.
const TOUCH: f32 = 2.5;
/// Road on either side of a deck of ours that belongs to it, metres.
const APPROACH: f32 = 40.;
pub const LEADS: usize = (APPROACH / STEP) as usize;
/// Route that matters around the car, metres. A loop can pass under the
/// deck it leads to: whichever comes sooner counts.
pub const WINDOW: f32 = 250.;
/// Samples of the route so far that tell which road we are on.
pub const EVIDENCE: usize = 50;

/// A point of the route about the anchor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    pub at: Vec2,
    pub heading: Vec2,
    /// Time of the observation, used only on the driven route.
    pub time: f64,
    /// Metres driven.
    pub meters: f32,
}

/// Samples along a path that starts after `meters`.
pub fn along(path: &[Vec2], meters: f32) -> Vec<Sample> {
    let mut out = vec![];
    let (mut due, mut done) = (STEP, 0.);
    for w in path.windows(2) {
        let long = w[0].distance(w[1]);
        while due <= done + long {
            out.push(Sample { at: w[0].lerp(w[1], (due - done) / long), heading: (w[1] - w[0]) / long, time: 0., meters: meters + due });
            due += STEP;
        }
        done += long;
    }
    out
}

impl Works {
    /// The deck each sample drives on.
    pub fn owned(&self, route: &[Sample]) -> Vec<Option<usize>> {
        self.ridden(route).into_iter().map(|w| Some(w).filter(|&w| w < self.decks.len())).collect()
    }

    /// The way each sample drives on, of [`Self::ahead`]'s, `usize::MAX` for
    /// none: the likeliest along the map as a whole. A street below a viaduct
    /// may well be nearer, but we only change between roads that meet.
    pub fn ridden(&self, route: &[Sample]) -> Vec<usize> {
        let lines: Vec<Vec<Vec2>> = self.decks.iter().map(|d| d.line()).collect();
        let n = lines.len();
        let streets: Vec<&Street> = self.streets.iter().chain(&self.under).collect();
        let m = n + streets.len();
        let line = |w: usize| if w < n { &lines[w][..] } else if w < m { &streets[w - n].points[..] } else { &self.tubes[w - m].line[..] };
        let areas: Vec<_> = (0..m + self.tubes.len()).map(|w| if w < n { bounds(line(w)) } else if w < m { streets[w - n].bounds } else { self.tubes[w - m].bounds }).collect();
        let mut known = std::collections::HashMap::new();
        let mut meet = |a: usize, b: usize| *known.entry((a.min(b), a.max(b))).or_insert_with(|| {
            let (a, b) = (a.min(b), a.max(b));
            let ends = |w: usize, of: usize| { let l = line(w); [l[0], l[l.len() - 1]].iter().any(|&p| foot(p, line(of)).is_some_and(|f| f.0 < TOUCH)) };
            // A street that ends below a deck doesn't lead onto it.
            !apart(areas[a], areas[b], TOUCH) && (ends(a, b) || (b < n || a >= n) && ends(b, a))
        });
        // Per sample its candidates: way, total cost, the one before.
        let mut steps: Vec<Vec<(usize, f32, usize)>> = Vec::with_capacity(route.len());
        let nowhere = usize::MAX;
        for (i, s) in route.iter().enumerate() {
            let mut here = vec![(nowhere, ASTRAY / LASTING, 0)];
            for w in (0..areas.len()).filter(|&w| !apart([s.at, s.at], areas[w], LIMITS[0])) {
                let flow = if w < n { self.decks[w].flow } else if w < m { streets[w - n].flow } else { self.tubes[w - m].flow };
                let best = line(w).windows(2).filter_map(|e| {
                    let dir = (e[1] - e[0]).normalize_or_zero();
                    let askew = dir.perp_dot(s.heading).abs();
                    let wrong = if flow.allows(dir.dot(s.heading)) { 0. } else { AGAINST };
                    let d = nearest(s.at, e[0], e[1]).0;
                    (askew < LIMITS[1] && d < LIMITS[0]).then(|| (d / SPREAD[0]).powi(2) + (askew / SPREAD[1]).powi(2) + wrong)
                }).min_by(f32::total_cmp);
                if let Some(cost) = best { here.push((w, cost / LASTING, 0)); }
            }
            let joined = i > 0 && (s.meters - route[i - 1].meters).abs() < 3. * STEP && s.at.distance(route[i - 1].at) < 3. * STEP;
            if let Some(before) = steps.last().filter(|_| joined) {
                for (w, cost, from) in &mut here {
                    let (k, best) = before.iter().enumerate().map(|(k, b)| {
                        let change = if b.0 == *w { 0. } else if b.0 == nowhere || *w == nowhere { LEAP * 0.5 } else if meet(b.0, *w) { TURN } else { LEAP };
                        (k, b.1 + change)
                    }).min_by(|a, b| a.1.total_cmp(&b.1)).expect("nowhere is always one");
                    (*cost, *from) = (*cost + best, k);
                }
            }
            steps.push(here);
        }
        let mut out = vec![nowhere; route.len()];
        let mut at: Option<usize> = None;
        for i in (0..route.len()).rev() {
            let here = &steps[i];
            let k = at.unwrap_or_else(|| (0..here.len()).min_by(|&a, &b| here[a].1.total_cmp(&here[b].1)).unwrap_or(0));
            out[i] = here[k].0;
            let joined = i > 0 && (route[i].meters - route[i - 1].meters).abs() < 3. * STEP && route[i].at.distance(route[i - 1].at) < 3. * STEP;
            at = joined.then_some(here[k].2);
        }
        out
    }

    /// How each deck stands to the car after `meters`.
    pub fn stands(&self, route: &[Sample], owned: &[Option<usize>], meters: f32) -> Vec<Stand> {
        let level = |i: usize| owned[i].map_or(0, |k| self.decks[k].rank);
        let near = route.partition_point(|s| s.meters < meters - WINDOW)..route.partition_point(|s| s.meters <= meters + WINDOW);
        // The road just before and after a deck of ours leads onto it,
        // however the two overlap on the map.
        let leads = LEADS;
        let mine: Vec<usize> = (0..self.decks.len()).filter(|&k| owned[near.clone()].contains(&Some(k))).collect();
        self.decks.iter().enumerate().map(|(k, deck)| {
            let line = deck.line();
            let ours = |i: usize| owned[i.saturating_sub(leads)..(i + leads + 1).min(owned.len())].contains(&Some(k));
            let over = |i: usize| foot(route[i].at, &line).is_some_and(|(d, q, dir, _)| d < deck.half + 1.5 && (route[i].at - q).dot(dir).abs() < 0.5);
            let away = |i: usize| (route[i].meters - meters).abs();
            // The next place where we drive on it or pass under it.
            let meeting = near.clone().filter(|&i| ours(i) || over(i)).min_by(|&a, &b| away(a).total_cmp(&away(b)));
            // The other carriageway of our own bridge is on our level.
            let twin = meeting.is_none() && mine.iter().any(|&j| self.decks[j].rank == deck.rank && lines::beside(&self.decks[j].line(), &line));
            // One we never meet is as high above us as along most of it.
            let beside = || {
                let mut found: Vec<(u8, usize)> = line.iter().step_by(line.len().div_ceil(16)).filter_map(|p| {
                    near.clone().min_by(|&a, &b| route[a].at.distance_squared(*p).total_cmp(&route[b].at.distance_squared(*p)))
                }).map(|i| (level(i), i)).collect();
                found.sort_unstable();
                found.get(found.len() / 2).map(|f| f.1)
            };
            let at = meeting.or_else(beside);
            let base = at.map_or(0, level);
            let own = meeting.map_or(deck.ours, ours);
            let blocked = |part: std::ops::Range<usize>| near.clone().any(|i| owned[i].is_none() && deck.solid_at(route[i].at, part.clone()));
            Stand {
                presence: f32::from(!own && !twin && deck.rank > base),
                drop: LEVEL * f32::from(base.min(deck.rank)),
                ramps: [0..deck.mapped.start + 1, deck.mapped.end - 1..deck.stations.len()].map(|part| f32::from(!blocked(part))),
                road: at.map_or([Vec2::splat(1e4), Vec2::Y], |i| [route[i].at, route[i].heading]),
                low: 0.,
            }
        }).collect()
    }

    /// Live can't know the route. Follow the road we are on, or else the
    /// nearest one we are facing, if any.
    pub fn ahead(&self, at: Vec2, heading: Vec2, metres: f32, on: Option<usize>) -> Vec<Vec2> {
        let decks: Vec<Vec<Vec2>> = self.decks.iter().map(Deck::line).collect();
        let lines = decks.iter().zip(&self.decks).map(|(l, d)| (&l[..], d.flow))
            .chain(self.streets.iter().chain(&self.under).map(|s| (&s.points[..], s.flow)))
            .chain(self.tubes.iter().map(|t| (&t.line[..], t.flow)));
        let beside = |(l, flow): (_, Flow)| foot(at, l).filter(|f| flow.allows(f.2.dot(heading)) && f.0 < LIMITS[0] * 0.6 && f.2.perp_dot(heading).abs() < ALONGSIDE).map(|f| (f, l));
        let mine = on.and_then(|w| lines.clone().nth(w)).and_then(beside)
            .or_else(|| lines.clone().filter_map(beside).min_by(|a, b| a.0.0.total_cmp(&b.0.0)));
        let Some(((_, q, dir, done), line)) = mine else { return vec![] };
        let mut rest: Vec<Vec2> = line.to_vec();
        let mut from = done;
        if dir.dot(heading) < 0. {
            rest.reverse();
            from = length(line) - done;
        }
        let mut path = vec![q];
        let mut walked = 0.;
        for w in rest.windows(2) {
            walked += w[0].distance(w[1]);
            if walked > from + 0.1 { path.push(w[1]); }
        }
        let left = metres - length(&path);
        if left > 0. {
            let n = path.len();
            // Right at its end, or a little past.
            let dir = if n > 1 { (path[n - 1] - path[n - 2]).normalize_or_zero() } else { heading };
            if let Some((more, _)) = lines::follow(lines, path[n - 1], dir, left) { path.extend_from_slice(&more[1..]); }
        }
        path
    }

    /// How far each position of a route is off the road it must be on. Without
    /// GPS it strays from a tunnel, and takes a while to come back after its
    /// end: until then we are still on the road that goes on there.
    pub fn astray(&self, route: &[Sample], lanes: impl Fn(f64) -> Option<[f32; 2]>) -> Vec<Vec2> {
        /// From the edge of the road at least, metres.
        const EDGE: f32 = 2.;
        let mut out = vec![Vec2::ZERO; route.len()];
        let tube = |s: &Sample| self.tubes.iter().enumerate().filter(|(_, t)| !apart([s.at; 2], t.bounds, STRAYS)).filter_map(|(k, t)| tunnel::beside(s, &t.line, t.flow).map(|f| (f, k)))
            .filter(|(f, _)| f.0 < STRAYS).min_by(|a, b| a.0.0.total_cmp(&b.0.0));
        let near: Vec<_> = route.iter().map(tube).collect();
        if near.iter().all(Option::is_none) { return out; }
        let inside = tunnel::inside(route.iter().zip(&near).map(|(s, tube)| {
            Beside {
                ground: self.streets.iter().filter(|o| !apart([s.at; 2], o.bounds, STRAYS)).filter_map(|o| tunnel::beside(s, &o.points, o.flow).map(|f| f.0)).fold(f32::INFINITY, f32::min),
                tunnel: tube.map_or(f32::INFINITY, |t| t.0.0),
                portal: self.tubes.iter().any(|t| t.portals().any(|p| p.distance(s.at) < STRAYS)),
            }
        }));
        let (mut by, mut own, mut past, mut line) = (Vec2::ZERO, 0, f32::INFINITY, vec![]);
        for (i, s) in route.iter().enumerate() {
            let beyond = |q: Vec2, dir: Vec2, tube: usize| {
                // The map can run either way. Reserve space on the side we
                // drift towards for the neighbouring lanes as well as ours.
                // A diverging slip lane must never push us past the middle.
                let left = if dir.dot(s.heading) >= 0. { dir.perp() } else { -dir.perp() };
                let aside = (s.at - q).dot(left);
                let half = self.tubes[tube].half;
                let width = lanes(s.time).map_or(EDGE, |h| h[usize::from(aside < 0.)]);
                let limit = (half - width.max(EDGE)).max(0.);
                left * (aside - aside.clamp(-limit, limit))
            };
            if inside[i] {
                if let Some(((_, q, dir, _), k)) = near[i] {
                    (by, own, past, line) = (beyond(q, dir, k), k, 0., vec![]);
                }
            } else if past < BACK && by != Vec2::ZERO {
                past += s.at.distance(route[i - 1].at);
                if line.is_empty() { line = self.ahead(route[i - 1].at - by, s.heading, 2. * BACK, Some(self.decks.len() + self.streets.len() + self.under.len() + own)); }
                // It only comes back. Farther off, we took another road.
                if let Some((_, q, dir, _)) = foot(s.at, &line) {
                    let left = beyond(q, dir, own);
                    if left.dot(by) <= 0. { by = Vec2::ZERO } else if left.length() < by.length() { by = left }
                }
            } else { by = Vec2::ZERO }
            out[i] = by;
        }
        out
    }

    /// Leaving a forecourt, the car can face straight across the street.
    /// Survey the slope along that street. Projecting the heading through
    /// the far bank would give the street the grade of the hillside.
    pub fn crossing(&self, at: Vec2, heading: Vec2) -> Vec<Vec2> {
        let nearest = self.streets.iter().filter_map(|s| foot(at, &s.points))
            .filter(|f| f.0 < 6.).min_by(|a, b| a.0.total_cmp(&b.0));
        let Some((_, q, along, _)) = nearest else { return vec![] };
        self.ahead(q, if heading.dot(along) < 0. { -along } else { along }, WINDOW, None)
    }
}

impl Deck {
    /// Whether a point is inside the retaining walls of a ramp.
    fn solid_at(&self, p: Vec2, part: std::ops::Range<usize>) -> bool {
        self.stations[part].windows(2).filter(|w| w[0].solid && w[0].top > 0.5).any(|w| {
            let (d, q) = nearest(p, w[0].at, w[1].at);
            d < self.half - 0.3 && (p - q).dot(w[0].side).abs() > d - 0.1
        })
    }
}
