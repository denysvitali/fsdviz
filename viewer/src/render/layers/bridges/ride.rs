//! Which decks we drive on and which pass overhead, from the driven route
//! and the roads on the map. A viaduct and the street below it can lie
//! within a metre of each other, and the map several metres off both.
use super::tunnel::{self, Beside, STRAYS};
use super::{apart, bounds, foot, length, lines, nearest, Deck, Stand, Works, ALONGSIDE, LEVEL};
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

/// A point of the route about the anchor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    pub at: Vec2,
    pub heading: Vec2,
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
            out.push(Sample { at: w[0].lerp(w[1], (due - done) / long), heading: (w[1] - w[0]) / long, meters: meters + due });
            due += STEP;
        }
        done += long;
    }
    out
}

impl Works {
    /// The deck each sample drives on: the likeliest way along the map as a
    /// whole. A street below a viaduct may well be nearer, but we only
    /// change between roads that meet.
    pub fn owned(&self, route: &[Sample]) -> Vec<Option<usize>> {
        let lines: Vec<Vec<Vec2>> = self.decks.iter().map(|d| d.line()).collect();
        let n = lines.len();
        let line = |w: usize| if w < n { &lines[w][..] } else { &self.streets[w - n].points[..] };
        let areas: Vec<_> = (0..n + self.streets.len()).map(|w| if w < n { bounds(line(w)) } else { self.streets[w - n].bounds }).collect();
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
                let flow = if w < n { self.decks[w].flow } else { self.streets[w - n].flow };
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
        let mut out = vec![None; route.len()];
        let mut at: Option<usize> = None;
        for i in (0..route.len()).rev() {
            let here = &steps[i];
            let k = at.unwrap_or_else(|| (0..here.len()).min_by(|&a, &b| here[a].1.total_cmp(&here[b].1)).unwrap_or(0));
            out[i] = Some(here[k].0).filter(|&w| w < n);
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

    /// Live can't know the route. Follow a road we are facing, if any.
    pub fn ahead(&self, at: Vec2, heading: Vec2, metres: f32) -> Vec<Vec2> {
        let decks: Vec<Vec<Vec2>> = self.decks.iter().map(Deck::line).collect();
        let lines = decks.iter().map(|l| &l[..]).chain(self.streets.iter().chain(&self.under).map(|s| &s.points[..])).chain(self.tubes.iter().map(|t| &t.line[..]));
        let mine = lines.clone().filter_map(|l| foot(at, l).map(|f| (f, l)))
            .filter(|(f, _)| f.0 < LIMITS[0] * 0.6 && f.2.perp_dot(heading).abs() < ALONGSIDE)
            .min_by(|a, b| a.0.0.total_cmp(&b.0.0));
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
        if left > 0. && path.len() > 1 {
            let n = path.len();
            let dir = (path[n - 1] - path[n - 2]).normalize_or_zero();
            if let Some((more, _)) = lines::follow(lines, path[n - 1], dir, left) { path.extend_from_slice(&more[1..]); }
        }
        path
    }

    /// The tunnel the route so far leads into, the place in it beside us, and
    /// how far that is from its end ahead.
    pub fn enclosed(&self, route: &[Sample], at: Vec2, heading: Vec2) -> Option<(usize, Vec2, f32)> {
        let tubes = |at: Vec2, heading: Vec2| self.tubes.iter().enumerate().filter_map(move |(k, t)| foot(at, &t.line).map(|f| (f, k)))
            .filter(move |(f, _)| f.0 < STRAYS && f.2.perp_dot(heading).abs() < ALONGSIDE).min_by(|a, b| a.0.0.total_cmp(&b.0.0));
        let ((_, q, dir, done), k) = tubes(at, heading)?;
        let beside = |s: &Sample| {
            let along = |p: Vec2, line: &[Vec2]| foot(p, line).filter(|f| f.2.perp_dot(s.heading).abs() < ALONGSIDE).map(|f| f.0);
            let ground = self.streets.iter().filter(|o| !apart([s.at; 2], o.bounds, STRAYS)).filter_map(|o| along(s.at, &o.points)).fold(f32::INFINITY, f32::min);
            Beside {
                ground, tunnel: tubes(s.at, s.heading).map_or(f32::INFINITY, |t| t.0.0),
                portal: self.tubes.iter().any(|t| t.portals().any(|p| p.distance(s.at) < STRAYS)),
            }
        };
        if tunnel::inside(route.iter().map(beside)).last() != Some(&true) { return None; }
        Some((k, q, if dir.dot(heading) < 0. { done } else { length(&self.tubes[k].line) - done }))
    }

    /// The way ahead from a place in a tunnel. Without GPS we are `astray`
    /// beside its line, go on alongside and meet it at its end, `left` on.
    pub fn alongside(&self, from: Vec2, astray: Vec2, mut left: f32, heading: Vec2, metres: f32) -> Vec<Vec2> {
        const BACK: f32 = 100.;
        let mut before = from;
        self.ahead(from, heading, metres).into_iter().map(|p| {
            left -= p.distance(std::mem::replace(&mut before, p));
            p + astray * (left / BACK).clamp(0., 1.)
        }).collect()
    }

    /// Leaving a forecourt, the car can face straight across the street.
    /// Survey the slope along that street. Projecting the heading through
    /// the far bank would give the street the grade of the hillside.
    pub fn crossing(&self, at: Vec2, heading: Vec2) -> Vec<Vec2> {
        let nearest = self.streets.iter().filter_map(|s| foot(at, &s.points))
            .filter(|f| f.0 < 6.).min_by(|a, b| a.0.total_cmp(&b.0));
        let Some((_, q, along, _)) = nearest else { return vec![] };
        self.ahead(q, if heading.dot(along) < 0. { -along } else { along }, WINDOW)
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
