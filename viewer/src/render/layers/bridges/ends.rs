//! What carries a deck: ramps between retaining walls beyond its mapped
//! ends, and columns below it. Neither may stand on a road or in our path.
use super::lines::{follow, smooth, stations, Street};
use super::{apart, foot, nearest, Deck, Kind, Sample, Station, ALONGSIDE};
use glam::Vec2;

/// Metres between the places a ramp is tested at.
const STEP: f32 = 4.;
/// How far beyond its end a deck may stay up to get clear of roads, and the
/// road is followed for its ramp, metres.
const SEEK: f32 = 150.;
/// Road between ours and a deck too short to climb there, metres.
const NEARBY: f32 = 120.;
/// A ramp's length in heights of the deck: the least, and with room.
const RUN: [f32; 2] = [3., 14.];
/// A deck that comes down stands on walls below this height, metres.
const WALLED: f32 = 3.;
/// Half the car's own way through, metres.
const OWN: f32 = 2.4;
/// Metres between columns, from a wall or an end, and off every road.
const SPAN: f32 = 24.;
const FIRST: f32 = 7.;
const ROOM: f32 = 1.1;
/// Of the half width, where columns and girders stand.
pub const GIRDER: f32 = 0.64;
/// A deck this narrow stands on single columns.
const NARROW: f32 = 3.;

/// Samples of the route apart from those on deck `k`.
fn others<'a>(route: &'a [Sample], owned: &'a [Option<usize>], k: usize) -> impl Iterator<Item = &'a Sample> + Clone {
    route.iter().zip(owned).filter(move |(_, o)| **o != Some(k)).map(|(s, _)| s)
}

fn near_street(p: Vec2, s: &Street, reach: f32) -> bool {
    let by = reach + s.half;
    !(p.cmplt(s.bounds[0] - by).any() || p.cmpgt(s.bounds[1] + by).any())
        && s.points.windows(2).any(|w| nearest(p, w[0], w[1]).0 < by)
}

/// The road beyond an end, or straight on where the map has none.
struct Exit {
    path: Vec<Vec2>,
    used: Vec<usize>,
}

fn exit(deck: &Deck, e: usize, streets: &[Street]) -> Exit {
    let n = deck.stations.len();
    let (at, before) = if e == 0 { (deck.stations[0].at, deck.stations[1].at) } else { (deck.stations[n - 1].at, deck.stations[n - 2].at) };
    let dir = (at - before).normalize_or(Vec2::Y);
    let road = (deck.kind == Kind::Road).then(|| follow(streets.iter().map(|s| (&s.points[..], super::Flow::Both)), at, dir, SEEK)).flatten();
    let (mut path, used) = road.unwrap_or((vec![at], vec![]));
    let done = super::length(&path);
    if used.is_empty() && done < SEEK {
        path.push(at + dir * SEEK);
    }
    Exit { path, used }
}

/// Whether the end runs into another deck of its level.
fn joins(decks: &[Deck], k: usize, at: Vec2) -> bool {
    decks.iter().enumerate().any(|(i, d)| i != k && d.rank == decks[k].rank && foot(at, &d.line()).is_some_and(|f| f.0 < d.half + 0.5))
}

pub fn ramps(decks: &mut [Deck], streets: &[Street], route: &[Sample], owned: &[Option<usize>]) {
    let exits: Vec<[Option<Exit>; 2]> = (0..decks.len()).map(|k| [0, 1].map(|e| {
        let deck = &decks[k];
        let at = if e == 0 { deck.stations[0].at } else { deck.stations[deck.stations.len() - 1].at };
        (!deck.cut[e] && (!deck.on_our_level() || deck.sunk.is_some_and(|s| s.turns)) && !joins(decks, k, at)).then(|| exit(deck, e, streets))
    })).collect();
    // Our own road goes on beyond the ends as it is.
    for deck in decks.iter_mut().filter(|d| d.on_our_level()) { deck.abutment = deck.cut.map(|cut| !cut); }
    // Roads that come down from a bridge are up there themselves.
    let raised: Vec<usize> = exits.iter().flatten().flatten().flat_map(|x| x.used.iter().take(1).copied()).collect();
    for (k, pair) in exits.iter().enumerate() {
        for (e, exit) in pair.iter().enumerate() {
            let Some(exit) = exit else { continue };
            decks[k].ours |= from_us(&decks[k], exit, others(route, owned, k));
            let (ramp, wall) = ramp(&decks[k], exit, streets, &raised, others(route, owned, k));
            if ramp.is_empty() && decks[k].on_our_level() { continue; }
            if ramp.is_empty() {
                let down = descent(&decks[k], e, streets, others(route, owned, k));
                decks[k].abutment[e] = down.is_empty();
                for (s, (top, solid)) in decks[k].stations.iter_mut().zip(down) { (s.top, s.solid) = (s.top.min(top), s.solid || solid); }
                continue;
            }
            let deck = &mut decks[k];
            if e == 0 {
                let long = ramp.last().map_or(0., |s| s.along);
                deck.mapped = ramp.len()..ramp.len() + deck.stations.len();
                deck.stations.iter_mut().for_each(|s| s.along += long);
                // Outwards so far. A wall now runs to the next station.
                let mut turned: Vec<Station> = ramp.iter().rev().map(|s| Station { along: long - s.along, side: -s.side, solid: false, ..*s }).collect();
                for i in 0..turned.len() {
                    let inner = turned.len() - 1 - i;
                    turned[i].solid = if inner > 0 { ramp[inner - 1].solid } else { wall };
                }
                turned.append(&mut deck.stations);
                deck.stations = turned;
            } else {
                let long = deck.stations.last().map_or(0., |s| s.along);
                if let Some(s) = deck.stations.last_mut() { s.solid = wall; }
                deck.stations.extend(ramp.iter().map(|s| Station { along: long + s.along, ..*s }));
            }
        }
    }
}

/// Whether we drive the road that leads to this end, close to it.
fn from_us<'a>(deck: &Deck, exit: &Exit, mut route: impl Iterator<Item = &'a Sample>) -> bool {
    !exit.used.is_empty() && route.any(|r| foot(r.at, &exit.path).is_some_and(|(d, _, dir, along)| {
        d < deck.half.min(4.) && along < NEARBY && r.heading.perp_dot(dir).abs() < ALONGSIDE
    }))
}

/// Cross-sections from just past the end of the deck down to the ground.
/// Empty where there is no room. Also whether the first wall stands right at
/// the end.
fn ramp<'a>(deck: &Deck, exit: &Exit, streets: &[Street], raised: &[usize], route: impl Iterator<Item = &'a Sample> + Clone) -> (Vec<Station>, bool) {
    let height = deck.stations[deck.mapped.start].top;
    let line = resample(&smooth(&exit.path));
    let places = stations(&line, deck.half, height);
    let touches = |s: &Station| streets.iter().enumerate().any(|(i, r)| {
        near_street(s.at, r, deck.half - 0.6) && !exit.used.contains(&i) && !raised.contains(&i) && !meets(r, &exit.path)
    });
    // We drive that very road further on: it is down by then.
    let on = |s: &Station| route.clone().any(|r| r.at.distance(s.at) < deck.half.min(4.) && r.heading.dot(s.side).abs() < ALONGSIDE);
    let ours = |s: &Station| route.clone().any(|r| r.at.distance(s.at) < deck.half + OWN);
    let limit = if exit.used.is_empty() { places.len() } else { places.iter().position(on).unwrap_or(places.len()) };
    let free: Vec<bool> = places[..limit].iter().map(|s| !touches(s) && !ours(s)).collect();
    let least = (RUN[0] * height / STEP).ceil() as usize;
    let most = (if deck.kind == Kind::Path { RUN[0] + 1. } else { RUN[1] } * height / STEP).ceil() as usize;
    // Stay up until there is a clear stretch long enough to come down on.
    let Some(from) = (0..limit).find(|&i| i + least < limit && free[i..=i + least].iter().all(|&f| f)) else { return (vec![], false) };
    let run = free[from..].iter().take(most + 1).take_while(|f| **f).count() - 1;
    let ramp = places[1..=from + run].iter().enumerate().map(|(i, s)| {
        let i = i + 1;
        let t = i.saturating_sub(from) as f32 / run as f32;
        // Just into the ground, so the foot leaves no edge.
        Station { top: height - (height + 0.1) * (t * t * (3. - 2. * t)), solid: i >= from && i < from + run, ..*s }
    }).collect();
    (ramp, from == 0)
}

/// Without room for a ramp, often at a junction, the deck itself comes down
/// before its end, as far as nothing passes below. Per station the height
/// and whether walls reach down from it.
fn descent<'a>(deck: &Deck, e: usize, streets: &[Street], route: impl Iterator<Item = &'a Sample> + Clone) -> Vec<(f32, bool)> {
    let end = if e == 0 { 0. } else { deck.stations[deck.stations.len() - 1].along };
    let from = |s: &Station| (s.along - end).abs();
    let height = deck.stations.iter().map(|s| s.top).fold(0., f32::max);
    // The road it ends at is at ground level too.
    let at = deck.stations[if e == 0 { 0 } else { deck.stations.len() - 1 }].at;
    let blocked = |s: &Station| streets.iter().any(|r| near_street(s.at, r, deck.half - 0.6) && !near_street(at, r, deck.half + 1.))
        || route.clone().any(|r| r.at.distance(s.at) < deck.half + OWN);
    let room = deck.stations.iter().filter(|s| blocked(s)).map(from).fold(f32::MAX, f32::min) - STEP;
    let run = room.min(RUN[1] * height).min(deck.stations.iter().map(from).fold(0., f32::max) * 0.45);
    if run < RUN[0] * height { return vec![]; }
    deck.stations.iter().map(|s| {
        let t = (from(s) / run).min(1.);
        let top = (height + 0.1) * (t * t * (3. - 2. * t)) - 0.1;
        (top, top < WALLED)
    }).collect()
}

/// A road that starts, ends or turns off where the path goes.
fn meets(street: &Street, path: &[Vec2]) -> bool {
    [street.points[0], street.points[street.points.len() - 1]].iter().any(|&p| foot(p, path).is_some_and(|f| f.0 < 1.))
}

fn resample(line: &[Vec2]) -> Vec<Vec2> {
    let mut out = vec![line[0]];
    let mut left = STEP;
    for w in line.windows(2) {
        let long = w[0].distance(w[1]);
        let mut at = left;
        while at <= long {
            out.push(w[0].lerp(w[1], at / long));
            at += STEP;
        }
        left = at - long;
    }
    out
}

/// The cross-section at some metres along.
fn section(deck: &Deck, along: f32) -> Option<(Station, bool)> {
    let i = deck.stations.partition_point(|s| s.along <= along).checked_sub(1)?;
    let (a, b) = (deck.stations[i], *deck.stations.get(i + 1)?);
    let t = (along - a.along) / (b.along - a.along).max(1e-3);
    Some((Station { at: a.at.lerp(b.at, t), side: a.side.lerp(b.side, t).normalize_or(a.side), top: a.top + (b.top - a.top) * t, ..a }, a.solid))
}

pub fn columns(decks: &mut [Deck], ways: [&[Street]; 2], route: &[Sample], owned: &[Option<usize>]) {
    let below: Vec<_> = decks.iter().map(|d| (d.rank, d.half, super::bounds(&d.line()), d.line())).collect();
    for (k, deck) in decks.iter_mut().enumerate() {
        let clear = |p: Vec2| !ways.iter().flat_map(|w| w.iter()).any(|s| near_street(p, s, ROOM))
            && !others(route, owned, k).any(|r| r.at.distance(p) < OWN + ROOM)
            && !below.iter().any(|(rank, half, area, line)| *rank < deck.rank && !apart([p, p], *area, half + ROOM) && foot(p, line).is_some_and(|f| f.0 < half + ROOM));
        let end = deck.stations.last().map_or(0., |s| s.along);
        let mut columns = vec![];
        let mut at = FIRST;
        while at < end - FIRST {
            let mut best: Vec<(Vec2, f32)> = vec![];
            for shift in [0., 3., -3., 6., -6., 9., -9.] {
                let Some((s, solid)) = section(deck, at + shift) else { continue };
                if solid || s.top < 3.5 { continue; }
                let across: &[f32] = if deck.half < NARROW { &[0.] } else { &[-GIRDER, GIRDER] };
                let found: Vec<_> = across.iter().filter(|&&x| x == 0. || s.half[usize::from(x > 0.)] >= GIRDER * deck.half)
                    .map(|x| s.at + s.side * (x * deck.half)).filter(|&p| clear(p)).map(|p| (p, s.top)).collect();
                if found.len() > best.len() { best = found; }
                if best.len() == across.len() { break; }
            }
            columns.append(&mut best);
            at += SPAN;
        }
        deck.columns = columns;
    }
}
