//! Which sides of a street have a sidewalk. That is a matter of the place: it
//! follows from the map around it (town.rs) and, on our road, from the kerbs
//! measured along it (laid/walks.rs). It never asks where the car is or where
//! a map grid begins.
use super::network::Way;
use super::raster::Segment;
use super::town::{About, Lane};
use super::{Grid, Vec2};

/// Metres along a street that have a say in whether a place has a sidewalk.
pub const REACH: f32 = KERBS + GAP + LEAST + RETURN;
/// The least pitch of stations that follows the map.
pub const PITCH: f32 = 4.;
/// Kerbs are judged by those this far to either side.
const KERBS: f32 = 30.;
/// Up to this long a break is a driveway or doubt, but for a wall or rails.
const GAP: f32 = 80.;
/// Nobody builds a shorter sidewalk.
const LEAST: f32 = 40.;
/// One narrows away over the length of a kerb return.
const RETURN: f32 = 4.;

/// What the map says about one side of a street.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Side {
    /// Rails, water or another carriageway leave no room, or it is out of
    /// town.
    #[default]
    Never,
    /// A lesser road past lots, and nothing shows that people walk there. A
    /// measured kerb does.
    Kerbed,
    /// A sidewalk, unless there is a wall.
    Town,
}

/// One side of a street at a place along it.
#[derive(Clone, Copy, Debug)]
pub struct Station {
    /// Metres along the street, rising.
    pub at: f32,
    pub side: Side,
    /// What is at the kerb: 1 a raised one, 0 a wall, a half neither or
    /// unknown.
    pub lined: f32,
}

/// How much of a sidewalk's width each station has, 0 to 1, evenly in
/// between. Only stations within [`REACH`] of one count, so any stretch can be
/// asked for with that much around it: the next goes on where it ends. The
/// first and last stand for what lies beyond.
pub fn sidewalk(stations: &[Station]) -> Vec<f32> {
    let n = stations.len();
    let at = |i: usize| stations[i].at;
    let (mut from, mut to) = (0, 0);
    let kerbs: Vec<f32> = (0..n).map(|i| {
        while at(i) - at(from) > KERBS { from += 1; }
        while to < n && at(to) - at(i) <= KERBS { to += 1; }
        stations[from..to].iter().map(|s| s.lined).sum::<f32>() / (to - from) as f32
    }).collect();
    let mut walk: Vec<bool> = stations.iter().zip(&kerbs).map(|(s, &kerb)| match s.side {
        Side::Never => false,
        Side::Kerbed => kerb > 0.55,
        Side::Town => kerb > 0.2,
    }).collect();
    let mut turn = |value: bool, least: f32, keep: &dyn Fn(usize) -> bool| {
        let mut from = 0;
        while from < n {
            let to = (from..n).find(|&k| walk[k] != walk[from]).unwrap_or(n);
            // One that reaches the end goes on.
            if walk[from] == value && from > 0 && to < n && at(to) - at(from) < least && (from..to).all(keep) {
                walk[from..to].fill(!value);
            }
            from = to;
        }
    };
    turn(false, GAP, &|k| stations[k].side != Side::Never && kerbs[k] > 0.3);
    turn(true, LEAST, &|_| true);
    // The width by the nearest station without, on either side.
    let mut width = vec![1_f32; n];
    let (mut before, mut after) = (f32::NEG_INFINITY, f32::INFINITY);
    for i in 0..n {
        if !walk[i] { before = at(i); }
        width[i] = width[i].min((at(i) - before) / RETURN);
    }
    for i in (0..n).rev() {
        if !walk[i] { after = at(i); }
        width[i] = width[i].min((after - at(i)) / RETURN);
    }
    width
}

/// A straight piece of street with its sidewalks, left and right.
#[derive(Clone, Copy, Debug)]
pub struct Piece {
    pub road: Segment,
    pub sides: [Beside; 2],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Beside {
    /// How wide the sidewalk is at either end of the piece, 0 to 1.
    pub width: [f32; 2],
    /// Not even a measured kerb would have one.
    pub never: bool,
}

/// The pieces of `way` that meet the grid about the town's origin, by the map
/// alone: without a sidewalk where the town isn't known yet. `place` moves
/// the way there. Returns the places looked up.
pub fn pieces(town: &About, grid: Grid, way: &Way, place: impl Fn(Vec2) -> Vec2, out: &mut Vec<Piece>) -> usize {
    let line: Vec<Vec2> = way.line.iter().map(|&p| place(p)).collect();
    let mut long = vec![0_f32];
    for w in line.windows(2) { long.push(long[long.len() - 1] + w[0].distance(w[1])); }
    let segment = |a: Vec2, b: Vec2| Segment { a, b, half: way.half, ends: [false; 2], structure: way.structure, class: way.class };
    let drawn = |i: usize| segment(line[i], line[i + 1]).on_grid(grid);
    let Some(first) = (0..line.len().saturating_sub(1)).find(|&i| drawn(i)) else { return 0 };
    let last = (first..line.len() - 1).rfind(|&i| drawn(i)).unwrap_or(first);
    let (from, to) = (long[first] - REACH, long[last + 1] + REACH);
    // What a place is told may not depend on where the way was cut.
    let mut places = vec![];
    for i in (0..line.len() - 1).filter(|&i| long[i + 1] >= from && long[i] <= to) {
        let (a, b) = (line[i], line[i + 1]);
        let steps = ((long[i + 1] - long[i]) / grid.pitch).ceil().max(1.) as usize;
        let along = (b - a).normalize_or_zero();
        let end = usize::from(i + 2 == line.len() || long[i + 1] > to);
        places.extend((0..steps + end).map(|k| {
            let t = k as f32 / steps as f32;
            (long[i] + (long[i + 1] - long[i]) * t, a.lerp(b, t), along)
        }));
    }
    if places.len() < 2 { return 0; }
    let lane = Lane::of(way);
    let told: Vec<Option<[Side; 2]>> = places.iter().map(|&(_, p, along)| town.beside(p, along, &lane)).collect();
    let widths = [0, 1].map(|side| sidewalk(&places.iter().zip(&told).map(|(p, t)| Station { at: p.0, side: t.map_or(Side::Never, |t| t[side]), lined: 0.5 }).collect::<Vec<_>>()));
    let first = out.len();
    for i in 1..places.len() {
        let road = segment(places[i - 1].1, places[i].1);
        let sides = [0, 1].map(|s| Beside { width: [widths[s][i - 1], widths[s][i]], never: [i - 1, i].iter().all(|&i| told[i].is_some_and(|t| t[s] == Side::Never)) });
        if !road.on_grid(grid) { continue; }
        // An even stretch of a straight line is one piece.
        let even = sides.iter().all(|s| s.width[0] == s.width[1]);
        match out[first..].last_mut() {
            Some(last) if even && last.sides == sides && last.road.b == road.a && places[i - 1].2 == places[i.saturating_sub(2)].2 => last.road.b = road.b,
            _ => out.push(Piece { road, sides }),
        }
    }
    places.len()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn walk(tell: impl Fn(f32) -> (Side, f32), long: f32) -> impl Fn(f32) -> f32 {
        let stations: Vec<_> = (0..=(long / PITCH) as usize).map(|i| i as f32 * PITCH).map(|at| Station { at, side: tell(at).0, lined: tell(at).1 }).collect();
        let widths = sidewalk(&stations);
        move |at| widths[(at / PITCH) as usize]
    }

    #[test]
    fn any_stretch_asked_for_alone_goes_on_where_the_last_ended() {
        let mut dice = 7_u32;
        let mut roll = |n: u32| { dice = dice.wrapping_mul(1_664_525).wrapping_add(1_013_904_223); (dice >> 16) % n };
        let mut stations = vec![];
        let mut at = 0.;
        while stations.len() < 3000 {
            let (side, lined) = ([Side::Never, Side::Kerbed, Side::Town, Side::Town][roll(4) as usize], roll(5) as f32 * 0.25);
            for _ in 0..roll(20) {
                at += 1. + 0.5 * roll(7) as f32;
                stations.push(Station { at, side, lined });
            }
        }
        let whole = sidewalk(&stations);
        assert!([0., 1.].iter().all(|v| whole.iter().filter(|w| *w == v).count() > 300));
        for first in (0..stations.len() - 400).step_by(37) {
            let part = &stations[first..first + 400];
            let sure = |s: &Station| s.at - part[0].at > REACH && part[399].at - s.at > REACH;
            for (i, _) in part.iter().enumerate().filter(|(_, s)| sure(s)) {
                assert_eq!(sidewalk(part)[i], whole[first + i]);
            }
        }
    }

    #[test]
    fn a_sidewalk_goes_on_past_doubt_and_ends_at_a_wall_or_rails() {
        let kerb = |at: f32| if (100. ..160.).contains(&at) || at > 230. { (Side::Kerbed, 1.) } else { (Side::Kerbed, 0.5) };
        let over = walk(kerb, 400.);
        assert_eq!([20., 130., 190., 220., 300.].map(over), [0., 1., 1., 1., 1.]);
        let wall = walk(|at| (Side::Town, if (100. ..180.).contains(&at) { 0. } else { 0.5 }), 400.);
        assert_eq!([60., 140., 240.].map(wall), [1., 0., 1.]);
        let rails = walk(|at| (if (100. ..112.).contains(&at) { Side::Never } else { Side::Town }, 1.), 400.);
        assert_eq!([92., 96., 100., 108., 112.].map(rails), [1., 1., 0., 0., 1.]);
        // No scraps, however sure the kerb.
        let scrap = walk(|at| (if (100. ..130.).contains(&at) { Side::Town } else { Side::Never }, 1.), 400.);
        assert!((0..400).all(|at| scrap(at as f32) == 0.));
    }
}
