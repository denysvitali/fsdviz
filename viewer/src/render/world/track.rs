//! Which road of the map the car is on, and on which storey. GPS is some metres
//! off and says nothing of heights, but the way driven fits few roads, and a car
//! can't jump: from the last place with a single surface it stays on the one
//! that leads on from there. Pure, tested natively. Metres east and north.
use glam::DVec2;

/// Metres between two places looked at, and how far back they count.
pub const STEP: f64 = 3.;
pub const BACK: f64 = 330.;
/// Metres back in which GPS strays by about the same.
const DRIFT: f64 = 110.;
/// Metres that GPS may be off. Without it the car goes by its wheels, and what
/// they are off has no limit but grows slowly.
const ASTRAY: f64 = 8.;
/// Steeper than this no road climbs, and noise of the map's heights.
const STEEP: f64 = 0.2;
const ROUGH: f64 = 0.25;
/// What a place costs that no road explains.
const LOST: f64 = 9.;
/// What a place costs where the map has no surface that the car could have come
/// to. Less than a leap up a cliff, more than a wall taken for the road.
const TORN: f64 = 5.;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Ground,
    Bridge,
    Tunnel,
}

#[derive(Clone, Debug)]
pub struct Way {
    pub line: Vec<DVec2>,
    /// From the middle to the kerb.
    pub half: f64,
    /// Along the line and against it. Nobody drives against a one-way street.
    pub lanes: [u8; 2],
    pub kind: Kind,
}

impl Way {
    /// How badly a place fits its best lane, and how far right of the middle of
    /// that lane it is. `right` is from the middle of the road, for a driver
    /// along the line or against it, who sees so many lanes left and right.
    fn lane(&self, along: bool, right: f64, seen: [u8; 2]) -> (f64, f64) {
        let [own, other] = if along { self.lanes } else { [self.lanes[1], self.lanes[0]] }.map(f64::from);
        // What is wider has parked cars, or a verge.
        let wide = (2. * self.half / (own + other)).min(3.6);
        (0..own as i32).map(f64::from).map(|i| {
            let off = right - wide * ((other - own) / 2. + i + 0.5);
            let beside = [i + other, own - 1. - i];
            let more: f64 = [0, 1].map(|k| (f64::from(seen[k]) - beside[k]).clamp(0., 2.)).iter().sum();
            (0.6 * off * off + (off.abs() - wide / 2.).max(0.).powi(2) + more, off)
        }).min_by(|a, b| a.0.total_cmp(&b.0)).unwrap_or((LOST + 1., 0.))
    }
}

/// A place the car came through, by GPS alone.
#[derive(Clone, Copy, Debug)]
pub struct Place {
    pub at: DVec2,
    /// Unit vector the way it drove.
    pub along: DVec2,
    /// Whether GPS had a fix there. Below ground it makes them up.
    pub fix: bool,
    /// Lanes the car saw to its left and right.
    pub seen: [u8; 2],
}

/// A way's straight piece.
struct Piece {
    a: DVec2,
    along: DVec2,
    length: f64,
    way: usize,
}

impl Piece {
    /// Measure across the road. A small heading error measured from the
    /// start of a long piece would otherwise put us several lanes away.
    fn right(&self, forward: bool) -> DVec2 {
        if forward { -self.along.perp() } else { self.along.perp() }
    }
}

pub struct Roads<'a> {
    ways: &'a [Way],
    pieces: Vec<Piece>,
}

/// Where the last place is, of a way driven.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Storey {
    pub height: f64,
    /// Over how many of the last places the map has nothing there.
    pub torn: usize,
    pub tunnel: bool,
    /// Sideways correction to leave room for the body beside a tunnel wall.
    pub inset: DVec2,
}

/// Where on a way a place lies.
#[derive(Clone, Copy)]
struct Spot {
    way: usize,
    at: DVec2,
    /// Beside it in the middle of the way, the farthest from walls.
    middle: DVec2,
    inset: DVec2,
    cost: f64,
}

impl<'a> Roads<'a> {
    /// Those that pass near the places.
    pub fn new(ways: &'a [Way], places: &[Place]) -> Self {
        let (lo, hi) = places.iter().fold((DVec2::INFINITY, DVec2::NEG_INFINITY), |(lo, hi), p| (lo.min(p.at), hi.max(p.at)));
        let (lo, hi) = (lo - 2. * ASTRAY - 8., hi + 2. * ASTRAY + 8.);
        let pieces = ways.iter().enumerate().flat_map(|(way, w)| w.line.windows(2).filter_map(move |l| {
            let d = l[1] - l[0];
            let near = l[0].min(l[1]).cmplt(hi).all() && l[0].max(l[1]).cmpgt(lo).all();
            (near && d.length() > 0.05).then(|| Piece { a: l[0], along: d.normalize(), length: d.length(), way })
        })).collect();
        Self { ways, pieces }
    }

    /// The nearest place in a lane of each way that runs like `along`.
    fn spots(&self, at: DVec2, along: DVec2, seen: [u8; 2], out: &mut Vec<Spot>) {
        out.clear();
        for p in &self.pieces {
            let to = at - p.a;
            let s = to.dot(p.along);
            if s < -2. || s > p.length + 2. { continue; }
            let way = &self.ways[p.way];
            let turn = p.along.dot(along);
            if turn.abs() < 0.8 { continue; }
            // Metres right of the middle, for the driver.
            let right = p.right(turn > 0.);
            let across = to.dot(right);
            let (cost, off) = way.lane(turn > 0., across, seen);
            let cost = cost + 2. * (1. - turn.abs());
            if cost > LOST { continue; }
            // Keep the whole car on the pavement without resisting lane changes.
            let room = (way.half - 1.5).max(0.);
            let inset = right * (across.clamp(-room, room) - across);
            let spot = Spot { way: p.way, inset, middle: p.a + p.along * s.clamp(0., p.length), at: at - right * (off - off.clamp(-0.5, 0.5)), cost };
            match out.iter_mut().find(|o| o.way == p.way) {
                Some(o) if o.cost > cost => *o = spot,
                Some(_) => {}
                None => out.push(spot),
            }
        }
    }

    /// How badly the way fits where GPS is off by `by`, which is most likely
    /// about `usual`, and how likely.
    fn misfit(&self, places: &[Place], by: DVec2, usual: (DVec2, f64), scratch: &mut Vec<Spot>) -> f64 {
        let (mut sum, mut weight) = (0., 0.);
        for (i, p) in places.iter().rev().enumerate().step_by(2) {
            let w = (-(i as f64) * STEP / DRIFT).exp();
            if w < 0.05 { break; }
            self.spots(p.at + by, p.along, p.seen, scratch);
            sum += w * scratch.iter().map(|s| s.cost).fold(LOST, f64::min);
            weight += w;
        }
        sum / f64::max(weight, 1e-9) + usual.1 * by.distance_squared(usual.0)
    }

    /// What to add to GPS to be on the road, and what is left of the misfit.
    /// None if no road explains the way. `last` is what held a moment ago.
    pub fn astray(&self, places: &[Place], last: Option<DVec2>) -> Option<DVec2> {
        if places.len() < 6 { return last; }
        let mut scratch = vec![];
        let held = last.unwrap_or(DVec2::ZERO);
        // Along a straight tunnel nothing tells, so it stays.
        let usual = if places.last().is_some_and(|p| p.fix) || last.is_none() { (DVec2::ZERO, 0.012) } else { (held, 0.3) };
        // A seek can start in a tunnel, with no earlier correction to hold.
        // Allow one more grid step there, including on a fabricated GPS fix.
        let reach = if last.is_none() && self.pieces.iter().any(|p| self.ways[p.way].kind == Kind::Tunnel) { ASTRAY + 2. } else { ASTRAY };
        let mut starts = vec![(self.misfit(places, held, usual, &mut scratch), held)];
        if last.is_none() || starts[0].0 > 0.25 * LOST {
            // Each lane is a valley of its own: from the bottom of every one.
            let n = (reach / 2.) as i32 + 1;
            let side = 2 * n + 1;
            let by = |i: i32| usual.0 + DVec2::new(f64::from(i % side - n), f64::from(i / side - n)) * 2.;
            let costs: Vec<f64> = (0..side * side).map(|i| self.misfit(places, by(i), usual, &mut scratch)).collect();
            starts.extend((0..side * side).filter(|i| (1..side - 1).contains(&(i % side)) && (1..side - 1).contains(&(i / side))).filter_map(|i| {
                let cost = costs[i as usize];
                [1, -1, side, -side].iter().all(|k| costs[(i + k) as usize] >= cost).then(|| (cost, by(i)))
            }));
            starts.sort_by(|a, b| a.0.total_cmp(&b.0));
            starts.truncate(8);
        }
        let (cost, best) = starts.into_iter().map(|start| self.settle(places, start, usual, reach, &mut scratch)).min_by(|a, b| a.0.total_cmp(&b.0))?;
        (cost < 0.6 * LOST).then_some(best)
    }

    /// Down to the lowest misfit nearby.
    fn settle(&self, places: &[Place], (mut cost, mut best): (f64, DVec2), usual: (DVec2, f64), reach: f64, scratch: &mut Vec<Spot>) -> (f64, DVec2) {
        for step in [1., 0.5, 0.25] {
            loop {
                let next = [DVec2::X, DVec2::Y, DVec2::NEG_X, DVec2::NEG_Y].map(|d| best + d * step).into_iter()
                    .map(|by| (self.misfit(places, by, usual, scratch), by)).min_by(|a, b| a.0.total_cmp(&b.0)).unwrap();
                if next.0 > cost - 1e-6 || next.1.distance(usual.0) > reach + 2. { break; }
                (cost, best) = next;
            }
        }
        (cost, best)
    }

    /// The height of the road under the last place, of a car that drove
    /// through all of them. `surfaces` are the lowest and the highest one.
    pub fn storey(&self, places: &[Place], by: DVec2, surfaces: impl Fn(DVec2) -> Option<[f64; 2]>) -> Option<Storey> {
        /// A place, on a way or none for so many places, and on one of its
        /// surfaces or none for so many.
        struct State { way: Option<usize>, at: DVec2, height: f64, cost: f64, away: usize, torn: usize }
        let mut before: Vec<State> = vec![];
        let mut spots = vec![];
        let mut last: Option<DVec2> = None;
        for p in places {
            let at = p.at + by;
            self.spots(at, p.along, p.seen, &mut spots);
            let tunnel = self.pieces.iter().any(|q| self.ways[q.way].kind == Kind::Tunnel && {
                let to = at - q.a;
                (to - q.along * to.dot(q.along).clamp(0., q.length)).length() < 9.
            });
            let mut now: Vec<State> = vec![];
            let on = spots.iter().map(|s| (Some(s.way), s.at, s.middle, s.cost)).chain([(None, at, at, LOST * 0.7)]);
            for (way, at, middle, cost) in on {
                let Some([low, high]) = surfaces(middle) else { continue };
                let two = high - low > 2.;
                let kind = way.map(|w| self.ways[w].kind);
                for (height, upper) in [(low, false), (high, true)].into_iter().take(1 + usize::from(two)) {
                    let odd = match kind {
                        _ if !two => 0.,
                        Some(Kind::Tunnel) => if upper { 40. } else { 0. },
                        Some(Kind::Bridge) => if upper { 0. } else { 40. },
                        // On the ground it passes over a tunnel, or under whatever else.
                        _ => if upper == tunnel { 0. } else { 3. },
                    };
                    let blind = if two && upper && !p.fix { 4. } else { 0. };
                    now.push(State { way, at, height, cost: cost + odd + blind, away: 0, torn: 0 });
                }
            }
            if now.is_empty() { continue; }
            let moved = last.map_or(f64::INFINITY, |l| at.distance(l));
            if moved < 40. && !before.is_empty() {
                for s in &mut now {
                    let (cost, away) = before.iter().map(|b| {
                        let jump = ((s.height - b.height).abs() - STEEP * moved - ROUGH).max(0.);
                        let aside = (s.at.distance(b.at) - moved).max(0.);
                        // Back on a road, wherever it was in between. Over a
                        // tunnel that nobody dug there is none.
                        let road = s.way.is_some_and(|w| self.ways[w].kind != Kind::Tunnel);
                        let leap = if road && b.away > 3 { (30. * jump).min(40.) } else { 30. * jump };
                        (b.cost + leap + 1.5 * aside + if s.way == b.way { 0. } else { 0.6 }, b.away)
                    }).min_by(|a, b| a.0.total_cmp(&b.0)).expect("some");
                    (s.cost, s.away) = (s.cost + cost, if s.way.is_some() { 0 } else { away + 1 });
                }
                // The best of all to have come from, whatever is here.
                let stays = before.iter().min_by(|a, b| a.cost.total_cmp(&b.cost)).expect("some");
                now.push(State { way: None, at, cost: stays.cost + LOST * 0.7 + TORN, away: stays.away + 1, torn: stays.torn + 1, ..*stays });
            }
            let least = now.iter().map(|s| s.cost).fold(f64::INFINITY, f64::min);
            for s in &mut now { s.cost -= least; }
            (before, last) = (now, Some(at));
        }
        let best = before.into_iter().min_by(|a, b| a.cost.total_cmp(&b.cost))?;
        let tunnel = best.way.is_some_and(|w| self.ways[w].kind == Kind::Tunnel);
        let inset = if tunnel && last == places.last().map(|p| p.at + by) {
            spots.iter().find(|s| Some(s.way) == best.way).map_or(DVec2::ZERO, |s| s.inset)
        } else { DVec2::ZERO };
        Some(Storey { height: best.height, torn: best.torn, tunnel, inset })
    }
}

/// Whether the map lacks the road that the car just came along: nothing to
/// drive on, or a hill where the road is in a tunnel. Then it may be missing, or
/// the car is elsewhere.
pub fn lost(roads: &Roads, places: &[Place], by: DVec2, surfaces: impl Fn(DVec2) -> Option<[f64; 2]>, paved: impl Fn(DVec2) -> Option<bool>) -> bool {
    /// About as far as a car goes in two seconds.
    const LAST: usize = 10;
    /// Metres beside the car where a road still counts.
    const ASIDE: f64 = 3.;
    let last = &places[places.len().saturating_sub(LAST)..];
    let mut spots = vec![];
    let bad = last.iter().filter(|p| {
        let at = p.at + by;
        let across = DVec2::new(p.along.y, -p.along.x) * ASIDE;
        if [at, at - across, at + across].into_iter().all(|q| paved(q) == Some(false)) { return true; }
        roads.spots(at, p.along, p.seen, &mut spots);
        !spots.is_empty() && spots.iter().all(|s| roads.ways[s.way].kind == Kind::Tunnel && surfaces(s.middle).is_some_and(|[low, high]| high - low < 2.))
    }).count();
    last.len() >= LAST / 2 && bad * 5 > last.len() * 4
}

/// Metres right of the middle of the nearest lane, for a car at the origin that
/// drives `along`.
#[cfg(test)]
pub fn aside(ways: &[Way], along: DVec2, seen: [u8; 2]) -> Option<f64> {
    let roads = Roads::new(ways, &[Place { at: DVec2::ZERO, along, fix: true, seen }]);
    roads.pieces.iter().filter_map(|p| {
        let (s, turn) = (-p.a.dot(p.along), p.along.dot(along));
        if !(-2. ..p.length + 2.).contains(&s) || turn.abs() < 0.8 { return None; }
        let way = &ways[p.way];
        (way.lanes[usize::from(turn < 0.)] > 0).then(|| way.lane(turn > 0., -p.a.dot(p.right(turn > 0.)), seen).1)
    }).min_by(|a, b| a.abs().total_cmp(&b.abs())).filter(|off| off.abs() < 20.)
}

#[cfg(test)]
mod tests;
