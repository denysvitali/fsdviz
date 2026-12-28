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
/// Metres that GPS may be off.
const ASTRAY: f64 = 8.;
/// Steeper than this no road climbs, and noise of the map's heights.
const STEEP: f64 = 0.2;
const ROUGH: f64 = 0.25;
/// What a place costs that no road explains.
const LOST: f64 = 9.;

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
    pub oneway: bool,
    pub kind: Kind,
}

/// A place the car came through, by GPS alone.
#[derive(Clone, Copy, Debug)]
pub struct Place {
    pub at: DVec2,
    /// Unit vector the way it drove.
    pub along: DVec2,
    /// Whether GPS had a fix there.
    pub fix: bool,
}

/// A way's straight piece.
struct Piece {
    a: DVec2,
    along: DVec2,
    length: f64,
    way: usize,
}

pub struct Roads<'a> {
    ways: &'a [Way],
    pieces: Vec<Piece>,
}

/// Where on a way a place lies.
#[derive(Clone, Copy)]
struct Spot {
    way: usize,
    at: DVec2,
    /// Beside it in the middle of the way, the farthest from walls.
    middle: DVec2,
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
    fn spots(&self, at: DVec2, along: DVec2, out: &mut Vec<Spot>) {
        out.clear();
        for p in &self.pieces {
            let to = at - p.a;
            let s = to.dot(p.along);
            if s < -2. || s > p.length + 2. { continue; }
            let way = &self.ways[p.way];
            let turn = p.along.dot(along);
            if turn.abs() < 0.8 || way.oneway && turn < 0. { continue; }
            // Metres right of the middle, for the driver.
            let right = to.dot(DVec2::new(along.y, -along.x));
            let room = (way.half - 1.).max(0.);
            let (want, slack) = if way.oneway { (0., room) } else { ((way.half / 2.).min(1.9), (room / 2.).min(0.9)) };
            let off = right - want;
            let miss = (off.abs() - slack).max(0.);
            let cost = miss * miss + 0.02 * off * off + 2. * (1. - turn.abs());
            if cost > LOST { continue; }
            let spot = Spot { way: p.way, middle: p.a + p.along * s.clamp(0., p.length), at: at - DVec2::new(along.y, -along.x) * (off - off.clamp(-slack, slack)), cost };
            match out.iter_mut().find(|o| o.way == p.way) {
                Some(o) if o.cost > cost => *o = spot,
                Some(_) => {}
                None => out.push(spot),
            }
        }
    }

    /// How badly the way fits where GPS is off by `by`.
    fn misfit(&self, places: &[Place], by: DVec2, scratch: &mut Vec<Spot>) -> f64 {
        let (mut sum, mut weight) = (0., 0.);
        for (i, p) in places.iter().rev().enumerate().step_by(2) {
            let w = (-(i as f64) * STEP / DRIFT).exp();
            if w < 0.05 { break; }
            self.spots(p.at + by, p.along, scratch);
            sum += w * scratch.iter().map(|s| s.cost).fold(LOST, f64::min);
            weight += w;
        }
        sum / f64::max(weight, 1e-9) + 0.012 * by.length_squared()
    }

    /// What to add to GPS to be on the road, and what is left of the misfit.
    /// None if no road explains the way. `last` is what held a moment ago.
    pub fn astray(&self, places: &[Place], last: Option<DVec2>) -> Option<DVec2> {
        if places.len() < 6 { return last; }
        let mut scratch = vec![];
        let mut best = last.unwrap_or(DVec2::ZERO);
        let mut cost = self.misfit(places, best, &mut scratch);
        if last.is_none() || cost > 0.5 * LOST {
            let n = (ASTRAY / 2.) as i32;
            for (x, y) in (-n..=n).flat_map(|y| (-n..=n).map(move |x| (x, y))) {
                let by = DVec2::new(f64::from(x), f64::from(y)) * 2.;
                let c = self.misfit(places, by, &mut scratch);
                if c < cost - 1e-9 { (best, cost) = (by, c); }
            }
        }
        for step in [1., 0.5, 0.25] {
            loop {
                let next = [DVec2::X, DVec2::Y, DVec2::NEG_X, DVec2::NEG_Y].map(|d| best + d * step).into_iter()
                    .map(|by| (self.misfit(places, by, &mut scratch), by)).min_by(|a, b| a.0.total_cmp(&b.0)).unwrap();
                if next.0 > cost - 1e-6 || next.1.length() > ASTRAY + 2. { break; }
                (cost, best) = next;
            }
        }
        (cost < 0.6 * LOST).then_some(best)
    }

    /// The height of the road under the last place, of a car that drove
    /// through all of them. `surfaces` are the lowest and the highest one.
    pub fn storey(&self, places: &[Place], by: DVec2, surfaces: impl Fn(DVec2) -> Option<[f64; 2]>) -> Option<f64> {
        /// A place, on a way or none, and on one of its surfaces.
        struct State { way: Option<usize>, at: DVec2, height: f64, cost: f64 }
        let mut before: Vec<State> = vec![];
        let mut spots = vec![];
        let mut last: Option<DVec2> = None;
        for p in places {
            let at = p.at + by;
            self.spots(at, p.along, &mut spots);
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
                    now.push(State { way, at, height, cost: cost + odd + blind });
                }
            }
            if now.is_empty() { continue; }
            let moved = last.map_or(f64::INFINITY, |l| at.distance(l));
            if moved < 40. && !before.is_empty() {
                for s in &mut now {
                    s.cost += before.iter().map(|b| {
                        let jump = ((s.height - b.height).abs() - STEEP * moved - ROUGH).max(0.);
                        let aside = (s.at.distance(b.at) - moved).max(0.);
                        b.cost + 30. * jump + 1.5 * aside + if s.way == b.way { 0. } else { 0.6 }
                    }).fold(f64::INFINITY, f64::min);
                }
            }
            let least = now.iter().map(|s| s.cost).fold(f64::INFINITY, f64::min);
            for s in &mut now { s.cost -= least; }
            (before, last) = (now, Some(at));
        }
        before.into_iter().min_by(|a, b| a.cost.total_cmp(&b.cost)).map(|s| s.height)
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
        roads.spots(at, p.along, &mut spots);
        !spots.is_empty() && spots.iter().all(|s| roads.ways[s.way].kind == Kind::Tunnel && surfaces(s.middle).is_some_and(|[low, high]| high - low < 2.))
    }).count();
    last.len() >= LAST / 2 && bad * 5 > last.len() * 4
}

#[cfg(test)]
mod tests;
