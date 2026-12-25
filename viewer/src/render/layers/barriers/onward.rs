//! Where the memory of a kerb ends the mapped one takes over, and that can be
//! a metre or two to the side: a map has one width for a whole street. So the
//! measured line goes on beside the mapped one and closes in on it.
//! That alone would leave a jog where the sensors end, which travels along
//! with the car. The map is off by much the same a little further on, so its
//! kerbs are first moved by what was measured beside the car ([`Carry`]).
use super::verge::{SIZE, SPAN};
use crate::analysis::barriers::outline::Lip;
use crate::analysis::terrain::smoothstep;
use glam::Vec2;

const STEP: f32 = 0.5;
/// Metres along for each one across, half as many before a corner, and the
/// farthest it looks.
const SLOPE: f32 = 12.;
const REACH: f32 = 45.;
/// Closer than this there is nothing to close in on. Farther than that the
/// map means another edge.
const APART: [f32; 2] = [0.15, 3.];
/// A stretch counts, and going on is worth it, from this length.
const SHORTEST: f32 = 3.;

/// Metres the measured kerbs lie beyond the mapped ones, left and right of
/// the car, ahead of it and behind.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Carry(pub [[f32; 2]; 2]);

impl Carry {
    /// It holds this far around the car, metres, and is gone by there. The
    /// ground does the same (`carried` in aerial.wgsl).
    const HOLDS: [f32; 2] = [40., 140.];
    /// Where it turns from what is known behind to what is known ahead.
    const TURNS: f32 = 6.;
    /// Points of measured kerb it takes to be half sure.
    const PRIOR: f32 = 2.;
    /// How much of a new measurement counts against those before. The kerb far
    /// ahead would twitch with every scan.
    const NEW: f32 = 0.12;

    /// Judged by the measured parts of the outline, by the middle one.
    pub fn new(lines: &[Vec<Lip>], facing: Vec2, beyond: &impl Fn(Vec2) -> Option<f32>) -> Self {
        let mut found: [[Vec<(f32, f32)>; 2]; 2] = Default::default();
        for w in lines.iter().flat_map(|l| l.windows(2)).filter(|w| w[0].sure > 0.5) {
            let step = (w[1].at - w[0].at).normalize_or_zero();
            // Land lies to the right of a line that runs along with the car.
            let along = step.dot(facing);
            if along.abs() < 0.6 { continue; }
            let Some((apart, _)) = near(beyond, w[0].at).filter(|(_, out)| out.dot(step.perp()) > 0.8) else { continue };
            let ahead = w[0].at.dot(facing);
            // What lies farthest that way is what has to meet the map.
            for (k, d) in [ahead, -ahead].into_iter().enumerate() {
                let weight = (d.max(0.) / 20.).powi(3);
                if weight > 0. { found[k][usize::from(along > 0.)].push((apart, weight)); }
            }
        }
        Self(found.map(|sides| sides.map(|mut all| {
            all.sort_by(|a, b| a.0.total_cmp(&b.0));
            let total: f32 = all.iter().map(|a| a.1).sum();
            let mut left = 0.5 * total;
            let middle = all.iter().find(|a| { left -= a.1; left <= 0. }).map_or(0., |a| a.0);
            middle * total / (total + Self::PRIOR)
        })))
    }

    /// Closer to `new`, by a scan.
    pub fn towards(self, new: Self) -> Self {
        Self([0, 1].map(|k| [0, 1].map(|side| self.0[k][side] + (new.0[k][side] - self.0[k][side]) * Self::NEW)))
    }

    /// At `p`, beside a kerb with the land towards `out`.
    fn at(&self, p: Vec2, out: Vec2, facing: Vec2) -> f32 {
        let side = usize::from(out.dot(facing.perp()) > 0.);
        let t = smoothstep(f64::from(p.dot(facing)), f64::from(-Self::TURNS), f64::from(Self::TURNS)) as f32;
        let holds = 1. - smoothstep(f64::from(p.length()), f64::from(Self::HOLDS[0]), f64::from(Self::HOLDS[1])) as f32;
        (self.0[1][side] * (1. - t) + self.0[0][side] * t) * holds
    }
}

/// The end of a stretch with returns.
struct End {
    at: Lip,
    /// Out of the stretch.
    ahead: Vec2,
    /// The first point of it, and not the last.
    first: bool,
    /// Beside it on the mapped kerb, and how far beyond that it lies.
    mapped: Vec2,
    apart: f32,
}

/// How far beyond the mapped kerb `p` is, and the way out.
fn near(beyond: &impl Fn(Vec2) -> Option<f32>, p: Vec2) -> Option<(f32, Vec2)> {
    const BY: f32 = 0.75;
    let slope = |v: Vec2| Some((beyond(p + v)? - beyond(p - v)?) / (2. * BY));
    let (d, out) = (beyond(p)?, Vec2::new(slope(Vec2::X * BY)?, slope(Vec2::Y * BY)?));
    (d.abs() < APART[1] && out.length() > 0.6).then(|| (d, out.normalize()))
}

/// The kerbs that carry `lines` on, which lose what lies along them without
/// returns. `beyond`: metres beyond the mapped kerb, which `carry` moves for a
/// car that faces `facing`. `known` is the outline's.
pub fn onward(lines: &mut Vec<Vec<Lip>>, known: &[i8], beyond: impl Fn(Vec2) -> Option<f32>, carry: Carry, facing: Vec2) -> Vec<Vec<Lip>> {
    let near = |beyond: &_, p: Vec2| near(beyond, p).map(|(d, out)| (d - carry.at(p, out, facing), out));
    let sure = |p: &Lip| p.sure > 0.5;
    let mut ends = vec![];
    for line in lines.iter() {
        let n = line.len();
        let joined = line[0].at == line[n - 1].at && sure(&line[0]);
        let mut from = 0;
        for run in line.chunk_by(|a, b| sure(a) == sure(b)) {
            let to = from + run.len();
            let at = std::mem::replace(&mut from, to);
            let back = (SHORTEST / STEP) as usize;
            if !sure(&run[0]) || run.len() <= back { continue; }
            for first in [true, false] {
                if joined && if first { at == 0 } else { to == n } { continue; }
                let (inner, end) = if first { (run[back], run[0]) } else { (run[run.len() - 1 - back], run[run.len() - 1]) };
                let ahead = (end.at - inner.at).normalize_or_zero();
                let land = if first { -ahead } else { ahead }.perp();
                if let Some((apart, out)) = near(&beyond, end.at).filter(|(_, out)| out.dot(land) > 0.8) {
                    ends.push(End { at: end, ahead, first, mapped: end.at - out * apart, apart });
                }
            }
        }
    }
    // What the car saw of the land and the road: 1 and -1 where it is certain.
    let seen = |p: Vec2| {
        let c = ((p + SPAN * 0.5) * (SIZE as f32 / SPAN)).floor();
        let inside = c.cmpge(Vec2::ZERO).all() && c.cmplt(Vec2::splat(SIZE as f32)).all();
        if inside { f32::from(known[c.y as usize * SIZE + c.x as usize]) / 127. } else { 0. }
    };
    let told: Vec<Vec2> = lines.iter().flatten().filter(|p| sure(p)).map(|p| p.at).collect();
    let mut out = vec![];
    for end in &ends {
        let mut path: Vec<(Vec2, Vec2)> = vec![];
        let (mut next, mut open, mut plain) = (None, false, 0);
        let mut p = end.mapped + end.ahead * STEP;
        while (path.len() as f32) < REACH / STEP {
            let Some((d, out)) = near(&beyond, p) else { break };
            p -= out * d;
            let along = if out.perp().dot(end.ahead) > 0. { out.perp() } else { -out.perp() };
            if along.dot(end.ahead) < 0.8 { break; }
            // Never across the mouth of a yard. As far as the car saw road
            // and land, it stays between them.
            let here = p + out * end.apart;
            let (land, road) = (seen(here + out * 0.8), seen(here - out * 0.8));
            open = land < -0.5 || road > 0.5;
            if open { break; }
            if land > 0.25 || road < -0.25 { plain = path.len() + 1; }
            next = ends.iter().find(|e| e.first != end.first && e.mapped.distance(p) < 1.);
            if next.is_some() { break; }
            if path.len() > 4 && told.iter().any(|t| t.distance_squared(here) < 1.) { break; }
            path.push((p, out));
            p += along * STEP;
        }
        // Between two stretches it is as far off as they are.
        let (to, from) = next.map_or((0., plain as f32 * STEP), |next| (next.apart, 0.));
        let (room, need) = (path.len() as f32 * STEP - from, SLOPE * end.apart.abs());
        if open || if next.is_some() { end.first } else { room < SHORTEST.max(0.5 * need) || end.apart.abs() < APART[0] } { continue; }
        let long = if next.is_some() { room } else { room.min(need.max(SHORTEST)) };
        let kerb = |at: Vec2| Lip { at, height: 0.14 * end.at.kerb, sure: 1., ..end.at };
        let mut line = vec![kerb(end.at.at)];
        line.extend(path.iter().enumerate().take(((from + long) / STEP).ceil() as usize).map(|(i, (p, out))| {
            let t = (((i as f32 + 1.) * STEP - from) / long).clamp(0., 1.);
            kerb(*p + *out * (end.apart + (to - end.apart) * t * t * (3. - 2. * t)))
        }));
        line.extend(next.map(|next| kerb(next.at.at)));
        if end.first { line.reverse(); }
        out.push(line);
    }
    let covered = |p: &Lip| !sure(p) && out.iter().flatten().any(|q| q.at.distance_squared(p.at) < 2.25);
    *lines = lines.iter().flat_map(|line| line.chunk_by(|a, b| covered(a) == covered(b)).filter(|run| run.len() > 1 && !covered(&run[0])).map(<[Lip]>::to_vec)).collect();
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Land to the east. `x` of the line by how far south it is.
    fn line(range: std::ops::RangeInclusive<i32>, x: impl Fn(f32) -> (f32, f32)) -> Vec<Lip> {
        range.map(|i| {
            let south = i as f32 * STEP;
            let (x, sure) = x(south);
            Lip { at: Vec2::new(x, -south), height: 0.14 * sure, kerb: sure, sure, ..Default::default() }
        }).collect()
    }

    /// The mapped kerb runs along x = 4.
    fn straight(p: Vec2) -> Option<f32> {
        Some((p.x - 4.).clamp(-4., 4.))
    }

    #[test]
    fn a_measured_kerb_closes_in_on_the_mapped_one() {
        let mut lines = vec![line(-20..=20, |_| (5.5, 1.))];
        let out = onward(&mut lines, &[0; SIZE * SIZE], straight, Carry::default(), Vec2::NEG_Y);
        assert_eq!((out.len(), lines.len()), (2, 1));
        for line in &out {
            let (near, far) = if line[0].at.x > 5. { (line[0], line[line.len() - 1]) } else { (line[line.len() - 1], line[0]) };
            assert!(near.at.distance(Vec2::new(5.5, near.at.y.signum() * 10.)) < 0.01 && (far.at.x - 4.).abs() < 0.01 && far.at.y.abs() > 27.);
            // The land stays on the same side, and nothing bends sharply.
            assert!(line.windows(2).all(|w| w[1].at.y < w[0].at.y && ((w[1].at.x - w[0].at.x) / (w[1].at.y - w[0].at.y)).abs() < 0.14));
            assert!(line.iter().all(|p| p.sure == 1. && p.kerb == 1.));
        }
        // Nothing to close in on, and no map.
        assert!(onward(&mut vec![line(-20..=20, |_| (4.1, 1.))], &[0; SIZE * SIZE], straight, Carry::default(), Vec2::NEG_Y).is_empty());
        assert!(onward(&mut vec![line(-20..=20, |_| (5.5, 1.))], &[0; SIZE * SIZE], |_| None, Carry::default(), Vec2::NEG_Y).is_empty());
    }

    #[test]
    fn a_gap_in_the_returns_is_crossed_and_the_mouth_of_a_yard_is_not() {
        let gap = |south: f32| if (0.0..12.).contains(&south) { (6., 0.) } else { (5.5, 1.) };
        let mut lines = vec![line(-24..=48, gap)];
        let out = onward(&mut lines, &[0; SIZE * SIZE], straight, Carry::default(), Vec2::NEG_Y);
        let between: Vec<_> = out.iter().filter(|l| l.iter().any(|p| (-11.0..-1.).contains(&p.at.y))).collect();
        assert!(between.len() == 1 && between[0].iter().all(|p| (p.at.x - 5.5).abs() < 0.01));
        // The guess there is gone.
        assert!(lines.len() == 2 && lines.iter().flatten().all(|p| p.sure == 1.));
        // The car saw road going on into the land.
        let known: Vec<i8> = (0..SIZE * SIZE).map(|i| {
            let p = (Vec2::new((i % SIZE) as f32, (i / SIZE) as f32) + 0.5) * (SPAN / SIZE as f32) - SPAN * 0.5;
            if p.x > 5.6 && (-10.0..-2.).contains(&p.y) { -127 } else { 0 }
        }).collect();
        let mut lines = vec![line(-24..=48, gap)];
        assert!(onward(&mut lines, &known, straight, Carry::default(), Vec2::NEG_Y).iter().flatten().all(|p| !(-11.0..-1.).contains(&p.at.y)));
        assert_eq!(lines.len(), 1);
        // It closes in on the map only from where the car saw nothing more.
        let known: Vec<i8> = (0..SIZE * SIZE).map(|i| {
            let p = (Vec2::new((i % SIZE) as f32, (i / SIZE) as f32) + 0.5) * (SPAN / SIZE as f32) - SPAN * 0.5;
            if p.y < -10. { 0 } else if p.x > 5.5 { 127 } else { -127 }
        }).collect();
        let out = onward(&mut vec![line(-20..=0, |_| (5.5, 1.))], &known, straight, Carry::default(), Vec2::NEG_Y);
        let south = out.iter().find(|l| l[0].at.y < 0.1).unwrap();
        assert!(south.iter().all(|p| if p.at.y > -9.5 { (p.at.x - 5.5).abs() < 0.01 } else { p.at.y > -20. || p.at.x < 4.75 }));
    }

    #[test]
    fn what_was_measured_beside_the_car_moves_the_mapped_kerb_ahead() {
        // The car faces north, away from what is south of it.
        let measured = vec![line(-40..=40, |_| (5.5, 1.))];
        let carry = Carry::new(&measured, Vec2::NEG_Y, &straight);
        let [[left, right], [_, behind]] = carry.0;
        assert!(left == 0. && (1.1..1.5).contains(&right) && (1.1..1.5).contains(&behind), "{carry:?}");
        // Facing south the same kerb is on the left.
        assert!(Carry::new(&measured, Vec2::Y, &straight).0[0][0] > 1.1);
        // Little is left to close in on, and far ahead the map stands.
        let out = onward(&mut measured.clone(), &[0; SIZE * SIZE], straight, carry, Vec2::NEG_Y);
        assert!(out.iter().flatten().all(|p| p.at.x > 5.1));
        assert_eq!(carry.at(Vec2::new(4., -150.), Vec2::X, Vec2::NEG_Y), 0.);
        // A guess without returns moves nothing.
        assert_eq!(Carry::new(&[line(-40..=40, |_| (5.5, 0.3))], Vec2::NEG_Y, &straight), Carry::default());
    }
}
