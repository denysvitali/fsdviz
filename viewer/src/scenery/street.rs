//! Registration against the mapped road under the car. Never turn a map
//! line into recorded paint.
use super::section::Section;
use super::snap::{Estimate, MAX_LATERAL, MAX_YAW};
use crate::analysis::geo::GeoFrame;
use crate::log::{LatLon, MapRoad, Track};
use glam::{DVec2, Mat4, Vec2, Vec3Swizzles};

#[derive(Clone, Copy, Debug)]
pub struct Street {
    /// Both directions share it: kerbs on both sides are ours to draw.
    pub twoway: bool,
    pub half: [f64; 2],
    pub estimate: Estimate,
    pub straight: f32,
}

// Compare both sides of the car over 40 m. At junctions a crossing
// street or an ambiguous parallel alignment must not pull the map.
const STATIONS: [f32; 13] = [-20., -15., -10., -5., 0., 5., 10., 15., 20., 30., 40., 50., 60.];
const CAR: usize = 4;

pub(super) fn path_at(path: &[[f32; 2]], station: f32) -> Option<f32> {
    path.windows(2).filter_map(|w| {
        let [[x, a], [y, b]] = [w[0], w[1]];
        let t = (-station - a) / (b - a);
        (a > b && (0.0..=1.0).contains(&t)).then_some(x + t * (y - x))
    }).min_by(|a, b| a.abs().total_cmp(&b.abs()))
}

/// One straight piece of a mapped road, in its tile's metres.
#[derive(Clone, Copy, Debug)]
pub struct Line {
    pub ends: [Vec2; 2],
    /// Runs from the first end to the second.
    pub oneway: bool,
    /// On a bridge or in a tunnel: another road may run right below.
    pub raised: bool,
    /// A minor road, excluding ramps and service roads.
    pub residential: bool,
}

impl Line {
    /// Avoid divided roads in the satellite view. A narrow one-way
    /// street through town can still anchor the buildings on either side.
    pub fn in_town(&self, single_lane: bool) -> bool {
        !self.raised && (!self.oneway || (self.residential && single_lane))
    }
}

/// The road the car's own map has it on (`log::map`). It is held against
/// our map's lines, so GPS errors cancel out: it says which of two roads we
/// are on, not where that road lies.
pub struct Matched {
    line: Vec<DVec2>,
    raised: Option<bool>,
}

impl Matched {
    /// How far apart two maps draw the same road, metres, and the sine
    /// between their directions.
    const APART: f64 = 6.;
    const ASKEW: f64 = 0.35;

    /// `place` puts a point in the frame of the lines to compare.
    pub fn new(road: &MapRoad, place: impl Fn(&LatLon) -> DVec2) -> Self {
        Matched { line: road.line.iter().map(place).collect(), raised: road.raised }
    }

    /// Whether a mapped road running `along` through `at` is this one.
    pub fn is(&self, at: DVec2, along: DVec2, raised: bool) -> bool {
        let along = along.normalize_or_zero();
        self.raised.is_none_or(|r| r == raised) && self.line.windows(2).any(|w| {
            let d = w[1] - w[0];
            let t = ((at - w[0]).dot(d) / d.length_squared().max(1e-6)).clamp(0., 1.);
            at.distance(w[0] + d * t) < Self::APART && along.perp_dot(d.normalize_or_zero()).abs() < Self::ASKEW
        })
    }
}

/// A mapped line crossing a station.
#[derive(Clone, Copy, Debug)]
struct Pass {
    x: f32,
    oneway: bool,
    raised: bool,
    /// [`Matched`], beside the car only.
    ours: bool,
}

/// Where the map should move so that a pass lies on the road we see:
/// any shift in the range fits.
type Shift = [f32; 2];

fn clamp(x: f32, [lo, hi]: Shift) -> f32 {
    x.clamp(lo, hi)
}

/// The width of a street, not of a yard or a lane.
pub fn plausible(half: [f64; 2]) -> bool {
    (3.0..=16.0).contains(&(half[0] + half[1]))
}

/// Confidence of a full match, and of one in the offset alone.
pub const SURE: f64 = 0.75;
const ASKEW: f64 = 0.5;
/// Another road this much worse than the best leaves no doubt, metres.
const CLEAR: f32 = 3.5;
/// Limit a live residential one-way correction to one lane.
pub const ONE_WAY_LIMIT: f64 = 3.5;
/// The centreline may jump this far between stations, as where two
/// carriageways split.
const STRAY: f32 = 1.2;

#[derive(Default)]
pub struct Survey {
    /// In scene x and z.
    matched: Option<Matched>,
    passes: [Vec<Pass>; STATIONS.len()],
}

impl Survey {
    /// `road`: where the car's own map has it. Add lines placed by `geo`.
    pub fn on(road: Option<MapRoad>, geo: &GeoFrame) -> Self {
        let place = |p: &LatLon| geo.to_scene(p.lat, p.lon).xz().as_dvec2();
        Survey { matched: road.map(|r| Matched::new(&r, place)), ..Self::default() }
    }

    pub fn add<'a>(&mut self, lines: impl Iterator<Item = &'a Line>, model: Mat4) {
        let local = model.inverse().transform_point3(glam::Vec3::ZERO).xy();
        for line in lines {
            let [a, b] = line.ends;
            let margin = Vec2::splat(64.);
            if local.cmplt(a.min(b) - margin).any() || local.cmpgt(a.max(b) + margin).any() {
                continue;
            }
            let scene = |p: Vec2| model.transform_point3(p.extend(0.)).xz();
            self.line(scene(a), scene(b), line.oneway, line.raised);
        }
    }

    fn line(&mut self, a: Vec2, b: Vec2, oneway: bool, raised: bool) {
        let d = b - a;
        // Ahead is -z. The opposite carriageway is not ours.
        if d.y.abs() < 0.1 || d.x.abs() > 1.2 * d.y.abs() || oneway && d.y > 0. {
            return;
        }
        for (i, (station, passes)) in STATIONS.iter().zip(&mut self.passes).enumerate() {
            let t = (-station - a.y) / d.y;
            let x = a.x + t * d.x;
            // Neighbouring tiles can repeat the line in their buffers.
            if (0.0..=1.0).contains(&t) && x.abs() <= 11.0 + 0.3 * station.abs() && passes.len() < 16
                && passes.iter().all(|p| (p.x - x).abs() > 0.5 || p.oneway != oneway || p.raised != raised)
            {
                let ours = i == CAR && self.matched.as_ref().is_some_and(|m| m.is(DVec2::new(x.into(), 0.), d.as_dvec2(), raised));
                passes.push(Pass { x, oneway, raised, ours });
            }
        }
    }

    /// Leaving a parking space, the trail behind the car may be across
    /// the street and the lane beside it may include the whole apron.
    /// Use only a unique one-way line through the next 20 m, with an
    /// engaged plan and both measured edges agreeing on the way out.
    /// This is a registration hint only. It cannot generate kerbs.
    pub fn departure(&self, [mid, left, right]: [&[crate::log::LanePoint]; 3], plan: &crate::log::Forecast) -> Option<Estimate> {
        let ahead: Vec<_> = crate::analysis::forecast::samples(plan).into_iter()
            .take_while(|p| p.z <= 0.).map(|p| [p.x as f32, p.z as f32]).collect();
        let lane = |knots: &[crate::log::LanePoint], d: f32| {
            knots.windows(2).find_map(|w| {
                let [a, b] = [w[0], w[1]];
                (a.x <= d && d <= b.x && b.x > a.x).then(|| -a.y + (a.y - b.y) * (d - a.x) / (b.x - a.x))
            })
        };
        let mut shifts = [0.; 5];
        for (i, shift) in shifts.iter_mut().enumerate() {
            let d = STATIONS[CAR + i];
            let mut near = self.passes[CAR + i].iter().filter(|p| p.x.abs() < 7.);
            let mapped = near.next()?;
            if !mapped.oneway || mapped.raised || near.next().is_some() { return None; }
            let x = match i {
                0 => 0.,
                1 => path_at(&ahead, d)?,
                _ => {
                    let (l, c, r) = (lane(left, d)?, lane(mid, d)?, lane(right, d)?);
                    if !(2.25..=4.75).contains(&(r - l)) || (c - (l + r) * 0.5).abs() > 0.5
                        || (i == 2 && (c - path_at(&ahead, d)?).abs() > 0.8) {
                        return None;
                    }
                    c
                }
            };
            *shift = x - mapped.x;
        }
        let slope = (shifts[0] - shifts[4]) / 20.;
        if f64::from(shifts[0]).abs() > ONE_WAY_LIMIT || slope.abs() > 0.14 || shifts.iter().enumerate().any(|(i, &x)|
            (x - shifts[0] + STATIONS[CAR + i] * slope).abs() > 0.65
        ) {
            return None;
        }
        let yaw = f64::from(slope.atan()).clamp(-MAX_YAW, MAX_YAW);
        Some(Estimate { right: f64::from(shifts[0]), yaw, confidence: 0.6 })
    }

    /// After reversing, a narrow lane can be trustworthy before the
    /// parking hold expires. Require a straight ten metres already driven,
    /// the same again measured ahead and a plan that agrees with both.
    /// This only places the map. The road mask keeps its parking width.
    pub fn straight_exit(self, section: Section, half: [f64; 2], trace: &[[f32; 2]], plan: &crate::log::Forecast, held: f32) -> Option<Street> {
        if !section.isolated(half) { return None; }
        for d in [-10., -5., 5., 10.] {
            if path_at(trace, d)?.abs() > 0.6 { return None; }
        }
        let p = crate::analysis::forecast::samples(plan).into_iter().find(|p| p.z <= -5.)?;
        if p.x.abs() > 0.5 || (p.x - f64::from(path_at(trace, 5.)?)).abs() > 0.5 { return None; }
        let street = self.finish(section, half, trace, held)?;
        let e = street.estimate;
        (street.straight >= 10. && e.right.abs() <= ONE_WAY_LIMIT && e.confidence >= SURE).then_some(street)
    }

    /// Fit the difference between the mapped centre and the local
    /// path. Both can bend. Reject competing streets and require
    /// support ahead and behind, even when a tight bend limits range.
    /// `held` is the correction in use: nothing moves while it fits.
    pub fn finish(self, section: Section, half: [f64; 2], path: &[[f32; 2]], held: f32) -> Option<Street> {
        if !plausible(half) {
            return None;
        }
        let centres = [section.twoway(half), section.oneway()];
        let shift = |pass: &Pass, lane: f32| centres[usize::from(pass.oneway)].map(|c| c - (pass.x - lane));
        let (own, right) = self.own(path, held, shift)?;
        // A narrow access lane can run parallel to a mapped two-way
        // street. Even the car's map may still name that street. Without
        // evidence of the other lane, don't jump a lane to join it.
        if !own.oneway && section.isolated(half) && (right - held).abs() > CLEAR {
            return None;
        }
        // The part of the range in use, the same for the whole street.
        let mut pinned = [None; 2];
        pinned[usize::from(own.oneway)] = Some(right + own.x);
        let mut moves = [None; STATIONS.len()];
        moves[CAR] = Some(right);
        for ahead in [true, false] {
            let mut last = right;
            let mut i = CAR;
            while let Some(next) = if ahead { Some(i + 1).filter(|&i| i < STATIONS.len()) } else { i.checked_sub(1) } {
                i = next;
                let Some(lane) = path_at(path, STATIONS[i]) else { break };
                let best = self.passes[i].iter().map(|p| {
                    let kind = usize::from(p.oneway);
                    let x = pinned[kind].map_or_else(|| clamp(last, shift(p, lane)), |c| c - (p.x - lane));
                    (x, kind, p.x - lane)
                }).min_by(|a, b| (a.0 - last).abs().total_cmp(&(b.0 - last).abs()));
                let Some((x, kind, offset)) = best.filter(|b| (b.0 - last).abs() < STRAY) else { break };
                pinned[kind].get_or_insert(x + offset);
                moves[i] = Some(x);
                last = x;
            }
        }
        let (right, slope) = fit(&moves)?;
        if f64::from(right).abs() > MAX_LATERAL {
            return None;
        }
        // Extrapolate only on a straight. A good fit through a bend
        // supports registration but cannot justify extending the mask.
        let mut straight = 0.;
        for (i, &z) in STATIONS.iter().enumerate().skip(CAR + 1) {
            if !self.passes[i].iter().any(|p| (p.x - own.x - z * slope).abs() <= 0.85) {
                break;
            }
            straight = z;
        }
        // GPS knows the direction better than this. The lanes we see fan out
        // or the road bends elsewhere than mapped: only the offset counts.
        let yaw = f64::from(slope.atan());
        let askew = yaw.abs() > MAX_YAW;
        let estimate = Estimate { right: f64::from(right), yaw: if askew { 0. } else { yaw }, confidence: if askew { ASKEW } else { SURE } };
        Some(Street { half, straight, twoway: !own.oneway, estimate })
    }

    /// The road we are on: the one needing least change, if no other
    /// comes close. The car's own map narrows them down. Without it, bridges
    /// and tunnels only when nothing else fits.
    fn own(&self, path: &[[f32; 2]], held: f32, shift: impl Fn(&Pass, f32) -> Shift) -> Option<(Pass, f32)> {
        let lane = path_at(path, 0.)?;
        let known = self.passes[CAR].iter().any(|p| p.ours);
        [false, true].into_iter().find_map(|raised| {
            let mut fits: Vec<_> = self.passes[CAR].iter().filter(|p| p.raised == raised && p.ours == known).map(|p| (*p, clamp(held, shift(p, lane)))).collect();
            fits.sort_by(|a, b| (a.1 - held).abs().total_cmp(&(b.1 - held).abs()));
            let first = fits.first()?;
            let clear = fits.get(1).is_none_or(|b| (b.1 - held).abs() - (first.1 - held).abs() >= CLEAR);
            Some(clear.then_some(*first))
        })?
    }
}

/// Offset at the car and slope of the longest consistent stretch around it.
fn fit(moves: &[Option<f32>]) -> Option<(f32, f32)> {
    let mut sum = moves[CAR]?;
    let mut fit = None;
    let (mut cross, mut spread) = (0., 0.);
    for i in 1..=CAR {
        let (Some(a), Some(b)) = (moves[CAR - i], moves[CAR + i]) else { break };
        let d = STATIONS[CAR + i];
        sum += a + b;
        // The map leans opposite to the correction it needs.
        cross -= d * (b - a);
        spread += 2. * d * d;
        let slope = cross / spread;
        let mean = sum / (2 * i + 1) as f32;
        if i >= 2 && slope.abs() < 0.14 && (CAR - i..=CAR + i).all(|j|
            moves[j].is_some_and(|x| (x - mean + STATIONS[j] * slope).abs() < 1.05)
        ) {
            fit = Some((mean, slope));
        }
    }
    fit
}

/// APE sometimes reports only the inner lanes. Require a row of
/// oncoming vehicles before widening into an unreported adjacent lane.
/// Angled parking, isolated objects and separated carriageways don't vote.
pub fn with_traffic(mut half: [f64; 2], vehicles: impl Iterator<Item = Track>) -> [f64; 2] {
    let mut rows = [Vec::new(), Vec::new()];
    for car in vehicles.take(128) {
        let side = usize::from(car.y < 0.);
        let x = f64::from(car.y.abs());
        if car.x.abs() <= 32. && car.yaw.cos() < -0.98 && (2.4..=7.5).contains(&x) && x <= half[side] + 2.4 {
            rows[side].push((car.x, car.y.abs()));
        }
    }
    for (width, row) in half.iter_mut().zip(rows) {
        widen(width, &row, 7.);
    }
    half
}

/// Two separated observations of the same traffic lane.
pub fn widen(width: &mut f64, row: &[(f32, f32)], span: f32) {
    for &(at, x) in row {
        if row.iter().any(|&(other, y)| (at - other).abs() >= span && (x - y).abs() < 0.8) {
            *width = width.max(f64::from(x) + 1.55);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::velocity::test_track;

    fn lanes(lanes: &[(bool, [f32; 2])]) -> Section {
        Section::of(lanes.iter().copied()).unwrap()
    }

    /// Our lane and an oncoming one.
    fn town() -> Section {
        lanes(&[(true, [-1.8, 1.8]), (false, [-5.4, -1.8])])
    }

    #[test]
    fn only_a_residential_oneway_can_anchor_a_single_lane_in_town() {
        let line = Line { ends: [Vec2::ZERO, Vec2::ONE], oneway: true, raised: false, residential: true };
        assert!(line.in_town(true));
        assert!(!line.in_town(false));
        assert!(!Line { raised: true, ..line }.in_town(true));
        assert!(!Line { residential: false, ..line }.in_town(true));
        assert!(Line { residential: false, oneway: false, ..line }.in_town(false));
    }

    const PATH: [[f32; 2]; 2] = [[0., 60.], [0., -60.]];

    #[test]
    fn the_cars_own_map_tells_which_road_it_is_on() {
        let own = |road: Option<(f64, Option<bool>)>, lines: &[(f32, bool)]| {
            let road = road.map(|(lon, raised)| MapRoad { line: [30., -60.].map(|lat| LatLon { lat, lon }).to_vec().into(), raised });
            let matched = road.map(|r| Matched::new(&r, |p| DVec2::new(p.lon, p.lat)));
            let mut survey = Survey { matched, ..Default::default() };
            for &(x, raised) in lines {
                survey.line(Vec2::new(x, 30.), Vec2::new(x, -60.), false, raised);
            }
            survey.own(&PATH, 0., |p, lane| [lane - p.x; 2]).map(|(p, _)| (p.x, p.raised))
        };
        // A street right below a viaduct.
        let stacked = [(0., false), (0.2, true)];
        assert_eq!(own(None, &stacked), Some((0., false)));
        assert_eq!(own(Some((1.5, Some(false))), &stacked), Some((0., false)));
        assert_eq!(own(Some((1.5, Some(true))), &stacked), Some((0.2, true)));
        // Only traced, it could be either: as without it.
        assert_eq!(own(Some((1.5, None)), &stacked), Some((0., false)));
        // Two streets as far from us.
        let beside = [(-4., false), (4., false)];
        assert_eq!(own(None, &beside), None);
        assert_eq!(own(Some((5., Some(false))), &beside), Some((4., false)));
        assert_eq!(own(Some((5., None)), &beside), Some((4., false)));
        // Nothing where it says: as without it.
        assert_eq!(own(Some((40., Some(false))), &stacked), Some((0., false)));
        assert_eq!(own(Some((5., Some(true))), &beside), None);
    }

    #[test]
    fn only_a_straight_departure_on_one_narrow_lane_can_place_the_map_early() {
        use crate::log::{Forecast, FORECAST_POINTS, FORECAST_STRIDE};
        let mut plan = Forecast { duration: 3., data: [0; FORECAST_POINTS * FORECAST_STRIDE] };
        for (i, row) in plan.data.chunks_exact_mut(FORECAST_STRIDE).enumerate() { row[0] = i as i16 * 100; }
        let test = |xs: &[f32], width, trace: &[[f32; 2]], plan: &Forecast, section| {
            let mut survey = Survey::default();
            for &x in xs { survey.line(Vec2::new(x, 20.), Vec2::new(x, -20.), false, false); }
            survey.straight_exit(section, [width, 2.25], trace, plan, 0.)
        };
        let one = lanes(&[(true, [-1.7, 1.7])]);
        assert_eq!(test(&[1.5], 2.25, &PATH, &plan, one).unwrap().estimate.right, -1.5);
        assert!(test(&[1.5], 2.25, &PATH, &plan, town()).is_none());
        assert!(test(&[1.5], 3.6, &PATH, &plan, one).is_none());
        assert!(test(&[1.5, -1.], 2.25, &PATH, &plan, one).is_none());
        for (back, ahead) in [(9., 20.), (20., 9.)] {
            assert!(test(&[1.5], 2.25, &[[0., back], [0., -ahead]], &plan, one).is_none());
        }
        assert!(test(&[1.5], 2.25, &[[1.5, 11.], [0., 0.], [0., -11.]], &plan, one).is_none());
        for row in plan.data.chunks_exact_mut(FORECAST_STRIDE) { row[1] = 150; }
        assert!(test(&[1.5], 2.25, &PATH, &plan, one).is_none());
    }

    #[test]
    fn leaving_a_space_requires_a_single_street_and_a_confirmed_lane_ahead() {
        use crate::log::{Forecast, LanePoint, FORECAST_POINTS, FORECAST_STRIDE};
        let mut survey = Survey::default();
        survey.line(Vec2::new(-2., 0.), Vec2::new(-3., -25.), true, false);
        let mut plan = Forecast { duration: 4., data: [0; FORECAST_POINTS * FORECAST_STRIDE] };
        for (i, row) in plan.data.chunks_exact_mut(FORECAST_STRIDE).enumerate() {
            row[0] = i as i16 * 100;
        }
        let edge = |y| [8., 14., 25.].map(|x| LanePoint { x, y, dx: 1., dy: 0. });
        let (mid, left, right) = (edge(0.), edge(1.8), edge(-1.8));
        let lane = [&mid[..], &left, &right];
        let e = survey.departure(lane, &plan).unwrap();
        assert_eq!(e.right, 2.);
        assert!((e.yaw + 0.04).abs() < 0.001);
        assert!(survey.departure([&mid, &left, &edge(-4.)], &plan).is_none());
        assert!(survey.departure([&mid, &left, &right[..2]], &plan).is_none());
        let mut turn = plan;
        for row in turn.data.chunks_exact_mut(FORECAST_STRIDE) { row[1] = 150; }
        assert!(survey.departure(lane, &turn).is_none());
        survey.line(Vec2::new(4., 0.), Vec2::new(4., -25.), false, false);
        assert!(survey.departure(lane, &plan).is_none());
    }

    #[test]
    fn aligns_split_streets_and_ignores_crossings_and_aliases() {
        let mut survey = Survey::default();
        survey.line(Vec2::new(-5.8, 30.), Vec2::new(-6.4, 0.), false, false);
        assert!(survey.passes[CAR + 1].is_empty());
        survey.line(Vec2::new(-7., -30.), Vec2::new(-6.4, 0.), false, false);
        survey.line(Vec2::new(-20., 0.), Vec2::new(20., 0.), false, false);
        let fit = survey.finish(town(), [5.4, 1.8], &PATH, 0.).unwrap().estimate;
        assert!((fit.right - 4.6).abs() < 0.01 && (fit.yaw + 0.02).abs() < 0.001, "{fit:?}");
        let mut survey = Survey::default();
        survey.line(Vec2::new(-5., 30.), Vec2::new(-5., -30.), false, false);
        survey.line(Vec2::new(3., 30.), Vec2::new(3., -30.), false, false);
        assert!(survey.finish(town(), [5.4, 1.8], &PATH, 0.).is_none());
    }

    #[test]
    fn a_narrow_access_lane_does_not_snap_to_a_parallel_street() {
        let fit = |section, half, held| {
            let mut survey = Survey::default();
            survey.line(Vec2::new(-7.5, 30.), Vec2::new(-7.5, -30.), false, false);
            survey.finish(section, half, &PATH, held)
        };
        let one = lanes(&[(true, [-1.8, 1.8])]);
        assert!(fit(one, [2.25; 2], 0.).is_none());
        // A previously established correction still fits, as does a
        // two-way street confirmed by another lane or oncoming traffic.
        assert!((fit(one, [2.25; 2], 6.).unwrap().estimate.right - 6.).abs() < 0.01);
        assert!(fit(town(), [5.4, 1.8], 0.).is_some());
        assert!(fit(one, [5.4, 1.8], 0.).is_some());
    }

    #[test]
    fn a_divided_road_moves_only_as_far_as_the_lanes_require() {
        let section = lanes(&[(true, [-1.8, 1.7]), (false, [1.7, 5.2])]);
        let survey = || {
            let mut s = Survey::default();
            s.line(Vec2::new(5., 60.), Vec2::new(5., -60.), true, false);
            s.line(Vec2::new(-4.8, -60.), Vec2::new(-4.8, 60.), true, false);
            s
        };
        let fit = |held| survey().finish(section, [2.2, 5.2], &PATH, held).unwrap();
        assert!((fit(0.).estimate.right + 3.3).abs() < 0.01 && !fit(0.).twoway);
        // Our lane alone would fit too: a held correction in between stays.
        assert!((fit(-4.).estimate.right + 4.).abs() < 0.01);
        assert!((fit(-7.).estimate.right + 5.05).abs() < 0.01);
    }

    #[test]
    fn a_line_askew_to_the_lanes_gives_the_offset_but_no_direction() {
        let fit = |lean: f32| {
            let mut survey = Survey::default();
            survey.line(Vec2::new(-2.8 + 20. * lean, 20.), Vec2::new(-2.8 - 20. * lean, -20.), false, false);
            survey.finish(town(), [5.4, 1.8], &PATH, 0.).unwrap().estimate
        };
        let (along, askew) = (fit(0.03), fit(0.1));
        assert!((along.yaw.abs() - 0.03).abs() < 0.001 && along.confidence == SURE, "{along:?}");
        assert!(askew.yaw == 0. && askew.confidence < SURE, "{askew:?}");
        assert!((along.right - 1.).abs() < 0.05 && (askew.right - 1.).abs() < 0.3, "{askew:?}");
    }

    #[test]
    fn follows_the_centreline_across_a_split() {
        let mut survey = Survey::default();
        // One line behind, the middle of the road. Ahead ours keeps right.
        survey.line(Vec2::new(0., 60.), Vec2::new(0., -2.), false, false);
        survey.line(Vec2::new(1.8, -2.), Vec2::new(1.8, -60.), true, false);
        survey.line(Vec2::new(-1.8, -60.), Vec2::new(-1.8, -2.), true, false);
        let fit = survey.finish(town(), [5.4, 1.8], &PATH, 0.).unwrap().estimate;
        assert!((fit.right + 1.8).abs() < 0.05 && fit.yaw.abs() < 0.005, "{fit:?}");
    }

    #[test]
    fn a_road_below_a_bridge_wins() {
        let mut survey = Survey::default();
        survey.line(Vec2::new(-1.8, 60.), Vec2::new(-1.8, -60.), false, false);
        survey.line(Vec2::new(-3., 60.), Vec2::new(-3., -60.), false, true);
        let fit = survey.finish(town(), [5.4, 1.8], &PATH, 0.).unwrap().estimate;
        assert!(fit.right.abs() < 0.01);
    }

    #[test]
    fn fits_offset_on_a_bend_without_extending_the_street() {
        let path = [-20., -15., -10., -5., 0., 5., 10., 15., 20.].map(|z| [-0.018 * z * z, -z]);
        let mapped = |[x, z]: [f32; 2]| Vec2::new(x - 6. - 0.02 * z, z);
        let mut survey = Survey::default();
        for pair in path.windows(2) {
            survey.line(mapped(pair[0]), mapped(pair[1]), false, false);
        }
        let street = survey.finish(town(), [5.4, 1.8], &path, 0.).unwrap();
        assert!((street.estimate.right - 4.2).abs() < 0.05, "{street:?}");
        assert!((street.estimate.yaw - 0.02).abs() < 0.001);
        assert!(street.straight < 15.);
        let mut other = Survey::default();
        other.line(Vec2::new(-7., 20.), Vec2::new(7., -20.), false, false);
        assert!(other.finish(town(), [5.4, 1.8], &path, 0.).is_none());
    }

    #[test]
    fn oncoming_queue_counts_but_parked_cars_do_not() {
        let car = |x, y| test_track(1, 1, x, y, std::f32::consts::PI);
        let width = [4.7, 2.25];
        let parked = test_track(2, 1, 10., -5., 0.8);
        assert_eq!(with_traffic(width, [car(1., 6.5), parked, car(12., 11.)].into_iter()), width);
        let expanded = with_traffic(width, [car(1., 6.5), car(10., 6.3), parked].into_iter());
        assert!((expanded[0] - 8.05).abs() < 0.01);
        assert_eq!(expanded[1], width[1]);
    }
}
