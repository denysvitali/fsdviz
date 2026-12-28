//! Drives that nobody drove, whose roads are known: along a graph, as a car's
//! dead reckoning and a GPS that is metres off would have recorded them.
use super::graph::{Edge, Graph};
use super::reference::Sample;
use glam::DVec2;
use map_format::proto::{Line, Road, SemanticTile, Structure};
use map_format::{TileId, SEMANTIC_EXTENT, UNIT};
use std::collections::{BTreeMap, HashMap};

/// Always the same throws of dice.
pub struct Dice(u64);

impl Dice {
    pub fn new(seed: u64) -> Self {
        Self(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1)
    }

    /// 0 to 1.
    pub fn throw(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    /// About a bell curve of deviation 1.
    fn bell(&mut self) -> f64 {
        (0..12).map(|_| self.throw()).sum::<f64>() - 6.
    }

    fn pick(&mut self, n: usize) -> usize {
        ((self.throw() * n as f64) as usize).min(n - 1)
    }
}

/// Where the car was.
#[derive(Clone, Copy, Debug)]
pub struct Truth {
    pub edge: Edge,
    pub at: DVec2,
    pub heading: f64,
    /// From the left, of the own lanes.
    pub lane: u8,
}

pub struct MadeUp {
    pub fixes: Vec<Sample>,
    pub poses: Vec<Sample>,
    /// Ten per second.
    pub truth: Vec<Truth>,
}

/// Per second.
const RATE: usize = 10;

impl MadeUp {
    pub fn seconds(&self) -> f64 {
        self.truth.len() as f64 / RATE as f64
    }

    pub fn truth(&self, time: f64) -> &Truth {
        &self.truth[((time * RATE as f64).round() as usize).min(self.truth.len() - 1)]
    }

    /// The roads it drove within so many metres before and after.
    pub fn way(&self, time: f64, along: f64) -> Vec<Edge> {
        let here = ((time * RATE as f64).round() as usize).min(self.truth.len() - 1);
        let mut out = vec![self.truth[here].edge];
        let mut walk = |all: &mut dyn Iterator<Item = &Truth>| {
            let (mut far, mut last) = (0., self.truth[here].at);
            for t in all {
                far += t.at.distance(last);
                if far > along { break; }
                last = t.at;
                if !out.contains(&t.edge) { out.push(t.edge); }
            }
        };
        walk(&mut self.truth[here..].iter());
        walk(&mut self.truth[..here].iter().rev());
        out
    }

    /// From an edge near a place, for so many seconds, with GPS that is usually
    /// so many metres off to each side.
    pub fn drive(graph: &Graph, near: DVec2, seconds: usize, off: f64, dice: &mut Dice) -> Self {
        // One point per metre.
        let metres = seconds * 14 + 200;
        let far = |e: &Edge| { let spot = graph.spot(*e, near); spot.right.hypot(spot.beyond) };
        let mut edge = (0..graph.roads.len()).flat_map(|road| graph.edges(road)).filter(|e| !graph.leaving(graph.end(*e)).is_empty() && graph.length(e.road) > 20.)
            .min_by(|a, b| far(a).total_cmp(&far(b))).expect("a road");
        let mut visits = HashMap::<Edge, usize>::new();
        let mut way: Vec<(DVec2, Edge, u8, bool)> = vec![];
        let mut carry = 0.;
        let mut lane = 0;
        while way.len() < metres {
            *visits.entry(edge).or_default() += 1;
            let own = graph.lanes(edge)[0].max(1);
            lane = u8::min(lane, own - 1);
            if own > 1 && dice.throw() < 0.4 { lane = dice.pick(own.into()) as u8; }
            let right = graph.divide(edge) + graph.lane(edge.road) * (f64::from(lane) + 0.5);
            let length = graph.length(edge.road);
            while carry < length {
                way.push((graph.at(edge, carry, right).0, edge, lane, graph.roads[edge.road].structure == Structure::Tunnel));
                carry += 1.;
            }
            carry -= length;
            let ahead = graph.at(edge, length, 0.).1;
            let on: Vec<Edge> = graph.leaving(graph.end(edge)).iter().copied().filter(|e| *e != edge.turned() && graph.at(*e, 0., 0.).1.dot(ahead) > -0.75).collect();
            // Rather where it hasn't been, and not into a dead end.
            let score = |e: &Edge, dice: &mut Dice| f64::from(u8::from(graph.leaving(graph.end(*e)).iter().all(|n| *n == e.turned()))) * 50. + *visits.get(e).unwrap_or(&0) as f64 * 2. + dice.throw();
            let next = on.into_iter().map(|e| (score(&e, dice), e)).min_by(|a, b| a.0.total_cmp(&b.0));
            edge = match next {
                Some((_, e)) => e,
                None if !graph.oneway(edge.road) => edge.turned(),
                None => break,
            };
        }
        // Corners and changes of lane are driven round.
        let round: Vec<DVec2> = (0..way.len()).map(|i| {
            let n = 14.min(i).min(way.len() - 1 - i) as i32;
            let (sum, weight) = (-n..=n).fold((DVec2::ZERO, 0.), |(sum, weight), k| {
                let w = (-0.5 * (f64::from(k) / 3.5).powi(2)).exp();
                (sum + way[(i as i32 + k) as usize].0 * w, weight + w)
            });
            sum / weight
        }).collect();
        let toward = |i: usize| (round[(i + 2).min(round.len() - 1)] - round[i.saturating_sub(2)]).to_angle();
        let mut out = Self { fixes: vec![], poses: vec![], truth: vec![] };
        let (mut s, mut speed, mut waits) = (20., 8., 0usize);
        let (mut swerve, mut astray, mut jump) = (0., DVec2::new(dice.bell(), dice.bell()) * off, (DVec2::ZERO, 0usize));
        // The axes of the dead reckoning point anywhere, and turn slowly.
        let (mut axes, mut reckoned, mut last) = (dice.throw() * 6., DVec2::ZERO, None::<DVec2>);
        for i in 0..seconds * RATE {
            let time = i as f64 / RATE as f64;
            let at = s as usize;
            if at + 30 >= round.len() { break; }
            let bend = (0..20).map(|k| (round[(at + k + 3).min(round.len() - 1)] - round[at + k]).normalize_or_zero()).collect::<Vec<_>>();
            let sharp = bend.windows(7).map(|w| w[0].angle_to(w[6]).abs() / 6.).fold(0., f64::max);
            let roomy = graph.lanes(way[at].1)[1] == 0 && graph.length(way[at].1.road) > 150.;
            let want = f64::min(if roomy { 24. } else { 12.5 }, (2. / sharp.max(1e-3)).sqrt().max(2.5));
            if waits > 0 { waits -= 1; } else if dice.throw() < 0.0012 { waits = 40 + dice.pick(200); }
            speed += ((if waits > 0 { 0. } else { want }) - speed).clamp(-0.3, 0.15);
            s += speed / RATE as f64;
            swerve += (-0.02 * swerve + 0.05 * dice.bell()) * (speed / 10.);
            let k = (s as usize).min(round.len() - 2);
            let heading = toward(k);
            let side = DVec2::from_angle(heading);
            let place = round[k].lerp(round[k + 1], s - s.floor()) + DVec2::new(side.y, -side.x) * swerve;
            out.truth.push(Truth { edge: way[k].1, at: place, heading, lane: way[k].2 });
            axes += 0.0004 * dice.bell();
            reckoned += last.map_or(DVec2::ZERO, |l| DVec2::from_angle(-axes).rotate(place - l) * 1.004);
            last = Some(place);
            out.poses.push(Sample { time, at: reckoned, heading: heading - axes, gap: i == 0 });
            // Metres that come and go within minutes, and jumps between houses.
            astray += astray * -0.001 + DVec2::new(dice.bell(), dice.bell()) * 0.045 * off;
            if jump.1 > 0 { jump.1 -= 1; } else { jump = (DVec2::ZERO, 0); }
            if dice.throw() < 0.0005 { jump = (DVec2::from_angle(dice.throw() * 6.) * 7., 30 + dice.pick(90)); }
            // None below ground, and now and then none anywhere.
            let blind = way[k].3 || (time / 97.).fract() < 0.05;
            if i % 2 == 0 && !blind {
                let noise = DVec2::new(dice.bell(), dice.bell()) * 0.5;
                out.fixes.push(Sample { time, at: place + astray + jump.0 + noise, heading: heading + 0.05 * dice.bell(), gap: false });
            }
        }
        out
    }
}

/// How the made-up town's streets are written: class, lanes and what crosses what.
#[derive(Clone, Copy)]
struct Kind {
    class: &'static str,
    /// In all, and one way.
    lanes: u32,
    oneway: bool,
    width: u32,
    structure: Structure,
    round: bool,
}

const STREET: Kind = Kind { class: "residential", lanes: 2, oneway: false, width: 640, structure: Structure::Ground, round: false };
const AVENUE: Kind = Kind { class: "primary", lanes: 4, width: 1320, ..STREET };
const CARRIAGEWAY: Kind = Kind { class: "motorway", lanes: 2, oneway: true, width: 900, ..STREET };
const RAMP: Kind = Kind { class: "motorway_link", lanes: 1, width: 500, ..CARRIAGEWAY };
const FRONTAGE: Kind = Kind { class: "service", lanes: 0, width: 480, ..STREET };

/// Somewhere in central Zurich, where nothing of this stands: a motorway with
/// ramps and a road beside it, a tunnel right below an avenue with a service
/// road along it, bridges, a roundabout and blocks. Cut into tiles.
pub fn town() -> ((f64, f64), Vec<SemanticTile>) {
    let id = TileId::containing(47.372_f64.to_radians(), 8.54_f64.to_radians(), UNIT);
    // Beside a corner of four tiles.
    let origin = id.at(0.98, 0.97);
    let plane = super::graph::Plane::new(origin);
    let tunnel = |k: Kind| Kind { structure: Structure::Tunnel, ..k };
    let bridge = |k: Kind| Kind { structure: Structure::Bridge, ..k };
    let mut ways: Vec<(Kind, Vec<[f64; 2]>)> = vec![
        // Two carriageways 14 m apart, ends joined by wide turns.
        (CARRIAGEWAY, vec![[-900., 400.], [-500., 400.]]), (CARRIAGEWAY, vec![[-500., 400.], [-150., 400.]]), (bridge(CARRIAGEWAY), vec![[-150., 400.], [150., 400.]]),
        (CARRIAGEWAY, vec![[150., 400.], [500., 400.]]), (CARRIAGEWAY, vec![[500., 400.], [900., 400.], [940., 396.], [972., 399.], [980., 407.], [972., 415.], [940., 418.], [900., 414.], [500., 414.]]),
        (CARRIAGEWAY, vec![[500., 414.], [150., 414.]]), (bridge(CARRIAGEWAY), vec![[150., 414.], [-150., 414.]]),
        (CARRIAGEWAY, vec![[-150., 414.], [-500., 414.]]), (CARRIAGEWAY, vec![[-500., 414.], [-900., 414.], [-940., 418.], [-972., 415.], [-980., 407.], [-972., 399.], [-940., 396.], [-900., 400.]]),
        // Off and on, and along for a while.
        (RAMP, vec![[-500., 400.], [-420., 393.], [-250., 387.], [-200., 340.], [-200., 300.]]), (RAMP, vec![[200., 300.], [200., 340.], [250., 387.], [420., 393.], [500., 400.]]),
        (RAMP, vec![[500., 414.], [420., 421.], [250., 428.], [200., 470.], [200., 500.]]), (RAMP, vec![[-200., 500.], [-200., 470.], [-250., 428.], [-420., 421.], [-500., 414.]]),
        // Out of the avenue into the tunnel below it, and up again.
        (Kind { oneway: true, lanes: 1, width: 420, ..AVENUE }, vec![[-600., 0.], [-540., -6.], [-450., -3.]]),
        (Kind { oneway: true, lanes: 1, width: 420, ..tunnel(AVENUE) }, vec![[-450., -3.], [-100., -3.], [100., -3.], [450., -3.]]),
        (Kind { oneway: true, lanes: 1, width: 420, ..AVENUE }, vec![[450., -3.], [540., -6.], [600., 0.]]),
        // A service road 11 m from the avenue's middle.
        (FRONTAGE, vec![[-400., 0.], [-390., -11.5], [-210., -11.5], [-200., 0.]]), (FRONTAGE, vec![[200., 0.], [210., -11.5], [390., -11.5], [400., 0.]]),
    ];
    // The avenue, and a street 25 m beside it.
    let line = |y: f64, xs: &[f64]| xs.windows(2).map(|x| vec![[x[0], y], [x[1], y]]).collect::<Vec<_>>();
    ways.extend(line(0., &[-800., -600., -400., -200., 0., 200., 400., 600., 800.]).into_iter().map(|l| (AVENUE, l)));
    ways.extend(line(25., &[-800., -600., -400., -200., 200., 400., 600., 800.]).into_iter().map(|l| (STREET, l)));
    for y in [150., 300., -150., -300.] { ways.extend(line(y, &[-800., -600., -400., -200., 0., 200., 400., 600., 800.]).into_iter().map(|l| (STREET, l))); }
    ways.extend(line(500., &[-200., 0., 200.]).into_iter().map(|l| (STREET, l)));
    for x in [-800., -600., -400., -200., 200., 400., 600., 800.] {
        for y in [[-300., -150.], [-150., 0.], [0., 25.], [25., 150.], [150., 300.]] { ways.push((STREET, vec![[x, y[0]], [x, y[1]]])); }
    }
    // Under the motorway, and around in the middle.
    ways.push((STREET, vec![[0., 300.], [0., 500.]]));
    let ring = |a: f64| [18. * a.to_radians().cos(), 75. + 18. * a.to_radians().sin()];
    for from in [90., 270.] { ways.push((Kind { oneway: true, lanes: 1, round: true, ..STREET }, (0..=9).map(|i| ring(from + 20. * f64::from(i))).collect())); }
    ways.extend([vec![[0., 0.], ring(270.)], vec![ring(90.), [0., 150.]], vec![[0., 150.], [0., 300.]], vec![[0., -300.], [0., -150.]], vec![[0., -150.], [0., 0.]]].map(|l| (STREET, l)));

    let node = |[x, y]: [f64; 2]| ((x * 10.).round() as i64 + 100_000) as u64 * 1_000_000 + ((y * 10.).round() as i64 + 100_000) as u64;
    let mut tiles = BTreeMap::<TileId, SemanticTile>::new();
    for (i, (kind, line)) in ways.iter().enumerate() {
        let road = Road {
            id: i as u64 + 1, class: kind.class.into(), width_cm: kind.width, lanes: kind.lanes, lanes_forward: if kind.oneway { kind.lanes } else { kind.lanes / 2 },
            oneway: kind.oneway, roundabout: kind.round, structure: kind.structure as i32, from: node(line[0]), to: node(line[line.len() - 1]), ..Default::default()
        };
        // A point every 2 m, the exact ones at the tiles' edges added.
        let fine: Vec<[f64; 2]> = line.windows(2).flat_map(|w| {
            let [a, b] = [w[0], w[1]].map(|p| { let (lat, lon) = plane.geographic(DVec2::from(p)); DVec2::from(map_format::geo::mercator(lat, lon, UNIT)) });
            let n = (DVec2::from(w[0]).distance(DVec2::from(w[1])) / 2.).ceil();
            let mut ks: Vec<f64> = (0..n as i32).map(|k| f64::from(k) / n).collect();
            for (from, to) in [(a.x, b.x), (a.y, b.y)] {
                let edge = from.max(to).floor();
                if edge > from.min(to) && edge < from.max(to) { ks.push((edge - from) / (to - from)); }
            }
            ks.sort_by(f64::total_cmp);
            ks.into_iter().map(move |k| a.lerp(b, k).to_array()).collect::<Vec<_>>()
        }).chain([{ let (lat, lon) = plane.geographic(DVec2::from(line[line.len() - 1])); map_format::geo::mercator(lat, lon, UNIT) }]).collect();
        let tile = |a: &[f64; 2], b: &[f64; 2]| TileId { z: UNIT, x: ((a[0] + b[0]) / 2.) as u32, y: ((a[1] + b[1]) / 2.) as u32 };
        let mut from = 0;
        for k in 1..fine.len() {
            let own = tile(&fine[k - 1], &fine[k]);
            if k + 1 < fine.len() && tile(&fine[k], &fine[k + 1]) == own { continue; }
            let points = fine[from..=k].iter().map(|[x, y]| [x - f64::from(own.x), y - f64::from(own.y)].map(|v| (v * SEMANTIC_EXTENT).round() as i32));
            tiles.entry(own).or_insert_with(|| SemanticTile { x: own.x, y: own.y, ..Default::default() }).roads.push(Road { line: Some(Line::new(points)), ..road.clone() });
            from = k;
        }
    }
    (origin, tiles.into_values().collect())
}
