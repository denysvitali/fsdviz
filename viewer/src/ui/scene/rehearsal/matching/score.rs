//! Holds what the viewer showed against the reference, and adds it up.
use super::graph::{Edge, Graph, Spot};
use super::reference::{Found, Place};
use glam::DVec2;
use serde::{Deserialize, Serialize};

/// Below this the reference may be wrong itself, and says nothing.
pub const SURE: f64 = 0.95;
/// Metres along the road by which the viewer may be off without being wrong.
pub const ALONG: f64 = 15.;
/// Surfaces so far apart are two storeys.
const STOREY: f64 = 2.5;

/// What the viewer showed at one time.
#[derive(Clone, Copy, Debug)]
pub struct Sight {
    /// The store has the place.
    pub covered: bool,
    /// The map is the world, not the older look.
    pub shown: bool,
    /// Where on the map the car stood, and which way.
    pub at: DVec2,
    pub ahead: DVec2,
    /// Of the car and of the lowest and highest ground there.
    pub height: Option<f64>,
    pub surfaces: Option<[f64; 2]>,
    /// Lanes that the car itself saw to its left and right.
    pub seen: Option<[u8; 2]>,
}

/// None where there is nothing to say.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Verdict {
    pub shown: bool,
    pub road: bool,
    pub direction: Option<bool>,
    pub storey: Option<bool>,
    pub lane: Option<bool>,
}

impl Verdict {
    /// What is wrong with it, the worst first.
    pub fn fault(&self) -> Option<&'static str> {
        if !self.shown { return Some("older look"); }
        if !self.road { return Some("road"); }
        if self.direction == Some(false) { return Some("direction"); }
        (self.storey == Some(false)).then_some("storey")
    }

    fn worth(&self) -> f64 {
        if self.fault().is_some() { 0. } else if self.lane == Some(false) { 0.5 } else { 1. }
    }
}

/// Metres off the road's surface.
fn over(graph: &Graph, e: Edge, spot: &Spot) -> f64 {
    (spot.right.abs() - graph.roads[e.road].half).max(0.).hypot(spot.beyond)
}

impl Sight {
    fn upper(&self) -> Option<bool> {
        let [low, high] = self.surfaces.filter(|[low, high]| high - low > STOREY)?;
        self.height.map(|h| (h - high).abs() < (h - low).abs())
    }

    /// Roads that it is on as shown, whatever the reference says.
    fn on(&self, graph: &Graph) -> Vec<Edge> {
        graph.near(self.at, 20.).into_iter().flat_map(|road| graph.edges(road)).filter(|e| {
            let spot = graph.spot(*e, self.at);
            over(graph, *e, &spot) < 0.5 && spot.ahead.dot(self.ahead) > 0.7
                && self.upper().zip(graph.upper(e.road, self.at)).is_none_or(|(a, b)| a == b)
        }).collect()
    }
}

/// The reference's roads a little before and after each time, or none where it
/// isn't sure.
pub fn ways(graph: &Graph, places: &[Option<Place>], found: &[Option<Found>]) -> Vec<Vec<Edge>> {
    (0..found.len()).map(|i| {
        let Some(own) = found[i].filter(|f| f.sure >= SURE) else { return vec![] };
        let mut way = vec![own.edge];
        for later in [true, false] {
            let (mut last, mut far, mut j) = (own.edge, 0., i);
            // At least the next one, for what lies between.
            while far < ALONG || j == i {
                let moved = if later { j += 1; places.get(j) } else { if j == 0 { break; } j -= 1; places.get(j + 1) };
                let (Some(Some(moved)), Some(Some(next))) = (moved, found.get(j)) else { break };
                far += moved.moved.abs();
                if next.edge != last {
                    let (a, b) = if later { (last, next.edge) } else { (next.edge, last) };
                    way.extend(graph.between(a, b, moved.moved.abs() + 40.).unwrap_or_default());
                    way.push(next.edge);
                    last = next.edge;
                }
            }
        }
        way
    }).collect()
}

/// `way` is where the car was, by [`ways`].
pub fn verdict(graph: &Graph, way: &[Edge], sight: &Sight) -> Verdict {
    let mut out = Verdict { shown: sight.shown, ..Default::default() };
    if !sight.shown { return out; }
    let (off, edge, spot) = way.iter().map(|e| { let spot = graph.spot(*e, sight.at); (over(graph, *e, &spot), *e, spot) })
        // Where they overlap, the one that runs like the car.
        .min_by(|a, b| a.0.max(0.3).total_cmp(&b.0.max(0.3)).then(b.2.ahead.dot(sight.ahead).total_cmp(&a.2.ahead.dot(sight.ahead)))).expect("a way");
    let nearer = || graph.near(sight.at, 20.).into_iter().filter(|road| way.iter().all(|e| e.road != *road)).any(|road| {
        let e = Edge { road, back: false };
        let spot = graph.spot(e, sight.at);
        spot.ahead.dot(sight.ahead).abs() > 0.8 && over(graph, e, &spot) < off
    });
    // Beside the road is still on it, unless that is another one.
    out.road = off < 0.3 || off < 2. && !nearer();
    if !out.road { return out; }

    let along = spot.ahead.dot(sight.ahead);
    // Who turns crosses the other side.
    let plain = along > 0.96 && spot.s > ALONG && graph.length(edge.road) - spot.s > ALONG;
    let [own, other] = graph.lanes(edge);
    let sides = other > 0 && graph.roads[edge.road].half > 2.7;
    out.direction = Some(along > 0.2 && !(plain && sides && spot.right < graph.divide(edge) - 1.));
    out.storey = sight.upper().zip(graph.upper(edge.road, sight.at)).map(|(a, b)| a == b);
    out.lane = sight.seen.filter(|_| plain && graph.roads[edge.road].counted).and_then(|seen| {
        let all = own + other;
        // Those to the left and right of the one so far from the left. More
        // than there are is a map or a car that is wrong about the road.
        let fits = |i: u8| seen[0] <= i && seen[1] < all - i;
        let lanes = other..all;
        if !lanes.clone().any(fits) || lanes.clone().all(fits) { return None; }
        let i = f64::from(other) + (spot.right - graph.divide(edge)) / graph.lane(edge.road);
        Some(fits((i.max(f64::from(other)) as u8).min(all - 1)))
    });
    out
}

/// So many of so many.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Part {
    pub n: usize,
    pub of: usize,
}

impl Part {
    fn of(all: impl Iterator<Item = bool>) -> Self {
        all.fold(Self::default(), |p, yes| Self { n: p.n + usize::from(yes), of: p.of + 1 })
    }

    fn percent(&self) -> f64 {
        100. * self.n as f64 / self.of as f64
    }
}

/// One time over which it was wrong, seconds.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Stretch {
    pub from: usize,
    pub seconds: usize,
    pub fault: String,
}

/// The result, which says nothing of where or when.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Summary {
    pub score: f64,
    pub seconds: usize,
    pub km: f64,
    /// Of those on the map, where the reference is sure, and where it knows of
    /// no road.
    pub sure: Part,
    pub nowhere: Part,
    pub older: Part,
    pub road: Part,
    pub direction: Part,
    pub storey: Part,
    pub lane: Part,
    pub stretches: Vec<Stretch>,
    /// Moves between roads that don't connect.
    pub leaps: usize,
    /// Seconds after each jump until all was right. None if it never was.
    pub jumps: Vec<Option<f64>>,
}

/// Once per second.
pub struct Judged {
    pub verdicts: Vec<Option<Verdict>>,
    pub summary: Summary,
}

pub fn judge(graph: &Graph, places: &[Option<Place>], found: &[Option<Found>], sights: &[Option<Sight>]) -> Judged {
    let ways = ways(graph, places, found);
    let verdicts: Vec<Option<Verdict>> = ways.iter().zip(sights).map(|(way, sight)| {
        sight.as_ref().filter(|s| s.covered && !way.is_empty()).map(|s| verdict(graph, way, s))
    }).collect();
    let all: Vec<Verdict> = verdicts.iter().flatten().copied().collect();
    let shown = || all.iter().filter(|v| v.shown);
    let covered = |i: &usize| sights[*i].as_ref().is_some_and(|s| s.covered);

    let mut stretches: Vec<Stretch> = vec![];
    let mut last: Option<usize> = None;
    for (i, v) in verdicts.iter().enumerate() {
        let Some(v) = v else { continue };
        match v.fault().filter(|_| v.shown) {
            Some(fault) => {
                match stretches.last_mut().filter(|_| last.is_some_and(|l| i - l < 5)) {
                    Some(s) => s.seconds = i + 1 - s.from,
                    None => stretches.push(Stretch { from: i, seconds: 1, fault: fault.into() }),
                }
                last = Some(i);
            }
            None => last = None,
        }
    }
    stretches.retain(|s| s.seconds > 3);

    let moved = |i: usize| places[i].map_or(0., |p| p.moved.abs());
    let leaps = (1..sights.len()).filter(|&i| {
        let (Some(a), Some(b)) = (&sights[i - 1], &sights[i]) else { return false };
        if !a.shown || !b.shown || places[i].is_none_or(|p| p.loose) { return false; }
        let (from, to) = (a.on(graph), b.on(graph));
        !from.is_empty() && !to.is_empty() && !from.iter().any(|a| {
            let reach = graph.reach(graph.end(*a), moved(i) + 35.);
            to.iter().any(|b| a.road == b.road || graph.start(*a) == graph.end(*b) || reach.contains_key(&graph.start(*b)))
        })
    }).count();

    let summary = Summary {
        score: 100. * all.iter().map(Verdict::worth).sum::<f64>() / all.len().max(1) as f64,
        seconds: sights.len(),
        km: (0..places.len()).map(moved).sum::<f64>() / 1000.,
        sure: Part::of((0..found.len()).filter(covered).map(|i| !ways[i].is_empty())),
        nowhere: Part::of((0..found.len()).filter(covered).map(|i| found[i].is_none())),
        older: Part::of(all.iter().map(|v| !v.shown)),
        road: Part::of(shown().map(|v| v.road)),
        direction: Part::of(shown().filter_map(|v| v.direction)),
        storey: Part::of(shown().filter_map(|v| v.storey)),
        lane: Part::of(shown().filter_map(|v| v.lane)),
        stretches, leaps, jumps: vec![],
    };
    Judged { verdicts, summary }
}

impl Summary {
    /// Seconds after a jump, in the middle. Those that never got there count
    /// as infinitely many.
    fn delay(&self) -> f64 {
        let mut all: Vec<f64> = self.jumps.iter().map(|j| j.unwrap_or(f64::INFINITY)).collect();
        all.sort_by(f64::total_cmp);
        all.get(all.len() / 2).copied().unwrap_or(f64::NAN)
    }

    /// What there is to say, as a name, a number, its unit and how many it is of.
    fn rows(&self) -> Vec<(&'static str, f64, &'static str, usize)> {
        let part = |name, p: &Part| (name, p.percent(), "%", p.of);
        let wrong = self.stretches.iter().map(|s| s.seconds).sum::<usize>() as f64;
        vec![
            ("score", self.score, "", self.sure.n),
            part("reference sure", &self.sure), part("  knows no road", &self.nowhere),
            part("older look", &self.older), part("right road", &self.road), part("right direction", &self.direction),
            part("right storey", &self.storey), part("right lane", &self.lane),
            ("wrong over 3 s", self.stretches.len() as f64, "times", self.sure.n), ("  in all", wrong, "s", self.sure.n),
            ("impossible moves", self.leaps as f64 / self.km.max(1e-3), "/km", self.km as usize),
            ("right after a jump", self.delay(), "s", self.jumps.len()),
            ("  never", self.jumps.iter().filter(|j| j.is_none()).count() as f64, "times", self.jumps.len()),
        ]
    }

    pub fn print(&self) {
        println!("{} s, {:.1} km", self.seconds, self.km);
        for (name, v, unit, of) in self.rows() {
            if v.is_nan() { println!("{name:20}       -"); } else { println!("{name:20} {v:7.2} {unit:5} of {of}"); }
        }
        for s in &self.stretches { println!("  wrong {:9} from second {:4} for {:3} s", s.fault, s.from, s.seconds); }
    }

    pub fn compare(&self, before: &Self) {
        println!("{:20} {:>7}    {:>7}", "", "before", "after");
        for ((name, a, unit, _), (_, b, ..)) in before.rows().into_iter().zip(self.rows()) { println!("{name:20} {a:7.2} -> {b:7.2} {unit:5} {:+.2}", b - a); }
    }
}
