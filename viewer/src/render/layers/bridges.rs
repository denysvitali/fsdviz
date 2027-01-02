//! Mapped overpasses (docs/scenery.md § Overpasses). The scene's ground
//! follows the road we drive, so what matters is how a deck stands to it:
//! overhead, or the very deck we are on. Every deck follows its mapped line
//! at its mapped length, however it bends and at whatever angle it passes
//! over us. Beyond its ends the road comes down a ramp, where no other road
//! and not our own path is in the way.
//!
//! The decks around the car are planned and meshed once ([`Works`]), in
//! metres about an anchor. Each frame only places them ([`crate::render::layers::bridges_gpu`]).
mod ends;
mod gallery;
pub mod hollow;
mod lines;
pub mod mesh;
mod ride;
pub mod tunnel;

use super::barriers::{Soffit, Tube};
use super::buildings_fit::Affine2;
use super::buildings_mesh::{tile_bounds, GroundKey, Plan, TileFrame};
use crate::analysis::geo::GeoFrame;
use crate::analysis::geometry::{self, length};
use crate::analysis::pose::{drive_poses, with_poses, PoseSample, Poses};
use crate::analysis::route::{local_position, Pose, Timed};
use crate::log::Log;
use crate::scenery::{details::{Nearby, Road}, mvt::{ground::Areas, Bridge}, TileId};
use glam::Vec2;
use lines::Street;
pub use ride::Sample;

/// |sine| below which a way runs alongside the road instead of crossing it.
pub const ALONGSIDE: f32 = 0.36;
/// Decks kept, nearest first: each has three slots in bridges.wgsl.
pub const LIMIT: usize = 32;
/// One level of the map's relative order, metres. Includes the girders.
pub const LEVEL: f32 = 6.5;
/// Decks are planned this far from the anchor, metres. From anywhere the car
/// can be meanwhile, they fade out before that (bridges.wgsl).
const REACH: f32 = 340.;
/// The anchor follows the car after this many metres.
const MOVE: f32 = 90.;
/// Registration shift that plans them again, metres.
const DRIFT: f64 = 1.;
/// Seconds a deck takes to come or go.
const EASE: f32 = 0.6;

/// One bridge centreline of a tile, in its metres.
#[derive(Clone, Debug, PartialEq)]
pub struct Way {
    line: Vec<Vec2>,
    half: f32,
    layer: u8,
    kind: Kind,
    oneway: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Road,
    Railway,
    Path,
}

impl Way {
    /// The ends of each piece of a road's deck, and half its width.
    pub fn pieces(&self) -> impl Iterator<Item = ([Vec2; 2], f32)> + '_ {
        self.line.windows(2).filter(|_| self.kind == Kind::Road).map(|w| ([w[0], w[1]], self.half))
    }

    pub fn tile(frame: &TileFrame, bridges: Vec<Bridge>) -> Vec<Self> {
        bridges.into_iter().map(|b| Self {
            line: b.line.into_iter().map(|[x, y]| Vec2::from(frame.local(x, y))).collect(),
            half: b.half_width,
            layer: b.layer,
            kind: if b.railway { Kind::Railway } else if b.path { Kind::Path } else { Kind::Road },
            oneway: b.oneway,
        }).collect()
    }
}

/// The direction of traffic against a line's own.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Flow {
    #[default]
    Both,
    Along,
    Against,
}

impl Flow {
    fn of(oneway: bool) -> Self {
        if oneway { Self::Along } else { Self::Both }
    }

    fn turned(self) -> Self {
        match self { Self::Both => Self::Both, Self::Along => Self::Against, Self::Against => Self::Along }
    }

    /// Whether traffic may head this way, by its cosine to the line.
    fn allows(self, cos: f32) -> bool {
        match self { Self::Both => true, Self::Along => cos > 0., Self::Against => cos < 0. }
    }
}

/// A tile's bridges and roads, its centre about the anchor and its bounds.
pub struct Source<'a> {
    pub offset: Vec2,
    pub bounds: [Vec2; 2],
    pub ways: &'a [Way],
    pub roads: &'a [Road],
    pub land: &'a Areas,
}

/// A cross-section of a deck. `side` points right of its direction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Station {
    pub at: Vec2,
    pub side: Vec2,
    /// Metres along the deck.
    pub along: f32,
    /// Half widths left and right. A side that `meets` a neighbouring deck
    /// ends halfway to it, without an edge.
    pub half: [f32; 2],
    pub meets: [bool; 2],
    /// How far a side that `meets` another lies over it.
    pub laps: [f32; 2],
    /// Height of the surface.
    pub top: f32,
    /// Between retaining walls from here to the next station.
    pub solid: bool,
}

#[derive(Clone, Debug)]
pub struct Deck {
    pub kind: Kind,
    /// Levels above the ground: decks it crosses over count, the map's own
    /// numbers often don't.
    pub rank: u8,
    pub half: f32,
    /// Ramp, mapped deck, ramp.
    pub stations: Vec<Station>,
    /// The mapped part of `stations`.
    pub mapped: std::ops::Range<usize>,
    /// Column centres and the height they reach.
    pub columns: Vec<(Vec2, f32)>,
    /// Ends cut off out of sight, not where the bridge ends.
    cut: [bool; 2],
    /// Ends up there on an abutment, for want of room to come down.
    abutment: [bool; 2],
    /// Our own road leads straight onto it. Unless it passes over us it is
    /// on our level then, and what it crosses lies lower.
    ours: bool,
    /// How far it stands below its height above the ground because our own
    /// bridge does (hollow.rs).
    pub sunk: Option<hollow::Sunk>,
    /// Our road runs across it, or its other carriageway does.
    pub laid: bool,
    /// Stretches of either side without a parapet, in metres along it.
    gaps: [Vec<[f32; 2]>; 2],
    flow: Flow,
}

/// How a deck stands to our road now.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Stand {
    /// 0 while it is the deck we drive, or below it.
    pub presence: f32,
    /// Metres our own deck already is up there.
    pub drop: f32,
    /// How far the land it stands on is sunk.
    low: f32,
    /// 0 for a ramp in the way of a path not known when it was planned.
    pub ramps: [f32; 2],
    /// Where our road is nearest, and its direction.
    pub road: [Vec2; 2],
}

impl Stand {
    /// Down with the land below our own bridge.
    fn sink(&mut self, deck: &Deck, hollow: Option<&hollow::Hollow>, turned: f32) {
        let Some(sunk) = deck.sunk else {
            let ends = [deck.mapped.start, deck.mapped.end - 1].map(|i| deck.stations[i].at);
            self.low = hollow.map_or(0., |h| h.at(ends[0], turned).min(h.at(ends[1], turned)));
            return;
        };
        let share = if sunk.turns { turned } else { 1. };
        if share == 0. { return; }
        (self.presence, self.drop) = (1., sunk.drop * share);
        // Our own road goes on beyond the ends as it is.
        if deck.on_our_level() { self.ramps = [(1. - 3. * share).max(0.); 2]; }
    }

    /// Whether it has come down to our level, or below it, with the land. One
    /// that we pass below first is overhead until then.
    pub fn settled(&self, deck: &Deck) -> bool {
        deck.sunk.is_some_and(|s| self.drop > 0.5 * s.drop)
    }

    /// Metres below where it stands on flat land.
    pub fn down(&self) -> f32 {
        self.drop.max(self.low)
    }
}

/// Everything raised around an anchor, nearest first.
#[derive(Default)]
pub struct Works {
    pub decks: Vec<Deck>,
    streets: Vec<Street>,
    /// Roads through short underpasses: what crosses them is up there. And
    /// those on a bank between a tunnel and a bridge. The ride follows both.
    under: Vec<Street>,
    /// Bridges with nothing on the map below them, over a stream or a
    /// culvert. They are roads on the ground like any other.
    level: Vec<Vec<Vec2>>,
    pub galleries: Vec<gallery::Gallery>,
    /// Every tunnel on the map, and which of them we drive through.
    pub tubes: Vec<tunnel::Tunnel>,
    /// The 3D map alone draws the lining. All backgrounds need the
    /// tunnel corridor to keep surface buildings off the driven road.
    lined: bool,
    pub ours: Vec<usize>,
    /// Columns that a measured wall stands in for.
    spare: Vec<Vec2>,
    /// The land below the bridges we drive over.
    pub hollow: Option<std::rc::Rc<hollow::Hollow>>,
}

impl Works {
    /// `route`: the driven path as far as it is known. `sink`: the land may
    /// lie lower below our own bridges.
    pub fn plan(sources: &[Source], route: &[Sample], sink: bool) -> Self {
        let (works, rails) = Self::draft(sources, route, sink);
        works.finish(sources, rails, route)
    }

    /// The decks' centrelines, streets and tunnels, and the railways: enough
    /// to tell where we drive, for a fraction of the time. [`Self::finish`]
    /// makes the rest.
    fn draft(sources: &[Source], route: &[Sample], sink: bool) -> (Self, Vec<Street>) {
        let lines::Gathered { lines, mut streets, mut rails, banks, mut waters } = lines::gather(sources);
        if !sink {
            rails.clear();
            waters.clear();
        }
        let chains = lines::chains(lines);
        let (tubes, mut under) = tunnel::find(sources);
        let raised = lines::raised(&chains, [&streets, &under], &rails, &waters, route);
        under.extend(banks);
        let ranks = lines::ranks(&chains, &raised);
        let mut level = vec![];
        for (chain, _) in chains.iter().zip(&raised).filter(|(c, up)| !**up && c.kind == Kind::Road) {
            streets.push(Street { bounds: bounds(&chain.points), points: chain.points.clone(), half: chain.half, flow: chain.flow });
            level.push(chain.points.clone());
        }
        let mut decks: Vec<Deck> = chains.iter().zip(ranks).zip(raised).filter(|(_, up)| *up).flat_map(|((c, rank), _)| lines::deck(c, rank)).collect();
        let distance = |d: &Deck| d.stations.iter().map(|s| s.at.length()).fold(f32::MAX, f32::min);
        decks.sort_by(|a, b| distance(a).total_cmp(&distance(b)));
        decks.truncate(LIMIT);
        let ours = tunnel::ours(&tubes, &streets, route);
        (Self { decks, streets, under, level, tubes, ours, lined: sink, ..Self::default() }, rails)
    }

    fn finish(self, sources: &[Source], rails: Vec<Street>, route: &[Sample]) -> Self {
        let mut works = self;
        let owned = works.owned(route);
        let turn = if works.lined { hollow::settle(&mut works.decks, route, &owned) } else { Default::default() };
        ends::ramps(&mut works.decks, &works.streets, route, &owned);
        lines::widen(&mut works.decks, route, &owned);
        lines::meet(&mut works.decks);
        ends::columns(&mut works.decks, [&works.streets, &rails], route, &owned);
        // The cells keep their places on the map.
        let phase = sources.iter().find(|s| !apart([-s.offset; 2], s.bounds, 0.)).map_or(Vec2::ZERO, |s| s.offset);
        works.hollow = hollow::Hollow::new(&works.decks, [&works.streets, &rails], route, &owned, turn, phase).map(std::rc::Rc::new);
        if let Some(hollow) = &works.hollow { hollow::open(&mut works.decks, &works.streets, route, hollow); }
        works
    }
}

impl Works {
    /// The tunnels we drive through.
    pub fn tunnels(&self) -> impl Iterator<Item = &tunnel::Tunnel> {
        self.ours.iter().map(|&k| &self.tubes[k])
    }

    /// Surface tracks must clear the actual tunnel even if the paint
    /// network lacks it, or the short route used to draw the map misses it.
    fn tunnel_spans(&self) -> Vec<([Vec2; 2], f32)> {
        self.tunnels().flat_map(|tube| tube.line.windows(2).filter_map(move |w| {
            // Overlap adjacent rectangles at bends and leave room for the
            // width of a railway stroke at a joint.
            let along = (w[1] - w[0]).try_normalize()?;
            Some(([w[0] - along * 1.5, w[1] + along * 1.5], tube.room()))
        })).collect()
    }

    pub fn linings(&self) -> impl Iterator<Item = &tunnel::Tunnel> {
        self.tunnels().filter(|_| self.lined)
    }
}

/// Distance from `p` to the segment and the nearest point on it.
fn nearest(p: Vec2, a: Vec2, b: Vec2) -> (f32, Vec2) {
    let q = geometry::foot(p, a, b);
    (p.distance(q), q)
}

/// The nearest point of a polyline: its distance, itself, the direction
/// there and metres along the line.
fn foot(p: Vec2, line: &[Vec2]) -> Option<(f32, Vec2, Vec2, f32)> {
    let mut along = 0.;
    let mut best: Option<(f32, Vec2, Vec2, f32)> = None;
    for w in line.windows(2) {
        let (d, q) = nearest(p, w[0], w[1]);
        if best.is_none_or(|b| d < b.0) {
            best = Some((d, q, (w[1] - w[0]).normalize_or_zero(), along + w[0].distance(q)));
        }
        along += w[0].distance(w[1]);
    }
    best
}

/// [`foot`] of a place less than `reach` from a line, without the metres
/// along it. Skips most pieces of the line by their bounds.
fn foot_near(p: Vec2, line: &[Vec2], reach: f32) -> Option<(f32, Vec2, Vec2)> {
    let by = reach + SPARE;
    let mut best: Option<(f32, Vec2, [Vec2; 2])> = None;
    for w in line.windows(2) {
        if apart([p; 2], [w[0].min(w[1]), w[0].max(w[1])], by) { continue; }
        let (d, q) = nearest(p, w[0], w[1]);
        if best.is_none_or(|b| d < b.0) { best = Some((d, q, [w[0], w[1]])); }
    }
    best.filter(|b| b.0 < reach).map(|(d, q, [a, b])| (d, q, (b - a).normalize_or_zero()))
}

/// For skipping what is farther than some distance by its bounds alone,
/// without cutting it fine: metres to spare.
const SPARE: f32 = 0.01;

fn bounds(line: &[Vec2]) -> [Vec2; 2] {
    line.iter().fold([Vec2::MAX, Vec2::MIN], |[lo, hi], &p| [lo.min(p), hi.max(p)])
}

fn apart([a, b]: [Vec2; 2], [c, d]: [Vec2; 2], by: f32) -> bool {
    (a - by).cmpgt(d).any() || (b + by).cmplt(c).any()
}

impl Deck {
    /// The mapped centreline.
    fn line(&self) -> Vec<Vec2> {
        self.stations[self.mapped.clone()].iter().map(|s| s.at).collect()
    }

    /// Whether it lies as high as our road although it is a bridge.
    fn on_our_level(&self) -> bool {
        self.sunk.is_some_and(|s| s.drop == LEVEL * f32::from(self.rank))
    }

    fn widest(&self) -> f32 {
        self.stations.iter().flat_map(|s| s.half).fold(0., f32::max)
    }
}

/// What the ground map needs to know: the middles of the decks above it,
/// which it leaves out, and of the bridges at its own level.
#[derive(Default)]
pub struct Overhead {
    anchor: (f64, f64),
    lines: Vec<Vec<Vec2>>,
    level: Vec<Vec<Vec2>>,
    tunnels: Vec<([Vec2; 2], f32)>,
    /// Bumps when a deck or tunnel becomes ours, or no longer is.
    pub version: u64,
}

impl Overhead {
    /// Both in metres about another anchor.
    pub fn about(&self, anchor: (f64, f64)) -> [Vec<Vec<Vec2>>; 2] {
        let (e, n) = local_position(anchor, self.anchor);
        [&self.lines, &self.level].map(|lines| lines.iter().map(|l| l.iter().map(|&p| p + Vec2::new(e as f32, n as f32)).collect()).collect())
    }

    pub fn tunnels(&self, anchor: (f64, f64)) -> Vec<([Vec2; 2], f32)> {
        let (e, n) = local_position(anchor, self.anchor);
        let by = Vec2::new(e as f32, n as f32);
        self.tunnels.iter().map(|&(line, half)| (line.map(|p| p + by), half)).collect()
    }

    /// Whether the map already leaves out the decks the land is sunk below.
    fn knows(&self, anchor: (f64, f64), decks: &[Deck]) -> bool {
        let [lines, _] = self.about(anchor);
        decks.iter().filter(|d| d.sunk.is_some()).all(|d| d.line().windows(2).all(|w| Self::holds(&lines, w[0], w[1])))
    }

    /// Whether the road a–b is one of those decks. Two maps draw the same
    /// road within a metre or two.
    pub fn holds(lines: &[Vec<Vec2>], a: Vec2, b: Vec2) -> bool {
        let dir = (b - a).normalize_or_zero();
        lines.iter().any(|l| foot((a + b) * 0.5, l).is_some_and(|f| f.0 < 3. && f.2.perp_dot(dir).abs() < ALONGSIDE))
    }
}

/// The overpasses about the car: planned again when it has moved on, or the
/// map or the registration changed.
#[derive(Default)]
pub struct Overpasses {
    pub works: Works,
    /// What metres are counted from, latitude and longitude.
    pub anchor: (f64, f64),
    /// How each deck stands now, on its way to where it should.
    pub stands: Vec<Stand>,
    /// [`hollow::Turn::at`] where we are.
    pub turned: f32,
    /// How far inside a tunnel the car is, 0 to 1.
    pub enclosed: f32,
    /// How far the position is off now (`Works::astray`).
    pub astray: Vec2,
    /// Bumps with every plan.
    pub revision: u64,
    tiles: Vec<GroundKey>,
    sink: bool,
    /// The `Nearby::revision` the galleries were found in.
    details: u64,
    /// Pose plane to metres about the anchor.
    basis: Option<Affine2>,
    /// How far the map was moved already when `basis` was found.
    applied: Vec2,
    /// Without what the position is off by.
    route: Vec<Sample>,
    /// That at every sample driven.
    off: Vec<Vec2>,
    /// The same for the land beside it. Live only.
    pub way: std::rc::Rc<super::hillside::Course>,
    owned: Vec<Option<usize>>,
    /// Live: when the route was last read.
    read: Option<f64>,
    /// Where each deck should stand, and the metres driven when asked.
    goals: Vec<Stand>,
    asked: f32,
    pub overhead: std::rc::Rc<Overhead>,
}

/// What the overpasses are looked at from.
pub struct Look<'a> {
    pub geo: &'a GeoFrame,
    pub log: &'a Log,
    pub poses: Poses<'a>,
    pub pose: &'a PoseSample,
    pub live: bool,
    /// Replay seconds since the last look. None shows the result at once.
    pub dt: Option<f64>,
    /// Whether the land may lie lower below our own bridges: not on a photo.
    pub sink: bool,
    /// How far `geo` is moved to where we are (`Scenery::astray`).
    pub astray: Vec2,
}

impl Overpasses {
    /// Columns are a guess. None stands beside a wall measured to carry the
    /// deck.
    pub fn carried(&mut self, walls: &[[f64; 2]]) {
        const BESIDE: f32 = 4.;
        let Some(basis) = &self.basis else { return };
        let walls: Vec<_> = walls.iter().map(|&p| { let [x, y] = basis.apply(p); Vec2::new(x as f32, y as f32) }).collect();
        let spare: Vec<_> = self.works.decks.iter().flat_map(|d| &d.columns).map(|c| c.0).filter(|c| walls.iter().any(|w| w.distance(*c) < BESIDE)).collect();
        if spare != self.works.spare {
            self.works.spare = spare;
            self.revision += 1;
        }
    }

    /// Metres driven start over in a new live window. The decks stay.
    pub fn renew(&mut self) {
        self.read = None;
    }

    pub fn update<'a>(&mut self, look: &Look, plans: impl Iterator<Item = &'a Plan> + Clone, details: &Nearby) {
        let Look { geo, pose, live, dt, sink, astray, .. } = *look;
        let car = Vec2::new(pose.east as f32, pose.north as f32);
        let away = geo.to_scene(self.anchor.0, self.anchor.1).length();
        let same = self.basis.is_some() && self.sink == sink && away < MOVE && self.tiles.iter().copied().eq(plans.clone().map(|p| p.ground_key));
        let anchor = if same { self.anchor } else { geo.car() };
        let Some(basis) = basis(geo, pose, anchor) else { return };
        let moved = self.basis.is_none_or(|old| [[0., 0.], [100., 0.], [0., 100.]].iter().any(|d| {
            let p = [f64::from(car.x) + d[0], f64::from(car.y) + d[1]];
            let (a, b) = (old.apply(p), basis.apply(p));
            let by = (astray - self.applied).as_dvec2();
            (b[0] - a[0] + by.x).hypot(b[1] - a[1] + by.y) > DRIFT
        }));
        // Live, the registration keeps moving, and the route is read again
        // all the time. The decks are on the map and don't depend on it.
        let plan = !same || moved && !live;
        if live || plan || astray != self.applied { (self.basis, self.applied) = (Some(basis), astray); }
        if plan {
            (self.anchor, self.sink) = (anchor, sink);
            self.tiles = plans.clone().map(|p| p.ground_key).collect();
            self.revision += 1;
            self.route = self.driven(look);
            let sources: Vec<Source> = plans.clone().map(|plan| {
                let (e, n) = local_position(anchor, plan.tile.center());
                let (lo, hi) = tile_bounds(plan.tile);
                Source { offset: Vec2::new(e as f32, n as f32), bounds: [lo.into(), hi.into()], ways: &plan.bridges, roads: &plan.roads, land: &plan.land }
            }).collect();
            let (works, rails) = Works::draft(&sources, &self.route, sink);
            self.works = works;
            // Now that the roads are known, so is where we are, and live
            // where ours goes on.
            let strays = self.steer(pose, look.log);
            if live { self.look_ahead(pose, false); }
            if !live {
                let line = if strays { self.route.iter().map(|s| s.at).collect() } else { vec![] };
                self.way = std::rc::Rc::new(super::hillside::Course { anchor, line });
            }
            self.works = if live || strays { Works::plan(&sources, &self.route, sink) } else {
                std::mem::take(&mut self.works).finish(&sources, rails, &self.route)
            };
        }
        if plan || self.details != details.revision {
            let covered = details.tiles.iter().any(|(_, d)| d.roads.iter().any(|r| r.covered));
            if covered || !self.works.galleries.is_empty() {
                self.works.galleries = self.galleries(plans, details);
                self.revision += 1;
            }
            self.details = details.revision;
        }
        // A recording knows its route from the start.
        let read = live && self.read.is_none_or(|t| !(0.0..0.25).contains(&(pose.time - t)));
        let mut tunnel_change = false;
        if plan || read {
            self.read = Some(pose.time);
            if live {
                self.route = self.driven(look);
                self.steer(pose, look.log);
                self.look_ahead(pose, true);
            }
            self.owned = self.works.owned(&self.route);
            if !plan {
                let ours = tunnel::ours(&self.works.tubes, &self.works.streets, &self.route);
                if ours != self.works.ours {
                    tunnel_change = true;
                    self.works.ours = ours;
                    self.revision += 1;
                }
            }
        }
        let meters = pose.meters as f32;
        if plan || read || (meters - self.asked).abs() > 2. {
            let goals = self.works.stands(&self.route, &self.owned, meters);
            let turned = !plan && goals.iter().zip(&self.goals).zip(&self.works.decks).any(|((a, b), d)| d.sunk.is_none() && a.presence != b.presence);
            if plan || turned || tunnel_change {
                let tunnels = self.works.tunnel_spans();
                let (up, down): (Vec<_>, Vec<_>) = self.works.decks.iter().zip(&goals).partition(|(d, s)| s.presence > 0. || d.sunk.is_some());
                let turned = turned || self.overhead.tunnels != tunnels || !self.overhead.knows(self.anchor, &self.works.decks);
                let lines = up.into_iter().map(|(d, _)| d.line()).collect();
                let level = self.works.level.iter().cloned().chain(down.into_iter().filter(|(d, _)| d.ours).map(|(d, _)| d.line())).collect();
                self.overhead = std::rc::Rc::new(Overhead { anchor: self.anchor, lines, level, tunnels, version: self.overhead.version + u64::from(turned) });
            }
            (self.goals, self.asked) = (goals, meters);
        }
        self.astray = self.off_at(pose);
        let at = self.here(pose).0;
        self.enclosed = self.works.linings().map(|t| t.depth(at)).fold(0., f32::max);
        // The deck and the land below it go together.
        self.turned = self.works.hollow.as_ref().map_or(0., |h| h.turn.at(meters));
        self.goals.iter_mut().zip(&self.works.decks).for_each(|(s, d)| s.sink(d, self.works.hollow.as_deref(), self.turned));
        if plan || dt.is_none() {
            self.stands.clone_from(&self.goals);
            return;
        }
        let step = dt.unwrap_or_default() as f32 / EASE;
        for (s, to) in self.stands.iter_mut().zip(&self.goals) {
            let ease = |v: f32, to: f32, by: f32| v + (to - v).clamp(-by, by);
            *s = Stand {
                presence: ease(s.presence, to.presence, step), drop: ease(s.drop, to.drop, step * LEVEL), low: s.low,
                ramps: [0, 1].map(|e| ease(s.ramps[e], to.ramps[e], step)), road: to.road,
            };
        }
        self.stands.iter_mut().zip(&self.works.decks).for_each(|(s, d)| s.sink(d, self.works.hollow.as_deref(), self.turned));
    }

    fn galleries<'a>(&self, plans: impl Iterator<Item = &'a Plan> + Clone, details: &Nearby) -> Vec<gallery::Gallery> {
        let about = |tile: TileId| { let (e, n) = local_position(self.anchor, tile.center()); Vec2::new(e as f32, n as f32) };
        let roads = details.tiles.iter().flat_map(|(tile, d)| { let by = about(*tile); d.roads.iter().map(move |r| (by, r)) });
        let below = gallery::below(&self.works.decks);
        gallery::find(roads, |p| below(p) || plans.clone().any(|plan| {
            let (at, mut inside) = (p - about(plan.tile), false);
            plan.near(at.into(), 0., |id| inside |= plan.distance(id, at.into()) == 0.);
            inside
        }))
    }

    /// Takes what the position is off by from the route. Whether it is at all.
    fn steer(&mut self, pose: &PoseSample, log: &Log) -> bool {
        self.off = self.works.astray(&self.route, |time| super::aerial::half_widths(log, time).map(|h| h.map(|v| v as f32)));
        for (s, by) in self.route.iter_mut().zip(&self.off) { s.at -= *by; }
        self.astray = self.off_at(pose);
        self.off.iter().any(|by| *by != Vec2::ZERO)
    }

    fn off_at(&self, pose: &PoseSample) -> Vec2 {
        let so_far = self.route[..self.off.len()].partition_point(|s| s.meters <= pose.meters as f32);
        so_far.checked_sub(1).map_or(Vec2::ZERO, |i| self.off[i])
    }

    /// Where we are on the map, and our heading.
    fn here(&self, pose: &PoseSample) -> (Vec2, Vec2) {
        let (at, heading) = self.place(pose);
        (at + self.applied - self.astray, heading)
    }

    fn look_ahead(&mut self, pose: &PoseSample, survey: bool) {
        let (at, heading) = self.here(pose);
        let path = self.works.ahead(at, heading, ride::WINDOW, self.works.ridden(&self.route[self.route.len().saturating_sub(ride::EVIDENCE)..]).last().copied());
        let start = pose.meters as f32;
        // Off the map, still check the next 40 metres for a bridge.
        let straight = [at, at + heading * 40.];
        let ahead = ride::along(if path.is_empty() { &straight } else { &path }, start);
        if survey {
            let across = path.is_empty().then(|| ride::along(&self.works.crossing(at, heading), start));
            let mut line: Vec<_> = self.route.iter().chain(across.as_ref().unwrap_or(&ahead)).map(|s| s.at).collect();
            // Several changes of gear in the same parking spot count once.
            line.dedup_by(|a, b| a.distance(*b) < super::hillside::STEP);
            self.way = std::rc::Rc::new(super::hillside::Course { anchor: self.anchor, line });
        }
        self.route.extend(ahead);
    }

    /// A pose about the anchor, and its heading.
    fn place<P: Pose>(&self, p: &P) -> (Vec2, Vec2) {
        let Some(basis) = &self.basis else { return (Vec2::ZERO, Vec2::Y) };
        let (s, c) = p.heading().sin_cos();
        let to = |e: f64, n: f64| { let [x, y] = basis.apply([e, n]); Vec2::new(x as f32, y as f32) };
        let at = to(p.east(), p.north());
        (at, (to(p.east() + c, p.north() + s) - at).normalize_or(Vec2::Y))
    }

    /// The driven route near the anchor: all of a recording's, or so far.
    fn driven(&self, look: &Look) -> Vec<Sample> {
        let poses = if look.live { look.poses } else { drive_poses(&look.log.poses, &look.log.route) };
        with_poses!(poses, route => {
            let mut last = f64::NEG_INFINITY;
            route.iter().filter_map(|p| {
                if p.meters() - last < f64::from(ride::STEP) || !p.heading().is_finite() { return None; }
                last = p.meters();
                let (at, heading) = self.place(p);
                let at = at + self.applied;
                (at.length() < REACH).then_some(Sample { at, heading, time: p.time(), meters: p.meters() as f32 })
            }).collect()
        })
    }

    /// The mapped decks above our road near the car, and the one below us, as
    /// the walls along it know them (`barriers.rs`). They go a little past
    /// their ends: a map draws the span, and the wall that carries it stands
    /// at the end of it.
    pub fn soffits(&self, pose: &PoseSample) -> Vec<Soffit> {
        const REACH: f32 = 60.;
        const PAST: f32 = 4.;
        /// Beside a deck above us and beside our own.
        const ASIDE: [f32; 2] = [0.5, 2.5];
        let Some(place) = self.basis.as_ref().and_then(Affine2::inverse) else { return vec![] };
        let (car, _) = self.place(pose);
        let mut soffits = vec![];
        for (deck, stand) in self.works.decks.iter().zip(&self.goals).filter(|(_, s)| s.presence > 0.) {
            let stations = &deck.stations[deck.mapped.clone()];
            let last = stations.len().saturating_sub(2);
            let aside = ASIDE[usize::from(deck.laid)];
            soffits.extend(stations.windows(2).enumerate().filter(|(_, w)| !w[0].solid && w[0].at.distance(car) < REACH).map(|(i, w)| {
                let along = (w[1].at - w[0].at).normalize_or_zero() * PAST;
                let (from, to) = (if i == 0 { along } else { Vec2::ZERO }, if i == last { along } else { Vec2::ZERO });
                let edge = |s: &Station, k: usize, by: Vec2| s.at + by + s.side * (s.half[k] + aside) * if k == 0 { -1. } else { 1. };
                let corners = [edge(&w[0], 0, -from), edge(&w[0], 1, -from), edge(&w[1], 1, to), edge(&w[1], 0, to)];
                Soffit { corners: corners.map(|p| place.apply([p.x.into(), p.y.into()])).to_vec(), height: w[0].top.min(w[1].top) - mesh::SLAB - stand.down() }
            }));
        }
        soffits.retain(|s| s.height > 3. || s.height < 0.);
        soffits
    }

    /// The tunnels we drive through, for what must not stand in them.
    pub fn tubes(&self) -> Vec<Tube> {
        let Some(place) = self.basis.as_ref().and_then(Affine2::inverse) else { return vec![] };
        self.works.tunnels().map(|t| Tube { line: t.line.iter().map(|p| place.apply([p.x.into(), p.y.into()])).collect(), half: t.room().into() }).collect()
    }

    /// Metres from the car to the nearest deck overhead.
    pub fn nearest(&self, geo: &GeoFrame) -> Option<f32> {
        let inverse = geo.enu_to_scene(self.anchor).inverse();
        let car = inverse.transform_point3(glam::Vec3::ZERO).truncate();
        self.works.decks.iter().zip(&self.stands).filter(|(_, s)| s.presence > 0.)
            .flat_map(|(d, _)| &d.stations).map(|s| s.at.distance(car)).min_by(f32::total_cmp)
    }
}

/// Pose plane to metres about `anchor`.
fn basis(geo: &GeoFrame, pose: &PoseSample, anchor: (f64, f64)) -> Option<Affine2> {
    let model = geo.enu_to_scene(anchor);
    let plane = |e: f32, n: f32| {
        let p = model.transform_point3(glam::Vec3::new(e, n, 0.));
        let (e, n) = super::env_mesh::to_world(pose, p.x.into(), p.z.into());
        [e, n]
    };
    Affine2::from_points(plane(0., 0.), plane(1., 0.), plane(0., 1.)).inverse()
}

#[cfg(test)]
mod tests;
