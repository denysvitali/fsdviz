//! Paint of mapped roads (docs/scenery.md): centre, lane and edge
//! lines, give-way and stop lines, zebras. Everything is a stroke, so one
//! shader filters it all. Lines never cross another road's surface.
use super::network::{cell, exits, turn, Cells, Nodes, Ring, Way};
use crate::analysis::crossings::Zebra;
use crate::scenery::details::{Class, Crossing};
use crate::scenery::mvt::ground::{Areas, TrackBed};
use crate::scenery::region::{Colour, Paint};
use crate::render::layers::underpass::Decks;
use bytemuck::{Pod, Zeroable};
use glam::Vec2;

/// Per tile, 72 bytes each.
pub const MAX_STROKES: usize = 24 * 1024;
/// Straights are cut this often, so a tile's border cuts them too.
const PIECE: f32 = 12.;
const SAMPLE: f32 = 1.5;
/// Shorter lines between two junctions only add clutter.
const MIN_LINE: f32 = 7.;
const LINE: f32 = 0.075;

/// One straight piece, also the vertex layout of street_paint.wgsl.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Pod, Zeroable)]
pub struct Stroke {
    pub ends: [Vec2; 2],
    /// Unit offsets to the side at both ends, shared with the next piece.
    pub sides: [Vec2; 2],
    /// Metres along the whole line at both ends, half width, 1 for a point at the far end.
    pub along: [f32; 2],
    pub half: f32,
    /// Of a track, half the distance between its rails.
    pub taper: f32,
    /// Paint and period, 0 when solid. For a regional polygon, its two
    /// half widths instead.
    pub dash: [f32; 2],
    /// Where the line starts and stops.
    pub span: [f32; 2],
    pub ink: Ink,
    /// Length of a regional strip, otherwise 0.
    pub sweep: f32,
}

/// What a stroke is made of.
#[repr(transparent)]
#[derive(Clone, Copy, Debug, PartialEq, Pod, Zeroable)]
pub struct Ink(f32);

impl Ink {
    /// Coloured ground underneath a measured crossing, disjoint from its bars.
    pub const RED: Self = Self(-1.);
    pub const WHITE: Self = Self(0.);
    pub const YELLOW: Self = Self(1.);
    /// Rails on sleepers.
    pub const SLEEPERS: Self = Self(2.);
    /// Rails let into a street.
    pub const FLUSH: Self = Self(3.);
    /// Flush with a bridge deck. Ground-level rails are hidden below it.
    pub const BRIDGE: Self = Self(4.);

    pub fn below_deck(self) -> bool {
        self.is_rail() && self != Self::BRIDGE
    }

    pub fn is_rail(self) -> bool {
        self.0 >= Self::SLEEPERS.0
    }

    fn surveyed(colour: Colour) -> Self {
        match colour {
            Colour::White => Self::WHITE,
            Colour::Yellow => Self::YELLOW,
            Colour::Red => Self::RED,
        }
    }

    fn paint(yellow: bool) -> Self {
        if yellow { Self::YELLOW } else { Self::WHITE }
    }
}

impl Stroke {
    /// Most measured dashes have four corners. Quantization makes their
    /// caps slightly oblique. Keep all four corners in a single strip.
    fn quad([a, b, c, d]: [[f32; 2]; 4], ink: Ink) -> Option<Self> {
        let mut points = [a, b, c, d].map(Vec2::from);
        let [a, b, c, d] = points;
        if a.distance_squared(b) + c.distance_squared(d) < b.distance_squared(c) + d.distance_squared(a) {
            points.rotate_left(1);
        }
        let [a, b, c, d] = points;
        let ends = [(a + d) * 0.5, (b + c) * 0.5];
        let axis = ends[1] - ends[0];
        let long = axis.length();
        let dir = axis.try_normalize()?;
        let offsets = [(d - a) * 0.5, (c - b) * 0.5];
        let dash = offsets.map(Vec2::length);
        let sides = offsets.map(|v| v.normalize_or_zero() * dir.perp_dot(v).signum());
        // Split long strips as usual. Also leave concave and sharply
        // slanted shapes to the sweep, where the filter has more room.
        if long > PIECE || offsets[0].dot(offsets[1]) <= 0. || sides.iter().any(|&s| dir.perp_dot(s) < 0.97)
            || dir.dot(b - a) <= 0. || dir.dot(c - d) <= 0. { return None; }
        let sweep = axis.perp_dot(offsets[0] + offsets[1]).abs() / (dash[0] + dash[1]);
        Some(Self { ends, sides, along: [0., sweep], half: dash[0].max(dash[1]), taper: 0.,
            dash, span: [0., sweep], ink, sweep })
    }

    /// From one share of its length to another.
    pub fn part(&self, part: [f32; 2]) -> Self {
        let ends = part.map(|t| self.ends[0].lerp(self.ends[1], t));
        let sides = part.map(|t| self.sides[0].lerp(self.sides[1], t));
        let along = part.map(|t| self.along[0] + (self.along[1] - self.along[0]) * t);
        Self { ends, sides, along, ..*self }
    }
}

/// Slice each polygon parallel to its longest edge. Each pair of consecutive
/// stations bounds trapezoids, including the two arms of a concave marking.
/// This keeps the filter on the outline instead of fading triangle seams.
#[derive(Default)]
struct Sweep {
    stations: Vec<f32>,
    edges: Vec<[Vec2; 2]>,
    active: Vec<[Vec2; 2]>,
    heights: Vec<Vec2>,
}

impl Sweep {
    fn polygon(&mut self, paint: &Paint, out: &mut Vec<Stroke>) -> Option<()> {
        let points = &paint.points;
        if let Ok(quad) = points.as_slice().try_into() {
            if let Some(s) = Stroke::quad(quad, Ink::surveyed(paint.colour)) {
                if out.len() == MAX_STROKES { return None; }
                out.push(s);
                return Some(());
            }
        }
        let pairs = || points.iter().zip(points.iter().cycle().skip(1)).map(|(&a, &b)| (Vec2::from(a), Vec2::from(b)));
        let (origin, end) = pairs().max_by(|(a, b), (c, d)| a.distance_squared(*b).total_cmp(&c.distance_squared(*d)))?;
        let axis = (end - origin).try_normalize()?;
        let side = axis.perp();
        let local = |p: Vec2| Vec2::new((p - origin).dot(axis), (p - origin).dot(side));
        self.edges.clear();
        self.stations.clear();
        self.active.clear();
        for (a, b) in pairs() {
            let (a, b) = (local(a), local(b));
            self.stations.push(a.x);
            if a.x != b.x { self.edges.push(if a.x < b.x { [a, b] } else { [b, a] }); }
        }
        self.stations.sort_unstable_by(f32::total_cmp);
        self.stations.dedup();
        self.edges.sort_unstable_by(|a, b| a[0].x.total_cmp(&b[0].x));
        let mut next = self.edges.iter().peekable();
        let (start, stop) = (self.stations[0], *self.stations.last()?);
        for interval in self.stations.windows(2) {
            let (x, y) = (interval[0], interval[1]);
            self.active.retain(|[_, b]| b.x > x);
            while let Some(edge) = next.next_if(|e| e[0].x <= x) { self.active.push(*edge); }
            self.heights.clear();
            for &[a, b] in &self.active {
                let at = |s| a.y + (b.y - a.y) * ((s - a.x) / (b.x - a.x));
                self.heights.push(Vec2::new(at(x), at(y)));
            }
            self.heights.sort_unstable_by(|a, b| (a.x + a.y).total_cmp(&(b.x + b.y)));
            for pair in self.heights.chunks_exact(2) {
                let half = (pair[1] - pair[0]).abs() * 0.5;
                let mid = (pair[1] + pair[0]) * 0.5;
                let a = origin + axis * x + side * mid.x;
                let b = origin + axis * y + side * mid.y;
                // Keep slope, culling and underpass cuts local, like run().
                let pieces = (a.distance(b) / PIECE).ceil() as usize;
                if pieces > MAX_STROKES - out.len() { return None; }
                for i in 0..pieces {
                    let ts = [i, i + 1].map(|k| k as f32 / pieces as f32);
                    let sweep = (y - x) / pieces as f32;
                    let s = x + ts[0] * (y - x);
                    let dash = ts.map(|t| half.x + (half.y - half.x) * t);
                    let last = if y == stop && i + 1 == pieces { sweep } else { stop - s };
                    out.push(Stroke {
                        ends: ts.map(|t| a.lerp(b, t)), sides: [side; 2],
                        along: [0., sweep], half: dash[0].max(dash[1]), taper: 0.,
                        dash, span: [start - s, last], ink: Ink::surveyed(paint.colour), sweep,
                    });
                }
            }
        }
        Some(())
    }
}

/// Keep the normal map if a tile would overflow. A partial batch must never
/// mask the fallback lines on the rest of its streets.
pub(super) fn measured(paint: &[Paint]) -> Option<Vec<Stroke>> {
    let mut sweep = Sweep::default();
    let mut out = Vec::with_capacity(paint.len().min(MAX_STROKES));
    for p in paint { sweep.polygon(p, &mut out)?; }
    Some(out)
}

/// Local habits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Style {
    pub yellow_crossings: bool,
    pub yellow_lines: bool,
    /// Give-way triangles, else a dashed bar.
    pub teeth: bool,
    /// Driving on the left.
    pub left: bool,
}

pub(super) struct Input<'a> {
    pub ways: &'a [Way],
    /// The ways before smoothing: only these hold the shared vertices.
    pub raw: &'a [Way],
    pub nodes: &'a Nodes,
    pub rings: &'a [Ring],
    /// The way each end carries on into.
    pub next: &'a [[Option<usize>; 2]],
    pub crossings: &'a [Crossing],
    /// For its railway tracks.
    pub land: &'a Areas,
    /// Every road bridge the map knows. A way can lack the short ones.
    pub decks: &'a Decks,
    pub bounds: [Vec2; 2],
    pub style: Style,
}

/// Segments of all ways by cell.
pub(super) struct Index<'a> {
    ways: &'a [Way],
    cells: Cells<Vec<Piece>>,
}

struct Piece {
    way: u32,
    segment: u32,
    a: Vec2,
    ab: Vec2,
    long: f32,
    /// Where it counts along it: not past the ends of the way.
    span: [f32; 2],
}

const CELL: f32 = 24.;
/// Found this far past their kerb, metres: across a sidewalk.
pub(super) const BESIDE: f32 = 3.;

impl<'a> Index<'a> {
    pub fn new(ways: &'a [Way]) -> Self {
        let mut cells = Cells::<Vec<Piece>>::default();
        for (w, way) in ways.iter().enumerate().filter(|(_, w)| !w.structure) {
            for (i, s) in way.line.windows(2).enumerate() {
                // Long segments cover their box in steps, not all of it.
                let steps = (s[0].distance(s[1]) / CELL).ceil().clamp(1., 256.) as usize;
                for k in 0..steps {
                    let [a, b] = [k, k + 1].map(|k| s[0].lerp(s[1], k as f32 / steps as f32));
                    let reach = way.half + BESIDE;
                    let ([left, low], [right, high]) = (cell(a.min(b) - reach, CELL), cell(a.max(b) + reach, CELL));
                    for y in low..=high {
                        for x in left..=right {
                            let held = cells.entry([x, y]).or_default();
                            if held.last().is_none_or(|p| (p.way, p.segment) != (w as u32, i as u32)) {
                                let (a, ab) = (s[0], s[1] - s[0]);
                                let long = ab.length().max(1e-3);
                                let span = [if i == 0 { -0.5 } else { f32::NEG_INFINITY }, if i + 2 == way.line.len() { long + 0.5 } else { f32::INFINITY }];
                                held.push(Piece { way: w as u32, segment: i as u32, a, ab, long, span });
                            }
                        }
                    }
                }
            }
        }
        Index { ways, cells }
    }

    /// (way, segment, distance along it, distance to it), but not from
    /// past the end of a way.
    pub fn near(&self, p: Vec2) -> impl Iterator<Item = (usize, usize, f32, f32)> + '_ {
        self.cells.get(&cell(p, CELL)).into_iter().flatten().filter_map(move |&Piece { way, segment, a, ab, long, span }| {
            let s = (p - a).dot(ab) / long;
            if s < span[0] || s > span[1] { return None; }
            let s = s.clamp(0., long);
            Some((way as usize, segment as usize, s, p.distance(a + ab * (s / long))))
        })
    }

    fn covered(&self, p: Vec2, margin: f32, ignore: impl Fn(usize) -> bool) -> bool {
        self.near(p).any(|(w, _, _, d)| d < self.ways[w].half + margin && !ignore(w))
    }
}

/// A centreline measured from its start.
struct Track<'a> {
    line: &'a [Vec2],
    at: Vec<f32>,
}

impl<'a> Track<'a> {
    fn new(line: &'a [Vec2]) -> Self {
        let mut at = vec![0.];
        for w in line.windows(2) {
            at.push(at[at.len() - 1] + w[0].distance(w[1]));
        }
        Track { line, at }
    }

    fn length(&self) -> f32 {
        self.at[self.at.len() - 1]
    }

    /// Point, and the unit side to the left there.
    fn frame(&self, s: f32) -> (Vec2, Vec2) {
        let i = self.at.partition_point(|&a| a <= s + 1e-3).clamp(1, self.line.len() - 1) - 1;
        let (a, b) = (self.line[i], self.line[i + 1]);
        let t = ((s - self.at[i]) / (self.at[i + 1] - self.at[i]).max(1e-6)).clamp(0., 1.);
        let dir = (b - a).normalize_or(Vec2::X);
        let mut side = dir.perp();
        if t < 1e-3 && i > 0 {
            side = (side + (a - self.line[i - 1]).normalize_or(dir).perp()).normalize_or(side);
        }
        (a.lerp(b, t), side)
    }
}

/// What to draw along a way.
#[derive(Clone, Copy)]
struct Line {
    offset: f32,
    half: f32,
    taper: f32,
    dash: [f32; 2],
    ink: Ink,
    /// Alleys and drives don't interrupt it.
    major: bool,
}

struct Painter<'a> {
    input: &'a Input<'a>,
    index: Index<'a>,
    out: Vec<Stroke>,
    zebras: Vec<Zebra>,
    refuges: Vec<Refuge>,
}

/// Half of a traffic island at a crossing: a line that it lies around.
pub type Refuge = [Vec2; 2];
/// Half its width, and where the line runs from and to beside the crossing.
pub const REFUGE: f32 = 0.9;
const FROM: [f32; 2] = [2.6, 4.6];
/// Two lanes and an island need a road so wide to either side, metres.
const ROOM: f32 = 3.;
/// Lines stop this far from a crossing, and from one with an island. Metres.
const STOP: [f32; 2] = [3.4, 7.];

/// The paint of a tile, and where its zebras and refuges are.
pub(super) fn paint(input: &Input) -> (Vec<Stroke>, Vec<Zebra>, Vec<Refuge>) {
    let mut p = Painter { index: Index::new(input.ways), input, out: vec![], zebras: vec![], refuges: vec![] };
    // Few and telling first, in case the budget runs out.
    let gaps = p.crossings();
    p.yields();
    p.junctions();
    for (w, gaps) in gaps.iter().enumerate() {
        p.lines(w, gaps);
    }
    p.rails();
    (p.out, p.zebras, p.refuges)
}

/// Lines that suit a way: offsets are to the left of its direction.
fn layout(way: &Way, style: Style) -> Vec<Line> {
    let h = way.half;
    if way.ring.is_some() || way.structure {
        return vec![];
    }
    let fast = matches!(way.class, Class::Motorway | Class::Trunk);
    let dash = if fast { [6., 18.] } else { [3., 9.] };
    let solid = |offset| Line { offset, half: LINE, taper: 0., dash: [0.; 2], ink: Ink::WHITE, major: false };
    let mut out = vec![];
    if way.oneway || way.link {
        if !fast && (way.class < Class::Tertiary || h < 2.9) {
            return out;
        }
        // A hard shoulder on the outside.
        let [mut lo, mut hi] = if fast && !way.link { [1. - h, h - 2.8] } else { [0.35 - h, h - 0.35] };
        if !style.left {
            (lo, hi) = (-hi, -lo);
        }
        if way.class >= Class::Primary {
            out.extend([solid(lo), solid(hi)]);
        }
        let lanes = if way.link { 1 } else { ((hi - lo) / 3.4).round().clamp(1., 5.) as usize };
        out.extend((1..lanes).map(|k| Line { offset: lo + (hi - lo) * k as f32 / lanes as f32, half: LINE, taper: 0., dash, ink: Ink::WHITE, major: true }));
        return out;
    }
    if way.class < Class::Unclassified || h < 2.9 {
        return out;
    }
    out.push(Line { offset: 0., half: LINE, taper: 0., dash, ink: Ink::paint(style.yellow_lines), major: true });
    if way.class >= Class::Primary {
        out.extend([solid(0.35 - h), solid(h - 0.35)]);
    }
    out
}

impl Painter<'_> {
    fn push(&mut self, stroke: Stroke) {
        let mid = (stroke.ends[0] + stroke.ends[1]) * 0.5;
        let [lo, hi] = self.input.bounds;
        if self.out.len() < MAX_STROKES && mid.cmpge(lo).all() && mid.cmplt(hi).all() {
            self.out.push(stroke);
        }
    }

    /// One straight stroke of its own.
    fn bar(&mut self, a: Vec2, b: Vec2, half: f32, taper: bool, yellow: bool) {
        let side = (b - a).normalize_or(Vec2::X).perp();
        let long = a.distance(b);
        self.push(Stroke {
            ends: [a, b], sides: [side; 2], along: [0., long], half, taper: f32::from(taper),
            dash: [0.; 2], span: [0., long], ink: Ink::paint(yellow), sweep: 0.,
        });
    }

    fn lines(&mut self, w: usize, gaps: &[[f32; 2]]) {
        let ways = self.input.ways;
        let way = &ways[w];
        let layout = layout(way, self.input.style);
        if layout.is_empty() {
            return;
        }
        let track = Track::new(&way.line);
        let next = self.input.next[w];
        for line in layout {
            let steps = (track.length() / SAMPLE).ceil().max(1.) as usize;
            let mut from: Option<f32> = None;
            for k in 0..=steps + 1 {
                let s = track.length() * k as f32 / steps as f32;
                let open = k <= steps && {
                    let (p, side) = track.frame(s);
                    let p = p + side * line.offset;
                    let ignore = |v: usize| v == w || next.contains(&Some(v)) || (line.major && ways[v].class <= Class::Living && way.class > Class::Living);
                    !gaps.iter().any(|[g, stop]| (g - s).abs() < *stop) && !self.index.covered(p, 0.9, ignore)
                };
                match (open, from) {
                    (true, None) => from = Some(s),
                    (false, Some(start)) => {
                        let stop = (track.length() * (k - 1) as f32 / steps as f32).max(start);
                        if stop - start >= MIN_LINE { self.run(&track, line, start, stop); }
                        from = None;
                    }
                    _ => {}
                }
            }
        }
    }

    /// Railway tracks: a ribbon of sleepers and rails each, the rails
    /// alone where a street crosses or carries them, nothing under a road
    /// that bridges them.
    fn rails(&mut self) {
        /// Metres.
        const EDGE: f32 = 25.;
        let Input { land, decks, .. } = *self.input;
        for t in &land.tracks {
            let line: Vec<Vec2> = land.points[t.line.clone()].iter().map(|&p| p.into()).collect();
            let track = Track::new(&line);
            let steps = (track.length() / SAMPLE).ceil().max(1.) as usize;
            let at = |k: usize| track.length() * k as f32 / steps as f32;
            // By the middle of each step. No sleeper reaches into the street.
            let laid = |k: usize| {
                let [from, to] = [k, k + 1].map(|k| track.frame(at(k)).0);
                if t.bed == TrackBed::Bridge { return Some(Ink::BRIDGE); }
                if t.bed == TrackBed::Street { return Some(Ink::FLUSH); }
                if !self.index.covered((from + to) * 0.5, 0.7, |_| false) { return Some(Ink::SLEEPERS); }
                (!decks.cover([from, to])).then_some(Ink::FLUSH)
            };
            let steps: Vec<_> = (0..steps).map(laid).collect();
            let runs: Vec<_> = steps.chunk_by(|a, b| a == b).collect();
            let mut k = 0;
            for (i, run) in runs.iter().enumerate() {
                let (start, stop) = (at(k), at(k + run.len()));
                k += run.len();
                let Some(ink) = run[0] else { continue };
                // The bridge and the lanes on it never match exactly.
                let edge = [i.wrapping_sub(1), i + 1].iter().any(|&i| runs.get(i).is_some_and(|run| run[0].is_none()));
                if ink == Ink::FLUSH && edge && stop - start < EDGE { continue; }
                let half = 0.5 * t.gauge + if ink == Ink::SLEEPERS { 0.58 } else { 0.12 };
                self.run(&track, Line { offset: 0., half, taper: 0.5 * t.gauge + 0.035, dash: [0.; 2], ink, major: false }, start, stop);
            }
        }
    }

    /// One uninterrupted line. Dashes start and end with paint.
    fn run(&mut self, track: &Track, line: Line, start: f32, stop: f32) {
        let long = stop - start;
        let [on, period] = line.dash;
        let count = if on > 0. { ((long - on) / period).round().max(1.) } else { 1. };
        let dash = if on > 0. { [on, (long - on) / count] } else { [0.; 2] };
        let mut s = start;
        let mut a = track.frame(s);
        while s < stop - 1e-3 {
            let bend = track.at[track.at.partition_point(|&v| v <= s + 1e-2).min(track.at.len() - 1)];
            let e = if bend > s + 1e-2 { bend.min(s + PIECE).min(stop) } else { (s + PIECE).min(stop) };
            let b = track.frame(e);
            self.push(Stroke {
                ends: [a, b].map(|(p, side)| p + side * line.offset),
                sides: [a.1, b.1],
                along: [s - start, e - start],
                half: line.half,
                taper: line.taper,
                dash,
                span: [0., long],
                ink: line.ink,
                sweep: 0.,
            });
            (s, a) = (e, b);
        }
    }

    /// Zebras and the stop lines of signals. Returns where along each way
    /// lines make room.
    fn crossings(&mut self) -> Vec<Vec<[f32; 2]>> {
        let mut gaps = vec![vec![]; self.input.ways.len()];
        for c in self.input.crossings.iter().filter(|c| c.zebra || c.signals || c.island) {
            let at = Vec2::from(c.at);
            let Some((w, i, along, _)) = self.index.near(at).filter(|n| n.3 < 2.5).min_by(|a, b| a.3.total_cmp(&b.3)) else { continue };
            let way = &self.input.ways[w];
            let track = Track::new(&way.line);
            let s = track.at[i] + along;
            if way.ring.is_some() || gaps[w].iter().any(|g: &[f32; 2]| (g[0] - s).abs() < 4.) {
                continue;
            }
            let (p, side) = track.frame(s);
            let dir = -side.perp();
            let island = c.island && !way.oneway && !way.link && !way.structure && way.half >= ROOM;
            if island { self.refuges.extend([dir, -dir].map(|d| FROM.map(|at| p + d * at))); }
            if !(island || c.zebra || c.signals) { continue; }
            gaps[w].push([s, STOP[usize::from(island)]]);
            if c.zebra {
                self.zebras.push(Zebra { at: p.as_dvec2().into(), along: dir.as_dvec2().into(), half: way.half.into() });
                let bars = ((2. * way.half - 0.5) / 1.) as i32;
                for k in 0..bars {
                    let q = p + side * (k as f32 - (bars - 1) as f32 * 0.5);
                    self.bar(q - dir * 1.5, q + dir * 1.5, 0.25, false, c.yellow);
                }
            }
            if c.signals {
                for travel in [dir, -dir] {
                    if way.oneway && travel == -dir { continue; }
                    let (centre, half) = self.lane(way, travel);
                    let q = p - travel * 2.8 + centre;
                    let across = travel.perp() * half;
                    if s > 5. && s < track.length() - 5. {
                        self.bar(q - across, q + across, 0.2, false, false);
                    }
                }
            }
        }
        gaps
    }

    /// Offset and half width of the lanes heading along `travel`.
    fn lane(&self, way: &Way, travel: Vec2) -> (Vec2, f32) {
        if way.oneway {
            return (Vec2::ZERO, way.half - 0.3);
        }
        let side = if self.input.style.left { travel.perp() } else { -travel.perp() };
        (side * way.half * 0.5, way.half * 0.5 - 0.2)
    }

    /// A line that gives way, `at` its middle and `across` it. Triangles
    /// point at whoever waits, coming along `travel`.
    fn give_way(&mut self, at: impl Fn(f32) -> (Vec2, Vec2), half: f32) {
        let teeth = self.input.style.teeth;
        let pitch = if teeth { 0.75 } else { 0.8 };
        let count = (2. * half / pitch) as i32;
        for k in 0..count {
            let (p, travel) = at((k as f32 - (count - 1) as f32 * 0.5) * pitch);
            if teeth {
                self.bar(p, p - travel * 0.7, 0.27, true, false);
            } else {
                let across = travel.perp() * 0.26;
                self.bar(p - across, p + across, 0.15, false, false);
            }
        }
    }

    /// Give-way lines around the outside of each roundabout.
    fn yields(&mut self) {
        let ways = self.input.ways;
        for (way, e) in ways.iter().flat_map(|w| [(w, 0), (w, 1)]) {
            let Some(ring) = way.rings[e].map(|k| self.input.rings[k]) else { continue };
            if way.structure || way.class < Class::Living || (way.oneway && e == 0) {
                continue;
            }
            // Out along the way until the circle's edge is behind.
            let radius = ring.radius + ring.half + 0.35;
            let mut line = way.line.clone();
            if e == 1 { line.reverse(); }
            let track = Track::new(&line);
            let Some(s) = (0..60).map(|k| k as f32 * 0.25).find(|&s| track.frame(s).0.distance(ring.centre) >= radius) else { continue };
            if s >= track.length() { continue; }
            let (p, side) = track.frame(s);
            // Towards the circle; its sense tells the side of the road.
            let travel = side.perp();
            let (mut middle, half) = self.lane(way, travel);
            if ring.left == self.input.style.left { middle = -middle; }
            let angle = (p + middle - ring.centre).to_angle();
            self.give_way(|offset| {
                let out = Vec2::from_angle(angle + offset / radius);
                (ring.centre + out * radius, -out)
            }, half);
        }
    }

    /// Give-way lines where a street ends at or crosses a larger road.
    fn junctions(&mut self) {
        let (ways, raw) = (self.input.ways, self.input.raw);
        for (w, e) in (0..ways.len()).flat_map(|w| [(w, 0), (w, 1)]) {
            let way = &ways[w];
            if way.structure || way.link || way.ring.is_some() || way.rings[e].is_some() || way.class < Class::Living || (way.oneway && e == 0) {
                continue;
            }
            let end = if e == 0 { 0 } else { raw[w].line.len() - 1 };
            let node = raw[w].line[end];
            let arms = self.input.nodes.arms_at(node);
            let Some(major) = arms.iter().map(|a| a.0).filter(|&v| v != w && !ways[v].structure).max_by_key(|&v| ways[v].class) else { continue };
            let top = ways[major].class;
            // Only through traffic on a clearly larger road has priority.
            let through: usize = arms.iter().filter(|a| ways[a.0].class == top).map(|&(v, i)| exits(&raw[v].line, i).count()).sum();
            if top < Class::Tertiary || top <= way.class || through < 2 || self.input.crossings.iter().any(|c| c.signals && Vec2::from(c.at).distance(node) < 25.) {
                continue;
            }
            let mut line = way.line.clone();
            if e == 1 { line.reverse(); }
            let track = Track::new(&line);
            let out = (track.frame(3f32.min(track.length())).0 - line[0]).normalize_or_zero();
            let along = arms.iter().filter(|a| a.0 == major).find_map(|&(v, i)| exits(&raw[v].line, i).next()).unwrap_or(Vec2::X);
            let slant = out.perp_dot(along).abs();
            let s = (ways[major].half + 0.5) / slant.max(0.1);
            if slant < 0.6 || s + 4. > track.length() {
                continue;
            }
            let (p, side) = track.frame(s);
            let travel = side.perp();
            let (middle, half) = self.lane(way, travel);
            // Parallel to the road ahead, not square to its own.
            let lean = turn(travel.perp().to_angle(), along.to_angle());
            let across = if lean.abs() < std::f32::consts::FRAC_PI_2 { along } else { -along };
            let facing = -across.perp();
            if self.index.covered(p + middle, 0., |v| v == w) {
                continue;
            }
            self.give_way(|offset| (p + middle + across * offset, facing), half);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::network::tests::{build, road, roundabout};
    use super::*;

    fn mid(s: &Stroke) -> Vec2 {
        (s.ends[0] + s.ends[1]) * 0.5
    }

    #[test]
    fn coloured_crossing_uses_paint_coverage_and_never_draws_as_a_rail() {
        let red = Paint { points: vec![[0., 0.], [4., 0.], [4., 0.5], [0., 0.5]], colour: Colour::Red };
        let strokes = measured(&[red]).unwrap();
        assert!(!strokes.is_empty());
        assert!(strokes.iter().all(|s| s.ink == Ink::RED && !s.ink.is_rail() && s.sweep > 0.));
    }

    #[test]
    fn regional_paint_keeps_the_outline_in_both_windings() {
        // Rotated fork with a long unpainted slot between two narrow arms.
        let rotate = |[x, y]: [f32; 2]| [100. + 0.6 * x - 0.8 * y, -31. + 0.8 * x + 0.6 * y];
        let mut points = [[0., 0.], [20., 0.], [20., 1.], [4., 1.], [4., 3.], [20., 3.], [20., 4.], [0., 4.]].map(rotate);
        for _ in 0..2 {
            let strokes = measured(&[Paint { points: points.to_vec(), colour: Colour::Yellow }]).unwrap();
            let area: f32 = strokes.iter().map(|s| s.sweep * (s.dash[0] + s.dash[1])).sum();
            assert!((area - 48.).abs() < 0.001);
            assert!(strokes.iter().all(|s| s.ink == Ink::YELLOW && s.sweep > 0. && s.ends[0].distance(s.ends[1]) < PIECE + 0.01));
            let painted = |p| strokes.iter().any(|s| {
                let p = Vec2::from(rotate(p));
                let t = (p - s.ends[0]).dot(-s.sides[0].perp()) / s.sweep;
                let offset = (p - s.ends[0].lerp(s.ends[1], t)).dot(s.sides[0]);
                (0. ..1.).contains(&t) && offset.abs() < s.dash[0] + t * (s.dash[1] - s.dash[0])
            });
            assert!(painted([2., 2.]) && painted([9., 0.5]) && painted([9., 3.5]) && !painted([9., 2.]));
            points.reverse();
        }
        let triangle = Paint { points: vec![[0., 0.], [5., 0.], [2., 1.]], colour: Colour::White };
        let teeth = measured(&[triangle]).unwrap();
        assert_eq!(teeth.len(), 2);
        assert_eq!([teeth[0].dash, teeth[1].dash], [[0., 0.5], [0.5, 0.]]);
        assert_eq!([teeth[0].span, teeth[1].span], [[0., 5.], [-2., 3.]]);
    }

    fn inside(p: Vec2, way: &Way) -> bool {
        let d = way.line.windows(2).map(|w| {
            let ab = w[1] - w[0];
            p.distance(w[0] + ab * ((p - w[0]).dot(ab) / ab.length_squared()).clamp(0., 1.))
        }).fold(f32::MAX, f32::min);
        d < way.half
    }

    #[test]
    fn lines_break_at_junctions_and_dashes_end_with_paint() {
        let roads = [
            road(Class::Primary, false, &[[-150., 0.], [0., 0.], [150., 0.]]),
            road(Class::Tertiary, false, &[[0., 0.], [0., 90.]]),
            road(Class::Service, false, &[[70., 0.], [70., 50.]]),
        ];
        // The service road shares no vertex, but its surface still counts.
        let n = build(&roads, &[]);
        let lines: Vec<_> = n.strokes.iter().filter(|s| s.span[1] > 5.).collect();
        for s in &lines {
            for k in 0..=8 {
                let p = s.ends[0].lerp(s.ends[1], k as f32 / 8.);
                assert!(!(p.x.abs() < 3.5 && p.y > -1. && p.y < 4.3), "{p}");
            }
            if s.dash[1] > 0. {
                let last = s.span[1] % s.dash[1];
                assert!((last - s.dash[0]).abs() < 0.05, "{last}");
            }
        }
        let crosses = |y: f32| lines.iter().any(|s| (s.ends[0].y - y).abs() < 0.01 && s.ends[0].x.min(s.ends[1].x) < 70. && s.ends[0].x.max(s.ends[1].x) > 70.);
        assert!(crosses(0.) && crosses(0.35 - 4.5) && !crosses(4.5 - 0.35));
        // The edge across from the side street runs straight past it.
        assert!(lines.iter().any(|s| s.ends[0].y < -4. && s.ends[0].x.min(s.ends[1].x) < 1. && s.ends[0].x.max(s.ends[1].x) > 1.));
    }

    #[test]
    fn rails_lie_on_sleepers_but_for_streets_and_trams() {
        let mut land = Areas::default();
        land.track(vec![[-50., 0.], [50., 0.]], 1.435, TrackBed::Ballast, 1.);
        land.track(vec![[-50., 30.], [50., 30.]], 1.435, TrackBed::Street, 1.);
        land.track(vec![[-50., -26.], [50., -26.]], 1., TrackBed::Bridge, 1.);
        // A bridge a little off the lanes it belongs to.
        land.track(vec![[-50., -30.], [50., -30.]], 1.435, TrackBed::Ballast, 1.);
        let decks = Decks::new(std::iter::once(([Vec2::new(2.5, -38.), Vec2::new(2.5, -22.)], 3.)));
        let street = road(Class::Residential, false, &[[0., -60.], [0., 60.]]);
        let style = Style { yellow_crossings: false, yellow_lines: false, teeth: false, left: false };
        let n = super::super::network::Network::build(std::iter::once(street), &[], &land, &decks, [Vec2::splat(-40.), Vec2::splat(40.)], style);
        let run = |ink: Ink, y: f32| {
            let mut x: Vec<_> = n.strokes.iter().filter(|s| s.ink == ink && s.ends[0].y == y).map(|s| [s.ends[0].x, s.ends[1].x]).collect();
            x.sort_by(|a, b| a[0].total_cmp(&b[0]));
            x
        };
        let (rail, crossing) = (run(Ink::SLEEPERS, 0.), run(Ink::FLUSH, 0.));
        let (from, to) = (crossing[0][0], crossing[crossing.len() - 1][1]);
        assert!((-5. ..-3.).contains(&from) && (3. ..5.).contains(&to), "{from} {to}");
        // Nothing doubled or missing, up to the border of the tile.
        let all: Vec<_> = rail.iter().take_while(|s| s[0] < 0.).chain(&crossing).chain(rail.iter().skip_while(|s| s[0] < 0.)).collect();
        assert!(all.windows(2).all(|w| w[0][1] == w[1][0]) && all[0][0] < -33. && all[all.len() - 1][1] > 33.);
        assert!(run(Ink::SLEEPERS, 30.).is_empty() && run(Ink::FLUSH, 30.).len() > 5);
        assert!(Ink::SLEEPERS.below_deck() && Ink::FLUSH.below_deck() && !Ink::BRIDGE.below_deck());
        assert_eq!(run(Ink::BRIDGE, -26.), run(Ink::FLUSH, 30.));
        assert!(run(Ink::SLEEPERS, -30.).len() >= rail.len() - 1 && run(Ink::FLUSH, -30.).is_empty());
    }

    #[test]
    fn triangles_wait_outside_the_circle_on_the_entry_side() {
        let n = build(&roundabout(), &[]);
        let ring = n.rings[0];
        let teeth: Vec<_> = n.strokes.iter().filter(|s| s.taper > 0.).collect();
        assert!((4..=14).contains(&teeth.len()), "{}", teeth.len());
        for t in &teeth {
            let [a, b] = t.ends.map(|p| p.distance(ring.centre));
            assert!(a > ring.radius + ring.half && b > a + 0.6);
        }
        // From the east, right-hand traffic arrives on the north side.
        let east: Vec<_> = teeth.iter().filter(|t| t.ends[0].x > 10.).collect();
        assert!(!east.is_empty() && east.iter().all(|t| t.ends[0].y > 0.));
        // The south-west road only leaves.
        assert!(!teeth.iter().any(|t| t.ends[0].y < -8.));
        let circle = n.ways.iter().find(|w| w.ring.is_some()).unwrap();
        assert!(n.strokes.iter().all(|s| !inside(mid(s), circle)));
    }

    #[test]
    fn a_street_gives_way_to_a_main_road_only() {
        let main = road(Class::Secondary, false, &[[-90., 0.], [0., 0.], [90., 0.]]);
        let side = road(Class::Residential, false, &[[0., 0.], [0., -60.]]);
        let n = build(&[main, side.clone()], &[]);
        let teeth: Vec<_> = n.strokes.iter().filter(|s| s.taper > 0.).collect();
        // Heading north on the right: east of the centre, below the kerb.
        assert!(teeth.len() >= 2);
        assert!(teeth.iter().all(|t| t.ends[0].x > 0. && t.ends[0].x < 3.1 && t.ends[0].y < -4.5 && t.ends[1].y < t.ends[0].y));
        let equal = road(Class::Residential, false, &[[-90., 0.], [0., 0.], [90., 0.]]);
        assert!(build(&[equal, side], &[]).strokes.is_empty());
    }

    #[test]
    fn zebras_span_the_road_and_push_lines_aside() {
        let roads = [road(Class::Tertiary, false, &[[-80., 0.], [80., 0.]])];
        let crossing = Crossing { at: [20.2, 0.3], zebra: true, yellow: true, signals: true, island: false };
        let n = build(&roads, &[crossing, Crossing { at: [21., 0.], ..crossing }, Crossing { at: [0., 30.], ..crossing }]);
        let bars: Vec<_> = n.strokes.iter().filter(|s| s.ink == Ink::YELLOW).collect();
        assert_eq!(bars.len(), 6);
        assert!(matches!(n.zebras[..], [Zebra { at: [x, y], along: [e, _], half }] if (x - 20.2).abs() < 0.1 && y.abs() < 0.1 && e.abs() > 0.99 && (half - 3.6).abs() < 0.01), "{:?}", n.zebras);
        assert!(bars.iter().all(|b| (mid(b).x - 20.2).abs() < 0.1 && mid(b).y.abs() < 3. && (b.span[1] - 3.).abs() < 0.01));
        let stops: Vec<_> = n.strokes.iter().filter(|s| s.half == 0.2).collect();
        assert_eq!(stops.len(), 2);
        // Eastbound traffic waits west of the crossing, on the south side.
        assert!(stops.iter().any(|s| mid(s).x < 18. && mid(s).y < 0.) && stops.iter().any(|s| mid(s).x > 22. && mid(s).y > 0.));
        let dashes = n.strokes.iter().filter(|s| s.dash[1] > 0.);
        assert!(dashes.flat_map(|s| s.ends).all(|p| (p.x - 20.2).abs() > 2.5));
        // A refuge on either side of it, in the middle of the road, and the
        // line in the middle stops before that.
        assert!(n.refuges.is_empty());
        let n = build(&roads, &[Crossing { island: true, ..crossing }]);
        assert_eq!(n.refuges.len(), 2);
        assert!(n.refuges.iter().flatten().all(|p| p.y.abs() < 0.1 && (2.5..4.7).contains(&(p.x - 20.2).abs())));
        assert!(n.strokes.iter().filter(|s| s.dash[1] > 0.).flat_map(|s| s.ends).all(|p| (p.x - 20.2).abs() > 4.6 + REFUGE));
    }
}
