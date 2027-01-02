//! What stands along the road, as instanced boxes. The car's view and
//! Replay's map share the remembered walls (`analysis::barriers::memory`).
//! The plain replay shows inferred guardrails: `barrier_parts` lays out
//! posts, the folded W-section, bolts and reflectors.
#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
pub mod onward;
#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
mod transitions;
#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
pub(crate) mod verge;
#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
mod worker;

use crate::analysis::barriers::{BoxPart, EdgePoint};
use crate::analysis::barriers::outline::{Face, Lip, CEILING, FACE, RAIL};
use crate::analysis::pose::{PoseSample, Relative};
use glam::{EulerRot, Mat4, Vec2, Vec3};

/// The scene transform of an edges packet seen from the playhead pose
/// (scene.ts: position (dx, 0, dz), rotation atan2(s, c)).
pub fn packet_frame(r: &Relative) -> Mat4 {
    Mat4::from_translation(Vec3::new(r.dx as f32, 0.0, r.dz as f32)) * Mat4::from_rotation_y(r.s.atan2(r.c) as f32)
}

/// One part's unit-box transform (Euler YXZ like three.js).
pub fn part_matrix(p: &BoxPart) -> Mat4 {
    let rotation = glam::Quat::from_euler(EulerRot::YXZ, p.yaw as f32, p.pitch as f32, p.roll as f32);
    let scale = Vec3::new(p.scale[0] as f32, p.scale[1] as f32, p.scale[2] as f32);
    let position = Vec3::new(p.position[0] as f32, p.position[1] as f32, p.position[2] as f32);
    Mat4::from_scale_rotation_translation(scale, rotation, position)
}

/// The current edges packet and its place around the car.
#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
fn packet<P: crate::analysis::route::Pose>(
    stream: &crate::log::model::Lists<crate::log::ObsPoint>, poses: &[P], now: f64, pose: Option<&crate::analysis::pose::PoseSample>,
) -> Option<(usize, Mat4)> {
    use crate::analysis::pose::{crosses_pose_gap, pose_at, relative};
    use crate::analysis::route::route_index;
    let i = stream.index_at(now)?;
    let stamp = stream.time(i);
    let age = now - stamp;
    let from = route_index(poses, stamp);
    if age >= 1.5 || from.is_none() && age >= 0.1 || from.is_some() && crosses_pose_gap(poses, from, route_index(poses, now)) { return None; }
    Some((i, packet_frame(&relative(pose_at(poses, stamp).as_ref(), pose))))
}

/// A stretch of a bridge above our road, or of the one it lies on: its
/// corners in turn, and how high its underside is.
pub struct Soffit {
    pub corners: Vec<[f64; 2]>,
    pub height: f32,
}

impl Soffit {
    fn covers(&self, p: [f64; 2]) -> bool {
        let side = |i: usize| {
            let (a, b) = (self.corners[i], self.corners[(i + 1) % self.corners.len()]);
            (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) > 0.
        };
        (1..self.corners.len()).all(|i| side(i) == side(0))
    }
}

/// A tunnel we drive through: its middle and half the room between its panels.
#[derive(Clone, Default)]
pub struct Tube {
    pub line: Vec<[f64; 2]>,
    pub half: f64,
}

impl Tube {
    /// Whether `p` lies inside or within `reach` of the panels.
    fn holds(&self, p: [f64; 2], reach: f64) -> bool {
        let most = self.half + reach;
        self.line.windows(2).any(|w| {
            let (ab, ap) = ([w[1][0] - w[0][0], w[1][1] - w[0][1]], [p[0] - w[0][0], p[1] - w[0][1]]);
            let square = (ab[0] * ab[0] + ab[1] * ab[1]).max(1e-9);
            let t = (ap[0] * ab[0] + ap[1] * ab[1]) / square;
            // A little over the ends, for the joints of a bend.
            let over = 1. / square.sqrt();
            (-over..=1. + over).contains(&t) && (ap[0] - ab[0] * t).hypot(ap[1] - ab[1] * t) < most
        })
    }
}

/// The buildings and bridges near the car, east and north in the pose plane.
#[derive(Default)]
pub struct Built {
    outlines: Vec<Vec<[f64; 2]>>,
    soffits: Vec<Soffit>,
    tubes: Vec<Tube>,
    /// Bumps when one arrives, leaves or moves.
    pub(super) version: u32,
    /// Where measured walls carry a bridge, for its columns.
    pub carrying: Vec<[f64; 2]>,
    /// The walls of the cutting that a road passes below a bridge in: places
    /// along them and metres from the bridge.
    cutting: Vec<([f64; 2], f64)>,
}

/// A house's face lies within this of its mapped front and along it, metres,
/// or right at its foot.
const FRONT: f64 = 1.6;
const FOOT: f64 = 0.7;
/// And is this tall ([`Lip::tall`]). The map can be metres off and put a
/// house on the wall before it, but what was measured stays. In photos of 18
/// faces that near a house no wall or fence passed 0.67, nor did 7 of 10
/// fronts: some get a wall.
const FRONT_TALL: f32 = 0.7;
/// What stands well back from the road is a mapped house if one is this near.
const YARD: f64 = 3.;
/// An abutment is this high. A guard rail under a bridge stays one.
const TALL: f32 = 1.3;
/// From a clearance of 4.5 m a street is back up after this far, metres: at
/// 3 %, flat for a cutting.
const CUTTING: f64 = 150.;
/// The walls of one go on in line after a gap this long and this far aside:
/// a recess, or where returns are few. No street gets through.
const RECESS: [f64; 2] = [10., 1.2];
/// The car gets 16 m on between two scans at 50 km/h, and some more stay in
/// view ahead of it, metres.
const ONWARD: f32 = 24.;
/// No bridge above a road is lower, and no other wall as high.
pub const SPANS: f32 = 3.;

impl Built {
    pub fn set(&mut self, outlines: Vec<Vec<[f64; 2]>>, soffits: Vec<Soffit>) {
        let same = |a: &[[f64; 2]], b: &[[f64; 2]]| a.len() == b.len() && a.iter().zip(b).all(|(p, q)| (p[0] - q[0]).hypot(p[1] - q[1]) < 0.3);
        if self.outlines.len() == outlines.len() && self.outlines.iter().zip(&outlines).all(|(a, b)| same(a, b))
            && self.soffits.len() == soffits.len() && self.soffits.iter().zip(&soffits).all(|(a, b)| same(&a.corners, &b.corners) && (a.height - b.height).abs() < 0.1) { return; }
        (self.outlines, self.soffits) = (outlines, soffits);
        self.version += 1;
    }

    pub fn enclose(&mut self, tubes: Vec<Tube>) {
        let same = |a: &Tube, b: &Tube| a.half == b.half && a.line.len() == b.line.len() && a.line.iter().zip(&b.line).all(|(p, q)| (p[0] - q[0]).hypot(p[1] - q[1]) < 0.3);
        if self.tubes.len() == tubes.len() && self.tubes.iter().zip(&tubes).all(|(a, b)| same(a, b)) { return; }
        self.tubes = tubes;
        self.version += 1;
    }

    /// Whether `p` is inside a tunnel of ours or within `reach` of it. It has
    /// panels of its own, and what the map has there is on top of it.
    pub fn enclosed(&self, p: [f64; 2], reach: f64) -> bool {
        self.tubes.iter().any(|t| t.holds(p, reach))
    }

    /// The underside of the bridge above `p`.
    fn under(&self, p: [f64; 2]) -> Option<f32> {
        self.soffits.iter().filter(|s| s.height > 0. && s.covers(p)).map(|s| s.height).min_by(f32::total_cmp)
    }

    /// Whether `p` lies on our own bridge or at its edge.
    fn carried(&self, p: [f64; 2]) -> bool {
        self.soffits.iter().any(|s| s.height < 0. && s.covers(p))
    }

    /// What stands tall under a bridge carries it: a wall right up to it.
    /// Where a wall goes on beyond, it holds the land.
    fn carry(&self, line: &mut [Lip], origin: &PoseSample) {
        let up: Vec<_> = (0..line.len()).map(|i| (line[i].height > TALL).then(|| self.under(heading(line, i, origin).0)).flatten()).collect();
        let mut from = 0;
        for run in up.chunk_by(|a, b| a.is_some() == b.is_some()) {
            let stretch = &mut line[from..from + run.len()];
            from += run.len();
            if (run.len() as f32) * 0.5 < FACE { continue; }
            for (p, up) in stretch.iter_mut().zip(run) {
                if let Some(up) = *up { (p.face, p.height) = (Face::Solid, up); }
            }
        }
        for wall in line.chunk_by_mut(|a, b| (a.height > 0.25) == (b.height > 0.25)).filter(|w| w.iter().any(carries)) {
            wall.iter_mut().filter(|p| p.face == Face::Wall || p.face == Face::Planting && p.height > RAIL).for_each(|p| p.face = Face::Solid);
        }
    }

    /// What stands tall behind a pavement is mostly planted ([`Face`]), but
    /// not if it goes on from an abutment: the road dips there, and a wall
    /// holds the land. So do those after it, as far as the road may climb.
    /// Returns whether `line` has any.
    fn retain(&self, line: &mut [Lip], origin: &PoseSample) -> bool {
        let places: Vec<_> = (0..line.len()).map(|i| heading(line, i, origin)).collect();
        let (mut from, mut any) = (0, false);
        for run in line.chunk_by_mut(|a, b| (a.height > RAIL) == (b.height > RAIL)) {
            let at = &places[from..from + run.len()];
            from += run.len();
            if run[0].height <= RAIL { continue; }
            any |= run.iter().any(carries);
            if !run.iter().any(|p| p.face == Face::Planting) { continue; }
            let goes_on = at.iter().any(|(p, along)| self.cutting.iter().any(|(q, far)| {
                let (by, long) = ([q[0] - p[0], q[1] - p[1]], along[0].hypot(along[1]).max(1e-6));
                *far < CUTTING && (by[0] * along[0] + by[1] * along[1]).abs() < RECESS[0] * long && (by[0] * along[1] - by[1] * along[0]).abs() < RECESS[1] * long
            }));
            if goes_on { run.iter_mut().filter(|p| p.face == Face::Planting).for_each(|p| p.face = Face::Solid); }
            any |= goes_on;
        }
        any
    }

    /// What `retain` found in `line`, on ahead to where the next scan will
    /// know: high returns only come from beside the car, which would have
    /// passed each piece of the wall before it shows. Up to a `road`.
    fn onward(line: &[Lip], axle: Vec2, facing: Vec2, road: impl Fn(Vec2) -> bool) -> Option<Vec<Lip>> {
        let ahead = |p: &Lip| (p.at - axle).dot(facing);
        let run = line.chunk_by(|a, b| (a.face == Face::Solid && a.height > RAIL) == (b.face == Face::Solid && b.height > RAIL))
            .filter(|r| r[0].face == Face::Solid && r[0].height > RAIL && r.len() > 1)
            .max_by(|a, b| ahead(&a[a.len() / 2]).total_cmp(&ahead(&b[b.len() / 2])))?;
        let (first, last) = (run[0], run[run.len() - 1]);
        let back = ahead(&first) > ahead(&last);
        let (end, other) = if back { (first, last) } else { (last, first) };
        let near = run.iter().filter(|p| p.at.distance(end.at) < FACE).max_by(|a, b| a.at.distance(end.at).total_cmp(&b.at.distance(end.at))).unwrap_or(&other);
        let along = (end.at - near.at).normalize_or_zero();
        // Parallel to the road, not long past, and no end of a bridge.
        if carries(&end) || along.dot(facing) < 0.8 || ahead(&end) < -ONWARD { return None; }
        // Not measured, so nothing may go on from it.
        let mut rest: Vec<_> = (0..=(ONWARD * 2.) as usize).map(|i| Lip { at: end.at + along * (0.5 * i as f32), height: end.height.min(CEILING), tall: 0., ..end }).take_while(|p| !road(p.at)).collect();
        if back { rest.reverse(); }
        (rest.len() > 1).then_some(rest)
    }

    pub fn forget(&mut self) {
        self.carrying.clear();
        self.cutting.clear();
    }

    /// Takes note of the walls shown, for [`Self::retain`] to go on from and
    /// for the columns of the bridge.
    fn learn<'a>(&mut self, lines: impl Iterator<Item = &'a Vec<Lip>>, origin: &PoseSample) {
        /// Metres between places, and how far from the car they still count.
        const PACE: usize = 4;
        const KEPT: f64 = 60.;
        let far = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
        self.carrying.clear();
        let (before, mut cutting) = (&self.cutting, vec![]);
        for line in lines {
            let at = |i: usize| heading(line, i, origin).0;
            if line.iter().all(|p| p.tall == 0.) { continue; }
            let mut from = 0;
            for run in line.chunk_by(|a, b| (a.face == Face::Solid && a.height > RAIL) == (b.face == Face::Solid && b.height > RAIL)) {
                let all = from..from + run.len();
                from = all.end;
                if run[0].face != Face::Solid || run[0].height <= RAIL { continue; }
                let bridge: Vec<_> = all.clone().filter(|&i| carries(&line[i])).map(at).collect();
                let places: Vec<_> = all.step_by(PACE).map(at).collect();
                // Known where it starts, known to its end, however long.
                let known: Vec<_> = bridge.iter().map(|q| (*q, 0.)).chain(places.iter().flat_map(|&p| {
                    before.iter().filter(move |(q, _)| far(p, *q) < RECESS[0]).map(move |(q, d)| (p, d + far(p, *q)))
                })).collect();
                cutting.extend(places.iter().filter_map(|p| Some((*p, known.iter().map(|(q, d)| d + far(*p, *q)).min_by(f64::total_cmp)?))));
                self.carrying.extend(bridge);
            }
        }
        // A wall is found anew with every scan, and may be lost for one.
        let here = [origin.east, origin.north];
        self.cutting.retain(|(p, _)| far(*p, here) < KEPT && !cutting.iter().any(|(q, _)| far(*p, *q) < 1.));
        self.cutting.extend(cutting);
    }

    /// The rest of the walls `lines` have under bridges. An abutment is as
    /// long as its bridge is wide, but high returns only come from beside the
    /// car. So it goes straight on either way, up to a `road` or the next.
    fn span(&self, lines: &[Vec<Lip>], origin: &PoseSample, road: impl Fn(Vec2) -> bool) -> Vec<Vec<Lip>> {
        // From one carriageway's bridge to the other's.
        const APART: usize = 8;
        const REACH: usize = 50;
        const STEP: f32 = 0.5;
        const SAME: f32 = 1.2;
        let walls: Vec<_> = lines.iter().flatten().filter(|p| carries(p)).copied().collect();
        let mut rest: Vec<Vec<Lip>> = vec![];
        for run in lines.iter().flat_map(|l| l.chunk_by(|a, b| carries(a) == carries(b))).filter(|r| carries(&r[0]) && r.len() as f32 * STEP >= FACE) {
            let (first, last) = (run[0], run[run.len() - 1]);
            let along = (last.at - first.at).normalize_or_zero() * STEP;
            for (end, along) in [(first, -along), (last, along)] {
                if rest.iter().flatten().any(|p| p.at.distance(end.at) < SAME) { continue; }
                let (mut line, mut under) = (vec![end], 0);
                for i in 1..REACH {
                    let at = end.at + along * i as f32;
                    let up = self.under([origin.east + f64::from(at.x), origin.north - f64::from(at.y)]);
                    if road(at) || up.is_none() && i - under > APART { break; }
                    let next = walls.iter().filter(|p| i as f32 * STEP > SAME && p.at.distance(at) < SAME).min_by(|a, b| a.at.distance(at).total_cmp(&b.at.distance(at)));
                    if up.is_some() || next.is_some() { under = i; }
                    line.push(next.copied().unwrap_or(Lip { at, height: up.unwrap_or(line[i - 1].height), ..end }));
                    if next.is_some() { break; }
                }
                line.truncate(under + 1);
                // The land stays on the same side.
                if end.at == first.at { line.reverse(); }
                if line.len() > 1 { rest.push(line); }
            }
        }
        rest
    }

    /// Whether `p` is inside a building or less than `reach` from a `side`,
    /// by its distance and direction.
    fn meets(&self, p: [f64; 2], reach: f64, side: impl Fn(f64, [f64; 2]) -> bool) -> bool {
        self.outlines.iter().any(|ring| {
            let far = |k: usize| ring.iter().all(|q| q[k] < p[k] - reach) || ring.iter().all(|q| q[k] > p[k] + reach);
            if far(0) || far(1) { return false; }
            let mut inside = false;
            let mut near = false;
            for (i, &a) in ring.iter().enumerate() {
                let b = ring[(i + 1) % ring.len()];
                let (ab, ap) = ([b[0] - a[0], b[1] - a[1]], [p[0] - a[0], p[1] - a[1]]);
                if (a[1] > p[1]) != (b[1] > p[1]) && p[0] < a[0] + ab[0] * ap[1] / ab[1] { inside = !inside; }
                let length = ab[0].hypot(ab[1]).max(1e-6);
                near |= { let d = off(ap, ab, length); d < reach && side(d, ab) };
            }
            inside || near
        })
    }

    /// Whether a tall face at `p` in direction `along` belongs to a building.
    pub fn claims(&self, p: [f64; 2], along: [f64; 2]) -> bool {
        self.meets(p, FRONT, |d, ab| d < FOOT || (ab[0] * along[0] + ab[1] * along[1]).abs() > 0.9 * ab[0].hypot(ab[1]) * along[0].hypot(along[1]))
    }

    /// Which points of `line` around `origin` are a building's, the parapet
    /// of our own bridge or the panels of our tunnel, which have their own
    /// (`bridges`).
    fn taken(&self, line: &[Lip], origin: &PoseSample) -> Vec<bool> {
        (0..line.len()).map(|i| line[i].height > 0.25 && {
            let (p, along) = heading(line, i, origin);
            line[i].tall > FRONT_TALL && self.claims(p, along) || self.carried(p) || self.enclosed(p, PANELS)
        }).collect()
    }
}

/// Walls measured this far behind the panels of a tunnel are those, metres.
/// Its width is a guess.
const PANELS: f64 = 5.;

/// Whether this is a wall up to a bridge.
fn carries(p: &Lip) -> bool {
    p.face == Face::Solid && p.height > SPANS
}

/// East and north of a point of `line` and the direction it runs in there.
fn heading(line: &[Lip], i: usize, origin: &PoseSample) -> ([f64; 2], [f64; 2]) {
    let along = line[(i + 3).min(line.len() - 1)].at - line[i.saturating_sub(3)].at;
    ([origin.east + f64::from(line[i].at.x), origin.north - f64::from(line[i].at.y)], [along.x, -along.y].map(f64::from))
}

/// Takes away the faces that are none. The road still ends there, and a kerb
/// runs along if it does on both sides. What is left of a wall between two of
/// them has to be as long as any other.
fn open(line: &mut [Lip], taken: &[bool]) {
    if !taken.contains(&true) { return; }
    let kerbs: Vec<_> = line.iter().map(|p| p.kerb).collect();
    for (p, _) in line.iter_mut().zip(taken).filter(|(_, taken)| **taken) { p.height = 0.; }
    for run in line.chunk_by_mut(|a, b| (a.height > 0.25) == (b.height > 0.25)) {
        let length: f32 = run.windows(2).map(|w| w[0].at.distance(w[1].at)).sum();
        if length < FACE { run.iter_mut().for_each(|p| p.height = p.height.min(0.15)); }
    }
    let mut i = 0;
    for run in taken.chunk_by(|a, b| a == b) {
        let (from, to) = (i, i + run.len());
        i = to;
        if !run[0] { continue; }
        // The kerb gives way a few metres before a high face.
        let (before, after) = (from.saturating_sub(12), (to + 12).min(line.len()));
        let beside = |r: std::ops::Range<usize>| kerbs[r].iter().fold(0_f32, |k, v| k.max(*v));
        let kerb = beside(before..from).min(beside(to..after));
        for p in &mut line[before..after] { p.kerb = p.kerb.max(kerb); }
    }
}

type Segment = [[f64; 2]; 2];

/// Metres from `ap` to a segment `ab` of this `length`, both from its start.
fn off(ap: [f64; 2], ab: [f64; 2], length: f64) -> f64 {
    let t = ((ap[0] * ab[0] + ap[1] * ab[1]) / (length * length)).clamp(0., 1.);
    (ap[0] - ab[0] * t).hypot(ap[1] - ab[1] * t)
}

/// Metres from `p` to a segment that runs `along`, if it does.
fn beside([a, b]: &Segment, p: [f64; 2], along: [f64; 2]) -> Option<f64> {
    let (ab, ap) = ([b[0] - a[0], b[1] - a[1]], [p[0] - a[0], p[1] - a[1]]);
    let length = ab[0].hypot(ab[1]).max(1e-6);
    if (ab[0] * along[0] + ab[1] * along[1]).abs() < 0.9 * length * along[0].hypot(along[1]) { return None; }
    Some(off(ap, ab, length))
}

/// The same to one that crosses `along`.
fn across([a, b]: &Segment, p: [f64; 2], along: [f64; 2]) -> Option<f64> {
    let (ab, ap) = ([b[0] - a[0], b[1] - a[1]], [p[0] - a[0], p[1] - a[1]]);
    let length = ab[0].hypot(ab[1]).max(1e-6);
    if (ab[0] * along[1] - ab[1] * along[0]).abs() < 0.5 * length * along[0].hypot(along[1]) { return None; }
    Some(off(ap, ab, length))
}

/// The median height.
fn middle(line: &[Lip]) -> f32 {
    let mut heights: Vec<_> = line.iter().map(|p| p.height).collect();
    *heights.select_nth_unstable_by(line.len() / 2, f32::total_cmp).1
}

/// What the map has around the car, east and north in the pose plane.
#[derive(Default, PartialEq)]
struct Mapped {
    /// Motorways and divided trunk roads.
    expressways: Vec<Segment>,
    /// None for noise barriers, which the grove draws.
    barriers: Vec<(Option<Face>, Segment)>,
    /// Every road and path, with half its width.
    ways: Vec<(f64, Segment)>,
}

/// From the middle of an expressway to what lines it, metres.
const BESIDE: f64 = 14.;
/// A mapped barrier this close to a measured face is that face. The grove
/// drops it from there (`greenery/grove.rs`).
const SAME: f64 = 2.5;

/// A path is open this far beyond its edge, metres.
const MOUTH: f64 = 0.8;

impl Mapped {
    /// Where a way crosses `line`.
    fn crossed(&self, line: &[Lip], origin: &PoseSample) -> Vec<bool> {
        (0..line.len()).map(|i| {
            let (at, along) = heading(line, i, origin);
            self.ways.iter().any(|(half, s)| across(s, at, along).is_some_and(|d| d < *half))
        }).collect()
    }

    /// Decides what the faces of `line` are. Beside an expressway nearly all
    /// low ones are guard rails. Elsewhere they are walls or planted, and the
    /// road's own edge is none, and neither is what looks like a hedge behind
    /// the rail of an expressway: a cutting or a noise barrier. A mapped
    /// barrier knows better. Rails and hedges are level, whatever returns
    /// there are.
    fn tell(&self, line: &mut [Lip], origin: &PoseSample) {
        let places: Vec<_> = (0..line.len()).map(|i| heading(line, i, origin)).collect();
        let low = |p: &Lip| matches!(p.face, Face::Low | Face::Planting | Face::Edge);
        let mut from = 0;
        for run in line.chunk_by_mut(|a, b| low(a) == low(b)) {
            let at = &places[from..from + run.len()];
            from += run.len();
            if !low(&run[0]) { continue; }
            let fast = at.iter().filter(|(p, along)| self.expressways.iter().any(|s| beside(s, *p, *along).is_some_and(|d| d < BESIDE))).count();
            let high = middle(run) > RAIL;
            for p in run.iter_mut() {
                p.face = match p.face {
                    Face::Edge if fast * 2 > at.len() && high => Face::Wall,
                    Face::Planting if fast * 2 > at.len() && high => Face::Edge,
                    _ if fast * 2 > at.len() => Face::Rail,
                    Face::Low => Face::Wall,
                    face => face,
                };
            }
        }
        let mut none = vec![false; line.len()];
        for ((p, none), (at, along)) in line.iter_mut().zip(&mut none).zip(&places).filter(|((p, _), _)| p.height > 0.25) {
            let near = self.barriers.iter().filter_map(|(face, s)| Some((beside(s, *at, *along)?, *face)));
            match near.min_by(|a, b| a.0.total_cmp(&b.0)).filter(|(d, _)| *d < SAME) {
                Some((_, Some(face))) => p.face = face,
                // A low one is a rail in front of it.
                Some((_, None)) => *none = p.height > RAIL,
                None => {}
            }
            // Leaves on either side of a path close up in the returns.
            *none |= p.face == Face::Edge || p.face == Face::Planting && self.ways.iter().any(|(half, s)| across(s, *at, *along).is_some_and(|d| d < *half));
        }
        for level in line.chunk_by_mut(|a, b| a.face == b.face && (a.height > 0.25) == (b.height > 0.25)).filter(|r| matches!(r[0].face, Face::Rail | Face::Planting) && r[0].height > 0.25) {
            let height = middle(level);
            level.iter_mut().for_each(|p| p.height = height);
        }
        // Taller than measured is a guess, for what is known to be solid.
        for p in line.iter_mut().filter(|p| matches!(p.face, Face::Wall | Face::Fence)) { p.height = p.height.min(CEILING); }
        open(line, &none);
    }
}

/// A few high returns are consistent with open fencing over a plinth.
/// Where most of the face reaches the sensor ceiling, close it up to
/// the measured height. Only mapped walls can retain higher ground.
fn footing(h: f64, tall: f64) -> f64 {
    let toe = h.min(0.32) + (h - 0.32).clamp(0., 1.) * 0.18;
    toe + (h - toe) * crate::analysis::terrain::smoothstep(tall, 0.52, 0.72)
}

/// Centre and half extents including half a wall and a little air.
fn body(axle: Vec2, facing: Vec2) -> (Vec2, Vec2) {
    let [half, rear, front] = crate::analysis::barriers::evidence::BODY;
    (axle + facing * (0.5 * (front - rear)), Vec2::new(half, 0.5 * (rear + front)) + 0.2)
}

/// Test each panel against the car on both body axes and the panel
/// normal. Only touching panels contribute. A far bend can project
/// through the bumper on an extension of a nearby wall, especially
/// when that wall ends at a fading post.
fn stand_off(points: impl Iterator<Item = Vec2>, facing: Vec2, size: Vec2) -> Option<Vec2> {
    let across = facing.perp();
    let mut line = points.map(|p| Vec2::new(p.dot(across), p.dot(facing)));
    let mut a = line.next()?;
    let (mut low, mut high) = (Vec2::splat(f32::INFINITY), Vec2::splat(f32::NEG_INFINITY));
    let (mut normal, mut depth) = (Vec2::ZERO, 0.);
    for b in line {
        let (lo, hi, edge) = (a.min(b), a.max(b), b - a);
        a = b;
        if !lo.cmplt(size).all() || !hi.cmpgt(-size).all() { continue; }
        let Some(n) = edge.perp().try_normalize() else { continue };
        let signed = n.dot(b);
        let push = n.abs().dot(size) - signed.abs();
        if push <= 0. { continue; }
        low = low.min(lo);
        high = high.max(hi);
        if push > depth { normal = n * signed.signum(); depth = push; }
    }
    if depth == 0. { return None; }
    // Move the section together. An end grazing the side or front
    // may need less room on a body axis than on the wall normal.
    let overlap = (size - low).min(size + high);
    if overlap.x < depth {
        normal = Vec2::X * (low.x + high.x).signum();
        depth = overlap.x;
    }
    if overlap.y < depth {
        normal = Vec2::Y * (low.y + high.y).signum();
        depth = overlap.y;
    }
    // A deep crossing is misplaced. Clip it instead of moving it wholesale.
    let weight = 1. - crate::analysis::terrain::smoothstep(f64::from(depth), 0.8, 1.2) as f32;
    Some((across * normal.x + facing * normal.y) * (depth * weight))
}

/// Hold a straight line around the car, meeting the measured line again
/// by ten metres.
fn offset(point: Vec2, shift: Vec2) -> Vec2 {
    shift * (1. - crate::analysis::terrain::smoothstep(f64::from(point.length_squared()), 16., 100.) as f32)
}

/// Do this at the scan pose, before the wall, the ground and the planting
/// take their positions from the same edge.
fn clear_bumpers(line: &mut [Lip], axle: Vec2, facing: Vec2) {
    let (middle, size) = body(axle, facing);
    for run in line.chunk_by_mut(|a, b| a.height > 0.25 && b.height > 0.25).filter(|r| r.len() > 1) {
        let Some(shift) = stand_off(run.iter().map(|p| p.at - middle), facing, size) else { continue };
        for p in run { p.at += offset(p.at - middle, shift); }
    }
}

/// The car moves between scans. Keep the remaining error off its body
/// at the display pose and cut away anything much farther inside it.
#[cfg_attr(not(any(target_arch = "wasm32", feature = "native")), allow(dead_code))]
fn off_car(run: Vec<EdgePoint>, scene: impl Fn(&EdgePoint) -> Vec2, back: impl Fn(Vec2) -> Vec2) -> Vec<Vec<EdgePoint>> {
    const OFF: f32 = 0.5;
    if run.len() < 2 { return vec![]; }
    let (middle, size) = body(Vec2::ZERO, Vec2::NEG_Y);
    let points = run.iter().map(|p| scene(p) - middle);
    let Some(shift) = stand_off(points, Vec2::NEG_Y, size) else { return vec![run] };
    let placed: Vec<_> = run.into_iter().map(|p| {
        let point = scene(&p) - middle;
        let mut d = point + offset(point, shift);
        let out = size - d.abs();
        if out.min_element() > 0. {
            if out.min_element() > OFF { return None; }
            if out.x < out.y { d.x = size.x.copysign(d.x); } else { d.y = size.y.copysign(d.y); }
        } else if d == point { return Some(p); }
        let at = back(d + middle);
        Some(EdgePoint { x: at.x.into(), z: at.y.into(), ..p })
    }).collect();
    placed.split(Option::is_none).filter(|r| r.len() > 1).map(|r| r.iter().flatten().copied().collect()).collect()
}

/// Only a known solid wall with a clipped height can hold back higher
/// ground. Do the top-line fit before applying the bound, or a neighbouring
/// wall can lift the end of a fence or fill an opening in a single frame.
fn hold(wall: &mut [EdgePoint], land: impl Fn(&EdgePoint) -> f64) {
    // The terrain tiles have a point every 1.7 m or so. Closer, they blur the
    // step, and further back a bank would count.
    const BEHIND: f64 = 2.;
    const MOST: f64 = 4.;
    /// Metres up per metre along the top.
    const CLIMB: f64 = 0.35;
    let last = wall.len() - 1;
    let land: Vec<_> = (0..=last).map(|i| {
        let (p, a, b) = (wall[i], wall[i.saturating_sub(1)], wall[(i + 1).min(last)]);
        let by = BEHIND / (b.x - a.x).hypot(b.z - a.z).max(1e-6);
        land(&EdgePoint::new(p.x - (b.z - a.z) * by, p.z + (b.x - a.x) * by, 0.)).min(MOST)
    }).collect();
    let mut top: Vec<_> = wall.iter().enumerate().map(|(i, p)| {
        let near = &land[i.saturating_sub(2)..=(i + 2).min(last)];
        p.h.max(near.iter().sum::<f64>() / near.len() as f64)
    }).collect();
    let mut climb = |i: usize, from: usize| {
        let (a, b) = (wall[from], wall[i]);
        top[i] = top[i].max(top[from] - CLIMB * (b.x - a.x).hypot(b.z - a.z));
    };
    for i in 1..=last { climb(i, i - 1); }
    for i in (0..last).rev() { climb(i, i + 1); }
    for (p, high) in wall.iter_mut().zip(top) {
        if p.h > f64::from(CEILING) {
            p.h += (high - p.h).max(0.) * f64::from(crate::analysis::barriers::outline::retention(p.h as f32));
        }
    }
}

/// A guard rail or a fence in sections with a post in the middle of each. They are cut
/// at fixed places of the pose plane, so posts stand still while the rail
/// grows. `origin` is that of the run. Each has its height and how far its
/// start is into the section.
fn sections(run: &[EdgePoint], origin: [f64; 2]) -> Vec<([EdgePoint; 2], f64)> {
    const LONG: f64 = 2.;
    let extent = |of: fn(&EdgePoint) -> f64| run.windows(2).map(|w| (of(&w[1]) - of(&w[0])).abs()).sum::<f64>();
    let (of, zero): (fn(&EdgePoint) -> f64, f64) = if extent(|p| p.x) > extent(|p| p.z) { (|p| p.x, origin[0]) } else { (|p| p.z, origin[1]) };
    let at = |p: &EdgePoint| (of(p) + zero.rem_euclid(LONG)) / LONG;
    let mut cuts = vec![(run[0], true)];
    for w in run.windows(2) {
        let (a, b) = (at(&w[0]), at(&w[1]));
        let mix = |t: f64| w[0].lerp(w[1], t);
        let (from, to) = (a.min(b).floor() as i64 + 1, a.max(b).ceil() as i64 - 1);
        let mut crossed: Vec<_> = (from..=to).map(|k| (k as f64 - a) / (b - a)).collect();
        if b == b.round() && a != b { crossed.push(1.); }
        crossed.sort_by(f64::total_cmp);
        cuts.extend(crossed.into_iter().map(|t| (mix(t), false)));
    }
    cuts.push((run[run.len() - 1], true));
    cuts.windows(2).filter_map(|w| {
        let ((a, open), (b, _)) = (w[0], w[1]);
        let length = (b.x - a.x).hypot(b.z - a.z);
        (length > 0.02).then_some(([a, b], if open { (LONG - length).max(0.) } else { 0. }))
    }).collect()
}

#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub use gpu::Barriers;

#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod gpu;

#[cfg(test)]
mod tests;
