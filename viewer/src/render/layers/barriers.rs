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
#[cfg(any(test, target_arch = "wasm32"))]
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
            wall.iter_mut().filter(|p| p.face == Face::Wall).for_each(|p| p.face = Face::Solid);
        }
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
                let t = ((ap[0] * ab[0] + ap[1] * ab[1]) / (length * length)).clamp(0., 1.);
                let d = (ap[0] - ab[0] * t).hypot(ap[1] - ab[1] * t);
                near |= d < reach && side(d, ab);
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

/// Metres from `p` to a segment that runs `along`, if it does.
fn beside([a, b]: &Segment, p: [f64; 2], along: [f64; 2]) -> Option<f64> {
    let (ab, ap) = ([b[0] - a[0], b[1] - a[1]], [p[0] - a[0], p[1] - a[1]]);
    let length = ab[0].hypot(ab[1]).max(1e-6);
    if (ab[0] * along[0] + ab[1] * along[1]).abs() < 0.9 * length * along[0].hypot(along[1]) { return None; }
    let t = ((ap[0] * ab[0] + ap[1] * ab[1]) / (length * length)).clamp(0., 1.);
    Some((ap[0] - ab[0] * t).hypot(ap[1] - ab[1] * t))
}

/// The same to one that crosses `along`.
fn across([a, b]: &Segment, p: [f64; 2], along: [f64; 2]) -> Option<f64> {
    let (ab, ap) = ([b[0] - a[0], b[1] - a[1]], [p[0] - a[0], p[1] - a[1]]);
    let length = ab[0].hypot(ab[1]).max(1e-6);
    if (ab[0] * along[1] - ab[1] * along[0]).abs() < 0.5 * length * along[0].hypot(along[1]) { return None; }
    let t = ((ap[0] * ab[0] + ap[1] * ab[1]) / (length * length)).clamp(0., 1.);
    Some((ap[0] - ab[0] * t).hypot(ap[1] - ab[1] * t))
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
    let [half, rear, front] = crate::analysis::barriers::memory::BODY;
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
mod gpu {
    use super::*;
    use crate::analysis::barriers::memory::{further, Roadside, EASE};
    use crate::analysis::barriers::{barrier_parts, faces, off_tracks, rail_parts, wall_parts, CAP, WALL};
    use crate::analysis::guard_rail::{guard_rail, POST};
    use crate::analysis::geo::GeoFrame;
    use crate::analysis::pose::{pose_at, relative, with_poses};
    use crate::analysis::route::local_position;
    use crate::analysis::world::Section;
    use crate::render::frame::{Frame, Toggle};
    use crate::render::layers::greenery::hedges::Strips;
    use crate::render::layers::street_map::network::half as half_width;
    use crate::render::layers::traffic_mesh::{set_instances, unit_box};
    use crate::render::material::{Lamp, MaterialParams};
    use crate::render::model::GpuModel;
    use crate::render::quality::{Quality, SceneryDetail};
    use crate::render::renderer::{ModelId, Renderer};
    use crate::render::turn::Job;
    use crate::render::uniforms::Instance;
    use crate::scenery::{details::{Class, Fence, Nearby}, nudge, snap::Nudge};
    use glam::Vec3Swizzles;
    use std::rc::Rc;

    /// What the parts were last laid out for.
    #[derive(Clone, Copy, PartialEq)]
    enum Key {
        Section(u64),
        Packet(usize),
    }

    /// One state of the roadside as drawn, told by what the map knows.
    struct Side {
        of: Rc<Roadside>,
        /// The edges of the road, then the faces set back from them.
        lines: [Vec<Vec<Lip>>; 2],
        mask: verge::Mask,
        /// The mask in the making.
        raster: Option<verge::Raster>,
        #[cfg(target_arch = "wasm32")]
        pending: Option<super::worker::Pending>,
        banks: Rc<[verge::Bank]>,
        /// By which its kerbs move the mapped ones, and what that started from.
        carry: onward::Carry,
        before: Before,
    }

    /// Where the carried offset comes from.
    #[derive(Clone, Copy, PartialEq)]
    enum Before {
        /// A recording's road is laid, with kerbs of its own.
        Laid,
        /// Nothing was known here.
        Fresh,
        Known(onward::Carry),
    }

    impl Side {
        /// Only an upcoming state has time for a round trip to a worker.
        fn begin(of: &Rc<Roadside>, map: Map, streets: Streets, ahead: bool, before: Before) -> Self {
            let mut side = Self {
                of: of.clone(), lines: map.tell(of), mask: Rc::default(), raster: None, banks: Rc::default(), carry: Default::default(), before,
                #[cfg(target_arch = "wasm32")]
                pending: None,
            };
            if map.mapped.is_some() { side.ground(streets, ahead); }
            side
        }

        fn step(&mut self) {
            if let Some(raster) = self.raster.take_if(|r| !r.sweep()) { self.mask = raster.finish(&self.of.outline.known); }
        }

        fn finish(&mut self) {
            #[cfg(target_arch = "wasm32")]
            if let Some(job) = self.pending.take() { self.mask = job.finish(&self.of.outline.known); }
            while self.raster.is_some() { self.step(); }
        }

        fn ground(&mut self, streets: Streets, _ahead: bool) {
            // Only a wall ends the ground and has a hedge behind it.
            let mut walls = self.lines.clone();
            for p in walls.iter_mut().flatten().flatten() {
                p.height = match p.face {
                    Face::Solid => p.height,
                    Face::Wall | Face::Low => footing(p.height.into(), p.tall.into()) as f32,
                    _ => 0.,
                };
            }
            self.banks = verge::banks(walls.iter().flatten());
            let [mut edges, _] = walls;
            let known = &self.of.outline.known;
            let (beyond, facing) = (streets(&self.of.origin), self.of.facing);
            let measured = || onward::Carry::new(&edges, facing, &beyond);
            self.carry = match self.before {
                Before::Laid => Default::default(),
                Before::Fresh => measured(),
                Before::Known(old) => old.towards(measured()),
            };
            let onward = onward::onward(&mut edges, known, beyond, self.carry, facing);
            #[cfg(target_arch = "wasm32")]
            if _ahead {
                if let Some(ready) = super::worker::submit(&edges, &onward, known) {
                    self.pending = Some(super::worker::Pending { edges, onward, ready });
                    return;
                }
            }
            let mut raster = verge::Raster::new(&edges, &onward);
            raster.sweep();
            self.raster = Some(raster);
        }

        /// Follows the map as it loads. Mostly nothing changes.
        fn retell(&mut self, map: Map, streets: Streets, redrawn: bool) {
            let lines = map.tell(&self.of);
            if !redrawn && lines == self.lines && self.mask.is_empty() == map.mapped.is_none() { return; }
            self.lines = lines;
            if map.mapped.is_some() {
                self.ground(streets, false);
                self.finish();
            } else {
                self.mask = Rc::default();
                self.banks = Rc::default();
                self.carry = Default::default();
            }
        }
    }

    /// Metres beyond the mapped kerb, if drawn, of a place in the frame of a
    /// memory's origin.
    type Streets<'a> = &'a dyn Fn(&PoseSample) -> Box<dyn Fn(Vec2) -> Option<f32> + 'a>;

    /// Counts how often the map moved under the roadside. What is told of a
    /// recording goes by where its solution puts the map at rest, so it
    /// doesn't depend on which tile came first. Live, the map drifts.
    #[derive(Default)]
    struct Laid {
        solution: Option<(u64, Nudge)>,
        geo: Option<GeoFrame>,
        moves: u32,
    }

    impl Laid {
        fn follow(&mut self, solution: Option<(u64, Nudge)>, geo: Option<GeoFrame>, pose: &PoseSample) {
            const DRIFT: f64 = 0.3;
            let still = |old: &GeoFrame, new: &GeoFrame| [[0., 0.], [60., 0.], [0., 60.]].iter().all(|d| {
                let [a, b] = [old, new].map(|g| g.ground(pose.east + d[0], pose.north + d[1]));
                let (e, n) = local_position(a, b);
                e.hypot(n) < DRIFT
            });
            let same = solution == self.solution && match (&self.geo, &geo) {
                (Some(old), Some(new)) => solution.is_some() || still(old, new),
                (old, new) => old.is_none() && new.is_none(),
            };
            if !same { (self.solution, self.geo, self.moves) = (solution, geo, self.moves + 1); }
        }
    }

    /// What the map says about the roadside. Without the map's ground every
    /// face is a wall.
    #[derive(Clone, Copy)]
    struct Map<'a> {
        built: &'a Built,
        mapped: Option<&'a Mapped>,
    }

    impl Map<'_> {
        fn tell(&self, of: &Roadside) -> [Vec<Vec<Lip>>; 2] {
            let mut far = of.outline.far.clone();
            for line in &mut far {
                let bare: Vec<_> = (0..line.len()).map(|i| {
                    self.mapped.is_none() || self.built.meets(heading(line, i, &of.origin).0, YARD, |_, _| true)
                }).collect();
                if let Some(mapped) = self.mapped { mapped.tell(line, &of.origin); }
                self.built.carry(line, &of.origin);
                let none: Vec<_> = line.iter().zip(bare).zip(self.built.taken(line, &of.origin)).map(|((p, bare), taken)| bare && p.height < SPANS || taken).collect();
                open(line, &none);
            }
            let mut told = [&of.outline.lines, &of.outline.faces].map(|lines| {
                let mut lines = lines.clone();
                for line in &mut lines {
                    let taken = self.built.taken(line, &of.origin);
                    open(line, &taken);
                    match self.mapped {
                        Some(mapped) => mapped.tell(line, &of.origin),
                        None => line.iter_mut().for_each(|p| p.face = Face::Solid),
                    }
                    self.built.carry(line, &of.origin);
                }
                lines
            });
            told[1].extend(far.into_iter().filter(|line| line.iter().any(|p| p.height > 0.)));
            let road = |p: Vec2| verge::cell(p).is_some_and(|i| of.outline.known[i] < 0);
            let rest = self.built.span(&told.concat(), &of.origin, road);
            told[1].extend(rest);
            for line in told.iter_mut().flatten() { clear_bumpers(line, of.axle, of.facing); }
            told
        }
    }

    /// The map around the car, collected again as it gets on.
    #[derive(Default)]
    struct Surroundings {
        near: Mapped,
        /// The tiles they came from and where the car was.
        of: Option<((u64, u32), [f64; 2])>,
        version: u32,
    }

    impl Surroundings {
        fn follow(&mut self, all: &Nearby, geo: &GeoFrame, moves: u32, pose: &PoseSample) {
            const REACH: f64 = 160.;
            let of = (all.revision, moves);
            if self.of.is_some_and(|(old, [e, n])| old == of && (pose.east - e).hypot(pose.north - n) < 0.4 * REACH) { return; }
            let (s, c) = pose.heading.sin_cos();
            let mut near = Mapped::default();
            for (tile, details) in &all.tiles {
                let model = geo.enu_to_scene(tile.center());
                let segments = |line: &[[f32; 2]]| {
                    let line: Vec<_> = line.iter().map(|p| {
                        let q = model.transform_point3(Vec3::new(p[0], p[1], 0.));
                        [f64::from(q.x), f64::from(q.z)]
                    }).collect();
                    line.windows(2).map(|w| [w[0], w[1]]).filter(|[a, b]| {
                        (0..2).all(|k| a[k].min(b[k]) < REACH && a[k].max(b[k]) > -REACH)
                    }).map(|w| w.map(|[x, z]| [pose.east + x * s - z * c, pose.north - x * c - z * s])).collect::<Vec<_>>()
                };
                for road in details.roads.iter().filter(|r| r.class == Class::Motorway || r.class == Class::Trunk && r.oneway) {
                    near.expressways.extend(segments(&road.line));
                }
                for road in details.roads.iter().filter(|r| !r.tunnel && !r.structure) {
                    let half = if road.class < Class::Service { 1.2 } else { half_width(road) };
                    near.ways.extend(segments(&road.line).into_iter().map(|s| (f64::from(half) + MOUTH, s)));
                }
                for (kind, line) in &details.barriers {
                    let face = match kind {
                        Fence::Hedge => Some(Face::Planting),
                        Fence::Wall => Some(Face::Solid),
                        Fence::Fence => Some(Face::Fence),
                        Fence::GuardRail => Some(Face::Rail),
                        Fence::Screen => None,
                        // A guess tells nothing about what was measured.
                        Fence::Median => continue,
                    };
                    near.barriers.extend(segments(line).into_iter().map(|s| (face, s)));
                }
            }
            if near != self.near { self.version += 1; }
            (self.near, self.of) = (near, Some((of, [pose.east, pose.north])));
        }
    }

    /// What the parts were told from and whether they include low kerbs.
    #[derive(Clone, Copy, PartialEq)]
    struct Told {
        low: bool,
        ground: bool,
        built: u32,
        mapped: u32,
        /// The drawing, and how often it moved.
        streets: (u64, u32),
    }

    #[derive(Default)]
    pub struct Barriers {
        model: Option<ModelId>,
        instances: Vec<Instance>,
        rails: Option<((Key, bool, bool), Vec<BoxPart>)>,
        laid: Laid,
        mapped: Surroundings,
        sides: [Option<Side>; 2],
        /// The one after them, in the making.
        next: Option<Side>,
        /// What the kerbs last moved the map by, and where the car was.
        carried: Option<(onward::Carry, [f64; 2])>,
        /// The state `faces` lead to.
        shown: Option<(Rc<Roadside>, Told)>,
        faces: transitions::Timeline,
    }

    impl Barriers {
        pub fn reset_history(&mut self) {
            self.rails = None;
            self.next = None;
            self.sides = Default::default();
            self.carried = None;
            self.shown = None;
            self.faces = Default::default();
        }

        pub fn update(&mut self, r: &mut Renderer, f: &Frame, section: Option<&Section>) {
            let live = f.live_edge || r.live.is_some();
            // Finished rails for Replay's map, plain ones elsewhere.
            let mapped = cfg!(target_arch = "wasm32") && r.recorded.is_some();
            let shown = f.layers.has(if live { Toggle::Contours } else { Toggle::Barriers }) && !f.layers.raw_raster();
            r.rails.clear();
            r.plan_check.clear();
            r.roadside.clear();
            r.planting.clear();
            r.kerbs = [None, None];
            // Never infer a Live roadside from lane layout.
            let known = shown && (live || mapped) && self.remembered(r, f, f.live_edge || !mapped);
            if !known { r.built.carrying.clear(); }
            if shown && !live && !known { self.packet(r, f, section, mapped); }
            // Native warms empty instance pools before the first frame.
            if cfg!(feature = "native") || !self.instances.is_empty() || self.model.is_some() {
                let id = *self.model.get_or_insert_with(|| {
                    // Galvanised and dull, so it still reads at night.
                    let (metallic, roughness) = if crate::render::quality::BROWSER_DETAIL { (0.12, 0.5) } else { (0.35, 0.42) };
                    let steel = MaterialParams {
                        paint: true, metallic, roughness, env: 1.0,
                        lamp: Lamp { surface: Lamp::ROADSIDE, ..Default::default() }, ..Default::default()
                    };
                    let up = r.uploader();
                    r.add_model(GpuModel::from_part(&up, &unit_box(), steel))
                });
                set_instances(r, id, &self.instances);
                self.instances.clear();
            }
        }

        /// The walls, kerbs and planting of everything driven past lately. A
        /// replay also knows what the car is just about to see. False where
        /// it has seen nothing yet.
        fn remembered(&mut self, r: &mut Renderer, f: &Frame, live: bool) -> bool {
            // How far a replay looks ahead, metres.
            const AHEAD: f64 = 16.;
            let Some(pose) = f.pose else { return false };
            let known = |time| if live { time } else { further(&f.log.poses, time, AHEAD) };
            let time = known(f.time);
            let ground = !f.layers.has(Toggle::SignalsOnly)
                && (f.layers.photos() || r.display_mode.uses_map() && f.layers.has(Toggle::RealBuildings))
                && r.scenery_detail() != SceneryDetail::Off && !f.log.route.is_empty();
            let mut memory = f.roadside.borrow_mut();
            memory.follow(f.log, time);
            let passed = if live && f.seekable { memory.replay_ease(f.log, time) } else { time - known(f.time - EASE) };
            let (old, new, u) = match memory.at(time, passed) {
                // Not yet on its way in: there is time to lay it out next frame.
                [Some((old, _)), Some((_, 0.))] => (None, old, 1.),
                [old, Some((new, u))] => (old, new, u),
                _ => { (self.shown, self.next) = (None, None); return false }
            };
            let place = |origin: &PoseSample| packet_frame(&relative(Some(origin), Some(&pose)));
            let route = &f.log.route;
            let eased = if ground { r.scenery.geo(route, f.poses, Some(&pose), f.time) } else { None };
            let scenery = &r.scenery;
            let rest = |p: &PoseSample| if live || !ground { None } else { scenery.at_rest(route, p) };
            let at_rest = rest(&pose);
            let geo = at_rest.or(eased);
            self.laid.follow(at_rest.map(|_| (scenery.solutions(), nudge())), geo, &pose);
            // Only a bare floor needs its kerbs drawn as well.
            if let Some(geo) = &geo { self.mapped.follow(&scenery.details, geo, self.laid.moves, &pose); }
            let key = Told { low: live && !ground, ground, built: r.built.version, mapped: self.mapped.version, streets: if ground { (r.street_map.revision(), self.laid.moves) } else { (0, 0) } };
            let map = Map { built: &r.built, mapped: ground.then_some(&self.mapped.near) };
            let kerbs = &r.street_map;
            let streets = |origin: &PoseSample| -> Box<dyn Fn(Vec2) -> Option<f32> + '_> {
                let lie = match rest(origin) {
                    Some(geo) => Some((Mat4::IDENTITY, kerbs.placement(&geo))),
                    None => eased.map(|geo| (place(origin), kerbs.placement(&geo))),
                };
                Box::new(move |p| {
                    let (place, rows) = lie?;
                    let p = place.transform_point3(Vec3::new(p.x, 0., p.y));
                    kerbs.beyond_kerb(rows, [p.x, p.z])
                })
            };
            let streets: Streets = &streets;
            if let Some((_, k)) = self.shown.as_ref().filter(|(_, k)| *k != key) {
                self.next = None;
                // A seek or a scan transition can replace both slots. Avoid
                // rasterising the old roadside just before throwing it out.
                for side in &mut self.sides {
                    if let Some(s) = side {
                        if Rc::ptr_eq(&s.of, &new) || old.as_ref().is_some_and(|(o, _)| Rc::ptr_eq(&s.of, o)) {
                            s.retell(map, streets, k.streets != key.streets);
                        } else {
                            *side = None;
                        }
                    }
                }
            }
            // A state keeps its slot, and with it its texture on the GPU.
            let slot = |sides: &[Option<Side>; 2], of: &Rc<Roadside>| sides.iter().position(|s| s.as_ref().is_some_and(|s| Rc::ptr_eq(&s.of, of)));
            let mut free = old.as_ref().and_then(|o| slot(&self.sides, &o.0)).map_or(0, |i| 1 - i);
            for (of, opacity) in old.iter().map(|o| (&o.0, o.1)).chain([(&new, u)]) {
                let i = slot(&self.sides, of).unwrap_or_else(|| {
                    let near = |[e, n]: [f64; 2]| (e - of.origin.east).hypot(n - of.origin.north) < 20.;
                    let before = match self.carried.filter(|c| near(c.1)) {
                        _ if !live => Before::Laid,
                        Some((carry, _)) => Before::Known(carry),
                        None => Before::Fresh,
                    };
                    let mut side = self.next.take_if(|s| Rc::ptr_eq(&s.of, of)).unwrap_or_else(|| Side::begin(of, map, streets, false, before));
                    side.finish();
                    self.carried = ground.then_some((side.carry, [of.origin.east, of.origin.north]));
                    self.sides[free] = Some(side);
                    free
                });
                free = 1 - i;
                let side = self.sides[i].as_ref().unwrap();
                if ground && opacity > 0. {
                    r.kerbs[i] = Some(verge::Placement { mask: side.mask.clone(), banks: side.banks.clone(), frame: place(&of.origin), opacity, carry: side.carry });
                }
            }
            // A recording's next state gets ready before its time, a step a
            // frame. Where the map isn't at rest it tells more by then.
            if !live && f.playing {
                let after = memory.next(time).filter(|of| !ground || rest(&of.origin).is_some()).cloned();
                let begun = after.as_ref().and_then(|of| self.next.take_if(|s| Rc::ptr_eq(&s.of, of)));
                if let Some(of) = after.filter(|_| begun.as_ref().is_none_or(|s| s.raster.is_some()) && r.turn.may(Job::Roadside)) {
                    self.next = Some(match begun {
                        Some(mut side) => { side.step(); side }
                        None => Side::begin(&of, map, streets, true, Before::Laid),
                    });
                } else {
                    self.next = begun;
                    if let Some(scan) = memory.due(f.log, time).filter(|_| r.turn.may(Job::Roadside)) { memory.prepare(f.log, scan); }
                }
            }
            let mut tick = self.faces.step(pose, f.time, f.seekable);
            if tick.is_none() || !self.shown.as_ref().is_some_and(|(of, k)| Rc::ptr_eq(of, &new) && *k == key) {
                let runs = |of: &Rc<Roadside>| {
                    let side = self.sides[slot(&self.sides, of).unwrap()].as_ref().unwrap();
                    faces(side.lines.iter().flatten(), key.low)
                };
                let resume = self.shown.as_ref().filter(|_| tick.is_some()).map(|(was, _)| was.origin);
                let before = || old.as_ref().map(|(old, _)| (old.origin, runs(old)));
                self.faces.change(resume, before, new.origin, runs(&new));
                // A seek or a paused map refresh has no advancing playhead.
                if resume.is_none() || !f.playing { tick = None; }
                let side = self.sides[slot(&self.sides, &new).unwrap()].as_ref().unwrap();
                r.built.carrying = side.lines.iter().flatten().flat_map(|line| (0..line.len()).filter(|&i| carries(&line[i])).map(|i| heading(line, i, &new.origin).0)).collect();
                self.shown = Some((new.clone(), key));
            }
            self.faces.advance(tick, u, f.seekable);
            let frame = place(&new.origin);
            let scene = |p: &EdgePoint| {
                let q = frame.transform_point3(Vec3::new(p.x as f32, 0., p.z as f32));
                Vec2::new(q.x, q.z)
            };
            let hills = r.lift.placement[0][3];
            let hills = if hills > 0. { r.scenery.geo(&f.log.route, f.poses, Some(&pose), f.time).map(|g| (g.enu_to_scene(r.hillside.anchor).inverse(), hills)) } else { None };
            let hold = |wall: &mut [EdgePoint]| if let Some((place, strength)) = hills {
                hold(wall, |p| {
                    let p = place.transform_point3(scene(p).extend(0.).xzy());
                    f64::from(r.hillside.land([p.x, p.y]) * strength)
                });
            };
            let posts = |out: &mut Strips, kind: Fence, run: &[EdgePoint], shown: f32| for ([a, b], along) in sections(run, [new.origin.east, -new.origin.north]) {
                out.measured(kind, [scene(&a), scene(&b)], 0.5 * (a.h + b.h) as f32, along as f32, shown);
            };
            let home = frame.inverse();
            let back = |p: Vec2| home.transform_point3(Vec3::new(p.x, 0., p.y)).xz();
            let mut groups: Vec<(f32, Vec<Vec<EdgePoint>>)> = vec![];
            for (face, mut now, shown) in self.faces.visible().flat_map(|(face, line, shown)| {
                off_car(line, scene, back).into_iter().map(move |now| (face, now, shown))
            }) {
                if !matches!(face, Face::Planting | Face::Edge) { r.rails.extend(now.iter().map(scene)); }
                let mut walls = |now| {
                    match groups.iter_mut().find(|g| g.0 == shown) {
                        Some(g) => g.1.push(now),
                        None => groups.push((shown, vec![now])),
                    }
                };
                match face {
                    Face::Solid => {
                        hold(&mut now);
                        walls(now);
                    }
                    Face::Wall | Face::Low => {
                        let wall: Vec<_> = now.iter().map(|p| EdgePoint { h: footing(p.h, p.tall), ..*p }).collect();
                        let tops: Vec<_> = now.iter().zip(&wall).map(|(p, foot)| (p.h > foot.h + 0.2, *p)).collect();
                        for run in tops.chunk_by(|a, b| a.0 && b.0).filter(|r| r.len() > 1) {
                            posts(&mut r.roadside, Fence::Fence, &run.iter().map(|p| p.1).collect::<Vec<_>>(), shown);
                        }
                        walls(wall);
                    }
                    Face::Fence => posts(&mut r.roadside, Fence::Fence, &now, shown),
                    Face::Edge => {}
                    Face::Rail => posts(&mut r.roadside, Fence::GuardRail, &now, shown),
                    // Its near half, from the edge inwards. The grove knows
                    // whether it is a hedge or the edge of a wood.
                    Face::Planting => for w in now.windows(2) {
                        let [a, b] = [scene(&w[0]), scene(&w[1])];
                        let inward = (b - a).normalize_or_zero().perp() * verge::SHRUB;
                        r.planting.push(([a + inward, b + inward], 0.5 * (w[0].h + w[1].h) as f32, shown));
                    },
                }
            }
            let fast = f.quality == Quality::Fast;
            groups.sort_by(|a, b| b.0.total_cmp(&a.0));
            for (opacity, walls) in groups {
                let parts = wall_parts(&walls, fast);
                let room = crate::analysis::barriers::capacity(fast) - self.instances.len();
                let check = f.seekable && r.recorded.is_some() && opacity >= 0.5;
                self.place(&parts[..parts.len().min(room)], frame, opacity, check.then_some(&mut r.plan_check));
            }
            // Without scans the car drives out of what it remembers.
            pose_at(&f.log.poses, time).is_some_and(|p| (new.origin.east - p.east).hypot(new.origin.north - p.north) < 20.)
        }

        /// Illustrative guard rails of one packet, or of the lane estimate.
        fn packet(&mut self, r: &mut Renderer, f: &Frame, section: Option<&Section>, mapped: bool) {
            let stream = &f.log.edges;
            let at = if let Some(s) = section {
                Some((Key::Section(s.revision), packet_frame(&relative(Some(&s.origin), f.pose.as_ref()))))
            } else {
                with_poses!(f.poses, p => packet(stream, p, f.time, f.pose.as_ref())).map(|(i, m)| (Key::Packet(i), m))
            };
            let Some((key, frame)) = at else { return };
            let key = (key, f.quality == Quality::Fast, mapped);
            let parts = match self.rails.take().filter(|(k, _)| *k == key) {
                Some((_, parts)) => parts,
                None => match (section, key.0) {
                    (Some(s), _) if mapped => guard_rail(crate::render::layers::lane_road::rails(s)),
                    (Some(s), _) => rail_parts(crate::render::layers::lane_road::rails(s), key.1),
                    (None, Key::Packet(i)) => {
                        // As of the packet, without the returns off road users.
                        let tracks = f.log.tracks.sample(stream.time(i)).map_or(&[][..], |j| f.log.tracks.items(j));
                        barrier_parts(&off_tracks(stream.items(i), tracks), key.1)
                    }
                    _ => vec![],
                }
            };
            if mapped {
                r.rails.extend(parts.iter().filter(|p| p.color == POST).map(|p| (frame * part_matrix(p)).w_axis).map(|p| Vec2::new(p.x, p.z)));
            }
            self.place(&parts, frame, 1., None);
            self.rails = Some((key, parts));
        }

        fn place(&mut self, parts: &[BoxPart], frame: Mat4, opacity: f32, mut check: Option<&mut crate::render::layers::ribbon::PlanCheck>) {
            self.instances.extend(parts.iter().map(|p| {
                let m = part_matrix(p);
                let model = frame * m;
                let mut instance = Instance::new(model).with_tint(p.color).faded(opacity);
                if matches!(p.color, WALL | CAP) {
                    // The roadside is north-up. Share a direction between
                    // face and cap even where the top is nearly horizontal.
                    let along = m.z_axis.truncate().xz().normalize_or_zero();
                    instance.lamps[1] = (along.x * along.x * 255.).round() as u8;
                    instance.lamps[3] = 255;
                }
                if p.color == WALL {
                    instance.lamps[0] = 255;
                    if let Some(check) = &mut check { check.panel(model); }
                }
                let top = m.w_axis.y + 0.5 * m.y_axis.y;
                instance.lamps[2] = (top * 255. / 8.).round() as u8;
                instance
            }));
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;
        use crate::analysis::barriers::{memory::test_roadside, outline::Outline};
        use crate::analysis::pose::test_pose;

        /// A paused recording's garden wall 5.5 m to the east and the kerb
        /// up to it, once each solution has put the map at rest that far off:
        /// a house right behind the wall and the kerb a metre before it.
        fn ends(solutions: &[f64]) -> Side {
            let wall = |north: i32| Lip { height: 1.4, sure: 1., tall: 0.6, at: Vec2::new(5.5, -0.5 * north as f32), ..Default::default() };
            let kerb = |north: i32| Lip { height: 0.14, kerb: 1., tall: 0., ..wall(north) };
            let line = (-20..=0).map(kerb).chain((1..=24).map(wall)).collect();
            let known = vec![0; verge::SIZE * verge::SIZE];
            let origin = test_pose(0., 0., 0., std::f64::consts::FRAC_PI_2, false);
            let of = Rc::new(test_roadside(origin, Outline { lines: vec![line], known, ..Default::default() }));
            let (mut built, mut laid, mut side) = (Built::default(), Laid::default(), None::<Side>);
            for (i, &off) in solutions.iter().enumerate() {
                let (front, before) = (5.6 + off, laid.moves);
                built.set(vec![vec![[front, 0.], [front + 9., 0.], [front + 9., 12.], [front, 12.]]], vec![]);
                laid.follow(Some((i as u64, Nudge::default())), None, &origin);
                let map = Map { built: &built, mapped: Some(&Mapped::default()) };
                let streets: Streets = &|_| Box::new(move |p| Some((p.x - 4.5 - off as f32).clamp(-4., 4.)));
                match &mut side {
                    Some(side) => side.retell(map, streets, laid.moves != before),
                    None => side.insert(Side::begin(&of, map, streets, false, Before::Laid)).finish(),
                }
            }
            side.unwrap()
        }

        #[test]
        fn a_measured_wall_stands_and_its_kerb_goes_on_alike_whatever_order_the_map_arrives_in() {
            let at_once = ends(&[0.]);
            assert_eq!(at_once.lines[0][0].iter().filter(|p| p.height > 1.).count(), 24);
            for solutions in [&[3.3, 0.][..], &[-0.2, 0.], &[-2., 3.3, 0.]] {
                let side = ends(solutions);
                assert!(side.lines == at_once.lines && side.mask == at_once.mask, "{solutions:?}");
            }
            // The map does count.
            assert!(ends(&[0., -0.2]).mask != at_once.mask);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::pose::{pose_at, test_pose};
    use crate::log::{model::Lists, ObsPoint};

    #[test]
    fn a_packet_stays_on_the_road_until_it_is_stale_or_the_poses_break() {
        let mut edges = Lists::default();
        edges.stage(ObsPoint { x: 12., y: 5., z: 0.8, color: 0 }).unwrap();
        edges.commit(1., ());
        let mut route: Vec<PoseSample> = (0..=60).map(|i| test_pose(i as f64 * 0.05, i as f64 * 0.5, 0., 0., i == 0)).collect();
        let get = |r: &[PoseSample], t| packet(&edges, r, t, pose_at(r, t).as_ref());
        let (i, m) = get(&route, 1.5).unwrap();
        assert!(i == 0 && (m.w_axis.z - 5.).abs() < 1e-5);
        assert!(get(&route, 0.9).is_none() && get(&route, 2.5).is_none());
        route[25].gap = true;
        assert!(get(&route, 1.2).is_some() && get(&route, 1.5).is_none());
    }

    #[test]
    fn a_house_front_is_no_wall_wherever_the_map_puts_it_within_reason() {
        // A house 12 m long, its front 6 m east of the origin and facing it.
        let mut built = Built::default();
        built.set(vec![vec![[6., -6.], [16., -6.], [16., 6.], [6., 6.]]], vec![]);
        let origin = test_pose(0., 0., 0., std::f64::consts::FRAC_PI_2, false);
        let wall = |x: f32, height: f32, from: i32, to: i32| (from * 2..=to * 2).map(|y| Lip { at: glam::Vec2::new(x, y as f32 * 0.5), height, sure: 1., tall: if height > 1.5 { 0.9 } else { 0. }, ..Default::default() }).collect::<Vec<_>>();
        let told = |mut line: Vec<Lip>| {
            let taken = built.taken(&line, &origin);
            open(&mut line, &taken);
            line
        };
        let left = |line: Vec<Lip>| told(line).iter().filter(|p| p.height > 0.25).count();
        for x in [4.5, 5.5, 6.5, 8.] { assert_eq!(left(wall(x, 2., -6, 6)), 0, "{x}"); }
        // The kerb before and after the house runs on along it.
        let mut street = wall(5.5, 2., -6, 6);
        let end = |from, to| wall(5.5, 0.14, from, to).into_iter().map(|p| Lip { kerb: 1., ..p }).collect::<Vec<_>>();
        street.splice(0..0, end(-12, -7));
        assert!(told(street.clone())[20..].iter().all(|p| p.kerb == 0. && p.sure == 1.));
        street.extend(end(7, 12));
        assert!(told(street).iter().all(|p| p.kerb == 1.));
        // A garden wall before it stays, even where the map puts the house
        // right on it. So does a tall one further off or past the corner.
        for x in [5., 5.9, 6.1, 9.] { assert_eq!(left(wall(x, 1.4, -6, 6)), 25); }
        assert_eq!(left(wall(3.5, 2., -6, 6)), 25);
        assert_eq!(left(wall(5.5, 2., -3, 20)), 25);
        // One that runs up to the front ends at its foot.
        let across = (-20..=12).map(|x| Lip { at: glam::Vec2::new(x as f32 * 0.5, 0.), height: 2., sure: 1., tall: 0.9, ..Default::default() }).collect();
        assert_eq!(left(across), 31);
    }

    #[test]
    fn a_tall_face_under_a_bridge_reaches_up_to_it() {
        // Its underside is 6 m up, across the road from 4 to 16 m north.
        let mut built = Built::default();
        built.set(vec![], vec![Soffit { corners: vec![[-8., 4.], [20., 5.], [20., 17.], [-8., 16.]], height: 6. }]);
        let origin = test_pose(0., 0., 0., std::f64::consts::FRAC_PI_2, false);
        let told = |height: f32, from: i32| {
            let mut line: Vec<_> = (from..60).map(|i| Lip { at: glam::Vec2::new(5., i as f32 * -0.5), height, ..Default::default() }).collect();
            built.carry(&mut line, &origin);
            line
        };
        let under = |line: &[Lip]| line.iter().filter(|p| p.face == Face::Solid && p.height == 6.).count();
        // Beyond both of its edges the wall goes on as high as it was.
        let wall = told(1.5, -20);
        assert_eq!(under(&wall), 24);
        assert!(wall.iter().filter(|p| p.at.y > -4. || p.at.y < -17.).all(|p| p.face == Face::Solid && p.height == 1.5));
        // Neither a guard rail nor a pillar.
        assert_eq!([under(&told(0.8, -20)), under(&told(1.5, 26))], [0; 2]);
        // Of one known in part, the rest up to both sides of the bridge, but
        // not into a road.
        let seen: Vec<_> = wall.iter().filter(|p| (-10.2..-5.8).contains(&p.at.y)).copied().collect();
        let ends = |road: fn(Vec2) -> bool| built.span(std::slice::from_ref(&seen), &origin, road).iter().map(|l| {
            assert!(l.iter().all(|p| p.height == 6. && p.face == Face::Solid));
            (l[0].at.y, l[l.len() - 1].at.y)
        }).collect::<Vec<_>>();
        assert_eq!(ends(|_| false), [(-4.5, -6.), (-10., -16.)]);
        assert_eq!(ends(|p| p.y < -13.), [(-4.5, -6.), (-10., -13.)]);
        assert!(built.span(&[wall], &origin, |_| false).is_empty());
        // Two known in part are one.
        let parts = [1.5, -5.5].map(|by| seen.iter().map(|p| Lip { at: p.at + Vec2::Y * by, ..*p }).collect::<Vec<_>>());
        let rest = built.span(&parts, &origin, |_| false);
        assert_eq!(rest.iter().map(|l| (l[0].at.y, l[l.len() - 1].at.y)).collect::<Vec<_>>(), [(-8.5, -11.5), (-15.5, -16.)]);
    }

    #[test]
    fn a_low_face_is_a_guard_rail_along_an_expressway() {
        let origin = test_pose(0., 1000., -500., 0., false);
        let roads = Mapped { expressways: vec![[[900., -492.], [1100., -492.]]], ..Default::default() };
        let told = |face: Face, line: fn(f32) -> glam::Vec2| {
            let mut line: Vec<_> = (0..40).map(|i| Lip { at: line(i as f32 * 0.5), height: [0.8, 0.7, 0.9][i % 3], face, ..Default::default() }).collect();
            roads.tell(&mut line, &origin);
            assert!(line.iter().all(|p| p.face == line[0].face && (p.height == 0.8 || p.face == Face::Wall)));
            line[0].face
        };
        for face in [Face::Low, Face::Planting, Face::Edge] { assert_eq!(told(face, |s| glam::Vec2::new(s, 0.)), Face::Rail); }
        assert_eq!(told(Face::Wall, |s| glam::Vec2::new(s, 0.)), Face::Wall);
        // Off to the side, and across below a flyover.
        for line in [|s| glam::Vec2::new(s, 9.), |s| glam::Vec2::new(0., s - 10.)] {
            assert_eq!([Face::Low, Face::Planting, Face::Rail].map(|face| told(face, line)), [Face::Wall, Face::Planting, Face::Rail]);
        }
    }

    #[test]
    fn the_map_says_what_a_face_is_and_the_roads_own_edge_is_none() {
        // Mapped a metre and a half off for the second half of 40 m.
        let origin = test_pose(0., 1000., -500., 0., false);
        let told = |kind: Option<Face>, face: Face, height: f32| {
            let map = Mapped { barriers: vec![(kind, [[1020., -498.5], [1060., -498.5]]), (Some(Face::Solid), [[1030., -520.], [1030., -480.]])], ..Default::default() };
            let mut line: Vec<_> = (0..80).map(|i| Lip { at: glam::Vec2::new(i as f32 * 0.5, 0.), height, face, ..Default::default() }).collect();
            map.tell(&mut line, &origin);
            [line[10], line[70]].map(|p| (p.face, p.height))
        };
        // Drawn taller than the returns only where it is known to be solid.
        assert_eq!(told(Some(Face::Solid), Face::Wall, 2.25), [(Face::Wall, 1.5), (Face::Solid, 2.25)]);
        assert_eq!(told(Some(Face::Fence), Face::Wall, 2.25), [(Face::Wall, 1.5), (Face::Fence, 1.5)]);
        assert_eq!(told(Some(Face::Solid), Face::Edge, 2.25), [(Face::Edge, 0.), (Face::Solid, 2.25)]);
        // A noise barrier comes from the map. What is low is in front of it.
        assert_eq!(told(None, Face::Wall, 2.25), [(Face::Wall, 1.5), (Face::Wall, 0.)]);
        assert_eq!(told(None, Face::Wall, 0.8), [(Face::Wall, 0.8); 2]);
    }

    #[test]
    fn what_stands_on_a_low_wall_starts_where_its_height_does() {
        for h in 0..=150 {
            let h = f64::from(h) * 0.01;
            let toe = footing(h, 0.35);
            assert!((h.min(0.32)..=h.min(0.5)).contains(&toe));
            assert!((0. ..=0.01001).contains(&(footing(h + 0.01, 0.35) - toe)));
            assert!((footing(h, 0.8) - h).abs() < 1e-6);
        }
        let post = EdgePoint::new(0., 0., 1.5);
        let wall = EdgePoint { z: 1., tall: 1., ..post };
        let blend = post.lerp(wall, 0.62);
        assert!((footing(blend.h, blend.tall) - 1.).abs() < 1e-6);
    }

    #[test]
    fn no_face_stands_in_the_car() {
        let run = |x: f32| (-8..=8).map(|z| EdgePoint::new(x.into(), z.into(), 1.)).collect::<Vec<_>>();
        let off = |x| off_car(run(x), |p| Vec2::new(p.x as f32, p.z as f32), |p| p);
        // Exactly at the end of a fade there is no run to place.
        assert!(off_car(vec![], |_| Vec2::ZERO, |p| p).is_empty());
        assert_eq!(off(2.), [run(2.)]);
        // Beside it, one that is a little off gives way.
        let near = off(1.);
        let within = |p: &EdgePoint| p.x.abs() < 1.2 && (-3.9..1.1).contains(&p.z);
        assert!(near.len() == 1 && near[0].len() == 17 && !near[0].iter().any(within), "{near:?}");
        // Right through it, only what is before and behind the car stands.
        let through = off(0.);
        assert!(through.len() == 2 && !through.iter().flatten().any(within), "{through:?}");
    }

    #[test]
    fn the_ground_and_wall_clear_the_same_rotated_car_but_a_kerb_stays_put() {
        let axle = Vec2::new(0.11, -0.09);
        for angle in [0., 0.7, -2.3] {
            let facing = Vec2::from_angle(angle);
            let side = facing.perp();
            let line = |height| (-2..=4).map(|i| Lip {
                at: axle + side * 0.9 + facing * i as f32, height, ..Default::default()
            }).collect::<Vec<_>>();
            let mut wall = line(1.2);
            let mut kerb = line(0.15);
            clear_bumpers(&mut wall, axle, facing);
            clear_bumpers(&mut kerb, axle, facing);
            for ((w, k), before) in wall.iter().zip(&kerb).zip(line(1.2)) {
                assert_eq!(k.at, before.at);
                assert!((w.at - before.at - side * 0.35).length() < 1e-5);
            }
        }
    }

    #[test]
    fn a_clear_wall_does_not_jump_when_split_at_a_fading_post() {
        for angle in [0., 0.7, -2.3] {
            let facing = Vec2::from_angle(angle);
            let side = facing.perp();
            let half = Vec2::new(1.25, 2.6);
            for sign in [-1., 1.] {
                for length in [1, 3, 12] {
                    let wall = |x| (0..=length).map(move |i| side * (sign * x) + facing * (1.3 + i as f32));
                    assert_eq!(stand_off(wall(1.6), facing, half), None);
                    let move_out = stand_off(wall(1.2), facing, half).unwrap();
                    assert!((move_out - side * (sign * 0.05)).length() < 1e-5);
                }
            }
        }
    }

    #[test]
    fn splitting_a_diagonal_at_the_bumper_cannot_push_one_panel_sideways() {
        let half = Vec2::new(1.25, 2.6);
        let facing = Vec2::Y;
        for side in [-1., 1.] {
            let n = Vec2::new(side * 0.92, 0.39).normalize();
            let along = Vec2::new(-side * n.y, n.x.abs());
            let corner = Vec2::new(side * half.x, half.y);
            for start in [-4., -1.5, -0.4] {
                let line = |gap| [start, 0., 1., 5.].into_iter().map(move |s| corner + along * s + n * gap);
                assert_eq!(stand_off(line(0.04), facing, half).unwrap_or_default(), Vec2::ZERO);
                let shift = stand_off(line(-0.06), facing, half).unwrap();
                assert!((shift - 0.06 * n).length() < 1e-5, "{shift:?}");
            }
        }
    }

    #[test]
    fn a_distant_bend_does_not_move_a_partial_wall_at_the_bumper() {
        let size = Vec2::new(1.25, 2.6);
        for side in [-1., 1.] {
            let corner = Vec2::new(side * size.x, size.y);
            let n = Vec2::new(side * 0.94, 0.34).normalize();
            let along = Vec2::new(-side * n.y, n.x.abs());
            // A fade splits the run just short of the closest point to
            // the centre of the car. The road bends farther up the street.
            for gap in [-0.03, 0.04] {
                let at = |s| corner + n * gap + along * s;
                let line = [at(-0.5), at(0.5), at(2.), at(11.) - n];
                let expect = n * (-gap).max(0.);
                let mut reverse = line;
                reverse.reverse();
                for points in [line, reverse] {
                    for angle in [0., 1.4] {
                        let turn = Vec2::from_angle(angle);
                        let shift = stand_off(points.iter().map(|p| turn.rotate(*p)), turn.rotate(Vec2::Y), size);
                        assert!((shift.unwrap_or_default() - turn.rotate(expect)).length() < 1e-5, "{shift:?}");
                    }
                }
            }
        }
    }

    #[test]
    fn a_wall_grazing_a_bumper_stays_straight_between_the_posts() {
        let point = |p: &EdgePoint| Vec2::new(p.x as f32, p.z as f32);
        let middle = Vec2::new(0., -1.4);
        // A slant across the front corner, with the closest approach
        // falling at a different spot between two posts at each step.
        for i in 0..=30 {
            let normal = Vec2::from_angle(-0.75 - i as f32 * 0.02);
            let along = normal.perp();
            let support = normal.abs().dot(Vec2::new(1.25, 2.6));
            let line = (-14..=14).map(|k| {
                let q = middle + normal * (support - 0.68) + along * (k as f32 + i as f32 / 30.);
                EdgePoint::new(q.x.into(), q.y.into(), 1.5)
            }).collect::<Vec<_>>();
            let drawn = off_car(line.clone(), point, |p| p);
            assert_eq!(drawn.len(), 1);
            assert_eq!(drawn[0].len(), line.len());
            for (p, before) in drawn[0].iter().zip(&line) {
                let distance = point(before).distance(middle);
                if distance <= 4. { assert!(((point(p) - middle).dot(normal) - support).abs() < 1e-5); }
                if distance >= 10. { assert_eq!(p, before); }
            }
        }
    }

    #[test]
    fn only_a_clipped_solid_wall_takes_its_height_from_the_land() {
        // Going south with the land in the west. It rises to 3 m at once.
        let mut wall: Vec<_> = (0..20).map(|z| EdgePoint::new(5., z.into(), 2.0)).collect();
        hold(&mut wall, |p| if p.x > 4. { 9. } else if p.z < 10. { 0. } else { 3. });
        assert!(wall[0].h == 2.0 && wall[12..].iter().all(|p| (p.h - 3.).abs() < 1e-9));
        assert!(wall.windows(2).all(|w| (0. ..0.351).contains(&(w[1].h - w[0].h))), "{wall:?}");
        // Adjacent to the same high land, an opening, an incoming
        // transition and a measured fence keep their actual profiles.
        for (p, h) in wall.iter_mut().zip([0., 0.02, 0.9, 1.5]) { p.h = h; }
        hold(&mut wall, |_| 4.);
        assert_eq!(wall[..4].iter().map(|p| p.h).collect::<Vec<_>>(), [0., 0.02, 0.9, 1.5]);
    }

    #[test]
    fn the_posts_of_a_rail_stand_still_while_it_grows() {
        let run = |from: f64, to: f64| {
            let n = (to - from).ceil() as usize;
            (0..=n).map(|i| from + (to - from) * i as f64 / n as f64).map(|s| EdgePoint::new(0.8 * s, -0.6 * s, 0.8)).collect::<Vec<_>>()
        };
        // Every post is a metre into its section, as the shader draws them.
        let posts = |from: f64, to: f64, origin: [f64; 2]| sections(&run(from, to), origin).into_iter().filter_map(|([a, b], along)| {
            let (length, at) = ((b.x - a.x).hypot(b.z - a.z), 1. - along);
            (at > 0. && at < length).then(|| [a.x + (b.x - a.x) * at / length + origin[0], a.z + (b.z - a.z) * at / length + origin[1]])
        }).collect::<Vec<_>>();
        let whole = posts(0., 40., [37.3, -812.9]);
        assert!((15..=17).contains(&whole.len()));
        // Three metres on, seen from another origin.
        let later = posts(-2.4, 41.3, [39.7, -814.7]);
        for p in &whole[1..whole.len() - 1] {
            assert!(later.iter().any(|q| (q[0] - p[0]).hypot(q[1] - p[1]) < 0.01), "{p:?}");
        }
        let covered: f64 = sections(&run(0., 40.), [0.3, 0.]).iter().map(|([a, b], _)| (b.x - a.x).hypot(b.z - a.z)).sum();
        assert!((covered - 40.).abs() < 1e-6);
    }
}
