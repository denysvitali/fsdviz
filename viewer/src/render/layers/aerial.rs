//! Aerial imagery on the ground (docs/scenery.md § Imagery): the
//! pure half, tested natively. The GPU layer is `aerial_gpu.rs`, the
//! shading `shaders/aerial.wgsl`.
//!
//! - [`plan`]: a quadtree from z16 down to z20 (Fast z18) by distance,
//!   nearest first. A leaf whose texture is missing draws the finest
//!   loaded ancestor's sub-square ([`uv_in`]).
//! - [`RoadMask`]: the driven path near the car (past and recorded future
//!   poses, else the ego lane ahead) and the perceived road's half-widths.
//!   Match the asphalt to the local photo without projecting parked cars
//!   or bridges onto the road. Feather in the photo beyond the shoulders.
//! - The roof photo ([`roof_block`]): the drawn tiles composited for the
//!   buildings' roofs and wall tint (orthophoto.rs).
//! - [`Pool`]: the GPU texture budget, LRU by bytes ([`POOL_BYTES`]).
pub mod frontage;
pub mod grid;

use crate::analysis::manoeuvre::manoeuvring;
use crate::analysis::pose::{with_poses, PoseSample, Poses};
use crate::analysis::route::{route_index, Pose};
use crate::analysis::world::DRIVEN_HALF_WIDTH;
use crate::log::model::Log;
use crate::render::quality::BROWSER_DETAIL;
use crate::scenery::tile::{imagery_source, mercator, Google, Source, TileId};
use std::collections::HashMap;
use std::hash::Hash;

/// Tiles are wanted this far from the car at most: where the haze real
/// scenery opens is complete (render/haze.rs). Imagery fades out well
/// before ([`distance_fade`]), so tile coverage never shows an edge.
pub const REACH: f64 = crate::render::haze::HAZE_END;
/// The coarsest tiles: always asked for, the fallback while finer ones load.
pub const BASE_ZOOM: u8 = 16;
/// The finest level asked for: SWISSIMAGE's and Google's z20 (~0.1 m per
/// pixel at 47° N); elsewhere Esri stops at z19 ([`imagery_source`]).
pub const MAX_ZOOM: u8 = 20;
/// Fast rendering stops two levels coarser.
pub const FAST_ZOOM: u8 = 18;
/// Tiles split while a texel is larger than this many screen pixels.
const SHARP: f64 = 1.0;
/// The sampler's anisotropy (aerial_gpu.rs).
pub const ANISOTROPY: f64 = 16.0;
/// Leaves drawn at most: the browser covers the car's surroundings at
/// screen resolution; the AP pane keeps the finest levels near the car
/// within its texture budget.
pub const MAX_LEAVES: usize = if BROWSER_DETAIL { 112 } else { 24 };

/// GPU texture budget: a 256² tile with mips is 341 KiB.
/// The AP pane shares the MCU with QtCar.
pub const POOL_BYTES: usize = if BROWSER_DETAIL { 80 << 20 } else { 16 << 20 };

/// Our road surface fades into the photo over this many metres past the
/// perceived lane edges (plus [`feather`]'s share of registration error).
pub const FEATHER: f64 = 3.0;
/// Our road surface fades into the photo between these distances from
/// the car: the far road is the photo's.
pub const SURFACE_FADE: [f64; 2] = [110.0, 205.0];
/// Seconds over which photo confidence eases in and out.
pub const EASE: f64 = 0.6;
/// Share of the radius where imagery starts and ends fading out.
pub const FADE: [f64; 2] = [0.5, 0.9];
/// Path points sent to the shader (aerial.wgsl `Aerial.points`).
pub const MAX_POINTS: usize = 48;
/// The path reaches this far behind and ahead of the car.
pub const PATH: f64 = 220.0;
/// Paved either side of the path while manoeuvring, metres.
const PAD: f64 = 2.8;
/// Pose samples walked from the car each way (50 Hz × 80 s).
const MAX_STEPS: usize = 4096;
/// Half-widths never exceed this (a wide motorway from its outer lane).
const MAX_HALF: f64 = 12.0;
/// Lane edges this far ahead and behind set the half-widths: lanes
/// curving off at a junction or roundabout don't widen the whole path.
const HALF_REACH: f32 = 20.0;

/// Tiles to draw around the car: the bases (z16, always asked first)
/// and the quadtree leaves, nearest first.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Plan {
    pub bases: Vec<TileId>,
    pub leaves: Vec<TileId>,
}

/// How finely the screen samples the ground: the camera's height above
/// it and horizontal distance from the car, and metres per screen pixel
/// per metre of distance (2·tan(fov/2) / drawn height in pixels).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct View {
    pub height: f64,
    pub offset: f64,
    pub per_metre: f64,
}

impl View {
    /// Metres per screen pixel on ground `d` metres from the car, at the
    /// nearest the camera can be to it: the texel size the GPU picks
    /// there, its 16× anisotropy taking up grazing views' stretch.
    pub fn pixel(&self, d: f64) -> f64 {
        let (ground, height) = ((d - self.offset).max(0.0), self.height.max(0.5));
        let length = ground.hypot(height);
        let stretch = length / height;
        length * self.per_metre * (stretch / ANISOTROPY).max(1.0)
    }
}

/// Metres from (lat, lon) to the nearest point of `tile`.
pub fn distance(lat: f64, lon: f64, tile: TileId) -> f64 {
    apart(mercator(lat, lon, 0), tile, tile.width_m())
}

/// The same from the car's place on the world (0..1) and the tile's width.
fn apart((cx, cy): (f64, f64), tile: TileId, width: f64) -> f64 {
    let n = f64::from(1u32 << tile.z);
    let (cx, cy) = (cx * n, cy * n);
    let (x, y) = (f64::from(tile.x), f64::from(tile.y));
    let ex = (x - cx).max(cx - (x + 1.0)).max(0.0);
    let ey = (y - cy).max(cy - (y + 1.0)).max(0.0);
    ex.hypot(ey) * width
}

/// The quadtree within `radius` metres (≤ [`REACH`]) at screen density:
/// best first, the tile whose texels are largest on screen splits until
/// a texel is about a pixel, the provider's finest level (≤ `max_zoom`)
/// or `max_leaves` is reached (the GPU layer passes [`MAX_LEAVES`]).
/// `google`: the routing in effect (`Scenery::google`).
pub fn plan(lat: f64, lon: f64, radius: f64, max_zoom: u8, google: Google, view: View, max_leaves: usize) -> Plan {
    let radius = radius.min(REACH);
    if radius <= 0.0 {
        return Plan::default();
    }
    let max_zoom = max_zoom.clamp(BASE_ZOOM, MAX_ZOOM);
    let bases = crate::scenery::tile::around(lat, lon, radius, BASE_ZOOM, 16);
    let car = mercator(lat, lon, 0);
    // (tile, distance, texel / pixel; 0 once final)
    let entry = |t: TileId, width: f64| {
        let d = apart(car, t, width);
        let need = if t.z < max_zoom { width / 256.0 / view.pixel(d) } else { 0.0 };
        (t, d, need)
    };
    let mut leaves = Vec::with_capacity(max_leaves.min(MAX_LEAVES));
    leaves.extend(bases.iter().map(|&t| entry(t, t.width_m())).filter(|e| e.1 <= radius).take(max_leaves));
    // Only at the finest level can a provider refuse a split.
    let everywhere = Source::Esri.max_zoom().min(Source::SwissImage.max_zoom()).min(Source::Google.max_zoom());
    // Each round splits a tile or marks it final: bounded by the cap.
    for _ in 0..max_leaves * 8 {
        let Some(i) = (0..leaves.len()).filter(|&i| leaves[i].2 > SHARP).max_by(|&a, &b| leaves[a].2.total_cmp(&leaves[b].2)) else { break };
        let t = leaves[i].0;
        let (x, y, z) = (t.x * 2, t.y * 2, t.z + 1);
        // Siblings in a row have the same latitude and ground width.
        let mut kids = [(t, 0., 0.); 4];
        let mut count = 0;
        for y in [y, y + 1] {
            let width = TileId { z, x, y }.width_m();
            for x in [x, x + 1] {
                let child = entry(TileId { z, x, y }, width);
                if child.1 <= radius {
                    kids[count] = child;
                    count += 1;
                }
            }
        }
        // No kids: rounding put all of them just past the radius.
        if count == 0 || leaves.len() - 1 + count > max_leaves
            || (z > everywhere && imagery_source(kids[0].0, google).max_zoom() < z)
        {
            leaves[i].2 = 0.0;
            continue;
        }
        leaves.swap_remove(i);
        leaves.extend_from_slice(&kids[..count]);
    }
    leaves.sort_by(|a, b| a.1.total_cmp(&b.1).then(b.0.z.cmp(&a.0.z)).then(a.0.cmp(&b.0)));
    Plan { bases, leaves: leaves.into_iter().map(|e| e.0).collect() }
}

/// `tile`'s square inside its ancestor `outer` as (u0, v0, u1, v1).
pub fn uv_in(tile: TileId, outer: TileId) -> [f32; 4] {
    let d = tile.z.saturating_sub(outer.z);
    let n = f64::from(1u32 << d);
    let (u, v) = (f64::from(tile.x - (outer.x << d)) / n, f64::from(tile.y - (outer.y << d)) / n);
    [u as f32, v as f32, (u + 1.0 / n) as f32, (v + 1.0 / n) as f32]
}

/// Metres over which our surface fades past the lane edges: [`FEATHER`]
/// plus a quarter of the registration's expected error 200 m out.
pub fn feather(error: f32) -> f64 {
    FEATHER + 0.25 * f64::from(error).clamp(0.0, 8.0)
}

/// How much of our road surface stays at `beyond` metres past the lane
/// edges and `distance` metres from the car (aerial.wgsl `fs_aerial`):
/// 1 on the lanes near the car, 0 past the feather or far ahead.
pub fn surface(beyond: f64, distance: f64, feather: f64) -> f64 {
    use crate::analysis::terrain::smoothstep;
    (1.0 - smoothstep(beyond, 0.0, feather)) * (1.0 - smoothstep(distance, SURFACE_FADE[0], SURFACE_FADE[1]))
}

/// How sure the photo's road is ours, 0..1 (before [`Ease`]): imagery
/// drawn around the car (`covered`), good registration, and where the
/// photo shows lane markings (`seen`, the road snap's evidence) the snap
/// locked on (`confidence`). Without markings (car parks, bare roads)
/// nothing contradicts the registration.
pub fn trust(quality: f32, covered: f32, seen: f64, confidence: f64) -> f64 {
    use crate::analysis::terrain::smoothstep;
    let registered = smoothstep(f64::from(quality), 0.5, 0.9) * f64::from(covered.clamp(0.0, 1.0));
    let locked = smoothstep(confidence, 0.1, 0.4);
    registered * (1.0 - seen.clamp(0.0, 1.0) * (1.0 - locked))
}

/// Wall-clock exponential easing towards a target (ms clock).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Ease {
    pub value: f64,
    at: Option<f64>,
}

impl Ease {
    /// Moves towards `target` at wall clock `now` (ms); true while moving.
    pub fn step(&mut self, target: f64, now: f64) -> bool {
        let dt = self.at.map_or(0.0, |at| ((now - at) / 1000.0).clamp(0.0, 0.5));
        self.at = Some(now);
        let before = self.value;
        self.value += (target - self.value) * (1.0 - (-dt / EASE).exp());
        if (target - self.value).abs() < 0.002 {
            self.value = target;
        }
        self.value != before || self.value != target
    }
}

/// Imagery opacity at `distance` metres from the car within `radius`
/// (aerial.wgsl `fs_aerial`): full to half the radius, gone at 90 %.
pub fn distance_fade(distance: f64, radius: f64) -> f64 {
    1.0 - crate::analysis::terrain::smoothstep(distance, radius * FADE[0], radius * FADE[1])
}

/// The road imagery must stay off: a path in the scene frame and the
/// half-widths left and right of it. Preserve the photo in unmarked
/// parking areas. At road speed a gap in lane packets keeps the driven lane.
#[derive(Clone, Debug, PartialEq)]
pub struct RoadMask {
    pub points: Vec<[f32; 2]>,
    /// Left, right of the direction of travel, metres.
    pub half: [f64; 2],
}

impl RoadMask {
    /// Distance beyond the road's edge at scene (x, z), as aerial.wgsl.
    pub fn beyond(&self, x: f32, z: f32) -> f64 {
        self.beyond_widths(x, z, self.half)
    }

    fn beyond_widths(&self, x: f32, z: f32, half: [f64; 2]) -> f64 {
        let mut best = f64::INFINITY;
        let mut side = 0;
        for w in self.points.windows(2) {
            let (a, b) = (glam::Vec2::from(w[0]), glam::Vec2::from(w[1]));
            let (ab, ap) = (b - a, glam::Vec2::new(x, z) - a);
            let t = (ap.dot(ab) / ab.length_squared().max(1e-6)).clamp(0.0, 1.0);
            // Compute a shared endpoint identically from either side.
            // At a change of direction, a one-ulp difference decides
            // which side of the street an entire patch of ground is on.
            let off = if t >= 1. { glam::Vec2::new(x, z) - b } else { ap - ab * t };
            let d = f64::from(off.length());
            let left = ab.perp_dot(ap) < 0.0;
            if d < best {
                best = d;
                side = usize::from(!left);
            }
        }
        best - half[side]
    }

    /// The mask at `time` for the car at `pose`.
    pub fn at(log: &Log, poses: Poses<'_>, pose: &PoseSample, time: f64) -> RoadMask {
        Self::along(log, time, || Self::route(log, poses, pose, time))
    }

    /// The mask at `time` about the [`Self::route`] there.
    pub fn along(log: &Log, time: f64, route: impl FnOnce() -> Vec<[f32; 2]>) -> RoadMask {
        let Some(half) = half_widths(log, time) else {
            return RoadMask { points: vec![], half: [0.0; 2] };
        };
        RoadMask { points: route(), half }
    }

    /// Manoeuvring (`still`), a pad along the driven path alone. It stays
    /// put on the ground, unlike the lanes guessed from there.
    pub fn settle(&mut self, still: f32, path: impl FnOnce() -> Vec<[f32; 2]>) {
        if still <= 0. { return; }
        if self.points.is_empty() {
            (self.points, self.half) = (path(), [PAD; 2]);
        }
        self.half = self.half.map(|h| h + (PAD - h) * f64::from(still));
    }

    /// The path from the car on, and from it back. Empty without lanes.
    pub fn split(&self) -> [Vec<[f32; 2]>; 2] {
        let car = self.points.iter().position(|p| p[1] <= 0.).unwrap_or(0);
        [self.points[car..].to_vec(), self.points.iter().take(car + 1).rev().copied().collect()]
    }

    /// Continue only the photo mask, never paint or the forecast. The
    /// observed spline must already follow the matched straight street.
    pub fn follow_street(&mut self, street: crate::scenery::street::Street) {
        self.half = street.half;
        let Some(&[x, z]) = self.points.last() else { return };
        if self.points.len() < MAX_POINTS && -z >= 15. && -z < street.straight && x.abs() < 1.2 {
            self.points.push([x, -street.straight.min(30. - z)]);
        }
    }

    /// Median road brightness from the aligned tiles. Sample five strips
    /// through the lanes. Blend the sunlit and shaded medians so neither
    /// an isolated car nor a few samples changing sides can cause a flash.
    pub fn asphalt(&self, field: &dyn crate::scenery::snap::Field) -> Option<f64> {
        let mut samples = Vec::with_capacity(205);
        let mut shade = Vec::new();
        for z in -24..=16 {
            let centre = self.points.windows(2).find_map(|w| {
                let [[x, a], [y, b]] = [w[0], w[1]];
                let t = (z as f32 - a) / (b - a);
                (0.0..=1.0).contains(&t).then_some(f64::from(x + t * (y - x)))
            });
            let Some(x) = centre else { continue };
            for i in 0..5 {
                let side = (f64::from(i) + 0.5) / 5.0 * (self.half[0] + self.half[1]) - self.half[0];
                if let Some(v) = field.luma(x + side, f64::from(z)) {
                    if (60.0..=190.0).contains(&v) {
                        samples.push(v);
                    } else if (8.0..60.0).contains(&v) {
                        shade.push(v);
                    }
                }
            }
        }
        let total = samples.len() + shade.len();
        if samples.len() < 40 && total < 80 {
            return None;
        }
        fn median(values: &mut [f64], floor: f64) -> f64 {
            if values.is_empty() { return floor; }
            let mid = values.len() / 2;
            values.select_nth_unstable_by(mid, f64::total_cmp).1.clamp(floor, 165.)
        }
        let shadow = crate::analysis::terrain::smoothstep(shade.len() as f64 / total as f64, 0.4, 0.8);
        let light = median(&mut samples, 95.);
        let srgb = (light + shadow * (median(&mut shade, 46.) - light)) / 255.;
        Some(((srgb + 0.055) / 1.055).powf(2.4))
    }

    /// About the driven path alone, which holds still.
    pub fn on_route(route: Vec<[f32; 2]>) -> Self {
        Self { points: route, half: [PAD; 2] }
    }

    /// The driven path is also useful for bridge crossings without lane data.
    pub fn route(log: &Log, poses: Poses<'_>, pose: &PoseSample, time: f64) -> Vec<[f32; 2]> {
        Self::route_within(PATH, log, poses, pose, time)
    }

    /// Up to `reach` metres each way.
    pub fn route_within(reach: f64, log: &Log, poses: Poses<'_>, pose: &PoseSample, time: f64) -> Vec<[f32; 2]> {
        let mut ahead = with_poses!(poses, route => path(route, pose, 1, reach));
        let behind = with_poses!(poses, route => path(route, pose, -1, reach));
        // Live has no future poses: the ego lane shows the road ahead.
        if ahead.last().is_none_or(|p| -p[1] < 40.0) && manoeuvring(log, time) < 0.5 {
            let lane = with_poses!(poses, route => ego_lane(log, route, pose, time));
            // The lane centre may sit beside the car. Ease the lateral
            // difference in to keep the kerb continuous at the join.
            let [start, end] = ahead.last().copied().unwrap_or_default();
            for [x, z] in lane.into_iter().flatten().filter(|p| p[1] < end - 1.0) {
                let blend = crate::analysis::terrain::smoothstep(f64::from(end - z), 0., 9.) as f32;
                ahead.push([start + (x - start) * blend, z]);
            }
        }
        let mut points: Vec<[f32; 2]> = behind.into_iter().rev().collect();
        points.push([0.0, 0.0]);
        points.extend(ahead);
        if points.len() < 2 {
            points.push([0.0, -1.0]);
        }
        simplify(points)
    }
}

/// Scene-frame (x, z) of poses from the car's run within `reach`
/// metres, walking `dir` (+1 ahead, −1 behind), nearest first.
fn path<P: Pose>(route: &[P], pose: &PoseSample, dir: i64, reach: f64) -> Vec<[f32; 2]> {
    // A replay can already have several reports beyond the displayed
    // pose. Putting them behind the car then joining back to (0, 0)
    // folds the path over and reverses left and right at its tip.
    let Some(i) = route_index(route, pose.time) else { return vec![] };
    let (s, c) = pose.heading.sin_cos();
    let mut out = vec![];
    let mut j = i as i64 + i64::from(dir > 0);
    for _ in 0..MAX_STEPS {
        let Some(p) = usize::try_from(j).ok().and_then(|j| route.get(j)) else { break };
        // A gap starts a new run: it ends the path either way.
        let next_gap = if dir > 0 { p.gap() } else { route.get(j as usize + 1).is_some_and(|q| q.gap()) && j as usize != i };
        if next_gap || (p.meters() - pose.meters).abs() > reach {
            break;
        }
        // The distance correction can also move the split a packet
        // either way. Leave the shared origin to the caller.
        if (p.meters() - pose.meters) * dir as f64 > 0.01 {
            let (e, n) = (p.east() - pose.east, p.north() - pose.north);
            out.push([(e * s - n * c) as f32, (-e * c - n * s) as f32]);
        }
        j += dir;
    }
    out
}

/// A dropped lane packet must not cut the ground off at the bumper.
/// Carry only the last 0.4 s of centreline, in the current pose frame.
fn ego_lane<P: Pose>(log: &Log, route: &[P], pose: &PoseSample, time: f64) -> Option<Vec<[f32; 2]>> {
    use crate::analysis::pose::{crosses_pose_gap, interpolate, relative, Relative};
    let packets = &log.lanes.packets;
    let i = packets.sample(time)?;
    let (j, ego) = (i.saturating_sub(12)..=i).rev()
        .take_while(|&j| j == i || time - packets.time(j) <= 0.4)
        .find_map(|j| packets.items(j).iter().find(|l| l.ego).map(|lane| (j, lane)))?;
    let r = if i == j {
        Relative::default()
    } else {
        let t = packets.time(j);
        if crosses_pose_gap(route, route_index(route, t), route_index(route, time)) {
            return None;
        }
        relative(Some(&interpolate(route, t)?), Some(pose))
    };
    Some(super::road_wear::curve(log.lanes.lines(ego)[0]).into_iter()
        .map(|[x, z]| [(x * r.c + z * r.s + r.dx) as f32, (z * r.c - x * r.s + r.dz) as f32])
        .filter(|p| p[1] < 0.).collect())
}

/// A registration hint only, never a lane to draw while parking.
pub(super) fn straight_exit(log: &Log, pose: &PoseSample, time: f64, held: f64, survey: impl FnOnce() -> crate::scenery::street::Survey) -> Option<crate::scenery::street::Street> {
    if !(10. ..18.).contains(log.speed.sample(time)?) || log.engaged.index_at(time).is_none_or(|i| *log.engaged.value(i) != 1) { return None; }
    let (_, plan) = crate::analysis::forecast::current_forecast(log, time)?;
    let section = crate::scenery::section::Section::at(log, time)?;
    let half = street_widths(log, time)?;
    let mut trace = path(&log.poses, pose, -1, 12.);
    trace.reverse();
    trace.push([0., 0.]);
    trace.extend(ego_lane(log, &log.poses, pose, time)?);
    survey().straight_exit(section, half, &trace, plan, held as f32)
}

/// Offsets from the driven path where the viewer already draws lane
/// paint. Reserve even the gaps of dashes, since photo phases differ.
pub fn painted_offsets(log: &Log, time: f64) -> [[f32; 4]; 2] {
    let mut offsets = [[1000.; 4]; 2];
    let Some(i) = log.lanes.packets.sample(time) else { return offsets };
    let mut n = 0;
    for lane in log.lanes.packets.items(i) {
        for (line, style) in log.lanes.lines(lane)[1..].iter().zip(lane.styles) {
            if crate::log::Lane::paint(style).is_none() {
                continue;
            }
            let Some(p) = line.iter().min_by(|a, b| a.x.abs().total_cmp(&b.x.abs())) else { continue };
            if offsets.iter().flatten().any(|x| (*x + p.y).abs() < 0.5) {
                continue;
            }
            offsets[n / 4][n % 4] = -p.y;
            n += 1;
            if n == 8 {
                return offsets;
            }
        }
    }
    offsets
}

/// In town, only restore photo paint at a missing divider confirmed by
/// the opposite edge of an adjacent lane. This excludes kerbs and bays.
pub fn shared_divider(log: &Log, time: f64) -> Option<f32> {
    use crate::log::Lane;
    let lanes = log.lanes.packets.items(log.lanes.packets.sample(time)?);
    let ego = lanes.iter().find(|l| l.ego)?;
    let edge = |lane: &Lane, side: usize| {
        let p = log.lanes.lines(lane)[1 + side].iter().min_by(|a, b| a.x.abs().total_cmp(&b.x.abs()))?;
        (p.x.abs() <= 8. && Lane::paint(lane.styles[side]).is_none()).then_some(-p.y)
    };
    (0..2).find_map(|side| {
        let x = edge(ego, side)?;
        let other = lanes.iter().filter(|l| !l.ego).filter_map(|l| edge(l, 1 - side)).find(|y| (x - y).abs() < 0.45)?;
        Some((x + other) * 0.5)
    })
}

/// Street registration needs the local cross section. A lane 20 m up
/// a bend or a turn pocket left behind must not shift the street centre.
pub fn street_widths(log: &Log, time: f64) -> Option<[f64; 2]> {
    let mut half = [DRIVEN_HALF_WIDTH; 2];
    let mut observed = false;
    for t in [time, time - 0.3, time - 0.6] {
        let Some(i) = log.lanes.packets.sample(t) else { continue };
        for lane in log.lanes.packets.items(i) {
            for edge in &log.lanes.lines(lane)[1..] {
                let Some(p) = edge.iter().min_by(|a, b| a.x.abs().total_cmp(&b.x.abs())) else { continue };
                if p.x.abs() <= 8. {
                    half[0] = half[0].max(f64::from(p.y));
                    half[1] = half[1].max(f64::from(-p.y));
                    observed = true;
                }
            }
        }
    }
    if !observed {
        return None;
    }
    Some(recent_traffic(log, time, half))
}

fn recent_traffic(log: &Log, time: f64, mut half: [f64; 2]) -> [f64; 2] {
    // APE can drop an outer lane on a bend. Keep its width while
    // oncoming traffic has recently crossed the car's cross section.
    let mut lanes = [Vec::new(), Vec::new()];
    for k in 0..=18 {
        let t = time - f64::from(k) * 0.25;
        let Some(i) = log.tracks.sample(t) else { continue };
        let speed = log.speed.sample(t).copied().map(f64::from);
        let yaw = log.motion.sample(t).map(|m| f64::from(m.yaw_rate));
        let mut outer = [None; 2];
        for car in log.tracks.items(i).iter().take(64) {
            if car.x.abs() > 10. || car.yaw.cos() > -0.94 || !(2.4..=7.5).contains(&car.y.abs())
                || !super::lane_road::vehicle(car)
            {
                continue;
            }
            let motion = crate::analysis::velocity::velocity(car, speed, yaw);
            if motion.speed.is_some_and(|kmh| kmh > 6.) {
                let slot = &mut outer[usize::from(car.y < 0.)];
                if slot.is_none_or(|(_, y)| car.y.abs() > y) {
                    *slot = Some((car.x, car.y.abs()));
                }
            }
        }
        for (row, car) in lanes.iter_mut().zip(outer) {
            row.extend(car);
        }
    }
    for (width, row) in half.iter_mut().zip(lanes) {
        crate::scenery::street::widen(width, &row, 5.);
    }
    half
}

/// Perceived road half-widths (left, right) from the lane edges within
/// [`HALF_REACH`] of the car over the last two seconds, at least the driven lane;
/// None without lanes at parking speed.
pub(super) fn half_widths(log: &Log, time: f64) -> Option<[f64; 2]> {
    let mut half: Option<[f64; 2]> = None;
    for t in [time, time - 1.0, time - 2.0] {
        let Some(i) = log.lanes.packets.sample(t) else { continue };
        for lane in log.lanes.packets.items(i) {
            for p in log.lanes.lines(lane)[1..].iter().flat_map(|l| l.iter()).filter(|p| p.x.abs() <= HALF_REACH) {
                let h = half.get_or_insert([DRIVEN_HALF_WIDTH; 2]);
                h[0] = h[0].max(f64::from(p.y));
                h[1] = h[1].max(f64::from(-p.y));
            }
        }
    }
    half.map(|h| h.map(|v| v.min(MAX_HALF)))
        .or_else(|| log.speed.sample(time).is_some_and(|&v| v > 20.0).then_some([DRIVEN_HALF_WIDTH; 2]))
}

/// Ramer–Douglas–Peucker down to [`MAX_POINTS`], loosening the tolerance
/// from 0.12 m until the path fits (then plain decimation).
fn simplify(points: Vec<[f32; 2]>) -> Vec<[f32; 2]> {
    let mut tolerance = 0.12;
    for _ in 0..8 {
        if points.len() <= MAX_POINTS {
            break;
        }
        let mut keep = vec![false; points.len()];
        keep[0] = true;
        keep[points.len() - 1] = true;
        rdp(&points, 0, points.len() - 1, tolerance, &mut keep);
        let kept: Vec<_> = points.iter().zip(&keep).filter(|(_, k)| **k).map(|(p, _)| *p).collect();
        if kept.len() <= MAX_POINTS {
            return kept;
        }
        tolerance *= 2.0;
    }
    if points.len() <= MAX_POINTS {
        return points;
    }
    let step = points.len().div_ceil(MAX_POINTS - 1);
    let mut out: Vec<_> = points.iter().step_by(step).copied().collect();
    out.push(*points.last().unwrap());
    out.truncate(MAX_POINTS);
    out
}

fn rdp(points: &[[f32; 2]], a: usize, b: usize, tolerance: f32, keep: &mut [bool]) {
    // Explicit stack: a path is a few thousand points at most.
    let mut stack = vec![(a, b)];
    while let Some((a, b)) = stack.pop() {
        if b <= a + 1 {
            continue;
        }
        let (pa, pb) = (glam::Vec2::from(points[a]), glam::Vec2::from(points[b]));
        let ab = pb - pa;
        let (mut worst, mut at) = (0.0, a);
        for (k, p) in points.iter().enumerate().take(b).skip(a + 1) {
            let ap = glam::Vec2::from(*p) - pa;
            let t = (ap.dot(ab) / ab.length_squared().max(1e-6)).clamp(0.0, 1.0);
            let d = (ap - ab * t).length();
            if d > worst {
                (worst, at) = (d, k);
            }
        }
        if worst > tolerance {
            keep[at] = true;
            stack.push((a, at));
            stack.push((at, b));
        }
    }
}

/// Textures by key within a byte budget, least recently used out first.
/// Entries used this frame are never evicted.
pub struct Pool<K, V> {
    cap: usize,
    bytes: usize,
    entries: HashMap<K, (V, usize, u64)>,
    frame: u64,
}

impl<K: Copy + Eq + Hash, V> Pool<K, V> {
    pub fn new(cap: usize) -> Self {
        Pool { cap, bytes: 0, entries: HashMap::new(), frame: 1 }
    }

    /// Starts a frame: entries touched from now on are pinned.
    pub fn next_frame(&mut self) {
        self.frame += 1;
    }

    pub fn bytes(&self) -> usize {
        self.bytes
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    pub fn contains(&self, key: &K) -> bool {
        self.entries.contains_key(key)
    }

    /// The value, marked used this frame.
    pub fn get(&mut self, key: &K) -> Option<&V> {
        let frame = self.frame;
        self.entries.get_mut(key).map(|e| {
            e.2 = frame;
            &e.0
        })
    }

    pub fn values_mut(&mut self) -> impl Iterator<Item = &mut V> {
        self.entries.values_mut().map(|e| &mut e.0)
    }

    /// Evicts unpinned entries, oldest first, until `bytes` more fit.
    /// False when they can't.
    pub fn make_room(&mut self, bytes: usize) -> bool {
        while self.bytes + bytes > self.cap {
            let oldest = self.entries.iter().filter(|(_, e)| e.2 < self.frame).min_by_key(|(_, e)| e.2).map(|(k, _)| *k);
            let Some(key) = oldest else { return false };
            if let Some((_, b, _)) = self.entries.remove(&key) {
                self.bytes -= b;
            }
        }
        true
    }

    /// Adds `value` (pinned this frame) if it fits after eviction.
    pub fn insert(&mut self, key: K, value: V, bytes: usize) -> bool {
        if let Some((_, b, _)) = self.entries.remove(&key) {
            self.bytes -= b;
        }
        if !self.make_room(bytes) {
            return false;
        }
        self.bytes += bytes;
        self.entries.insert(key, (value, bytes, self.frame));
        true
    }

    pub fn clear(&mut self) {
        self.entries.clear();
        self.bytes = 0;
    }
}

/// GPU bytes of an RGBA8 texture with a full mip chain.
pub const fn texture_bytes(width: u32, height: u32) -> usize {
    (width as usize * height as usize * 4) * 4 / 3
}

/// A roof photo level (orthophoto.rs): `tiles`×`tiles` tiles (odd) of
/// `zoom` centred on the car's.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RoofLevel {
    pub zoom: u8,
    pub tiles: u32,
}

impl RoofLevel {
    /// The centre tile of the block for the car at (lat, lon).
    pub fn block(self, lat: f64, lon: f64) -> TileId {
        let (x, y) = mercator(lat, lon, self.zoom);
        let (h, n) = (f64::from(self.tiles / 2), f64::from((1u32 << self.zoom) - 1 - self.tiles / 2));
        TileId { z: self.zoom, x: x.floor().clamp(h, n) as u32, y: y.floor().clamp(h, n) as u32 }
    }

    /// `tile`'s square in the block around `block` as clip-space
    /// (x0, y0, x1, y1), north up.
    pub fn rect(self, block: TileId, tile: TileId) -> [f32; 4] {
        let scale = 2f64.powi(i32::from(block.z) - i32::from(tile.z));
        let (n, h) = (f64::from(self.tiles), f64::from(self.tiles / 2));
        let (x0, y0) = (f64::from(block.x) - h, f64::from(block.y) - h);
        let to = |x: u32, y: u32| ((f64::from(x) * scale - x0) / n * 2.0 - 1.0, 1.0 - (f64::from(y) * scale - y0) / n * 2.0);
        let (a, b) = (to(tile.x, tile.y), to(tile.x + 1, tile.y + 1));
        [a.0 as f32, a.1 as f32, b.0 as f32, b.1 as f32]
    }

    /// The block's NW, NE and SW corners as (lat, lon).
    pub fn corners(self, block: TileId) -> [(f64, f64); 3] {
        let h = i64::from(self.tiles / 2);
        let at = |dx: i64, dy: i64, u: f64, v: f64| TileId { x: (i64::from(block.x) + dx) as u32, y: (i64::from(block.y) + dy) as u32, ..block }.lat_lon(u, v);
        [at(-h, -h, 0.0, 0.0), at(h, -h, 1.0, 0.0), at(-h, h, 0.0, 1.0)]
    }
}

/// The affine map from scene (x, z) to texture uv for a square whose NW,
/// NE and SW corners land at scene `o`, `e`, `s` and show uv rectangle
/// `uv` (u0, v0, u1, v1): (origin, [du/dx, du/dz, dv/dx, dv/dz], uv0).
pub fn uv_affine(o: [f64; 2], e: [f64; 2], s: [f64; 2], uv: [f64; 4]) -> Option<([f64; 2], [f64; 4], [f64; 2])> {
    let (ax, az, bx, bz) = (e[0] - o[0], e[1] - o[1], s[0] - o[0], s[1] - o[1]);
    let det = ax * bz - az * bx;
    if det.abs() < 1e-9 {
        return None;
    }
    // (dx, dz) = i·a + j·b; u = u0 + i·du, v = v0 + j·dv.
    let (du, dv) = (uv[2] - uv[0], uv[3] - uv[1]);
    Some((o, [bz / det * du, -bx / det * du, -az / det * dv, ax / det * dv], [uv[0], uv[1]]))
}

/// Esri's credit for the AP pane, which has no Layers panel.
pub const ESRI_CREDIT: &str = "ESRI VANTOR EARTHSTAR GEOGRAPHICS";

/// Triangles (pixel coordinates, y down, origin at the text's top left)
/// spelling `text` in the shared stroke lettering, `height` pixels tall.
pub fn credit_triangles(text: &str, height: f32) -> (Vec<[f32; 2]>, f32) {
    use super::lettering::glyph;
    let (w, gap, stroke) = (height * 50.0 / 82.0, height * 0.32, (height * 0.14).max(1.0));
    let mut out = vec![];
    let mut quad = |a: glam::Vec2, b: glam::Vec2| {
        let d = (b - a).normalize_or(glam::Vec2::X);
        let (along, side) = (d * stroke * 0.5, d.perp() * stroke * 0.5);
        let [p, q, r, s] = [a - along - side, b + along - side, b + along + side, a - along + side];
        out.extend([p, q, r, p, r, s].map(|v| v.to_array()));
    };
    let mut x = 0.0;
    for c in text.chars() {
        if let Some(strokes) = glyph(c) {
            for line in strokes {
                let to = |[gx, gy]: [u8; 2]| glam::Vec2::new(x + f32::from(gx) * w / 50.0, f32::from(gy) * height / 82.0);
                for seg in line.windows(2) {
                    quad(to(seg[0]), to(seg[1]));
                }
            }
        }
        x += w + gap;
    }
    (out, (x - gap).max(0.0))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::pose::test_pose;

    const ZURICH: (f64, f64) = (0.826_885, 0.149_081); // 47.377° N, 8.5417° E

    /// The phone's Car view: 6 m behind, 2.5 m up, 62° over 1624 px.
    const CAR: View = View { height: 2.5, offset: 6.0, per_metre: 0.000_74 };

    fn disjoint(p: &Plan) -> bool {
        p.leaves.iter().enumerate().all(|(i, a)| p.leaves[i + 1..].iter().all(|b| a != b && a.ancestor(a.z.min(b.z)) != b.ancestor(a.z.min(b.z))))
    }

    #[test]
    fn a_tile_right_at_the_radius_has_no_nearer_children() {
        // Rounding can place all four children just past a radius that
        // still reaches their parent.
        let view = View { height: 2.0, offset: 0.0, per_metre: 0.0001 };
        for i in 0..4000 {
            let (lat, lon) = (ZURICH.0 + f64::from(i) * 2.4e-7, ZURICH.1 + f64::from(i) * 3.7e-7);
            for base in crate::scenery::tile::around(lat, lon, REACH, BASE_ZOOM, 16) {
                let radius = distance(lat, lon, base);
                plan(lat, lon, radius, MAX_ZOOM, Google::Off, view, MAX_LEAVES);
            }
        }
    }

    #[test]
    fn plan_follows_screen_density_and_never_overlaps() {
        let (lat, lon) = ZURICH;
        let p = plan(lat, lon, 700.0, MAX_ZOOM, Google::Off, CAR, 128);
        assert!(!p.bases.is_empty() && p.bases.iter().all(|t| t.z == BASE_ZOOM));
        assert!(p.leaves.len() <= 128 && p.leaves.len() >= 10, "{}", p.leaves.len());
        // SWISSIMAGE's finest under the car, coarser further out.
        assert_eq!(p.leaves[0], TileId::containing(lat, lon, MAX_ZOOM));
        for t in &p.leaves {
            let d = distance(lat, lon, *t);
            assert!(d <= REACH, "{t:?} at {d}");
            if d < 20.0 {
                assert_eq!(t.z, MAX_ZOOM, "{t:?} at {d} m");
            }
            if d > 250.0 {
                assert!(t.z <= 18, "{t:?} at {d} m");
            }
        }
        assert!(disjoint(&p));
        let distances: Vec<f64> = p.leaves.iter().map(|t| distance(lat, lon, *t)).collect();
        assert!(distances.windows(2).all(|w| w[0] <= w[1]));
        // Fast and a high top-down camera stay coarser.
        let fast = plan(lat, lon, 700.0, FAST_ZOOM, Google::Off, CAR, 128);
        assert!(fast.leaves.iter().all(|t| t.z <= FAST_ZOOM) && fast.leaves.len() < p.leaves.len());
        let high = plan(lat, lon, 700.0, MAX_ZOOM, Google::Off, View { height: 400.0, offset: 0.0, per_metre: 0.0015 }, 128);
        assert!(high.leaves.iter().all(|t| t.z <= 18), "{:?}", high.leaves[0]);
        assert_eq!(plan(lat, lon, 0.0, MAX_ZOOM, Google::Off, CAR, 128), Plan::default());
    }

    #[test]
    fn a_small_budget_keeps_the_finest_tiles_near_the_car() {
        let (lat, lon) = ZURICH;
        let p = plan(lat, lon, 320.0, MAX_ZOOM, Google::Off, CAR, 24);
        assert!(p.leaves.len() <= 24 && disjoint(&p));
        assert!(p.leaves[0].z >= 19, "{:?}", p.leaves[0]);
        // Outside Switzerland Esri stops at z19.
        let paris = (48.8566_f64.to_radians(), 2.3522_f64.to_radians());
        let q = plan(paris.0, paris.1, 320.0, MAX_ZOOM, Google::Off, CAR, 128);
        assert!(q.leaves.iter().all(|t| t.z <= 19) && q.leaves[0].z == 19);
        // Google goes one finer.
        let g = plan(paris.0, paris.1, 320.0, MAX_ZOOM, Google::On, CAR, 128);
        assert_eq!(g.leaves[0].z, 20);
    }

    #[test]
    fn fallback_uv_selects_the_quadrant() {
        let t = TileId { z: 18, x: 4 * 100 + 3, y: 4 * 50 + 1 };
        assert_eq!(uv_in(t, t.ancestor(16)), [0.75, 0.25, 1.0, 0.5]);
        assert_eq!(uv_in(t, t), [0.0, 0.0, 1.0, 1.0]);
    }

    #[test]
    fn our_asphalt_blends_into_the_photo() {
        let f = feather(0.0);
        // The whole lane stays clear, even at the bridge ahead.
        assert_eq!(surface(0.0, 100.0, f), 1.0);
        assert_eq!(surface(-1.0, 10.0, f), 1.0);
        // Past the feather or far ahead: the photo alone, never a gap.
        assert_eq!(surface(f, 10.0, f), 0.0);
        assert_eq!(surface(-1.0, SURFACE_FADE[1], f), 0.0);
        let mid = surface(f / 2.0, 10.0, f);
        assert!(mid > 0.3 && mid < 0.7, "{mid}");
        // Registration error widens the feather, but boundedly.
        assert!(feather(4.0) > f && feather(100.0) == feather(8.0) && feather(8.0) <= FEATHER + 2.0);
        let mask = RoadMask { points: vec![[0.0, 10.0], [0.0, -100.0]], half: [8.0, 2.0] };
        assert_eq!(mask.beyond(-10.0, 0.0), 2.0); // left of travel (−Z)
        assert_eq!(mask.beyond(10.0, 0.0), 8.0);
        assert!(mask.beyond(0.0, -50.0) < 0.0);
    }

    #[test]
    fn the_roof_photo_places_tiles_and_maps_the_scene() {
        let level = RoofLevel { zoom: 17, tiles: 3 };
        let block = level.block(47.3769_f64.to_radians(), 8.5417_f64.to_radians());
        assert_eq!(block, TileId::containing(47.3769_f64.to_radians(), 8.5417_f64.to_radians(), 17));
        // The block itself spans the middle third, its corner tiles the corners.
        let [x0, y0, x1, y1] = level.rect(block, block);
        assert!((x0 + 1.0 / 3.0).abs() < 1e-6 && (x1 - 1.0 / 3.0).abs() < 1e-6 && (y0 - 1.0 / 3.0).abs() < 1e-6 && (y1 + 1.0 / 3.0).abs() < 1e-6);
        let nw = TileId { x: block.x - 1, y: block.y - 1, ..block };
        assert_eq!(&level.rect(block, nw)[..2], &[-1.0, 1.0]);
        // A finer leaf is a quarter of its parent; a coarser one twice as wide.
        let child = TileId { z: 18, x: block.x * 2 + 1, y: block.y * 2 };
        let r = level.rect(block, child);
        assert!((r[2] - r[0] - 1.0 / 3.0).abs() < 1e-6 && (r[0] - 0.0).abs() < 1e-6);
        let parent = block.ancestor(16);
        let p = level.rect(block, parent);
        assert!((p[2] - p[0] - 4.0 / 3.0).abs() < 1e-6);
        // Five wide: the block tile is the middle fifth.
        let five = RoofLevel { zoom: 17, tiles: 5 };
        let m = five.rect(block, block);
        assert!((m[0] + 0.2).abs() < 1e-6 && (m[2] - 0.2).abs() < 1e-6);
        // Corners: north-west first, east and south of it.
        let [o, e, s] = level.corners(block);
        assert!(e.1 > o.1 && (e.0 - o.0).abs() < 1e-9 && s.0 < o.0 && (s.1 - o.1).abs() < 1e-9);
        let [o5, e5, _] = five.corners(block);
        assert!(((e5.1 - o5.1) / (e.1 - o.1) - 5.0 / 3.0).abs() < 1e-9);
        // A square rotated 90° and shifted: corners map to uv corners.
        let (origin, m, uv0) = uv_affine([10.0, 0.0], [10.0, -4.0], [14.0, 0.0], [0.0, 0.0, 1.0, 1.0]).unwrap();
        let uv = |x: f64, z: f64| (uv0[0] + m[0] * (x - origin[0]) + m[1] * (z - origin[1]), uv0[1] + m[2] * (x - origin[0]) + m[3] * (z - origin[1]));
        assert_eq!(uv(10.0, 0.0), (0.0, 0.0));
        assert_eq!(uv(10.0, -4.0), (1.0, 0.0));
        assert_eq!(uv(14.0, 0.0), (0.0, 1.0));
        assert_eq!(uv(12.0, -2.0), (0.5, 0.5));
        assert!(uv_affine([0.0; 2], [1.0, 0.0], [2.0, 0.0], [0.0, 0.0, 1.0, 1.0]).is_none());
    }

    #[test]
    fn photo_confidence_requires_alignment_when_paint_is_visible() {
        // Good registration, imagery drawn, no markings to check: sure.
        assert_eq!(trust(1.0, 1.0, 0.0, 0.0), 1.0);
        // Poor registration or no imagery yet: our asphalt.
        assert_eq!(trust(0.4, 1.0, 0.0, 0.0), 0.0);
        assert_eq!(trust(1.0, 0.0, 0.0, 0.0), 0.0);
        // Markings in the photo: only once the snap locked on.
        assert_eq!(trust(1.0, 1.0, 1.0, 0.0), 0.0);
        assert_eq!(trust(1.0, 1.0, 1.0, 0.5), 1.0);
        assert!(trust(1.0, 1.0, 0.5, 0.0) > 0.4 && trust(1.0, 1.0, 0.5, 0.0) < 0.6);
    }

    #[test]
    fn photo_confidence_eases_without_popping() {
        let mut e = Ease::default();
        assert!(!e.step(0.0, 0.0));
        assert!(e.step(1.0, 16.0));
        // One frame moves a little; a second most of the way.
        assert!(e.value > 0.0 && e.value < 0.05, "{e:?}");
        let mut now = 16.0;
        while now < 1000.0 {
            now += 16.0;
            e.step(1.0, now);
        }
        assert!(e.value > 0.75 && e.value < 1.0, "{e:?}");
        // A long stall moves at most half a second's worth.
        let mut f = Ease::default();
        f.step(0.0, 0.0);
        f.step(1.0, 60_000.0);
        assert!(f.value < 0.6, "{f:?}");
        while now < 10_000.0 {
            now += 16.0;
            e.step(1.0, now);
        }
        assert!(!e.step(1.0, now + 16.0) && e.value == 1.0);
    }

    #[test]
    fn imagery_fades_out_well_before_its_reach() {
        assert_eq!(distance_fade(0.0, REACH), 1.0);
        assert_eq!(distance_fade(REACH * 0.5, REACH), 1.0);
        assert!(distance_fade(REACH * 0.7, REACH) > 0.3 && distance_fade(REACH * 0.7, REACH) < 0.7);
        assert_eq!(distance_fade(REACH * 0.9, REACH), 0.0);
        assert_eq!(distance_fade(REACH, REACH), 0.0);
    }

    #[test]
    fn the_path_splits_at_the_car_even_without_lanes() {
        let mask = |points| RoadMask { points, half: [0.; 2] };
        assert!(mask(vec![]).split().iter().all(Vec::is_empty));
        let [ahead, behind] = mask(vec![[0., 20.], [0., 0.], [0., -20.]]).split();
        assert_eq!(ahead, [[0., 0.], [0., -20.]]);
        assert_eq!(behind, [[0., 0.], [0., 20.]]);
    }

    #[test]
    fn mask_follows_past_and_future_poses_within_reach() {
        // Driving east at 10 m/s for 60 s.
        let poses: Vec<PoseSample> = (0..600).map(|i| test_pose(i as f64 * 0.1, i as f64, 0.0, 0.0, false)).collect();
        let car = poses[300];
        let log = Log::default();
        // No lane or speed evidence: leave parking areas alone.
        let mask = RoadMask::at(&log, Poses::Gps(&[]), &car, car.time);
        assert!(mask.points.is_empty() && mask.beyond(0.0, 0.0) == f64::INFINITY);
        let path_ahead = path(&poses, &car, 1, PATH);
        let path_behind = path(&poses, &car, -1, PATH);
        assert!(path_ahead.iter().all(|p| p[0].abs() < 1e-3 && p[1] < 0.0));
        assert!(path_behind.iter().all(|p| p[1] >= 0.0));
        assert!(-path_ahead.last().unwrap()[1] <= PATH as f32 + 0.5 && -path_ahead.last().unwrap()[1] > 200.0);
        let simplified = simplify(path_behind.into_iter().rev().chain(path_ahead).collect());
        assert_eq!(simplified.len(), 2, "a straight road is two points");
        assert_eq!(half_widths(&log, 0.0), None);
        let mut moving = log;
        moving.speed.push(car.time, 100.0);
        let mask = RoadMask::at(&moving, Poses::Gps(&[]), &car, car.time);
        assert_eq!(mask.half, [DRIVEN_HALF_WIDTH; 2]);
        assert!(mask.beyond(0.0, 0.0) < 0.0);
    }

    #[test]
    fn a_buffered_car_does_not_double_back_at_the_playhead() {
        use crate::analysis::route::add_pose;
        let mut log = Log::default();
        for i in 0..=100 {
            add_pose(&mut log.poses, i as f64 / 50., 1, i as f32 * 0.09, 0., 0.);
        }
        let poses = Poses::Local(&log.poses);
        for travelled in [8.59, 8.75, 8.84] {
            let car = test_pose(1.944, travelled, 0., 0., false);
            let path = RoadMask::route(&log, poses, &car, 2.);
            assert!(path.windows(2).all(|p| p[0][1] > p[1][1]), "{path:?}");
            assert!((path.last().unwrap()[1] + (9. - travelled) as f32).abs() < 1e-5);
        }
    }

    #[test]
    fn both_arms_use_the_same_tip_on_a_real_reversal() {
        let tip = -0.1937;
        let road = RoadMask { points: vec![[0., 12.41], [0., tip], [0., 0.]], half: [1.5, 3.] };
        for z in (1..200).map(|i| -(i as f32) / 5.) {
            let d = f64::from((z - tip).hypot(2.));
            assert!((road.beyond(2., z) - (d - 3.)).abs() < 1e-5);
            assert!((road.beyond(-2., z) - (d - 1.5)).abs() < 1e-5);
        }
    }

    #[test]
    fn parking_keeps_the_same_pad_when_guessed_lanes_drop_out() {
        let path = vec![[0., 12.], [0., 0.]];
        let mut seen = RoadMask { points: path.clone(), half: [3.5, 5.] };
        let mut gap = RoadMask { points: vec![], half: [0.; 2] };
        seen.settle(1., || panic!("already have the path"));
        gap.settle(1., || path);
        assert_eq!(seen, gap);
        assert!(gap.beyond(0., 1.) < 0.);
        assert!(gap.beyond(4., 1.) > 0.);
    }

    #[test]
    fn a_short_lane_dropout_preserves_the_bend_in_the_new_pose_only_within_a_run() {
        use crate::log::{Lane, LanePoint};
        let mut log = Log::default();
        for (x, y) in [(0., 0.), (20., 4.)] {
            log.lanes.points.push(LanePoint { x, y, dx: 20., dy: 0. });
        }
        log.lanes.packets.stage(Lane { ego: true, start: 0, len: [2, 0, 0], styles: [0; 2] }).unwrap();
        log.lanes.packets.commit(0., ());
        log.lanes.packets.commit(0.2, ());
        let mut poses = [test_pose(0., 0., 0., 0., false), test_pose(0.2, 3., 1., 0., false)];
        let curve = ego_lane(&log, &poses, &poses[1], 0.2).unwrap();
        assert_eq!(curve.last(), Some(&[-3., -17.]));
        assert!(curve.len() > 2);
        assert!(ego_lane(&log, &poses, &poses[1], 0.45).is_none());
        poses[1].gap = true;
        assert!(ego_lane(&log, &poses, &poses[1], 0.2).is_none());
    }

    #[test]
    fn only_moving_oncoming_traffic_can_restore_a_recently_dropped_lane() {
        use crate::analysis::velocity::test_track;
        use crate::log::{Motion, Track};
        let half = [4.7, 2.25];
        let mut log = Log::default();
        for (t, x) in [(0., 4.), (0.5, -5.)] {
            log.speed.push(t, 36.);
            log.motion.push(t, Motion::default());
            for (y, vx) in [(6., -18.), (-6., -10.)] {
                let car = test_track(1, 1, x, y, std::f32::consts::PI);
                log.tracks.stage(Track { vx, ..car }).unwrap();
            }
            log.tracks.commit(t, ());
        }
        assert_eq!(recent_traffic(&log, 0., half), half);
        assert_eq!(recent_traffic(&log, 2., half), [7.55, 2.25]);
        assert_eq!(recent_traffic(&log, 6., half), half);
    }

    #[test]
    fn photo_stripes_yield_to_reported_paint_including_dash_gaps() {
        use crate::log::{Lane, LanePoint};
        let mut log = Log::default();
        for (y, styles) in [([2., -1.8], [3, 6]), ([-1.9, -5.4], [6, 5])] {
            let start = log.lanes.points.len() as u32;
            for y in y {
                log.lanes.points.push(LanePoint { x: 0., y, dx: 1., dy: 0. });
            }
            log.lanes.packets.stage(Lane { ego: start == 0, start, len: [0, 1, 1], styles }).unwrap();
        }
        log.lanes.packets.commit(0.0, ());
        assert_eq!(painted_offsets(&log, 0.)[0], [1.8, 5.4, 1000., 1000.]);
        assert_eq!(shared_divider(&log, 0.), None);
        for (start, styles) in [(0, [3, 3]), (2, [3, 4])] {
            log.lanes.packets.stage(Lane { ego: start == 0, start, len: [0, 1, 1], styles }).unwrap();
        }
        log.lanes.packets.commit(0.2, ());
        assert!((shared_divider(&log, 0.2).unwrap() - 1.85).abs() < 0.01);
    }

    #[test]
    fn match_a_wholly_shaded_road_without_using_black_or_missing_tiles() {
        struct Street(f64);
        impl crate::scenery::snap::Field for Street {
            fn luma(&self, _: f64, z: f64) -> Option<f64> {
                Some(if z < -20. { 156. } else { self.0 })
            }
        }
        let mask = RoadMask { points: vec![[0., 20.], [0., -30.]], half: [6., 2.] };
        assert!((0.026..0.04).contains(&mask.asphalt(&Street(48.)).unwrap()));
        assert_eq!(mask.asphalt(&Street(0.)), None);
    }

    #[test]
    fn moving_into_shade_does_not_switch_the_whole_road_at_once() {
        struct Edge(i32);
        impl crate::scenery::snap::Field for Edge {
            fn luma(&self, _: f64, z: f64) -> Option<f64> {
                Some(if z < f64::from(self.0) { 48. } else { 128. })
            }
        }
        let mask = RoadMask { points: vec![[0., 20.], [0., -30.]], half: [6., 2.] };
        let tint: Vec<_> = (-24..=17).map(|row| mask.asphalt(&Edge(row)).unwrap()).collect();
        assert!(tint[0] > 0.21 && tint[41] < 0.04);
        assert!(tint.windows(2).all(|t| (0.0..0.025).contains(&(t[0] - t[1]))));
    }

    #[test]
    fn asphalt_matches_the_street_without_sampling_bright_cars_or_the_verge() {
        struct Road;
        impl crate::scenery::snap::Field for Road {
            fn luma(&self, x: f64, z: f64) -> Option<f64> {
                assert!((-6.0..2.0).contains(&x));
                Some(if z < -12. { 240. } else if z > 7. { 20. } else if x < -4. { 80. } else { 128. })
            }
        }
        let mut mask = RoadMask { points: vec![[0., 20.], [0., -30.]], half: [6., 2.] };
        assert!((mask.asphalt(&Road).unwrap() - 0.216).abs() < 0.001);
        mask.points.truncate(1);
        assert_eq!(mask.asphalt(&Road), None);
    }

    #[test]
    fn street_mask_extends_to_last_supported_section_and_keeps_parking_local() {
        use crate::analysis::velocity::test_track;
        use crate::scenery::section::Section;
        use crate::scenery::street::{Line, Survey};
        use glam::{Mat4, Vec2, Vec3};
        let mut survey = Survey::default();
        let model = Mat4::from_cols(Vec3::X.extend(0.), (-Vec3::Z).extend(0.), Vec3::Y.extend(0.), Vec3::ZERO.extend(1.));
        let a = Vec2::new(-5., -25.);
        let b = Vec2::new(-5., 54.);
        let lines = [[a, b], [b, Vec2::new(-17., 61.)]].map(|ends| Line { ends, oneway: false, raised: false, residential: false });
        survey.add(lines.iter(), model);
        let section = Section::of([(true, [-1.8, 1.8])].into_iter()).unwrap();
        let street = survey.finish(section, [8., 2.25], &[[0., 25.], [0., -40.]], 0.).unwrap();
        assert_eq!(street.straight, 50.);
        let mut mask = RoadMask { points: vec![[0., 0.], [0., -38.]], half: [4.7, 2.25] };
        mask.follow_street(street);
        assert_eq!(mask.points.last(), Some(&[0., -50.]));
        assert!(mask.beyond(-6.5, -42.) < 0.);
        let car = |x, y, yaw| test_track(1, 1, x, y, yaw);
        let rows = mask.frontage(&[car(28., -5., 0.8), car(34., -5., 0.8), car(10., 6., std::f32::consts::PI)]);
        assert_eq!(rows[13][2], rows[13][0]);
        assert!(rows[13][3] > 7. && rows[15][3] > 7. && rows[6][3] == rows[6][1]);
        assert_eq!(mask.half, [8., 2.25]);
        mask.points = vec![[0., 0.], [4., -30.]];
        mask.follow_street(street);
        assert_eq!(mask.points.len(), 2);
    }

    #[test]
    fn simplify_caps_a_wiggly_path() {
        let wiggle: Vec<[f32; 2]> = (0..2000).map(|i| [((i as f32) * 0.7).sin() * 30.0, -(i as f32)]).collect();
        let s = simplify(wiggle.clone());
        assert!(s.len() <= MAX_POINTS && s.len() >= 2);
        assert_eq!(s.first(), wiggle.first());
    }

    #[test]
    fn pool_evicts_oldest_unpinned_and_holds_its_cap() {
        let tile = texture_bytes(256, 256);
        assert_eq!(tile, 349_525);
        let mut pool: Pool<u32, ()> = Pool::new(3 * tile);
        for k in 0..3 {
            assert!(pool.insert(k, (), tile));
        }
        // All three are pinned this frame: a fourth doesn't fit.
        assert!(!pool.insert(3, (), tile));
        pool.next_frame();
        pool.get(&0);
        assert!(pool.insert(3, (), tile));
        assert!(pool.contains(&0) && pool.contains(&3) && pool.contains(&1) != pool.contains(&2));
        assert!(pool.bytes() <= 3 * tile && pool.len() == 3);
        for k in 10..100 {
            pool.next_frame();
            pool.insert(k, (), tile);
            assert!(pool.bytes() <= 3 * tile);
        }
        pool.clear();
        assert_eq!((pool.len(), pool.bytes()), (0, 0));
        assert!(POOL_BYTES / tile >= 2 * MAX_LEAVES / 3);
    }

    #[test]
    fn credit_spells_every_letter() {
        for c in ESRI_CREDIT.chars().filter(|c| *c != ' ') {
            assert!(super::super::lettering::glyph(c).is_some(), "{c}");
        }
        let (tris, width) = credit_triangles("ESRI", 10.0);
        assert!(tris.len() % 3 == 0 && tris.len() > 30);
        assert!(width > 20.0 && width < 40.0, "{width}");
        assert!(tris.iter().all(|p| p[1] >= -1.0 && p[1] <= 11.0));
    }
}
