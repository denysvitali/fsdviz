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
mod mask;

pub(super) use self::mask::straight_exit;
pub use self::mask::RoadMask;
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

/// A momentary loss of the neighbouring lane must not pull the
/// sidewalk across oncoming traffic. Empty reports may bridge a short
/// dropout, but any competing lane immediately vetoes narrowing.
pub(super) fn single_lane(log: &Log, time: f64) -> bool {
    let packets = &log.lanes.packets;
    let Some(i) = packets.sample(time) else { return false };
    let mut seen = false;
    for j in (i.saturating_sub(32)..=i).rev() {
        let age = time - packets.time(j);
        if age > 0.4 { break; }
        match packets.items(j) {
            [] => (),
            [lane] if lane.ego => seen |= age <= 0.15,
            _ => return false,
        }
    }
    seen && recent_traffic(log, time, [0.; 2]) == [0.; 2]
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

/// Metres from the car's line to the left, were the `middle` of its lane
/// straight: how far `p` is off it, and it off the car.
fn beside(middle: &[crate::log::LanePoint], p: &crate::log::LanePoint) -> Option<f64> {
    let at = |p: &crate::log::LanePoint| glam::Vec2::new(p.x, p.y);
    let start = middle.iter().min_by(|a, b| a.x.abs().total_cmp(&b.x.abs())).filter(|m| m.x.abs() <= 8.)?;
    let (p, mut best) = (at(p), (f32::INFINITY, 0.));
    for w in middle.windows(2) {
        let (a, b) = (at(&w[0]), at(&w[1]));
        // Past either end the line goes straight on.
        let off = p - crate::analysis::geometry::foot(p, a, b);
        let d = off.length_squared();
        if d < best.0 { best = (d, (b - a).normalize_or_zero().perp_dot(p - a)); }
    }
    best.0.is_finite().then(|| f64::from(best.1 + start.y))
}

/// Perceived road half-widths (left, right) from the lane edges within
/// [`HALF_REACH`] of the car over the last two seconds, at least the driven lane;
/// None without lanes at parking speed.
pub(super) fn half_widths(log: &Log, time: f64) -> Option<[f64; 2]> {
    let mut half: Option<[f64; 2]> = None;
    for t in [time, time - 1.0, time - 2.0] {
        let Some(i) = log.lanes.packets.sample(t) else { continue };
        let lanes = log.lanes.packets.items(i);
        // Through a bend the far end of a lane lies metres to the side. Only
        // what it is off our own lane there widens the road.
        let middle = lanes.iter().find(|l| l.ego).map_or(&[][..], |l| log.lanes.lines(l)[0]);
        for lane in lanes {
            for p in log.lanes.lines(lane)[1..].iter().flat_map(|l| l.iter()).filter(|p| p.x.abs() <= HALF_REACH) {
                let h = half.get_or_insert([DRIVEN_HALF_WIDTH; 2]);
                let y = beside(middle, p).unwrap_or(f64::from(p.y));
                h[0] = h[0].max(y);
                h[1] = h[1].max(-y);
            }
        }
    }
    half.map(|h| h.map(|v| v.min(MAX_HALF)))
        .or_else(|| log.speed.sample(time).is_some_and(|&v| v > 20.0).then_some([DRIVEN_HALF_WIDTH; 2]))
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
mod tests;
