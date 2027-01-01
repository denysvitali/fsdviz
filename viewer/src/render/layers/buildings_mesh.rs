//! Real OSM buildings, pure half (layer: buildings.rs; docs/scenery.md).
//! A decoded z14 tile becomes a [`Plan`]: footprints whose centroid lies
//! in the tile (neighbours repeat geometry in their buffer), converted to
//! tile-local east/north metres and sorted into [`CHUNKS`]² chunks that
//! are meshed on demand ([`mesh_chunk`]): extruded walls between
//! `min_height` and `height`, ridged or flat roofs with courtyards, an underside
//! for raised parts. The 3D map has its own mesher (map.rs) and decides which
//! roofs have ridges for both. Vertices are (east, north, up), placed by
//! `GeoFrame::enu_to_scene(tile.center())`.
mod detail;
pub mod map;
mod open_roof;
mod passage;
mod purpose;
mod region;
mod roof;
mod storeys;
mod style;

use self::roof::End;
use crate::scenery::mvt::overture::Use;
use crate::scenery::mvt::{self, Buildings};
use crate::scenery::{details::{Class, Details, Road}, street::Line, TileId};
use glam::Vec2;
use std::ops::Range;

/// Chunks per tile side (z14: 70–190 m each).
pub const CHUNKS: usize = 8;
/// Vertices one chunk may hold; footprints past it are dropped.
pub const CHUNK_VERTICES: usize = 96 * 1024;
/// Outline points per ring; longer rings are data errors or huge sites.
const MAX_RING: usize = 1024;
/// Side of the road-cut index cells, metres.
pub const BUCKET: f32 = 32.0;
/// Grid samples per tile side for the (u, v) → metres mapping.
const FRAME: usize = 8;

/// (u, v) across a tile → local metres, interpolated between exact
/// samples (error well under a centimetre at z14).
#[derive(Clone, Debug)]
pub struct TileFrame {
    grid: Vec<(f64, f64)>,
}

impl TileFrame {
    pub fn new(tile: TileId) -> Self {
        let mut grid = Vec::with_capacity((FRAME + 1) * (FRAME + 1));
        for j in 0..=FRAME {
            for i in 0..=FRAME {
                grid.push(tile.local(i as f64 / FRAME as f64, j as f64 / FRAME as f64));
            }
        }
        TileFrame { grid }
    }

    /// East/north metres from the tile centre; extrapolates into the buffer.
    pub fn local(&self, u: f32, v: f32) -> [f32; 2] {
        let n = FRAME as f64;
        let (x, y) = (f64::from(u) * n, f64::from(v) * n);
        let (i, j) = (x.floor().clamp(0.0, n - 1.0), y.floor().clamp(0.0, n - 1.0));
        let (fx, fy) = (x - i, y - j);
        let at = |di: usize, dj: usize| self.grid[(j as usize + dj) * (FRAME + 1) + i as usize + di];
        let (a, b, c, d) = (at(0, 0), at(1, 0), at(0, 1), at(1, 1));
        let lerp = |p: f64, q: f64, t: f64| p + (q - p) * t;
        let e = lerp(lerp(a.0, b.0, fx), lerp(c.0, d.0, fx), fy);
        let nn = lerp(lerp(a.1, b.1, fx), lerp(c.1, d.1, fx), fy);
        [e as f32, nn as f32]
    }
}

/// A tile's extent in its local metres (min, max).
pub fn tile_bounds(tile: TileId) -> ([f32; 2], [f32; 2]) {
    let corner = |u: f64, v: f64| {
        let (e, n) = tile.local(u, v);
        [e as f32, n as f32]
    };
    bounds(&[corner(0.0, 0.0), corner(1.0, 0.0), corner(0.0, 1.0), corner(1.0, 1.0)])
}

/// One kept footprint (building or building part).
#[derive(Clone, Debug, PartialEq)]
pub struct Part {
    /// Into [`Plan::rings`]: outline first (counterclockwise from above), then holes.
    pub rings: Range<usize>,
    pub height: f32,
    pub min_height: f32,
    pub colour: Option<[u8; 3]>,
    pub design: mvt::overture::Design,
    pub chunk: u16,
    /// Share of the ground around that buildings cover.
    pub built: f32,
    /// Bounding box, local metres.
    pub min: [f32; 2],
    pub max: [f32; 2],
}

impl Part {
    /// Open on all sides: nothing at street level but its posts.
    pub fn canopy(&self) -> bool {
        self.design.usage == Use::Canopy
    }
}

/// Each input tile is immutable, but either the regional survey or the
/// base map can arrive first. A building-only upgrade keeps this key.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(super) struct GroundKey {
    pub id: TileId,
    base: bool,
    survey_roads: bool,
    survey_land: bool,
    survey_tracks: bool,
}

/// A tile's buildings, ready to mesh and to test against the road.
#[derive(Clone, Debug)]
pub struct Plan {
    pub tile: TileId,
    pub(super) ground_key: GroundKey,
    palette: &'static region::Palette,
    pub points: Vec<[f32; 2]>,
    pub rings: Vec<Range<usize>>,
    pub parts: Vec<Part>,
    pub bridges: Vec<super::bridges::Way>,
    pub streets: Vec<Line>,
    /// Centrelines in local metres.
    pub roads: Vec<Road>,
    pub land: mvt::ground::Areas,
    /// Where they run through buildings.
    passages: Vec<passage::Passage>,
    /// Filling stations, in tile units.
    pub fuel: Vec<[f32; 2]>,
    /// Shops and restaurants, local metres.
    pub shops: Vec<[f32; 2]>,
    /// Part indices per chunk, row-major from the north-west.
    pub chunks: Vec<Vec<u32>>,
    /// Chunk bounds, local metres (min, max).
    pub chunk_bounds: Vec<([f32; 2], [f32; 2])>,
    /// Road-cut index: part indices per [`BUCKET`] cell over `grid_min`.
    buckets: Vec<Vec<u32>>,
    grid_min: [f32; 2],
    grid_size: [usize; 2],
}

/// Signed area, positive counterclockwise in (east, north).
fn area(ring: &[[f32; 2]]) -> f64 {
    let mut a = 0.0;
    for (i, p) in ring.iter().enumerate() {
        let q = ring[(i + 1) % ring.len()];
        a += f64::from(p[0]) * f64::from(q[1]) - f64::from(q[0]) * f64::from(p[1]);
    }
    a * 0.5
}

/// Area centroid in tile units, the vertex mean for slivers.
fn centroid(ring: &[[f32; 2]]) -> (f64, f64) {
    let (mut a, mut cx, mut cy) = (0.0, 0.0, 0.0);
    for (i, p) in ring.iter().enumerate() {
        let q = ring[(i + 1) % ring.len()];
        let (px, py, qx, qy) = (f64::from(p[0]), f64::from(p[1]), f64::from(q[0]), f64::from(q[1]));
        let cross = px * qy - qx * py;
        a += cross;
        cx += (px + qx) * cross;
        cy += (py + qy) * cross;
    }
    if a.abs() > 1e-12 {
        return (cx / (3.0 * a), cy / (3.0 * a));
    }
    let n = ring.len().max(1) as f64;
    (ring.iter().map(|p| f64::from(p[0])).sum::<f64>() / n, ring.iter().map(|p| f64::from(p[1])).sum::<f64>() / n)
}

impl Plan {
    pub fn decode(tile: TileId, bytes: &[u8]) -> Option<Self> {
        let buildings = mvt::buildings(bytes).unwrap_or_default();
        let roads = mvt::transportation(bytes).unwrap_or_default();
        // OpenFreeMap is also the AP pane's only source of water and
        // pedestrian areas. Keep them across switches from Satellite.
        let mut land = mvt::ground::decode(bytes, tile.width_m() as f32);
        if buildings.footprints.is_empty() && roads.bridges.is_empty() && roads.streets.is_empty() && land.patches.is_empty() {
            return None;
        }
        let frame = TileFrame::new(tile);
        land.points.iter_mut().for_each(|p| *p = frame.local(p[0], p[1]));
        let shops = buildings.shops.iter().map(|p| frame.local(p[0], p[1])).collect();
        Some(Self::from_features(tile, &buildings, roads, land, shops))
    }

    #[cfg(any(test, target_arch = "wasm32"))]
    pub fn new(tile: TileId, b: &Buildings) -> Plan {
        Self::around(tile, b, Default::default(), vec![])
    }

    /// With the land and the shops of an earlier plan, in local metres.
    pub fn around(tile: TileId, b: &Buildings, land: mvt::ground::Areas, shops: Vec<[f32; 2]>) -> Plan {
        Self::from_features(tile, b, mvt::Transportation::default(), land, shops)
    }

    /// Prefer surveyed buildings even if the base tile arrives later. Keep
    /// registration streets and bridges from the base whenever available.
    /// `details` is the whole z14 tile, in u/v, never the car's moving cut.
    pub fn regional(tile: TileId, previous: Option<Self>, details: &Details) -> Option<Self> {
        let Some(region) = &details.regional else { return previous };
        let Some(buildings) = region.buildings.as_deref() else { return previous };
        let frame = TileFrame::new(tile);
        let local = |p: &[f32; 2]| frame.local(p[0], p[1]);
        let mut previous = previous;
        let mut land = previous.as_mut().map(|p| std::mem::take(&mut p.land)).unwrap_or_default();
        let surveyed_land = land.patches.is_empty() && land.tracks.is_empty() && !details.land.patches.is_empty();
        let mut surveyed_tracks = land.tracks.is_empty() && !details.land.tracks.is_empty();
        if land.patches.is_empty() && land.tracks.is_empty() {
            land = details.land.clone();
            land.points.iter_mut().for_each(|p| *p = local(p));
        } else if !previous.as_ref().is_some_and(|p| p.ground_key.survey_tracks) {
            // The base omits bridge tracks, even when it includes the
            // surface network. Supply each missing set only once.
            let all = land.tracks.is_empty();
            for track in &details.land.tracks {
                if !all && track.bed != mvt::ground::TrackBed::Bridge { continue; }
                surveyed_tracks = true;
                let line = details.land.points[track.line.clone()].iter().map(local).collect();
                land.track(line, track.gauge, track.bed, 1.);
            }
        }
        let shops = previous.as_mut().map(|p| std::mem::take(&mut p.shops))
            .unwrap_or_else(|| buildings.shops.iter().map(local).collect());
        let mut plan = Self::around(tile, buildings, land, shops);
        if let Some(old) = previous {
            plan.keep_outside(&old, &frame, region.bounds);
            plan.ground_key = old.ground_key;
            plan.bridges = old.bridges;
            plan.streets = old.streets;
            plan.roads = old.roads;
            plan.fuel = old.fuel;
        } else {
            plan.ground_key.base = false;
        }
        plan.ground_key.survey_land |= surveyed_land;
        plan.ground_key.survey_tracks |= surveyed_tracks;
        if plan.roads.is_empty() {
            plan.roads = details.roads.clone();
            plan.ground_key.survey_roads = !plan.roads.is_empty();
            for road in &mut plan.roads {
                road.line.iter_mut().for_each(|p| *p = local(p));
                registration(&mut plan.streets, road);
            }
            plan.bridges = super::bridges::Way::tile(&frame, overhead(&details.roads));
        }
        plan.find_passages();
        Some(plan)
    }

    /// A city can stop mid-tile. Never cut an exterior wall at the
    /// coverage edge. A building straddling it can be present in both
    /// surveys, even with its centroid on the unmeasured side.
    fn keep_outside(&mut self, old: &Self, frame: &TileFrame, [lo, hi]: [[f32; 2]; 2]) {
        if lo == [0., 0.] && hi == [1., 1.] { return; }
        let min = frame.local(lo[0], hi[1]);
        let max = frame.local(hi[0], lo[1]);
        let surveyed = self.parts.len();
        for part in &old.parts {
            let (x, y) = centroid(&old.points[old.rings[part.rings.start].clone()]);
            let center = [x as f32, y as f32];
            if (0..2).all(|i| min[i] <= center[i] && center[i] <= max[i]) { continue; }
            // Only surveyed parts have been indexed so far.
            let mut duplicate = false;
            self.near(center, 0., |id| duplicate |= self.inside(id, center));
            if duplicate { continue; }
            let mut kept = part.clone();
            let start = self.rings.len();
            for ring in &old.rings[part.rings.clone()] {
                let at = self.points.len();
                self.points.extend_from_slice(&old.points[ring.clone()]);
                self.rings.push(at..self.points.len());
            }
            kept.rings = start..self.rings.len();
            self.chunks[kept.chunk as usize].push(self.parts.len() as u32);
            self.parts.push(kept);
        }
        if self.parts.len() != surveyed { self.index(); }
    }

    fn from_features(tile: TileId, b: &Buildings, roads: mvt::Transportation, land: mvt::ground::Areas, shops: Vec<[f32; 2]>) -> Self {
        let frame = TileFrame::new(tile);
        let mut streets = Vec::new();
        let mut ground = Vec::new();
        for road in roads.streets {
            let line: Vec<_> = road.line.iter().map(|&[x, y]| frame.local(x, y)).collect();
            let placed = road.placed(line);
            registration(&mut streets, &placed);
            ground.push(placed);
        }
        let bridges = super::bridges::Way::tile(&frame, roads.bridges);
        let mut plan = Plan {
            ground_key: GroundKey {
                id: tile,
                base: !(ground.is_empty() && bridges.is_empty() && land.patches.is_empty() && land.tracks.is_empty()),
                survey_roads: false, survey_land: false, survey_tracks: false,
            },
            streets,
            roads: ground,
            land,
            fuel: b.fuel.clone(),
            shops,
            tile,
            palette: region::palette(tile.center()),
            passages: Vec::new(),
            points: Vec::new(),
            rings: Vec::new(),
            parts: Vec::new(),
            bridges,
            chunks: vec![Vec::new(); CHUNKS * CHUNKS],
            chunk_bounds: Vec::with_capacity(CHUNKS * CHUNKS),
            buckets: Vec::new(),
            grid_min: [0.0; 2],
            grid_size: [0; 2],
        };
        for j in 0..CHUNKS {
            for i in 0..CHUNKS {
                let (u0, v0, u1, v1) = (i as f32 / CHUNKS as f32, j as f32 / CHUNKS as f32, (i + 1) as f32 / CHUNKS as f32, (j + 1) as f32 / CHUNKS as f32);
                let corners = [frame.local(u0, v0), frame.local(u1, v0), frame.local(u0, v1), frame.local(u1, v1)];
                plan.chunk_bounds.push(bounds(&corners));
            }
        }
        let fuel: Vec<_> = b.fuel.iter().map(|p| frame.local(p[0], p[1])).collect();
        let mut ring: Vec<[f32; 2]> = Vec::new();
        let mut areas = Vec::with_capacity(b.footprints.len());
        for f in &b.footprints {
            let Some(outline) = f.rings.clone().next().and_then(|r| b.rings.get(r)).and_then(|r| b.points.get(r.clone())) else { continue };
            if outline.len() < 3 || outline.len() > MAX_RING {
                continue;
            }
            // Neighbouring tiles repeat this footprint: the centroid's tile owns it.
            let (cu, cv) = centroid(outline);
            if !((0.0..1.0).contains(&cu) && (0.0..1.0).contains(&cv)) {
                continue;
            }
            let start = plan.rings.len();
            let mut net = 0.;
            for (k, r) in f.rings.clone().enumerate() {
                let Some(src) = b.rings.get(r).and_then(|r| b.points.get(r.clone())) else { continue };
                if src.len() > MAX_RING {
                    continue;
                }
                ring.clear();
                for p in src {
                    let q = frame.local(p[0], p[1]);
                    if !q.iter().all(|c| c.is_finite()) {
                        continue;
                    }
                    if ring.last().is_none_or(|l| (l[0] - q[0]).abs() + (l[1] - q[1]).abs() > 0.01) {
                        ring.push(q);
                    }
                }
                while ring.len() > 1 && (ring[0][0] - ring[ring.len() - 1][0]).abs() + (ring[0][1] - ring[ring.len() - 1][1]).abs() <= 0.01 {
                    ring.pop();
                }
                let a = area(&ring);
                if ring.len() < 3 || a.abs() < 0.5 {
                    if k == 0 {
                        break;
                    }
                    continue;
                }
                // Outline counterclockwise from above, holes clockwise.
                net += if k == 0 { a.abs() } else { -a.abs() };
                if (a > 0.0) != (k == 0) {
                    ring.reverse();
                }
                let at = plan.points.len();
                plan.points.extend_from_slice(&ring);
                plan.rings.push(at..plan.points.len());
            }
            if plan.rings.len() == start {
                continue;
            }
            let (min, max) = bounds(&plan.points[plan.rings[start].clone()]);
            let chunk = ((cv * CHUNKS as f64) as usize).min(CHUNKS - 1) * CHUNKS + ((cu * CHUNKS as f64) as usize).min(CHUNKS - 1);
            let id = plan.parts.len() as u32;
            plan.chunks[chunk].push(id);
            let mut part = Part {
                rings: start..plan.rings.len(),
                height: f.height.max(f.min_height + 0.5),
                min_height: f.min_height.max(0.0),
                colour: f.colour,
                design: f.design,
                chunk: chunk as u16,
                built: 0.,
                min,
                max,
            };
            let rings: Vec<_> = plan.rings[start..].iter().map(|r| &plan.points[r.clone()]).collect();
            open_roof::raise(&mut part, &rings, net as f32, &fuel);
            plan.parts.push(part);
            areas.push(net as f32);
        }
        purpose::guess(&mut plan, &areas);
        storeys::guess(&mut plan.parts, &areas, region::shortfall(tile.center()));
        plan.index();
        plan.find_passages();
        plan
    }

    /// Again after the roads or the buildings change.
    pub fn find_passages(&mut self) {
        self.passages = passage::find(self);
    }

    pub fn has_passage(&self, id: u32) -> bool {
        self.passages.iter().any(|p| p.part == id)
    }

    /// Whether the road runs through this part at `p`, give or take `off`.
    pub fn passes(&self, id: u32, p: [f32; 2], off: f32) -> bool {
        self.passages.iter().any(|q| q.part == id && q.near(p, off))
    }

    fn index(&mut self) {
        let Some(first) = self.parts.first() else { return };
        let (mut lo, mut hi) = (first.min, first.max);
        for p in &self.parts {
            lo = [lo[0].min(p.min[0]), lo[1].min(p.min[1])];
            hi = [hi[0].max(p.max[0]), hi[1].max(p.max[1])];
        }
        let size = |k: usize| (((hi[k] - lo[k]) / BUCKET) as usize + 1).min(256);
        self.grid_min = lo;
        self.grid_size = [size(0), size(1)];
        self.buckets = vec![Vec::new(); self.grid_size[0] * self.grid_size[1]];
        for (id, p) in self.parts.iter().enumerate() {
            let (a, b) = (self.cell(p.min), self.cell(p.max));
            for y in a[1]..=b[1] {
                for x in a[0]..=b[0] {
                    self.buckets[y * self.grid_size[0] + x].push(id as u32);
                }
            }
        }
    }

    fn cell(&self, p: [f32; 2]) -> [usize; 2] {
        let c = |k: usize| (((p[k] - self.grid_min[k]) / BUCKET).max(0.0) as usize).min(self.grid_size[k].saturating_sub(1));
        [c(0), c(1)]
    }

    /// Parts whose box may lie within `reach` of `p` (local metres).
    pub fn near(&self, p: [f32; 2], reach: f32, mut visit: impl FnMut(u32)) {
        if self.buckets.is_empty() {
            return;
        }
        let (lo, hi) = ([p[0] - reach, p[1] - reach], [p[0] + reach, p[1] + reach]);
        if hi[0] < self.grid_min[0] || hi[1] < self.grid_min[1] {
            return;
        }
        let (a, b) = (self.cell(lo), self.cell(hi));
        for y in a[1]..=b[1] {
            for x in a[0]..=b[0] {
                for &id in &self.buckets[y * self.grid_size[0] + x] {
                    let part = &self.parts[id as usize];
                    if lo[0] <= part.max[0] && hi[0] >= part.min[0] && lo[1] <= part.max[1] && hi[1] >= part.min[1] {
                        visit(id);
                    }
                }
            }
        }
    }

    /// Distance from `p` to the part's footprint, 0 inside it.
    pub fn distance(&self, id: u32, p: [f32; 2]) -> f32 {
        if self.inside(id, p) { return 0.0; }
        let mut least = f32::INFINITY;
        for ring in &self.rings[self.parts[id as usize].rings.clone()] {
            let ring = &self.points[ring.clone()];
            let Some(mut a) = ring.last() else { continue };
            for b in ring {
                let d = segment_distance_squared(p, *a, *b);
                if d < least { least = d; }
                a = b;
            }
        }
        least.sqrt()
    }

    /// A tunnel section no longer than its half width. The two end
    /// discs cover any edge crossing the centreline. A corner can poke
    /// between the discs, so also test vertices against the whole section.
    pub fn in_tube(&self, id: u32, a: Vec2, b: Vec2, half: f32) -> bool {
        self.distance(id, a.into()) < half || self.distance(id, b.into()) < half ||
            self.rings[self.parts[id as usize].rings.clone()].iter().any(|ring| {
                self.points[ring.clone()].iter().any(|&p| segment_distance_squared(p, a.into(), b.into()) < half * half)
            })
    }

    /// Distance from `p` to the nearest footprint, `reach` at most.
    pub fn clearance(&self, p: [f32; 2], reach: f32) -> f32 {
        let mut least = reach;
        self.near(p, reach, |id| {
            let part = &self.parts[id as usize];
            let [x, y] = [0, 1].map(|k| p[k] - p[k].clamp(part.min[k], part.max[k]));
            // Few are nearer than the nearest so far.
            if x * x + y * y < least * least {
                let d = self.distance(id, p);
                if d < least { least = d; }
            }
        });
        least
    }

    /// Inside the part's outline and outside every hole.
    pub fn inside(&self, id: u32, p: [f32; 2]) -> bool {
        let mut rings = self.rings[self.parts[id as usize].rings.clone()].iter().map(|r| winds(&self.points[r.clone()], p));
        rings.next().unwrap_or(false) && !rings.any(|hole| hole)
    }
}

/// The bridges among a survey's `roads`, for want of a base map. It leaves
/// out tunnels and marks what is a bridge or off the ground, not which: a
/// marked road that crosses one on the ground passes over it, and what it is
/// joined to goes along. Of two marked ones either can be on top.
fn overhead(roads: &[Road]) -> Vec<mvt::Bridge> {
    let points = |r: &Road| r.line.iter().map(|&p| Vec2::from(p)).collect::<Vec<_>>();
    let span = |l: &[Vec2]| l.iter().fold((Vec2::INFINITY, Vec2::NEG_INFINITY), |(lo, hi), &p| (lo.min(p), hi.max(p)));
    let (up, ground): (Vec<_>, Vec<_>) = roads.iter().filter(|r| r.line.len() > 1).map(|r| (r, points(r))).partition(|(r, _)| r.structure);
    let ground: Vec<_> = ground.into_iter().filter(|(r, _)| r.class >= Class::Service).map(|(_, l)| (span(&l), l)).collect();
    // Within both pieces: a road that ends on another only meets it.
    let crosses = |a: &[Vec2], b: &[Vec2]| {
        let (d, e) = (a[1] - a[0], b[1] - b[0]);
        let (turn, by) = (d.perp_dot(e), b[0] - a[0]);
        let inner = |t: f32| (0.02..=0.98).contains(&t);
        turn.abs() > 0.3 * d.length() * e.length() && inner(by.perp_dot(e) / turn) && inner(by.perp_dot(d) / turn)
    };
    let mut over: Vec<bool> = up.iter().map(|(_, line)| {
        let (lo, hi) = span(line);
        ground.iter().filter(|((from, to), _)| lo.cmple(*to).all() && from.cmple(hi).all())
            .any(|(_, other)| line.windows(2).any(|a| other.windows(2).any(|b| crosses(a, b))))
    }).collect();
    let mut next: Vec<usize> = (0..up.len()).filter(|&i| over[i]).collect();
    while let Some(i) = next.pop() {
        let ends = |k: usize| [up[k].1[0], up[k].1[up[k].1.len() - 1]];
        let joined: Vec<_> = (0..up.len()).filter(|&k| !over[k] && ends(i).iter().any(|p| ends(k).contains(p))).collect();
        for k in joined { over[k] = true; next.push(k); }
    }
    up.iter().zip(over).filter(|(_, over)| *over).map(|((r, _), _)| mvt::Bridge {
        line: r.line.clone(), half_width: super::street_map::network::half(r), layer: 1,
        railway: false, path: r.class < Class::Service, oneway: r.oneway,
    }).collect()
}

fn registration(streets: &mut Vec<Line>, road: &Road) {
    if road.class <= Class::Service { return; }
    streets.extend(road.line.windows(2).map(|w| Line {
        ends: [w[0].into(), w[1].into()], oneway: road.oneway, raised: road.structure,
        residential: matches!(road.class, Class::Residential | Class::Restricted) && !road.link,
    }));
}

fn bounds(points: &[[f32; 2]]) -> ([f32; 2], [f32; 2]) {
    let mut lo = [f32::INFINITY; 2];
    let mut hi = [f32::NEG_INFINITY; 2];
    for p in points {
        lo = [lo[0].min(p[0]), lo[1].min(p[1])];
        hi = [hi[0].max(p[0]), hi[1].max(p[1])];
    }
    (lo, hi)
}

/// Even-odd point in ring.
pub(super) fn winds(ring: &[[f32; 2]], p: [f32; 2]) -> bool {
    let mut inside = false;
    let Some(mut b) = ring.first() else { return false };
    for a in ring.iter().rev() {
        let b = std::mem::replace(&mut b, a);
        if (a[1] > p[1]) != (b[1] > p[1]) && p[0] < a[0] + (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) {
            inside = !inside;
        }
    }
    inside
}

fn segment_distance(p: [f32; 2], a: [f32; 2], b: [f32; 2]) -> f32 {
    segment_distance_squared(p, a, b).sqrt()
}

fn segment_distance_squared(p: [f32; 2], a: [f32; 2], b: [f32; 2]) -> f32 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len = dx * dx + dy * dy;
    let t = if len > 0.0 { (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len).clamp(0.0, 1.0) } else { 0.0 };
    let (x, y) = (p[0] - a[0] - t * dx, p[1] - a[1] - t * dy);
    x * x + y * y
}

/// One mesh vertex: (east, north, up) metres, wall dimensions in cm,
/// normal and sRGB colour (spare bytes carry wall UV, negative U marks the entrance wall)
/// and the part index (buildings_fit.rs).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub struct Vertex {
    pub position: [f32; 3],
    pub wall: [u16; 2],
    pub normal: [i8; 4],
    pub colour: [u8; 4],
    pub id: u32,
}

#[derive(Clone, Debug, Default)]
pub struct ChunkMesh {
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u32>,
}

/// Plaster and masonry in the viewer's muted range (sRGB).
const PALETTE: [[u8; 3]; 6] = [[210, 202, 184], [168, 158, 143], [220, 215, 205], [157, 163, 159], [200, 180, 152], [171, 133, 112]];

fn facade(id: u32, colour: Option<[u8; 3]>) -> [u8; 4] {
    // OSM colours are often saturated tags: a quarter tints the palette.
    let base = PALETTE[(id.wrapping_mul(2_654_435_761) >> 29) as usize % PALETTE.len()];
    let c = colour.map_or(base, |c| std::array::from_fn(|k| ((u16::from(c[k]) + 3 * u16::from(base[k])) / 4) as u8));
    [c[0], c[1], c[2], 255]
}

fn snorm(n: [f32; 3]) -> [i8; 4] {
    [(n[0] * 127.0).round() as i8, (n[1] * 127.0).round() as i8, (n[2] * 127.0).round() as i8, 0]
}

/// One wing's slopes and gables, from the eaves up.
fn ridge(wing: &roof::Wing, eaves: f32, rise: f32, template: Vertex, out: &mut ChunkMesh) {
    let [a, b, c, d] = wing.quad.map(|p| p.extend(eaves));
    let (left, right) = ((a + b) * 0.5, (c + d) * 0.5);
    let centre = (left + right) * 0.5;
    let inset = |end: End| if end == End::Hip { (0.45 * a.distance(b) / left.distance(right)).min(0.5) } else { 0. };
    let p = left.lerp(right, inset(wing.ends[0])) + glam::Vec3::Z * rise;
    let q = right.lerp(left, inset(wing.ends[1])) + glam::Vec3::Z * rise;
    for (x, y, z, w, end) in [(a, b, p, p, wing.ends[0]), (b, c, q, p, End::Hip), (c, d, q, q, wing.ends[1]), (d, a, p, q, End::Hip)] {
        let Some(normal) = (y - x).cross(z - x).try_normalize().filter(|_| end != End::Open) else { continue };
        let normal = snorm(normal.to_array());
        let base = out.vertices.len() as u32;
        // A gable end is vertical and needs no windows or roof projection.
        let template = if normal[2] == 0 {
            Vertex { id: (template.id & 0xfffff) | (5 << 20), ..template }
        } else { template };
        let corners = [x, y, z, w];
        let count = if z == w { 3 } else { 4 };
        out.vertices.extend(corners[..count].iter().map(|v| Vertex {
            position: v.to_array(),
            // Slopes reuse the wall dimensions for signed centimetres to the centre.
            wall: if normal[2] == 0 { [0; 2] } else { [centre.x - v.x, centre.y - v.y].map(|d| (32768. + 100. * d).round() as u16) },
            normal,
            ..template
        }));
        out.indices.extend_from_slice(&[base, base + 1, base + 2]);
        if count == 4 {
            out.indices.extend_from_slice(&[base, base + 2, base + 3]);
        }
    }
}

/// Vertices a part needs (walls, roof, underside).
fn cost(plan: &Plan, part: &Part) -> usize {
    let points: usize = plan.rings[part.rings.clone()].iter().map(|r| r.len()).sum();
    points * if part.min_height > 0.0 { 6 } else { 5 }
}

/// Meshes one chunk, at most `cap` vertices; true when every part fit.
pub fn mesh_chunk(plan: &Plan, chunk: usize, cap: usize, earcut: &mut earcut::Earcut<f32>, out: &mut ChunkMesh) -> bool {
    out.vertices.clear();
    out.indices.clear();
    let cap = cap.min(CHUNK_VERTICES);
    let mut flat: Vec<[f32; 2]> = Vec::new();
    let mut holes: Vec<u32> = Vec::new();
    let mut triangles: Vec<u32> = Vec::new();
    let mut details = Vec::new();
    let mut complete = true;
    for &id in plan.chunks.get(chunk).map_or(&[][..], |c| c.as_slice()) {
        let part = &plan.parts[id as usize];
        let roof = map::ridged(plan, part);
        // Two triangles and two quads a wing instead of the flat outline.
        let extra = roof.as_ref().map_or(0, |wings| 14 * wings.len() - 4);
        if out.vertices.len() + cost(plan, part) + extra > cap {
            complete = false;
            continue;
        }
        let colour = facade(id, part.colour);
        if part.canopy() {
            let (vertices, indices, top) = (out.vertices.len(), out.indices.len(), detail::roof(id, part, colour));
            open_roof::mesh(plan, id, (top.id >> 20, top.colour), true, earcut, out);
            if out.vertices.len() > cap {
                out.vertices.truncate(vertices);
                out.indices.truncate(indices);
                complete = false;
            }
            continue;
        }
        let (lo, hi) = (part.min_height, part.height - roof.as_ref().map_or(0.0, |wings| wings[0].1));
        let wall_id = detail::wall_id(id, part);
        let top = detail::roof(id, part, colour);
        if matches!(part.design.usage, Use::Apartments | Use::Commercial) {
            details.push((id, hi));
        }
        // A single entrance on the longest ground-level outer wall.
        let outer = &plan.points[plan.rings[part.rings.start].clone()];
        let length = |i: usize| glam::Vec2::from(outer[i]).distance_squared(outer[(i + 1) % outer.len()].into());
        let entrance = (0..outer.len()).rev().max_by(|&i, &j| length(i).total_cmp(&length(j)));
        // Walls: one flat quad per edge, outward normals.
        let start = (out.vertices.len(), out.indices.len());
        for r in &plan.rings[part.rings.clone()] {
            let ring = &plan.points[r.clone()];
            for (i, &a) in ring.iter().enumerate() {
                let b = ring[(i + 1) % ring.len()];
                let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
                let len = dx.hypot(dy);
                if len < 1e-3 {
                    continue;
                }
                let normal = snorm([dy / len, -dx / len, 0.0]);
                let base = out.vertices.len() as u32;
                let wall = [len, hi - lo].map(|m| (100.0 * m).round() as u16);
                for (p, h, u, v) in [(a, lo, 0, 0), (b, lo, 127, 0), (b, hi, 127, 255), (a, hi, 0, 255)] {
                    let mut vertex = Vertex {
                        position: [p[0], p[1], h],
                        wall,
                        normal,
                        colour,
                        id: wall_id,
                    };
                    vertex.normal[3] = if lo == 0.0 && r == &plan.rings[part.rings.start] && Some(i) == entrance { -u } else { u };
                    vertex.colour[3] = v;
                    out.vertices.push(vertex);
                }
                out.indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
            }
        }
        passage::open(plan, id, start, out);
        if let Some(wings) = roof {
            wings.iter().for_each(|(wing, rise)| ridge(wing, hi, *rise, top, out));
            continue;
        }
        // Roof (and underside): ear clipping with courtyards.
        flat.clear();
        holes.clear();
        for (k, r) in plan.rings[part.rings.clone()].iter().enumerate() {
            if k > 0 {
                holes.push(flat.len() as u32);
            }
            flat.extend_from_slice(&plan.points[r.clone()]);
        }
        earcut.earcut_slice(&flat, &holes, &mut triangles);
        for (h, up) in [(hi, true), (lo, false)] {
            if !up && lo <= 0.0 {
                continue;
            }
            let base = out.vertices.len() as u32;
            let normal = snorm([0.0, 0.0, if up { 1.0 } else { -1.0 }]);
            out.vertices.extend(flat.iter().map(|p| Vertex {
                position: [p[0], p[1], h],
                wall: [0; 2],
                normal,
                ..top
            }));
            for t in triangles.chunks_exact(3) {
                let (a, b, c) = (flat[t[0] as usize], flat[t[1] as usize], flat[t[2] as usize]);
                let ccw = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]) > 0.0;
                let (i, j) = if ccw == up { (t[1], t[2]) } else { (t[2], t[1]) };
                out.indices.extend_from_slice(&[base + t[0], base + i, base + j]);
            }
        }
    }
    for (id, height) in details {
        detail::add(plan, id, height, cap, out);
    }
    complete
}

#[cfg(test)]
mod tests;
