//! Draws the next map around a new anchor, one part per frame: a whole
//! map takes several frames' time and the car needs one every 48 m.
use super::town::Town;
use super::walks::{pieces, Piece};
use super::{follows, land, raster, Overhead, tiles, Class, GeoFrame, Grid, MAX_WORK, Nearby, Plan, SIZE, Source, TileId, Vec2, Vec3, Vec3Swizzles};
use crate::analysis::route::{geographic, local_position};
use crate::render::layers::underpass::{Cuts, Decks};
use glam::Mat4;

#[derive(Clone, Copy)]
enum Part {
    Built(usize),
    Survey,
    /// This often so far.
    Soften(usize),
    Shade(usize),
    Cover(usize),
    Water(usize),
    Surfaces(usize),
    Networks,
    Lanes(usize),
    Aisles,
    Ends,
    /// Past this many of them.
    Streets(usize),
    Walks(usize),
    Finish,
}

/// Frames for the roads, the costliest part.
const BANDS: usize = 8;
/// Frames for the ground between the houses, and for the sidewalks.
const SHADES: usize = 4;
/// Scanlines crossed by the outlines of one frame: no tile is added after.
const TRACED: usize = 25_000;

pub(super) struct Redraw {
    grid: Grid,
    pub anchor: (f64, f64),
    pub source: Source,
    /// Built with the roads. The shown ones stay until the map is done.
    pub networks: Vec<tiles::Tile>,
    pub pixels: Vec<u8>,
    pub islands: Vec<u8>,
    refuges: Vec<[Vec2; 2]>,
    pub painter: land::Painter,
    /// The driven path about the anchor.
    route: Vec<Vec2>,
    /// The decks above the ground, and the bridges at its level.
    overhead: [Vec<Vec<Vec2>>; 2],
    tunnels: Vec<([Vec2; 2], f32)>,
    highways: Vec<raster::Segment>,
    roads: Option<raster::Drawing>,
    walks: Vec<Piece>,
    part: Part,
}

fn point(m: &Mat4, p: Vec2) -> Vec2 {
    m.transform_point3(p.extend(0.)).xy()
}

fn cell(grid: Grid, m: Mat4) -> impl Fn(Vec2) -> Vec2 + Copy {
    move |p| grid.place(point(&m, p))
}

/// The nearest place to put an anchor. All maps in a tile share their pixels
/// (and the cells of hillside.rs), so a new one draws the same kerbs and the
/// same ground: rounding never moves a house, nor a block of the town.
fn lattice(grid: Grid, at: (f64, f64)) -> (f64, f64) {
    let step = land::BLOCK as f64 * f64::from(grid.step);
    let from = TileId::containing(at.0, at.1, 14).center();
    let (e, n) = local_position(from, at);
    geographic(from, (e / step).round() * step, (n / step).round() * step)
}

impl Redraw {
    pub fn new(grid: Grid, geo: &GeoFrame, route: Vec<[f32; 2]>, source: Source, networks: Vec<tiles::Tile>, overhead: &Overhead) -> Self {
        let anchor = lattice(grid, geo.car());
        let to_map = geo.enu_to_scene(anchor).inverse();
        Self {
            grid, anchor, source, networks,
            overhead: overhead.about(anchor),
            tunnels: overhead.tunnels(anchor),
            pixels: vec![0; SIZE * SIZE],
            islands: vec![0; SIZE * SIZE],
            refuges: vec![],
            painter: land::Painter::new(grid, land::Land::default()),
            route: route.into_iter().map(|[x, z]| to_map.transform_point3(Vec3::new(x, 0., z)).xy()).collect(),
            highways: vec![],
            roads: None,
            walks: vec![],
            part: Part::Built(0),
        }
    }

    /// Draws one part. True when the map is complete.
    pub fn step<'a>(&mut self, geo: &GeoFrame, plans: impl Iterator<Item = &'a Plan> + Clone, details: &Nearby, town: &Town) -> bool {
        // Independent of the car and of the correction in use.
        let to_map = geo.enu_to_scene(self.anchor).inverse();
        let model = |tile: TileId| to_map * geo.enu_to_scene(tile.center());
        let grid = self.grid;
        self.part = match self.part {
            Part::Built(done) => self.built(done, model, plans, details).map_or(Part::Survey, Part::Built),
            Part::Survey => {
                self.painter.survey();
                Part::Soften(0)
            }
            Part::Soften(times) => {
                if self.painter.soften(times) { Part::Soften(times + 1) } else { Part::Shade(0) }
            }
            Part::Shade(row) => {
                let end = row + SIZE / SHADES;
                self.painter.shade(row..end);
                if end < SIZE { Part::Shade(end) } else { Part::Networks }
            }
            Part::Cover(done) => {
                let before = self.painter.traced();
                // General land cover first (excluding water), so Overture parks
                // or woods never bury OpenFreeMap rivers.
                let detail = details.tiles.iter().filter_map(|(id, d)| {
                    let mapped = d.land.patches.first().is_some_and(|p| p.surface >= crate::scenery::mvt::ground::Surface::Hard);
                    (d.regional.is_some() || !mapped).then_some((*id, &d.land))
                });
                let lands = plans.clone().map(|p| (p.tile, &p.land)).chain(detail);
                let next = lands.enumerate().skip(done).find_map(|(i, (tile, land))| {
                    if self.painter.traced() - before > TRACED { return Some(i); }
                    self.painter.cover_land(land, cell(grid, model(tile)));
                    None
                });
                next.map_or(Part::Water(0), Part::Cover)
            }
            Part::Water(done) => {
                let before = self.painter.traced();
                let detail = details.tiles.iter().filter_map(|(id, d)| {
                    let mapped = d.land.patches.first().is_some_and(|p| p.surface >= crate::scenery::mvt::ground::Surface::Hard);
                    (d.regional.is_some() || !mapped).then_some((*id, &d.land))
                });
                let lands = plans.clone().map(|p| (p.tile, &p.land)).chain(detail);
                let next = lands.enumerate().skip(done).find_map(|(i, (tile, land))| {
                    if self.painter.traced() - before > TRACED { return Some(i); }
                    self.painter.water(land, cell(grid, model(tile)));
                    None
                });
                next.map_or(Part::Surfaces(0), Part::Water)
            }
            Part::Surfaces(done) => {
                let before = self.painter.traced();
                // The catalogued and regional surfaces are finer than either
                // general land layer. Arrival order must not hide them.
                let detail = |priority| details.tiles.iter().filter_map(move |(id, d)| {
                    let mapped = d.land.patches.first().is_some_and(|p| p.surface >= crate::scenery::mvt::ground::Surface::Hard);
                    let order = if d.regional.is_some() { 2 } else { u8::from(mapped) };
                    (order == priority).then_some((*id, &d.land))
                });
                let next = (1..=2).flat_map(detail).enumerate().skip(done).find_map(|(i, (tile, land))| {
                    if self.painter.traced() - before > TRACED { return Some(i); }
                    self.painter.surfaces(land, cell(grid, model(tile)));
                    None
                });
                if next.is_none() {
                    for plan in plans {
                        self.painter.tracks(&plan.land, cell(grid, model(plan.tile)));
                    }
                }
                next.map_or(Part::Finish, Part::Surfaces)
            }
            Part::Networks => {
                // A fresh tile can spend the frame stitching and painting
                // streets. Otherwise project the existing roads right away.
                if tiles::refresh(&mut self.networks, plans, details) {
                    Part::Networks
                } else {
                    self.roads(model);
                    Part::Lanes(0)
                }
            }
            Part::Lanes(row) => {
                let end = (row + SIZE / BANDS).min(SIZE);
                if let Some(roads) = &mut self.roads { roads.band(row..end, &mut self.pixels); }
                if end < SIZE { Part::Lanes(end) } else { Part::Aisles }
            }
            Part::Aisles => {
                // Explicit land polygons painted next take precedence over inferred paving.
                if let Some(roads) = &self.roads {
                    self.painter.aisles(&roads.segments, &self.pixels, &mut { MAX_WORK });
                }
                Part::Ends
            }
            Part::Ends => {
                if let Some(roads) = &self.roads {
                    self.painter.land.street_ends(grid, &roads.segments, &self.pixels, &mut { MAX_WORK });
                }
                Part::Streets(0)
            }
            Part::Streets(done) => {
                // Places looked up per frame.
                const PLACES: usize = 1000;
                let (tiles, walks) = (&self.networks, &mut self.walks);
                let town = town.about(self.anchor);
                let mut places = 0;
                let ways = tiles.iter().flat_map(|t| {
                    let m = model(t.id);
                    t.network.ways.iter().map(move |w| (m, w))
                });
                let next = ways.enumerate().skip(done).find_map(|(i, (m, way))| {
                    if places > PLACES { return Some(i); }
                    places += pieces(&town, grid, way, |p| point(&m, p), walks);
                    None
                });
                next.map_or(Part::Walks(0), Part::Streets)
            }
            Part::Walks(row) => {
                let end = row + SIZE / SHADES;
                self.painter.sidewalks(row..end, &self.walks, &self.pixels, &mut { MAX_WORK });
                if end < SIZE { Part::Walks(end) } else { Part::Cover(0) }
            }
            Part::Finish => {
                self.painter.adjust_edges(&mut self.pixels);
                raster::filter_gaps(&mut self.pixels, grid.step > 1.);
                // A coarse cell is wider than they are.
                if grid.step < 1. { for &line in &self.refuges { raster::refuge(grid, &mut self.pixels, line); } }
                self.painter.land.open_highways(grid, &self.highways, &self.pixels, &mut { MAX_WORK });
                return true;
            }
        };
        false
    }

    /// Every tile's zones and roofs before any cover: a lot runs across
    /// the seam between two tiles. Returns the tile to go on with.
    fn built<'a>(&mut self, done: usize, model: impl Fn(TileId) -> Mat4, plans: impl Iterator<Item = &'a Plan>, details: &Nearby) -> Option<usize> {
        let grid = self.grid;
        let before = self.painter.traced();
        for (i, plan) in plans.enumerate().skip(done) {
            if self.painter.traced() - before > TRACED { return Some(i); }
            let project = cell(grid, model(plan.tile));
            self.painter.zones(&plan.land, project);
            for part in plan.parts.iter().filter(|p| p.min_height < 3. || p.canopy()) {
                let centre = project((Vec2::from(part.min) + Vec2::from(part.max)) * 0.5);
                let reach = Vec2::from(part.min).distance(Vec2::from(part.max)) * (0.5 / grid.step);
                if centre.cmpgt(Vec2::splat(-reach)).all() && centre.cmplt(Vec2::splat(land::SIZE as f32 + reach)).all() {
                    self.painter.roof(&plan.points, &plan.rings[part.rings.clone()], project);
                }
            }
        }
        for (tile, d) in &details.tiles {
            self.painter.zones(&d.land, cell(grid, model(*tile)));
        }
        None
    }

    fn roads(&mut self, model: impl Fn(TileId) -> Mat4) {
        let mut all = vec![];
        for tile in &self.networks {
            let m = model(tile.id);
            // Most of a tile is off the grid. Our own paint is cut by the
            // roads a little past it.
            let limit = Vec2::splat(self.grid.span() * 0.5 + 60.);
            for way in &tile.network.ways {
                let (low, high) = way.line.iter().fold((Vec2::INFINITY, Vec2::NEG_INFINITY), |(lo, hi), &p| {
                    let p = point(&m, p);
                    (lo.min(p), hi.max(p))
                });
                if !(low.cmple(limit).all() && high.cmpge(-limit).all()) { continue; }
                let last = way.line.len().saturating_sub(2);
                all.extend(way.line.windows(2).enumerate().map(|(i, w)| raster::Segment {
                    a: point(&m, w[0]), b: point(&m, w[1]), half: way.half,
                    ends: [i == 0, i == last].map(|end| end && way.ring.is_none()), structure: way.structure, class: way.class,
                }));
            }
            self.refuges.extend(tile.network.refuges.iter().map(|l| l.map(|p| point(&m, p))));
            for ring in &tile.network.rings {
                raster::island(self.grid, &mut self.islands, point(&m, ring.centre), ring.radius - ring.half);
            }
        }
        let cuts = Cuts::under(&mut all, &self.route, &self.overhead[0]);
        let mut segments = vec![];
        let mut joined = vec![];
        for s in &all {
            let first = segments.len();
            if !s.structure {
                cuts.outside(s.a, s.b, |a, b| segments.push(raster::Segment { a, b, ends: [s.ends[0] || a != s.a, s.ends[1] || b != s.b], ..*s }));
            } else if Overhead::holds(&self.overhead[1], s.a, s.b) || follows(s.a, s.b, &self.route) && !Overhead::holds(&self.overhead[0], s.a, s.b) {
                segments.push(*s);
                joined.push(s);
            }
            if s.class >= Class::Trunk { self.highways.extend_from_slice(&segments[first..]); }
        }
        let spans = joined.into_iter().filter(|s| s.on_grid(self.grid)).map(|s| ([s.a, s.b], s.half));
        let decks = Decks::new(spans.chain(self.tunnels.drain(..)));
        for tile in &mut self.networks {
            let back = model(tile.id).inverse();
            tile.cuts = cuts.placed(|p| point(&back, p));
            tile.decks = decks.over(tile.network.rails().map(|s| s.ends), |p| point(&back, p));
        }
        // Whole tiles so far, several times the map.
        segments.retain(|s| s.on_grid(self.grid));
        self.roads = Some(raster::Drawing::new(self.grid, segments, MAX_WORK));
    }
}
