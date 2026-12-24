//! Draws the next map around a new anchor, one part per frame: a whole
//! map takes several frames' time and the car needs one every 48 m.
use super::{follows, land, raster, Overhead, tiles, Class, GeoFrame, MAX_WORK, Nearby, Plan, SIZE, SPAN, TileId, Vec2, Vec3, Vec3Swizzles};
use crate::analysis::route::{geographic, local_position};
use crate::render::layers::underpass::{Cuts, Decks};
use glam::Mat4;

#[derive(Clone, Copy)]
enum Part {
    Built,
    Soften,
    Shade(usize),
    Cover,
    Roads,
    Lanes(usize),
    Ends,
    Paths,
    Walks(usize),
    Finish,
}

/// Metres between marks along a footway.
const WALK: f32 = 12.;
/// Frames for the roads, the costliest part.
const BANDS: usize = 4;

pub(super) struct Redraw {
    pub anchor: (f64, f64),
    pub tiles: Vec<TileId>,
    /// Built with the roads. The shown ones stay until the map is done.
    pub networks: Vec<tiles::Tile>,
    /// The `Nearby::revision` drawn.
    pub details: u64,
    pub decks: u64,
    pub pixels: Vec<u8>,
    pub islands: Vec<u8>,
    pub painter: land::Painter,
    /// The driven path about the anchor.
    route: Vec<Vec2>,
    /// The decks above it, and the bridges at its level.
    overhead: [Vec<Vec<Vec2>>; 2],
    highways: Vec<raster::Segment>,
    roads: Option<raster::Drawing>,
    walks: land::Walks,
    part: Part,
}

fn point(m: &Mat4, p: Vec2) -> Vec2 {
    m.transform_point3(p.extend(0.)).xy()
}

fn cell(m: Mat4) -> impl Fn(Vec2) -> Vec2 + Copy {
    move |p| (point(&m, p) / SPAN + 0.5) * land::SIZE as f32
}

/// The nearest place to put an anchor. All maps in a tile share their pixels
/// (and the cells of hillside.rs), so a new one draws the same kerbs and the
/// same ground: rounding never moves a house, nor a block of the town.
fn lattice(at: (f64, f64)) -> (f64, f64) {
    const STEP: f64 = land::BLOCK as f64 * SPAN as f64 / SIZE as f64;
    let from = TileId::containing(at.0, at.1, 14).center();
    let (e, n) = local_position(from, at);
    geographic(from, (e / STEP).round() * STEP, (n / STEP).round() * STEP)
}

impl Redraw {
    pub fn new(geo: &GeoFrame, route: Vec<[f32; 2]>, tiles: Vec<TileId>, networks: Vec<tiles::Tile>, details: u64, overhead: &Overhead) -> Self {
        let anchor = lattice(geo.car());
        let to_map = geo.enu_to_scene(anchor).inverse();
        Self {
            anchor, tiles, networks, details,
            decks: overhead.version,
            overhead: overhead.about(anchor),
            pixels: vec![0; SIZE * SIZE],
            islands: vec![0; SIZE * SIZE],
            painter: land::Painter::new(land::Land::default()),
            route: route.into_iter().map(|[x, z]| to_map.transform_point3(Vec3::new(x, 0., z)).xy()).collect(),
            highways: vec![],
            roads: None,
            walks: Default::default(),
            part: Part::Built,
        }
    }

    /// Draws one part. True when the map is complete.
    pub fn step<'a>(&mut self, geo: &GeoFrame, plans: impl Iterator<Item = &'a Plan> + Clone, details: &Nearby) -> bool {
        // Independent of the car and of the correction in use.
        let to_map = geo.enu_to_scene(self.anchor).inverse();
        let model = |tile: TileId| to_map * geo.enu_to_scene(tile.center());
        self.part = match self.part {
            Part::Built => {
                self.built(model, plans, details);
                Part::Soften
            }
            Part::Soften => {
                self.painter.soften();
                Part::Shade(0)
            }
            Part::Shade(row) => {
                let end = row + SIZE / 2;
                self.painter.shade(row..end);
                if end < SIZE { Part::Shade(end) } else { Part::Roads }
            }
            Part::Cover => {
                for plan in plans.clone() {
                    self.painter.cover(&plan.land, cell(model(plan.tile)));
                }
                for (tile, d) in &details.tiles {
                    self.painter.cover(&d.land, cell(model(*tile)));
                }
                for plan in plans {
                    self.painter.tracks(&plan.land, cell(model(plan.tile)));
                }
                Part::Finish
            }
            Part::Roads => {
                tiles::refresh(&mut self.networks, plans, details);
                self.roads(model);
                Part::Lanes(0)
            }
            Part::Lanes(row) => {
                let end = (row + SIZE / BANDS).min(SIZE);
                if let Some(roads) = &mut self.roads { roads.band(row..end, &mut self.pixels); }
                if end < SIZE { Part::Lanes(end) } else { Part::Ends }
            }
            Part::Ends => {
                // Explicit land polygons painted next take precedence over inferred paving.
                if let Some(roads) = &self.roads {
                    self.painter.aisles(&roads.segments, &self.pixels, &mut { MAX_WORK });
                    self.painter.land.street_ends(&roads.segments, &self.pixels, &mut { MAX_WORK });
                }
                Part::Paths
            }
            Part::Paths => {
                if let Some(roads) = &self.roads {
                    let walked = details.tiles.iter().any(|(_, d)| !d.roads.is_empty()).then(|| details.tiles.iter().flat_map(|(tile, d)| {
                        let project = cell(model(*tile));
                        let paths = d.roads.iter().filter(|r| r.class == Class::Footway).flat_map(|r| r.line.windows(2)).filter(move |w| {
                            // Most of a tile is out of reach.
                            let (a, b) = (Vec2::from(w[0]), Vec2::from(w[1]));
                            land::matters(project((a + b) * 0.5), a.distance(b) * (land::SIZE as f32 / SPAN))
                        }).flat_map(|w| {
                            let (a, b) = (Vec2::from(w[0]), Vec2::from(w[1]));
                            let steps = (a.distance(b) / WALK).ceil().min(200.);
                            (0..=steps as usize).map(move |k| a.lerp(b, k as f32 / steps.max(1.)))
                        });
                        d.crossings.iter().map(|c| Vec2::from(c.at)).chain(paths).map(project)
                    }));
                    self.walks = self.painter.walks(&roads.segments, walked);
                }
                Part::Walks(0)
            }
            Part::Walks(row) => {
                let end = row + SIZE / 2;
                self.painter.sidewalks(row..end, &self.walks, &self.pixels, &mut { MAX_WORK });
                if end < SIZE { Part::Walks(end) } else { Part::Cover }
            }
            Part::Finish => {
                raster::filter_gaps(&mut self.pixels);
                self.painter.land.open_highways(&self.highways, &self.pixels, &mut { MAX_WORK });
                return true;
            }
        };
        false
    }

    /// Every tile's zones and roofs before any cover: a lot runs across
    /// the seam between two tiles.
    fn built<'a>(&mut self, model: impl Fn(TileId) -> Mat4, plans: impl Iterator<Item = &'a Plan>, details: &Nearby) {
        for plan in plans {
            let project = cell(model(plan.tile));
            self.painter.zones(&plan.land, project);
            for part in plan.parts.iter().filter(|p| p.min_height < 3. || p.canopy()) {
                let centre = project((Vec2::from(part.min) + Vec2::from(part.max)) * 0.5);
                let reach = Vec2::from(part.min).distance(Vec2::from(part.max)) * (0.5 * land::SIZE as f32 / SPAN);
                if centre.cmpgt(Vec2::splat(-reach)).all() && centre.cmplt(Vec2::splat(land::SIZE as f32 + reach)).all() {
                    self.painter.roof(&plan.points, &plan.rings[part.rings.clone()], project);
                }
            }
        }
        for (tile, d) in &details.tiles {
            self.painter.zones(&d.land, cell(model(*tile)));
        }
    }

    fn roads(&mut self, model: impl Fn(TileId) -> Mat4) {
        let mut all = vec![];
        for tile in &self.networks {
            let m = model(tile.id);
            for way in &tile.network.ways {
                let last = way.line.len().saturating_sub(2);
                all.extend(way.line.windows(2).enumerate().map(|(i, w)| raster::Segment {
                    a: point(&m, w[0]), b: point(&m, w[1]), half: way.half,
                    ends: [i == 0, i == last].map(|end| end && way.ring.is_none()), structure: way.structure, class: way.class,
                }));
            }
            for ring in &tile.network.rings {
                raster::island(&mut self.islands, point(&m, ring.centre), ring.radius - ring.half);
            }
        }
        let cuts = Cuts::under(&mut all, &self.route);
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
        let decks = Decks::new(joined.into_iter().filter(|s| s.on_grid()).map(|s| ([s.a, s.b], s.half)));
        for tile in &mut self.networks {
            let back = model(tile.id).inverse();
            tile.cuts = cuts.placed(|p| point(&back, p));
            tile.decks = decks.over(tile.network.rails().map(|s| s.ends), |p| point(&back, p));
        }
        // Whole tiles so far, several times the map.
        segments.retain(raster::Segment::on_grid);
        self.roads = Some(raster::Drawing::new(segments, MAX_WORK));
    }
}
