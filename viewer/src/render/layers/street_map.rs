//! Signed distance to the union of ground roads, in a local east/north
//! square. Sampling cost stays constant even at complex junctions.
//! The recorded surface takes priority in the aerial shader. A second,
//! coarser square carries the map on to where the haze closes.
mod arcs;
pub mod junctions;
pub mod land;
pub mod network;
mod redraw;
pub mod raster;
pub mod seen;
pub mod strokes;
pub mod tiles;
pub mod town;
pub mod walks;

use super::bridges::{Overhead, ALONGSIDE};
use super::buildings_mesh::{GroundKey, Plan};
use super::laid::streets::{Mapped, REACH};
use crate::analysis::crossings::Zebra;
use crate::analysis::geo::GeoFrame;
use crate::analysis::geometry::foot;
use crate::scenery::details::{Class, Nearby};
use crate::scenery::{tile::around, TileId};
use glam::{Vec2, Vec3, Vec3Swizzles};
use std::rc::Rc;

pub const SIZE: usize = 512;
const STEP: f32 = 0.75;
pub const SPAN: f32 = SIZE as f32 * STEP;

/// A square of `SIZE` × `SIZE` cells about an anchor.
#[derive(Clone, Copy, Debug)]
pub struct Grid {
    /// Metres per cell.
    step: f32,
    /// Metres between the places asked for a sidewalk (walks.rs).
    pitch: f32,
    /// How far the car gets from the anchor before the next map.
    leash: f32,
}

const NEAR: Grid = Grid { step: STEP, pitch: walks::PITCH, leash: 48. };
/// Reaches [`FAR_REACH`] from the car on every side. Distances, unlike
/// coverage, keep a narrow road whole in cells this large.
const FAR: Grid = Grid { step: 2., pitch: 12., leash: 130. };
/// The haze is complete there (haze.rs).
const FAR_REACH: f32 = crate::render::haze::HAZE_END as f32;
/// Metres past that before a tile is let go, or it would come and go.
const HELD: f64 = 120.;
const _: () = assert!(FAR.leash + FAR_REACH < 0.96 * 0.5 * SIZE as f32 * FAR.step);

impl Grid {
    const fn span(self) -> f32 {
        SIZE as f32 * self.step
    }

    /// The cell at `m` metres from the middle, along either axis.
    fn cell(self, m: f32) -> f32 {
        m / self.step + SIZE as f32 * 0.5
    }

    /// The cell or the edge of the grid.
    fn index(self, m: f32) -> usize {
        self.cell(m).clamp(0., SIZE as f32) as usize
    }

    fn place(self, p: Vec2) -> Vec2 {
        Vec2::new(self.cell(p.x), self.cell(p.y))
    }

    fn metres(self, cell: f32) -> f32 {
        (cell - SIZE as f32 * 0.5) * self.step
    }

    /// In blocks, the units a town is told by.
    fn in_blocks(self, metres: f32) -> usize {
        (metres / (land::BLOCK as f32 * self.step)).round() as usize
    }
}

pub const RIM: f32 = 4.;
/// From the driven route to a motorway's opposite carriageway.
const BESIDE: f32 = 45.;
const MAX_WORK: usize = 6_000_000;

/// Whether the driven route runs beside a–b, in the same frame.
fn follows(a: Vec2, b: Vec2, route: &[Vec2]) -> bool {
    let gap = |p: Vec2, a: Vec2, b: Vec2| p.distance_squared(foot(p, a, b));
    let dir = (b - a).normalize_or_zero();
    route.windows(2).any(|w| {
        // Either may be much longer than the other.
        let near = gap((w[0] + w[1]) * 0.5, a, b).min(gap((a + b) * 0.5, w[0], w[1]));
        // Steeper crossings are lifted over the route (bridges.rs).
        near < BESIDE * BESIDE && dir.perp_dot((w[1] - w[0]).normalize_or_zero()).abs() < ALONGSIDE
    })
}

/// What a map is drawn from.
#[derive(Clone, Default, PartialEq)]
struct Source {
    /// In no order of nearness: that changes on the way.
    tiles: Vec<GroundKey>,
    /// The `Nearby::content`. A new cut about the car changes nothing: the
    /// near map lies within any, and the far one is in the haze past it.
    details: u64,
    /// Whether slow frames withdrew them. The far map waits until they are back.
    bare: bool,
    /// The [`Overhead::version`].
    decks: u64,
}

/// One map, until the next is complete.
#[derive(Default)]
pub struct Level {
    anchor: Option<(f64, f64)>,
    source: Source,
    pixels: Vec<u8>,
    /// The middles of roundabouts, 255 well inside.
    islands: Vec<u8>,
    pub land: land::Land,
    /// The next map, drawn a part per frame.
    redraw: Option<redraw::Redraw>,
    pub revision: u64,
}

impl Level {
    /// Road distance and islands, interleaved for the shader.
    pub fn texture(&self) -> impl ExactSizeIterator<Item = [u8; 2]> + '_ {
        self.pixels.iter().zip(&self.islands).map(|(&p, &i)| [p, i])
    }

    fn away(&self, geo: &GeoFrame) -> f32 {
        self.anchor.map_or(f32::INFINITY, |a| geo.to_scene(a.0, a.1).length())
    }

    fn beyond_kerb(&self, rows: [[f32; 4]; 2], [x, z]: [f32; 2]) -> Option<f32> {
        self.anchor?;
        let [u, v] = rows.map(|r| (x * r[0] + z * r[1] + r[2]) * SIZE as f32 - 0.5);
        if ![u, v].iter().all(|p| (0. ..SIZE as f32 - 1.).contains(p)) { return None; }
        let i = v as usize * SIZE + u as usize;
        let row = |i: usize| f32::from(self.pixels[i]) * (1. - u.fract()) + f32::from(self.pixels[i + 1]) * u.fract();
        Some(RIM * (1. - (row(i) * (1. - v.fract()) + row(i + SIZE) * v.fract()) * (2. / 255.)))
    }

    /// Two affine rows from scene (x,z,1) to texture UV.
    fn placement(&self, grid: Grid, geo: &GeoFrame) -> [[f32; 4]; 2] {
        let Some(anchor) = self.anchor else { return [[0.; 4]; 2] };
        let inv = geo.enu_to_scene(anchor).inverse();
        [0, 1].map(|i| [inv.x_axis[i] / grid.span(), inv.z_axis[i] / grid.span(), inv.w_axis[i] / grid.span() + 0.5, 1.])
    }
}

#[derive(Default)]
pub struct StreetMap {
    pub near: Level,
    pub far: Level,
    /// The networks of the near map.
    tiles: Vec<tiles::Tile>,
    /// What the sidewalks of both maps and of our own road go by.
    pub town: town::Town,
    /// Bridges above our road, which are not part of this map.
    pub overhead: Rc<Overhead>,
    /// Grows with the tiles, but not when the map around the car is drawn anew.
    pub known: u64,
}

impl StreetMap {
    /// The middle of the near map (lat, lon).
    pub fn anchor(&self) -> Option<(f64, f64)> {
        self.near.anchor
    }

    pub fn pixels(&self) -> &[u8] {
        &self.near.pixels
    }

    pub fn revision(&self) -> u64 {
        self.near.revision
    }

    /// Each tile's roads and paint, while the map is drawn.
    pub fn networks(&self) -> impl Iterator<Item = &tiles::Tile> {
        self.tiles.iter().filter(|_| self.near.anchor.is_some())
    }

    /// The streets around the car, in the scene of `geo`. None without a map
    /// there.
    pub fn around(&self, geo: &GeoFrame) -> Option<Mapped> {
        let car = geo.car();
        self.networks().find(|t| TileId::containing(car.0, car.1, t.id.z) == t.id)?;
        let mut found = Mapped::default();
        for t in self.networks() {
            let to = geo.enu_to_scene(t.id.center());
            let place = |p: Vec2| to.transform_point3(p.extend(0.)).xz();
            let here = to.inverse().transform_point3(Vec3::ZERO).xy();
            let before = found.roads.len();
            for way in &t.network.ways {
                let reach = Vec2::splat(REACH + way.half);
                let near = |w: &[Vec2]| w[0].min(w[1]).cmple(here + reach).all() && w[0].max(w[1]).cmpge(here - reach).all();
                // A deck only makes sense as a whole.
                if way.structure && !way.line.windows(2).any(near) { continue; }
                let last = way.line.len().saturating_sub(2);
                found.roads.extend(way.line.windows(2).enumerate().filter(|(_, w)| way.structure || near(w)).map(|(i, w)| raster::Segment {
                    a: place(w[0]), b: place(w[1]), half: way.half,
                    ends: [i == 0, i == last].map(|end| end && way.ring.is_none()), structure: way.structure, class: way.class,
                }));
            }
            found.coarse += usize::from(t.coarse && found.roads.len() > before);
            found.refuges.extend(t.network.refuges.iter().map(|l| l.map(place)).filter(|l| l[0].length() < REACH));
            found.islands.extend(t.network.rings.iter().map(|r| (place(r.centre), r.radius - r.half)).filter(|(p, r)| *r >= 1. && p.length() < REACH + r));
        }
        Some(found)
    }

    /// The zebras within a few car lengths, in the scene of `geo`.
    pub fn zebras(&self, geo: &GeoFrame) -> Vec<Zebra> {
        self.networks().filter(|t| !t.network.zebras.is_empty()).flat_map(|t| {
            let to = geo.enu_to_scene(t.id.center()).as_dmat4();
            t.network.zebras.iter().map(move |z| {
                let at = to.transform_point3(glam::dvec3(z.at[0], z.at[1], 0.));
                let along = to.transform_vector3(glam::dvec3(z.along[0], z.along[1], 0.));
                Zebra { at: [at.x, at.z], along: [along.x, along.z], half: z.half }
            })
        }).filter(|z| z.at[0].hypot(z.at[1]) < 30.).collect()
    }

    /// Whether the next near map is being drawn.
    pub fn redrawing(&self) -> bool {
        self.near.redraw.is_some()
    }

    pub fn clear(&mut self) {
        for level in [&mut self.near, &mut self.far] {
            (level.anchor, level.redraw) = (None, None);
        }
        self.town = town::Town::default();
    }

    /// Tile geometry is immutable and survives a building detail upgrade.
    /// Redraw only on tile changes or when we leave the middle of a map.
    /// `route` is the driven path in the scene, up to so many metres each
    /// way. A tile that loaded without a plan has nothing on the map. True
    /// while a next map is being drawn: call again next frame. `turn` puts a
    /// part off.
    pub fn update<'a>(&mut self, geo: &GeoFrame, route: impl Fn(f32) -> Vec<[f32; 2]>, loaded: impl Iterator<Item = (TileId, Option<&'a Plan>)> + Clone, details: &Nearby, mut turn: impl FnMut() -> bool) -> bool {
        // Those far along the road come in time.
        let (lat, lon) = geo.car();
        let [near, held] = [0., HELD].map(|more| around(lat, lon, f64::from(FAR_REACH) + more, 14, 16));
        let old = self.near.source.tiles.clone();
        let features = loaded.clone().filter_map(|(_, plan)| plan).filter(move |p| near.contains(&p.tile) || held.contains(&p.tile) && old.iter().any(|k| k.id == p.tile));
        let mut tiles: Vec<_> = features.clone().map(|p| p.ground_key).collect();
        tiles.sort_unstable();
        // Not one from before the first tile came, nor of another place.
        let useful = |level: &Level, grid: Grid| level.away(geo) < grid.span() * 0.25 && (tiles.is_empty() || !level.source.tiles.is_empty());
        let near = useful(&self.near, NEAR);
        // The next map asks the town about its sidewalks.
        if !self.town.learn(loaded, details, || !near || turn()) { return true; }
        // The far map shares the networks of the near one and waits for it,
        // unless there is none yet.
        let mut levels = [(NEAR, &mut self.near, details.tiles.is_empty()), (FAR, &mut self.far, false)];
        if near && !useful(levels[1].1, FAR) { levels.swap(0, 1); }
        for (grid, level, bare) in levels {
            let source = Source { tiles: tiles.clone(), details: details.content, bare, decks: self.overhead.version };
            if level.away(geo) < grid.leash && level.source == source {
                level.redraw = None;
                continue;
            }
            // One that has begun goes on whatever arrives: starting over for
            // every tile would never end while a drive loads. The next one
            // has it all.
            if level.redraw.as_ref().is_none_or(|r| geo.to_scene(r.anchor.0, r.anchor.1).length() > grid.leash) {
                let route = route(grid.span() * 0.5);
                level.redraw = Some(redraw::Redraw::new(grid, geo, route, source, self.tiles.clone(), &self.overhead));
            }
            // Nothing useful on screen: don't wait. The haze hides that the
            // far map is late.
            let whole = grid.step == NEAR.step && !near;
            if !whole && !turn() { return true; }
            // At several times the speed the car would outrun one part per frame.
            let late = (1.5 * grid.leash..f32::INFINITY).contains(&level.away(geo));
            let mut parts = if whole { usize::MAX } else if late { 3 } else { 1 };
            while let Some(mut next) = level.redraw.take() {
                parts -= 1;
                if next.step(geo, features.clone(), details, &self.town) {
                    if grid.step == NEAR.step {
                        let same = self.tiles.iter().map(|t| Rc::as_ptr(&t.network)).eq(next.networks.iter().map(|t| Rc::as_ptr(&t.network)));
                        self.known += u64::from(!same);
                        self.tiles = next.networks;
                    }
                    *level = Level { anchor: Some(next.anchor), source: next.source, pixels: next.pixels, islands: next.islands, land: next.painter.land, redraw: None, revision: level.revision + 1 };
                    break;
                }
                level.redraw = Some(next);
                if parts == 0 { break; }
            }
            return true;
        }
        false
    }

    /// Metres from the drawn kerb to scene (x, z), up to `RIM`. None off
    /// the near map. `rows` is the [`Self::placement`].
    pub fn beyond_kerb(&self, rows: [[f32; 4]; 2], at: [f32; 2]) -> Option<f32> {
        self.near.beyond_kerb(rows, at)
    }

    /// Keep street furniture on land. Include the neighbouring cells
    /// because the ground shader filters the bank over a texel.
    pub fn wet(&self, rows: [[f32; 4]; 2], [x, z]: [f32; 2]) -> bool {
        let [u, v] = rows.map(|[a, b, c, _]| ((a * x + b * z + c) * SIZE as f32).floor() as i32);
        let cells = |k: i32| k.saturating_sub(1).max(0) as usize..k.saturating_add(2).clamp(0, SIZE as i32) as usize;
        cells(v).any(|j| cells(u).any(|i| self.near.land.kinds.get(j * SIZE + i).is_some_and(|k| k[3] > 127)))
    }

    pub fn placement(&self, geo: &GeoFrame) -> [[f32; 4]; 2] {
        self.near.placement(NEAR, geo)
    }

    /// The far map's [`Self::placement`].
    pub fn beyond(&self, geo: &GeoFrame) -> [[f32; 4]; 2] {
        self.far.placement(FAR, geo)
    }
}

/// What [`StreetMap::update`] takes.
#[cfg(test)]
pub fn loaded<'a>(plans: impl IntoIterator<Item = &'a Plan>) -> impl Iterator<Item = (TileId, Option<&'a Plan>)> + Clone {
    plans.into_iter().map(|p| (p.tile, Some(p))).collect::<Vec<_>>().into_iter()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::geo::Registration;
    use crate::analysis::pose::{pose_at, Poses};
    use crate::analysis::route::{add_fix, geographic};

    /// Frames of a drive east at 10 m/s over `tenths` of a second, `to`
    /// metres east of the middle of `id` after 30 s.
    fn drive(id: TileId, tenths: i32, to: f64) -> impl Fn(f64) -> GeoFrame {
        let mut route = vec![];
        for i in 0..=tenths {
            let (lat, lon) = geographic(id.center(), f64::from(i) - 300. + to, 0.);
            add_fix(&mut route, f64::from(i) / 10., lat, lon, 0.);
        }
        move |t| Registration::default().at(&route, Poses::Gps(&route), pose_at(&route, t).as_ref(), t).unwrap()
    }

    #[test]
    fn corrected_scene_follows_the_same_cached_tile_in_both_hemispheres() {
        for lat in [-34_f64, 25., 47., 66.] {
            let id = TileId::containing(lat.to_radians(), 0.3, 14);
            let geo = drive(id, 300, 0.)(30.);
            let lines = vec![network::tests::road(crate::scenery::details::Class::Residential, false, &[[-40., 20.], [40., 20.]])];
            use crate::scenery::mvt::ground::{Areas, Patch, Surface};
            let land = Areas {
                points: vec![[10., 5.], [20., 5.], [20., 15.], [10., 15.]],
                rings: std::iter::once(0..4).collect(),
                patches: vec![Patch::new(0..1, Surface::Water)],
                ..Default::default()
            };
            let mut plan = Plan::new(id, &Default::default());
            (plan.roads, plan.land) = (lines, land);
            let tiles = loaded([&plan]);
            let details = Nearby::default();
            let mut field = StreetMap::default();
            field.update(&geo, |_| vec![], tiles.clone(), &details, || true);
            let corrected = geo.corrected(2., 1., 0.04);
            field.update(&corrected, |_| vec![], tiles, &details, || true);
            assert_eq!(field.revision(), 1);
            let at = |north| {
                let (lat, lon) = geographic(id.center(), 15., north);
                let p = corrected.to_scene(lat, lon);
                let [x, y] = field.placement(&corrected).map(|[a, b, c, _]| ((a * p.x + b * p.z + c) * SIZE as f32) as usize);
                x + SIZE * y
            };
            assert!(field.pixels()[at(20.)] > 200 && field.pixels()[at(10.)] == 0);
            let kerb = |north| {
                let (lat, lon) = geographic(id.center(), 15., north);
                field.beyond_kerb(field.placement(&corrected), corrected.to_scene(lat, lon).xz().to_array()).unwrap()
            };
            assert!(kerb(20.) < -2. && kerb(10.) > 3.9);
            assert_eq!([20., 10.].map(|north| field.near.land.kinds[at(north)][3]), [0, 255]);
            assert_eq!([20., 10.].map(|north| {
                let (lat, lon) = geographic(id.center(), 15., north);
                field.wet(field.placement(&corrected), corrected.to_scene(lat, lon).xz().to_array())
            }), [false, true]);
            field.clear();
            assert_eq!(field.placement(&geo), [[0.; 4]; 2]);
        }
    }

    #[test]
    fn a_new_tile_reaches_a_paused_map() {
        let id = TileId::containing(0.82, 0.3, 14);
        // We stop at the border of the next one.
        let border = id.width_m() as f32 / 2.;
        let geo = drive(id, 300, f64::from(border))(30.);
        let plan = |id, line: &[[f32; 2]]| {
            let mut plan = Plan::new(id, &Default::default());
            plan.roads = vec![network::tests::road(Class::Residential, false, line)];
            plan
        };
        let plans = [plan(id, &[[border - 90., 9.], [border + 90., 30.]]), plan(TileId { x: id.x + 1, ..id }, &[[-60. - border, -50.], [60. - border, -50.]])];
        let details = Nearby::default();
        let mut paused = StreetMap::default();
        paused.update(&geo, |_| vec![], loaded(&plans[..0]), &details, || true);
        assert_eq!((paused.revision(), paused.networks().count()), (1, 0));
        paused.update(&geo, |_| vec![], loaded(&plans[..1]), &details, || true);
        assert_eq!((paused.revision(), paused.networks().count()), (2, 1), "the first tile shows at once");
        let mut frames = 0;
        while paused.update(&geo, |_| vec![], loaded(&plans), &details, || true) {
            // The paint shown belongs to the map shown.
            assert_eq!(paused.networks().count() as u64, paused.revision() - 1);
            frames += 1;
            assert!(frames < 80);
        }
        let mut whole = StreetMap::default();
        whole.update(&geo, |_| vec![], loaded(&plans), &details, || true);
        assert_eq!((paused.revision(), paused.networks().count()), (3, 2));
        assert!(paused.near.pixels == whole.near.pixels && paused.near.land.cover == whole.near.land.cover);
    }

    #[test]
    fn a_late_basemap_replaces_regional_ground_once_even_when_paused() {
        use crate::scenery::{details::Details, mvt::ground::{Areas, Patch, Surface}, region::Region};
        let id = TileId::containing(0.82, 0.3, 14);
        let geo = drive(id, 300, 0.)(30.);
        let survey = Details {
            regional: Some(Region {
                bounds: [[0., 0.], [1., 1.]], buildings: Some(Default::default()), ..Default::default()
            }),
            roads: vec![network::tests::road(Class::Residential, false, &[[0.46, 0.5], [0.54, 0.5]])],
            ..Default::default()
        };
        let surveyed = Plan::regional(id, None, &survey).unwrap();
        let land = Areas {
            points: vec![[-20., -20.], [20., -20.], [20., 20.], [-20., 20.]],
            rings: std::iter::once(0..4).collect(),
            patches: vec![Patch::new(0..1, Surface::Water)],
            ..Default::default()
        };
        let mut base = Plan::around(id, &Default::default(), land, vec![]);
        base.roads.push(network::tests::road(Class::Residential, false, &[[-80., 35.], [80., 35.]]));
        let merged = Plan::regional(id, Some(base), &survey).unwrap();
        let nearby = Nearby::default();
        let mut field = StreetMap::default();
        for (revision, plan) in [(1, &surveyed), (2, &merged)] {
            let mut frames = 0;
            while field.update(&geo, |_| vec![], loaded([plan]), &nearby, || true) {
                frames += 1;
                assert!(frames < 100);
            }
            assert_eq!((field.revision(), field.known, field.town.version), (revision, revision, revision));
            assert_eq!(field.wet(field.placement(&geo), [0., 0.]), revision == 2);
        }
        let again = Plan::regional(id, Some(merged), &survey).unwrap();
        assert!(!field.update(&geo, |_| vec![], loaded([&again]), &nearby, || true));
    }

    #[test]
    fn a_map_drawn_in_parts_matches_one_drawn_at_once() {
        let id = TileId::containing(0.82, 0.3, 14);
        let at = drive(id, 600, 0.);
        let mut plan = Plan::new(id, &Default::default());
        plan.roads = vec![network::tests::road(crate::scenery::details::Class::Residential, false, &[[-90., 9.], [90., 30.]])];
        let details = Nearby::default();
        let mut moving = StreetMap::default();
        moving.update(&at(30.), |_| vec![], loaded([&plan]), &details, || true);
        assert!(moving.revision() == 1 && !moving.redrawing(), "the first map is whole");
        while moving.update(&at(30.), |_| vec![], loaded([&plan]), &details, || true) {}
        let (before, geo) = (moving.placement(&at(36.)), at(36.));
        let mut frames = 1;
        while moving.update(&geo, |_| vec![], loaded([&plan]), &details, || true) && moving.redrawing() {
            // The old map stays until the new one is complete.
            assert!(moving.revision() == 1 && moving.placement(&geo) == before);
            frames += 1;
        }
        // At 130 km/h the next one is due after 80. Each part may wait for one.
        assert!((4..30).contains(&frames) && moving.revision() == 2, "{frames}");
        let mut whole = StreetMap::default();
        whole.update(&geo, |_| vec![], loaded([&plan]), &details, || true);
        assert!(moving.near.pixels == whole.near.pixels && moving.near.land.cover == whole.near.land.cover);
        // Nearly outrun, it takes fewer.
        while moving.update(&geo, |_| vec![], loaded([&plan]), &details, || true) {}
        let (geo, mut late) = (at(44.), 1);
        while moving.update(&geo, |_| vec![], loaded([&plan]), &details, || true) && moving.redrawing() { late += 1; }
        assert!((2..=frames / 2).contains(&late) && moving.revision() == 3, "{late}");
    }

    #[test]
    fn railway_land_is_green_but_for_the_ballast_of_its_tracks() {
        use crate::scenery::details::Details;
        use crate::scenery::mvt::ground::{Areas, Patch, Surface};
        let id = TileId::containing(0.82, 0.3, 14);
        let geo = drive(id, 300, 0.)(30.);
        // Both maps know the land, one knows the track along y = 20.
        let land = Areas {
            points: vec![[-90., 5.], [90., 5.], [90., 60.], [-90., 60.]],
            rings: std::iter::once(0..4).collect(),
            patches: vec![Patch::new(0..1, Surface::Railway)],
            ..Default::default()
        };
        let again = land.clone();
        let mut plan = Plan::new(id, &Default::default());
        plan.land = land;
        plan.land.track(vec![[-90., 20.], [90., 20.]], 1.435, crate::scenery::mvt::ground::TrackBed::Ballast, 1.);
        let details = Nearby { tiles: vec![(id, std::rc::Rc::new(Details { land: again, ..Default::default() }))], revision: 1, ..Default::default() };
        let mut field = StreetMap::default();
        field.update(&geo, |_| vec![], loaded([&plan]), &details, || true);
        let green = |north| {
            let (lat, lon) = geographic(id.center(), 10., north);
            let p = geo.to_scene(lat, lon);
            let [x, y] = field.placement(&geo).map(|[a, b, c, _]| ((a * p.x + b * p.z + c) * SIZE as f32) as usize);
            field.near.land.kinds[x + SIZE * y][0]
        };
        assert_eq!([10., 16., 20., 24., 50.].map(green), [255, 255, 0, 255, 255]);
    }

    #[test]
    fn openfreemap_water_is_not_buried_by_overture_land_cover() {
        use crate::scenery::details::Details;
        use crate::scenery::mvt::ground::{Areas, Patch, Surface};
        let id = TileId::containing(0.82, 0.3, 14);
        let geo = drive(id, 300, 0.)(30.);
        let mut plan = Plan::new(id, &Default::default());
        plan.land = Areas {
            points: vec![[-20., -20.], [20., -20.], [20., 20.], [-20., 20.]],
            rings: std::iter::once(0..4).collect(),
            patches: vec![Patch::new(0..1, Surface::Water)],
            ..Default::default()
        };
        // Overture covers the whole area with grass/park without water.
        let park = Areas {
            points: vec![[-80., -80.], [80., -80.], [80., 80.], [-80., 80.]],
            rings: std::iter::once(0..4).collect(),
            patches: vec![Patch::new(0..1, Surface::Grass)],
            ..Default::default()
        };
        let details = Nearby { tiles: vec![(id, std::rc::Rc::new(Details { land: park, ..Default::default() }))], revision: 1, ..Default::default() };
        let mut field = StreetMap::default();
        field.update(&geo, |_| vec![], loaded([&plan]), &details, || true);
        let p = geo.to_scene(id.center().0, id.center().1);
        let [x, y] = field.placement(&geo).map(|[a, b, c, _]| ((a * p.x + b * p.z + c) * SIZE as f32) as usize);
        assert_eq!(field.near.land.kinds[x + SIZE * y][3], 255);
    }

    #[test]
    fn a_bridge_joins_the_ground_only_along_the_route() {
        let route: Vec<_> = (0..20).map(|i| Vec2::new(i as f32 * 10., 0.)).collect();
        let deck = |a: [f32; 2], b: [f32; 2]| follows(a.into(), b.into(), &route);
        // Driven over, and the opposite carriageway beside it.
        assert!(deck([60., 1.], [130., 2.]) && deck([130., 32.], [60., 26.]));
        // One straight stretch of route is a single long step.
        assert!(follows(Vec2::new(5., 3.), Vec2::new(25., 3.), &[Vec2::ZERO, Vec2::X * 400.]));
        // Overhead, out of reach, and without a route.
        assert!(!deck([100., -40.], [100., 40.]) && !deck([60., 60.], [130., 60.]));
        assert!(!follows(Vec2::ZERO, Vec2::X, &[]));
    }

    #[test]
    fn the_far_map_goes_on_where_the_near_one_ends() {
        use crate::scenery::mvt::ground::{Areas, Patch, Surface};
        let id = TileId::containing(0.82, 0.3, 14);
        let at = drive(id, 600, 0.);
        let mut plan = Plan::new(id, &Default::default());
        // A street and a narrow drive, at angles to both grids.
        plan.roads = vec![
            network::tests::road(Class::Residential, false, &[[-700., -20.], [700., 90.]]),
            network::tests::road(Class::Service, false, &[[-60., 460.], [30., -460.]]),
        ];
        plan.land = Areas {
            points: vec![[300., -200.], [400., -200.], [400., -100.], [300., -100.]],
            rings: std::iter::once(0..4).collect(),
            patches: vec![Patch::new(0..1, Surface::Water)],
            ..Default::default()
        };
        let mut details = Nearby { revision: 1, ..Default::default() };
        let mut map = StreetMap::default();
        let settle = |map: &mut StreetMap, geo: &GeoFrame, details: &Nearby| while map.update(geo, |_| vec![], loaded([&plan]), details, || true) {};
        settle(&mut map, &at(30.), &details);
        assert_eq!([map.near.revision, map.far.revision], [1; 2]);
        let geo = at(30.);
        let scene = |e: f64, n: f64| {
            let (lat, lon) = geographic(id.center(), e, n);
            geo.to_scene(lat, lon).xz().to_array()
        };
        let kerb = |e: f64, n: f64| [(&map.near, NEAR), (&map.far, FAR)].map(|(level, grid)| level.beyond_kerb(level.placement(grid, &geo), scene(e, n)));
        // The same kerbs, both sides of either road.
        for k in 0..160 {
            for (e, n) in [(f64::from(k) - 180., f64::from(k % 13) - 6. + 35. + 0.0786 * (f64::from(k) - 180.)), (f64::from(k % 9) - 4. - 15. - 0.0978 * 150., 150.)] {
                let [Some(near), Some(far)] = kerb(e, n) else { panic!("{e} {n}") };
                if near.abs() < 2. { assert!((near - far).abs() < 0.4, "{near} {far} at {e} {n}"); }
            }
        }
        // Whole as far as the haze shows them, wherever the car is by then.
        for k in -450..450 {
            let k = f64::from(k);
            for (e, n) in [(k, 35. + 0.0786 * k), (-15. - 0.0978 * k, k)] { assert!(kerb(e, n)[1].unwrap() < -0.4, "{:?} at {e} {n}", kerb(e, n)); }
        }
        let [x, y] = map.beyond(&geo).map(|[a, b, c, _]| { let [x, z] = scene(350., -150.); ((a * x + b * z + c) * SIZE as f32) as usize });
        assert_eq!(map.far.land.kinds[x + SIZE * y][3], 255);
        // A new cut of the same details leaves both. A drive of 100 m leaves this one.
        details.revision = 2;
        settle(&mut map, &at(30.), &details);
        settle(&mut map, &at(40.), &details);
        assert_eq!([map.near.revision, map.far.revision], [2, 1]);
        settle(&mut map, &at(45.), &details);
        assert_eq!(map.far.revision, 2);
        details.content = 1;
        settle(&mut map, &at(45.), &details);
        assert_eq!(map.far.revision, 3);
    }
    #[test]
    fn both_maps_get_done_while_tiles_keep_arriving() {
        let id = TileId::containing(0.82, 0.3, 14);
        let geo = drive(id, 300, 0.)(30.);
        let mut plan = Plan::new(id, &Default::default());
        plan.roads = vec![network::tests::road(Class::Residential, false, &[[-400., 0.], [400., 0.]])];
        let mut map = StreetMap::default();
        let mut details = Nearby::default();
        let mut done = vec![];
        for frame in 0..90 {
            // Something new every few frames, sooner than a map is drawn.
            if frame % 7 == 0 { details.revision += 1; details.content += 1; }
            map.update(&geo, |_| vec![], loaded([&plan]), &details, || true);
            done.push((map.near.revision, map.far.revision));
        }
        assert_eq!(done[0], (1, 0));
        // The far map comes before a better near one.
        assert!(done.iter().position(|d| d.1 == 1).unwrap() < 30 && done.contains(&(1, 1)), "{done:?}");
        assert!(done[89].0 >= 3, "{done:?}");
    }
}
