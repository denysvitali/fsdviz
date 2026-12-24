//! Signed distance to the union of ground roads, in a local east/north
//! square. Sampling cost stays constant even at complex junctions.
//! The recorded surface takes priority in the aerial shader.
pub mod land;
pub mod network;
mod redraw;
pub mod raster;
pub mod seen;
pub mod strokes;
pub mod tiles;
pub mod walks;

use super::bridges::{Overhead, ALONGSIDE};
use super::buildings_mesh::Plan;
use crate::analysis::crossings::Zebra;
use crate::analysis::geo::GeoFrame;
use crate::scenery::details::{Class, Nearby};
use crate::scenery::TileId;
use glam::{Vec2, Vec3, Vec3Swizzles};

pub const SIZE: usize = 512;
const STEP: f32 = 0.75;
pub const SPAN: f32 = SIZE as f32 * STEP;
pub const RIM: f32 = 4.;
/// From the driven route to a motorway's opposite carriageway.
const BESIDE: f32 = 45.;
const MAX_WORK: usize = 6_000_000;

/// Whether the driven route runs beside a–b, in the same frame.
fn follows(a: Vec2, b: Vec2, route: &[Vec2]) -> bool {
    let gap = |p: Vec2, a: Vec2, b: Vec2| {
        let ab = b - a;
        p.distance_squared(a + ab * ((p - a).dot(ab) / ab.length_squared().max(1e-6)).clamp(0., 1.))
    };
    let dir = (b - a).normalize_or_zero();
    route.windows(2).any(|w| {
        // Either may be much longer than the other.
        let near = gap((w[0] + w[1]) * 0.5, a, b).min(gap((a + b) * 0.5, w[0], w[1]));
        // Steeper crossings are lifted over the route (bridges.rs).
        near < BESIDE * BESIDE && dir.perp_dot((w[1] - w[0]).normalize_or_zero()).abs() < ALONGSIDE
    })
}

#[derive(Default)]
pub struct StreetMap {
    anchor: Option<(f64, f64)>,
    tiles: Vec<tiles::Tile>,
    pixels: Vec<u8>,
    /// The middles of roundabouts, 255 well inside.
    islands: Vec<u8>,
    pub land: land::Land,
    /// The next map, drawn a part per frame.
    redraw: Option<redraw::Redraw>,
    /// The `Nearby::revision` and [`Overhead::version`] drawn.
    details: u64,
    decks: u64,
    /// Bridges above our road, which are not part of this map.
    pub overhead: std::rc::Rc<Overhead>,
    pub revision: u64,
}

impl StreetMap {
    pub fn pixels(&self) -> &[u8] {
        &self.pixels
    }

    /// The middle of the map (lat, lon).
    pub fn anchor(&self) -> Option<(f64, f64)> {
        self.anchor
    }

    /// Road distance and islands, interleaved for the shader.
    pub fn texture(&self) -> Vec<u8> {
        self.pixels.iter().zip(&self.islands).flat_map(|(&p, &i)| [p, i]).collect()
    }

    /// Each tile's roads and paint, while the map is drawn.
    pub fn networks(&self) -> impl Iterator<Item = &tiles::Tile> {
        self.tiles.iter().filter(|_| self.anchor.is_some())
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

    pub fn redrawing(&self) -> bool {
        self.redraw.is_some()
    }

    pub fn clear(&mut self) {
        self.anchor = None;
        self.redraw = None;
    }

    /// Tile geometry is immutable and survives a building detail upgrade.
    /// Redraw only on tile changes or when we leave the central 96 m.
    /// `route` is the driven path in the scene. True while the next map
    /// is being drawn: call again next frame. `turn` puts a part off.
    pub fn update<'a>(&mut self, geo: &GeoFrame, route: impl FnOnce() -> Vec<[f32; 2]>, features: impl Iterator<Item = &'a Plan> + Clone, details: &Nearby, turn: impl FnOnce() -> bool) -> bool {
        let away = |anchor: Option<(f64, f64)>| anchor.map_or(f32::INFINITY, |a| geo.to_scene(a.0, a.1).length());
        let ids = || features.clone().map(|p| p.tile);
        if away(self.anchor) < 48. && self.details == details.revision && self.decks == self.overhead.version && self.tiles.iter().map(|t| t.id).eq(ids()) {
            self.redraw = None;
            return false;
        }
        if self.redraw.as_ref().is_none_or(|r| away(Some(r.anchor)) > 48. || r.details != details.revision || r.decks != self.overhead.version || !r.tiles.iter().copied().eq(ids())) {
            self.redraw = Some(redraw::Redraw::new(geo, route(), ids().collect(), self.tiles.clone(), details.revision, &self.overhead));
        }
        // Nothing useful on screen: don't wait.
        let whole = away(self.anchor) > SPAN * 0.25;
        if !whole && !turn() { return true; }
        while let Some(mut next) = self.redraw.take() {
            if next.step(geo, features.clone(), details) {
                self.anchor = Some(next.anchor);
                (self.tiles, self.details, self.decks) = (next.networks, next.details, next.decks);
                (self.pixels, self.islands, self.land) = (next.pixels, next.islands, next.painter.land);
                self.revision += 1;
                return false;
            }
            self.redraw = Some(next);
            if !whole { return true; }
        }
        false
    }

    /// Metres from the drawn kerb to scene (x, z), up to `RIM`. None off
    /// the map. `rows` is the [`Self::placement`].
    pub fn beyond_kerb(&self, rows: [[f32; 4]; 2], [x, z]: [f32; 2]) -> Option<f32> {
        self.anchor?;
        let [u, v] = rows.map(|r| (x * r[0] + z * r[1] + r[2]) * SIZE as f32 - 0.5);
        if ![u, v].iter().all(|p| (0. ..SIZE as f32 - 1.).contains(p)) { return None; }
        let i = v as usize * SIZE + u as usize;
        let row = |i: usize| f32::from(self.pixels[i]) * (1. - u.fract()) + f32::from(self.pixels[i + 1]) * u.fract();
        Some(RIM * (1. - (row(i) * (1. - v.fract()) + row(i + SIZE) * v.fract()) * (2. / 255.)))
    }

    /// Two affine rows from scene (x,z,1) to texture UV.
    pub fn placement(&self, geo: &GeoFrame) -> [[f32; 4]; 2] {
        let Some(anchor) = self.anchor else { return [[0.; 4]; 2] };
        let inv = geo.enu_to_scene(anchor).inverse();
        [0, 1].map(|i| [inv.x_axis[i] / SPAN, inv.z_axis[i] / SPAN, inv.w_axis[i] / SPAN + 0.5, 1.])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn corrected_scene_follows_the_same_cached_tile_in_both_hemispheres() {
        use crate::analysis::geo::Registration;
        use crate::analysis::pose::{pose_at, Poses};
        use crate::analysis::route::{add_fix, geographic};
        for lat in [-34_f64, 25., 47., 66.] {
            let id = TileId::containing(lat.to_radians(), 0.3, 14);
            let mut route = vec![];
            for i in 0..=300 {
                let (lat, lon) = geographic(id.center(), f64::from(i) - 300., 0.);
                add_fix(&mut route, f64::from(i) / 10., lat, lon, 0.);
            }
            let pose = pose_at(&route, 30.);
            let geo = Registration::default().at(&route, Poses::Gps(&route), pose.as_ref(), 30.).unwrap();
            let lines = vec![network::tests::road(crate::scenery::details::Class::Residential, false, &[[-40., 20.], [40., 20.]])];
            use crate::scenery::mvt::ground::{Areas, Patch, Surface};
            let land = Areas {
                points: vec![[10., 5.], [20., 5.], [20., 15.], [10., 15.]],
                rings: std::iter::once(0..4).collect(),
                patches: vec![Patch { rings: 0..1, surface: Surface::Water }],
                ..Default::default()
            };
            let mut plan = Plan::new(id, &Default::default());
            (plan.roads, plan.land) = (lines, land);
            let tiles = std::iter::once(&plan);
            let details = Nearby::default();
            let mut field = StreetMap::default();
            field.update(&geo, Vec::new, tiles.clone(), &details, || true);
            let corrected = geo.corrected(2., 1., 0.04);
            field.update(&corrected, Vec::new, tiles, &details, || true);
            assert_eq!(field.revision, 1);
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
            assert_eq!([20., 10.].map(|north| field.land.kinds[at(north)][3]), [0, 255]);
            field.clear();
            assert_eq!(field.placement(&geo), [[0.; 4]; 2]);
        }
    }

    #[test]
    fn a_new_tile_reaches_a_paused_map() {
        use crate::analysis::geo::Registration;
        use crate::analysis::pose::{pose_at, Poses};
        use crate::analysis::route::{add_fix, geographic};
        let id = TileId::containing(0.82, 0.3, 14);
        let mut route = vec![];
        for i in 0..=300 {
            let (lat, lon) = geographic(id.center(), f64::from(i) - 300., 0.);
            add_fix(&mut route, f64::from(i) / 10., lat, lon, 0.);
        }
        let geo = Registration::default().at(&route, Poses::Gps(&route), pose_at(&route, 30.).as_ref(), 30.).unwrap();
        let plan = |id, line: &[[f32; 2]]| {
            let mut plan = Plan::new(id, &Default::default());
            plan.roads = vec![network::tests::road(Class::Residential, false, line)];
            plan
        };
        let side = id.width_m() as f32;
        let plans = [plan(id, &[[-90., 9.], [90., 30.]]), plan(TileId { x: id.x + 1, ..id }, &[[-60. - side, -50.], [60. - side, -50.]])];
        let details = Nearby::default();
        let mut paused = StreetMap::default();
        paused.update(&geo, Vec::new, plans[..1].iter(), &details, || true);
        let mut frames = 0;
        while paused.update(&geo, Vec::new, plans.iter(), &details, || true) {
            // The paint shown belongs to the map shown.
            assert_eq!(paused.networks().count(), 1);
            frames += 1;
            assert!(frames < 20);
        }
        let mut whole = StreetMap::default();
        whole.update(&geo, Vec::new, plans.iter(), &details, || true);
        assert_eq!((paused.revision, paused.networks().count()), (2, 2));
        assert!(paused.pixels == whole.pixels && paused.land.cover == whole.land.cover);
    }

    #[test]
    fn a_map_drawn_in_parts_matches_one_drawn_at_once() {
        use crate::analysis::geo::Registration;
        use crate::analysis::pose::{pose_at, Poses};
        use crate::analysis::route::{add_fix, geographic};
        let id = TileId::containing(0.82, 0.3, 14);
        let mut route = vec![];
        for i in 0..=600 {
            let (lat, lon) = geographic(id.center(), f64::from(i) - 300., 0.);
            add_fix(&mut route, f64::from(i) / 10., lat, lon, 0.);
        }
        let at = |t: f64| Registration::default().at(&route, Poses::Gps(&route), pose_at(&route, t).as_ref(), t).unwrap();
        let mut plan = Plan::new(id, &Default::default());
        plan.roads = vec![network::tests::road(crate::scenery::details::Class::Residential, false, &[[-90., 9.], [90., 30.]])];
        let details = Nearby::default();
        let mut moving = StreetMap::default();
        assert!(!moving.update(&at(30.), Vec::new, std::iter::once(&plan), &details, || true), "the first map is whole");
        let (before, geo) = (moving.placement(&at(36.)), at(36.));
        let mut frames = 1;
        while moving.update(&geo, Vec::new, std::iter::once(&plan), &details, || true) {
            // The old map stays until the new one is complete.
            assert!(moving.revision == 1 && moving.placement(&geo) == before);
            frames += 1;
        }
        assert!((4..16).contains(&frames) && moving.revision == 2, "{frames}");
        let mut whole = StreetMap::default();
        whole.update(&geo, Vec::new, std::iter::once(&plan), &details, || true);
        assert!(moving.pixels == whole.pixels && moving.land.cover == whole.land.cover);
    }

    #[test]
    fn railway_land_is_green_but_for_the_ballast_of_its_tracks() {
        use crate::analysis::geo::Registration;
        use crate::analysis::pose::{pose_at, Poses};
        use crate::analysis::route::{add_fix, geographic};
        use crate::scenery::details::Details;
        use crate::scenery::mvt::ground::{Areas, Patch, Surface};
        let id = TileId::containing(0.82, 0.3, 14);
        let mut route = vec![];
        for i in 0..=300 {
            let (lat, lon) = geographic(id.center(), f64::from(i) - 300., 0.);
            add_fix(&mut route, f64::from(i) / 10., lat, lon, 0.);
        }
        let geo = Registration::default().at(&route, Poses::Gps(&route), pose_at(&route, 30.).as_ref(), 30.).unwrap();
        // Both maps know the land, one knows the track along y = 20.
        let land = Areas {
            points: vec![[-90., 5.], [90., 5.], [90., 60.], [-90., 60.]],
            rings: std::iter::once(0..4).collect(),
            patches: vec![Patch { rings: 0..1, surface: Surface::Railway }],
            ..Default::default()
        };
        let again = land.clone();
        let mut plan = Plan::new(id, &Default::default());
        plan.land = land;
        plan.land.track(vec![[-90., 20.], [90., 20.]], 1.435, true, 1.);
        let details = Nearby { tiles: vec![(id, std::rc::Rc::new(Details { land: again, ..Default::default() }))], revision: 1, pending: false };
        let mut field = StreetMap::default();
        field.update(&geo, Vec::new, std::iter::once(&plan), &details, || true);
        let green = |north| {
            let (lat, lon) = geographic(id.center(), 10., north);
            let p = geo.to_scene(lat, lon);
            let [x, y] = field.placement(&geo).map(|[a, b, c, _]| ((a * p.x + b * p.z + c) * SIZE as f32) as usize);
            field.land.kinds[x + SIZE * y][0]
        };
        assert_eq!([10., 16., 20., 24., 50.].map(green), [255, 255, 0, 255, 255]);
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
}
