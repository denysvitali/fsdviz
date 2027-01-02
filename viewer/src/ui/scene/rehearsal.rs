//! The whole scene on a device that checks every call and draws nothing.
//! Most regressions of the replay were of a few kinds: a paused picture that
//! never came to rest or missed what loaded late, and geometry with a point
//! too few. These drive every layer through them, so a new one is covered too.
use super::*;
use crate::log::model::{Fix, LocalPose};
use crate::ui::native::recording;
use crate::render::{ledger, x11::Window, Gpu};
use std::collections::BTreeMap;
use crate::scenery::{elevation, Fetched, Source, TileKey, TileSource};
use crate::ui::layers::{DisplayMode, Layer};

mod hills;
mod matching;
mod placement;

/// A town for a map and a hillside for the terrain.
#[derive(Clone, Default)]
pub struct Town(Rc<RefCell<Server>>);

#[derive(Default)]
struct Server {
    answers: Vec<(TileKey, Fetched)>,
    /// Keeps some answers back.
    stuck: Option<fn(&TileKey) -> bool>,
    /// A folder with a square of real map tiles, in place of the same one everywhere.
    city: Option<std::path::PathBuf>,
}

impl Town {
    pub fn of(city: Option<std::path::PathBuf>) -> Self {
        Self(Rc::new(RefCell::new(Server { city, ..Server::default() })))
    }
}

impl TileSource for Town {
    fn fetch(&mut self, key: TileKey) {
        let city = self.0.borrow().city.clone();
        let answer = match key.source {
            Source::OpenFreeMap if city.is_some() => {
                // Whatever the drive, it goes through this city. Nothing asks for its own.
                let mut tiles: Vec<_> = std::fs::read_dir(city.unwrap()).unwrap().map(|f| f.unwrap().path()).collect();
                tiles.sort();
                let side = (tiles.len() as f64).sqrt() as u32;
                Fetched::Ok(std::fs::read(&tiles[(key.tile.x % side * side + key.tile.y % side) as usize]).unwrap())
            }
            Source::OpenFreeMap => Fetched::Ok(include_bytes!("../../scenery/testdata/14-8549-5810.pbf").to_vec()),
            Source::Mapterhorn => Fetched::Ok(elevation::tests::encoded(|x, y| 500. + 0.1 * (x + 512 * (key.tile.x as usize % 8)) as f32 + 6. * (y as f32 / 40.).sin())),
            _ => Fetched::Missing,
        };
        self.0.borrow_mut().answers.push((key, answer));
    }
    fn poll(&mut self, done: &mut Vec<(TileKey, Fetched)>) {
        let mut server = self.0.borrow_mut();
        match server.stuck {
            Some(stuck) => done.extend(server.answers.extract_if(.., |(key, _)| !stuck(key))),
            None => done.append(&mut server.answers),
        }
    }
}

fn demo() -> Log {
    let mut b = crate::log::LogBuilder::new();
    b.push(include_bytes!("../../../../public/examples/zurich.fsdv2"));
    b.finish().unwrap()
}

/// A replay in the browser's layers, with a clock of its own.
struct Stage {
    scene: Scene,
    town: Town,
    drive: Drive,
    layers: Layers,
    now: f64,
    written: BTreeMap<(&'static str, u32, (u32, u32)), u64>,
}

impl Stage {
    fn new(log: Log, layers: Layers) -> Self {
        let window = Window { xid: 0, width: 640, height: 400 };
        let scene = Scene::on(Renderer::with_gpu(window, Gpu::dummy(window.width, window.height), Some(Quality::Full)));
        let town = Town::default();
        scene.set_scenery(Box::new(town.clone()));
        Self { scene, town, drive: Drive::from_log(log), layers, now: 0., written: BTreeMap::new() }
    }

    /// One display refresh with the playhead at `time`. Who changed the picture.
    fn frame(&mut self, time: f64, playing: bool) -> Option<&'static str> {
        self.now += 1000. / 60.;
        ledger::set_clock(self.now);
        let frame = Frame { layers: self.layers, playing, moving: playing, live_edge: false, ..Frame::live(&self.drive, time) };
        self.scene.draw(&frame, &self.drive, self.now);
        let mut frame = ledger::take();
        self.written.append(&mut frame.written);
        frame.changed
    }

    fn play(&mut self, from: f64, frames: u32) {
        for i in 0..frames { self.frame(from + f64::from(i) / 60., true); }
    }

    /// Pauses at `time` until nothing has changed for half a second.
    fn rest(&mut self, time: f64) {
        const LIMIT: u32 = 60 * 10;
        let (mut quiet, mut by) = (0, None);
        for _ in 0..LIMIT {
            let changed = self.frame(time, false);
            quiet = if changed.is_some() { 0 } else { quiet + 1 };
            by = changed.or(by);
            if quiet == 30 { return; }
        }
        panic!("Paused at {time} s, the picture still changes after {} s: {by:?}", LIMIT / 60);
    }

    /// What stands in the scene but for the map, to the centimetre.
    fn picture(&self) -> Vec<Vec<[i32; 16]>> {
        self.scene.renderer().shown().map(|copies| {
            let mut copies: Vec<_> = copies.iter().map(|i| bytemuck::cast::<_, [f32; 16]>(i.model).map(|v| (v * 100.).round() as i32)).collect();
            copies.sort_unstable();
            copies
        }).filter(|m| !m.is_empty()).collect()
    }
}

/// A replay on the map with hills, as the car saw the drive and with
/// hindsight, which lays the road by other code.
fn looks() -> [Layers; 2] {
    let map = Layers::default().with(Layer::Hills, true).show(DisplayMode::Map);
    [map, map.with(Layer::Hindsight, true)]
}

fn rests(layers: Layers) {
    let mut stage = Stage::new(demo(), layers);
    for time in [31., 23.] { stage.rest(time); }
    stage.play(40., 45);
    // The map still has some way to go to where it belongs.
    stage.scene.renderer.borrow_mut().scenery.stray();
    stage.rest(40.75);
}

#[test]
fn rain_and_snow_hang_still_over_a_paused_replay() {
    use crate::ui::layers::Outside;
    for outside in [Outside::Rain, Outside::Snow] {
        let mut stage = Stage::new(demo(), looks()[0].with_outside(outside));
        stage.rest(31.);
        let falls = |s: &Stage| s.scene.renderer().weather().falling();
        assert!(falls(&stage));
        stage.layers = stage.layers.with_outside(Outside::Sun);
        stage.rest(31.);
        assert!(!falls(&stage));
    }
}

/// Fails with the lines whose uploads differ.
#[track_caller]
fn same(a: &Stage, b: &Stage) {
    // The map's own ground and paint may settle a hair apart, and buildings
    // share buffers in the order they came.
    const LOOSE: [&str; 4] = ["aerial_gpu/painter.rs", "env_gpu.rs", "street_paint.rs", "render/pages.rs"];
    let strict = |s: &Stage| -> BTreeMap<_, _> { s.written.iter().filter(|((file, ..), _)| !LOOSE.iter().any(|l| file.ends_with(l))).map(|(k, v)| (*k, *v)).collect() };
    let [a_wrote, b_wrote] = [a, b].map(strict);
    let differ: std::collections::BTreeSet<_> = a_wrote.iter().filter(|(k, v)| b_wrote.get(k) != Some(v)).map(|(k, _)| (k.0, k.1)).collect();
    assert!(differ.is_empty() && a.picture() == b.picture(), "The pictures differ. Uploads from {differ:?}");
}

fn takes_in_a_late_map(layers: Layers) {
    let [mut early, mut late] = [(); 2].map(|_| Stage::new(demo(), layers));
    early.rest(31.);
    late.town.0.borrow_mut().stuck = Some(|_| true);
    late.rest(31.);
    assert!(late.picture() != early.picture(), "the map changes nothing here");
    // First every other tile.
    for stuck in [Some((|key| (key.tile.x + key.tile.y) % 2 == 0) as fn(&TileKey) -> bool), None] {
        late.town.0.borrow_mut().stuck = stuck;
        late.rest(31.);
    }
    same(&early, &late);
}

/// Every layer meets paths of no point and of one, and seeks across them.
fn survives(layers: Layers, spoil: impl Fn(&mut Log)) {
    let mut log = demo();
    spoil(&mut log);
    let mut stage = Stage::new(log, layers);
    for time in [24., 0., 27.] {
        stage.play(time, 12);
        stage.rest(time);
    }
}

/// No poses from 22 s to 26 s.
fn gap(log: &mut Log) {
    log.poses.retain(|p| !(22. ..26.).contains(&p.time));
}

/// Starts over at one point at 20 s and waits there until the poses end at 40 s.
fn stop(log: &mut Log) {
    let at = log.poses.partition_point(|p| p.time <= 20.);
    let stop = log.poses[at - 1];
    for p in &mut log.poses[at..] { *p = LocalPose { time: p.time, ..stop }; }
    log.poses[at].gap = true;
    log.poses.retain(|p| p.time < 40.);
}

fn lost(log: &mut Log) {
    log.poses.clear();
    log.route.clear();
}

/// Stands at one point all the while.
fn start(log: &mut Log) {
    let first = log.poses[0];
    for p in &mut log.poses { *p = LocalPose { time: p.time, ..first }; }
    log.poses.retain(|p| p.time < 30.);
    let first = log.route[0];
    for f in &mut log.route { *f = Fix { time: f.time, ..first }; }
}

/// A test for each look, so that they run side by side.
macro_rules! rehearse {
    ($($name:ident: $what:expr;)+) => {
        mod as_the_car_saw_it { use super::*; $(#[test] fn $name() { $what(looks()[0]) })+ }
        mod with_hindsight { use super::*; $(#[test] fn $name() { $what(looks()[1]) })+ }
    };
}

/// A map of nothing but asphalt, which climbs by one in twenty to the east. It
/// covers the units around the demo's first streets that `has` lets through.
fn slope(has: impl Fn(map_format::TileId) -> bool) -> map_runtime::Memory {
    use map_format::{mesh::{Triangles, Vertex}, proto::{Material, RenderTile, Run}, TileId, RENDER_EXTENT};
    let top = TileId::containing(47.3665_f64.to_radians(), 8.536_f64.to_radians(), 12);
    let tile = |id: TileId| {
        let edge = RENDER_EXTENT as i32;
        let height = |u: f64| {
            let (lat, lon) = id.at(u, 0.5);
            let east = crate::analysis::route::local_position(top.at(0.5, 0.5), (lat, lon)).0;
            ((400. + east / 20.) * 1000.).round() as i32
        };
        let ground = Triangles {
            vertices: [[0, edge], [edge, edge], [edge, 0], [0, 0]].map(|[x, y]| Vertex { at: [x, y, height(f64::from(x) / f64::from(edge))], uv: [0; 2] }).to_vec(),
            indices: vec![0, 1, 2, 0, 2, 3],
            runs: vec![Run { vertices: 4, ..Default::default() }],
        };
        RenderTile { z: id.z.into(), x: id.x, y: id.y, base_cm: 0, meshes: vec![ground.encode(Material::Asphalt)], instances: vec![] }
    };
    let units: Vec<TileId> = top.descendants(14).collect();
    let fine: Vec<TileId> = units.iter().filter(|id| has(**id)).flat_map(|id| id.descendants(16)).collect();
    let streets = units.clone().into_iter().filter(|id| has(*id)).map(|id| map_format::proto::SemanticTile { x: id.x, y: id.y, ..Default::default() });
    map_runtime::fixture::store(std::iter::once(top).chain(units).chain(fine).map(tile), streets)
}

impl Stage {
    fn lay(&self, store: map_runtime::Memory) {
        let world = crate::render::world::World::made_up(&self.scene.renderer(), store, 0);
        self.scene.renderer.borrow_mut().set_world(world);
    }
}

#[test]
fn the_map_is_the_world_where_there_is_one() {
    let mut stage = Stage::new(demo(), looks()[0]);
    stage.lay(slope(|_| true));
    stage.rest(31.);
    {
        let mut r = stage.scene.renderer.borrow_mut();
        assert!(r.mapped() && r.lift.placement[0][3] == 0.);
        // What stands beside the car stands on the slope.
        let pose = crate::analysis::pose::pose_at(&stage.drive.log().poses, 31.).unwrap();
        let geo = r.scenery.geo(&stage.drive.log().route, Poses::Local(&stage.drive.log().poses), Some(&pose), 31.).unwrap();
        let east = geo.enu_to_scene(geo.car()).transform_point3(glam::Vec3::X * 40.);
        let up = r.lift.grade.at(glam::Vec2::new(east.x, east.z));
        assert!((up - 2.).abs() < 0.03 && r.lift.grade.at(glam::Vec2::ZERO).abs() < 1e-3, "{up}");
    }
    stage.play(40., 45);
    assert!(stage.scene.renderer().mapped());
    stage.rest(23.);
    stage.layers = stage.layers.show(DisplayMode::Satellite);
    stage.rest(23.);
    assert!(!stage.scene.renderer().mapped());
}

#[test]
fn live_loads_and_keeps_the_same_map_through_lighting_and_size_changes() {
    use crate::render::quality::LiveLighting::{Compact, Full, Unshadowed};
    let mut stage = Stage::new(demo(), looks()[0]);
    stage.lay(slope(|_| true));
    stage.scene.live_camera(false, (0., 0.), 1., true);
    let mut draw = |lighting, scale, mode| {
        stage.now += 1000. / 60.;
        ledger::set_clock(stage.now);
        stage.scene.set_live_detail(LiveDetail { lighting, scale, replay: false });
        let frame = Frame { layers: stage.layers.show(mode), ..Frame::live(&stage.drive, 31.) };
        stage.scene.draw(&frame, &stage.drive, stage.now);
        ledger::take();
        stage.scene.renderer().mapped()
    };
    // Even a pane that never reaches Full must be able to load its first tile.
    assert!((0..180).any(|_| draw(Unshadowed, 0.75, DisplayMode::Map)));
    for (lighting, scale) in [(Compact, 1.), (Full, 1.), (Unshadowed, 1.), (Unshadowed, 0.625)] {
        assert!(draw(lighting, scale, DisplayMode::Map));
    }
    assert!(!draw(Full, 1., DisplayMode::Satellite));
}

#[test]
fn a_map_that_ends_hands_over_to_the_layers() {
    let mut stage = Stage::new(demo(), looks()[0]);
    // Only terrain here: no streets to stand on.
    stage.lay(slope(|_| false));
    stage.rest(31.);
    assert!(!stage.scene.renderer().mapped());
}

rehearse! {
    a_paused_replay_comes_to_rest: rests;
    a_paused_replay_takes_in_a_map_that_comes_late: takes_in_a_late_map;
    a_drive_without_poses_for_a_while: |l| survives(l, gap);
    a_drive_that_stops: |l| survives(l, stop);
    a_drive_without_a_position: |l| survives(l, lost);
    a_drive_that_never_got_going: |l| survives(l, start);
}

/// Without hindsight a replay shows what the car knew.
#[test]
fn a_replay_keeps_what_comes_later_to_itself() {
    let [cut, whole] = [31., f64::INFINITY].map(|end| {
        let drive = Drive::new();
        let _ = recording::pump(&include_bytes!("../../../../public/examples/zurich.fsdv2")[..], 0, |batch| {
            let mut wire = crate::log::frame::Framer::new();
            wire.push(&batch.frames);
            while let Some(record) = wire.next() {
                let _ = drive.reading(|b| b.live_record(record.unwrap()));
            }
            drive.duration() < end
        });
        let mut stage = Stage::new(Log::default(), looks()[0]);
        stage.drive = drive;
        stage
    });
    let time = cut.drive.duration();
    assert!(whole.drive.duration() > time + 60.);
    let [cut, whole] = [cut, whole].map(|mut stage| { stage.rest(time); stage });
    same(&whole, &cut);
}

#[test]
fn seeking_across_a_charging_session_rebuilds_the_row() {
    let mut log = demo();
    log.gears = Default::default();
    log.gears.push(0., crate::log::ape::PARK);
    log.charger.push(0.1, crate::log::Charger::SuperchargerRow { left: 1, right: 5 });
    log.charger.push(1., crate::log::Charger::Disconnected);
    let mut stage = Stage::new(log, looks()[0]);
    pollster::block_on(ego::load(&stage.scene.renderer, &stage.scene.ego, Asset::Model3, None, None)).unwrap();
    for time in [0.5, 1.2, 0.5, 0.] {
        stage.frame(time, false);
        assert_eq!(stage.scene.renderer().charging_bays.is_some(), time == 0.5);
    }
}

#[test]
fn park_uses_the_local_map_behind_the_car_and_drops_it_when_disabled() {
    let mut log = demo();
    log.gears = Default::default();
    log.gears.push(0., crate::log::ape::PARK);
    let mut stage = Stage::new(log, looks()[0]);
    stage.lay(slope(|_| true));
    pollster::block_on(ego::load(&stage.scene.renderer, &stage.scene.ego, Asset::Model3, None, None)).unwrap();
    stage.scene.set_live_detail(LiveDetail {
        lighting: crate::render::quality::LiveLighting::Unshadowed, scale: 1., replay: false,
    });
    stage.scene.live_camera(true, (0., 0.), 1., true);
    let mut draw = |mode| {
        stage.now += 1000. / 60.;
        ledger::set_clock(stage.now);
        let frame = Frame { layers: stage.layers.show(mode), ..Frame::live(&stage.drive, 1.4) };
        stage.scene.draw(&frame, &stage.drive, stage.now);
        ledger::take();
        let r = stage.scene.renderer();
        assert!(r.parked.is_some() && !r.mapped());
        stage.scene.status().mapped
    };
    assert!((0..180).any(|_| draw(DisplayMode::Map)));
    assert!(draw(DisplayMode::Hybrid));
    assert!(!draw(DisplayMode::Satellite));
    assert!((0..180).any(|_| draw(DisplayMode::Map)));
}
