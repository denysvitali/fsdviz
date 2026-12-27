//! Real scenery core: OSM streets, buildings, bridges and aerial imagery tiles around the
//! car (docs/scenery.md). Pure and tested natively except the
//! browser fetcher (`web`).
//!
//! # API
//!
//! ```ignore
//! // Renderer.scenery: one hub per renderer, shared by the scenery layers.
//! let s = &mut r.scenery;                       // Scene::draw pumps it before layers run
//! let geo = s.geo(&f.log.route, f.poses, f.pose.as_ref(), f.time)?;   // analysis::geo::GeoFrame
//! let (lat, lon) = geo.car();
//! let budget = r.scenery_detail();              // quality::SceneryDetail: Off first under load
//! for tile in tile::around(lat, lon, budget.radius(), 17, 64) {       // nearest first
//!     match s.tile(TileKind::Imagery, tile) {   // ask every frame for every wanted tile
//!         (source, TileState::Ready(bytes)) => { /* decode once per (source, tile) */ }
//!         (_, TileState::Missing) => { /* no data: draw nothing */ }
//!         _ => { /* pending or failed: keep the fallback look */ }
//!     }
//! }
//! let footprints = mvt::buildings(&bytes)?;     // Buildings tiles: z14 only
//! let m = geo.enu_to_scene(tile.center());      // mesh in tile.local(u, v) metres, place with m
//! s.generation();                               // changes when any tile settles
//! s.step_snap(time, now, geo.quality, observation, clock);  // aerial layer
//! ```
//!
//! `geo` applies the road snap and the manual nudge ([`snap`]): imagery
//! and mapped structures move together.
//!
//! Imagery uses SWISSIMAGE for tiles wholly inside Switzerland and Esri
//! elsewhere or when SWISSIMAGE has none. With a Google key ([`google`])
//! Google replaces both while it serves; the source decides when it may. Wanting a tile is per frame:
//! tiles no longer asked for are never started, and the cache
//! ([`cache::TileCache`]) bounds memory, concurrency and retries.
pub mod cache;
pub mod canopy;
pub mod details;
pub mod elevation;
pub mod google;
pub mod mvt;
pub use mvt::region;
pub mod nearby;
pub mod regional;
pub mod section;
pub mod snap;
pub mod street;
pub mod tile;
pub mod wire;
#[cfg(target_arch = "wasm32")]
pub mod web;

use crate::analysis::geo::drive::{Drive, Lanes, Source as DriveSource};
use crate::analysis::geo::{GeoFrame, Registration};
use crate::analysis::pose::{PoseSample, Poses};
use crate::analysis::route::Fix;
use crate::log::Log;
pub use cache::{Bytes, CacheStats, Fetched, Limits, TileCache, TileKey, TileSource, TileState};
pub use tile::{Google, Source, TileId, TileKind};

/// How far along the road a recording is laid ahead and what lies beside it
/// has a say in it, metres (render/layers/laid/walks.rs).
pub const COURSE: f64 = 500.;

/// Places a recording comes through within [`COURSE`] of now, dense enough
/// that no tile lies between two. None ahead of a live car.
pub fn course(route: &[Fix], time: f64) -> Vec<(f64, f64)> {
    const STEP: f64 = 100.;
    let Some(now) = route.get(route.partition_point(|f| f.time <= time).saturating_sub(1)) else { return vec![] };
    let steps = (COURSE / STEP) as i32;
    (-steps..=steps).filter_map(|k| {
        let at = now.meters + f64::from(k) * STEP;
        // The last one stands for the end of the drive.
        let i = route.partition_point(|f| f.meters < at).min(route.len() - 1);
        ((route[i].meters - at).abs() < STEP).then_some((route[i].lat, route[i].lon))
    }).collect()
}

/// Frames without new records after which a file counts as loaded.
const SETTLED: u32 = 30;
/// Metres a second that the map moves to where we are on it.
const FOLLOWS: f32 = 8.;

/// Credit lines, shown wherever the layer is on.
pub const BUILDINGS_CREDIT: &str = "Buildings · © OpenStreetMap contributors · OpenFreeMap · OpenMapTiles · © Overture Maps Foundation";
/// What the provider asks for, and where it names the surveys.
pub const TERRAIN_CREDIT: &str = "© Mapterhorn";
pub const TERRAIN_SURVEYS: &str = "https://mapterhorn.com/attribution";
/// CC BY 4.0 asks for the makers and the licence.
pub const CANOPY_CREDIT: &str = "© Meta, World Resources Institute, Taylor Geospatial · CC BY 4.0";
pub const CANOPY_SOURCE: &str = "https://source.coop/tge-labs/meta-chm-v2";
pub const IMAGERY_CREDIT: &str = "Imagery · SWISSIMAGE © swisstopo · Esri, Vantor, Earthstar Geographics, GIS User Community";

/// The renderer's tile hub: one cache and source for every scenery layer,
/// plus the shared geographic registration.
pub struct Scenery {
    cache: TileCache,
    source: Option<Box<dyn TileSource>>,
    geo: Registration,
    /// A recording's registration, solved as a whole. None live.
    drive: Option<Drive>,
    /// One from more of the file, waiting for the next frame.
    reloaded: Option<Drive>,
    /// The log at the last look and for how many frames it stayed.
    loading: (DriveSource, u32),
    solutions: u64,
    last: Option<((f64, u64, u64), Option<GeoFrame>)>,
    leaving_stop: bool,
    /// How far GPS is off by the road we must be on, metres east and north,
    /// and how much of that is in [`Self::geo`].
    astray: [glam::Vec2; 2],
    snap: snap::Snap,
    /// The building layer matches the street before the aerial pass.
    pub street: Option<street::Street>,
    /// Its correction, also on roads whose kerbs we don't know.
    pub road: Option<snap::Estimate>,
    /// The driven path about the car it matched them along (`RoadMask::route`).
    pub path: Option<Vec<[f32; 2]>>,
    /// Trees, lamps, crossings and classified roads around the car.
    pub details: details::Nearby,
    /// The source's Google routing, read each pump.
    google: Google,
    /// Static coverage only. Missing images and Google availability can
    /// change from one frame to the next.
    coverage: std::collections::HashMap<TileId, Source>,
}

// The browser's Layers panel and the renderer share one thread: the
// manual nudge flows in and the auto snap out without plumbing every
// frame input through the player. The AP pane never sets a nudge.
thread_local! {
    static NUDGE: std::cell::Cell<snap::Nudge> = const { std::cell::Cell::new(snap::Nudge { right: 0.0, forward: 0.0, yaw: 0.0 }) };
    static AUTO: std::cell::Cell<snap::Snap> = std::cell::Cell::new(snap::Snap::default());
}

/// Sets the manual imagery nudge (applied from the next frame).
pub fn set_nudge(n: snap::Nudge) {
    NUDGE.with(|c| c.set(n));
}

/// The manual imagery nudge in effect.
pub fn nudge() -> snap::Nudge {
    NUDGE.with(std::cell::Cell::get)
}

/// The last auto snap applied (for display).
pub fn auto_snap() -> snap::Snap {
    AUTO.with(std::cell::Cell::get)
}

impl Scenery {
    pub fn new(source: Box<dyn TileSource>, limits: Limits) -> Self {
        Scenery { source: Some(source), ..Self::with(TileCache::new(limits)) }
    }

    fn with(cache: TileCache) -> Self {
        Scenery {
            cache,
            source: None,
            geo: Registration::default(),
            drive: None,
            reloaded: None,
            loading: Default::default(),
            solutions: 0,
            last: None,
            leaving_stop: false,
            astray: Default::default(),
            snap: snap::Snap::default(),
            street: None,
            road: None,
            path: None,
            details: details::Nearby::default(),
            google: Google::Off,
            coverage: Default::default(),
        }
    }

    /// No network: every tile stays pending, registration still works.
    pub fn offline() -> Self {
        Self::with(TileCache::new(Limits::NATIVE))
    }

    pub fn online(&self) -> bool {
        self.source.is_some()
    }

    /// Collects finished fetches and starts the tiles asked for since the
    /// last call. True when a tile settled.
    pub fn pump(&mut self, now_ms: f64) -> bool {
        let Some(source) = self.source.as_mut() else { return false };
        let settled = self.cache.pump(source.as_mut(), now_ms);
        self.google = source.google();
        settled
    }

    pub fn optional(&mut self, source: Source, tile: TileId) -> TileState {
        debug_assert!(source.optional());
        self.cache.state(TileKey { source, tile })
    }

    // A photo can cover hundreds of frames. Test all four corners against
    // the border once per tile, with room for several views in flight.
    fn free_imagery(&mut self, tile: TileId) -> Source {
        if self.coverage.len() >= 512 {
            self.coverage.clear();
        }
        *self.coverage.entry(tile).or_insert_with(|| tile::imagery_source(tile, Google::Off))
    }

    /// Asks for `tile` and reports its provider and state. Call it every
    /// frame for every tile still wanted, nearest first.
    pub fn tile(&mut self, kind: TileKind, tile: TileId) -> (Source, TileState) {
        if self.source.is_none() {
            return (Source::OpenFreeMap, TileState::Pending);
        }
        if kind == TileKind::Buildings {
            return (Source::OpenFreeMap, self.cache.state(TileKey { source: Source::OpenFreeMap, tile }));
        }
        // Google where it serves, else SWISSIMAGE, else Esri: each next one
        // when the previous has no data there.
        let mut source = match self.google {
            Google::On => Source::Google,
            Google::Off => self.free_imagery(tile),
        };
        loop {
            if tile.z > source.max_zoom() {
                return (source, TileState::Missing);
            }
            let state = self.cache.state(TileKey { source, tile });
            source = match (source, &state) {
                (Source::Google, TileState::Missing) => self.free_imagery(tile),
                (Source::SwissImage, TileState::Missing) => Source::Esri,
                _ => return (source, state),
            };
        }
    }

    /// Google routing in effect (Off while it declines).
    pub fn google(&self) -> Google {
        self.google
    }

    /// Changes whenever any tile became ready or missing, or the map moved
    /// under a recording.
    pub fn generation(&self) -> u64 {
        self.cache.generation().wrapping_add(self.solutions)
    }

    pub fn stats(&self) -> CacheStats {
        self.cache.stats()
    }

    /// The registered frame (see `analysis::geo`), computed once per
    /// frame time and pose for all layers, refined by the road snap and
    /// the manual nudge.
    pub fn geo(&mut self, route: &[Fix], poses: Poses<'_>, pose: Option<&PoseSample>, time: f64) -> Option<GeoFrame> {
        let key = (time, pose.map_or(0, |p| p.east.to_bits() ^ p.heading.to_bits().rotate_left(1)), pose.map_or(0, |p| p.north.to_bits()));
        let frame = match self.last {
            Some((k, frame)) if k == key => frame,
            _ => {
                if let Some(next) = self.reloaded.take() {
                    self.glide(self.drive.as_ref().zip(pose).and_then(|(d, p)| Some((d.at(route, p, time)?, next.at(route, p, time)?))));
                    self.drive = Some(next);
                }
                // The solution covers local poses only.
                let drive = self.drive.as_ref().filter(|_| matches!(poses, Poses::Local(_)));
                let raw = match (drive, pose) {
                    (Some(d), Some(p)) => d.at(route, p, time),
                    _ => self.geo.at(route, poses, pose, time),
                };
                let frame = raw.map(|current| self.steady(poses, pose, time, current));
                let passed = self.last.map_or(f64::INFINITY, |((then, ..), _)| time - then);
                self.astray[1] = if (0. ..0.5).contains(&passed) { self.astray[1] + (self.astray[0] - self.astray[1]).clamp_length_max(FOLLOWS * passed as f32) } else { self.astray[0] };
                self.leaving_stop = frame != raw;
                self.last = Some((key, frame));
                if let Some(p) = pose.filter(|p| p.heading.is_finite()) {
                    self.snap.advance(p.heading, p.meters);
                }
                frame
            }
        };
        let n = NUDGE.with(std::cell::Cell::get);
        let by = self.astray[1].as_dvec2();
        frame.map(|f| f.moved(by.x, by.y).corrected(self.snap.right + n.right, self.snap.forward + n.forward, self.snap.yaw + n.yaw))
    }

    /// Use local odometry to bound GPS drift while stopped or creeping.
    /// Judge speed over several packets as positions often repeat. Once
    /// behind, keep the cap through departure until the fits agree.
    fn steady(&self, poses: Poses<'_>, pose: Option<&PoseSample>, time: f64, current: GeoFrame) -> GeoFrame {
        let (Some(((t, ..), Some(before))), Poses::Local(local), Some(p)) = (self.last, poses, pose) else { return current };
        if self.solved() || p.gap || time <= t || time - t > 0.25 { return current; }
        if !self.leaving_stop {
            let then = local.partition_point(|q| q.time <= p.time - 0.25);
            if then == 0 { return current; }
            let q = &local[then - 1];
            if p.meters - q.meters >= crate::analysis::geo::MOVING * (p.time - q.time) { return current; }
        }
        current.leaving_stop(before, time - t)
    }

    /// Moves the map to where we are on it, gently or at once. True when that
    /// shows.
    pub fn steer(&mut self, by: glam::Vec2, at_once: bool) -> bool {
        self.astray[0] = by;
        at_once && std::mem::replace(&mut self.astray[1], by) != by
    }

    /// How far [`Self::geo`] is moved.
    pub fn astray(&self) -> glam::Vec2 {
        self.astray[1]
    }

    /// Where the map lies around any `pose` of the recording, once it was
    /// registered as a whole. Changes with [`Self::solutions`].
    pub fn placed(&self, route: &[Fix], pose: &PoseSample) -> Option<GeoFrame> {
        self.drive.as_ref()?.at(route, pose, pose.time)
    }

    /// The same with the manual correction: where a recording's map comes to
    /// rest, whatever still eases there.
    pub fn at_rest(&self, route: &[Fix], pose: &PoseSample) -> Option<GeoFrame> {
        let n = nudge();
        Some(self.placed(route, pose)?.corrected(n.right, n.forward, n.yaw))
    }

    pub fn solutions(&self) -> u64 {
        self.solutions
    }

    /// Registers a recording as a whole. While the file loads, again when
    /// playback catches up, it grew by half or it stopped growing.
    pub fn look_ahead(&mut self, log: &Log, time: f64) {
        let source = DriveSource::of(&log.route, &log.poses);
        self.loading = if self.loading.0 == source { (source, self.loading.1.saturating_add(1)) } else { (source, 0) };
        let solved = self.reloaded.as_ref().or(self.drive.as_ref());
        let due = match solved {
            None => !log.poses.is_empty() && !log.route.is_empty(),
            Some(d) if d.source == source => false,
            Some(d) => !source.extends(&d.source) || self.loading.1 == SETTLED || time >= d.end() || source.poses > d.source.poses * 3 / 2,
        };
        if due {
            if !solved.is_some_and(|d| source.extends(&d.source)) {
                (self.drive, self.last) = (None, None);
            }
            self.reloaded = Some(Drive::new(&log.route, &log.poses));
            self.solutions += 1;
        }
    }

    /// Registers the map by what is known so far, as in the car.
    pub fn forget_drive(&mut self) {
        if self.drive.is_some() || self.reloaded.is_some() {
            (self.drive, self.reloaded, self.last, self.loading) = (None, None, None, Default::default());
            self.solutions += 1;
        }
    }

    /// Holds the recording's solution against a tile's mapped roads. Each
    /// tile counts once; `lanes` reads those beside the car at a time.
    pub fn survey(&mut self, tile: TileId, lines: &[street::Line], log: &Log, lanes: impl Fn(f64) -> Option<Lanes>) {
        if let Some(d) = &mut self.drive {
            d.survey(tile, lines, lanes, |time| log.map_road(time));
        }
    }

    /// Settles the surveyed roads and leaves in `road` how the map should
    /// still move: for a recording not at all, live by `street`.
    pub fn settle(&mut self, route: &[Fix], pose: &PoseSample, time: f64, street: Option<snap::Estimate>) {
        let Some(mut drive) = self.drive.take() else {
            self.road = street;
            return;
        };
        let before = drive.at(route, pose, time);
        if drive.solve() {
            self.glide(before.zip(drive.at(route, pose, time)));
            if let Some((_, frame)) = &mut self.last {
                *frame = drive.at(route, pose, time);
            }
            self.solutions += 1;
        }
        self.road = drive.held(pose, time).then_some(snap::Estimate { right: 0., yaw: 0., confidence: 0.75 });
        self.drive = Some(drive);
    }

    /// Whether a whole-recording solution places the map.
    pub fn solved(&self) -> bool {
        self.drive.is_some()
    }

    /// Keeps the picture where it was when the solution changes. The snap
    /// then eases the difference out.
    fn glide(&mut self, change: Option<(GeoFrame, GeoFrame)>) {
        if let Some((before, after)) = change {
            let (right, forward, yaw) = before.relative(&after);
            self.snap.rebase(right, forward, yaw);
        }
    }

    pub fn begin_replay(&mut self, time: f64, now: f64, align: bool) {
        self.snap.begin_replay(time, now, align && self.online());
    }

    pub fn wait_for_map(&mut self, waiting: bool) {
        self.snap.waiting_for_map = waiting;
    }

    /// Feeds the road snap from the original GPS frame.
    /// True when the correction moved visibly (redraw).
    pub fn step_snap(&mut self, time: f64, now: f64, quality: f32, observation: snap::Observation, clock: snap::Clock) -> bool {
        let before = self.snap;
        self.snap.solved = self.drive.is_some();
        self.snap.step(time, now, quality, observation, clock);
        AUTO.with(|c| c.set(self.snap));
        (self.snap.right - before.right).abs() > 0.0001 || (self.snap.yaw - before.yaw).abs() > 1e-6
            || (self.snap.forward - before.forward).abs() > 0.001
    }

    /// The road snap's state (confidence, evidence of markings).
    /// Puts the map off its place, as a weak fix does.
    #[cfg(all(test, feature = "native"))]
    pub fn stray(&mut self) {
        self.snap.rebase(3., -1.5, 0.02);
    }

    pub fn snap(&self) -> snap::Snap {
        self.snap
    }

    /// Invalidate indices into the old live window. The successor keeps
    /// the same pose plane, so its ground correction must not jump to zero.
    /// Snap::step handles actual discontinuities and lost registration.
    pub fn reset_history(&mut self) {
        self.geo.reset();
        (self.drive, self.reloaded, self.loading) = (None, None, Default::default());
        // The displayed transform has no indices. Keep it across a
        // rollover or the next frame drops the odometry cap.
        self.street = None;
        self.road = None;
        self.path = None;
    }
}

#[cfg(test)]
mod tests {
    use super::cache::tests::Fake;
    use super::*;
    use std::cell::RefCell;
    use std::rc::Rc;

    /// Shares a fake with the test while the hub owns it.
    struct Shared(Rc<RefCell<Fake>>, Rc<std::cell::Cell<Google>>);
    impl TileSource for Shared {
        fn fetch(&mut self, key: TileKey) {
            self.0.borrow_mut().fetch(key);
        }
        fn poll(&mut self, done: &mut Vec<(TileKey, Fetched)>) {
            self.0.borrow_mut().poll(done);
        }
        fn google(&self) -> Google {
            self.1.get()
        }
    }

    /// The hub and the fake's answers and Google routing.
    fn shared() -> (Scenery, Rc<RefCell<Fake>>, Rc<std::cell::Cell<Google>>) {
        let (fake, google) = (Rc::default(), Rc::new(std::cell::Cell::new(Google::Off)));
        let s = Scenery::new(Box::new(Shared(Rc::clone(&fake), Rc::clone(&google))), Limits::BROWSER);
        (s, fake, google)
    }

    #[test]
    fn live_rollover_keeps_the_ground_correction_until_registration_is_lost() {
        let mut s = Scenery::offline();
        s.step_snap(2., 2000., 1., snap::Observation::Between, snap::Clock::Wall);
        s.snap.rebase(1.5, -0.5, 0.02);
        s.reset_history();
        assert_eq!((s.snap.right, s.snap.forward, s.snap.yaw), (1.5, -0.5, 0.02));
        s.step_snap(2.1, 2100., 0., snap::Observation::Between, snap::Clock::Wall);
        assert_eq!((s.snap.right, s.snap.forward, s.snap.yaw), (0., 0., 0.));
    }

    #[test]
    fn stop_and_creep_are_stable_in_replay_and_across_live_rollovers() {
        use crate::analysis::pose::{pose_at, poses_at};
        use crate::analysis::route::{add_fix, add_pose, geographic, local_position};
        let origin = (47.377_f64.to_radians(), 8.54_f64.to_radians());
        for pace in [0., 0.1] {
            let (mut fixes, mut poses) = (vec![], vec![]);
            let (mut replay, mut live) = (Scenery::offline(), Scenery::offline());
            let mut reference = Registration::default();
            let mut held = None;
            let mut drift = 0_f64;
            for i in 0..=420 {
                let t = f64::from(i) / 10.;
                let x = t.min(25.) * 6. + (t - 25.).max(0.) * pace;
                add_pose(&mut poses, t, 1, x as f32, 0., 0.);
                let (lat, lon) = geographic(origin, x + 0.8, 0.15 * (t - 26.).max(0.));
                add_fix(&mut fixes, t, lat, lon, 0.);
                let local = poses_at(&poses, &fixes, t);
                let p = pose_at(&poses, t);
                replay.begin_replay(t, t * 1e3, false);
                let a = replay.geo(&fixes, local, p.as_ref(), t);
                if i == 330 { live.reset_history(); }
                assert_eq!(a, live.geo(&fixes, local, p.as_ref(), t));
                let raw = reference.at(&fixes, local, p.as_ref(), t);
                if t < 25. { assert_eq!(a, raw); }
                if t >= 26. {
                    // The same point in the local plane, even as the car creeps.
                    let shown = a.unwrap().ground(150., 0.);
                    let (e, n) = local_position(*held.get_or_insert(shown), shown);
                    let distance = pace * (t - 26.);
                    // Within 2 m of the car, including the rotation budget.
                    assert!(e.hypot(n) <= (0.09 + 2. * 0.002) * distance + 1e-5);
                    let (e, n) = local_position(raw.unwrap().ground(150., 0.), shown);
                    drift = drift.max(e.hypot(n));
                }
            }
            assert!(drift > 0.2, "the test fixes must move the raw fit");
            let t = 33.;
            let local = poses_at(&poses, &fixes, t);
            let p = pose_at(&poses, t);
            replay.begin_replay(t, t * 1e3, false);
            assert_eq!(replay.geo(&fixes, local, p.as_ref(), t), reference.at(&fixes, local, p.as_ref(), t));
        }
    }

    #[test]
    fn google_replaces_free_imagery_and_falls_back_while_it_declines() {
        let (mut s, fake, google) = shared();
        let at = |lat: f64, lon: f64, z| TileId::containing(lat.to_radians(), lon.to_radians(), z);
        let (zurich, paris) = (at(47.378, 8.540, 17), at(48.8566, 2.3522, 17));
        assert_eq!(s.tile(TileKind::Imagery, paris).0, Source::Esri, "no key: today's behaviour");
        google.set(Google::On);
        s.pump(0.0);
        assert_eq!(s.tile(TileKind::Imagery, paris), (Source::Google, TileState::Pending));
        assert_eq!(s.tile(TileKind::Imagery, zurich).0, Source::Google);
        s.pump(1.5);
        // Google has nothing there: SWISSIMAGE, then Esri.
        fake.borrow_mut().answers.push((TileKey { source: Source::Google, tile: zurich }, Fetched::Missing));
        s.pump(2.0);
        assert_eq!(s.tile(TileKind::Imagery, zurich).0, Source::SwissImage);
        // Declined (403/429/cap): the source switches Google off; free sources draw.
        fake.borrow_mut().answers.push((TileKey { source: Source::Google, tile: paris }, Fetched::Refused));
        google.set(Google::Off);
        s.pump(3.0);
        assert_eq!(s.tile(TileKind::Imagery, paris).0, Source::Esri);
        assert!(!s.stats().paused);
        // Google's z20 where only Esri serves: nothing to ask, ancestors draw.
        assert_eq!(s.tile(TileKind::Imagery, at(48.8566, 2.3522, 20)), (Source::Esri, TileState::Missing));
    }

    #[test]
    fn a_new_solution_leaves_the_picture_in_place() {
        let fix = |i: i32, north: f64| {
            let (lat, lon) = crate::analysis::route::geographic((0.8, 0.1), f64::from(i) * 2., north);
            (f64::from(i) * 0.2, lat, lon)
        };
        let (mut route, mut other, mut poses) = (vec![], vec![], vec![]);
        for i in 0..200 {
            let (t, lat, lon) = fix(i, 0.);
            crate::analysis::route::add_fix(&mut route, t, lat, lon, 0.);
            let (t, lat, lon) = fix(i, 3. + 0.02 * f64::from(i));
            crate::analysis::route::add_fix(&mut other, t, lat, lon, 0.);
            crate::analysis::route::add_pose(&mut poses, t, 1, i as f32 * 2., 0., 0.);
        }
        let mut s = Scenery::offline();
        s.snap.rebase(0.5, -0.3, 0.02);
        let pose = crate::analysis::pose::pose_at(&poses, 20.);
        let mark = fix(120, 60.);
        let shown = |s: &mut Scenery, route: &[Fix]| s.geo(route, Poses::Local(&poses), pose.as_ref(), 20.).unwrap().to_scene(mark.1, mark.2);
        s.drive = Some(Drive::new(&route, &poses));
        let before = shown(&mut s, &route);
        (s.reloaded, s.last) = (Some(Drive::new(&other, &poses)), None);
        assert!(shown(&mut s, &other).distance(before) < 0.02);
        s.snap = Default::default();
        assert!(shown(&mut s, &other).distance(before) > 2.);
    }

    #[test]
    fn imagery_falls_back_to_esri_where_swissimage_has_nothing() {
        let (mut s, fake, _) = shared();
        let zurich = TileId::containing(47.378_f64.to_radians(), 8.540_f64.to_radians(), 17);
        assert_eq!(s.tile(TileKind::Imagery, zurich), (Source::SwissImage, TileState::Pending));
        s.pump(0.0);
        fake.borrow_mut().answers.push((TileKey { source: Source::SwissImage, tile: zurich }, Fetched::Missing));
        assert!(s.pump(10.0));
        assert_eq!(s.tile(TileKind::Imagery, zurich), (Source::Esri, TileState::Pending));
        s.pump(20.0);
        assert_eq!(fake.borrow().asked.last(), Some(&TileKey { source: Source::Esri, tile: zurich }));
        assert_eq!(s.tile(TileKind::Buildings, zurich.ancestor(14)).0, Source::OpenFreeMap);
        let mut off = Scenery::offline();
        assert_eq!(off.tile(TileKind::Buildings, zurich), (Source::OpenFreeMap, TileState::Pending));
        assert!(!off.pump(0.0) && !off.online());
    }
}
