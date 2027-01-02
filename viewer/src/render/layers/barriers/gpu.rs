//! The layer that lays out and draws the roadside.
use super::*;
use crate::analysis::barriers::memory::{further, Roadside, EASE};
use crate::analysis::barriers::{barrier_parts, faces, off_tracks, rail_parts, wall_parts, CAP, WALL};
use crate::analysis::guard_rail::{guard_rail, POST};
use crate::analysis::geo::GeoFrame;
use crate::analysis::pose::{pose_at, relative, with_poses};
use crate::analysis::route::local_position;
use crate::analysis::world::Section;
use crate::render::frame::{Frame, Toggle};
use crate::render::layers::aerial::RoadMask;
use crate::render::layers::greenery::hedges::Strips;
use crate::render::layers::pavement::past_outline;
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
        pending: Option<super::worker::Pending>,
    banks: Rc<[verge::Bank]>,
    /// By which its kerbs move the mapped ones, and what that started from.
    carry: onward::Carry,
    before: Before,
    /// That goes by the lanes seen, as no map has our road.
    bare: bool,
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

impl Before {
    fn of(carried: Option<(onward::Carry, [f64; 2], bool)>, of: &Roadside, live: bool, bare: bool) -> Self {
        let near = |[e, n]: [f64; 2]| (e - of.origin.east).hypot(n - of.origin.north) < 20.;
        match carried.filter(|c| near(c.1) && c.2 == bare) {
            _ if !live => Self::Laid,
            Some((carry, ..)) => Self::Known(carry),
            None => Self::Fresh,
        }
    }
}

impl Side {
    /// Only an upcoming state has time for a round trip to a worker or thread.
    fn begin(of: &Rc<Roadside>, map: Map, streets: Streets, ahead: bool, before: Before, bare: bool) -> Self {
        let mut side = Self {
            of: of.clone(), lines: map.tell(of), mask: Rc::default(), raster: None, banks: Rc::default(), carry: Default::default(), before, bare, pending: None,
        };
        if map.mapped.is_some() { side.ground(streets, ahead); }
        side
    }

    fn step(&mut self) {
        if let Some(raster) = self.raster.take_if(|r| !r.sweep()) { self.mask = raster.finish(&self.of.outline.known); }
    }

    /// Takes over a mask that was painted meanwhile.
    #[cfg(feature = "native")]
    fn poll(&mut self) {
        if let Some(mask) = self.pending.as_ref().and_then(super::worker::Pending::poll) { (self.mask, self.pending) = (mask, None); }
    }

    fn finish(&mut self) {
        if let Some(job) = self.pending.take() { self.mask = job.finish(&self.of.outline.known); }
        while self.raster.is_some() { self.step(); }
    }

    fn ground(&mut self, streets: Streets, ahead: bool) {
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
        self.pending = None;
        if ahead {
            if let Some(ready) = super::worker::submit(&edges, &onward, known) {
                self.pending = Some(super::worker::Pending { edges, onward, ready });
                return;
            }
        }
        let mut raster = verge::Raster::new(&edges, &onward);
        raster.sweep();
        self.raster = Some(raster);
    }

    /// Follows the map as it loads. Mostly nothing changes. `later`: the old
    /// mask can stay until the new one is painted.
    fn retell(&mut self, map: Map, streets: Streets, redrawn: bool, bare: bool, later: bool) {
        // Offsets from the map say nothing about those from the lanes.
        let other = std::mem::replace(&mut self.bare, bare) != bare;
        if other && self.before != Before::Laid { self.before = Before::Fresh; }
        let redrawn = redrawn || other;
        let lines = map.tell(&self.of);
        if !redrawn && lines == self.lines && self.mask.is_empty() == map.mapped.is_none() { return; }
        self.lines = lines;
        if map.mapped.is_some() {
            let later = later && !self.mask.is_empty();
            self.ground(streets, later);
            if !later { self.finish(); }
        } else {
            self.pending = None;
            self.mask = Rc::default();
            self.banks = Rc::default();
            self.carry = Default::default();
        }
    }
}

/// The car this far past the nearest mapped road is on none, metres. The
/// ground shader stops trusting the map there as well.
const UNMAPPED: f32 = 2.5;

/// Metres beyond the mapped kerb, if drawn, of a place in the frame of a
/// memory's origin. Without a map, beyond the lanes seen.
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

/// How the surroundings affect the measured roadside.
#[derive(Clone, Copy)]
struct Map<'a> {
    garage: bool,
    built: &'a Built,
    mapped: Option<&'a Mapped>,
}

impl Map<'_> {
    fn tell(&self, of: &Roadside) -> [Vec<Vec<Lip>>; 2] {
        let mut told = if self.garage {
            // Set-back faces outdoors can be planting or a facade. In a
            // garage keep the measured wall beyond the kerb. The surface
            // map above it cannot tell us which faces to hide.
            let mut lines = [of.outline.lines.clone(), of.outline.faces.clone()];
            lines[1].extend_from_slice(&of.outline.far);
            for p in lines.iter_mut().flatten().flatten() { p.face = Face::Solid; }
            lines
        } else {
            self.outside(of)
        };
        for line in told.iter_mut().flatten() { clear_bumpers(line, of.axle, of.facing); }
        told
    }

    fn outside(&self, of: &Roadside) -> [Vec<Vec<Lip>>; 2] {
        let road = |p: Vec2| verge::cell(p).is_some_and(|i| of.outline.known[i] < 0);
        let mut far = of.outline.far.clone();
        let mut onward = vec![];
        for line in &mut far {
            let bare: Vec<_> = (0..line.len()).map(|i| {
                self.mapped.is_none() || self.built.meets(heading(line, i, &of.origin).0, YARD, |_, _| true)
            }).collect();
            if let Some(mapped) = self.mapped { mapped.tell(line, &of.origin); }
            let bare: Vec<_> = line.iter().zip(bare).map(|(p, bare)| (bare, p.face == Face::Planting)).collect();
            self.built.carry(line, &of.origin);
            let retained = self.built.retain(line, &of.origin);
            let none: Vec<_> = line.iter().zip(bare).zip(self.built.taken(line, &of.origin)).map(|((p, (bare, planted)), taken)| {
                // No longer taken for planting: it goes on from a bridge.
                let retains = planted && p.face == Face::Solid;
                bare && p.height < SPANS && !retains || taken
            }).collect();
            open(line, &none);
            if let Some(mut rest) = retained.then(|| Built::onward(line, of.axle, of.facing, road)).flatten() {
                let crossed = self.mapped.map_or_else(Vec::new, |mapped| mapped.crossed(&rest, &of.origin));
                open(&mut rest, &crossed);
                onward.push(rest);
            }
        }
        far.extend(onward);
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
        let rest = self.built.span(&told.concat(), &of.origin, road);
        told[1].extend(rest);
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
    garage: bool,
    ground: bool,
    built: u32,
    mapped: u32,
    /// The drawing, and how often it moved.
    streets: (u64, u32),
    bare: bool,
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
    carried: Option<(onward::Carry, [f64; 2], bool)>,
    /// The state `faces` lead to.
    shown: Option<(Rc<Roadside>, Told)>,
    faces: transitions::Timeline,
}

impl Barriers {
    /// Only packets are numbered anew. The states go on in the next window
    /// (`Memory::finish_window`), and with them what was drawn of them.
    pub fn reset_history(&mut self) {
        self.rails = None;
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
        if !known { r.built.forget(); }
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
        let ground = !r.garage && !f.layers.has(Toggle::SignalsOnly)
            && (f.layers.photos() || r.display_mode.uses_map() && f.layers.has(Toggle::RealBuildings))
            && r.scenery_detail() != SceneryDetail::Off && !f.log.route.is_empty();
        let mut memory = f.roadside.borrow_mut();
        let learning = {
            let _span = crate::render::trace::span("roadside fit");
            if live { memory.follow_live(f.log, time) } else { memory.follow(f.log, time); false }
        };
        if learning { r.turn.take(); }
        let passed = if live && f.seekable { memory.replay_ease(f.log, time) } else { time - known(f.time - EASE) };
        let (old, new, u) = match memory.at(time, passed) {
            // Not yet on its way in: there is time to lay it out next frame.
            [Some((old, _)), Some((_, 0.))] => (None, old, 1.),
            [old, Some((new, u))] => (old, new, u),
            _ => { (self.shown, self.next) = (None, None); return false }
        };
        let span = crate::render::trace::span("roadside map");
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
        // A road that no map has goes on as the lanes seen there do. Their
        // outline is a guess as well and gets the same correction.
        let kerbs = &r.street_map;
        let unmapped = |geo: &GeoFrame| kerbs.beyond_kerb(kerbs.placement(geo), [0.; 2]).is_none_or(|d| d >= UNMAPPED);
        let lanes = if live && ground && eased.as_ref().is_none_or(unmapped) {
            r.pavement.as_ref().and_then(|p| Some((p.outline.clone()?, p.placement))).map(|seen| {
                let route = || scenery.path.clone().unwrap_or_else(|| RoadMask::route(f.log, f.poses, &pose, f.time));
                (seen, RoadMask::along(f.log, f.time, route))
            })
        } else { None };
        let key = Told {
            low: live && !ground, garage: r.garage, ground, built: r.built.version, mapped: self.mapped.version,
            streets: if ground { (r.street_map.revision(), self.laid.moves) } else { (0, 0) },
            bare: lanes.is_some(),
        };
        let map = Map { garage: r.garage, built: &r.built, mapped: ground.then_some(&self.mapped.near) };
        let streets = |origin: &PoseSample| -> Box<dyn Fn(Vec2) -> Option<f32> + '_> {
            let lie = match rest(origin) {
                Some(geo) => Some((Mat4::IDENTITY, kerbs.placement(&geo))),
                None => eased.map(|geo| (place(origin), kerbs.placement(&geo))),
            };
            if let Some(((pixels, placement), mask)) = &lanes {
                let place = place(origin);
                return Box::new(move |p| {
                    let p = place.transform_point3(Vec3::new(p.x, 0., p.y));
                    let lane = if mask.points.len() > 1 { mask.beyond(p.x, p.z) as f32 } else { 4. };
                    Some(past_outline(pixels, *placement, [p.x, p.z])?.min(lane).clamp(-4., 4.))
                });
            }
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
                        s.retell(map, streets, k.streets != key.streets, key.bare, cfg!(feature = "native") && live);
                    } else {
                        *side = None;
                    }
                }
            }
        }
        #[cfg(feature = "native")]
        for side in self.sides.iter_mut().flatten() { side.poll(); }
        // A state keeps its slot, and with it its texture on the GPU.
        let slot = |sides: &[Option<Side>; 2], of: &Rc<Roadside>| sides.iter().position(|s| s.as_ref().is_some_and(|s| Rc::ptr_eq(&s.of, of)));
        let mut free = old.as_ref().and_then(|o| slot(&self.sides, &o.0)).map_or(0, |i| 1 - i);
        drop(span);
        let span = crate::render::trace::span("roadside ground");
        for (of, opacity) in old.iter().map(|o| (&o.0, o.1)).chain([(&new, u)]) {
            let i = slot(&self.sides, of).unwrap_or_else(|| {
                let mut side = self.next.take_if(|s| Rc::ptr_eq(&s.of, of))
                    .unwrap_or_else(|| Side::begin(of, map, streets, false, Before::of(self.carried, of, live, key.bare), key.bare));
                side.finish();
                self.carried = ground.then_some((side.carry, [of.origin.east, of.origin.north], side.bare));
                self.sides[free] = Some(side);
                free
            });
            free = 1 - i;
            let side = self.sides[i].as_ref().unwrap();
            if ground && opacity > 0. {
                r.kerbs[i] = Some(verge::Placement { mask: side.mask.clone(), banks: side.banks.clone(), frame: place(&of.origin), opacity, carry: side.carry });
            }
        }
        drop(span);
        // A recording's next state gets ready before its time, a step a
        // frame. Where the map isn't at rest it tells more by then.
        if !live && f.playing {
            let after = memory.next(time).filter(|of| !ground || rest(&of.origin).is_some()).cloned();
            let begun = after.as_ref().and_then(|of| self.next.take_if(|s| Rc::ptr_eq(&s.of, of)));
            if let Some(of) = after.filter(|_| begun.as_ref().is_none_or(|s| s.raster.is_some()) && r.turn.may(Job::Roadside)) {
                self.next = Some(match begun {
                    Some(mut side) => { side.step(); side }
                    None => Side::begin(&of, map, streets, true, Before::Laid, false),
                });
            } else {
                self.next = begun;
                if let Some(scan) = memory.due(f.log, time).filter(|_| r.turn.may(Job::Roadside)) { memory.prepare(f.log, scan); }
            }
        }
        let _span = crate::render::trace::span("roadside faces");
        // The live one as soon as it is fitted, on a thread.
        if cfg!(feature = "native") && live && !learning {
            if let Some(of) = memory.next(time).filter(|of| !self.next.as_ref().is_some_and(|s| Rc::ptr_eq(&s.of, of))) {
                self.next = Some(Side::begin(of, map, streets, true, Before::of(self.carried, of, live, key.bare), key.bare));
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
            r.built.learn(side.lines.iter().flatten(), &new.origin);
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

    #[test]
    fn a_set_back_wall_stays_visible_in_a_garage_without_map_ground() {
        let origin = test_pose(0., 0., 0., std::f64::consts::FRAC_PI_2, false);
        let far = (0..18).map(|i| Lip {
            at: Vec2::new(3., -0.5 * i as f32), height: 1.5, sure: 1., face: Face::Planting, ..Default::default()
        }).collect();
        let of = test_roadside(origin, Outline { far: vec![far], ..Default::default() });
        let outside = Map { garage: false, built: &Built::default(), mapped: None };
        assert!(outside.tell(&of)[1].is_empty());
        let inside = Map { garage: true, ..outside }.tell(&of);
        assert_eq!(inside[1].len(), 1);
        assert!(inside[1][0].iter().all(|p| p.face == Face::Solid && p.height == 1.5));
        assert!(outside.tell(&of)[1].is_empty());
    }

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
            let map = Map { garage: false, built: &built, mapped: Some(&Mapped::default()) };
            let streets: Streets = &|_| Box::new(move |p| Some((p.x - 4.5 - off as f32).clamp(-4., 4.)));
            match &mut side {
                Some(side) => side.retell(map, streets, laid.moves != before, false, false),
                None => side.insert(Side::begin(&of, map, streets, false, Before::Laid, false)).finish(),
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

    /// Compare the last fitted roadside to confirmed park assist rays before
    /// map classification, scan animation and the final bumper guard. Measure
    /// the previous sample on today's rays so the car's motion cancels out.
    #[test]
    #[ignore = "needs FSDVIZ_FSDLOG and FSDVIZ_TIMES"]
    fn wall_replay() {
        use crate::analysis::{barriers::memory::Memory, clearance::Contour, parking::CONTOUR_ORIGIN};
        fn hit(lines: &[[Vec2; 2]], from: Vec2, ray: Vec2) -> f32 {
            lines.iter().filter_map(|&[a, b]| {
                let t = (a - from).perp_dot(ray) / (a - b).perp_dot(ray);
                (0. ..=1.).contains(&t).then(|| (a.lerp(b, t) - from).dot(ray))
            }).filter(|&d| d > 0.).min_by(f32::total_cmp).unwrap_or(f32::NAN)
        }
        let (_, log) = crate::log::parity::recording();
        let map = Map { garage: false, built: &Built::default(), mapped: None };
        let origin = Vec2::from(CONTOUR_ORIGIN.map(|v| v as f32));
        let mut memory = Memory::default();
        let mut previous = None;
        // Measure the same stretch even while the vehicle turns. The anchor
        // is only a coordinate frame and never enters the roadside fit.
        let anchor = std::env::var("FSDVIZ_PROFILE_AT").ok().map(|s| {
            let at = s.parse().unwrap();
            assert!((0. ..=log.duration).contains(&at));
            pose_at(&log.poses, at).filter(|p| !p.gap && p.heading.is_finite()).expect("missing reference pose")
        });
        if anchor.is_some() {
            eprintln!("time,scan,right_m,wall_axis_m");
        } else {
            eprintln!("time,scan,direction,confirmed_m,wall_axis_m,change_m");
        }
        for time in std::env::var("FSDVIZ_TIMES").unwrap().split(',').map(|s| s.trim().parse::<f64>().unwrap()) {
            assert!((0. ..=log.duration).contains(&time));
            let Some(pose) = pose_at(&log.poses, time) else { continue };
            memory.follow(&log, time);
            let [_, Some((new, _))] = memory.at(time, memory.replay_ease(&log, time)) else { continue };
            let walls = |of: &Roadside| {
                let frame = packet_frame(&relative(Some(&of.origin), Some(anchor.as_ref().unwrap_or(&pose))));
                let here = |p: EdgePoint| frame.transform_point3(Vec3::new(p.x as f32, 0., p.z as f32)).xz() - origin;
                faces(map.tell(of).iter().flatten(), false).iter().flat_map(|run| run.line.windows(2))
                    .map(|w| [here(w[0]), here(w[1])]).collect::<Vec<_>>()
            };
            let current = walls(&new);
            if anchor.is_some() {
                for i in -10..=10 {
                    let x = i as f32 * 0.5;
                    let distance = hit(&current, Vec2::X * x, Vec2::NEG_Y);
                    eprintln!("{time:.3},{:.3},{x},{distance:.3}", new.origin.time);
                }
                continue;
            }
            let old = previous.as_deref().map(walls).unwrap_or_default();
            previous = Some(new.clone());
            let points = Contour::at(&log, time).filter(|c| c.cm.is_some()).map(|c| {
                c.segments().filter(|(k, ..)| c.confirmed(*k)).map(|(_, [p, _], _)| Vec2::from(p.map(|v| v as f32)) - origin).collect::<Vec<_>>()
            }).unwrap_or_default();
            for (name, axis) in [("front", Vec2::NEG_Y), ("back", Vec2::Y), ("left", Vec2::NEG_X), ("right", Vec2::X)] {
                let score = |p: &Vec2| p.normalize_or_zero().dot(axis);
                let point = points.iter().filter(|p| score(p) > 0.98).max_by(|a, b| score(a).total_cmp(&score(b)));
                let ray = point.map_or(axis, |p| p.normalize());
                let measured = point.map_or(f32::NAN, |p| p.length());
                let wall = hit(&current, Vec2::ZERO, ray);
                eprintln!("{time:.3},{:.3},{name},{measured:.3},{wall:.3},{:.3}", new.origin.time, wall - hit(&old, Vec2::ZERO, ray));
            }
        }
    }
}
