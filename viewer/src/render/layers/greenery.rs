//! Trees, bushes, hedges, walls and fences around the car
//! (docs/scenery.md § Greenery). [`grove::Grove`] is shared: the building
//! layer plants it from the map, the aerial layer adds the photo's greenery,
//! and this layer, after both, clears the road and draws it.
pub mod crowns;
pub mod grove;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub mod hedges;
pub mod leaves;
pub mod needles;
pub mod plant;
pub mod planting;

/// The grove shared by the layers that plant and draw it.
pub type Link = std::rc::Rc<std::cell::RefCell<grove::Grove>>;

#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub use layer::Greenery;

#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod layer {
    use super::super::canopy::{Canopy, Trees};
    use super::super::env_gpu::Kit;
    use super::grove::{cards, growth, spread, Look, PHOTO_REACH, REACH};
    use super::hedges::{Hedges, Strips};
    use super::{plant::{PieceKind, Plant, Species}, planting::{occupied, Growing, Retaining}, Link};
    use crate::analysis::obstacles::Obstacle;
    use crate::log::model::{Landmark, Signal};
    use crate::render::camera::Frustum;
    use crate::render::frame::{Frame, SceneLayer, Toggle};
    use crate::render::quality::{Quality, BROWSER_DETAIL};
    use crate::render::renderer::{Painter, Pavement, Renderer};
    use crate::scenery::details::Fence;
    use crate::scenery::region::Item;
    use glam::{Vec2, Vec3, Vec3Swizzles};
    use std::cell::RefCell;
    use std::rc::Rc;

    /// Leaf cards of a tree inside a wood.
    const HIDDEN: f32 = 9.;
    /// Fences are too thin to see from farther away.
    const FENCES: f32 = 130.;
    /// Fast draws less, closer, with at most the middle level's cards.
    const FAST: (f32, f32) = (130., 14.);
    /// Over a photo the crowns only model what it shows close by.
    const PHOTO: f32 = 115.;
    /// Casters this close stay while they are off the screen.
    const SHADOW: f32 = 45.;
    /// What was measured lies nearer.
    const MEASURED: f32 = 60.;

    /// Leave room for the car and for observed objects, including a
    /// stationary vehicle between detections. Never create a track.
    fn occupied_by_traffic(f: &Frame, mid: Vec2, radius: f32) -> bool {
        if mid.x.abs() < 1.6 + radius && (-4.8 - radius..2.0 + radius).contains(&mid.y) { return true; }
        f.tracks.iter().chain(&f.parked.missing).any(|t| {
            let clear = radius + 0.5 * t.width.hypot(t.length).max(0.8);
            mid.distance_squared(Vec2::new(-t.y, -t.x)) < clear * clear
        })
    }

    /// A live traffic signal or an observed pole takes precedence over a
    /// mapped street lamp. Reports are in forward/left car coordinates.
    fn observed_mast(at: Vec2, signals: &[Signal], fixed: &[Landmark]) -> bool {
        let near = |x, y| at.distance_squared(-Vec2::new(y, x)) < 2. * 2.;
        signals.iter().any(|s| near(s.x, s.y))
            || fixed.iter().any(|p| Obstacle::from_class(p.kind) == Some(Obstacle::Pole) && near(p.x, p.y))
    }

    type Fixture = (Vec2, Vec2, Item, f32);

    /// Chunks arrive nearest first, but a full row of posts in one of
    /// them must not exhaust the next one's allowance for rails or lamps.
    #[derive(Default)]
    struct Allocation {
        lamps: usize,
        rails: usize,
        racks: usize,
    }

    impl Allocation {
        fn priority(&self, kind: Item, limit: usize) -> bool {
            match kind {
                Item::Lamp => self.lamps < limit / 4,
                Item::Railing => self.rails < limit / 4,
                _ => false,
            }
        }

        fn accepts(&self, kind: Item, used: usize, limit: usize) -> bool {
            (kind != Item::Rack || self.racks < limit / 8) && (used < limit || self.priority(kind, limit))
        }

        fn add(&mut self, out: &mut Vec<Fixture>, fixture: Fixture, limit: usize) {
            let kind = fixture.2;
            if !self.accepts(kind, out.len(), limit) { return; }
            if self.priority(kind, limit) {
                // Keep the protected part at the front. The furthest
                // unreserved item yields its place when the batch is full.
                if out.len() == limit && out.pop().is_some_and(|p| p.2 == Item::Rack) { self.racks -= 1; }
                out.insert(self.lamps + self.rails, fixture);
                if kind == Item::Lamp { self.lamps += 1; } else { self.rails += 1; }
            } else {
                self.racks += usize::from(kind == Item::Rack);
                out.push(fixture);
            }
        }
    }

    struct GreeneryPainter {
        kit: Kit,
        canopy: Canopy,
        hedges: Hedges,
        shadows: bool,
        visible: bool,
    }

    impl Painter for GreeneryPainter {
        #[cfg(feature = "native")]
        fn warm(&mut self, pass: &mut wgpu::RenderPass<'_>) {
            self.canopy.warm(&self.kit, pass);
            self.hedges.warm(&self.kit, pass);
        }

        #[cfg(feature = "native")]
        fn warm_shadow(&mut self, pass: &mut wgpu::RenderPass<'_>) {
            self.canopy.warm_shadow(&self.kit, pass);
            self.hedges.warm_shadow(&self.kit, pass);
        }

        fn casts_shadow(&self) -> bool {
            self.visible && self.shadows
        }

        fn shadow(&self, pass: &mut wgpu::RenderPass<'_>) {
            if self.casts_shadow() {
                self.hedges.draw(pass, true);
                self.canopy.draw(pass, true);
            }
        }

        fn opaque(&self, pass: &mut wgpu::RenderPass<'_>) {
            if self.visible {
                self.canopy.draw(pass, false);
            }
        }

        fn blend(&self, pass: &mut wgpu::RenderPass<'_>) {
            if self.visible {
                self.canopy.ground(pass);
                // Even solid profiles can be fading. They write depth, so
                // the ground and buildings behind them must be drawn first.
                self.hedges.draw(pass, false);
                self.hedges.rails(pass);
            }
        }
    }

    #[derive(Default)]
    pub struct Greenery {
        grove: Link,
        growing: Growing,
        retaining: Retaining,
        painter: Option<Rc<RefCell<GreeneryPainter>>>,
        /// This frame's instances and those on the GPU.
        next: (Trees, Strips),
        drawn: (Trees, Strips),
        /// Submitted last, so a crowded pavement cannot displace measured rails.
        furniture: Vec<Fixture>,
    }

    impl Greenery {
        pub fn new(grove: Link) -> Self {
            Self { grove, ..Self::default() }
        }

        fn painter(&mut self, r: &mut Renderer) -> Rc<RefCell<GreeneryPainter>> {
            let target = r.target();
            if let Some(p) = self.painter.as_ref().filter(|p| p.borrow().kit.target == target) {
                return p.clone();
            }
            let kit = Kit::new(r);
            let fresh = GreeneryPainter { canopy: Canopy::new(&kit), hedges: Hedges::new(&kit), kit, shadows: false, visible: false };
            self.drawn = Default::default();
            match &self.painter {
                Some(p) => {
                    *p.borrow_mut() = fresh;
                    p.clone()
                }
                None => {
                    let p = Rc::new(RefCell::new(fresh));
                    r.add_painter(p.clone());
                    self.painter = Some(p.clone());
                    p
                }
            }
        }

        fn hide(&mut self, r: &mut Renderer) {
            if let Some(p) = &self.painter {
                if std::mem::replace(&mut p.borrow_mut().visible, false) {
                    r.request_redraw();
                }
            }
        }
    }

    impl SceneLayer for Greenery {
        fn name(&self) -> &'static str {
            "greenery"
        }

        fn update(&mut self, r: &mut Renderer, f: &Frame) {
            let map = r.display_mode.uses_map();
            let pose = f.pose.filter(|_| self.grove.borrow().presence > 0.);
            let geo = pose.and_then(|pose| r.scenery.geo(&f.log.route, f.poses, Some(&pose), f.time));
            // The map brings its own plants. What the car measured stays.
            let grown = pose.zip(geo).filter(|_| !r.mapped());
            // What the car measured doesn't wait for the map's plants.
            if grown.is_none() && r.roadside.is_empty() && r.planting.is_empty() {
                // Prepare the map's pipelines with the other layers. The
                // AP pane needs them even if it starts with the map off.
                if cfg!(feature = "native") || map { self.painter(r); }
                return self.hide(r);
            }
            let fast = f.quality == Quality::Fast;
            let paused = !f.playing && f.seekable;
            let photo_only = !BROWSER_DETAIL && !map;
            let (reach, most) = if photo_only { (PHOTO_REACH, 18.) } else if fast { FAST } else if map { (REACH, 44.) } else { (PHOTO, 44.) };
            // Allow tree canopies over the bay, keeping trunks and shrubs off the pavement.
            let paved_bay = |at: Vec2, margin: f32| r.charging_bays.is_some_and(|[lo, hi]| {
                at.distance_squared(at.clamp(lo, hi)) <= margin * margin
            });
            let eye = r.camera.eye();
            let screen = Frustum::new(r.camera.view_projection());
            let (trees, strips) = &mut self.next;
            trees.clear();
            strips.clear();
            strips.extend(&r.roadside);
            self.furniture.clear();
            let mut borders = vec![];
            let mut woods = vec![];
            if let Some((pose, geo)) = grown {
                let plants = |at: Vec2, p: &Plant, shown: f32| {
                    let distance = at.length();
                    if distance > reach.max(MEASURED) { return; }
                    if distance < MEASURED && p.species != Species::Bush && (p.rank > 0. || p.species == Species::Thicket) { woods.push(at); }
                    if paved_bay(at, if p.species == Species::Bush { p.radius } else { 0.22 }) || distance > reach || !map && !p.seen { return; }
                    let grown = growth(p.rank, distance, reach) * shown;
                    let centre = Vec3::new(at.x, p.height * 0.5, at.y);
                    if grown <= 0. || distance > SHADOW && !r.lift.grade.sees(&screen, centre, p.height * 0.6 + p.radius) { return; }
                    // The thinner far wood closes its gaps with wider crowns.
                    let radius = p.radius * if p.rank > 0. { 1. + 0.3 * (distance / 200.).min(1.) } else { 1. };
                    let cards = cards(at, p.height, p.radius, eye).min(if p.hidden { HIDDEN } else { most });
                    trees.push([at.x, at.y, p.height, radius * spread(grown), f32::from(p.species as u8), p.seed, cards, grown]);
                };
                let raised = r.lift.placement[0][3];
                let furniture = &mut self.furniture;
                let mut allocation = Allocation::default();
                let furnishings = map && !fast && !f.layers.has(Toggle::SignalsOnly);
                // Recorded lighting draws its own masts, day and night.
                let observed = furnishings.then(|| (
                    f.log.signals.sample(f.time).map_or(&[][..], |i| f.log.signals.items(i)),
                    f.log.landmarks.sample(f.time).map_or(&[][..], |i| f.log.landmarks.items(i)),
                ));
                let (distance_limit, count_limit) = if r.live.is_some() { (55., 64) } else { (95., 192) };
                let rows = r.street_map.placement(&geo);
                let pieces = |a: Vec2, b: Vec2, p: &super::plant::Piece, shown: f32| {
                    let middle = (a + b) * 0.5;
                    let distance = middle.length();
                    if matches!(p.kind, PieceKind::Border(Fence::Wall | Fence::Hedge)) && distance < FENCES + 6. { borders.push([a, b]); }
                    let (height, radius) = match p.kind {
                        PieceKind::Furniture(Item::Lamp) => (4., 5.4),
                        PieceKind::Furniture(Item::Mast(cm)) => (f32::from(cm) * 0.005, f32::from(cm) * 0.005 + 0.2),
                        _ => (0.7, 4.),
                    };
                    if !map || distance >= FENCES || (distance >= SHADOW && !r.lift.grade.sees(&screen, Vec3::new(middle.x, height, middle.y), radius)) { return; }
                    match p.kind {
                        PieceKind::Border(kind) => strips.push(a, b, kind, p.along, growth(0., distance, FENCES) * shown),
                        PieceKind::Furniture(item) => {
                            let reach = if item == Item::Rack { 0.65 * distance_limit } else { distance_limit };
                            if !furnishings || distance >= reach || !allocation.accepts(item, furniture.len(), count_limit) { return; }
                            let opacity = growth(0., distance, reach) * shown;
                            if opacity <= 0.005 { return; }
                            if matches!(item, Item::Lamp | Item::Mast(_)) {
                                if item == Item::Lamp && r.recorded.is_some() { return; }
                                let Some((signals, fixed)) = observed else { return };
                                if observed_mast(middle, signals, fixed) { return; }
                                if furniture.iter().any(|&(u, v, kind, _)| matches!(kind, Item::Mast(_) | Item::Lamp)
                                    && middle.distance_squared((u + v) * 0.5) < 1.) { return; }
                            }
                            if item == Item::Rack
                                && furniture.iter().any(|&(u, v, kind, _)| kind == item && middle.distance_squared((u + v) * 0.5) < 1.)
                            { return; }
                            // A partial tile can arrive before the road below
                            // it. Require the drawn kerb before adding detail.
                            let gap = super::plant::fixture_gap(item);
                            let dry = |p: Vec2| r.street_map.beyond_kerb(rows, p.to_array()).is_some_and(|d| d >= gap);
                            if !dry(middle) || (item != Item::Bollard && (!dry(a) || !dry(b))) { return; }
                            if super::plant::on_water(item, [a, b], |p| r.street_map.wet(rows, p.to_array())) { return; }
                            if occupied_by_traffic(f, middle, a.distance(middle) + gap) { return; }
                            allocation.add(furniture, (a, b, item, opacity), count_limit);
                        }
                    }
                };
                let paved = r.pavement.as_ref().filter(|_| map);
                let lanes = paved.and_then(|p| Some((p.outline.as_ref()?, p.placement)));
                let look = Look {
                    log: f.log, pose: &pose, time: f.time, paused, streets: map.then_some(&r.street_map),
                    laid: paved.and_then(Pavement::laid), trunks: paved.and_then(|p| p.course.as_ref()).map_or(&[], |c| &c.trunks), built: &r.built, rails: &r.rails,
                    spanned: &|p, reach| r.lift.spanned(p, reach),
                    lanes: &|p| lanes.and_then(|(outline, placement)| crate::render::layers::street_map::seen::beyond(outline, placement, p.to_array())),
                };
                self.grove.borrow_mut().visit(&geo, &look, plants, pieces);
                let mapped = borders.len();
                let mut visible = self.retaining.frame(f.time, paused);
                for (wall, line, height) in r.hillside.walls(&geo).filter(|_| raised > 0.) {
                    let middle = (line[0] + line[1]) * 0.5;
                    if middle.length() >= FENCES { continue; }
                    let held = r.rails.iter().any(|&p| p.distance_squared(middle) < 9.) || occupied(middle, &borders[..mapped]);
                    strips.retaining(line, height * raised, visible(wall.foot, held));
                    borders.push(line);
                }
            }
            let land = geo.filter(|_| r.lift.placement[0][3] > 0.).map(|g| g.enu_to_scene(r.hillside.anchor).inverse());
            let clear = |[a, b]: [Vec2; 2]| {
                let middle = (a + b) * 0.5;
                !occupied(middle, &borders) && !land.is_some_and(|m| {
                    let map = |v: Vec2| m.transform_point3(Vec3::new(v.x, 0., v.y)).xy();
                    r.hillside.bank(map(middle), (map(middle + (b - a).perp()) - map(middle)).normalize_or_zero())
                })
            };
            for bank in &self.grove.borrow().banks {
                if clear([bank.a, bank.b]) { strips.plant(bank); }
            }
            if let Some(pose) = f.pose {
                r.planting.retain(|&(line, ..)| clear(line));
                let shrubs = self.growing.follow(&pose, f.time, paused, &r.planting, &woods,
                    |line, height, shown| strips.measured(Fence::Hedge, line, height, 0., shown));
                for s in shrubs {
                    if paved_bay(s.at, s.radius) { continue; }
                    let cards = cards(s.at, s.height, s.radius, eye).min(most);
                    trees.push([s.at.x, s.at.y, s.height, s.radius * spread(s.grown), f32::from(Species::Bush as u8), s.seed, cards, s.grown]);
                }
            }
            for &(a, b, item, shown) in &self.furniture { strips.furniture(a, b, item, shown); }
            if let Some(geo) = geo.filter(|_| map && !fast && !f.layers.has(Toggle::SignalsOnly)) {
                strips.overhead(&geo, &r.scenery.details, self.grove.borrow().presence, r.live.is_some());
            }
            trees.sort(Vec2::new(eye.x, eye.z));

            let painter = self.painter(r);
            let mut p = painter.borrow_mut();
            #[cfg(target_arch = "wasm32")]
            {
                let GreeneryPainter { kit, canopy, .. } = &mut *p;
                if canopy.load(kit) { r.request_redraw(); }
            }
            let changed = self.next != self.drawn;
            if changed {
                let GreeneryPainter { kit, canopy, hedges, .. } = &mut *p;
                canopy.update(kit, &self.next.0);
                hedges.update(kit, &self.next.1);
                std::mem::swap(&mut self.next, &mut self.drawn);
            }
            // The photo already includes shadows. Keep just contact shade
            // on the AP pane and leave its sun pass to the road users.
            let shadows = !fast && !photo_only;
            if changed || !p.visible || p.shadows != shadows {
                (p.visible, p.shadows) = (true, shadows);
                r.request_redraw();
            }
        }
    }

    #[test]
    fn crowded_pavements_keep_room_for_lights_and_rails_without_growing() {
        let mut list = vec![];
        let mut budget = Allocation::default();
        for kind in [Item::Rack, Item::Bollard, Item::Railing, Item::Lamp] {
            for _ in 0..96 {
                budget.add(&mut list, (Vec2::X, Vec2::Y, kind, 1.), 64);
                assert!(list.len() <= 64);
            }
        }
        assert_eq!(list.len(), 64);
        let count = |kind| list.iter().filter(|p| p.2 == kind).count();
        assert_eq!((count(Item::Rack), count(Item::Railing), count(Item::Lamp)), (8, 16, 16));
        assert!(list[..32].iter().all(|p| matches!(p.2, Item::Lamp | Item::Railing)));
    }

    #[test]
    fn static_lamps_yield_to_live_signals_and_poles() {
        let at = Vec2::new(6., -18.);
        let signal = Signal { x: 18., y: -5., height: 3., state: 1, right_arrow: false };
        let pole = Landmark { dimensions: [0.; 3], x: 17., y: -6., height: 0., yaw: 0., value: 0, id: 1, kind: 45 };
        assert!(observed_mast(at, &[signal], &[]));
        assert!(observed_mast(at, &[], &[pole]));
        assert!(!observed_mast(-at, &[signal], &[pole]));
        assert!(!observed_mast(at, &[], &[Landmark { kind: 34, ..pole }]));
    }
}
