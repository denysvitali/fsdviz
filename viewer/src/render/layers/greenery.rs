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
        furniture: Vec<(Vec2, Vec2, Item, f32)>,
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
            let grown = pose.zip(geo);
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
                    if distance < MEASURED && p.species != Species::Bush && (p.rank > 0. || p.species == Species::Thicket) { woods.push(at); }
                    if distance > reach || !map && !p.seen { return; }
                    let grown = growth(p.rank, distance, reach) * shown;
                    let centre = Vec3::new(at.x, p.height * 0.5, at.y);
                    if grown <= 0. || distance > SHADOW && !screen.visible(r.lift.grade.bend(centre), p.height * 0.6 + p.radius) { return; }
                    // The thinner far wood closes its gaps with wider crowns.
                    let radius = p.radius * if p.rank > 0. { 1. + 0.3 * (distance / 200.).min(1.) } else { 1. };
                    let cards = cards(at, p.height, p.radius, eye).min(if p.hidden { HIDDEN } else { most });
                    trees.push([at.x, at.y, p.height, radius * spread(grown), f32::from(p.species as u8), p.seed, cards, grown]);
                };
                let raised = r.lift.placement[0][3];
                let furniture = &mut self.furniture;
                let furnishings = map && !fast && !f.layers.has(Toggle::SignalsOnly);
                let (distance_limit, count_limit) = if r.live.is_some() { (55., 64) } else { (95., 192) };
                let rows = r.street_map.placement(&geo);
                let pieces = |a: Vec2, b: Vec2, p: &super::plant::Piece, shown: f32| {
                    let middle = (a + b) * 0.5;
                    let distance = middle.length();
                    if matches!(p.kind, PieceKind::Border(Fence::Wall | Fence::Hedge)) && distance < FENCES + 6. { borders.push([a, b]); }
                    if !map || distance >= FENCES || (distance >= SHADOW && !screen.visible(r.lift.grade.bend(Vec3::new(middle.x, 0.7, middle.y)), 4.)) { return; }
                    match p.kind {
                        PieceKind::Border(kind) => strips.push(a, b, kind, p.along, growth(0., distance, FENCES) * shown),
                        PieceKind::Furniture(item) => {
                            if !furnishings || distance >= distance_limit || furniture.len() >= count_limit { return; }
                            // A partial tile can arrive before the road below
                            // it. Require the drawn kerb before adding detail.
                            let gap = if item == Item::Bench { 0.48 } else { 0.24 };
                            let dry = |p: Vec2| r.street_map.beyond_kerb(rows, p.to_array()).is_some_and(|d| d >= gap);
                            if !dry(middle) || (item != Item::Bollard && (!dry(a) || !dry(b))) { return; }
                            if super::plant::on_water(item, [a, b], |p| r.street_map.wet(rows, p.to_array())) { return; }
                            if occupied_by_traffic(f, middle, a.distance(middle) + 0.24) { return; }
                            furniture.push((a, b, item, growth(0., distance, distance_limit) * shown));
                        }
                    }
                };
                let paved = r.pavement.as_ref().filter(|_| map);
                let look = Look {
                    log: f.log, pose: &pose, time: f.time, paused, streets: map.then_some(&r.street_map),
                    laid: paved.and_then(Pavement::laid), trunks: paved.and_then(|p| p.course.as_ref()).map_or(&[], |c| &c.trunks), built: &r.built, rails: &r.rails,
                    spanned: &|p, reach| r.lift.spanned(p, reach),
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
                    let cards = cards(s.at, s.height, s.radius, eye).min(most);
                    trees.push([s.at.x, s.at.y, s.height, s.radius * spread(s.grown), f32::from(Species::Bush as u8), s.seed, cards, s.grown]);
                }
            }
            for &(a, b, item, shown) in &self.furniture { strips.furniture(a, b, item, shown); }
            trees.sort(Vec2::new(eye.x, eye.z));

            let painter = self.painter(r);
            let mut p = painter.borrow_mut();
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
}
