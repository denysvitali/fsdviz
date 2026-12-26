//! How high the houses stand on the shaped ground.
use super::roads::Land;
use super::Hillside;
use crate::analysis::route::local_position;
use crate::render::layers::bridges::{hollow::Hollow, Overpasses};
use crate::render::layers::buildings_mesh::{Part, Plan};
use glam::Vec2;
use std::rc::Rc;

/// Metres from the anchor from where a house keeps its height, unless that
/// changes by more.
const FAR: f32 = 110.;
const LITTLE: f32 = 1.2;

/// How high the parts of one building tile stand, a byte each: on a hill, or
/// on the land sunk below a bridge of ours.
#[derive(Clone, Default)]
pub struct Raised {
    fields: u64,
    steps: u64,
    /// What `parts` were measured on.
    land: Option<Rc<Land>>,
    /// Metres before and after the field changed.
    pub(super) parts: Vec<[f32; 2]>,
    /// The heights on the land that is coming, as far as they are known.
    pub(super) next: Option<(Rc<Land>, Vec<f32>)>,
    eased: f32,
    hollow: Option<Rc<Hollow>>,
    turned: f32,
    sunk: Vec<f32>,
}

impl Raised {
    /// Down with the land. True when a height changed.
    pub fn sink(&mut self, over: &Overpasses, plan: &Plan) -> bool {
        // A few centimetres a step.
        let (hollow, turned) = (over.works.hollow.as_ref(), (over.turned * 100.).round() / 100.);
        if self.hollow.as_ref().map(Rc::as_ptr) == hollow.map(Rc::as_ptr) && (hollow.is_none() || self.sunk.len() == plan.parts.len() && self.turned == turned) { return false; }
        self.turned = turned;
        let (e, n) = local_position(over.anchor, plan.tile.center());
        let by = Vec2::new(e as f32, n as f32);
        let sunk = hollow.map_or(vec![], |h| carried(plan, |id| -h.stand(plan.points[plan.rings[plan.parts[id as usize].rings.start].clone()].iter().map(|&p| Vec2::from(p) + by), turned)));
        self.hollow = hollow.cloned();
        let changed = sunk != self.sunk;
        self.sunk = sunk;
        changed
    }

    /// Finds how high more of the houses stand on the land that is coming.
    /// True while there are more.
    pub fn prepare(&mut self, hills: &Hillside, plan: &Plan) -> bool {
        /// Of those that count, a frame.
        const HOUSES: usize = 100;
        let Some((anchor, land)) = &hills.coming else { self.next = None; return false };
        if self.next.as_ref().is_none_or(|n| !Rc::ptr_eq(&n.0, land)) { self.next = Some((land.clone(), vec![])); }
        let known = &mut self.next.as_mut().expect("just set").1;
        if known.len() == plan.parts.len() { return false; }
        let (e, n) = local_position(*anchor, plan.tile.center());
        let (by, mut left) = (Vec2::new(e as f32, n as f32), HOUSES);
        while left > 0 && known.len() < plan.parts.len() {
            let id = known.len();
            let counts = on_ground(&plan.parts[id]) && Land::most(plan, id as u32, by) > 0.;
            left -= usize::from(counts);
            known.push(if counts { land.stand(plan, id as u32, by) } else { 0. });
        }
        if known.len() < plan.parts.len() { return true; }
        ride(plan, known);
        false
    }

    /// Follows the field. True when a height drawn changed.
    pub fn follow(&mut self, hills: &Hillside, plan: &Plan) -> bool {
        if self.steps == hills.steps && (self.parts.len() == plan.parts.len() || hills.fields == 0) { return false; }
        let first = self.parts.len() != plan.parts.len();
        if self.fields != hills.fields || first {
            let land = hills.field.relief.as_ref().map(|r| &r.land);
            // The same land under another roadside: every house stays.
            let same = !first && self.land.as_ref().map(Rc::as_ptr) == land.map(Rc::as_ptr);
            let ready = self.next.take().filter(|(l, known)| land.is_some_and(|land| Rc::ptr_eq(l, land)) && known.len() == plan.parts.len());
            let after = if same { self.parts.iter().map(|p| p[1]).collect() } else if let Some((_, known)) = ready { known } else {
                let (e, n) = local_position(hills.anchor, plan.tile.center());
                land.map_or_else(|| vec![0.; plan.parts.len()], |land| carried(plan, |id| land.stand(plan, id, Vec2::new(e as f32, n as f32))))
            };
            // How high our road lies far to the side is a matter of opinion. A
            // house over there doesn't move for a little.
            let (e, n) = local_position(hills.anchor, plan.tile.center());
            let far = |i: usize| (Vec2::from(plan.parts[i].min) + Vec2::new(e as f32, n as f32)).length() > FAR;
            let after = after.into_iter().enumerate().map(|(i, to)| self.parts.get(i).map(|p| p[1]).filter(|was| far(i) && (to - was).abs() < LITTLE).unwrap_or(to)).collect::<Vec<_>>();
            // A tile that loads later stands where it belongs at once.
            let late = self.parts.is_empty() && !hills.rising;
            self.parts = after.into_iter().enumerate().map(|(i, to)| [if late { to } else { self.shown(i) }, to]).collect();
            (self.fields, self.land) = (hills.fields, land.cloned());
        }
        (self.steps, self.eased) = (hills.steps, hills.eased);
        first || self.parts.iter().any(|[from, to]| from != to)
    }

    fn shown(&self, part: usize) -> f32 {
        self.parts.get(part).map_or(0., |&[from, to]| if self.eased < 1. { from + (to - from) * self.eased } else { to })
    }

    /// The lowest and the highest.
    pub fn reach(&self) -> [f32; 2] {
        [self.sunk.iter().copied().fold(0., f32::min), self.parts.iter().map(|p| p[0].max(p[1])).fold(0., f32::max)]
    }

    /// The last of each part's four bytes for buildings.wgsl: 14 m below our
    /// road to `MOST` above it.
    pub fn texels(&self, out: &mut [u8]) {
        for (i, t) in out.chunks_exact_mut(4).enumerate() {
            t[3] = (105. + 7.5 * (self.shown(i) + self.sunk.get(i).copied().unwrap_or(0.))).round() as u8;
        }
    }
}

/// Every part's height, by `stand` for those on the ground.
pub(super) fn carried(plan: &Plan, stand: impl Fn(u32) -> f32) -> Vec<f32> {
    let mut lifts: Vec<f32> = plan.parts.iter().enumerate().map(|(id, p)| if on_ground(p) { stand(id as u32) } else { 0. }).collect();
    ride(plan, &mut lifts);
    lifts
}

/// Where each part of a building tile stands, for buildings.wgsl: the slope of
/// our road counts there for all of it. Two bytes east and two north of the
/// tile's centre, in sixteenths of a metre, the high ones first.
pub fn feet(plan: &Plan) -> Vec<[u8; 4]> {
    let middle = |id: usize| [0, 1].map(|k| (plan.parts[id].min[k] + plan.parts[id].max[k]) / 2.);
    (0..plan.parts.len()).map(|id| {
        let at = if on_ground(&plan.parts[id]) { middle(id) } else { carrier(plan, id).map_or(middle(id), |other| middle(other as usize)) };
        let [[a, b], [c, d]] = at.map(|v| ((v * 16. + 32768.).round().clamp(0., 65535.) as u16).to_be_bytes());
        [a, b, c, d]
    }).collect()
}

/// What an upper part rides on.
fn carrier(plan: &Plan, id: usize) -> Option<u32> {
    let part = &plan.parts[id];
    let middle = [0, 1].map(|k| (part.min[k] + part.max[k]) / 2.);
    let mut below: Option<(f32, u32)> = None;
    plan.near(middle, 2., |other| {
        if !on_ground(&plan.parts[other as usize]) { return; }
        let gap = plan.distance(other, middle);
        if gap < 2. && below.is_none_or(|(best, _)| gap < best) { below = Some((gap, other)); }
    });
    below.map(|b| b.1)
}

fn on_ground(p: &Part) -> bool {
    p.min_height < 0.5 || p.canopy()
}

/// Upper parts ride on whatever carries them.
fn ride(plan: &Plan, lifts: &mut [f32]) {
    for (id, _) in plan.parts.iter().enumerate().filter(|(_, p)| !on_ground(p)) {
        if let Some(other) = carrier(plan, id) { lifts[id] = lifts[other as usize]; }
    }
}
