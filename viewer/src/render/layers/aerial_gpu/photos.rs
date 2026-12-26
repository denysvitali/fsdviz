//! The photos near the car, as the road snap and the greenery read them.
use crate::render::layers::aerial::uv_affine;
use crate::scenery::snap::photo::{Edge, Field, Luma};
use std::rc::Rc;

/// One drawn leaf's photo: scene (x, z) → its texture's uv.
pub struct Photo {
    origin: [f64; 2],
    /// (dx, dz) → (du, dv).
    m: [f64; 4],
    uv0: [f64; 2],
    luma: Rc<Luma>,
}

/// The drawn leaves near the car, for the road snap.
#[derive(Default)]
pub struct Photos(pub Vec<Photo>);

impl Photos {
    pub fn foliage(&self, at: glam::Vec2) -> bool {
        self.0.iter().any(|p| {
            let (dx, dz) = (f64::from(at.x) - p.origin[0], f64::from(at.y) - p.origin[1]);
            let u = p.uv0[0] + p.m[0] * dx + p.m[1] * dz;
            let v = p.uv0[1] + p.m[2] * dx + p.m[3] * dz;
            p.luma.foliage(u as f32, v as f32, 1.15 * p.m[0].hypot(p.m[1]) as f32)
        })
    }

    /// Corners NW, NE, SE, SW (scene x, z) and the uv rectangle they show.
    pub fn add(&mut self, corners: &[[f32; 2]; 4], uv: [f32; 4], luma: Rc<Luma>) {
        let p = |k: usize| [f64::from(corners[k][0]), f64::from(corners[k][1])];
        if let Some((origin, m, uv0)) = uv_affine(p(0), p(1), p(3), uv.map(f64::from)) {
            self.0.push(Photo { origin, m, uv0, luma });
        }
    }
}

impl Field for Photos {
    fn luma(&self, x: f64, z: f64) -> Option<f64> {
        self.0.iter().find_map(|p| {
            let (dx, dz) = (x - p.origin[0], z - p.origin[1]);
            let (u, v) = (p.uv0[0] + p.m[0] * dx + p.m[1] * dz, p.uv0[1] + p.m[2] * dx + p.m[3] * dz);
            p.luma.sample(u, v)
        })
    }
}

/// Our lane edges ahead of the car in the scene frame (x right, −z ahead).
pub fn lane_edges(log: &crate::log::model::Log, time: f64) -> Vec<Edge> {
    let Some(i) = log.lanes.packets.sample(time) else { return vec![] };
    log.lanes
        .packets
        .items(i)
        .iter()
        .flat_map(|lane| {
            let [_, left, right] = log.lanes.lines(lane);
            [left, right].into_iter().zip(lane.styles).map(|(l, style)| Edge {
                points: l.iter().map(|p| [-f64::from(p.y), -f64::from(p.x)]).collect(),
                painted: crate::log::Lane::paint(style).is_some(),
            })
        })
        .collect()
}
