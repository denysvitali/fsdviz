//! Parking scans, Autopark bays and the 360° contour. Geometry comes from
//! `analysis::parking`; strips are instances of one unit quad, voxels of
//! one unit cube, all unlit in their layer colours. Recordings keep JPEGs
//! in the file.
//!
//! With **Road markings** the surface scans feed the paint memory
//! (`analysis::parking::tracer`) on a worker when available. The road
//! draws its markings. The diagnostic views show
//! the latest scan as recorded.
use super::traffic_mesh::affine;
use crate::analysis::parking::{bay_outline, contour, CONTOUR_HEIGHTS};
use crate::log::model::Bay;
use glam::{Mat4, Vec3};

#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod decoder;
#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod gpu;
#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
pub(super) mod paving;

/// Contour bands (outer edge low, inner edge high) as unit-quad transforms.
pub fn contour_strips(ring: &[i16]) -> Vec<Mat4> {
    let (lo, hi) = (CONTOUR_HEIGHTS[0] as f32, CONTOUR_HEIGHTS[1] as f32);
    contour(ring)
        .iter()
        .map(|[a, a_in, b, _]| {
            let p = |q: [f64; 2], y: f32| Vec3::new(q[0] as f32, y, q[1] as f32);
            let origin = p(*a, lo);
            affine(origin, p(*b, lo) - origin, p(*a_in, hi) - origin)
        })
        .collect()
}

/// Bay outlines: four 9 cm bands each, 10.4 cm up.
pub fn bay_strips(bays: &[Bay]) -> Vec<Mat4> {
    let mut out = vec![];
    for bay in bays {
        for [a, a_in, b, _] in bay_outline(bay) {
            let p = |q: [f64; 2]| Vec3::new(q[0] as f32, 0.104, q[1] as f32);
            out.push(affine(p(a), p(b) - p(a), p(a_in) - p(a)));
        }
    }
    out
}

#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub use gpu::{Parking, ParkingPaint, Yielding};
