//! The leaves on the ground, and the patches of them that rise or sink.
use crate::render::layers::{aerial::MAX_LEAVES, bridges::hollow::Hollow};
use crate::render::renderer::Renderer;
use crate::scenery::TileId;
use std::collections::HashMap;
use std::ops::Range;
use std::rc::Rc;

/// Most squares along a leaf's own mesh (`vs_raised` in aerial.wgsl), and
/// about how wide one is, metres: the grain of the field, on a hill and where
/// the land is sunk below our bridge.
const SQUARES: u32 = 128;
const SQUARE: [f32; 2] = [1.6, 3.];
/// Squares along a patch of it, drawn only where the ground isn't flat, and
/// how many patches there may be: as `mesh` in aerial.wgsl.
pub const PATCH: u32 = 8;
pub const PATCHES: usize = 2048;

pub struct GroundTile {
    pub group: wgpu::BindGroup,
    pub corners: [[f32; 2]; 4],
    /// Squares along each side of its raised mesh, 0 where it is flat.
    pub squares: u32,
    /// The same for the rest of the ground, 1 where our road is level.
    pub steps: u32,
    pub visible: bool,
    /// Its patches, in `Mesh`, and those in view, in the painter's list.
    pub patches: Range<usize>,
    pub listed: Range<u32>,
}

/// `PATCH`² squares of a leaf's mesh that rise or sink somewhere.
#[derive(Clone, Copy)]
pub struct Patch([u32; 2]);

impl Patch {
    fn all(squares: u32) -> impl Iterator<Item = Self> {
        let side = squares / PATCH;
        (0..side * side).map(move |i| Self([i % side, i / side]))
    }

    /// Its corners in the scene, from its leaf's.
    pub fn corners(self, corners: &[[f32; 2]; 4], squares: u32) -> [[f32; 2]; 4] {
        let [origin, east, _, south] = corners.map(glam::Vec2::from);
        let one = PATCH as f32 / squares as f32;
        let [x, y] = self.0.map(|v| v as f32 * one);
        [[x, y], [x + one, y], [x + one, y + one], [x, y + one]].map(|[x, y]| (origin + (east - origin) * x + (south - origin) * y).into())
    }

    /// As vs_raised unpacks it.
    pub fn packed(self, leaf: usize) -> u32 {
        (leaf as u32) << 16 | self.0[1] << 8 | self.0[0]
    }
}

/// Where the leaves need a mesh. That lies on the map, wherever the car is, so
/// each leaf is only asked once about the same land.
#[derive(Default)]
pub struct Mesh {
    /// The field shown, and the land below our bridges.
    hills: Option<u64>,
    bed: Option<Rc<Hollow>>,
    /// Squares along each side, 0 where it is flat, and which `patches`.
    leaves: HashMap<TileId, (u32, Range<usize>)>,
    pub patches: Vec<Patch>,
}

impl Mesh {
    /// Before asking about any leaf.
    pub fn follow(&mut self, r: &Renderer, hills: bool) {
        let (field, bed) = (hills.then_some(r.hillside.fields), r.lift.bed());
        let full = self.leaves.len() > 8 * MAX_LEAVES;
        if !full && self.hills == field && self.bed.as_ref().map(Rc::as_ptr) == bed.map(Rc::as_ptr) { return; }
        *self = Self { hills: field, bed: bed.cloned(), ..Self::default() };
    }

    /// `hills` leads from the scene to the field's anchor.
    pub fn of(&mut self, r: &Renderer, hills: Option<&glam::Mat4>, leaf: TileId, corners: &[[f32; 2]; 4]) -> (u32, Range<usize>) {
        if let Some(known) = self.leaves.get(&leaf) { return known.clone(); }
        let rises = |corners: &_| hills.is_some_and(|inv| r.hillside.raises(inv, corners));
        let side = glam::Vec2::from(corners[0]).distance(glam::Vec2::from(corners[1]));
        let squares = |wide: f32| ((side / wide / PATCH as f32).round() as u32 * PATCH).clamp(PATCH, SQUARES);
        let sinks = r.lift.sinks(corners);
        let squares = if rises(corners) { squares(SQUARE[0]) } else if sinks { squares(SQUARE[1]) } else { 0 };
        let first = self.patches.len();
        self.patches.extend(Patch::all(squares).filter(|p| {
            let corners = p.corners(corners, squares);
            rises(&corners) || sinks && r.lift.sinks(&corners)
        }));
        let found = (squares, first..self.patches.len());
        self.leaves.insert(leaf, found.clone());
        found
    }
}

#[test]
fn patches_cover_their_leaf_and_fit_the_shaders_list() {
    let corners = [[10., 5.], [74., 5.], [74., 69.], [10., 69.]];
    let patches: Vec<_> = Patch::all(32).collect();
    assert_eq!(patches.len(), 16);
    assert_eq!(patches[0].corners(&corners, 32), [[10., 5.], [26., 5.], [26., 21.], [10., 21.]]);
    assert_eq!(patches[15].corners(&corners, 32)[2], [74., 69.]);
    assert_eq!(patches[6].packed(3), 3 << 16 | 1 << 8 | 2);
    // A hill all over the field, at the smallest patches `squares` allows.
    let least = PATCH as f32 * SQUARE[0] * 0.75;
    assert!((crate::render::layers::hillside::SPAN / least).powi(2) < PATCHES as f32);
}

impl GroundTile {
    /// Squares as fine as the slope of our road shows from the car: a chord of
    /// them is a few centimetres off on the sharpest crest (`GROUND_BELOW`).
    pub fn steps(corners: &[[f32; 2]; 4]) -> u32 {
        let [a, b, c, _] = corners.map(glam::Vec2::from);
        let side = a.distance(b);
        let near = (a.lerp(c, 0.5).length() - 0.75 * side).max(0.);
        ((side / (5. + 0.06 * near)).ceil() as u32).clamp(1, 48)
    }

    // Only reject when all corners lie outside the same plane. Leave
    // clearance for AERIAL_Y (4 cm) and floating-point roundoff.
    pub fn in_view(corners: &[[f32; 2]; 4], [low, high]: [f32; 2], planes: &[glam::Vec4; 6]) -> bool {
        planes.iter().all(|p| corners.iter().any(|[x, z]| p.x * x + (p.y * low).max(p.y * high) + p.z * z + p.w >= -0.05))
    }
}

#[test]
fn ground_culling_retains_tiles_crossing_the_view_and_its_margin() {
    let planes = crate::render::layers::meadow::frustum(glam::Mat4::IDENTITY);
    let visible = |x, z| GroundTile::in_view(&[[x, z], [x + 4., z], [x + 4., z + 4.], [x, z + 4.]], [0.; 2], &planes);
    assert!(visible(-2., -2.));
    assert!(visible(1.04, 0.));
    assert!(!visible(1.1, 0.));
    assert!(!visible(0., -5.));
}
