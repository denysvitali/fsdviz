//! What a program hands over that draws more than the map: the replay and the
//! car's pane put their traffic into the same picture, under the same light
//! (viewer/src/render/world.rs).
use crate::trim::Slab;
use glam::{Mat4, Vec3, Vec4};
use wgpu::*;

/// How a picture's depth grows.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Depth {
    /// 1 at the near plane and 0 infinitely far, as [`crate::View::clip`] has it.
    #[default]
    Reversed,
    /// 0 at the near plane and 1 at the far one.
    Usual,
}

impl Depth {
    pub(crate) fn nearer(self) -> CompareFunction {
        match self {
            Self::Reversed => CompareFunction::GreaterEqual,
            Self::Usual => CompareFunction::LessEqual,
        }
    }

    /// Of the sky.
    pub(crate) fn far(self) -> f32 {
        match self {
            Self::Reversed => 0.,
            Self::Usual => 1.,
        }
    }
}

/// The host's scene for one picture. Its metres are x right, y up and z back,
/// with its car at the origin.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Host {
    /// From places relative to the eye to the host's clip space.
    pub clip: Mat4,
    /// The same to its scene.
    pub scene: Mat4,
    /// From its scene to its map of shadows (x, y and depth from 0 to 1), and
    /// how wide a texel of that is. None throws nothing.
    pub cast: Option<(Mat4, f32)>,
    /// The ground hides nothing up to this far above it, metres: what the host
    /// lays on it knows the height only roughly.
    pub below: f32,
    /// The front and rear of its car, the power of its headlamps and whether it brakes.
    pub beam: [f32; 4],
    /// From its scene (x, z, 1) to what the car saw for itself ([`HostViews::seen`]). The last
    /// of the first says whether it counts.
    pub seen: [[f32; 4]; 2],
    /// Whatever hides this place from the eye turns to glass, within so many metres of the line.
    pub sight: Vec4,
    /// How far to open what lies above its car, 0 to 1, from which height on, and
    /// how far around, metres of its scene.
    pub cut: [f32; 3],
    /// Where its car is about to be, some 40 m on in its scene, and how far leaves
    /// that hide the road up to there open, 0 to 1.
    pub path: Vec4,
    /// The host draws the sky above the horizon, after the map: the land below
    /// it lies a hair in front of the farthest depth.
    pub sky: bool,
}

/// Road paint that the host's car saw and the map lacks, as the map paints.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stripe {
    /// On the ground: metres east, up and south of a [`crate::Pose`].
    pub ends: [Vec3; 2],
    pub width: f32,
}

impl Stripe {
    /// Metres a step of its slab takes, and a slab's length at most: the road
    /// may bend and climb.
    pub(crate) const STEP: f32 = 0.005;
    const PIECE: f32 = 1.;

    /// Flat boxes. None farther than their steps reach, 160 m.
    pub(crate) fn slabs(&self) -> impl Iterator<Item = Slab> + '_ {
        let [a, b] = self.ends;
        let along = b - a;
        let count = (along.length() / Self::PIECE).ceil().max(1.);
        let yaw = (along.z.atan2(along.x) / std::f32::consts::TAU * 65536.).round() as i32 as i16;
        (0..count as usize).filter_map(move |i| {
            let at = (a + along * ((i as f32 + 0.5) / count)) / Self::STEP;
            (at.abs().max_element() < 32_000.).then(|| Slab {
                at: at.to_array().map(|v| v.floor() as i16), yaw, slope: 0,
                size: [along.length() / count, 0.01, self.width].map(|m| (m * 1000.).round() as u16), rgb: [205, 205, 198, 0],
            })
        })
    }
}

/// Pictures of the host's. Those it doesn't have may be a texel each.
#[derive(Clone, Copy)]
pub struct HostViews<'a> {
    /// Depth from the sun.
    pub cast: &'a TextureView,
    /// Red where the car saw other paint than the map has or none, green where
    /// nothing of the map may stand.
    pub seen: &'a TextureView,
}

/// As in common.wgsl.
#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
pub(crate) struct Uniform {
    scene: Mat4,
    throws: Mat4,
    beam: [f32; 4],
    seen: [[f32; 4]; 2],
    sight: [f32; 4],
    cut: [f32; 4],
    path: [f32; 4],
    /// A texel of its shadows, metres the ground lies lower, whether there is a host
    /// and draws its sky, depth of the sky.
    misc: [f32; 4],
}

impl Uniform {
    pub fn new(host: Option<&Host>, depth: Depth) -> Self {
        let zero = [0.; 4];
        let Some(h) = host else {
            return Self { scene: Mat4::ZERO, throws: Mat4::ZERO, beam: zero, seen: [zero; 2], sight: zero, cut: zero, path: zero, misc: [0., 0., 0., depth.far()] };
        };
        Self {
            scene: h.scene, throws: h.cast.map_or(Mat4::ZERO, |c| c.0 * h.scene), beam: h.beam, seen: h.seen, sight: h.sight.to_array(), cut: [h.cut[0], h.cut[1], h.cut[2], 0.], path: h.path.to_array(),
            misc: [h.cast.map_or(0., |c| c.1), h.below, if h.sky { 2. } else { 1. }, (depth.far() - 1e-6).max(0.)],
        }
    }

    /// For a pass that draws from elsewhere: `to` takes places relative to
    /// there to those relative to the eye.
    pub fn seen_from(&mut self, to: &Mat4) {
        self.scene *= *to;
    }
}
