//! The renderer's own models of trees and street furniture, built in code.
//!
//! A model stands on the origin and faces -z, north at yaw 0. A copy's height
//! is its whole height. Its width is a crown's diameter, a lamp's reach, or
//! the length of a bench, shelter or rack. 0 takes the model's usual size.
use crate::texture::Random;
use glam::Vec3;
use map_format::proto::Model;
use std::f32::consts::{PI, TAU};

mod street;

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub struct Vertex {
    pub metres: [f32; 3],
    /// Added to `metres`: shares of the width, height and width. The last is
    /// a card's size as a share of the width, or a suspended lamp's
    /// lens offset below its mount (negative metres).
    pub share: [i16; 4],
    /// The last turns a card.
    pub normal: [i8; 4],
    pub rgb: [u8; 4],
    /// Part, two coordinates on it, and how open to the sky it is.
    pub style: [u8; 4],
}

// Parts, as in model.wgsl.
const SOLID: u8 = 0;
/// The coordinates count [`AROUND`] and [`METRE`].
const BARK: u8 = 1;
const METAL: u8 = 3;
const LENS: u8 = 4;
const SIGN: u8 = 5;
const WOOD: u8 = 6;
// From here on with holes, drawn by the second pipeline.
/// The first of eight cells of the leaves' picture.
const LEAVES: u8 = 8;
const GLASS: u8 = 16;

/// Steps of a byte per picture of bark around a limb, and per metre along.
const AROUND: f32 = 60.;
const METRE: f32 = 10.;

/// Every model but `Unspecified`, by its number.
pub const MODELS: [Model; 33] = [
    Model::TreeBroadleaf, Model::TreeConifer, Model::Shrub, Model::Lamp, Model::TrafficLight, Model::SignCrossing,
    Model::Bollard, Model::Bench, Model::BusShelter, Model::BicycleRack, Model::TreePalm,
    Model::Railing, Model::TreeGrate, Model::TreePit, Model::CafeSet, Model::CafeTable, Model::Chain, Model::WasteBasket, Model::Bicycle,
    Model::Fountain, Model::DrinkingFountain, Model::Kiosk, Model::PostBox, Model::StreetCabinet, Model::Drain, Model::Manhole,
    Model::LampSuspended, Model::LampWall, Model::Lantern, Model::Mast, Model::BusStop, Model::AdvertisingColumn, Model::ParkingMeter,
];
/// Follows them: a conifer whose copy says that its crown is an umbrella.
pub const UMBRELLA: usize = MODELS.len();
/// How many forms each comes in, so that neighbours differ.
const FORMS: [usize; UMBRELLA + 1] = {
    let mut out = [1; UMBRELLA + 1];
    out[Model::TreeBroadleaf as usize - 1] = 6;
    out[Model::TreeConifer as usize - 1] = 3;
    out[Model::Shrub as usize - 1] = 2;
    out[Model::TreePalm as usize - 1] = 2;
    out[UMBRELLA] = 2;
    out
};
pub const COUNT: usize = {
    let (mut i, mut sum) = (0, 0);
    while i < FORMS.len() {
        sum += FORMS[i];
        i += 1;
    }
    sum
};
pub fn grows(model: Model) -> bool {
    matches!(model, Model::TreeBroadleaf | Model::TreeConifer | Model::TreePalm | Model::Shrub)
}

pub const LODS: usize = 4;
/// A model gives way to the next coarser one below this many pixels of its
/// height, and disappears below the last.
pub const PIXELS: [f32; LODS] = [130., 44., 15., 1.3];

/// Which form a copy takes, by its size in metres and a random number.
pub fn form(model: usize, width: f32, seed: u32) -> usize {
    let first: usize = FORMS[..model].iter().sum();
    first + match MODELS.get(model) {
        // Leaves don't grow with the tree: a large one has more.
        Some(Model::TreeBroadleaf) => usize::from(width > 9.) * 3 + seed as usize % 3,
        _ => seed as usize % FORMS[model],
    }
}

/// Height and width in metres where the map gives none.
pub fn usual(model: Model) -> [f32; 2] {
    match model {
        Model::TreeBroadleaf => [9., 6.5],
        Model::TreeConifer => [14., 5.5],
        Model::Shrub => [1.4, 1.7],
        Model::Lamp => [7.5, 1.4],
        Model::TrafficLight => [3.4, 0.3],
        Model::SignCrossing => [2.7, 0.6],
        Model::Bollard => [0.95, 0.14],
        Model::Bench => [0.82, 1.8],
        Model::BusShelter => [2.5, 4.],
        Model::BicycleRack => [0.85, 3.],
        Model::TreePalm => [7., 3.8],
        Model::Railing => [1.05, 2.1],
        Model::TreeGrate | Model::TreePit => [0.025, 1.6],
        Model::CafeSet => [2.85, 3.],
        Model::CafeTable => [0.88, 1.7],
        Model::Chain => [0.84, 2.],
        Model::WasteBasket => [1., 0.48],
        Model::Bicycle => [1., 1.7],
        Model::Fountain => [1.8, 4.],
        Model::DrinkingFountain => [1.25, 0.8],
        Model::Kiosk => [2.6, 3.2],
        Model::PostBox => [1.35, 0.54],
        Model::StreetCabinet => [1.2, 1.1],
        Model::Drain => [0.012, 0.5],
        Model::Manhole => [0.01, 0.76],
        Model::LampSuspended => [8., 0.7],
        Model::LampWall => [5., 1.1],
        Model::Lantern => [4.2, 0.48],
        Model::Mast => [8., 0.3],
        Model::BusStop => [2.9, 0.6],
        Model::AdvertisingColumn => [3.6, 1.35],
        Model::ParkingMeter => [1.6, 0.34],
        Model::Unspecified => [1., 1.],
    }
}

/// Indices of a mesh, first those of solid parts, then those with holes.
#[derive(Clone, Copy, Debug, Default)]
pub struct Part {
    pub first: u32,
    pub solid: u32,
    pub holed: u32,
}

pub struct Library {
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u32>,
    /// By [`form`].
    pub parts: Vec<[Part; LODS]>,
}

impl Library {
    pub fn new() -> Self {
        let mut out = Self { vertices: vec![], indices: vec![], parts: vec![] };
        for (index, form) in FORMS.into_iter().enumerate().flat_map(|(m, n)| (0..n).map(move |i| (m, i))) {
            let model = MODELS.get(index).copied().unwrap_or(Model::TreeConifer);
            out.parts.push(std::array::from_fn(|lod| {
                let mut m = Mesh::default();
                if index == UMBRELLA { m.umbrella(form, lod); } else { m.build(model, form, lod); }
                // Trees in one draw rather than two.
                if grows(model) { m.holed = std::mem::take(&mut m.solid).into_iter().chain(std::mem::take(&mut m.holed)).collect(); }
                let part = Part { first: out.indices.len() as u32, solid: m.solid.len() as u32, holed: m.holed.len() as u32 };
                // Not a base vertex per draw: WebGL2 has none with instances.
                let base = out.vertices.len() as u32;
                out.indices.extend(m.solid.iter().chain(&m.holed).map(|i| base + i));
                out.vertices.append(&mut m.vertices);
                part
            }));
        }
        out
    }
}

/// Metres plus shares of the copy's size.
#[derive(Clone, Copy, Default)]
struct At(Vec3, Vec3);

fn m(x: f32, y: f32, z: f32) -> At {
    At(Vec3::new(x, y, z), Vec3::ZERO)
}

fn s(x: f32, y: f32, z: f32) -> At {
    At(Vec3::ZERO, Vec3::new(x, y, z))
}

impl std::ops::Add for At {
    type Output = At;
    fn add(self, o: At) -> At {
        At(self.0 + o.0, self.1 + o.1)
    }
}

#[derive(Default)]
struct Mesh {
    vertices: Vec<Vertex>,
    solid: Vec<u32>,
    holed: Vec<u32>,
}

impl Mesh {
    fn vertex(&mut self, at: At, n: Vec3, rgb: u32, part: u8, uv: [f32; 2], open: f32) -> u32 {
        let byte = |v: f32| (v.clamp(0., 1.) * 255.).round() as u8;
        let n = n.normalize_or(Vec3::Y).to_array().map(|v| (v * 127.).round() as i8);
        self.vertices.push(Vertex {
            metres: at.0.to_array(),
            share: [at.1.x, at.1.y, at.1.z, 0.].map(|v| (v * 32767.).round() as i16),
            normal: [n[0], n[1], n[2], 0],
            rgb: [(rgb >> 16) as u8, (rgb >> 8) as u8, rgb as u8, 255],
            style: [part, byte(uv[0]), byte(uv[1]), byte(open)],
        });
        self.vertices.len() as u32 - 1
    }

    fn quad(&mut self, c: [At; 4], n: Vec3, rgb: u32, part: u8) {
        let uv = [[0., 0.], [1., 0.], [1., 1.], [0., 1.]];
        let [a, b, c, d] = std::array::from_fn(|i| self.vertex(c[i], n, rgb, part, uv[i], 1.));
        if part >= LEAVES { &mut self.holed } else { &mut self.solid }.extend([a, b, c, a, c, d]);
    }

    fn cuboid(&mut self, centre: At, half: At, rgb: u32, part: u8) {
        for axis in 0..3 {
            for side in [-1., 1.] {
                let mut n = Vec3::ZERO;
                n[axis] = side;
                let (mut u, mut v) = (Vec3::ZERO, Vec3::ZERO);
                u[(axis + 1) % 3] = side;
                v[(axis + 2) % 3] = 1.;
                let corner = |p: Vec3| centre + At(half.0 * p, half.1 * p);
                self.quad([corner(n - u - v), corner(n + u - v), corner(n + u + v), corner(n - u + v)], n, rgb, part);
            }
        }
    }

    /// A round bar, open at its ends unless it is a lid short.
    fn bar(&mut self, a: At, b: At, radii: [f32; 2], sides: usize, rgb: u32, part: u8) {
        // The direction for a copy of about the usual proportions.
        let size = Vec3::new(3., 6., 3.);
        let along = (b.0 + b.1 * size - a.0 - a.1 * size).normalize_or(Vec3::Y);
        let across = if along.y.abs() > 0.9 { Vec3::X } else { Vec3::Y }.cross(along).normalize();
        let other = along.cross(across);
        let ring: Vec<[u32; 2]> = (0..=sides).map(|i| {
            let (sin, cos) = (i as f32 / sides as f32 * TAU).sin_cos();
            let n = across * cos + other * sin;
            [(a, radii[0], 0.), (b, radii[1], 1.)].map(|(p, r, v)| self.vertex(p + At(n * r, Vec3::ZERO), n, rgb, part, [i as f32 / sides as f32, v], 1.))
        }).collect();
        for w in ring.windows(2) {
            self.solid.extend([w[0][0], w[1][0], w[1][1], w[0][0], w[1][1], w[0][1]]);
        }
        if radii[1] > 0. && sides > 3 {
            let hub = self.vertex(b, along, rgb, part, [0.5; 2], 1.);
            let first = hub + 1;
            for i in 0..sides {
                let (sin, cos) = (i as f32 / sides as f32 * TAU).sin_cos();
                self.vertex(b + At((across * cos + other * sin) * radii[1], Vec3::ZERO), along, rgb, part, [0.5; 2], 1.);
            }
            for i in 0..sides as u32 { self.solid.extend([hub, first + i, first + (i + 1) % sides as u32]); }
        }
    }

    /// A disc facing -z.
    fn disc(&mut self, centre: At, r: f32, rgb: u32, part: u8) {
        let hub = self.vertex(centre, Vec3::NEG_Z, rgb, part, [0.5; 2], 1.);
        for i in 0..12 {
            let (sin, cos) = (i as f32 / 12. * TAU).sin_cos();
            self.vertex(centre + m(-cos * r, sin * r, 0.), Vec3::NEG_Z, rgb, part, [cos * 0.5 + 0.5, sin * 0.5 + 0.5], 1.);
        }
        for i in 0..12 { self.solid.extend([hub, hub + 1 + i, hub + 1 + (i + 1) % 12]); }
    }

    /// A spray of leaves that turns to the eye. `size` is a share of the width,
    /// `cell` one of the leaves' picture.
    fn spray(&mut self, c: &Spray, cell: u8, rgb: u32) {
        let ids = [[0., 0.], [1., 0.], [1., 1.], [0., 1.]].map(|uv| {
            let i = self.vertex(At(Vec3::ZERO, c.at), c.out, rgb, LEAVES + cell, uv, c.open);
            let v = &mut self.vertices[i as usize];
            v.share[3] = (c.size.min(0.99) * 32767.) as i16;
            v.normal[3] = (c.roll * 254. - 127.) as i8;
            i
        });
        self.holed.extend([0, 1, 2, 0, 2, 3].map(|i| ids[i]));
    }

    /// A tapered tube of bark through points in shares, with radii in shares
    /// of the width. A twig can taper to a single point.
    fn limb(&mut self, points: &[Vec3], radii: &[f32], sides: usize, rgb: u32) {
        let turns = (radii[0] * 6. * 7.).round().clamp(1., 4.);
        let mut run = 0.;
        let mut last: Option<u32> = None;
        for (i, p) in points.iter().enumerate() {
            let along = ((points[(i + 1).min(points.len() - 1)] - points[i.max(1) - 1]) * SIZE).normalize_or(Vec3::Y);
            let across = if along.y.abs() > 0.95 { Vec3::X } else { Vec3::Y }.cross(along).normalize();
            let other = along.cross(across);
            if i > 0 { run += ((*p - points[i - 1]) * SIZE).length(); }
            let first = self.vertices.len() as u32;
            if radii[i] == 0. {
                let base = last.expect("a twig starts with a ring");
                self.vertex(At(Vec3::ZERO, *p), along, rgb, BARK, [0., run * METRE / 255.], 1.);
                for k in 0..sides as u32 { self.solid.extend([base + k, base + k + 1, first]); }
                return;
            }
            for k in 0..=sides {
                let share = k as f32 / sides as f32;
                let (sin, cos) = (share * TAU).sin_cos();
                let n = across * cos + other * sin;
                // A tube is as thick upwards as sideways, whatever the height.
                let r = n * radii[i] * Vec3::new(1., SIZE.x / SIZE.y, 1.);
                self.vertex(At(Vec3::ZERO, *p + r), n, rgb, BARK, [share * turns * AROUND / 255., run * METRE / 255.], 1.);
            }
            if let Some(l) = last {
                for k in 0..sides as u32 { self.solid.extend([l + k, l + k + 1, first + k + 1, l + k, first + k + 1, first + k]); }
            }
            last = Some(first);
        }
    }

    /// A branch that leaves in its own direction and bends up to its leaves.
    fn branch(&mut self, [from, to]: [Vec3; 2], [thick, thin]: [f32; 2], sag: f32, sides: usize, rgb: u32, random: &mut Random) -> [Vec3; 4] {
        let long = ((to - from) * SIZE).length();
        let mut at = |f: f32| from.lerp(to, f) + Vec3::new(random.range(-0.07, 0.07), sag, random.range(-0.07, 0.07)) * long / SIZE;
        let path = [from, at(0.33), at(0.67), to];
        self.limb(&path, &[0., 0.4, 0.75, 1.].map(|f| thick + (thin - thick) * f), sides, rgb);
        path
    }

    fn build(&mut self, model: Model, form: usize, lod: usize) {
        let mut random = Random(model as u64 * 31 + form as u64 * 7);
        let fine = lod == 0;
        if self.street(model, lod) { return; }
        match model {
            Model::TreeBroadleaf => self.broadleaf(form, lod, &mut random),
            Model::TreeConifer if form == 1 => self.pine(lod, &mut random),
            Model::TreeConifer => self.conifer(form, lod, &mut random),
            Model::TreePalm => self.palm(form, lod, &mut random),
            Model::Shrub => {
                let crown = Crown { low: -0.1, wide: 0.42, lumps: 0.12, size: 0.42 };
                for c in crown.sprays([34, 16, 8, 3][lod], 34, &mut random) { self.spray(&c, (random.next() * 4.) as u8, shaded(LEAF, &mut random)); }
            }
            Model::Lamp => {
                let sides = [10, 6, 3, 3][lod];
                self.bar(m(0., 0., 0.), s(0., 1., 0.), [0.085, 0.05], sides, STEEL, METAL);
                if fine { self.bar(m(0., 0., 0.), m(0., 0.9, 0.), [0.115, 0.115], sides, STEEL, METAL); }
                self.bar(At(Vec3::new(0., -0.06, 0.), Vec3::Y), At(Vec3::new(0., 0.04, 0.), Vec3::new(0., 1., -0.8)), [0.035, 0.035], sides.min(6), STEEL, METAL);
                let head = At(Vec3::new(0., 0.045, -0.1), Vec3::new(0., 1., -0.8));
                self.cuboid(head, m(0.15, 0.045, 0.34), 0x4a5054, METAL);
                self.cuboid(head + m(0., -0.05, -0.05), m(0.11, 0.012, 0.24), 0xfff4d8, LENS);
            }
            Model::TrafficLight => {
                self.bar(m(0., 0., 0.), s(0., 1., 0.), [0.055, 0.055], [10, 6, 3, 3][lod], 0x5a6064, METAL);
                let head = At(Vec3::new(0., -0.52, -0.17), Vec3::Y);
                self.cuboid(head, m(0.15, 0.48, 0.11), 0x1d2124, SOLID);
                if lod < 2 {
                    // A plain white rim makes the head readable from afar.
                    self.cuboid(head + m(0., 0., 0.06), m(0.21, 0.54, 0.008), 0x24282b, SOLID);
                }
                if lod < 3 {
                    for (i, rgb) in [0xe03a2c, 0xe8a020, 0x24b070].into_iter().enumerate() {
                        let at = head + m(0., 0.3 - 0.3 * i as f32, -0.115);
                        self.disc(at, 0.105, rgb, LENS);
                        if fine { self.cuboid(at + m(0., 0.115, -0.07), m(0.105, 0.008, 0.07), 0x15181a, SOLID); }
                    }
                }
            }
            Model::SignCrossing => {
                self.bar(m(0., 0., 0.), s(0., 1., 0.), [0.032, 0.032], [8, 5, 3, 3][lod], STEEL, METAL);
                let at = |x: f32, y: f32, z: f32| At(Vec3::new(x * 0.31, y * 0.31 - 0.32, z), Vec3::Y);
                self.quad([at(1., -1., -0.045), at(-1., -1., -0.045), at(-1., 1., -0.045), at(1., 1., -0.045)], Vec3::NEG_Z, 0x1b57a8, SIGN);
                self.quad([at(-1., -1., -0.04), at(1., -1., -0.04), at(1., 1., -0.04), at(-1., 1., -0.04)], Vec3::Z, 0x8d9396, METAL);
            }
            Model::Bollard => {
                let sides = [12, 7, 4, 3][lod];
                self.bar(m(0., 0., 0.), s(0., 1., 0.), [0.06, 0.055], sides, 0x41484c, METAL);
                if lod < 2 { self.bar(s(0., 0.76, 0.), s(0., 0.88, 0.), [0.0605, 0.06], sides, 0xe4e6e2, SOLID); }
            }
            Model::Bench => {
                let slats: &[(f32, f32, f32, f32)] = if lod < 2 {
                    &[(0.45, -0.19, 0.055, 0.02), (0.45, -0.05, 0.055, 0.02), (0.45, 0.09, 0.055, 0.02), (0.62, 0.2, 0.014, 0.055), (0.78, 0.235, 0.014, 0.055)]
                } else {
                    &[(0.45, -0.05, 0.2, 0.025), (0.7, 0.21, 0.02, 0.13)]
                };
                for &(y, z, deep, thick) in slats { self.cuboid(m(0., y, z), At(Vec3::new(0., thick, deep), Vec3::X * 0.5), 0x9a6b40, WOOD); }
                for x in [-0.36, 0.36] {
                    if lod < 2 {
                        for (y, z, h, d) in [(0.21, -0.15, 0.21, 0.02), (0.42, 0.2, 0.42, 0.02), (0.41, 0., 0.02, 0.2)] {
                            self.cuboid(At(Vec3::new(0., y, z), Vec3::X * x), m(0.025, h, d), 0x33393c, METAL);
                        }
                    } else {
                        // Keep the two feet in silhouette even at a distance.
                        self.cuboid(At(Vec3::new(0., 0.20, -0.03), Vec3::X * x), m(0.043, 0.24, 0.17), 0x383d3f, METAL);
                    }
                }
            }
            Model::BusShelter => {
                let x = |v: f32| Vec3::X * v;
                // Open to where it faces.
                self.cuboid(At(Vec3::new(0., -0.06, 0.), Vec3::Y), At(Vec3::new(0.08, 0.06, 0.85), x(0.5)), 0x4d5458, METAL);
                for side in [-0.5, 0., 0.5] {
                    let lean = Vec3::new(0., 0., 0.68);
                    self.bar(At(lean, x(side)), At(lean - Vec3::Y * 0.1, x(side) + Vec3::Y), [0.04, 0.04], [6, 4, 3, 3][lod], 0x4d5458, METAL);
                }
                let y = |v: f32| Vec3::Y * v;
                self.quad([At(Vec3::new(0., 0.15, 0.68), x(-0.5)), At(Vec3::new(0., 0.15, 0.68), x(0.5)), At(Vec3::new(0., -0.2, 0.68), x(0.5) + y(1.)), At(Vec3::new(0., -0.2, 0.68), x(-0.5) + y(1.))], Vec3::Z, 0xa8c4cc, GLASS);
                for side in [-0.5, 0.5] {
                    self.quad([At(Vec3::new(0., 0.15, -0.45), x(side)), At(Vec3::new(0., 0.15, 0.66), x(side)), At(Vec3::new(0., -0.2, 0.66), x(side) + y(1.)), At(Vec3::new(0., -0.2, -0.45), x(side) + y(1.))], Vec3::X * side, 0xa8c4cc, GLASS);
                }
                if lod < 2 { self.cuboid(m(0., 0.46, 0.42), At(Vec3::new(0., 0.025, 0.17), x(0.34)), 0x9a6b40, WOOD); }
            }
            Model::BicycleRack => {
                let hoops = [5, 5, 3, 2][lod];
                for i in 0..hoops {
                    let x = Vec3::X * (i as f32 / (hoops - 1) as f32 - 0.5) * 0.94;
                    let steps = [8, 4, 3, 2][lod];
                    let point = |k: usize| {
                        let a = k as f32 / steps as f32 * PI;
                        At(Vec3::new(0., a.sin().powf(0.6) * 0.25 - 0.25, -a.cos() * 0.36), x + Vec3::Y * if k == 0 || k == steps { 0. } else { 1. })
                    };
                    for k in 0..steps {
                        let (mut a, mut b) = (point(k), point(k + 1));
                        if k == 0 { a.0.y = 0.; }
                        if k + 1 == steps { b.0.y = 0.; }
                        self.bar(a, b, [0.024, 0.024], [6, 4, 3, 3][lod], 0x9aa2a6, METAL);
                    }
                }
            }
            _ => {}
        }
    }

    fn broadleaf(&mut self, form: usize, lod: usize, random: &mut Random) {
        let large = form >= 3;
        let crown = [
            Crown { low: 0.32, wide: 0.40, lumps: 0.14, size: 0.27 }, Crown { low: 0.23, wide: 0.36, lumps: 0.11, size: 0.28 },
            Crown { low: 0.40, wide: 0.42, lumps: 0.16, size: 0.26 }, Crown { low: 0.32, wide: 0.41, lumps: 0.16, size: 0.18 },
            Crown { low: 0.22, wide: 0.35, lumps: 0.11, size: 0.20 }, Crown { low: 0.42, wide: 0.42, lumps: 0.17, size: 0.17 },
        ][form];
        let count = if large { 170 } else { 72 };
        let mut sprays = crown.sprays([count, count * 4 / 9, count / 5, if large { 10 } else { 7 }][lod], count, random);
        // A narrower leader with low spreading branches, or the opposite,
        // a high fork carrying an uneven fan. Keep the profile at every LOD.
        for (i, c) in sprays.iter_mut().enumerate() {
            let side = [0.05, -0.28, 0.25][form % 3] * c.out.y + 1.;
            c.at.x *= side;
            c.at.z *= side;
            c.at.y += 0.09 * c.at.x - 0.05 * c.at.z;
            self.spray(c, (i % 4) as u8, shaded(LEAVES_OF[form], random));
        }
        let outer = [if large { 110 } else { 90 }, 26, 0, 0][lod];
        for (i, c) in Crown::fringe(&sprays, outer, random).iter().enumerate() { self.spray(c, (i % 4) as u8, shaded(LEAVES_OF[form], random)); }
        let sides = [9, 6, 4, 3][lod];
        let bark = BARKS[form % 3];
        let girth = if large { 0.029 } else { 0.037 };
        let fork = Vec3::new(random.range(-0.03, 0.03), crown.low * 0.86, random.range(-0.03, 0.03));
        let bend = Vec3::new(random.range(-0.02, 0.02), 0., random.range(-0.02, 0.02));
        let spine = [Vec3::Y * -0.03, Vec3::Y * 0.012, fork * 0.25 + bend, fork * 0.6 + bend, fork, fork + Vec3::Y * girth * 0.5];
        let taper = [1.5, 1.15, 0.97, 0.9, 0.86, 0.5].map(|k| k * girth);
        if lod > 1 { return self.limb(&[spine[0], spine[2], spine[4], fork + Vec3::Y * 0.2], &[taper[0], taper[2], taper[4], 0.01], sides, bark); }
        self.limb(&spine, &taper, sides, bark);
        // A few heavy limbs carry the crown, each with branches of its own.
        let main = [if large { 7 } else { 5 }, 4][lod];
        let paths: Vec<[Vec3; 4]> = sprays[..main].iter().map(|c| {
            let to = Vec3::new(c.at.x * 0.7, fork.y + (c.at.y - fork.y) * 0.85, c.at.z * 0.7);
            self.branch([fork - Vec3::Y * girth * 0.5, to], [girth * 0.66, girth * 0.17], -0.05, sides * 2 / 3, bark, random)
        }).collect();
        let mut joints: Vec<_> = paths.iter().flat_map(|p| p[1..].iter().copied()).collect();
        if lod == 0 {
            for c in &sprays[main..main * 4] {
                let to = Vec3::new(c.at.x * 0.86, fork.y + (c.at.y - fork.y) * 0.95, c.at.z * 0.86);
                let from = paths.iter().flat_map(|p| [p[1], p[2]]).min_by(|a, b| a.distance(to).total_cmp(&b.distance(to))).unwrap();
                let branch = self.branch([from, to], [girth * 0.24, 0.003], 0.03, 3, bark, random);
                joints.extend_from_slice(&branch[1..]);
            }
        }
        // Each isolated spray needs a stem even when seen edge-on against
        // the sky. Fork a three-triangle twig from the nearest joint.
        for c in &sprays {
            let distance = |p: Vec3| ((p - c.at) * SIZE).length_squared();
            let from = *joints.iter().min_by(|&&a, &&b| distance(a).total_cmp(&distance(b))).unwrap();
            if distance(from) < (0.27 * c.size * SIZE.x).powi(2) { continue; }
            self.limb(&[from, c.at], &[girth * 0.14, 0.], 3, bark);
            joints.push(from.lerp(c.at, 0.62));
        }
    }

    /// A stem to the top with whorls of level boughs.
    fn conifer(&mut self, form: usize, lod: usize, random: &mut Random) {
        let low = [0.09, 0., 0.16][form];
        let count = [150, 62, 26, 9][lod];
        let sides = [8, 5, 4, 3][lod];
        self.limb(&[Vec3::Y * -0.02, Vec3::Y * 0.02, Vec3::Y * 0.5, Vec3::Y * 0.95], &[0.045, 0.036, 0.022, 0.003], sides, 0x6c6159);
        let grown = (150. / count as f32).powf(0.42);
        for i in 0..count {
            // More of them low, where the tree is wide.
            let up = 1. - (1. - halton(i + 1, 2)).sqrt();
            let whorl = (up * 11.).floor();
            let up = if lod < 2 { (whorl + 0.5 + (up * 11. - whorl - 0.5) * 0.55) / 11. } else { up };
            let reach = 0.5 * (1. - up).powf(0.8) + 0.02;
            let (sin, cos) = (i as f32 * 2.399_963).sin_cos();
            let away = random.range(0.42, 0.86).max(if i % 3 == 0 { 0.8 } else { 0. });
            let y = low + (1. - low) * up * 0.97 - 0.03 * away * (1. - up);
            let at = Vec3::new(cos * reach * away, y, sin * reach * away);
            let open = (0.55 + 0.45 * away) * (0.82 + 0.18 * up);
            let size = 0.26 * grown * (1.08 - 0.72 * up);
            self.spray(&Spray { at, out: Vec3::new(cos, 0.35, sin), size, roll: 0.5 + random.range(-0.05, 0.05), open }, 6, shaded(NEEDLES, random));
            if lod == 0 && i < 26 && reach > 0.12 {
                let from = Vec3::Y * (y + 0.01);
                self.branch([from, at * Vec3::new(1.1, 1., 1.1)], [0.009, 0.002], -0.01, 4, 0x6c6159, random);
            }
        }
    }

    /// An open crown on a tall bare stem.
    fn pine(&mut self, lod: usize, random: &mut Random) {
        let crown = Crown { low: 0.52, wide: 0.41, lumps: 0.16, size: 0.22 };
        let sprays = crown.sprays([120, 52, 22, 8][lod], 120, random);
        for (i, c) in sprays.iter().enumerate() { self.spray(c, 4 + (i % 2) as u8, shaded(NEEDLES, random)); }
        let sides = [9, 6, 4, 3][lod];
        let bend = Vec3::new(random.range(-0.03, 0.03), 0., random.range(-0.03, 0.03));
        let spine = [Vec3::Y * -0.02, Vec3::Y * 0.02, Vec3::Y * 0.3 + bend, Vec3::Y * 0.62 + bend * 0.4, Vec3::Y * 0.9];
        self.limb(&spine, &[0.052, 0.042, 0.036, 0.026, 0.006], sides, 0x866752);
        if lod > 1 { return; }
        for c in &sprays[..[18, 8][lod]] {
            let away = Vec3::new(c.at.x, 0., c.at.z).length();
            let share = ((c.at.y - away * 0.36 - 0.3) / 0.6).clamp(0.3, 0.95);
            let from = if share < 0.53 { spine[2].lerp(spine[3], share / 0.53) } else { spine[3].lerp(spine[4], (share - 0.53) / 0.47) };
            self.branch([from, c.at * Vec3::new(0.8, 0.985, 0.8)], [0.014, 0.003], 0.04, sides / 2 + 1, 0x866752, random);
        }
    }

    /// A flat cushion of needles on limbs that fan out from a bare trunk.
    fn umbrella(&mut self, form: usize, lod: usize) {
        let random = &mut Random(977 + form as u64);
        let crown = [Crown { low: 0.63, wide: 0.44, lumps: 0.12, size: 0.115 }, Crown { low: 0.59, wide: 0.43, lumps: 0.17, size: 0.125 }][form];
        let sprays = crown.sprays([300, 110, 40, 12][lod], 300, random);
        for (i, c) in sprays.iter().enumerate() { self.spray(c, 4 + (i % 2) as u8, shaded(PINE, random)); }
        let sides = [9, 6, 4, 3][lod];
        let bark = 0x775c4b;
        let bend = Vec3::new(random.range(-0.05, 0.05), 0., random.range(-0.05, 0.05));
        let fork = Vec3::Y * (crown.low * 0.78) + bend;
        self.limb(&[Vec3::Y * -0.02, Vec3::Y * 0.02, Vec3::Y * 0.28 + bend * 0.8, fork, fork + Vec3::Y * 0.14], &[0.05, 0.041, 0.035, 0.031, 0.008], sides, bark);
        if lod > 1 { return; }
        for c in &sprays[..[16, 7][lod]] {
            let to = Vec3::new(c.at.x * 0.8, c.at.y.min(0.86) * 0.97, c.at.z * 0.8);
            self.branch([fork - Vec3::Y * random.range(0., 0.06), to], [0.017, 0.004], -0.035, sides / 2 + 1, bark, random);
        }
    }

    fn palm(&mut self, form: usize, lod: usize, random: &mut Random) {
        let bark = 0x675643;
        let bend = Vec3::new(0.04 * form as f32, 0., 0.02);
        let heart = Vec3::Y * 0.76 + bend;
        self.limb(&[Vec3::Y * -0.04, Vec3::Y * 0.03, Vec3::Y * 0.4 + bend * 0.7, heart - Vec3::Y * 0.08, heart, heart + Vec3::Y * 0.038],
            &[0.061, 0.049, 0.034, 0.039, 0.058, 0.021], [9, 6, 4, 3][lod], bark);
        let count = [29, 19, 12, 7][lod];
        for i in 0..count {
            // The oldest fronds hang down below the growing tip.
            let age = (i as f32 + 0.5) / count as f32;
            let (sin, cos) = (i as f32 * 2.399_963 + random.range(-0.17, 0.17)).sin_cos();
            let lift = 1.37 - 2.22 * age + random.range(-0.13, 0.13);
            let radial = Vec3::new(cos, 0., sin);
            let out = radial * lift.cos() + Vec3::Y * lift.sin();
            let root = heart + Vec3::Y * (0.035 - 0.067 * age);
            let colour = if age > 0.90 { 0x867142 } else if age < 0.28 { 0x849146 } else { 0x596e38 };
            let rgb = shaded(colour, random);
            let open = 1. - 0.28 * age;
            if lod > 1 {
                let at = root + out * Vec3::new(0.26, 0.11, 0.26);
                self.spray(&Spray { at, out, size: 0.58, roll: 0.5, open }, 7, rgb);
                continue;
            }
            // Near the eye the fan has a real stem, a central fold and a
            // drooping outer edge. Use the same leaf and UVs as the card.
            let side = radial.cross(Vec3::Y);
            let ribs = if lod == 0 { 3 } else { 2 };
            let reach = random.range(0.36, 0.47);
            let span = random.range(0.28, 0.39);
            let roll = random.range(-0.72, 0.72);
            let fall = 0.04 + 0.16 * age;
            let scale = Vec3::new(1., 0.43, 1.);
            let spine = |t: f32| root + (out * ((t + 0.135) * reach) + Vec3::Y * (0.053 * t - fall * t * t)) * scale;
            if lod == 0 { self.limb(&[root, spine(0.36)], &[0.007, 0.0035], 3, 0x817331); }
            for j in 0..=ribs {
                let t = j as f32 / ribs as f32;
                let tilt = lift - 0.65 * t * age;
                let top = Vec3::Y * tilt.cos() - radial * tilt.sin();
                for k in 0..3 {
                    let f = k as f32 - 1.;
                    let fold = roll - f * 0.39;
                    let at = spine(t) + (side * fold.cos() + top * fold.sin()) * (f * span * 0.5) * scale;
                    let normal = top * fold.cos() - side * fold.sin() + radial * 0.5;
                    let id = self.vertex(At(Vec3::ZERO, at), normal, rgb, LEAVES + 7, [k as f32 * 0.5, t], open);
                    if j > 0 && k > 0 { self.holed.extend([id - 4, id - 3, id, id - 4, id, id - 1]); }
                }
            }
        }
    }
}

const LEAF: u32 = 0x566d46;
/// By form of broadleaf, then larger examples of each.
const LEAVES_OF: [u32; 6] = [0x52663c, 0x5b703a, 0x485f3a, 0x4d603c, 0x566737, 0x415a38];
const NEEDLES: u32 = 0x4b5a43;
const PINE: u32 = 0x46593c;
const STEEL: u32 = 0x7b8387;
const BARKS: [u32; 3] = [0x625b54, 0x69625a, 0x6c6159];
/// A usual tree in metres, for what must keep its shape.
const SIZE: Vec3 = Vec3::new(6.5, 9., 6.5);

/// The same colour a little lighter or darker.
fn shaded(rgb: u32, random: &mut Random) -> u32 {
    let k = random.range(0.93, 1.07);
    let warm = random.range(0.97, 1.03);
    [(16, warm), (8, 1.), (0, 1.)].into_iter().fold(0, |out, (shift, f)| out | (((rgb >> shift & 255) as f32 * k * f).min(255.) as u32) << shift)
}

/// Even numbers from 0 to 1 whose first few are already spread out.
fn halton(mut i: usize, base: usize) -> f32 {
    let (mut f, mut out) = (1., 0.);
    while i > 0 {
        f /= base as f32;
        out += f * (i % base) as f32;
        i /= base;
    }
    out
}

/// A card of leaves, in shares of the copy's size.
struct Spray {
    at: Vec3,
    /// Away from the middle of the crown.
    out: Vec3,
    size: f32,
    /// Turns, from 0 to 1.
    roll: f32,
    open: f32,
}

/// An ellipsoid of leaves with lumps, from `low` to the top.
#[derive(Clone, Copy)]
struct Crown {
    low: f32,
    /// To the middle of the outer sprays.
    wide: f32,
    lumps: f32,
    size: f32,
}

impl Crown {
    /// The first of `full` sprays, larger so that the gaps still close. Any
    /// number of them covers the crown.
    fn sprays(&self, count: usize, full: usize, random: &mut Random) -> Vec<Spray> {
        // Boughs that carry the crown beyond an egg.
        let boughs: [Vec3; 11] = std::array::from_fn(|_| Vec3::new(random.range(-1., 1.), random.range(-0.5, 1.), random.range(-1., 1.)).normalize_or(Vec3::Y));
        let size = self.size * (full as f32 / count as f32).powf(0.42);
        let middle = Vec3::new(0., (1. + self.low) / 2., 0.);
        let phase = random.range(0., TAU);
        (0..count).map(|i| {
            let y = 1. - 2. * halton(i + 1, 2);
            let (sin, cos) = (i as f32 * 2.399_963 + phase).sin_cos();
            let flat = (1. - y * y).sqrt();
            let d = Vec3::new(cos * flat, y, sin * flat);
            let bough = boughs.iter().map(|b| b.dot(d)).fold(0., f32::max);
            let lump = 1. + self.lumps * (3.2 * smooth((bough - 0.72) / 0.28) - 1.1);
            // Most hang near the surface.
            let away = if i % 4 == 3 { random.range(0.35, 0.7) } else { random.range(0.8, 1.) };
            let reach = Vec3::new(self.wide, (1. - self.low) / 2. - size * 0.27, self.wide);
            let open = (0.62 + 0.38 * smooth((away - 0.2) / 0.8)) * (0.86 + 0.14 * y);
            Spray { at: middle + d * reach * away * lump, out: d, size: size * random.range(0.9, 1.15), roll: random.next(), open }
        }).collect()
    }

    /// Small sprays about the outermost of `sprays`: a fringe with the sky in
    /// it.
    fn fringe(sprays: &[Spray], count: usize, random: &mut Random) -> Vec<Spray> {
        (0..count).map(|i| {
            let from = &sprays[i % sprays.len()];
            let side = Vec3::new(random.range(-1., 1.), random.range(-1., 1.), random.range(-1., 1.));
            let out = (from.out + side * 0.55).normalize_or(Vec3::Y);
            // Overlap the inner leaves, including on a tall, narrow tree.
            let at = from.at + out * from.size * random.range(0.28, 0.40) * Vec3::new(1., SIZE.x / SIZE.y, 1.);
            Spray { at, out, size: from.size * random.range(0.36, 0.5), roll: random.next(), open: 1. }
        }).collect()
    }
}

fn smooth(t: f32) -> f32 {
    let t = t.clamp(0., 1.);
    t * t * (3. - 2. * t)
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{Vec2, Vec3Swizzles};

    #[test]
    fn every_model_has_every_level_and_keeps_its_size() {
        let lib = Library::new();
        assert_eq!(lib.parts.len(), COUNT);
        let models = MODELS.into_iter().chain([Model::TreeConifer]).zip(FORMS).flat_map(|(m, n)| std::iter::repeat_n(m, n));
        for (model, lods) in models.zip(&lib.parts) {
            let [height, width] = usual(model);
            let counts = lods.map(|p| p.solid + p.holed);
            assert!(counts.iter().all(|c| *c > 0 && c % 3 == 0) && counts[0] >= counts[3], "{model:?} {counts:?}");
            assert!(counts[0] / 3 < 1800 && counts[2] / 3 < 160 && counts[3] / 3 <= 70, "{model:?} {counts:?}");
            for p in lods {
                let ids = &lib.indices[p.first as usize..(p.first + p.solid + p.holed) as usize];
                let points: Vec<Vec3> = ids.iter().map(|&i| {
                    let v = &lib.vertices[i as usize];
                    assert_eq!(v.share[3] < 0, model == Model::LampSuspended);
                    let share = Vec3::new(f32::from(v.share[0]), f32::from(v.share[1]), f32::from(v.share[2])) / 32767.;
                    Vec3::from(v.metres) + share * Vec3::new(width, height, width)
                }).collect();
                // Sprays of leaves reach past their middles.
                let top = ids.iter().zip(&points).map(|(&i, p)| p.y + f32::from(lib.vertices[i as usize].share[3].max(0)) / 32767. * width * 0.4).fold(0., f32::max);
                assert!((0.8..1.25).contains(&(top / height)), "{model:?} {top}");
                assert!(points.iter().all(|p| p.xz().length() < width.max(1.) * 0.8 + 0.6), "{model:?}");
            }
        }
        assert_eq!(MODELS.map(|m| m as i32), std::array::from_fn(|i| i as i32 + 1));
    }

    #[test]
    fn leaves_on_nearby_trees_touch_a_stem_or_a_larger_cluster() {
        for form in 0..LEAVES_OF.len() {
            for lod in 0..=1 {
                let mut mesh = Mesh::default();
                mesh.build(Model::TreeBroadleaf, form, lod);
                let at = |i: u32| {
                    let [x, y, z, _] = mesh.vertices[i as usize].share;
                    SIZE * Vec3::new(x.into(), y.into(), z.into()) / 32767.
                };
                let leaves: Vec<_> = mesh.holed.chunks_exact(6).map(|q| {
                    let size = f32::from(mesh.vertices[q[0] as usize].share[3]) * SIZE.x / 32767.;
                    (at(q[0]), size)
                }).collect();
                for &(p, size) in &leaves {
                    if leaves.iter().any(|&(q, other)| other > 1.5 * size && p.distance(q) < 0.44 * other) { continue; }
                    let near = |a: Vec3, b: Vec3| {
                        let d = b - a;
                        let t = ((p - a).dot(d) / d.length_squared().max(1e-8)).clamp(0., 1.);
                        p.distance(a + t * d) < size * 0.36
                    };
                    assert!(mesh.solid.chunks_exact(3).any(|t| {
                        let [a, b, c] = [t[0], t[1], t[2]].map(at);
                        near(a, b) || near(b, c) || near(c, a)
                    }), "floating leaves at {p:?}, form {form}, level {lod}");
                }
            }
        }
    }

    #[test]
    fn tunnel_lenses_grow_along_the_road_and_wire_lamps_keep_their_size() {
        for lod in 0..LODS {
            let mut mesh = Mesh::default();
            mesh.build(Model::LampSuspended, 0, lod);
            let lens = |width: f32| mesh.vertices.iter().filter(|v| v.style[0] == LENS).map(|v| {
                let offset = Vec3::from(v.metres).xz();
                let share = Vec2::new(f32::from(v.share[0]), f32::from(v.share[2])) / 32767.;
                (offset + share * width).abs() * 2.
            }).fold(Vec2::ZERO, Vec2::max);
            assert!(lens(0.7).distance(Vec2::new(0.23, 0.58)) < 0.001);
            assert!(lens(1.6).distance(Vec2::new(0.41, 1.48)) < 0.001);
        }
    }

    /// In a solid the triangles face away from the middle.
    #[test]
    fn faces_wind_outward() {
        let mut mesh = Mesh::default();
        mesh.cuboid(m(0., 0., 0.), m(1., 2., 3.), 0, SOLID);
        mesh.bar(m(0., -1., 0.), m(0., 1., 0.), [1., 1.], 8, 0, SOLID);
        mesh.limb(&[Vec3::NEG_Y * 0.5, Vec3::Y * 0.5], &[0.2, 0.1], 7, 0);
        for t in mesh.solid.chunks(3) {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| {
                let v = &mesh.vertices[i as usize];
                Vec3::from(v.metres) + Vec3::new(f32::from(v.share[0]), f32::from(v.share[1]), f32::from(v.share[2])) / 32767.
            });
            assert!((b - a).cross(c - a).dot(a + b + c) > 0., "{a} {b} {c}");
        }
    }
}
