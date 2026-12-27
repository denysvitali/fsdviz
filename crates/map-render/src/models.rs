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
    /// a card's half size as a share of the width.
    pub share: [i16; 4],
    /// The last turns a card.
    pub normal: [i8; 4],
    pub rgb: [u8; 4],
    /// Part, two coordinates on it, and how open to the sky it is.
    pub style: [u8; 4],
}

// Parts, as in model.wgsl.
const SOLID: u8 = 0;
const BARK: u8 = 1;
/// Leaves without gaps, for the inside of a crown and from afar.
const FOLIAGE: u8 = 2;
const METAL: u8 = 3;
const LENS: u8 = 4;
const SIGN: u8 = 5;
const WOOD: u8 = 6;
// From here on with holes, drawn by the second pipeline.
const LEAVES: u8 = 8;
const FROND: u8 = 9;
const GLASS: u8 = 10;

/// Every model but `Unspecified`, by its number.
pub const MODELS: [Model; 33] = [
    Model::TreeBroadleaf, Model::TreeConifer, Model::Shrub, Model::Lamp, Model::TrafficLight, Model::SignCrossing,
    Model::Bollard, Model::Bench, Model::BusShelter, Model::BicycleRack, Model::TreePalm,
    Model::Railing, Model::TreeGrate, Model::TreePit, Model::CafeSet, Model::CafeTable, Model::Chain, Model::WasteBasket, Model::Bicycle,
    Model::Fountain, Model::DrinkingFountain, Model::Kiosk, Model::PostBox, Model::StreetCabinet, Model::Drain, Model::Manhole,
    Model::LampSuspended, Model::LampWall, Model::Lantern, Model::Mast, Model::BusStop, Model::AdvertisingColumn, Model::ParkingMeter,
];
pub const LODS: usize = 4;
/// A model gives way to the next coarser one below this many pixels of its
/// height, and disappears below the last.
pub const PIXELS: [f32; LODS] = [110., 38., 13., 1.3];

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
    /// By model number minus one.
    pub parts: Vec<[Part; LODS]>,
}

impl Library {
    pub fn new() -> Self {
        let mut out = Self { vertices: vec![], indices: vec![], parts: vec![] };
        for model in MODELS {
            out.parts.push(std::array::from_fn(|lod| {
                let mut m = Mesh::default();
                m.build(model, lod);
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

    /// An octahedron, split `splits` times and rounded, with lumps.
    fn blob(&mut self, lobe: &Lobe, crown: &Lobe, splits: usize, lumps: f32, rgb: u32) {
        let mut points = vec![Vec3::X, Vec3::Z, Vec3::NEG_X, Vec3::NEG_Z, Vec3::Y, Vec3::NEG_Y];
        let mut faces: Vec<[usize; 3]> = (0..4).flat_map(|i| [[i, 4, (i + 1) % 4], [(i + 1) % 4, 5, i]]).collect();
        for _ in 0..splits {
            let mut middles = std::collections::HashMap::new();
            faces = faces.iter().flat_map(|&[a, b, c]| {
                let [ab, bc, ca] = [(a, b), (b, c), (c, a)].map(|(i, j)| *middles.entry((i.min(j), i.max(j))).or_insert_with(|| {
                    points.push((points[i] + points[j]).normalize());
                    points.len() - 1
                }));
                [[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]]
            }).collect();
        }
        let first = self.vertices.len() as u32;
        for &d in &points {
            let bump = 1. + lumps * ((d.x * 5.1 + 1.).sin() * (d.z * 4.7 + 2.).sin() + (d.y * 6.3).sin() * 0.5);
            let p = lobe.at + d * lobe.r * bump;
            let up = ((p.y - crown.at.y) / crown.r.y * 0.5 + 0.5).clamp(0., 1.);
            self.vertex(At(Vec3::ZERO, p), d / lobe.r, rgb, FOLIAGE, [0.5, up], 0.25 + 0.75 * up);
        }
        self.solid.extend(faces.iter().flatten().map(|&i| first + i as u32));
    }

    /// Sprays of leaves that turn to the eye.
    fn card(&mut self, at: Vec3, n: Vec3, size: f32, turn: f32, rgb: u32, open: f32) {
        let ids = [[0., 0.], [1., 0.], [1., 1.], [0., 1.]].map(|uv| {
            let i = self.vertex(At(Vec3::ZERO, at), n, rgb, LEAVES, uv, open);
            let v = &mut self.vertices[i as usize];
            v.share[3] = (size * 32767.) as i16;
            v.normal[3] = (turn * 254. - 127.) as i8;
            i
        });
        self.holed.extend([0, 1, 2, 0, 2, 3].map(|i| ids[i]));
    }

    fn crown(&mut self, lobes: &[Lobe], whole: &Lobe, cards: usize, size: f32, rgb: u32, random: &mut Random) {
        let area: f32 = lobes.iter().map(|l| l.r.x * l.r.x).sum();
        for lobe in lobes {
            let n = (cards as f32 * lobe.r.x * lobe.r.x / area).round() as usize;
            for i in 0..n {
                let y = 1. - 2. * (i as f32 + 0.5) / n as f32;
                let (sin, cos) = (i as f32 * 2.399_963).sin_cos();
                let flat = (1. - y * y).sqrt();
                let d = Vec3::new(cos * flat, y, sin * flat);
                let p = lobe.at + d * lobe.r * random.range(0.68, 0.95);
                // What lies inside another lobe is never seen.
                if lobes.iter().any(|o| o.at != lobe.at && ((p - o.at) / o.r).length() < 0.6) { continue; }
                let out = (p - whole.at) / whole.r;
                let up = (out.y * 0.5 + 0.5).clamp(0., 1.);
                let open = (0.22 + 0.5 * up + 0.38 * out.length().min(1.)).min(1.);
                self.card(p, (out.normalize_or(Vec3::Y) + d * 0.7 + Vec3::Y * 0.25).normalize(), size * random.range(0.85, 1.15), random.next(), rgb, open);
            }
        }
    }

    fn build(&mut self, model: Model, lod: usize) {
        let mut random = Random(model as u64 * 31);
        let fine = lod == 0;
        if self.street(model, lod) { return; }
        match model {
            Model::TreeBroadleaf => self.broadleaf(lod, &mut random),
            Model::TreeConifer => self.conifer(lod, &mut random),
            Model::TreePalm => self.palm(lod, &mut random),
            Model::Shrub => {
                let whole = Lobe::new([0., 0.45, 0.], [0.5, 0.5, 0.5]);
                let lobes = [Lobe::new([-0.16, 0.42, 0.05], [0.33, 0.42, 0.33]), Lobe::new([0.17, 0.5, -0.08], [0.3, 0.46, 0.3]), Lobe::new([0.02, 0.36, 0.2], [0.3, 0.36, 0.28])];
                match lod {
                    0 | 1 => {
                        for l in &lobes { self.blob(&l.scaled(0.72), &whole, 1, 0.05, LEAF_DARK); }
                        self.crown(&lobes, &whole, [54, 20][lod], [0.17, 0.27][lod], LEAF, &mut random);
                    }
                    2 => for l in &lobes { self.blob(&l.scaled(1.05), &whole, 1, 0.12, LEAF); },
                    _ => self.blob(&whole.scaled(0.92), &whole, 0, 0.08, LEAF),
                }
            }
            Model::Lamp => {
                let sides = [10, 6, 3, 3][lod];
                self.bar(m(0., 0., 0.), s(0., 1., 0.), [0.085, 0.05], sides, STEEL, METAL);
                if fine { self.bar(m(0., 0., 0.), m(0., 0.9, 0.), [0.115, 0.115], sides, STEEL, METAL); }
                self.bar(At(Vec3::new(0., -0.06, 0.), Vec3::Y), At(Vec3::new(0., 0.04, 0.), Vec3::new(0., 1., -0.8)), [0.035, 0.035], sides.min(6), STEEL, METAL);
                let head = At(Vec3::new(0., 0.045, -0.1), Vec3::new(0., 1., -0.8));
                self.cuboid(head, m(0.15, 0.045, 0.34), 0x4a5054, METAL);
                if lod < 2 { self.cuboid(head + m(0., -0.05, -0.05), m(0.11, 0.012, 0.24), 0xfff4d8, LENS); }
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
                if lod < 2 {
                    for x in [-0.36, 0.36] {
                        for (y, z, h, d) in [(0.21, -0.15, 0.21, 0.02), (0.42, 0.2, 0.42, 0.02), (0.41, 0., 0.02, 0.2)] {
                            self.cuboid(At(Vec3::new(0., y, z), Vec3::X * x), m(0.025, h, d), 0x33393c, METAL);
                        }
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

    fn broadleaf(&mut self, lod: usize, random: &mut Random) {
        let whole = Lobe::new([0., 0.63, 0.], [0.5, 0.37, 0.5]);
        let lobes = [
            Lobe::new([0.02, 0.79, 0.01], [0.29, 0.21, 0.29]),
            Lobe::new([0.22, 0.65, 0.07], [0.27, 0.22, 0.27]),
            Lobe::new([-0.2, 0.67, 0.13], [0.28, 0.21, 0.28]),
            Lobe::new([-0.09, 0.61, -0.23], [0.27, 0.22, 0.26]),
            Lobe::new([0.14, 0.47, -0.17], [0.25, 0.17, 0.25]),
            Lobe::new([-0.21, 0.46, -0.06], [0.25, 0.16, 0.25]),
            Lobe::new([0.07, 0.45, 0.23], [0.25, 0.16, 0.24]),
        ];
        let sides = [9, 5, 3, 0][lod];
        if sides > 0 {
            let fork = s(0.01, 0.36, 0.);
            self.bar(m(0., -0.3, 0.), s(0., 0.1, 0.), [0.21, 0.15], sides, TRUNK, BARK);
            self.bar(s(0., 0.1, 0.), fork, [0.15, 0.12], sides, TRUNK, BARK);
            if lod < 2 {
                for l in &lobes[..5] { self.bar(fork + s(0., -0.03, 0.), At(Vec3::ZERO, l.at), [0.085, 0.03], sides.min(5), TRUNK, BARK); }
            }
        }
        match lod {
            0 | 1 => {
                for l in &lobes { self.blob(&l.scaled(0.7), &whole, 1, 0.06, LEAF_DARK); }
                self.crown(&lobes, &whole, [200, 84][lod], [0.105, 0.178][lod], LEAF, random);
            }
            2 => for l in &lobes[..4] { self.blob(&l.scaled(1.08), &whole, 1, 0.1, LEAF); },
            _ => self.blob(&whole.scaled(0.95), &whole, 1, 0.12, LEAF),
        }
    }

    /// Tiers of drooping boughs about a dark core.
    fn conifer(&mut self, lod: usize, random: &mut Random) {
        let sides = [8, 5, 3, 0][lod];
        if sides > 0 { self.bar(m(0., -0.3, 0.), s(0., 0.55, 0.), [0.2, 0.09], sides, 0x5d4a3a, BARK); }
        let tiers = [9, 6, 3, 1][lod];
        for t in 0..tiers {
            let f = t as f32 / tiers as f32;
            let (low, high) = (0.1 + 0.86 * f, (0.1 + 0.86 * (f + 1.75 / tiers as f32)).min(1.));
            let r = 0.5 * (1. - f).powf(0.85) * if lod < 2 { 0.74 } else { 0.98 };
            let around = [9, 7, 6, 5][lod];
            let tip = self.vertex(s(0., high, 0.), Vec3::Y, NEEDLES, FOLIAGE, [0.5, high], 0.9);
            for i in 0..=around {
                let (sin, cos) = ((i % around) as f32 / around as f32 * TAU + f * 9.).sin_cos();
                let r = r * (0.88 + 0.2 * ((i % around) as f32 * 2.7 + t as f32).sin());
                self.vertex(s(cos * r, low - 0.012, sin * r), Vec3::new(cos, 0.5, sin), NEEDLES, FOLIAGE, [0.5, low], 0.3 + 0.35 * f);
            }
            for i in 0..around as u32 { self.solid.extend([tip, tip + 2 + i, tip + 1 + i]); }
            if lod < 2 {
                let n = (([15., 8.][lod]) * (1.12 - f)).ceil() as usize;
                for i in 0..n {
                    let (sin, cos) = ((i as f32 + random.range(0., 0.6)) / n as f32 * TAU + f * 5.).sin_cos();
                    let r = 0.5 * (1. - f).powf(0.85) * random.range(0.62, 0.9);
                    let y = low + random.range(0., 0.06);
                    self.card(Vec3::new(cos * r, y, sin * r), Vec3::new(cos, 0.45, sin), [0.13, 0.19][lod] * (1.12 - 0.62 * f), random.next(), NEEDLES, 0.5 + 0.45 * f);
                }
            }
        }
    }

    fn palm(&mut self, lod: usize, random: &mut Random) {
        let sides = [9, 6, 3, 3][lod];
        self.bar(m(0., -0.3, 0.), s(0., 0.45, 0.), [0.17, 0.13], sides, 0x7a6a55, BARK);
        self.bar(s(0., 0.45, 0.), s(0., 0.86, 0.), [0.13, 0.15], sides, 0x6b5a45, BARK);
        let top = Vec3::new(0., 0.86, 0.);
        if lod == 3 {
            let crown = Lobe::new([0., 0.86, 0.], [0.42, 0.14, 0.42]);
            return self.blob(&crown, &crown, 0, 0., 0x5d7a3a);
        }
        let (fronds, steps) = [(26, 6), (18, 4), (11, 2)][lod];
        for i in 0..fronds {
            // From the upright young ones to those that hang.
            let age = (i as f32 + 0.5) / fronds as f32;
            let (sin, cos) = (i as f32 * 2.399_963).sin_cos();
            let out = Vec3::new(cos, 0., sin);
            let side = Vec3::new(-sin, 0., cos);
            let lift = 1.25 - 1.9 * age + random.range(-0.1, 0.1);
            let long = random.range(0.42, 0.5);
            let mut last: Option<[u32; 3]> = None;
            for k in 0..=steps {
                let t = k as f32 / steps as f32;
                // The width's share stands for metres here: a crown is as deep
                // as half its width whatever the trunk's height.
                let a = lift - 1.5 * t * t;
                let rise = (lift * t - 0.5 * t * t * t) * 0.17;
                let p = top + out * (long * t * a.cos().max(0.35)) + Vec3::Y * rise;
                let wide = 0.105 * (t * (1.08 - t) * 3.6).sqrt() + 0.004;
                let n = (Vec3::Y * a.cos().max(0.2) - out * a.sin() * 0.6).normalize();
                let rgb = if age > 0.85 { 0x8a7a48 } else { 0x5f8040 };
                let ids = [-1f32, 0., 1.].map(|e| {
                    let at = p + side * (wide * e) - Vec3::Y * (0.012 * e.abs());
                    self.vertex(At(Vec3::ZERO, at), n + side * (0.5 * e), rgb, FROND, [e * 0.5 + 0.5, t], 0.45 + 0.55 * (1. - age))
                });
                if let Some(l) = last {
                    for j in 0..2 { self.holed.extend([l[j], l[j + 1], ids[j + 1], l[j], ids[j + 1], ids[j]]); }
                }
                last = Some(ids);
            }
        }
    }
}

const LEAF: u32 = 0x5a7a42;
const LEAF_DARK: u32 = 0x34492a;
const NEEDLES: u32 = 0x3a6240;
const TRUNK: u32 = 0x6f6152;
const STEEL: u32 = 0x7b8387;

/// An ellipsoid in shares of the copy's size.
struct Lobe {
    at: Vec3,
    r: Vec3,
}

impl Lobe {
    fn new(at: [f32; 3], r: [f32; 3]) -> Self {
        Self { at: at.into(), r: r.into() }
    }

    fn scaled(&self, by: f32) -> Self {
        Self { at: self.at, r: self.r * by }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec3Swizzles;

    #[test]
    fn every_model_has_every_level_and_keeps_its_size() {
        let lib = Library::new();
        assert_eq!(lib.parts.len(), MODELS.len());
        for (model, lods) in MODELS.into_iter().zip(&lib.parts) {
            assert_eq!(lib.parts.len(), MODELS.len());
            let [height, width] = usual(model);
            let counts = lods.map(|p| p.solid + p.holed);
            assert!(counts.iter().all(|c| *c > 0 && c % 3 == 0) && counts[0] >= counts[3], "{model:?} {counts:?}");
            assert!(counts[0] / 3 < 1200 && counts[3] / 3 <= 60, "{model:?} {counts:?}");
            for p in lods {
                let ids = &lib.indices[p.first as usize..(p.first + p.solid + p.holed) as usize];
                let points: Vec<Vec3> = ids.iter().map(|&i| {
                    let v = &lib.vertices[i as usize];
                    let share = Vec3::new(f32::from(v.share[0]), f32::from(v.share[1]), f32::from(v.share[2])) / 32767.;
                    Vec3::from(v.metres) + share * Vec3::new(width, height, width)
                }).collect();
                let top = points.iter().map(|p| p.y).fold(0., f32::max);
                assert!((top / height - 1.).abs() < 0.2, "{model:?} {top}");
                assert!(points.iter().all(|p| p.xz().length() < width.max(1.) * 0.8 + 0.6), "{model:?}");
            }
        }
        assert_eq!(MODELS.map(|m| m as i32), std::array::from_fn(|i| i as i32 + 1));
    }

    /// In a solid the triangles face away from the middle.
    #[test]
    fn faces_wind_outward() {
        let mut mesh = Mesh::default();
        mesh.cuboid(m(0., 0., 0.), m(1., 2., 3.), 0, SOLID);
        mesh.blob(&Lobe::new([0.; 3], [0.5; 3]), &Lobe::new([0.; 3], [0.5; 3]), 1, 0., 0);
        mesh.bar(m(0., -1., 0.), m(0., 1., 0.), [1., 1.], 8, 0, SOLID);
        for t in mesh.solid.chunks(3) {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| {
                let v = &mesh.vertices[i as usize];
                Vec3::from(v.metres) + Vec3::new(f32::from(v.share[0]), f32::from(v.share[1]), f32::from(v.share[2])) / 32767.
            });
            assert!((b - a).cross(c - a).dot(a + b + c) > 0., "{a} {b} {c}");
        }
    }
}
