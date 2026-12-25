//! Projecting details are optional. Reserve the entire street's primary
//! geometry first, then spend the remaining chunk budget on complete sets.
use super::{snorm, ChunkMesh, Part, Plan, Vertex};
use crate::scenery::mvt::overture::Use;
use glam::Vec3;

// Low 20 bits index the placement texture (MAX_RINGS <= 2^18). The
// remaining bits carry material and storey count, also in buildings.wgsl.
pub fn wall_id(id: u32, part: &Part) -> u32 {
    let kind = match part.design.usage {
        Use::Unknown | Use::Canopy | Use::Shed => 0,
        Use::House => 1,
        Use::Apartments => 2,
        Use::Commercial => 3,
        Use::Industrial | Use::Barn => 4,
    };
    id | (kind << 20) | (u32::from(part.design.floors) << 24)
}

pub fn roof(id: u32, part: &Part, fallback: [u8; 4]) -> Vertex {
    if let Some([r, g, b]) = part.design.roof_colour {
        Vertex { id: id | (6 << 20), colour: [r, g, b, 255], ..Default::default() }
    } else {
        Vertex { id, colour: fallback, ..Default::default() }
    }
}

pub struct Builder<'a> {
    pub out: &'a mut ChunkMesh,
    pub id: u32,
}

impl Builder<'_> {
    /// A convex face, counterclockwise from outside. Vertex ids carry only
    /// the material bits.
    pub fn fan(&mut self, corners: impl Iterator<Item = Vertex>) {
        let base = self.out.vertices.len() as u32;
        self.out.vertices.extend(corners.map(|v| Vertex { id: v.id | self.id, ..v }));
        for k in base + 2..self.out.vertices.len() as u32 {
            self.out.indices.extend([base, k - 1, k]);
        }
    }

    pub fn face(&mut self, corners: &[Vec3], kind: u32, colour: [u8; 4]) {
        let Some(normal) = (corners[1] - corners[0]).cross(corners[2] - corners[0]).try_normalize() else { return };
        let normal = snorm(normal.to_array());
        self.fan(corners.iter().map(|p| Vertex { position: p.to_array(), wall: [0; 2], normal, colour, id: kind << 20 }));
    }

    /// A band hanging `depth` below the edge a–b.
    pub fn strip(&mut self, a: Vec3, b: Vec3, depth: f32, colour: [u8; 4]) {
        let down = Vec3::Z * depth;
        self.face(&[a - down, b - down, b, a], 5, colour);
    }

    /// An upright box around `at` without a floor: length and direction
    /// `along`, then width.
    pub fn block(&mut self, at: glam::Vec2, along: glam::Vec2, width: f32, base: f32, top: f32, colour: [u8; 4]) {
        let side = along.normalize_or_zero().perp() * width;
        let from = at - (along + side) * 0.5;
        let p = [from, from + along, from + along + side, from + side].map(|p| p.extend(top));
        for i in 0..4 {
            self.strip(p[i], p[(i + 1) % 4], top - base, colour);
        }
        self.face(&p, 5, colour);
    }

    fn quad(&mut self, a: Vec3, u: Vec3, v: Vec3, colour: [u8; 4]) {
        let normal = snorm(u.cross(v).normalize().to_array());
        let k = self.out.vertices.len() as u32;
        self.out.vertices.extend([a, a + u, a + u + v, a + v].map(|p| Vertex {
            position: p.to_array(),
            wall: [0; 2],
            normal,
            colour,
            id: self.id | (5 << 20),
        }));
        self.out.indices.extend([k, k + 1, k + 2, k, k + 2, k + 3]);
    }

    /// A quad that knows its size, for the 3D map to draw bars on.
    fn rail(&mut self, a: Vec3, u: Vec3, v: Vec3, colour: [u8; 4]) {
        let k = self.out.vertices.len();
        self.quad(a, u, v, colour);
        for (vertex, (along, up)) in self.out.vertices[k..].iter_mut().zip([(0, 0), (127, 0), (127, 255), (0, 255)]) {
            vertex.wall = [u, v].map(|side| (100. * side.length()).round() as u16);
            vertex.normal[3] = along;
            vertex.colour[3] = up;
        }
    }

    // Counterclockwise local axes, right handed with up. Open at the back.
    pub fn ledge(&mut self, a: Vec3, u: Vec3, v: Vec3, h: f32, colour: [u8; 4]) {
        let z = Vec3::Z * h;
        self.quad(a, u, z, colour);
        self.quad(a + u, v, z, colour);
        self.quad(a + v, -v, z, colour);
        self.quad(a + z, u, v, colour);
        self.quad(a, v, u, colour);
    }

    pub fn balconies(&mut self, a: Vec3, u: Vec3, floors: u32, pitch: f32) {
        let v = Vec3::Z.cross(u).normalize() * 1.05;
        let width = u * (8. / u.length()).min(0.72);
        for level in 1..floors {
            let front = a + (u - width) * 0.5 - v + Vec3::Z * (pitch * level as f32 - 0.17);
            self.ledge(front, width, v, 0.18, [211, 205, 192, 255]);
            let rail = front + Vec3::Z * 0.18 + v * 0.06;
            let glass = [78, 97, 101, 255];
            self.rail(rail, width, Vec3::Z * 0.8, glass);
            self.rail(rail + width, v * 0.94, Vec3::Z * 0.8, glass);
            self.rail(rail + v * 0.94, -v * 0.94, Vec3::Z * 0.8, glass);
            self.quad(rail + Vec3::Z * 0.8, width, Vec3::Z * 0.075, [42, 44, 42, 255]);
        }
    }
}

pub fn add(plan: &Plan, id: u32, height: f32, cap: usize, out: &mut ChunkMesh) {
    let part = &plan.parts[id as usize];
    if part.min_height > 0. || height < 5. {
        return;
    }
    let floors = match part.design.floors {
        0 => (height / 3.05).round() as u32,
        n => u32::from(n),
    };
    let pitch = height / floors as f32;
    let balcony = part.design.usage == Use::Apartments && (2..=12).contains(&floors) && (2.45..4.6).contains(&pitch);
    let shop = part.design.usage == Use::Commercial;
    if !balcony && !shop {
        return;
    }
    let ring = &plan.points[plan.rings[part.rings.start].clone()];
    let point = |i: usize| glam::Vec2::from(ring[i % ring.len()]).extend(0.);
    let mut builder = Builder { out, id };
    for i in 0..ring.len() {
        let a = point(i);
        let u = point(i + 1) - a;
        if !(7.0..=46.0).contains(&u.length()) {
            continue;
        }
        if balcony && builder.out.vertices.len() + 36 * (floors - 1) as usize <= cap {
            builder.balconies(a, u, floors, pitch);
        } else if shop && builder.out.vertices.len() + 20 <= cap {
            let v = Vec3::Z.cross(u).normalize() * 0.86;
            builder.ledge(a + u * 0.04 - v + Vec3::Z * 2.75, u * 0.92, v, 0.23, [73, 81, 83, 255]);
        }
    }
}
