//! What stands, lies or hangs in a street, but for lamps, signals and the few
//! others next door.
use super::*;

const IRON: u32 = 0x2c3134;
const CAST: u32 = 0x4b4f50;
const STONE: u32 = 0xbdb6a8;
const IVORY: u32 = 0xefe7d6;
const CANE: u32 = 0x7d5236;

/// A corner of a round thing's outline: its radius in metres and as a share
/// of the width, its height in metres and as a share.
type Ring = [f32; 4];

impl Mesh {
    /// Turns an outline round the y axis, each part between two corners in a
    /// colour of its own.
    fn lathe(&mut self, outline: &[Ring], rgb: &[u32], sides: usize, part: u8) {
        for (w, &rgb) in outline.windows(2).zip(rgb) {
            let [a, b] = [w[0], w[1]];
            // For the normal, at about the usual size.
            let (out, up) = (b[0] + 2. * b[1] - a[0] - 2. * a[1], b[2] + 2. * b[3] - a[2] - 2. * a[3]);
            for i in 0..sides {
                let at = |r: Ring, i: usize| {
                    let (sin, cos) = (i as f32 / sides as f32 * TAU).sin_cos();
                    At(Vec3::new(cos * r[0], r[2], sin * r[0]), Vec3::new(cos * r[1], r[3], sin * r[1]))
                };
                let (sin, cos) = ((i as f32 + 0.5) / sides as f32 * TAU).sin_cos();
                self.quad([at(a, i + 1), at(a, i), at(b, i), at(b, i + 1)], Vec3::new(cos * up, -out, sin * up), rgb, part);
                // At the axis two corners are one.
                let n = self.solid.len();
                if b[0] + b[1] == 0. { self.solid.truncate(n - 3); }
                if a[0] + a[1] == 0. { self.solid.drain(n - 6..n - 3); }
            }
        }
    }

    /// The same elsewhere.
    fn lathe_at(&mut self, at: At, outline: &[Ring], rgb: &[u32], sides: usize, part: u8) {
        let first = self.vertices.len();
        self.lathe(outline, rgb, sides, part);
        for v in &mut self.vertices[first..] {
            for k in 0..3 {
                v.metres[k] += at.0[k];
                v.share[k] += (at.1[k] * 32767.) as i16;
            }
        }
    }

    /// Something flat, seen from above.
    fn flat(&mut self, [x0, x1]: [f32; 2], [z0, z1]: [f32; 2], y: f32, rgb: u32) {
        self.quad([s(x0, y, z1), s(x1, y, z1), s(x1, y, z0), s(x0, y, z0)], Vec3::Y, rgb, METAL);
    }

    /// A square roof, `half` its side, from `low` to `high`.
    fn tent(&mut self, centre: At, half: f32, rise: f32, rgb: u32) {
        for (x, z) in [(0., -1.), (1., 0.), (0., 1.), (-1., 0.)] {
            let out = Vec3::new(x, 0., z);
            let side = Vec3::new(-z, 0., x);
            let at = |p: Vec3| centre + At(p, Vec3::ZERO);
            let top = at(Vec3::Y * rise + out * 0.03);
            self.quad([at((out - side) * half), at((out + side) * half), top, top], out * rise + Vec3::Y * half, rgb, SOLID);
            self.quad([at((out - side) * half - Vec3::Y * 0.16), at((out + side) * half - Vec3::Y * 0.16), at((out + side) * half), at((out - side) * half)], out, rgb, SOLID);
        }
    }

    /// A chair at a place, `turn` 1 or -1: which way along x it looks.
    fn chair(&mut self, x: f32, z: f32, turn: f32, lod: usize) {
        self.cuboid(m(x, 0.45, z), m(0.21, 0.02, 0.21), CANE, WOOD);
        self.cuboid(m(x - turn * 0.2, 0.68, z), m(0.017, 0.2, 0.2), CANE, WOOD);
        if lod > 0 { return; }
        for (dx, dz) in [(-1., -1.), (1., -1.), (1., 1.), (-1., 1.)] {
            self.bar(m(x + dx * 0.19, 0., z + dz * 0.18), m(x + dx * 0.18, 0.44, z + dz * 0.17), [0.012; 2], 3, IRON, METAL);
        }
    }

    fn table(&mut self, z: f32, r: f32, lod: usize) {
        let sides = [14, 8, 5, 4][lod];
        self.lathe_at(m(0., 0., z), &[[r, 0., 0.71, 0.], [r, 0., 0.74, 0.], [0., 0., 0.74, 0.]], &[CAST, 0xe6e3da], sides, SOLID);
        if lod < 2 { self.bar(m(0., 0., z), m(0., 0.72, z), [0.03; 2], 4, IRON, METAL); }
    }

    /// A wheel or hoop in the y-z plane.
    fn hoop(&mut self, centre: Vec3, r: f32, thick: f32, steps: usize, rgb: u32) {
        let at = |i: usize| { let (sin, cos) = (i as f32 / steps as f32 * TAU).sin_cos(); At(centre + Vec3::new(0., sin, cos) * r, Vec3::ZERO) };
        for i in 0..steps { self.bar(at(i), at(i + 1), [thick; 2], 3, rgb, SOLID); }
    }

    /// False for what isn't made here.
    pub(super) fn street(&mut self, model: Model, lod: usize) -> bool {
        let fine = lod == 0;
        let x = |v: f32| Vec3::X * v;
        let y = |v: f32| Vec3::Y * v;
        let sides = [12, 8, 5, 4][lod];
        match model {
            Model::Railing => {
                self.cuboid(s(-0.5, 0.5, 0.), At(Vec3::new(0.027, 0.02, 0.027), y(0.5)), IRON, METAL);
                for (level, thick) in [(At(y(-0.02), y(1.)), 0.03), (At(y(-0.17), y(1.)), 0.014), (m(0., 0.12, 0.), 0.016)] {
                    if lod == 3 && thick == 0.014 { continue; }
                    self.cuboid(level, At(Vec3::new(0., 0.018, thick), x(0.5)), IRON, METAL);
                }
                let (n, r) = [(15, 0.0095), (15, 0.0095), (7, 0.014), (0, 0.)][lod];
                for i in 0..n {
                    let u = (i as f32 + 0.5) / n as f32 - 0.5;
                    self.bar(At(y(0.12), x(u)), At(y(-0.17), x(u) + y(1.)), [r; 2], 3, IRON, METAL);
                }
            }
            Model::TreeGrate => {
                self.flat([-0.5, 0.5], [-0.5, 0.5], [0.4, 0.4, 1., 1.][lod], [0x1d1b19, 0x1d1b19, 0x3d3935, 0x3d3935][lod]);
                if lod > 1 { return true; }
                for (a, b) in [([-0.5, 0.5], [-0.5, -0.45]), ([-0.5, 0.5], [0.45, 0.5]), ([-0.5, -0.45], [-0.45, 0.45]), ([0.45, 0.5], [-0.45, 0.45])] { self.flat(a, b, 1., 0x575049); }
                for i in 0..13 {
                    let z = (i as f32 + 0.5) / 13. * 0.9 - 0.45;
                    // Round the trunk.
                    let hole = (0.17f32.powi(2) - z * z).max(0.).sqrt();
                    let parts = if hole > 0. { vec![[-0.45, -hole], [hole, 0.45]] } else { vec![[-0.45, 0.45]] };
                    for p in parts { self.flat(p, [z - 0.021, z + 0.021], 1., 0x4d4741); }
                }
            }
            Model::TreePit => {
                let n = [24, 14, 8, 6][lod];
                let soil = 0x6b6052;
                self.lathe(&[[0., 0.5, 0., 0.5], [0., 0.33, 0., 0.5], [0., 0., 0., 0.9]], &[if lod > 1 { 0x83746a } else { 0x4e4843 }, soil], n, SOLID);
                if lod > 1 { return true; }
                for i in 0..n {
                    for (row, inner) in [(0, 0.335), (1, 0.42)] {
                        let at = |k: f32, r: f32| { let (sin, cos) = ((i as f32 + row as f32 * 0.5 + k) / n as f32 * TAU).sin_cos(); s(cos * r, 1., sin * r) };
                        let tone = [0x8d7568, 0x7d6a60, 0x9a8172, 0x86756c, 0x74655d][(i * 7 + row * 3) % 5];
                        self.quad([at(0.95, inner), at(0.05, inner), at(0.05, inner + 0.075), at(0.95, inner + 0.075)], Vec3::Y, tone, SOLID);
                    }
                }
            }
            Model::CafeSet => {
                self.tent(At(y(-0.5), y(1.)), 1.45, 0.5, IVORY);
                self.bar(m(0., 0., 0.), s(0., 1., 0.), [0.026; 2], [8, 5, 3, 3][lod], 0xcfcabd, METAL);
                if lod == 3 { self.cuboid(m(0., 0.5, 0.), m(0.8, 0.25, 1.1), CANE, WOOD); return true; }
                if fine { self.cuboid(m(0., 0.04, 0.), m(0.28, 0.04, 0.28), STONE, SOLID); }
                for z in [-0.8, 0.8] {
                    self.table(z, 0.37, lod);
                    for turn in [-1., 1.] { self.chair(-turn * 0.72, z, turn, lod); }
                }
            }
            Model::CafeTable => {
                if lod == 3 {
                    self.cuboid(m(0., 0.7, 0.), m(0.3, 0.05, 0.3), 0xe6e3da, SOLID);
                    for x in [-0.6, 0.6] { self.cuboid(m(x, 0.45, 0.), m(0.2, 0.43, 0.2), CANE, WOOD); }
                    return true;
                }
                self.table(0., 0.33, lod);
                for turn in [-1., 1.] { self.chair(-turn * 0.56, 0., turn, lod); }
            }
            Model::Chain => {
                let steel = 0x8d9496;
                self.bar(s(-0.5, 0., 0.), s(-0.5, 0.97, 0.), [0.043, 0.038], sides, steel, METAL);
                if lod < 2 { self.lathe_at(s(-0.5, 0., 0.), &[[0.052, 0., 0., 0.94], [0.052, 0., 0., 0.98], [0., 0., 0., 1.]], &[steel; 2], sides, METAL); }
                let links = [6, 4, 2, 2][lod];
                let at = |i: usize| { let u = i as f32 / links as f32; s(u - 0.5, 0.9 - 1.15 * u * (1. - u), 0.) };
                for i in 0..links { self.bar(at(i), at(i + 1), [0.013; 2], 3, 0x565c5e, METAL); }
            }
            Model::WasteBasket => {
                let body = 0x565d5c;
                self.lathe(&[[0.2, 0., 0., 0.], [0.22, 0., 0., 0.15], [0.23, 0., 0., 0.8], [0.24, 0., 0., 0.8], [0.24, 0., 0., 0.97], [0.17, 0., 0., 1.], [0., 0., 0., 0.98]], &[IRON, body, IRON, IRON, 0x9aa2a2, 0x14191c], sides, METAL);
            }
            Model::Bicycle => {
                let (paint, black) = (0x2f5a70, 0x1c1f20);
                let steps = [14, 9, 6, 3][lod];
                for z in [-0.52, 0.52] {
                    self.hoop(Vec3::new(0., 0.34, z), 0.325, 0.017, steps, black);
                    if fine { for k in 0..4 { let (sin, cos) = (k as f32 * PI / 4.).sin_cos(); self.bar(m(0., 0.34 - sin * 0.31, z - cos * 0.31), m(0., 0.34 + sin * 0.31, z + cos * 0.31), [0.003; 2], 3, 0x9aa2a6, METAL); } }
                }
                let (crank, seat, head, front, rear) = (m(0., 0.3, 0.08), m(0., 0.82, 0.24), m(0., 0.8, -0.36), m(0., 0.34, -0.52), m(0., 0.34, 0.52));
                let tubes: &[(At, At)] = &[(crank, m(0., 0.68, -0.38)), (crank, seat), (m(0., 0.74, 0.21), head), (front, m(0., 0.96, -0.32)), (crank, rear), (rear, m(0., 0.7, 0.2))];
                for (a, b) in &tubes[..[6, 6, 4, 3][lod]] { self.bar(*a, *b, [0.017; 2], [5, 3, 3, 3][lod], paint, METAL); }
                if lod < 3 {
                    self.bar(m(-0.27, 0.98, -0.3), m(0.27, 0.98, -0.3), [0.014; 2], 3, black, METAL);
                    self.cuboid(m(0., 0.86, 0.27), m(0.06, 0.03, 0.13), black, SOLID);
                }
            }
            Model::Fountain => {
                let n = [22, 14, 9, 4][lod];
                let (water, dark) = (0x5b8ea2, 0x9b9383);
                self.lathe(&[[0., 0.5, 0., 0.], [0., 0.5, 0.5, 0.], [0.05, 0.5, 0.5, 0.], [0.05, 0.5, 0.58, 0.], [-0.25, 0.5, 0.58, 0.], [-0.25, 0.5, 0.44, 0.], [0., 0., 0.44, 0.]], &[STONE, STONE, 0xcfc8ba, 0xcfc8ba, dark, water], n, SOLID);
                if lod == 3 { self.bar(m(0., 0.4, 0.), s(0., 1., 0.), [0.2, 0.1], 4, dark, SOLID); return true; }
                self.lathe(&[[0., 0.09, 0.4, 0.], [0., 0.05, 0., 0.5], [0., 0.13, 0., 0.66], [0., 0.13, 0., 0.7], [0., 0.03, 0., 0.68], [0.05, 0.01, 0., 0.96], [0., 0., 0., 1.]], &[dark, STONE, STONE, water, STONE, STONE], n / 2, SOLID);
            }
            Model::DrinkingFountain => {
                self.lathe(&[[0.17, 0., 0., 0.], [0.12, 0., 0.12, 0.], [0.1, 0., 0.62, 0.], [0., 0.5, 0.8, 0.], [0., 0.5, 0.9, 0.], [-0.07, 0.5, 0.9, 0.], [0., 0., 0.82, 0.]], &[STONE, STONE, STONE, STONE, 0xcfc8ba, 0x5b8ea2], sides, SOLID);
                self.bar(m(0., 0.8, 0.), s(0., 1., 0.), [0.055, 0.045], sides.min(8), STONE, SOLID);
                if lod < 2 { self.bar(At(y(-0.12), y(1.)), At(Vec3::new(0., -0.16, -0.2), y(1.)), [0.014; 2], 4, 0x8a7a4a, METAL); }
            }
            Model::Kiosk => {
                let (wall, trim) = (0xdad5c8, 0x4b6a60);
                self.cuboid(s(0., 0.5, 0.), At(Vec3::new(-0.15, 0., 0.95), Vec3::new(0.5, 0.5, 0.)), wall, SOLID);
                self.cuboid(m(0., 0.42, 0.), At(Vec3::new(-0.135, 0.42, 0.965), x(0.5)), trim, SOLID);
                self.cuboid(At(y(-0.07), y(1.)), At(Vec3::new(0.05, 0.07, 1.15), x(0.5)), 0x7d8587, METAL);
                if lod == 3 { return true; }
                self.cuboid(m(0., 1.42, -0.96), At(Vec3::new(-0.35, 0.45, 0.02), x(0.5)), 0x272d30, SOLID);
                self.cuboid(m(0., 0.95, -1.1), At(Vec3::new(-0.25, 0.025, 0.2), x(0.5)), 0x9aa2a2, METAL);
                self.quad([At(Vec3::new(0.1, 1.95, -1.75), x(-0.5)), At(Vec3::new(-0.1, 1.95, -1.75), x(0.5)), At(Vec3::new(-0.1, 2.25, -0.95), x(0.5)), At(Vec3::new(0.1, 2.25, -0.95), x(-0.5))], Vec3::new(0., 0.9, -0.35), trim, SOLID);
                if fine { for i in 0..5 { self.cuboid(At(Vec3::new(0., 1.12, -0.99), x(i as f32 * 0.15 - 0.3)), At(Vec3::new(0., 0.13, 0.03), x(0.05)), [0xb4553a, 0xd8b04a, 0x5d86a0, 0xe5e0d2, 0x7a9a5c][i], SOLID); } }
            }
            Model::PostBox => {
                let yellow = 0xf0bf1c;
                self.bar(m(0., 0., 0.05), At(Vec3::new(0., -0.6, 0.05), y(1.)), [0.04; 2], sides.min(8), 0x6d7477, METAL);
                self.cuboid(At(y(-0.31), y(1.)), m(0.25, 0.29, 0.17), yellow, METAL);
                self.cuboid(At(Vec3::new(0., -0.02, -0.02), y(1.)), m(0.27, 0.025, 0.21), yellow, METAL);
                if lod < 3 { self.cuboid(At(Vec3::new(0., -0.14, -0.172), y(1.)), m(0.17, 0.018, 0.006), 0x1d1d1d, SOLID); }
                if lod < 2 { self.cuboid(At(Vec3::new(0., -0.38, -0.172), y(1.)), m(0.1, 0.07, 0.004), 0xf5f3ea, SOLID); }
            }
            Model::StreetCabinet => {
                let grey = 0xaeb4ab;
                self.cuboid(m(0., 0.05, 0.), At(Vec3::new(-0.02, 0.05, 0.16), x(0.5)), 0x77776f, SOLID);
                self.cuboid(At(y(0.03), y(0.5)), At(Vec3::new(0., -0.05, 0.18), Vec3::new(0.5, 0.5, 0.)), grey, METAL);
                if lod == 3 { return true; }
                self.cuboid(At(y(-0.02), y(1.)), At(Vec3::new(0.03, 0.022, 0.21), x(0.5)), 0x9ba197, METAL);
                for u in [-0.46, 0., 0.46] { self.cuboid(At(Vec3::new(0., 0.03, -0.182), Vec3::new(u, 0.5, 0.)), At(Vec3::new(0.004, -0.12, 0.002), y(0.5)), 0x5d625c, SOLID); }
                if fine { for u in [-0.25, 0.25] { for k in 0..4 { self.cuboid(At(Vec3::new(0., -0.16 - 0.03 * k as f32, -0.182), Vec3::new(u, 1., 0.)), At(Vec3::new(0., 0.006, 0.002), x(0.14)), 0x5d625c, SOLID); } } }
            }
            Model::Drain => {
                self.flat([-0.5, 0.5], [-0.33, 0.33], [0.5, 0.5, 1., 1.][lod], [0x111517, 0x111517, 0x2a2e30, 0x2a2e30][lod]);
                if lod > 1 { return true; }
                for z in [[-0.36, -0.29], [0.29, 0.36]] { self.flat([-0.5, 0.5], z, 1., CAST); }
                for i in 0..10 { let u = i as f32 / 9. - 0.5; self.flat([u * 0.95 - 0.022, u * 0.95 + 0.022], [-0.29, 0.29], 1., CAST); }
            }
            Model::Manhole => {
                let n = [20, 12, 8, 6][lod];
                self.lathe(&[[0., 0.5, 0., 0.7], [0., 0.41, 0., 0.7], [0., 0.4, 0., 0.7], [0., 0.2, 0., 0.9], [0., 0., 0., 1.]], &[0x3f4344, 0x1d2022, 0x585b5b, 0x505353], n, METAL);
            }
            Model::LampSuspended => {
                let first = self.vertices.len();
                let zinc = 0x7d8587;
                // The width of a copy is its length along the road. Keep the
                // small 70 cm wire lamp and lengthen the housing under a roof.
                let size = s(0.1, 0., 0.5);
                let lens = -0.275;
                self.bar(At(y(-0.13), y(1.)), s(0., 1., 0.), [0.02; 2], 4, IRON, METAL);
                self.cuboid(At(y(-0.2), y(1.)), size + m(0.08, 0.065, -0.01), zinc, METAL);
                self.cuboid(At(y(lens), y(1.)), size + m(0.045, 0.012, -0.06), 0xfff4d8, LENS);
                for v in &mut self.vertices[first..] { v.share[3] = (lens * 32767.).round() as i16; }
            }
            Model::LampWall => {
                self.cuboid(At(Vec3::new(0., -0.35, -0.02), y(1.)), m(0.06, 0.16, 0.03), IRON, METAL);
                self.bar(At(Vec3::new(0., -0.4, -0.03), y(1.)), At(Vec3::new(0., -0.05, -0.75), y(1.)), [0.022; 2], sides.min(6), IRON, METAL);
                self.cuboid(At(Vec3::new(0., -0.04, -0.85), y(1.)), m(0.13, 0.04, 0.25), 0x4a5054, METAL);
                self.cuboid(At(Vec3::new(0., -0.085, -0.87), y(1.)), m(0.1, 0.01, 0.2), 0xfff4d8, LENS);
            }
            Model::Lantern => {
                let sides = sides.min(8);
                if lod > 1 { self.bar(m(0., 0., 0.), At(y(-0.6), y(1.)), [0.07, 0.045], 3, IRON, METAL); } else {
                    self.lathe(&[[0.12, 0., 0., 0.], [0.12, 0., 0.12, 0.], [0.075, 0., 0.2, 0.], [0.065, 0., 0.85, 0.], [0.042, 0., 0.92, 0.], [0.036, 0., -0.62, 1.]], &[IRON; 5], sides, METAL);
                }
                self.lathe(&[[0.1, 0., -0.62, 1.], [0.1, 0., -0.58, 1.], [0.19, 0., -0.17, 1.]], &[IRON, 0xfaf0d6], if lod < 2 { 6 } else { 4 }, LENS);
                self.lathe(&[[0.24, 0., -0.17, 1.], [0.12, 0., -0.05, 1.], [0.03, 0., -0.03, 1.], [0., 0., 0., 1.]], &[IRON; 3], if lod < 2 { 6 } else { 4 }, METAL);
            }
            Model::Mast => {
                let steel = 0x8b9294;
                self.bar(m(0., -0.1, 0.), s(0., 1., 0.), [0.14, 0.085], sides, steel, METAL);
                if lod < 2 { self.lathe(&[[0.19, 0., 0., 0.], [0.19, 0., 0.24, 0.], [0.13, 0., 0.3, 0.]], &[0x7d8587; 2], sides, METAL); }
            }
            Model::BusStop => {
                let blue = 0x184880;
                self.bar(m(0., 0., 0.), s(0., 1., 0.), [0.035; 2], sides.min(8), 0x939a9c, METAL);
                self.cuboid(At(y(-0.27), y(1.)), m(0.3, 0.25, 0.035), blue, METAL);
                if lod < 3 {
                    self.cuboid(At(y(-0.31), y(1.)), m(0.25, 0.14, 0.038), IVORY, SOLID);
                    self.cuboid(m(0., 1.45, 0.), m(0.21, 0.37, 0.045), 0x242b32, METAL);
                    self.cuboid(m(0., 1.46, 0.), m(0.185, 0.345, 0.049), 0xeee6d4, SOLID);
                }
                if fine { for i in 0..6 { self.cuboid(m(0., 1.69 - i as f32 * 0.09, 0.), m(0.15, 0.007, 0.051), 0x74818b, SOLID); } }
            }
            Model::AdvertisingColumn => {
                let n = [16, 12, 8, 4][lod];
                self.lathe(&[[0., 0.5, 0., 0.], [0., 0.5, 0.35, 0.], [0., 0.47, 0.38, 0.]], &[0x4c565d; 2], n, SOLID);
                // Posters side by side.
                let first = self.vertices.len();
                self.lathe(&[[0., 0.47, 0.38, 0.], [0., 0.47, -0.55, 1.]], &[0xe8e2d4], n, SOLID);
                for (i, quad) in self.vertices[first..].chunks_mut(4).enumerate() {
                    let c: u32 = [0xe8e2d4, 0xb8483a, 0x3a6a8a, 0xe0b850, 0xd8dcd8, 0x5c7a4a][i * 6 / n];
                    for v in quad { v.rgb = [(c >> 16) as u8, (c >> 8) as u8, c as u8, 255]; }
                }
                self.lathe(&[[0., 0.47, -0.55, 1.], [0.06, 0.5, -0.5, 1.], [0.06, 0.5, -0.4, 1.], [0., 0.3, -0.12, 1.], [0., 0., 0., 1.]], &[0x4c565d; 4], n, METAL);
            }
            Model::ParkingMeter => {
                self.cuboid(s(0., 0.5, 0.), At(Vec3::new(0.15, -0.02, 0.11), y(0.5)), 0x5d6a72, METAL);
                self.cuboid(At(y(-0.02), y(1.)), m(0.17, 0.025, 0.14), IRON, METAL);
                if lod == 3 { return true; }
                self.cuboid(At(Vec3::new(0., -0.3, -0.112), y(1.)), m(0.11, 0.08, 0.004), 0xc8d2c4, SOLID);
                self.cuboid(At(Vec3::new(0., -0.55, -0.112), y(1.)), m(0.1, 0.1, 0.004), 0x1b57a8, SOLID);
            }
            _ => return false,
        }
        true
    }
}
