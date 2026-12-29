//! What a wall looks like: storeys, bays and colours, fitted to its size.
use map_format::mesh::Triangles;
use map_format::proto::{Front, Run};

/// Bits of `Run::walls`.
const SHOPS: u32 = 1;
const COVERED: u32 = 2;

/// One or more walls of a building that go on into each other.
#[derive(Clone, Debug, PartialEq)]
pub struct Facade {
    /// Numbers its building within the mesh.
    pub building: u32,
    /// Of the corners from left to right: centimetres along, then the place of
    /// its base in the tile's units and millimetres.
    pub path: Vec<(i32, [i32; 3])>,
    /// Centimetres above the building's foot.
    pub base: i32,
    /// Metres up from the base.
    pub eaves: f32,
    /// No gable stands on it.
    pub level: bool,
    pub design: Design,
}

/// Metres, from the left end and the base. The shader and the boxes in front
/// of the wall both read this, so they always line up.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub struct Design {
    /// A `Front`.
    pub front: i32,
    pub length: f32,
    /// Height of the ground floor, 0 without one.
    pub ground: f32,
    pub storey: f32,
    pub storeys: u32,
    pub margin: f32,
    pub bays: u32,
    pub pitch: f32,
    /// Of a window, and its foot above the floor.
    pub width: f32,
    pub high: f32,
    pub sill: f32,
    pub wall: u32,
    pub shutter: u32,
    /// [`HINGED`], [`STORES`] and [`ARCADE`], then the mapped ground floor.
    pub bits: u32,
    pub seed: f32,
}

/// With shutters, with shops and with arches before them.
pub const HINGED: u32 = 1;
pub const STORES: u32 = 2;
pub const ARCADE: u32 = 4;

/// Texels of [`Design::texels`], as in facade.wgsl.
pub const TEXELS: usize = 5;

const SHUTTERS: [u32; 6] = [0x3d5445, 0x6b5a47, 0x8e9187, 0x4b5a5e, 0xb9b29c, 0x5d6b52];
/// Where the map knows no colour.
const WALLS: [u32; 7] = [0xe6cd96, 0xdcbd8a, 0xd9d2c1, 0xe8dfc9, 0xc9c5bb, 0xdcc5ab, 0xe9d8a6];

/// The same number from 0 to 1 for the same arguments.
pub fn dice(values: &[u32]) -> f32 {
    let mut h = values.iter().fold(2_166_136_261u32, |h, v| (h ^ v.wrapping_add(1)).wrapping_mul(16_777_619));
    h = (h ^ h >> 15).wrapping_mul(2_246_822_519);
    ((h ^ h >> 13) >> 8) as f32 / (1 << 24) as f32
}

pub fn pick<T: Copy>(list: &[T], r: f32) -> T {
    list[((r * list.len() as f32) as usize).min(list.len() - 1)]
}

/// sRGB to linear light.
pub fn linear(rgb: u32) -> [f32; 3] {
    [16, 8, 0].map(|s| {
        let v = (rgb >> s & 255) as f32 / 255.;
        if v <= 0.04045 { v / 12.92 } else { ((v + 0.055) / 1.055).powf(2.4) }
    })
}

impl Design {
    fn new(seed: u32, run: &Run, [length, eaves]: [f32; 2], grounded: bool, walls: u32) -> Self {
        let r = |n: u32| dice(&[seed, n]);
        let height = eaves - 0.45;
        let front = match run.front() {
            Front::Unspecified if run.levels > 3 => pick(&[Front::Palace, Front::Plain, Front::Modern], r(1)),
            Front::Unspecified => Front::Stucco,
            f => f,
        };
        let [bay, tall, width, high, sill] = match front {
            Front::Palace => [3.15, 3.7, 1.15, 2.05, 0.75],
            Front::Modern => [3.9, 3.15, 3.2, 2.2, 0.45],
            Front::Glass => [2.7, 3.5, 2.6, 3.2, 0.12],
            Front::Hall => [4.8, 5.5, 3.4, 1.5, 2.9],
            Front::Plain => [2.75, 3.3, 1.45, 1.85, 0.75],
            _ => [2.95, 3.2, 1.05, 1.65, 0.8],
        };
        let shops = grounded && walls & SHOPS != 0 && height > 2.6;
        let whole = |height: f32, tall: f32| (height / tall).round().max(0.) as u32;
        let ground = if !grounded { 0. } else if height < 5.4 && (shops || height < 4.4) { height.max(0.) } else if shops || height > 12. && front != Front::Stucco { 4.3 } else {
            // Homes have the same height all the way down.
            let known = height / run.levels.max(1) as f32;
            if (2.5..4.).contains(&known) { known } else { height / whole(height, 3.05).max(1) as f32 }
        };
        // A low shop where the register counts more storeys than fit above.
        let above = 2.9 * run.levels.saturating_sub(1) as f32;
        let ground = if shops && run.levels > 1 && height - ground < above && height - above > 3.1 { height - above } else { ground };
        // Stretch every level a little instead of cutting a window at the
        // roof. A register can count storeys that this wall has no room for.
        let count = run.levels.saturating_sub(u32::from(ground > 0.));
        let step = (height - ground) / count.max(1) as f32;
        let storeys = if grounded && count > 0 && (2.6..4.5).contains(&step) { count } else { whole(height - ground, tall) };
        let storey = if storeys > 0 { (height - ground) / storeys as f32 } else { tall };
        let margin = (length * 0.1).min(0.55);
        let blind = front == Front::Stone || walls & COVERED != 0 || height < 2.2 || length < 2.;
        let bays = if blind { 0 } else { (((length - 2. * margin) / bay) as u32).max(1) };
        let pitch = if bays > 0 { (length - 2. * margin) / bays as f32 } else { bay };
        let high = high.min(storey - 0.75).max(0.4);
        let hinged = front == Front::Palace || front == Front::Stucco && r(4) < 0.8;
        let arcade = shops && front == Front::Palace && ground > 3.6 && r(7) < 0.3;
        Self {
            front: front as i32, length, ground, storey, storeys, margin, bays, pitch,
            width: match front { Front::Modern => pitch - 0.7, Front::Glass => pitch - 0.1, _ => width.min(pitch * 0.55) },
            high, sill: sill.min(storey - high - 0.3).max(0.1),
            wall: if run.rgb != 0 { run.rgb } else { pick(&WALLS, r(3)) },
            shutter: pick(&SHUTTERS, r(5)),
            bits: [(HINGED, hinged), (STORES, shops), (ARCADE, arcade)].into_iter().filter(|b| b.1).map(|b| b.0).sum::<u32>()
                | (run.ground() as u32) << 3,
            seed: r(6),
        }
    }

    pub fn is(&self, front: Front) -> bool {
        self.front == front as i32
    }

    pub fn has(&self, bit: u32) -> bool {
        self.bits & bit != 0
    }

    pub fn old(&self) -> bool {
        self.is(Front::Palace) || self.is(Front::Stucco)
    }

    pub fn texels(&self, eaves: f32) -> [[f32; 4]; TEXELS] {
        let ([r, g, b], [x, y, z]) = (linear(self.wall), linear(self.shutter));
        [
            [self.ground, self.storey, self.storeys as f32, eaves],
            [self.margin, self.pitch, self.bays as f32, self.front as f32],
            [r, g, b, self.seed],
            [self.width, self.high, self.sill, self.length],
            [x, y, z, self.bits as f32],
        ]
    }
}

/// The facades of a mesh, and of each vertex which it is on.
pub fn facades(mesh: &Triangles) -> (Vec<Facade>, Vec<u32>) {
    // What shares vertices is one wall. The compiler writes one after another.
    let mut root: Vec<u32> = (0..mesh.vertices.len() as u32).collect();
    fn find(root: &mut [u32], mut i: u32) -> u32 {
        while root[i as usize] != i {
            root[i as usize] = root[root[i as usize] as usize];
            i = root[i as usize];
        }
        i
    }
    for t in mesh.indices.chunks_exact(3) {
        for i in [t[1], t[2]] {
            let (a, b) = (find(&mut root, t[0]), find(&mut root, i));
            root[a.max(b) as usize] = a.min(b);
        }
    }
    let mut out: Vec<Facade> = vec![];
    let mut of = Vec::with_capacity(root.len());
    let mut first = 0;
    for (building, run) in mesh.runs.iter().enumerate() {
        let end = first + run.vertices as usize;
        // Extents of its walls: u and v from, u and v to, and the ends.
        struct Wall { first: usize, reach: [i32; 4], ends: [[i32; 3]; 2], tops: [i32; 2] }
        let mut walls: Vec<Wall> = vec![];
        for i in first..end {
            if find(&mut root, i as u32) == i as u32 { walls.push(Wall { first: i, reach: [i32::MAX, i32::MAX, i32::MIN, i32::MIN], ends: [[0; 3]; 2], tops: [i32::MIN; 2] }); }
            let (Some(w), v) = (walls.last_mut(), &mesh.vertices[i]) else { continue };
            let [u, up] = v.uv;
            for (side, beyond) in [(0, u < w.reach[0]), (1, u > w.reach[2])] {
                if beyond { w.tops[side] = i32::MIN; }
                if beyond || u == w.reach[side * 2] {
                    w.reach[side * 2] = u;
                    w.ends[side] = [v.at[0], v.at[1], v.at[2] - up * 10];
                    w.tops[side] = w.tops[side].max(up);
                }
            }
            (w.reach[1], w.reach[3]) = (w.reach[1].min(up), w.reach[3].max(up));
        }
        let corner = mesh.vertices.get(first).map_or([0; 3], |v| v.at);
        let seed = (corner[0] as u32).wrapping_mul(0x9e37_79b1) ^ (corner[1] as u32).wrapping_mul(0x85eb_ca77) ^ run.rgb;
        let new = out.len();
        let mut bits = 0;
        for (i, w) in walls.iter().enumerate() {
            let hint = run.walls.get(i).copied().unwrap_or_default();
            let base = w.reach[1].max(0);
            let eaves = (w.tops[0].min(w.tops[1]) - base) as f32 * 0.01;
            let level = w.reach[3] - w.tops[0].min(w.tops[1]) < 20;
            let foot = |p: [i32; 3]| [p[0], p[1], p[2] + base * 10];
            let way = |a: [i32; 3], b: [i32; 3]| glam::Vec2::new((b[0] - a[0]) as f32, (b[1] - a[1]) as f32).normalize_or_zero();
            // A bend of a few degrees doesn't start a new front.
            let on = out[new..].last_mut().filter(|f| {
                let [.., (_, a), (along, b)] = f.path[..] else { return false };
                along == w.reach[0] && b[0] == w.ends[0][0] && b[1] == w.ends[0][1] && (f.eaves - eaves).abs() < 0.3 && f.base == base && f.level == level
                    && bits == hint && way(a, b).dot(way(w.ends[0], w.ends[1])) > 0.94
            });
            match on {
                Some(f) => f.path.push((w.reach[2], foot(w.ends[1]))),
                None => out.push(Facade {
                    building: building as u32, path: vec![(w.reach[0], foot(w.ends[0])), (w.reach[2], foot(w.ends[1]))], base, eaves, level, design: Design::default(),
                }),
            }
            bits = hint;
            let until = walls.get(i + 1).map_or(end, |n| n.first);
            of.extend(std::iter::repeat_n(out.len() as u32 - 1, until - w.first));
            // Its last wall names the bits of a front.
            let f = out.last_mut().unwrap();
            let long = (f.path[f.path.len() - 1].0 - f.path[0].0) as f32 * 0.01;
            f.design = Design::new(seed, run, [long, f.eaves], w.reach[1] < 100, hint);
        }
        first = end;
    }
    (out, of)
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_format::mesh::Vertex;

    fn house(corners: &[(i32, i32, i32)], run: Run) -> Triangles {
        let mut out = Triangles::default();
        for w in corners.windows(2) {
            let first = out.vertices.len() as u32;
            out.vertices.extend([(w[0], -30), (w[1], -30), (w[1], 1245), (w[0], 1245)].map(|((u, x, y), v)| Vertex { at: [x, y, v * 10], uv: [u, v] }));
            out.indices.extend([0, 1, 2, 0, 2, 3].map(|i| first + i));
        }
        out.runs.push(Run { vertices: out.vertices.len() as u32, ..run });
        out
    }

    #[test]
    fn slight_bends_stay_one_front_and_corners_start_another() {
        let run = Run { front: Front::Palace as i32, levels: 4, ground: map_format::proto::GroundFloor::Food as i32, walls: vec![SHOPS, SHOPS, COVERED], ..Default::default() };
        let (f, of) = facades(&house(&[(0, 0, 0), (1000, 1500, 0), (1600, 2390, 90), (2600, 2400, -1400)], run));
        assert_eq!((f.len(), &of[..], f[0].path.len()), (2, &[0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1][..], 3));
        let d = f[0].design;
        assert_eq!(d.texels(f[0].eaves)[4][3] as u32 >> 3, 2);
        assert!(d.has(STORES) && d.length == 16. && d.bays == 4 && d.storeys == 3, "{d:?}");
        // Bays and storeys fill the wall exactly.
        assert!((d.margin * 2. + d.pitch * d.bays as f32 - d.length).abs() < 1e-3);
        assert!((d.ground + d.storey * d.storeys as f32 - 12.).abs() < 1e-3);
        assert_eq!(f[1].design.bays, 0);
    }

    #[test]
    fn what_the_map_does_not_say_is_guessed_to_fit() {
        for front in [Front::Unspecified, Front::Stucco, Front::Modern, Front::Glass, Front::Hall, Front::Plain, Front::Palace] {
            for levels in [0, 2, 9] {
                let (f, _) = facades(&house(&[(0, 0, 0), (730, 1100, 0)], Run { front: front as i32, levels, ..Default::default() }));
                let d = f[0].design;
                assert!(d.bays > 0 && d.width < d.pitch && d.high + d.sill < d.storey && d.sill > 0. && d.storeys < 5, "{d:?}");
                assert!((d.ground + d.storey * d.storeys as f32 - 12.).abs() < 1e-3 || d.storeys == 0, "{d:?}");
            }
        }
    }
}
