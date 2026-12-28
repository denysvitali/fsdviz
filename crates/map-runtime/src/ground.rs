//! Heights of the drawn surfaces, to stand on.
use map_format::proto::Material;
use map_format::{geo, TileId, LEVELS, RENDER_EXTENT};
use map_format::wire::{put, take};
use crate::Tile;
use std::collections::HashMap;
use std::sync::Arc;

/// Two heights at each node of a grid: a bridge and the road under it, or the
/// hill above a tunnel and its floor. Cheap to clone.
#[derive(Clone)]
pub struct Raster {
    /// Nodes along an edge.
    nodes: usize,
    base: f64,
    /// Lowest and highest, metres above `base`. NaN where nothing was drawn.
    layers: Arc<[[f32; 2]]>,
    /// Whether one of them is made to drive on.
    paved: Arc<[u8]>,
}

/// A step down of this much is another storey.
const STOREY: f32 = 2.2;

fn solid(material: Material) -> bool {
    use Material::*;
    matches!(material, Land | Grass | Woodland | Farmland | Sand | Rock | Water | Asphalt | Paving | Gravel | Ballast | Pitch)
}

fn drivable(material: Material) -> bool {
    use Material::*;
    matches!(material, Asphalt | Paving | Gravel | Ballast)
}

impl Raster {
    pub fn new(tile: &Tile) -> Self {
        let nodes = if tile.id.z >= 16 { 193 } else { 129 };
        let mut layers = vec![[f32::NAN; 2]; nodes * nodes];
        let mut paved = vec![0; nodes * nodes];
        let scale = (nodes - 1) as f64 / RENDER_EXTENT;
        for (material, mesh) in tile.meshes.iter().filter(|m| solid(m.0)) {
            for t in mesh.indices.chunks_exact(3) {
                let [a, b, c] = [t[0], t[1], t[2]].map(|i| {
                    let at = mesh.vertices[i as usize].at;
                    [f64::from(at[0]) * scale, f64::from(at[1]) * scale, f64::from(at[2]) * 1e-3]
                });
                let area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
                if area.abs() < 1e-12 { continue; }
                let range = |k: usize| {
                    let (lo, hi) = (a[k].min(b[k]).min(c[k]), a[k].max(b[k]).max(c[k]));
                    (lo.ceil().max(0.) as usize)..=(hi.floor().min((nodes - 1) as f64).max(-1.) + 1.) as usize
                };
                for y in range(1).take_while(|y| *y < nodes) {
                    for x in range(0).take_while(|x| *x < nodes) {
                        let p = [x as f64, y as f64];
                        let side = |u: [f64; 3], v: [f64; 3]| ((v[0] - u[0]) * (p[1] - u[1]) - (v[1] - u[1]) * (p[0] - u[0])) / area;
                        let (wa, wb, wc) = (side(b, c), side(c, a), side(a, b));
                        if wa < -1e-6 || wb < -1e-6 || wc < -1e-6 { continue; }
                        let h = (a[2] * wa + b[2] * wb + c[2] * wc) as f32;
                        let l = &mut layers[y * nodes + x];
                        *l = [l[0].min(h), l[1].max(h)];
                        paved[y * nodes + x] |= u8::from(drivable(*material));
                    }
                }
            }
        }
        Self { nodes, base: f64::from(tile.base_cm) * 0.01, layers: layers.into(), paved: paved.into() }
    }

    pub fn bytes(&self) -> u64 {
        (size_of_val(&self.layers[..]) + self.paved.len()) as u64
    }

    /// For [`Self::read`], in another memory of the same program.
    pub fn write(&self, out: &mut Vec<u8>) {
        put(out, &[self.nodes as f64, self.base]);
        put(out, &self.layers);
        put(out, &self.paved);
    }

    pub fn read(bytes: &mut &[u8]) -> Option<Self> {
        let [nodes, base]: [f64; 2] = take(bytes)?.try_into().ok()?;
        let layers: Arc<[_]> = take(bytes)?.into();
        let paved: Arc<[_]> = take(bytes)?.into();
        (layers.len() == (nodes * nodes) as usize && paved.len() == layers.len()).then_some(Self { nodes: nodes as usize, base, layers, paved })
    }

    /// The highest surface not above `under`, else the lowest.
    fn at(&self, at: [f64; 2], under: f64) -> Option<f64> {
        let under = (under - self.base) as f32;
        self.pick(at, None, |[low, high]| if high <= under || high - low < STOREY { high } else { low })
    }

    /// The surface closest to a height. What lies a storey off counts only alone:
    /// it is behind a wall.
    fn beside(&self, at: [f64; 2], near: f64) -> Option<f64> {
        let near = (near - self.base) as f32;
        self.pick(at, Some(near), |[low, high]| if high - low < STOREY || (high - near).abs() < (near - low).abs() { high } else { low })
    }

    /// The lowest and the highest.
    fn both(&self, at: [f64; 2]) -> Option<[f64; 2]> {
        Some([self.pick(at, None, |l| l[0])?, self.pick(at, None, |l| l[1])?])
    }

    fn paved(&self, at: [f64; 2]) -> Option<bool> {
        let [x, y] = at.map(|v| (v.clamp(0., 1.) * (self.nodes - 1) as f64).round() as usize);
        let i = y * self.nodes + x;
        (!self.layers[i][0].is_nan()).then(|| self.paved[i] != 0)
    }

    fn pick(&self, [u, v]: [f64; 2], near: Option<f32>, which: impl Fn([f32; 2]) -> f32) -> Option<f64> {
        let last = self.nodes - 1;
        let (x, y) = (u.clamp(0., 1.) * last as f64, v.clamp(0., 1.) * last as f64);
        let (i, j) = ((x as usize).min(last - 1), (y as usize).min(last - 1));
        let (fx, fy) = (x - i as f64, y - j as f64);
        let nodes = [(0, 0, (1. - fx) * (1. - fy)), (1, 0, fx * (1. - fy)), (0, 1, (1. - fx) * fy), (1, 1, fx * fy)].map(|(dx, dy, w)| {
            let layers = self.layers[(j + dy) * self.nodes + i + dx];
            (!layers[0].is_nan()).then(|| (which(layers), w + 1e-9))
        });
        let ours = |h: f32| near.is_some_and(|near| (h - near).abs() < STOREY);
        let some = nodes.iter().flatten().any(|n| ours(n.0));
        let (sum, weight) = nodes.iter().flatten().filter(|n| !some || ours(n.0)).fold((0., 0.), |(s, w), n| (s + f64::from(n.0) * n.1, w + n.1));
        (weight > 0.).then(|| self.base + sum / weight)
    }
}

/// The surfaces of all loaded tiles.
#[derive(Default)]
pub struct Ground {
    tiles: HashMap<TileId, Raster>,
}

impl Ground {
    pub fn add(&mut self, id: TileId, raster: Raster) {
        self.tiles.insert(id, raster);
    }

    pub fn remove(&mut self, id: TileId) {
        self.tiles.remove(&id);
    }

    /// Metres above sea level at a place in radians, from the finest tile
    /// there: the highest surface below `under`.
    pub fn below(&self, lat: f64, lon: f64, under: f64) -> Option<f64> {
        LEVELS.iter().rev().find_map(|&z| {
            let id = TileId::containing(lat, lon, z);
            self.tiles.get(&id)?.at(id.fraction(lat, lon), under)
        })
    }

    /// The surface closest to the height `near`, from the finest tile there, at
    /// a place in Web Mercator of level `z` ([`geo::mercator`]).
    pub fn beside(&self, at: [f64; 2], z: u8, near: f64) -> Option<f64> {
        self.finest(at, z, |raster, at| raster.beside(at, near))
    }

    /// The lowest and the highest surface at such a place.
    pub fn both(&self, at: [f64; 2], z: u8) -> Option<[f64; 2]> {
        self.finest(at, z, Raster::both)
    }

    /// Whether there is anything to drive on, on whichever storey.
    pub fn paved(&self, at: [f64; 2], z: u8) -> Option<bool> {
        self.finest(at, z, Raster::paved)
    }

    fn finest<T>(&self, at: [f64; 2], z: u8, read: impl Fn(&Raster, [f64; 2]) -> Option<T>) -> Option<T> {
        LEVELS.iter().rev().find_map(|&level| {
            let [x, y] = at.map(|v| v * (f64::from(level) - f64::from(z)).exp2());
            let id = TileId::new(level, x.max(0.) as u32, y.max(0.) as u32)?;
            read(self.tiles.get(&id)?, [x.fract(), y.fract()])
        })
    }

    pub fn top(&self, lat: f64, lon: f64) -> Option<f64> {
        self.below(lat, lon, f64::INFINITY)
    }

    /// Whether something else lies well below the highest surface there.
    pub fn storeys(&self, lat: f64, lon: f64) -> bool {
        self.top(lat, lon).is_some_and(|top| self.below(lat, lon, top - f64::from(STOREY)).is_some_and(|low| top - low > f64::from(STOREY)))
    }

    /// Where a ray from `eye` first meets the ground, as latitude, longitude
    /// and height. Directions are Earth-centred.
    pub fn hit(&self, eye: glam::DVec3, ray: glam::DVec3, reach: f64) -> Option<(f64, f64, f64)> {
        let over = |t: f64| {
            let (lat, lon, h) = geo::geographic(eye + ray * t);
            self.below(lat, lon, h + 1.5).map(|g| h - g)
        };
        let (mut last, mut t) = (0., 0.5);
        while t < reach {
            let gap = over(t)?;
            if gap <= 0. {
                let (mut lo, mut hi) = (last, t);
                for _ in 0..24 {
                    let middle = (lo + hi) / 2.;
                    if over(middle).is_some_and(|g| g > 0.) { lo = middle } else { hi = middle }
                }
                return Some(geo::geographic(eye + ray * hi));
            }
            last = t;
            // Slopes steeper than about 45° can be stepped over by little.
            t += (gap * 0.6).clamp(0.3, 200.);
        }
        None
    }
}

/// A piece of land to test on.
#[cfg(any(test, feature = "fixture"))]
pub mod sample {
    use super::*;
    use map_format::mesh::{Triangles, Vertex};
    use map_format::proto::Run;

    pub const TILE: TileId = TileId { z: 16, x: 34397, y: 23314 };

    pub fn quad(z: [i32; 4], x: [i32; 2]) -> Triangles {
        let v = |x, y, h| Vertex { at: [x, y, h], uv: [0; 2] };
        Triangles {
            vertices: vec![v(x[0], 65536, z[0]), v(x[1], 65536, z[1]), v(x[1], 0, z[2]), v(x[0], 0, z[3])],
            indices: vec![0, 1, 2, 0, 2, 3],
            runs: vec![Run { vertices: 4, rgb: 0, ..Default::default() }],
        }
    }

    /// 10 m higher in the east, a bridge 6 m up over the western third.
    pub fn slope() -> Ground {
        let meshes = vec![
            (Material::Grass, quad([0, 10_000, 10_000, 0], [0, 65536])),
            (Material::Asphalt, quad([6000; 4], [-100, 22_000])),
            (Material::Facade, quad([90_000; 4], [0, 65536])),
        ];
        let mut ground = Ground::default();
        ground.add(TILE, Raster::new(&Tile { id: TILE, base_cm: 27_000, meshes, instances: vec![] }));
        ground
    }
}

#[cfg(test)]
mod tests {
    use super::sample::*;
    use super::*;
    use glam::DVec3;

    #[test]
    fn stands_on_the_nearest_surface_below() {
        let g = slope();
        let (lat, lon) = TILE.at(0.8, 0.4);
        assert!((g.top(lat, lon).unwrap() - 278.).abs() < 1e-3);
        let (lat, lon) = TILE.at(0.1, 0.4);
        assert!((g.top(lat, lon).unwrap() - 276.).abs() < 1e-3);
        assert!((g.below(lat, lon, 273.).unwrap() - 271.).abs() < 1e-3);
        for (near, h) in [(270., 271.), (273., 271.), (274., 276.), (299., 276.)] {
            assert!((g.beside(geo::mercator(lat, lon, 14), 14, near).unwrap() - h).abs() < 1e-3);
        }
        let (lat, lon) = TILE.at(1.1, 0.4);
        assert_eq!(g.top(lat, lon), None);
        let (lat, lon) = TILE.at(0.1, 0.4);
        let [low, high] = g.both(geo::mercator(lat, lon, 16), 16).unwrap();
        assert!((low - 271.).abs() < 1e-3 && (high - 276.).abs() < 1e-3);
    }

    #[test]
    fn rays_meet_the_ground() {
        let g = slope();
        let (lat, lon) = TILE.at(0.6, 0.5);
        let [east, up, south] = geo::axes(lat, lon);
        let eye = geo::ecef(lat, lon, 276. + 40.);
        let (a, b, h) = g.hit(eye, -up, 500.).unwrap();
        assert!((a - lat).abs() < 1e-9 && (b - lon).abs() < 1e-9 && (h - 276.).abs() < 0.01);
        let ray: DVec3 = (south * 0.3 - up * 0.5 + east * 0.2).normalize();
        let (a, b, h) = g.hit(eye, ray, 500.).unwrap();
        assert!((g.top(a, b).unwrap() - h).abs() < 0.02 && b > lon && a < lat);
        assert_eq!(g.hit(eye, up, 100.), None);
    }
}
