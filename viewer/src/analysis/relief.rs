//! Road relief helpers: plateau tests on the
//! encoded surface layers, curb speck removal, and the adaptive index list
//! of the relief mesh (flat cells merge, raised ones keep the full grid).
use super::terrain::{COL, COUNT, HEIGHT, ROW, SCALE, WIDTH};

const STRIDE: usize = WIDTH + 1;
pub const FLAT: u8 = 1;
pub const RAISED_EDGE: u8 = 2;
pub const RAISED_AREA: u8 = 4;

/// Summed-area tables over one encoded layer (`surface::Layer::data`,
/// RGBA): texels that could break a plateau, with a margin around each
/// shader threshold.
#[derive(Clone)]
pub struct Plateaus {
    low: Vec<u32>,
    edge: Vec<u32>,
    area: Vec<u32>,
}

impl Default for Plateaus {
    fn default() -> Self {
        let size = STRIDE * (HEIGHT + 1);
        Self { low: vec![0; size], edge: vec![0; size], area: vec![0; size] }
    }
}

fn sum(t: &[u32], a: usize, b: usize, c: usize, d: usize) -> u32 {
    t[d].wrapping_sub(t[c]).wrapping_sub(t[b]).wrapping_add(t[a])
}

impl Plateaus {
    pub fn update(&mut self, bytes: &[u8]) {
        let mut i = 0;
        for y in 0..HEIGHT {
            let (mut l, mut e, mut a) = (0, 0, 0);
            let mut p = (y + 1) * STRIDE + 1;
            for _ in 0..WIDTH {
                let (r, g) = (bytes[i], bytes[i + 1]);
                l += u32::from(r > 31 || g > 55);
                e += u32::from(r < 53);
                a += u32::from(g < 81);
                self.low[p] = self.low[p - STRIDE] + l;
                self.edge[p] = self.edge[p - STRIDE] + e;
                self.area[p] = self.area[p - STRIDE] + a;
                p += 1;
                i += 4;
            }
        }
    }

    /// Classifies the `hx` × `hz` half-size patch at raster offset (`x`,
    /// `z`) from the car, seen through `m` = (c, s, dx, dz) (the layer's
    /// transform): [`FLAT`], or flags of what stays level when raised, or 0.
    /// Includes the whole bilinear footprint and numerical slack; the
    /// border fade can only lower a sample, never raise it.
    pub fn classify(&self, m: [f64; 4], x: f64, z: f64, hx: f64, hz: f64) -> u8 {
        let [c, s, dx, dz] = m;
        let u = COL + x * c + z * s + dx * SCALE;
        let v = ROW + z * c - x * s + dz * SCALE;
        let du = c.abs() * hx + s.abs() * hz + 0.01;
        let dv = s.abs() * hx + c.abs() * hz + 0.01;
        let (w, h) = (WIDTH as f64, HEIGHT as f64);
        if u + du <= 0.0 || v + dv <= 0.0 || u - du >= w - 1.0 || v - dv >= h - 1.0 {
            return FLAT;
        }
        let left = 0f64.max((u - du).floor()) as usize;
        let right = w.min((u + du).ceil() + 1.0) as usize;
        let top = 0f64.max((v - dv).floor()) as usize * STRIDE;
        let bottom = h.min((v + dv).ceil() + 1.0) as usize * STRIDE;
        let (a, b, d, f) = (left + top, right + top, right + bottom, left + bottom);
        if sum(&self.low, a, b, f, d) == 0 {
            return FLAT;
        }
        if u - du < 19.0 || v - dv < 19.0 || u + du > w - 20.0 || v + dv > h - 20.0 {
            return 0;
        }
        (if sum(&self.edge, a, b, f, d) != 0 { 0 } else { RAISED_EDGE })
            | (if sum(&self.area, a, b, f, d) != 0 { 0 } else { RAISED_AREA })
    }
}

/// Where both sides are paved, a curb between them is a sustained line.
/// Short runs of the edge band (a lane-line return, a junction speck) would
/// rise as 12 cm lumps or darken as gutter dots: 8-connected runs from the
/// gutter shading level whose bounding box spans under 3 m are zeroed.
pub struct Specks {
    seen: Vec<u8>,
    queue: Vec<u32>,
}

const SPECK: f64 = 3.0 * SCALE;
const GUTTER: f32 = 19.0;

impl Default for Specks {
    fn default() -> Self {
        Self { seen: vec![0; COUNT], queue: vec![0; COUNT] }
    }
}

impl Specks {
    pub fn drop(&mut self, values: &mut [f32]) {
        self.seen.fill(0);
        for start in 0..values.len() {
            if self.seen[start] != 0 || values[start] < GUTTER {
                continue;
            }
            let (mut left, mut right, mut top, mut bottom) = (WIDTH, 0, HEIGHT, 0);
            self.seen[start] = 1;
            self.queue[0] = start as u32;
            let mut n = 1;
            let mut k = 0;
            while k < n {
                let i = self.queue[k] as usize;
                k += 1;
                let (x, y) = (i % WIDTH, i / WIDTH);
                left = left.min(x);
                right = right.max(x);
                top = top.min(y);
                bottom = bottom.max(y);
                for ny in y.saturating_sub(1)..=(y + 1).min(HEIGHT - 1) {
                    for nx in x.saturating_sub(1)..=(x + 1).min(WIDTH - 1) {
                        let j = ny * WIDTH + nx;
                        if self.seen[j] != 0 || values[j] < GUTTER {
                            continue;
                        }
                        self.seen[j] = 1;
                        self.queue[n] = j as u32;
                        n += 1;
                    }
                }
            }
            if ((right - left + 1) as f64).hypot((bottom - top + 1) as f64) >= SPECK {
                continue;
            }
            for &i in &self.queue[..n] {
                values[i as usize] = 0.0;
            }
        }
    }
}

/// Rows of the relief bank: the scan plus 36 m beyond its far edge.
pub const BANK_ROWS: usize = HEIGHT - 1 + 36 * SCALE as usize;

/// View frustum planes (a, b, c, d: inside when a·x + b·y + c·z + d ≥ 0).
#[derive(Clone, Copy, Debug)]
pub struct Frustum(pub [[f64; 4]; 6]);

impl Frustum {
    /// From a column-major view-projection matrix with 0..1 clip depth
    /// (WebGPU/wgpu, `THREE.Frustum.setFromProjectionMatrix`).
    pub fn from_view_projection(m: &[f32; 16]) -> Self {
        let e = |i: usize| m[i] as f64;
        let row = |r: usize| [e(r), e(4 + r), e(8 + r), e(12 + r)];
        let (r0, r1, r2, r3) = (row(0), row(1), row(2), row(3));
        let add = |a: [f64; 4], b: [f64; 4], k: f64| [a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2], a[3] + k * b[3]];
        Frustum([add(r3, r0, -1.0), add(r3, r0, 1.0), add(r3, r1, 1.0), add(r3, r1, -1.0), add(r3, r2, -1.0), r2])
    }

    pub fn intersects_box(&self, min: [f64; 3], max: [f64; 3]) -> bool {
        self.0.iter().all(|p| {
            let pick = |i: usize| if p[i] > 0.0 { max[i] } else { min[i] };
            p[0] * pick(0) + p[1] * pick(1) + p[2] * pick(2) + p[3] >= 0.0
        })
    }
}

/// One registered surface as the relief mesh sees it.
#[derive(Clone, Copy)]
pub struct ReliefLayer<'a> {
    pub mask: &'a Plateaus,
    /// The layer transform (c, s, dx, dz).
    pub transform: [f64; 4],
}

/// The relief bank's triangle list for one frame. The bank is a grid of
/// [`WIDTH`] × ([`BANK_ROWS`] + 1) vertices at raster spacing, row 0 at the
/// scan's far edge. Cells that can't change height merge into one quad;
/// raised ones keep the original grid. Index buffer of the bank's full
/// size, of which [`Self::refine`] fills a prefix.
pub struct ReliefMesh {
    indices: Vec<u32>,
    used: usize,
}

impl Default for ReliefMesh {
    fn default() -> Self {
        Self { indices: vec![0; 6 * (WIDTH - 1) * BANK_ROWS], used: 0 }
    }
}

struct Pass<'a, F> {
    layers: [ReliefLayer<'a>; 4],
    front: f64,
    back: f64,
    rear: bool,
    visible: F,
}

impl ReliefMesh {
    /// Rebuilds the visible triangles: `front` and `back` blend the front
    /// (layers 0, 1) and rear (2, 3) pairs, `rear` says whether the rear pair
    /// shows; `visible` tests an axis-aligned box in the car's scene frame
    /// (e.g. [`Frustum::intersects_box`]).
    pub fn refine(
        &mut self,
        layers: [ReliefLayer<'_>; 4],
        front: f64,
        back: f64,
        rear: bool,
        visible: impl Fn([f64; 3], [f64; 3]) -> bool,
    ) -> &[u32] {
        self.used = 0;
        let pass = Pass { layers, front, back, rear, visible };
        for y in (0..BANK_ROWS).step_by(16) {
            for x in (0..WIDTH - 1).step_by(16) {
                self.tile(&pass, x, y, 16.min(WIDTH - 1 - x), 16.min(BANK_ROWS - y));
            }
        }
        &self.indices[..self.used]
    }

    pub fn indices(&self) -> &[u32] {
        &self.indices[..self.used]
    }

    fn quad(&mut self, i: usize, w: usize, h: usize) {
        let j = i + WIDTH * h;
        for v in [i, j, i + w, j, j + w, i + w] {
            self.indices[self.used] = v as u32;
            self.used += 1;
        }
    }

    fn tile<F: Fn([f64; 3], [f64; 3]) -> bool>(&mut self, p: &Pass<'_, F>, left: usize, top: usize, w: usize, h: usize) {
        let (x, z) = (left as f64 - COL, top as f64 - ROW);
        let (wf, hf) = (w as f64, h as f64);
        if w >= 8 || h >= 8 {
            let min = [x / SCALE - 0.01, -0.01, z / SCALE - 0.01];
            let max = [(x + wf) / SCALE + 0.01, 0.12, (z + hf) / SCALE + 0.01];
            if !(p.visible)(min, max) {
                return;
            }
        }
        let first = top * WIDTH + left;
        if w <= 2 && h <= 2 {
            for y in 0..h {
                for j in 0..w {
                    self.quad(first + y * WIDTH + j, 1, 1);
                }
            }
            return;
        }
        let (hx, hz) = (wf / 2.0, hf / 2.0);
        let mut same = FLAT | RAISED_AREA | RAISED_EDGE;
        for i in 0..4 {
            if same == 0 {
                break;
            }
            let skip = if i < 2 { p.rear && z >= 12.0 * SCALE } else { !p.rear || z + hf <= 6.0 * SCALE };
            if skip {
                continue;
            }
            let blend = if i < 2 { p.front } else { p.back };
            if blend == if i % 2 == 0 { 1.0 } else { 0.0 } {
                continue;
            }
            let l = p.layers[i];
            same &= l.mask.classify(l.transform, x + hx, z + hz, hx, hz);
        }
        if same != 0 {
            return self.quad(first, w, h);
        }
        let (a, b) = (hx.floor() as usize, hz.floor() as usize);
        if a > 0 && b > 0 {
            self.tile(p, left, top, a, b);
        }
        if b > 0 {
            self.tile(p, left + a, top, w - a, b);
        }
        if a > 0 {
            self.tile(p, left, top + b, a, h - b);
        }
        self.tile(p, left + a, top + b, w - a, h - b);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ID: [f64; 4] = [1.0, 0.0, 0.0, 0.0];

    #[test]
    fn treats_bilinear_neighbours_and_the_border_fade_conservatively() {
        let mut mask = Plateaus::default();
        let mut pixels = vec![0u8; COUNT * 4];
        mask.update(&pixels);
        let road = mask.classify(ID, 0.0, 0.0, 1.0, 1.0);
        assert_ne!(road, 0);
        pixels[(331 * WIDTH + COL as usize) * 4] = 180;
        mask.update(&pixels);
        assert_eq!(mask.classify(ID, 0.0, 0.0, 1.0, 1.0), 0);
        assert_eq!(mask.classify(ID, 30.0, 0.0, 1.0, 1.0), road);
        pixels.fill(240);
        mask.update(&pixels);
        assert_eq!(mask.classify(ID, 0.0, 0.0, 1.0, 1.0) & road, 0);
        assert_ne!(mask.classify(ID, 0.0, 0.0, 1.0, 1.0), 0);
        assert_eq!(mask.classify(ID, -COL + 8.0, 0.0, 1.0, 1.0), 0);
        assert_eq!(mask.classify(ID, -COL - 8.0, 0.0, 1.0, 1.0), road);
    }

    /// An orthographic camera at y = 100 looking straight down (or up),
    /// 300 m square, depth 1..250 m (column-major view-projection).
    fn frustum(up: bool) -> Frustum {
        let (k, z) = if up { (1.0, -101.0) } else { (-1.0, 99.0) };
        let mut m = [0f32; 16];
        m[0] = 1.0 / 150.0;
        m[9] = -1.0 / 150.0;
        m[6] = k / 249.0;
        m[14] = z / 249.0;
        m[15] = 1.0;
        Frustum::from_view_projection(&m)
    }

    fn layers(m: &[Plateaus], t1: [f64; 4]) -> [ReliefLayer<'_>; 4] {
        [0, 1, 2, 3].map(|i| ReliefLayer { mask: &m[i], transform: if i == 1 { t1 } else { ID } })
    }

    #[test]
    fn merges_coplanar_cells_without_skipping_a_narrow_feature_in_a_rotated_blended_scan() {
        let bytes = vec![0u8; COUNT * 4];
        let mut masks: Vec<Plateaus> = (0..4).map(|_| Plateaus::default()).collect();
        for m in &mut masks {
            m.update(&bytes);
        }
        let mut mesh = ReliefMesh::default();
        let total = mesh.indices.len();
        let down = frustum(false);
        let cells = |idx: &[u32]| -> usize {
            idx.chunks(6).map(|q| ((q[2] - q[0]) * (q[1] - q[0])) as usize / WIDTH).sum()
        };
        let flat = {
            let idx = mesh.refine(layers(&masks, ID), 0.0, 0.0, false, |a, b| down.intersects_box(a, b));
            assert_eq!(cells(idx), (WIDTH - 1) * BANK_ROWS);
            idx.len()
        };
        assert!(flat < total / 20);
        let mut bytes = bytes;
        bytes[(330 * WIDTH + COL as usize) * 4 + 1] = 230;
        masks[1].update(&bytes);
        let turned = [0.0, 1.0, 0.0, 0.0];
        let idx = mesh.refine(layers(&masks, turned), 0.5, 0.0, false, |a, b| down.intersects_box(a, b));
        let target = (ROW.floor() as usize * WIDTH + COL as usize) as u32;
        assert!(idx.contains(&target));
        assert!(idx.len() > flat);
        assert_eq!(cells(idx), (WIDTH - 1) * BANK_ROWS);
        let n = mesh.refine(layers(&masks, turned), 0.0, 0.0, false, |a, b| down.intersects_box(a, b)).len();
        assert_eq!(n, flat);
        let up = frustum(true);
        assert!(mesh.refine(layers(&masks, turned), 0.0, 0.0, false, |a, b| up.intersects_box(a, b)).is_empty());
    }

    #[test]
    fn drops_short_isolated_edge_specks_and_keeps_a_sustained_divider() {
        let mut values = vec![0f32; COUNT];
        // A 1 m speck and a 10 m line along the road.
        for y in 100..103 {
            for x in 40..42 {
                values[y * WIDTH + x] = 60.0;
            }
        }
        for y in 150..180 {
            values[y * WIDTH + 90] = 45.0;
        }
        // A faint shoulder joins the speck to nothing; it stays a speck.
        values[103 * WIDTH + 42] = 20.0;
        Specks::default().drop(&mut values);
        assert_eq!(values[101 * WIDTH + 41], 0.0);
        assert_eq!(values[103 * WIDTH + 42], 0.0);
        assert_eq!(values[160 * WIDTH + 90], 45.0);
    }
}
