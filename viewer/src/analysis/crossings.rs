//! Inferred crossings from channel 255, the crosswalk mask. Sparse blobs span the mouths of junctions: fit
//! a rectangle around each elongated island, whose long axis runs across the
//! street. Stripe spacing and colour are illustrative, not part of the mask.
use super::markings::Line;
use super::terrain::{js_round, COL, COUNT, HEIGHT, ROW, SCALE, WIDTH};

/// Half a stripe's width along the crossing, metres.
pub const HALF_STRIPE: f64 = 0.24;

/// One zebra bar: centre `(x, z)` in the scan's car frame, the crossing's
/// axis `(c, s)` (bars are `2·HALF_STRIPE` wide along it) and `span` metres
/// long across it. Corners: `(x + c·u − s·v, z + s·u + c·v)` for
/// u = ±HALF_STRIPE, v = ±span/2.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stripe {
    pub x: f64,
    pub z: f64,
    pub c: f64,
    pub s: f64,
    pub span: f64,
}

impl Stripe {
    /// The four corners (u−v−, u−v+, u+v−, u+v+; triangles 0-1-2, 2-1-3).
    pub fn corners(&self) -> [[f64; 2]; 4] {
        let at = |u: f64, v: f64| [self.x + self.c * u - self.s * v, self.z + self.s * u + self.c * v];
        let (h, w) = (HALF_STRIPE, self.span / 2.0);
        [at(-h, -w), at(-h, w), at(h, -w), at(h, w)]
    }
}

struct Bar {
    u: f64,
    v: f64,
    lo: f64,
    hi: f64,
    index: i32,
}

/// Reusable flood-fill buffers (two raster-sized arrays, kept between scans).
pub struct Crossings {
    seen: Vec<u8>,
    queue: Vec<u32>,
}

impl Default for Crossings {
    fn default() -> Self {
        Self { seen: vec![0; COUNT], queue: vec![0; COUNT] }
    }
}

impl Crossings {
    /// Stripes for an averaged mask (`COUNT` cells). A solid line in `lines`
    /// (the scan's markings) crossing a bar shortens it, so a projected stop
    /// line keeps its recorded position.
    pub fn stripes(&mut self, mask: &[u8], lines: &[Line]) -> Vec<Stripe> {
        let mut out = vec![];
        if mask.len() < COUNT {
            return out;
        }
        self.seen.fill(0);
        struct Half {
            n: f64,
            x: f64,
            z: f64,
            xx: f64,
            xz: f64,
            zz: f64,
            size: f64,
        }
        let mut halves: Vec<Half> = vec![];
        let supported = |u: f64, v: f64| {
            let (i, j) = (js_round(u), js_round(v));
            i >= 0.0 && i < WIDTH as f64 && j >= 0.0 && j < HEIGHT as f64 && mask[j as usize * WIDTH + i as usize] >= 34
        };
        for start in 0..COUNT {
            if self.seen[start] != 0 || mask[start] < 34 {
                continue;
            }
            let mut n = 1usize;
            let (mut x, mut z, mut xx, mut xz, mut zz) = (0.0, 0.0, 0.0, 0.0, 0.0);
            self.seen[start] = 1;
            self.queue[0] = start as u32;
            let mut i = 0;
            while i < n {
                let p = self.queue[i] as usize;
                let (u, v) = (p % WIDTH, p / WIDTH);
                let (uf, vf) = (u as f64, v as f64);
                x += uf;
                z += vf;
                xx += uf * uf;
                xz += uf * vf;
                zz += vf * vf;
                for a in v.saturating_sub(1)..=(v + 1).min(HEIGHT - 1) {
                    for b in u.saturating_sub(1)..=(u + 1).min(WIDTH - 1) {
                        let j = a * WIDTH + b;
                        if self.seen[j] == 0 && mask[j] >= 34 {
                            self.seen[j] = 1;
                            self.queue[n] = j as u32;
                            n += 1;
                        }
                    }
                }
                i += 1;
            }
            if !(84..=1600).contains(&n) {
                continue;
            }
            let mut nf = n as f64;
            let fit = |nf: f64, x: f64, z: f64, xx: f64, xz: f64, zz: f64| {
                let angle = (2.0 * (xz - (x * z) / nf)).atan2(xx - zz - (x * x - z * z) / nf) / 2.0;
                let (c, s) = (angle.cos(), angle.sin());
                let along = (xx - (x * x) / nf) * c * c + (zz - (z * z) / nf) * s * s + 2.0 * (xz - (x * z) / nf) * c * s;
                let across = xx + zz - (x * x + z * z) / nf - along;
                (c, s, ((12.0 * along) / nf).sqrt() / SCALE, ((12.0 * across) / nf).sqrt() / SCALE)
            };
            let (mut c, mut s, mut length, mut span) = fit(nf, x, z, xx, xz, zz);
            // Combine nearly square halves across a refuge for orientation
            // only. Clip the actual bars against the original mask.
            if span >= 2.5 && length <= 5.6 && length < span * 1.42 {
                let pair = halves.iter().position(|h| {
                    let d = (h.x / h.n - x / nf).hypot(h.z / h.n - z / nf) / SCALE;
                    (h.size - span).abs() < 1.0 && d >= h.size.max(span) && d <= (span + h.size) / 2.0 + 3.0
                });
                let Some(i) = pair else {
                    halves.push(Half { n: nf, x, z, xx, xz, zz, size: span });
                    continue;
                };
                let h = halves.remove(i);
                nf += h.n;
                x += h.x;
                z += h.z;
                (c, s, length, span) = fit(nf, x, z, xx + h.xx, xz + h.xz, zz + h.zz);
            }
            if !((1.8..=6.0).contains(&span) && length >= (span * 1.42).max(5.0) && length <= 30.0 && nf >= length * span * 5.0) {
                continue;
            }
            let (cx, cz) = (x / nf, z / nf);
            // A projected stop line can fall inside a noisy mask. Keep its
            // recorded position and shorten just the intersecting stripes.
            let borders: Vec<&Line> = lines
                .iter()
                .filter(|l| {
                    l.dash == 0.0
                        && (l.dx * c + l.dz * s).abs() > 0.8
                        && ((l.z - (cz - ROW) / SCALE) * c - (l.x - (cx - COL) / SCALE) * s).abs() < 3.0
                })
                .collect();
            let stripes = length.floor() as i32;
            let mut bars: Vec<Bar> = vec![];
            for j in 0..stripes {
                let d = j as f64 - (stripes - 1) as f64 / 2.0;
                // The fitted rectangle can span a refuge, an unmarked gap or a
                // tapered corner. Stop each stripe at the observed mask boundary.
                let (u, v) = (cx + c * d * SCALE, cz + s * d * SCALE);
                let h = HALF_STRIPE * SCALE;
                let filled = |r: f64| {
                    supported(u - s * r, v + c * r)
                        && supported(u - s * r + c * h, v + c * r + s * h)
                        && supported(u - s * r - c * h, v + c * r - s * h)
                };
                if !filled(0.0) {
                    continue;
                }
                let limit = 2f64.min(span * 0.44) * SCALE;
                let (mut lo, mut hi) = (0.0f64, 0.0f64);
                while lo - 0.5 >= -limit && filled(lo - 0.5) {
                    lo -= 0.5;
                }
                while hi + 0.5 <= limit && filled(hi + 0.5) {
                    hi += 0.5;
                }
                for line in &borders {
                    let rx = line.x - (u - COL) / SCALE;
                    let rz = line.z - (v - ROW) / SCALE;
                    let start = rx * c + rz * s;
                    let dot = line.dx * c + line.dz * s;
                    let end = start + line.length * dot;
                    if start.min(end) > HALF_STRIPE || start.max(end) < -HALF_STRIPE {
                        continue;
                    }
                    let t = line.length.min(0f64.max(-start / dot));
                    let distance = (rz + t * line.dz) * c - (rx + t * line.dx) * s;
                    let margin = line.width / 2.0 + 0.12;
                    if distance < 0.0 {
                        lo = lo.max((distance + margin) * SCALE);
                    } else {
                        hi = hi.min((distance - margin) * SCALE);
                    }
                }
                if hi - lo >= 1.2 * SCALE {
                    bars.push(Bar { u, v, lo, hi, index: j });
                }
            }
            // Taper toward nearby clipped ends when a border drops out.
            // Only shorten paint, and never transfer a limit across a refuge.
            let trim = |bars: &mut [Bar], i: usize, j: usize| {
                if (bars[i].index - bars[j].index).abs() != 1 {
                    return;
                }
                let (blo, bhi) = (bars[j].lo, bars[j].hi);
                bars[i].lo = bars[i].lo.max(blo - 0.15 * SCALE);
                bars[i].hi = bars[i].hi.min(bhi + 0.15 * SCALE);
            };
            for i in 1..bars.len() {
                trim(&mut bars, i, i - 1);
            }
            for i in (0..bars.len().saturating_sub(1)).rev() {
                trim(&mut bars, i, i + 1);
            }
            for b in &bars {
                if b.hi - b.lo < 1.2 * SCALE {
                    continue;
                }
                let center = (b.hi + b.lo) / 2.0;
                out.push(Stripe {
                    x: (b.u - COL - s * center) / SCALE,
                    z: (b.v - ROW + c * center) / SCALE,
                    c,
                    s,
                    span: (b.hi - b.lo) / SCALE,
                });
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Paints a filled rectangle of raster cells.
    fn blob(mask: &mut [u8], u: std::ops::Range<usize>, v: std::ops::Range<usize>) {
        for row in v {
            for col in u.clone() {
                mask[row * WIDTH + col] = 200;
            }
        }
    }

    #[test]
    fn stripes_a_crossing_across_the_street() {
        // 9 m across (x), 3 m along the road (z), 20 m ahead.
        let mut mask = vec![0u8; COUNT];
        let v0 = (ROW - 21.5 * SCALE) as usize;
        blob(&mut mask, 114..141, v0..v0 + 9);
        let s = Crossings::default().stripes(&mask, &[]);
        assert_eq!(s.len(), 8);
        for st in &s {
            // Long axis along x: bars run along z.
            assert!((st.c.abs() - 1.0).abs() < 1e-9);
            assert!(st.span > 2.2 && st.span < 3.1, "{}", st.span);
            assert!((st.z + 20.0).abs() < 0.6);
        }
        // Noise and blobs that aren't elongated draw nothing.
        let mut square = vec![0u8; COUNT];
        blob(&mut square, 100..124, v0..v0 + 24);
        assert!(Crossings::default().stripes(&square, &[]).is_empty());
    }

    #[test]
    fn aligns_square_halves_without_painting_the_refuge() {
        let mut mask = vec![0; COUNT];
        blob(&mut mask, 112..124, 260..272);
        blob(&mut mask, 131..143, 260..272);
        let bars = Crossings::default().stripes(&mask, &[]);
        assert!(bars.iter().any(|b| b.x < -2.0));
        assert!(bars.iter().any(|b| b.x > 2.0));
        assert!(bars.iter().all(|b| b.x.abs() > 1.0 && (b.c - 1.0).abs() < 1e-6));
    }

    #[test]
    fn a_stop_line_shortens_the_bars_it_crosses() {
        let mut mask = vec![0u8; COUNT];
        let v0 = (ROW - 21.5 * SCALE) as usize;
        blob(&mut mask, 114..141, v0..v0 + 9);
        // A solid line across the street at z = -19.4 (inside the blob's far half).
        let stop = Line { x: -5.0, z: -19.4, dx: 1.0, dz: 0.0, length: 10.0, width: 0.3, dash: 0.0, gap: 0.0, yellow: false };
        let s = Crossings::default().stripes(&mask, &[stop]);
        assert!(!s.is_empty());
        for st in &s {
            let near = st.z + st.span / 2.0;
            assert!(near <= -19.4 - 0.27 + 1e-9, "{near}");
        }
    }
}
