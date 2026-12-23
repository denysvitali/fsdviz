//! Roof shapes from footprints: rectangles, rectilinear outlines split
//! into wings (L, T and U plans) and slopes around city blocks. Pure 2D.
use super::{area, segment_distance, winds};
use glam::Vec2;

/// Outlines past this keep a flat roof, so planning one stays cheap.
const MAX_CORNERS: usize = 48;
const MAX_WINGS: usize = 4;
/// Corners closer than this to their neighbours' line don't shape a roof.
const JOG: f32 = 0.3;
/// A wing across another's end is at least this share as wide. Its ridge is
/// as high, so a shallow strip would get a roof as steep as a wall.
const CROSSING: f32 = 0.6;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum End {
    Gable,
    Hip,
    /// Ends inside another wing.
    Open,
}

/// The height of a wing's ridge against that of the earlier wing it meets.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Joint {
    Free,
    /// Leans on it: no higher, or its open end would show.
    Under(usize),
    /// The other's ridge ends in this one: level.
    Level(usize),
}

/// Counterclockwise. The ridge runs from the middle of side 0–1 (`ends[0]`)
/// to the middle of side 2–3.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wing {
    pub quad: [Vec2; 4],
    pub ends: [End; 2],
    pub joint: Joint,
}

impl Wing {
    pub fn width(&self) -> f32 {
        let [a, b, c, d] = self.quad;
        (a.distance(b) + c.distance(d)) * 0.5
    }

    pub fn ridge(&self) -> [Vec2; 2] {
        let [a, b, c, d] = self.quad;
        [(a + b) * 0.5, (c + d) * 0.5]
    }
}

/// The outline without jogs, for its shape only.
fn simplify(ring: &[[f32; 2]]) -> Vec<Vec2> {
    let mut out: Vec<Vec2> = ring.iter().map(|&p| p.into()).collect();
    for _ in 0..2 {
        let mut i = 0;
        while i < out.len() && out.len() > 4 {
            let n = out.len();
            let (a, b, c) = (out[(i + n - 1) % n], out[i], out[(i + 1) % n]);
            if segment_distance(b.into(), a.into(), c.into()) < JOG {
                out.remove(i);
            }
            i += 1;
        }
    }
    out
}

/// Roof wings covering the outline, the widest-spanning first. None when
/// no arrangement of ridges fits it.
pub fn wings(ring: &[[f32; 2]], end: End) -> Option<Vec<Wing>> {
    if ring.len() > MAX_CORNERS {
        return None;
    }
    let outline = simplify(ring);
    if outline.len() == 4 {
        if let Some(quad) = quad(&outline) {
            return Some(vec![Wing { quad, ends: [end; 2], joint: Joint::Free }]);
        }
    }
    rectilinear(&outline, end).or_else(|| {
        let quad = bounding(&outline)?;
        Some(vec![Wing { quad, ends: [end; 2], joint: Joint::Free }])
    })
}

fn quad(p: &[Vec2]) -> Option<[Vec2; 4]> {
    let side = |i: usize| p[(i + 1) % 4] - p[i % 4];
    for i in 0..4 {
        let (a, b) = (side(i), side(i + 1));
        let cos = a.normalize_or_zero().dot(b.normalize_or_zero());
        let (len, facing) = (a.length(), side(i + 2).length());
        if a.perp_dot(b) <= 0. || cos.abs() > 0.45 || len.min(facing) < 0.6 * len.max(facing) || len < 1.5 {
            return None;
        }
    }
    let start = usize::from(side(0).length() + side(2).length() > side(1).length() + side(3).length());
    Some([0, 1, 2, 3].map(|i| p[(start + i) % 4]))
}

/// Small irregular houses: the tightest box, if they nearly fill it.
fn bounding(p: &[Vec2]) -> Option<[Vec2; 4]> {
    tightest(p, 16.).filter(|b| b.0 >= 0.8).map(|b| b.1)
}

/// The tightest box around an outline that is at most `narrow` metres wide,
/// from one end like [`Wing::quad`], and how much of it the outline fills.
pub fn tightest(p: &[Vec2], narrow: f32) -> Option<(f32, [Vec2; 4])> {
    let mut best: Option<(f32, [Vec2; 4])> = None;
    for i in 0..p.len() {
        let Some(x) = (p[(i + 1) % p.len()] - p[i]).try_normalize() else { continue };
        let (mut lo, mut hi) = (Vec2::MAX, Vec2::MIN);
        for q in p {
            let at = Vec2::new(q.dot(x), q.dot(x.perp()));
            (lo, hi) = (lo.min(at), hi.max(at));
        }
        let size = hi - lo;
        if best.is_none_or(|b| size.x * size.y < b.0) && size.min_element() <= narrow {
            best = Some((size.x * size.y, Rect { lo, hi }.quad(usize::from(size.y > size.x), x)));
        }
    }
    let (size, quad) = best?;
    let points: Vec<[f32; 2]> = p.iter().map(|&q| q.into()).collect();
    Some((area(&points) as f32 / size, quad))
}

#[derive(Clone, Copy, Debug)]
struct Rect {
    lo: Vec2,
    hi: Vec2,
}

impl Rect {
    fn size(&self) -> Vec2 {
        self.hi - self.lo
    }

    /// Back from axes along `x`, with the ridge along axis `along`.
    fn quad(&self, along: usize, x: Vec2) -> [Vec2; 4] {
        let (l, h) = (self.lo, self.hi);
        let corners = if along == 0 { [(l.x, h.y), (l.x, l.y), (h.x, l.y), (h.x, h.y)] } else { [(l.x, l.y), (h.x, l.y), (h.x, h.y), (l.x, h.y)] };
        corners.map(|(u, v)| x * u + x.perp() * v)
    }
}

/// Distinct coordinates, walls within 0.7 m sharing one.
fn lines(mut values: Vec<f32>) -> Vec<f32> {
    values.sort_by(f32::total_cmp);
    let mut out: Vec<f32> = Vec::new();
    for v in values {
        if out.last().is_none_or(|l| v - l > 0.7) {
            out.push(v);
        }
    }
    out
}

struct Placed {
    /// As cut from the outline, then as roofed (reaching into neighbours).
    rect: Rect,
    roof: Rect,
    along: usize,
    ends: [End; 2],
    joint: Joint,
}

fn rectilinear(outline: &[Vec2], end: End) -> Option<Vec<Wing>> {
    let n = outline.len();
    if !(4..=14).contains(&n) {
        return None;
    }
    let edge = |i: usize| outline[(i + 1) % n] - outline[i];
    let x = (0..n).map(edge).max_by(|a, b| a.length_squared().total_cmp(&b.length_squared()))?.try_normalize()?;
    let mut points = Vec::with_capacity(n);
    for (i, p) in outline.iter().enumerate() {
        let e = Vec2::new(edge(i).dot(x), edge(i).perp_dot(x)).abs();
        if e.min_element() > (0.12 * e.length()).max(0.5) {
            return None;
        }
        points.push([p.dot(x), p.dot(x.perp())]);
    }
    let rects = split(&points)?;
    let mut placed: Vec<Placed> = Vec::with_capacity(rects.len());
    for rect in rects {
        place(&mut placed, rect, end)?;
    }
    Some(placed.iter().map(|p| Wing { quad: p.roof.quad(p.along, x), ends: p.ends, joint: p.joint }).collect())
}

/// Cuts the outline into rectangles, each the largest uncovered one.
fn split(points: &[[f32; 2]]) -> Option<Vec<Rect>> {
    let xs = lines(points.iter().map(|p| p[0]).collect());
    let ys = lines(points.iter().map(|p| p[1]).collect());
    let (w, h) = (xs.len() - 1, ys.len() - 1);
    // At most 14 corners make 7 lines each way: 441 candidates of 36 cells.
    if w == 0 || h == 0 || w > 6 || h > 6 {
        return None;
    }
    let mut open = vec![false; w * h];
    let mut total = 0.;
    for j in 0..h {
        for i in 0..w {
            open[j * w + i] = winds(points, [(xs[i] + xs[i + 1]) * 0.5, (ys[j] + ys[j + 1]) * 0.5]);
            total += if open[j * w + i] { (xs[i + 1] - xs[i]) * (ys[j + 1] - ys[j]) } else { 0. };
        }
    }
    let exact = area(points) as f32;
    if (total - exact).abs() > 0.1 * exact {
        return None;
    }
    let mut rects = Vec::new();
    while open.contains(&true) {
        if rects.len() == MAX_WINGS {
            return None;
        }
        let mut best = (0., [0; 4]);
        for j0 in 0..h {
            for i0 in 0..w {
                let mut right = w;
                for j1 in j0..h {
                    let run = (i0..right).take_while(|i| open[j1 * w + i]).count();
                    if run == 0 {
                        break;
                    }
                    right = i0 + run;
                    let size = (xs[right] - xs[i0]) * (ys[j1 + 1] - ys[j0]);
                    if size > best.0 {
                        best = (size, [i0, j0, right, j1 + 1]);
                    }
                }
            }
        }
        let [i0, j0, i1, j1] = best.1;
        for j in j0..j1 {
            open[j * w + i0..j * w + i1].fill(false);
        }
        rects.push(Rect { lo: Vec2::new(xs[i0], ys[j0]), hi: Vec2::new(xs[i1], ys[j1]) });
    }
    Some(rects)
}

/// Joins a rectangle's ridge to the wing it leans on.
fn place(placed: &mut Vec<Placed>, rect: Rect, end: End) -> Option<()> {
    let size = rect.size();
    let longer = usize::from(size.y > size.x);
    if placed.is_empty() {
        placed.push(Placed { rect, roof: rect, along: longer, ends: [end; 2], joint: Joint::Free });
        return Some(());
    }
    // (shared length, wing, axis across the shared wall, beyond its high side)
    let mut joint: Option<(f32, usize, usize, bool)> = None;
    for (i, p) in placed.iter().enumerate() {
        for k in 0..2 {
            let shared = rect.hi[1 - k].min(p.rect.hi[1 - k]) - rect.lo[1 - k].max(p.rect.lo[1 - k]);
            for (gap, high) in [(rect.lo[k] - p.rect.hi[k], true), (p.rect.lo[k] - rect.hi[k], false)] {
                if gap.abs() < 0.01 && shared > 0.5 && joint.is_none_or(|j| shared > j.0) {
                    joint = Some((shared, i, k, high));
                }
            }
        }
    }
    let (shared, i, k, high) = joint?;
    let parent = &mut placed[i];
    let mut wing = Placed { rect, roof: rect, along: k, ends: [end; 2], joint: Joint::Under(i) };
    let extend = |roof: &mut Rect, low: bool, to: f32| if low { roof.lo[k] = to } else { roof.hi[k] = to };
    let wide = parent.along == k && size[1 - k] > size[k];
    let crossing = wide && size[k] >= CROSSING * parent.rect.size()[1 - k];
    if !crossing && (wide || shared < 0.9 * size[1 - k]) {
        // A low roof of its own: a shallow strip, or one that runs on past
        // the house. Joined to its ridge it would hang in the air.
        wing.along = longer;
    } else if parent.along != k {
        // Into the side of the parent, up to its ridge.
        extend(&mut wing.roof, high, (parent.rect.lo[k] + parent.rect.hi[k]) * 0.5);
        wing.ends[usize::from(!high)] = End::Open;
    } else if crossing {
        // Across the parent's end: the parent runs into this one.
        wing.along = 1 - k;
        wing.joint = Joint::Level(i);
        extend(&mut parent.roof, !high, (rect.lo[k] + rect.hi[k]) * 0.5);
        parent.ends[usize::from(high)] = End::Open;
    } else {
        // In line with it, under its hip if it has one.
        let reach = if parent.ends[usize::from(high)] == End::Hip { parent.rect.size()[1 - k] * 0.5 } else { 0. };
        let to = if high { rect.lo[k] - reach } else { rect.hi[k] + reach };
        extend(&mut wing.roof, high, to);
        wing.ends[usize::from(!high)] = End::Open;
    }
    placed.push(wing);
    Some(())
}

/// Every ring moved `by` metres into the building. None where walls are too
/// close together for it.
pub fn inset(rings: &[&[[f32; 2]]], by: f32) -> Option<Vec<Vec<Vec2>>> {
    if rings.iter().map(|r| r.len()).sum::<usize>() > MAX_CORNERS {
        return None;
    }
    let mut out = Vec::with_capacity(rings.len());
    for ring in rings {
        let n = ring.len();
        let at = |i: usize| Vec2::from(ring[i % n]);
        let mut moved = Vec::with_capacity(n);
        for i in 0..n {
            let (a, b) = ((at(i) - at(i + n - 1)).try_normalize()?.perp(), (at(i + 1) - at(i)).try_normalize()?.perp());
            let spread = 1. + a.dot(b);
            if spread < 0.35 {
                return None;
            }
            moved.push(at(i) + (a + b) * (by / spread));
        }
        for i in 0..n {
            if (moved[(i + 1) % n] - moved[i]).dot(at(i + 1) - at(i)) <= 0. {
                return None;
            }
        }
        out.push(moved);
    }
    // Clear of every other wall, both ways round.
    let clear = 0.9 * by;
    for (ring, moved) in rings.iter().zip(&out) {
        for (other, inner) in rings.iter().zip(&out) {
            for i in 0..other.len() {
                let j = (i + 1) % other.len();
                if moved.iter().any(|&p| segment_distance(p.into(), other[i], other[j]) < clear)
                    || ring.iter().any(|&p| segment_distance(p, inner[i].into(), inner[j].into()) < clear) {
                    return None;
                }
            }
        }
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn covered(wings: &[Wing], p: [f32; 2]) -> bool {
        wings.iter().any(|w| winds(&w.quad.map(|q| q.into()), p))
    }

    #[test]
    fn rectangles_ridge_along_their_length_despite_jogs() {
        let ring = [[0., 0.], [6., 0.], [6., 0.2], [14., 0.2], [14., 8.], [0., 8.]];
        let wings = wings(&ring, End::Gable).unwrap();
        assert_eq!(wings.len(), 1);
        let [p, q] = wings[0].ridge();
        assert!((q - p).normalize().dot(Vec2::X).abs() > 0.99 && (wings[0].width() - 8.).abs() < 0.3);
        assert!(wings[0].quad.iter().zip(wings[0].quad.iter().cycle().skip(1)).map(|(a, b)| a.perp_dot(*b)).sum::<f32>() > 0.);
    }

    #[test]
    fn wings_of_l_and_u_plans_cover_them_and_meet_at_the_ridge() {
        let l = [[0., 0.], [20., 0.], [20., 8.], [8., 8.], [8., 18.], [0., 18.]];
        let u = [[0., 0.], [24., 0.], [24., 15.], [17., 15.], [17., 8.], [7., 8.], [7., 15.], [0., 15.]];
        for (ring, count) in [(&l[..], 2), (&u[..], 3)] {
            // Turned, so nothing relies on the axes.
            let turned: Vec<[f32; 2]> = ring.iter().map(|&p| Vec2::from_angle(0.4).rotate(p.into()).into()).collect();
            let wings = wings(&turned, End::Hip).unwrap();
            assert_eq!(wings.len(), count);
            for x in 0..24 {
                for y in 0..18 {
                    let p = [x as f32 + 0.5, y as f32 + 0.5];
                    let q = Vec2::from_angle(0.4).rotate(p.into()).into();
                    assert!(!winds(ring, p) || covered(&wings, q), "{p:?}");
                }
            }
            for w in &wings[1..] {
                assert_eq!(w.ends.iter().filter(|e| **e == End::Open).count(), 1);
            }
        }
    }

    #[test]
    fn round_and_triangular_plans_have_no_wings() {
        let round: Vec<[f32; 2]> = (0..24).map(|i| (Vec2::from_angle(i as f32 * 0.2618) * 12.).into()).collect();
        assert!(wings(&round, End::Hip).is_none());
        assert!(wings(&[[0., 0.], [12., 0.], [0., 12.]], End::Hip).is_none());
    }

    #[test]
    fn insets_shrink_blocks_and_refuse_narrow_ones() {
        let outer = [[0., 0.], [30., 0.], [30., 30.], [0., 30.]];
        let yard = [[10., 10.], [10., 20.], [20., 20.], [20., 10.]];
        let rings = inset(&[&outer, &yard], 2.).unwrap();
        assert_eq!((rings[0][0], rings[1][0]), (Vec2::splat(2.), Vec2::splat(8.)));
        assert!(inset(&[&outer, &yard], 6.).is_none());
        assert!(inset(&[&[[0., 0.], [20., 0.], [20., 3.], [0., 3.]]], 2.).is_none());
    }
}
