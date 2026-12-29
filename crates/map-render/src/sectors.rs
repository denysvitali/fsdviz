//! Split dense, opaque index buffers into short runs that can be skipped
//! as a whole. The shader still handles partially covered coarse tiles.
//! Keep translucent surfaces in their original drawing order.
use crate::batch::Site;
use crate::pack::{Vertex, DEEP, WEST};
use crate::view::Frustum;
use glam::Vec3;
use std::ops::Range;

#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
#[repr(C)]
pub(crate) struct Sector {
    start: u32,
    end: u32,
    centre: [f32; 3],
    half: [f32; 3],
    /// On an overview tile a finer one may have taken its place.
    hide: u32,
}

// All three coordinates are relative to the site. A projected tile is
// bilinear, so the bounds of the eight corners enclose the interior too.
fn sector(site: &Site, start: u32, end: u32, hide: u32, bounds: [[i32; 3]; 2]) -> Sector {
    let mut lo = Vec3::splat(f32::MAX);
    let mut hi = Vec3::splat(f32::MIN);
    for i in 0..8usize {
        let p = site.relative(std::array::from_fn(|k| bounds[i >> k & 1][k]));
        lo = lo.min(p);
        hi = hi.max(p);
    }
    // Leave a margin for rounding in a different view's coordinates.
    Sector { start, end, hide, centre: lo.midpoint(hi).to_array(), half: (0.5 * (hi - lo) + Vec3::splat(0.35)).to_array() }
}

fn position([x, y, ..]: Vertex) -> [i32; 3] {
    [((x & 0xfffff) as i32) - WEST, ((y & 0xfffff) as i32) - WEST, ((x >> 20) | ((y >> 20) << 12)) as i32 - DEEP]
}

// Group neighbouring cells in Morton order. Visible ones will mostly
// be consecutive and can then share one draw, even across layer cuts.
fn order(part: u32) -> usize {
    ((part & 9) | ((part >> 1) & 2) | ((part << 1) & 4)) as usize
}

pub(crate) fn partition(site: &Site, vertices: &[Vertex], indices: &mut [u32], layers: [u32; 3]) -> Vec<Sector> {
    let mut out = vec![];
    let mut last = 0;
    let mut tmp = vec![];
    let mut cells = vec![];
    for end in layers {
        let start = last;
        last = end;
        // Avoid extra draws for small meshes.
        if end - start < 3 * 4096 { continue; }
        let src = &mut indices[start as usize..end as usize];
        let mut counts = [0usize; 16];
        let mut bounds = [[[i32::MAX; 3], [i32::MIN; 3]]; 16];
        cells.clear();
        for tri in src.chunks_exact(3) {
            let [a, b, c] = [0, 1, 2].map(|i| vertices[tri[i] as usize]);
            let points = [a, b, c].map(position);
            // Use the *owner* on an overview tile even when a roof or
            // part of a landmark lies well outside its sixteenth.
            let part = if site.coarse { (a[2] >> 25) & 15 } else {
                let at = |axis: usize| {
                    let sum = points[0][axis] + points[1][axis] + points[2][axis];
                    ((sum / 3) >> 14).clamp(0, 3) as u32
                };
                at(0) + 4 * at(1)
            };
            let cell = order(part);
            let [lo, hi] = &mut bounds[cell];
            for p in points {
                for k in 0..3 {
                    lo[k] = lo[k].min(p[k]);
                    hi[k] = hi[k].max(p[k]);
                }
            }
            cells.push(cell as u8);
            counts[cell] += 3;
        }
        // Stable counting sort: one temporary index, no duplicate vertices.
        tmp.resize(src.len(), 0);
        let mut offset = 0;
        for (i, n) in counts.iter_mut().enumerate() {
            let to = offset + *n;
            if to > offset {
                let hide = if site.coarse { 1 << order(i as u32) } else { 0 };
                out.push(sector(site, start + offset as u32, start + to as u32, hide, bounds[i]));
            }
            *n = offset;
            offset = to;
        }
        for (tri, &cell) in src.chunks_exact(3).zip(&cells) {
            let i = &mut counts[cell as usize];
            tmp[*i..*i + 3].copy_from_slice(tri);
            *i += 3;
        }
        src.copy_from_slice(&tmp);
    }
    out
}

pub(crate) fn valid(sectors: &[Sector], opaque: u32) -> bool {
    sectors.len() <= 48 && sectors.iter().all(|s| s.start < s.end && s.end <= opaque && s.start.is_multiple_of(3) && s.end.is_multiple_of(3))
        && sectors.windows(2).all(|w| w[0].end <= w[1].start)
}

pub(crate) fn culled(sectors: &[Sector], frustum: &Frustum, hidden: u16) -> u64 {
    let mut skip = 0;
    for (i, s) in sectors.iter().enumerate() {
        if s.hide & u32::from(hidden) != 0 || !frustum.bounds(Vec3::from_array(s.centre), Vec3::from_array(s.half)) {
            skip |= 1 << i;
        }
    }
    skip
}

/// Cut out the skipped spans, leaving each visible run as one draw.
/// Many small tiles and the entire translucent layer have no sectors.
pub(crate) fn ranges(sectors: &[Sector], mut skip: u64, mut range: Range<u32>, mut draw: impl FnMut(Range<u32>)) {
    while skip != 0 {
        let s = &sectors[skip.trailing_zeros() as usize];
        if s.start >= range.end { break; }
        if s.start > range.start { draw(range.start..s.start); }
        range.start = range.start.max(s.end);
        skip &= skip - 1;
    }
    if !range.is_empty() { draw(range); }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Mat4;
    use map_format::geo::TileId;

    #[test]
    fn a_building_extending_beyond_its_owner_is_hidden_only_with_its_owner() {
        let site = Site::new(TileId::new(14, 8580, 5730).unwrap(), 400.);
        let mut vertices = vec![];
        let mut indices = vec![];
        let mut parts = 0;
        for i in 0..4096 {
            let part = i % 16;
            let p = 65536 - (part * 4096);
            for x in [p, p + 256, p + 384] {
                let x = (WEST + x) as u32;
                let y = (WEST + 32768) as u32;
                indices.push(vertices.len() as u32);
                vertices.push([x, y | ((DEEP as u32 >> 12) << 20), (part as u32) << 25, 0, 0]);
            }
            parts |= 1 << part;
        }
        let end = indices.len() as u32;
        let sectors = partition(&site, &vertices, &mut indices, [end; 3]);
        assert!(valid(&sectors, end));
        assert_eq!(sectors.len(), 16);
        let entire = Frustum::new(Mat4::from_scale(Vec3::splat(0.0001)));
        assert_eq!(culled(&sectors, &entire, 0), 0);
        assert_eq!(culled(&sectors, &entire, parts), 65535);
        let mut drawn = vec![];
        ranges(&sectors, culled(&sectors, &entire, parts ^ 4), 0..end, |r| drawn.extend(r));
        assert_eq!(drawn.len(), 4096 / 16 * 3);
        for i in drawn { assert_eq!(vertices[indices[i as usize] as usize][2] >> 25, 2); }
        for t in indices.chunks_exact(3) { assert_eq!(t, [t[0], t[0] + 1, t[0] + 2]); }
        indices.sort_unstable();
        assert!(indices.into_iter().eq(0..end));
    }

    #[test]
    fn every_combination_of_hidden_spans_keeps_gaps_and_neighbouring_layers() {
        let spans = [(3, 6), (6, 12), (18, 24), (24, 27)];
        let sectors = spans.map(|(start, end)| Sector { start, end, ..bytemuck::Zeroable::zeroed() });
        for mask in 0..16 {
            for target in [0..30, 0..3, 3..12, 9..18, 15..21, 27..30] {
                let mut got = vec![];
                ranges(&sectors, mask, target.clone(), |r| got.extend(r));
                let want = target.filter(|j| spans.iter().enumerate().all(|(i, &(a, b))| mask & (1 << i) == 0 || !(a..b).contains(j)));
                assert!(got.into_iter().eq(want));
            }
        }
    }
}
