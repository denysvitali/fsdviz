//! Shifting square rasters by whole cells, for maps that follow the car in steps.

/// The overlap that survives a shift by (`dx`, `dz`) cells, in the shifted
/// raster's coordinates: columns `left..right`, rows `top..bottom`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TerrainWindow {
    pub left: usize,
    pub right: usize,
    pub top: usize,
    pub bottom: usize,
    offset: isize,
}

/// `None` when the shift isn't whole cells or nothing overlaps.
pub fn terrain_window(size: usize, dx: f64, dz: f64) -> Option<TerrainWindow> {
    let n = size as f64;
    let (left, right) = (0f64.max(-dx), n.min(n - dx));
    let (top, bottom) = (0f64.max(-dz), n.min(n - dz));
    if dx.fract() != 0.0 || dz.fract() != 0.0 || left >= right || top >= bottom {
        return None;
    }
    Some(TerrainWindow {
        left: left as usize,
        right: right as usize,
        top: top as usize,
        bottom: bottom as usize,
        offset: dx as isize + dz as isize * size as isize,
    })
}

impl TerrainWindow {
    /// Moves interleaved `data` (`channels` values per cell) in place. Rows
    /// wrap: the caller must refill everything outside the overlap.
    pub fn shift<T: Copy>(&self, data: &mut [T], channels: usize) {
        let k = self.offset.unsigned_abs() * channels;
        if self.offset > 0 {
            data.copy_within(k.., 0);
        } else if k > 0 {
            data.copy_within(..data.len() - k, k);
        }
    }

    /// Refills every cell of a `size`² raster outside the overlap.
    pub fn clear_outside<T: Copy>(&self, data: &mut [T], size: usize, value: T) {
        for (j, row) in data.chunks_exact_mut(size).enumerate() {
            if j < self.top || j >= self.bottom {
                row.fill(value);
            } else {
                row[..self.left].fill(value);
                row[self.right..].fill(value);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keeps_the_overlap_after_a_whole_cell_shift() {
        let size = 4;
        let mut data: Vec<u16> = (0..16).collect();
        // Move the window one cell right and one down: old (1, 1) lands on (0, 0).
        let w = terrain_window(size, 1.0, 1.0).unwrap();
        assert_eq!((w.left, w.right, w.top, w.bottom), (0, 3, 0, 3));
        w.shift(&mut data, 1);
        w.clear_outside(&mut data, size, 99);
        assert_eq!(&data[..4], &[5, 6, 7, 99]);
        assert_eq!(&data[12..], &[99; 4]);
        let mut back: Vec<u8> = (0..32).collect();
        let w = terrain_window(size, -1.0, 0.0).unwrap();
        w.shift(&mut back, 2);
        assert_eq!(&back[2..4], &[0, 1]);
        assert!(terrain_window(size, 0.5, 0.0).is_none());
        assert!(terrain_window(size, 4.0, 0.0).is_none());
    }
}
