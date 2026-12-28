//! Reading paint off an aerial photo. Everything here works on small patches
//! aligned with the road, sampled every 10 cm whatever the photo's resolution,
//! and returns nothing rather than a guess.
pub mod arrow;
pub mod grid;
pub mod ridges;
pub mod stop;
pub mod zebra;

#[cfg(test)]
mod tests;

use crate::track::Spot;
use grid::Grid;
use map_core::Photo;

/// Metres between a patch's samples.
pub const STEP: f64 = 0.1;

/// Colours of a piece of road, 0 to 255. Rows run along the road and columns
/// to the left, around the middle. Black where the photo has no image.
#[derive(Clone)]
pub struct Patch {
    pub rows: usize,
    pub cols: usize,
    pub rgb: Vec<[f32; 3]>,
}

/// `values` around a middle of 0.
pub fn metres(index: usize, count: usize) -> f64 {
    (index as f64 - (count - 1) as f64 / 2.) * STEP
}

impl Patch {
    /// `reach` metres each way, along and to the left.
    pub fn sample(reach: [f64; 2], colour: impl Fn(f64, f64) -> Option<[f32; 3]>) -> Self {
        let [rows, cols] = reach.map(|r| 2 * (r / STEP).round() as usize + 1);
        let rgb = (0..rows * cols).map(|i| colour(metres(i / cols, rows), metres(i % cols, cols)).unwrap_or_default()).collect();
        Self { rows, cols, rgb }
    }

    pub fn of(photo: &Photo, spot: Spot, reach: [f64; 2]) -> Self {
        Self::sample(reach, |along, left| photo.at(spot.point(along, left)))
    }

    /// The share of samples with an image.
    pub fn known(&self) -> f64 {
        self.rgb.iter().filter(|c| **c != [0.; 3]).count() as f64 / self.rgb.len().max(1) as f64
    }

    pub fn map(&self, f: impl Fn([f32; 3]) -> f32) -> Grid {
        Grid { rows: self.rows, cols: self.cols, v: self.rgb.iter().map(|&c| f(c)).collect() }
    }
}
