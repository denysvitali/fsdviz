//! Pavement of the laid road, as a tile of distances around the car. Every
//! band of the path has its own tile. The next one is made while the car is
//! still on the last, a little per frame.
use super::kerb::{eased, GRID};
use super::{to_plane, Laid, BAND};
use crate::analysis::pose::PoseSample;
use crate::analysis::terrain::{COL, COUNT, HEIGHT, ROW, SCALE, WIDTH};
use std::rc::Rc;

/// Bands that shape a tile, from its own.
const REACH: std::ops::RangeInclusive<i64> = -4..=11;
/// The kerb is worked out every few texels, some rows per step.
const BLOCK: usize = 4;
const ACROSS: usize = WIDTH / BLOCK + 2;
const DOWN: usize = HEIGHT / BLOCK + 1;
const ROWS: usize = 14;
const STEPS: usize = DOWN.div_ceil(ROWS) + 1;

/// What a tile is made from: equal recipes give equal tiles.
#[derive(Clone, PartialEq)]
struct Recipe {
    /// First pose of the stretch, and band.
    place: (usize, i64),
    ends: [i64; 2],
    /// Ids of the bands in reach, 0 while one is missing.
    bands: Vec<u32>,
}

impl Recipe {
    fn whole(&self) -> bool {
        !self.bands.contains(&0)
    }
}

pub struct Tile {
    recipe: Recipe,
    /// The frame the texels are in.
    pub origin: PoseSample,
    /// Distance to the kerb as in street_map/seen.rs, in both channels.
    pub pixels: Rc<Vec<u8>>,
}

struct Job {
    tile: Tile,
    /// Kerbs to the left and right from metre `start` on.
    kerbs: [Vec<f64>; 2],
    start: f64,
    /// Metres past the kerb at the corners of the blocks.
    past: Vec<f32>,
    step: usize,
}

#[derive(Default)]
pub struct Tiles {
    shown: Option<Tile>,
    next: Option<Job>,
    /// Tiles that had to be finished within a frame.
    #[cfg(test)]
    pub rushed: usize,
}

impl Laid {
    fn recipe(&self, index: i64) -> Option<Recipe> {
        let ends = [self.ends[0].max(index + REACH.start()), self.ends[1].min(index + REACH.end())];
        let bands = (ends[0]..=ends[1]).map(|k| self.band(k).map_or(0, |b| b.id)).collect();
        Some(Recipe { place: (self.span?.first, index), ends, bands })
    }
}

impl Tiles {
    /// The tile for `pose`. Works on the next one if the frame is `idle`.
    /// Also returns whether more work is left.
    pub fn follow(&mut self, laid: &Laid, pose: &PoseSample, idle: bool) -> Option<(&Tile, bool)> {
        let index = laid.under(pose)?;
        let want = laid.recipe(index)?;
        if self.shown.as_ref().is_none_or(|t| t.recipe != want) {
            // An older version stays until the new one is done.
            let outdated = self.shown.as_ref().is_some_and(|t| t.recipe.place == want.place);
            let coming = self.next.as_ref().is_some_and(|j| j.tile.recipe == want);
            if !outdated && !coming {
                self.next = Some(Job::new(laid, want.clone())?);
            }
            if let Some(job) = self.next.as_mut().filter(|j| !outdated && !j.done()) {
                #[cfg(test)]
                { self.rushed += 1; }
                while !job.done() {
                    job.step(laid);
                }
            }
            if let Some(job) = self.next.take_if(|j| j.done() && j.tile.recipe == want) {
                self.shown = Some(job.tile);
            }
        }
        let current = self.shown.as_ref().is_some_and(|t| t.recipe == want);
        let target = if current { laid.recipe(index + 1).filter(|_| index < laid.ends[1]) } else { Some(want) }.filter(Recipe::whole);
        if self.next.as_ref().is_none_or(|j| Some(&j.tile.recipe) != target.as_ref()) {
            self.next = target.and_then(|t| Job::new(laid, t));
        }
        if let Some(job) = self.next.as_mut().filter(|j| idle && !j.done()) {
            job.step(laid);
        }
        let left = self.next.as_ref().is_some_and(|j| !j.done());
        self.shown.as_ref().map(|t| (t, left || !current))
    }
}

impl Job {
    fn new(laid: &Laid, recipe: Recipe) -> Option<Self> {
        let origin = laid.band(recipe.place.1)?.origin;
        // A band that is still missing has the width of the last before it.
        let mut raw = [vec![], vec![]];
        let mut last = laid.band(recipe.place.1)?.width[0];
        for k in recipe.ends[0]..=recipe.ends[1] {
            let widths = laid.band(k).map_or([last; (BAND / GRID) as usize], |b| b.width);
            for (side, raw) in raw.iter_mut().enumerate() {
                raw.extend(widths.iter().map(|w| w[side]));
            }
            last = widths[widths.len() - 1];
        }
        let start = recipe.ends[0] as f64 * BAND;
        Some(Self {
            tile: Tile { recipe, origin, pixels: Rc::default() },
            kerbs: raw.map(|r| eased(&r)),
            start,
            past: vec![0.0; ACROSS * DOWN],
            step: 0,
        })
    }

    fn done(&self) -> bool {
        self.step == STEPS
    }

    fn step(&mut self, laid: &Laid) {
        let rows = self.step * ROWS..((self.step + 1) * ROWS).min(DOWN);
        self.step += 1;
        if self.done() {
            return self.fill();
        }
        let origin = &self.tile.origin;
        let Some(band) = laid.band(self.tile.recipe.place.1) else { return };
        for j in rows {
            for i in 0..ACROSS {
                let at = [((i * BLOCK) as f64 - COL) / SCALE, ((j * BLOCK) as f64 - ROW) / SCALE];
                let p = band.track.locate(to_plane(origin, at));
                let kerb = &self.kerbs[usize::from(p.right)];
                let s = ((p.at - self.start) / GRID - 0.5).clamp(0.0, (kerb.len() - 1) as f64);
                let (k, t) = (s as usize, s.fract());
                let width = kerb[k] + (kerb[(k + 1).min(kerb.len() - 1)] - kerb[k]) * t;
                self.past[j * ACROSS + i] = (p.off - width) as f32;
            }
        }
    }

    fn fill(&mut self) {
        let mut pixels = vec![0; 4 * COUNT];
        for (n, pixel) in pixels.chunks_exact_mut(4).enumerate() {
            let (i, j) = (n % WIDTH, n / WIDTH);
            let (x, y) = ((i % BLOCK) as f32 / BLOCK as f32, (j % BLOCK) as f32 / BLOCK as f32);
            let c = j / BLOCK * ACROSS + i / BLOCK;
            let row = |c: usize| self.past[c] + (self.past[c + 1] - self.past[c]) * x;
            let past = row(c) + (row((c + ACROSS).min(self.past.len() - ACROSS + i / BLOCK)) - row(c)) * y;
            let v = (127.5 - past * (127.5 / 4.0)).round().clamp(0.0, 255.0) as u8;
            (pixel[0], pixel[1]) = (v, v);
        }
        self.tile.pixels = Rc::new(pixels);
    }
}
