//! Pavement of the laid road, as a tile of distances around the car. Every
//! band of the path has its own tile. The next one is made while the car is
//! still on the last, a little per frame.
use super::kerb::{eased, GRID, NARROW};
use super::lined::POINTS;
use super::trunks::{rows, Trunk};
use super::{to_plane, to_scene, Laid, BAND};
use crate::analysis::barriers::outline::Lip;
use crate::analysis::pose::PoseSample;
use crate::analysis::terrain::{COL, COUNT, HEIGHT, ROW, SCALE, WIDTH};
use crate::analysis::world::DRIVEN_HALF_WIDTH;
use crate::render::layers::barriers::verge::footing;
use crate::render::layers::street_map::seen::Hull;
use std::rc::Rc;

/// Bands that shape a tile, from its own.
const REACH: std::ops::RangeInclusive<i64> = -4..=11;
/// Those with paint on it. The others only contribute to the smoothed
/// widths and may be waiting for a neighbour.
const INKED: std::ops::RangeInclusive<i64> = -2..=9;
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
    bands: Vec<(u32, bool)>,
}

impl Recipe {
    fn whole(&self) -> bool {
        self.bands.iter().all(|&(id, ready)| id != 0 && ready)
    }
}

pub struct Tile {
    recipe: Recipe,
    /// The frame the texels are in.
    pub origin: PoseSample,
    /// Distance to the kerb as in street_map/seen.rs in red, what lines that
    /// kerb (barriers/verge.rs `footing`) in green, paint in blue and the
    /// distance to the edge of paved ground beside the road in alpha.
    pub pixels: Rc<Vec<u8>>,
    /// Vehicles beside the road.
    pub stood: Rc<Vec<Hull>>,
    /// Trees in rows along it.
    pub trunks: Rc<Vec<Trunk>>,
}

struct Job {
    tile: Tile,
    /// Kerbs to the left and right from metre `start` on.
    kerbs: [Vec<f64>; 2],
    start: f64,
    /// What lines them, from there on too.
    lined: [Vec<f32>; 2],
    /// Metres past the kerb and off the path at the corners of the blocks,
    /// and what lines the kerb there.
    past: Vec<[f32; 3]>,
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
        let bands = (ends[0]..=ends[1]).map(|k| {
            self.band(k).map_or((0, false), |b| (b.id, b.laid.is_some() || !INKED.contains(&(k - index))))
        }).collect();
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
        let (mut raw, mut least, mut lined) = ([vec![], vec![]], [vec![], vec![]], [vec![], vec![]]);
        let mut last = laid.band(recipe.place.1)?.width[0];
        for k in recipe.ends[0]..=recipe.ends[1] {
            let widths = laid.band(k).map_or([last; (BAND / GRID) as usize], |b| b.width);
            let laying = laid.band(k).filter(|_| INKED.contains(&(k - recipe.place.1))).and_then(|b| b.laid.as_ref());
            let reached = laying.map_or(NARROW, |l| l.width);
            for side in 0..2 {
                match laying {
                    Some(l) => lined[side].extend_from_slice(&l.lined.kerbs[side]),
                    None => lined[side].resize(lined[side].len() + POINTS, Lip::default()),
                }
                raw[side].extend(widths.iter().map(|w| w[side]));
                least[side].extend(reached.iter().map(|w| w[side]));
            }
            last = widths[widths.len() - 1];
        }
        let start = recipe.ends[0] as f64 * BAND;
        Some(Self {
            tile: Tile { recipe, origin, pixels: Rc::default(), stood: Rc::default(), trunks: Rc::default() },
            kerbs: [0, 1].map(|side| eased(&raw[side], &least[side])),
            start,
            lined: lined.map(|line| footing(&line)),
            past: vec![[0.0; 3]; ACROSS * DOWN],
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
            return self.fill(laid);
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
                let lined = &self.lined[usize::from(p.right)];
                let foot = lined[(((p.at - self.start) * POINTS as f64 / BAND) as usize).min(lined.len() - 1)];
                self.past[j * ACROSS + i] = [(p.off - width) as f32, p.off as f32, foot];
            }
        }
    }

    fn fill(&mut self, laid: &Laid) {
        let past = |which: usize, n: usize| {
            let (i, j) = (n % WIDTH, n / WIDTH);
            let (x, y) = ((i % BLOCK) as f32 / BLOCK as f32, (j % BLOCK) as f32 / BLOCK as f32);
            let c = j / BLOCK * ACROSS + i / BLOCK;
            let row = |c: usize| self.past[c][which] + (self.past[c + 1][which] - self.past[c][which]) * x;
            row(c) + (row((c + ACROSS).min(self.past.len() - ACROSS + i / BLOCK)) - row(c)) * y
        };
        let level = |past: f32| (127.5 - past * (127.5 / 4.0)).round().clamp(0.0, 255.0) as u8;
        let mut pixels = vec![0; 4 * COUNT];
        for (n, pixel) in pixels.chunks_exact_mut(4).enumerate() {
            pixel[0] = level(past(0, n));
            // Nobody asks away from the kerb.
            if (1..255).contains(&pixel[0]) { pixel[1] = (255.0 * past(2, n)).round() as u8; }
        }
        // A kerb smoothed over several metres may cut a tight bend.
        // Mark a narrow minimum paved strip under the actual fitted ink.
        let (mut stood, mut posts) = (vec![], [vec![], vec![]]);
        for band in &laid.bands {
            if !INKED.contains(&(band.index - self.tile.recipe.place.1)) { continue; }
            stood.extend(band.beside.own().map(|s| s.hull(&self.tile.origin)));
            for bay in &band.bays {
                let [a, b] = bay.ends.map(|p| to_scene(&self.tile.origin, p));
                protect(&mut pixels, a, b, bay.half + 0.45);
            }
            let Some(lines) = &band.laid else { continue };
            for (all, own) in posts.iter_mut().zip(&lines.lined.posts) { all.extend_from_slice(own); }
            if let Some(court) = &lines.court { court.stamp(&self.tile.origin, &mut pixels); }
            let r = crate::analysis::pose::relative(Some(&band.origin), Some(&self.tile.origin));
            let mut last: Option<[[f64; 2]; 2]> = None;
            for line in &lines.strokes {
                if line.alpha[0].max(line.alpha[1]) < 0.5 { continue; }
                let dash = [line.a, line.b].map(|p| super::moved(&r, p));
                // The road goes on between two dashes of a line.
                let from = last.filter(|last| follows(*last, dash)).map_or(dash[0], |last| last[1]);
                protect(&mut pixels, from, dash[1], 0.7);
                last = Some(dash);
            }
            for bar in &lines.stripes {
                let [_, _, a, b] = bar.corners().map(|p| super::moved(&r, p));
                protect(&mut pixels, a, b, 0.9);
            }
        }
        // The lane driven stays road, however near the vehicles stand.
        for (n, pixel) in pixels.chunks_exact_mut(4).enumerate().filter(|(_, p)| p[3] > 0) {
            pixel[3] = pixel[3].min(level(DRIVEN_HALF_WIDTH as f32 - past(1, n)));
        }
        (self.tile.pixels, self.tile.stood) = (Rc::new(pixels), Rc::new(stood));
        self.tile.trunks = Rc::new(posts.into_iter().flat_map(rows).collect());
    }
}

/// Whether `b` is the next dash of the same line. A bend turns little from
/// one to the next.
fn follows(a: [[f64; 2]; 2], b: [[f64; 2]; 2]) -> bool {
    const GAP: f64 = 13.;
    let along = |p: [f64; 2], q: [f64; 2]| {
        let d = [q[0] - p[0], q[1] - p[1]];
        let length = d[0].hypot(d[1]);
        (d.map(|v| v / length.max(1e-9)), length)
    };
    let ((u, _), (v, gap), (w, _)) = (along(a[0], a[1]), along(a[1], b[0]), along(b[0], b[1]));
    let cos = |a: [f64; 2], b: [f64; 2]| a[0] * b[0] + a[1] * b[1];
    gap < 0.05 || gap < GAP && cos(u, v) > 0.9 && cos(v, w) > 0.9
}

/// Blue is a local distance to paint or a parked vehicle. Zero elsewhere, so real
/// islands and side streets keep their own outlines.
fn protect(pixels: &mut [u8], a: [f64; 2], b: [f64; 2], radius: f64) {
    let reach = (radius + 0.7) * SCALE;
    let n = ((b[0] - a[0]).hypot(b[1] - a[1]) * SCALE).ceil().clamp(1., 256.) as usize;
    for i in 0..=n {
        let t = i as f64 / n as f64;
        let u = COL + (a[0] + (b[0] - a[0]) * t) * SCALE;
        let v = ROW + (a[1] + (b[1] - a[1]) * t) * SCALE;
        for y in (v - reach) as usize..((v + reach + 1.) as usize).min(HEIGHT) {
            for x in (u - reach) as usize..((u + reach + 1.) as usize).min(WIDTH) {
                let q = &mut pixels[4 * (y * WIDTH + x) + 2];
                let d = ((x as f64 - u).powi(2) + (y as f64 - v).powi(2)).sqrt() / SCALE;
                *q = (*q).max((176. + 140. * (radius - d)) as u8);
            }
        }
    }
}

#[test]
fn a_line_goes_on_to_its_next_dash_but_not_to_another_line() {
    let dash = |x: f64, z: f64| [[x, z], [x, z - 3.]];
    assert!(follows(dash(4., 0.), dash(4., -9.)) && follows(dash(4., 0.), [[4.4, -9.], [5.2, -12.]]));
    // The next one over, one far ahead, and back to the start of the next line.
    assert!(!follows(dash(4., 0.), dash(7.5, -9.)) && !follows(dash(4., 0.), dash(4., -20.)) && !follows(dash(4., -60.), dash(4., -50.)));
}

#[test]
fn ink_protects_a_turn_but_not_the_whole_island() {
    let mut pixels = vec![0; 4 * COUNT];
    protect(&mut pixels, [-2., -6.], [-6., -10.], 0.7);
    let blue = |x: f64, z: f64| pixels[4 * ((ROW + z * SCALE) as usize * WIDTH + (COL + x * SCALE) as usize) + 2];
    assert!(blue(-4., -8.) > 210);
    assert_eq!(blue(-2., -10.), 0);
}
