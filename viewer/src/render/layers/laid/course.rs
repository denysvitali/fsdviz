//! The laid road as the map draws it: distances to its kerb, fixed to the
//! ground, in a square around the car that wraps around at its borders.
//! Every band writes its own stretch once, far ahead, and it stays as it is
//! until the car is out of reach. So no kerb moves as the car gets near, and
//! playing costs a band at a time however far the road is laid.
use super::kerb::{eased, measured, GRID, NARROW};
use super::lined::POINTS;
use super::trunks::{rows, Trunk};
use super::{to_plane, Band, Laid, Place, Track, BAND, BEHIND, NEAR};
use crate::analysis::barriers::outline::Lip;
use crate::analysis::pose::{relative, PoseSample};
use crate::analysis::world::DRIVEN_HALF_WIDTH;
use crate::render::layers::barriers::verge::footing;
use crate::render::layers::street_map::raster::{Near, REFUGE};
use std::f64::consts::FRAC_PI_2;

/// Texels to a side and per metre. Its half reaches past the haze.
pub const SIZE: usize = 1536;
pub const SCALE: f64 = 2.;
const SPAN: f64 = SIZE as f64 / SCALE;
/// Texels of the blocks that are forgotten together.
const CELL: i32 = 64;
const CELLS: i32 = SIZE as i32 / CELL;
/// Ground nearer than this to the car is always in the square, metres.
const HELD: f32 = (SPAN / 2. - CELL as f64 / SCALE) as f32;
/// The last band ahead that is sure to fit in with all its ground.
pub(super) const DRAWN: i64 = 27;
/// Bands that shape the kerb of one to either side (`kerb::eased`).
pub(super) const SHAPED: i64 = 7;
/// Metres to either side of the path a band speaks for.
const SIDE: f64 = 24.;
/// And past its ground, for the texels that are filtered with the last of it.
const MARGIN: f64 = 1.;
/// The kerb is worked out every few texels.
const BLOCK: i32 = 4;
const CORNER: f64 = BLOCK as f64 / SCALE;
/// Cells of [`GRID`] past a band's ends that its corners touch.
const PAST: usize = 2;
/// Distances reach this far to either side of an edge, metres.
const RIM: f64 = 4.;
/// And past the margin of a line, so that a sidewalk fits beside it.
const PAVED: f64 = 2.2;

/// The least green of ground that was laid (aerial.wgsl `laid`).
const KNOWN: f32 = 64.;

/// Metres to a level: 255 well inside, 0 well outside.
fn level(past: f64) -> u8 {
    (127.5 - past * (127.5 / RIM)).round().clamp(0., 255.) as u8
}

/// The same for our own road, steeper as aerial.wgsl and street_paint.wgsl
/// read it.
fn own(past: f64) -> u8 {
    // The cast cuts off below 0 and above 255.
    ((4. - past) * (255. / 5.8) + 0.5) as u8
}

fn metres(level: f32) -> f32 {
    RIM as f32 * (1. - level * (2. / 255.))
}

/// What lines a kerb, 0 to 1. Up to a half it is what people on foot find
/// there (barriers/verge.rs `footing`), from there on the share of a sidewalk.
fn lining(foot: f32, walk: f32) -> f32 {
    if walk > 0. { 0.5 + 0.5 * walk } else { 0.5 * foot }
}

/// Metres to the measured kerb and how sure that is, and what lines it
/// ([`lining`]), every half metre from a band before the one drawn to one after.
type Measured = [f32; 3];

/// The ids of the bands a stretch is drawn from, 0 for one still missing, and
/// the sidewalks along it.
type Made = (Vec<u32>, Vec<[f32; 2]>);

/// What a band's stretch was last drawn from.
#[derive(Clone)]
struct Drawn {
    index: i64,
    of: Made,
    id: u32,
    kerbs: [Vec<f64>; 2],
    /// What was measured along them.
    lined: [Vec<Measured>; 2],
    /// The first and last cell of its ground.
    cells: [[i32; 2]; 2],
    stretch: Stretch,
}

/// A band that is drawn: which one, the middle of its path in the pose plane,
/// and a number that changes whenever it is drawn again.
#[derive(Clone, Copy, Default)]
pub struct Stretch {
    pub index: i64,
    pub middle: [f64; 2],
    pub version: u32,
}

#[derive(Clone)]
pub struct Course {
    /// Distance to the kerb in red as in street_map/seen.rs, of the mapped
    /// streets around it too. In green what lines that kerb ([`lining`]) from
    /// [`KNOWN`] up, or less where nothing was laid. In blue the distance to
    /// our own road and its paint alone ([`own`]) and in alpha that to paved
    /// ground beside it.
    pub texels: Vec<u8>,
    /// Trees in rows along it.
    pub trunks: Vec<Trunk>,
    /// Distance to anything beside the road, vehicles too.
    taken: Vec<u8>,
    /// Which band wrote a texel, 0 for none.
    owner: Vec<u8>,
    /// The cell of the pose plane each block holds.
    held: Vec<[i32; 2]>,
    drawn: Vec<Drawn>,
    /// Texels to upload: x, y, width and height.
    pub dirty: Vec<[usize; 4]>,
    /// Grows with every change.
    pub version: u32,
    /// The stretch of poses it is of.
    of: Option<usize>,
    /// Bands left to draw, by the version of the laid road and the car's band.
    known: Option<(u32, i64)>,
    queue: Vec<i64>,
}

impl Default for Course {
    fn default() -> Self {
        Self {
            texels: vec![0; 4 * SIZE * SIZE], trunks: vec![], taken: vec![0; SIZE * SIZE], owner: vec![0; SIZE * SIZE],
            held: vec![[i32::MIN; 2]; (CELLS * CELLS) as usize],
            drawn: vec![], dirty: vec![], version: 0, of: None, known: None, queue: vec![],
        }
    }
}

/// The frame of the texels: x east and y south in the pose plane.
const PLANE: PoseSample = PoseSample { time: 0., meters: 0., east: 0., north: 0., heading: FRAC_PI_2, gap: false };

fn slot(texel: [i32; 2]) -> usize {
    let [x, y] = texel.map(|v| v.rem_euclid(SIZE as i32) as usize);
    y * SIZE + x
}

fn tag(index: i64) -> u8 {
    index.rem_euclid(251) as u8 + 1
}

/// The part of the ground one band draws, before it is written.
struct Patch {
    corner: [i32; 2],
    size: [usize; 2],
    pixels: Vec<[u8; 4]>,
}

impl Patch {
    /// Texel centres within `reach` metres on each axis.
    fn around(&self, [x, y]: [f64; 2], reach: [f64; 2]) -> impl Iterator<Item = (usize, [f64; 2])> {
        let (corner, size) = (self.corner, self.size);
        let span = |k: usize, v: f64| {
            let at = |d: f64| ((v + d) * SCALE - 0.5 - f64::from(corner[k])).clamp(0., size[k] as f64);
            at(-reach[k]).ceil() as usize..(at(reach[k]) + 1.) as usize
        };
        let (across, down) = (span(0, x), span(1, y));
        down.filter(move |j| *j < size[1]).flat_map(move |j| across.clone().filter(move |i| *i < size[0]).map(move |i| {
            (j * size[0] + i, [f64::from(corner[0] + i as i32) + 0.5, f64::from(corner[1] + j as i32) + 0.5].map(|v| v / SCALE))
        }))
    }

    /// Our own road reaches `radius` metres to either side of a–b. Distances
    /// go on past that by the width of a sidewalk. Were they any steeper than
    /// the road's own, or cut off within a texel of the edge, the kerb would
    /// ripple between the texels.
    fn protect(&mut self, a: [f64; 2], b: [f64; 2], radius: f64) {
        let d = [b[0] - a[0], b[1] - a[1]];
        let long = d[0].hypot(d[1]);
        let middle = [a[0] + d[0] / 2., a[1] + d[1] / 2.];
        // Bound the stripe by its endpoints and caps. A long straight
        // dash needs only a few rows or columns across its width.
        let reach = d.map(|v| v.abs() * 0.5 + radius + PAVED);
        for (i, p) in self.around(middle, reach) {
            let q = [p[0] - a[0], p[1] - a[1]];
            let t = ((q[0] * d[0] + q[1] * d[1]) / (long * long).max(1e-9)).clamp(0., 1.);
            // No `hypot`: this runs for tens of thousands of texels a band.
            let (x, y) = (q[0] - t * d[0], q[1] - t * d[1]);
            let off = x * x + y * y;
            if off < (radius + PAVED) * (radius + PAVED) { self.pixels[i][2] = self.pixels[i][2].max(own(off.sqrt() - radius)); }
        }
    }
}

/// East and south.
fn south([e, n]: [f64; 2]) -> [f64; 2] {
    [e, -n]
}

impl Laid {
    /// Kerbs to the left and right along a band, from [`PAST`] cells before
    /// it. A band that is still missing has the width of the last before it.
    fn kerbs(&self, index: i64) -> Option<[Vec<f64>; 2]> {
        let ends = [self.ends[0].max(index - SHAPED), self.ends[1].min(index + SHAPED)];
        let (mut raw, mut least) = ([vec![], vec![]], [vec![], vec![]]);
        let mut last = self.band(index)?.width[0];
        for k in ends[0]..=ends[1] {
            let band = self.band(k);
            let widths = band.map_or([last; NARROW.len()], |b| b.width);
            let reached = band.and_then(|b| b.laid.as_ref()).map_or(NARROW, |l| l.width);
            for side in 0..2 {
                raw[side].extend(widths.iter().map(|w| w[side]));
                least[side].extend(reached.iter().map(|w| w[side]));
            }
            last = widths[widths.len() - 1];
        }
        let before = ((index - ends[0]) as usize * NARROW.len()) as i32 - PAST as i32;
        Some([0, 1].map(|side| {
            let kerb = eased(&raw[side], &least[side]);
            (before..before + (NARROW.len() + 2 * PAST) as i32).map(|i| kerb[i.clamp(0, kerb.len() as i32 - 1) as usize]).collect()
        }))
    }

    /// What was measured along a band's kerbs, left and right.
    fn lined(&self, index: i64) -> [Vec<Measured>; 2] {
        const AROUND: i64 = 3;
        [0, 1].map(|side| {
            let (mut line, mut off) = (vec![], vec![]);
            for k in index - AROUND..=index + AROUND {
                match self.band(k).and_then(|b| b.laid.as_ref()).map(|l| &l.lined).filter(|l| l.kerbs[side].len() == POINTS) {
                    Some(l) => {
                        line.extend_from_slice(&l.kerbs[side]);
                        off.extend_from_slice(&l.off[side]);
                    }
                    None => {
                        line.extend([Lip::default(); POINTS]);
                        off.extend([[0.; 2]; POINTS]);
                    }
                }
            }
            let own = (AROUND as usize - 1) * POINTS..(AROUND as usize + 2) * POINTS;
            let kerb = &measured(&off)[own.clone()];
            kerb.iter().zip(&footing(&line)[own]).enumerate().map(|(i, (&[off, sure], &foot))| {
                let at = (index - 1) as f64 * BAND + (i as f64 + 0.5) * (BAND / POINTS as f64);
                // A sidewalk ends at a wall.
                let walk = self.walks.share(at, side) * (2.2 * foot - 0.1).clamp(0., 1.);
                [off, sure, lining(foot, walk)]
            }).collect()
        })
    }

    fn made_of(&self, index: i64) -> Made {
        let bands = self.ends[0].max(index - SHAPED)..=self.ends[1].min(index + SHAPED);
        (bands.map(|k| self.band(k).filter(|b| b.laid.is_some()).map_or(0, |b| b.id)).collect(), self.walks.around(index))
    }
}

impl Course {
    /// Around the origin of the pose plane: metres past the kerb, and past
    /// anything beside the road.
    #[cfg(test)]
    pub fn of(past: impl Fn(glam::Vec2) -> [f32; 2]) -> Self {
        let mut course = Self::default();
        for t in (0..240 * 240).map(|i| [i % 240 - 120, i / 240 - 120]) {
            let [d, beside] = past(glam::Vec2::from(t.map(|v| (v as f32 + 0.5) / SCALE as f32))).map(|d| level(d.into()));
            let i = slot(t);
            (course.texels[4 * i], course.taken[i], course.owner[i]) = (d, beside, 1);
        }
        course
    }

    /// The texel at a place in the pose plane.
    #[cfg(test)]
    pub fn texel(&self, p: [f64; 2]) -> [u8; 4] {
        let i = 4 * slot(south(p).map(|v| (v * SCALE).floor() as i32));
        std::array::from_fn(|k| self.texels[i + k])
    }

    /// Metres past the kerb there, or past the margin of the paint, between
    /// texels as the shader does.
    #[cfg(test)]
    pub fn past(&self, p: [f64; 2]) -> f64 {
        let at = south(p).map(|v| v * SCALE - 0.5);
        let [u, v] = at.map(|v| v - v.floor());
        let read = |channel: usize| {
            let texel = |x: i32, y: i32| f64::from(self.texels[4 * slot([at[0].floor() as i32 + x, at[1].floor() as i32 + y]) + channel]);
            let row = |y: i32| texel(0, y) * (1. - u) + texel(1, y) * u;
            (row(0) * (1. - v) + row(1) * v) / 255.
        };
        (RIM * (1. - 2. * read(0))).min(4. - 5.8 * read(2))
    }

    /// Metres drawn ahead without a hole, all of it at the end of a drive.
    #[cfg(test)]
    pub fn ahead(&self, laid: &Laid, pose: &PoseSample) -> f64 {
        let now = laid.under(pose).unwrap();
        let hole = (now..=now + DRAWN).find(|k| !self.drawn.iter().any(|d| d.index == *k));
        match hole {
            Some(k) if k <= laid.ends[1] => (k as f64 * BAND - pose.meters).max(0.),
            _ => DRAWN as f64 * BAND,
        }
    }

    /// All that is drawn, in the order it was.
    pub fn stretches(&self) -> impl Iterator<Item = Stretch> + '_ {
        self.drawn.iter().map(|d| d.stretch)
    }

    /// Forgets all ground.
    pub fn clear(&mut self) {
        if self.drawn.is_empty() && self.of.is_none() { return; }
        *self = Self { version: self.version + 1, dirty: vec![[0, 0, SIZE, SIZE]], ..Default::default() };
    }

    /// Draws the road around `pose` as it gets laid, a band per call unless
    /// it is next to the car. Returns whether more is left.
    pub fn follow(&mut self, laid: &Laid, pose: &PoseSample) -> Option<bool> {
        let now = laid.under(pose)?;
        let first = laid.span?.first;
        if self.of != Some(first) {
            self.clear();
            self.of = Some(first);
        }
        self.roll([pose.east, -pose.north]);
        let near = |k: i64| NEAR.contains(&(k - now));
        if self.known != Some((laid.version, now)) {
            self.known = Some((laid.version, now));
            self.drawn.retain(|d| (now - BEHIND - SHAPED..=now + DRAWN + SHAPED).contains(&d.index));
            // The first one last.
            self.queue = (now - BEHIND..=now + DRAWN).filter(|&k| {
                if laid.band(k).is_none_or(|b| b.laid.is_none()) { return false; }
                let old = self.drawn.iter().find(|d| d.index == k);
                let of = laid.made_of(k);
                old.is_none_or(|d| d.of != of) && (!of.0.contains(&0) || near(k) && old.is_none())
            }).collect();
            self.queue.sort_by_key(|&k| std::cmp::Reverse((!near(k), (k - now).abs())));
            let laid = || (now - BEHIND..=now + DRAWN).filter_map(|k| laid.band(k)?.laid.as_ref());
            self.trunks = [0, 1].into_iter().flat_map(|side| rows(laid().flat_map(|l| l.lined.posts[side].iter().copied()).collect())).collect();
        }
        let mut drew = false;
        while let Some(&k) = self.queue.last().filter(|&&k| !drew || near(k)) {
            self.queue.pop();
            let (Some(band), Some(kerbs)) = (laid.band(k), laid.kerbs(k)) else { continue };
            let (of, lined) = (laid.made_of(k), laid.lined(k));
            match self.drawn.iter_mut().find(|d| d.index == k && d.id == band.id && d.kerbs == kerbs && d.lined == lined) {
                Some(same) => same.of = of,
                None => {
                    self.draw(laid, band, Drawn { index: k, of, id: band.id, kerbs, lined, cells: [[0; 2]; 2], stretch: Stretch::default() });
                    drew = true;
                }
            }
        }
        Some(!self.queue.is_empty())
    }

    /// Empties the blocks that the car's move gave to other ground.
    fn roll(&mut self, car: [f64; 2]) {
        let middle = car.map(|v| (v * SCALE / f64::from(CELL)).round() as i32);
        for k in 0..CELLS * CELLS {
            let place = [k % CELLS, k / CELLS];
            let cell = [0, 1].map(|d| {
                let low = middle[d] - CELLS / 2;
                low + (place[d] - low).rem_euclid(CELLS)
            });
            let held = &mut self.held[k as usize];
            if *held == cell { continue; }
            let gone = std::mem::replace(held, cell);
            let empty = gone == [i32::MIN; 2];
            if empty { continue; }
            // Whoever wrote there has to again, once that ground is back.
            self.drawn.retain(|d| (0..2).any(|i| gone[i] < d.cells[0][i] || gone[i] > d.cells[1][i]));
            let [x, y] = place.map(|v| (v * CELL) as usize);
            let mut used = false;
            for row in y..y + CELL as usize {
                let texels = row * SIZE + x..row * SIZE + x + CELL as usize;
                used |= self.texels[4 * texels.start..4 * texels.end].iter().any(|&t| t != 0);
                self.owner[texels.clone()].fill(0);
                self.taken[texels.clone()].fill(0);
                self.texels[4 * texels.start..4 * texels.end].fill(0);
            }
            if used {
                self.dirty.push([x, y, CELL as usize, CELL as usize]);
                self.version += 1;
            }
        }
    }

    fn holds(&self, cell: [i32; 2]) -> bool {
        let [x, y] = cell.map(|v| v.rem_euclid(CELLS));
        self.held[(y * CELLS + x) as usize] == cell
    }

    /// Writes the ground whose nearest point of the path lies in `band`.
    fn draw(&mut self, laid: &Laid, band: &Band, mut drawn: Drawn) {
        let start = band.index as f64 * BAND;
        let Some((low, high)) = extent(&band.track, start..start + BAND) else { return };
        let corner = low.map(|v| (v * SCALE).floor() as i32);
        let size = [0, 1].map(|k| ((high[k] * SCALE).ceil() as i32 - corner[k]).max(1) as usize);
        let mut patch = Patch { corner, size, pixels: vec![[0; 4]; size[0] * size[1]] };
        drawn.cells = [corner, [0, 1].map(|k| corner[k] + size[k] as i32 - 1)].map(|p| p.map(|v| v.div_euclid(CELL)));
        let [[x0, y0], [x1, y1]] = drawn.cells;
        // Too far to the side of the car for now.
        if !(y0..=y1).all(|y| (x0..=x1).all(|x| self.holds([x, y]))) { return; }

        let near = band.track.near([(low[0] + high[0]) / 2., -(low[1] + high[1]) / 2.], (high[0] - low[0]).hypot(high[1] - low[1]) / 2.);
        let locate = |[x, y]: [f64; 2]| band.track.locate_in(&near, [x, -y]);
        let first = corner.map(|v| v.div_euclid(BLOCK));
        let grid = [0, 1].map(|k| ((corner[k] + size[k] as i32).div_euclid(BLOCK) - first[k] + 2) as usize);
        let past = |p: &Place| {
            let kerb = &drawn.kerbs[usize::from(p.right)];
            let s = ((p.at - start) / GRID - 0.5 + PAST as f64).clamp(0., (kerb.len() - 1) as f64);
            let k = s as usize;
            p.off - (kerb[k] + (kerb[(k + 1).min(kerb.len() - 1)] - kerb[k]) * s.fract())
        };
        let lined = |p: &Place| {
            let line = &drawn.lined[usize::from(p.right)];
            let s = (((p.at - start) / BAND + 1.) * POINTS as f64 - 0.5).clamp(0., line.len() as f64 - 1.);
            let (a, b, t) = (line[s as usize], line[(s as usize + 1).min(line.len() - 1)], s.fract() as f32);
            [0, 1, 2].map(|k| a[k] + (b[k] - a[k]) * t)
        };
        let corners: Vec<[f64; 9]> = (0..grid[0] * grid[1]).map(|n| {
            // Where a texel's middle would be.
            let p = locate([first[0] + (n % grid[0]) as i32, first[1] + (n / grid[0]) as i32].map(|v| f64::from(v) * CORNER + 0.5 / SCALE));
            let ([lip, sure, lining], [e, n]) = (lined(&p), p.unit());
            [past(&p), p.off, p.at, lining.into(), p.off - f64::from(lip), sure.into(), e, n, if p.right { p.off } else { -p.off }]
        }).collect();
        let owner = |at: f64| ((at / BAND).floor() as i64).clamp(laid.ends[0], laid.ends[1]);
        let mut mine = vec![false; patch.pixels.len()];
        let mut margin = vec![];
        let mut offs = vec![0_f32; patch.pixels.len()];
        for j in 0..size[1] {
            for i in 0..size[0] {
                let t = [corner[0] + i as i32, corner[1] + j as i32];
                let [a, b] = [0, 1].map(|k| (t[k].div_euclid(BLOCK) - first[k]) as usize);
                let [u, v] = t.map(|v| f64::from(v.rem_euclid(BLOCK)) / f64::from(BLOCK));
                let c = [b * grid[0] + a, b * grid[0] + a + 1, (b + 1) * grid[0] + a, (b + 1) * grid[0] + a + 1].map(|n| &corners[n]);
                let mix = |k: usize| (c[0][k] * (1. - u) + c[1][k] * u) * (1. - v) + (c[2][k] * (1. - u) + c[3][k] * u) * v;
                let (least, most) = c.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, m), c| (l.min(c[2]), m.max(c[2])));
                // Between two passes the nearest one changes at once.
                let at = if most - least < 3. * CORNER { mix(2) } else { locate(t.map(|v| (f64::from(v) + 0.5) / SCALE)).at };
                let n = j * size[0] + i;
                offs[n] = mix(1) as f32;
                mine[n] = mix(1) < SIDE && owner(at) == band.index;
                if !mine[n] {
                    if mix(1) >= SIDE + MARGIN || !(start - MARGIN..start + BAND + MARGIN).contains(&at) { continue; }
                    margin.push(n);
                }
                let past = mix(0) as f32;
                let kerb = [mix(4) as f32, mix(5) as f32];
                let past = if let Some(streets) = &band.streets {
                    let [x, y] = t.map(|v| (f64::from(v) + 0.5) / SCALE);
                    let road = glam::DVec2::new(mix(6), mix(7)).as_vec2() * (offs[n] - past).max(1.);
                    let cell = (((at - start) / GRID).max(0.) as usize).min(NARROW.len() - 1);
                    streets.past([x, -y], (cell, mix(8) as f32), Near { d: past, road, beside: true }, kerb)
                } else {
                    [past + (kerb[0] - past) * kerb[1]; 2]
                };
                patch.pixels[n][0] = level(past[0].into());
                patch.pixels[n][2] = own(past[1].into());
                patch.pixels[n][1] = (KNOWN + (255. - KNOWN) * mix(3) as f32).round() as u8;
            }
        }

        let mut taken = vec![0_u8; patch.pixels.len()];
        let (mut painted, mut bars) = (vec![], vec![]);
        // Paint and forecourts reach over the seams.
        for other in (band.index - 2..=band.index + 2).filter_map(|k| laid.band(k)) {
            for s in other.beside.own() {
                let [x, y] = south(s.at());
                for (i, [px, py]) in patch.around([x, y], [s.reach() + RIM; 2]) {
                    taken[i] = taken[i].max(level(s.past([px, -py])));
                }
            }
            for bay in &other.bays {
                let [a, b] = bay.ends.map(south);
                patch.protect(a, b, bay.half + 0.45);
            }
            let Some(lines) = &other.laid else { continue };
            let place = |p| south(to_plane(&other.origin, p));
            if let Some(court) = &lines.court {
                for (i, pixel) in patch.pixels.iter_mut().enumerate().filter(|(i, _)| mine[*i]) {
                    let p = [corner[0] + (i % size[0]) as i32, corner[1] + (i / size[0]) as i32].map(|v| (f64::from(v) + 0.5) / SCALE);
                    pixel[3] = pixel[3].max(court.level([p[0], -p[1]]));
                }
            }
            painted.extend(lines.strokes.iter().filter(|l| l.alpha[0].max(l.alpha[1]) >= 0.5).map(|l| [l.a, l.b].map(|p| to_plane(&other.origin, p))));
            let mut last: Option<[[f64; 2]; 2]> = None;
            for line in lines.strokes.iter().filter(|l| l.alpha[0].max(l.alpha[1]) >= 0.5) {
                let dash = [line.a, line.b].map(place);
                // The road goes on between two dashes of a line.
                let from = last.filter(|last| follows(*last, dash)).map_or(dash[0], |last| last[1]);
                patch.protect(from, dash[1], 0.7);
                last = Some(dash);
            }
            for (i, bar) in lines.stripes.iter().enumerate() {
                let [a, b] = bar.ends().map(place);
                bars.push([a, b].map(south));
                // No gutter runs between two bars. The outer ones of a
                // crossing nearly touch the kerb, which stays straight.
                let beside = |k: usize| lines.stripes.get(k).is_some_and(|other| other.covers(bar));
                let inner = beside(i.wrapping_sub(1)) && beside(i + 1);
                patch.protect(a, b, if inner { 1. } else { 0.7 });
            }
        }

        // A mapped traffic island at the crossing as the car saw it, unless
        // its paint or path says that there is none.
        let zebras: Vec<_> = band.laid.iter().flat_map(|l| &l.zebras).map(|z| z.at).collect();
        for island in band.streets.iter().flat_map(|s| &s.refuges).filter_map(|l| fitted(&along(l, &band.track, &zebras, &bars), &band.track, &painted, &bars)) {
            let [a, b] = island.map(south);
            let middle = [(a[0] + b[0]) / 2., (a[1] + b[1]) / 2.];
            let reach = f64::from(REFUGE) + PAVED + (b[0] - a[0]).hypot(b[1] - a[1]) / 2.;
            for (i, p) in patch.around(middle, [reach; 2]) {
                let past = f64::from(REFUGE) - apart(p, [a, b]);
                let [edge, lining, own_edge, _] = &mut patch.pixels[i];
                (*edge, *own_edge) = ((*edge).min(level(past)), (*own_edge).min(own(past)));
                // Paved, behind a raised kerb.
                if past > -0.75 { *lining = 255; }
            }
        }

        for n in margin {
            let i = slot([corner[0] + (n % size[0]) as i32, corner[1] + (n / size[0]) as i32]);
            // Nobody's ground yet, so it doesn't count as laid.
            let [past, _, own, _] = patch.pixels[n];
            if self.owner[i] == 0 { self.texels[4 * i..4 * i + 4].copy_from_slice(&[past, 0, own, 0]); }
        }
        let own = tag(band.index);
        for (n, pixel) in patch.pixels.iter_mut().enumerate().filter(|(n, _)| mine[*n]) {
            // The lane driven stays road, however near the vehicles stand.
            pixel[3] = pixel[3].min(level(DRIVEN_HALF_WIDTH - f64::from(offs[n])));
            let i = slot([corner[0] + (n % size[0]) as i32, corner[1] + (n / size[0]) as i32]);
            let texel = &mut self.texels[4 * i..4 * i + 4];
            // The first of two passes along a street says where its kerb is.
            // Another only adds to that.
            let other = self.owner[i] != 0 && self.owner[i] != own;
            if other && pixel[0] <= texel[0] { pixel[1] = texel[1]; } else { texel[1] = pixel[1]; }
            for (t, &p) in texel.iter_mut().zip(pixel.iter()) { *t = if other { p.max(*t) } else { p }; }
            let beside = taken[n].max(pixel[3]);
            self.taken[i] = if other { beside.max(self.taken[i]) } else { beside };
            if !other { self.owner[i] = own; }
        }
        self.touch(corner, size);
        self.version += 1;
        drawn.stretch = Stretch { index: band.index, middle: band.track.place(start + BAND / 2.).0, version: self.version };
        self.drawn.retain(|d| d.index != band.index);
        self.drawn.push(drawn);
    }

    /// Notes texels for the upload, split where the square wraps around.
    fn touch(&mut self, corner: [i32; 2], size: [usize; 2]) {
        let parts = |k: usize| {
            let from = corner[k].rem_euclid(SIZE as i32) as usize;
            let first = size[k].min(SIZE - from);
            [(from, first), (0, size[k] - first)]
        };
        for (y, h) in parts(1) {
            for (x, w) in parts(0) {
                if w > 0 && h > 0 { self.dirty.push([x, y, w, h]); }
            }
        }
    }

    /// Scene to the texels' metres for the shader, small enough for its
    /// numbers.
    pub fn placement(pose: &PoseSample) -> [f32; 4] {
        let r = relative(Some(pose), Some(&PLANE));
        [r.c, r.s, r.dx.rem_euclid(SPAN), r.dz.rem_euclid(SPAN)].map(|v| v as f32)
    }
}

/// Metres from a point to a line.
fn apart(p: [f64; 2], [a, b]: [[f64; 2]; 2]) -> f64 {
    let (d, q) = ([b[0] - a[0], b[1] - a[1]], [p[0] - a[0], p[1] - a[1]]);
    let t = ((q[0] * d[0] + q[1] * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-9)).clamp(0., 1.);
    (q[0] - t * d[0]).hypot(q[1] - t * d[1])
}

/// A mapped traffic island moved along the road with its zebra, one of `zebras`,
/// to where the car saw the `bars`.
fn along(island: &[[f64; 2]; 2], track: &Track, zebras: &[[f64; 2]], bars: &[[[f64; 2]; 2]]) -> [[f64; 2]; 2] {
    /// An island lies this close to its zebra, metres.
    const BESIDE: f64 = 5.;
    let far = |z: &[f64; 2]| (z[0] - island[0][0]).hypot(z[1] - island[0][1]);
    let Some(zebra) = zebras.iter().filter(|z| far(z) < BESIDE).min_by(|a, b| far(a).total_cmp(&far(b))).map(|z| track.locate(*z)) else { return *island };
    let seen = bars.iter().map(|[a, b]| track.locate([(a[0] + b[0]) / 2., (a[1] + b[1]) / 2.]))
        .filter(|p| (p.at - zebra.at).abs() < super::SAME).min_by(|a, b| a.off.total_cmp(&b.off));
    let by = seen.map_or(0., |p| p.at - zebra.at);
    let [e, n] = zebra.unit();
    island.map(|p| [p[0] + by * e, p[1] + by * n])
}

/// A mapped traffic island where there is room for it. The map can lie off by
/// half a metre and more: it may move that far away from the car.
fn fitted(island: &[[f64; 2]; 2], track: &Track, painted: &[[[f64; 2]; 2]], bars: &[[[f64; 2]; 2]]) -> Option<[[f64; 2]; 2]> {
    let place = track.locate(island[0]);
    let [e, n] = place.unit();
    let away = [n, -e].map(|v| if place.right { v } else { -v });
    (0..=4).map(|k| 0.3 * f64::from(k)).map(|by| island.map(|p| [p[0] + away[0] * by, p[1] + away[1] * by])).find(|l| clear(l, track, painted, bars))
}

/// Whether a traffic island leaves room for the car, and no line or crossing
/// runs over it.
fn clear(island: &[[f64; 2]; 2], track: &Track, painted: &[[[f64; 2]; 2]], bars: &[[[f64; 2]; 2]]) -> bool {
    /// Half the car, its mirrors and half a metre, metres.
    const CAR: f64 = 1.6;
    /// Its kerb stands clear of a line, metres. Bars may touch its nose.
    const GAP: f64 = 0.1;
    const NOSE: f64 = -0.5;
    let half = f64::from(REFUGE);
    let ends = [island[0], [(island[0][0] + island[1][0]) / 2., (island[0][1] + island[1][1]) / 2.], island[1]];
    let free = |lines: &[[[f64; 2]; 2]], gap: f64| !lines.iter().any(|line| ends.iter().any(|&p| apart(p, *line) < half + gap));
    ends.iter().all(|&p| track.locate(p).off > half + CAR) && free(painted, GAP) && free(bars, NOSE)
}

/// The ground a stretch of the path can own, x east and y south.
fn extent(track: &Track, stretch: std::ops::Range<f64>) -> Option<([f64; 2], [f64; 2])> {
    let points = &track.points;
    let from = points.partition_point(|p| p.1 <= stretch.start).saturating_sub(1);
    let to = (points.partition_point(|p| p.1 < stretch.end) + 1).min(points.len());
    let (mut low, mut high) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for w in points.get(from..to)?.windows(2) {
        let (a, b) = (south(w[0].0), south(w[1].0));
        let long = (b[0] - a[0]).hypot(b[1] - a[1]).max(1e-9);
        let across = [a[1] - b[1], b[0] - a[0]].map(|v| v / long * (SIDE + MARGIN));
        for (p, s) in [(a, -1.), (a, 1.), (b, -1.), (b, 1.)] {
            for k in 0..2 {
                low[k] = low[k].min(p[k] + s * across[k]);
                high[k] = high[k].max(p[k] + s * across[k]);
            }
        }
    }
    (low[0] <= high[0]).then_some((low, high))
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

/// The course of a recording's road and the scene's place in it.
#[derive(Clone, Copy)]
pub struct Seen<'a> {
    pub course: &'a Course,
    /// Scene to the texels' metres ([`Course::placement`]).
    pub placement: [f32; 4],
}

impl Seen<'_> {
    fn at(&self, [x, z]: [f32; 2]) -> Option<usize> {
        if x.hypot(z) > HELD { return None; }
        let [c, s, dx, dz] = self.placement;
        let i = slot([x * c + z * s + dx, z * c - x * s + dz].map(|v| (f64::from(v) * SCALE).floor() as i32));
        (self.course.owner[i] != 0).then_some(i)
    }

    /// Metres past the kerb of the driven and painted road at a scene point,
    /// None where none was laid.
    pub fn beyond(&self, p: [f32; 2]) -> Option<f32> {
        self.at(p).map(|i| metres(self.course.texels[4 * i].into()))
    }

    /// Whether something `gap` wide at a scene point reaches the road, or
    /// what lies beside it.
    pub fn takes(&self, p: [f32; 2], gap: f32) -> bool {
        self.beyond(p).is_some_and(|d| d < gap) || self.beside(p, gap)
    }

    /// The same for a forecourt or a vehicle beside the road.
    pub fn beside(&self, p: [f32; 2], gap: f32) -> bool {
        self.at(p).is_some_and(|i| metres(self.course.taken[i].into()) < gap)
    }
}

#[test]
fn stripe_bounds_cover_the_ends_even_across_the_patch_edge() {
    use glam::DVec2;
    let size = [60, 52];
    for (a, b) in [
        ([-19., 1.3], [11., 1.3]), ([0., 16.], [1.2, -8.]), ([13., 11.], [-11., -8.]), ([0.; 2], [0.; 2]),
    ] {
        let mut patch = Patch { corner: [-30, -26], size, pixels: vec![[0; 4]; size[0] * size[1]] };
        patch.protect(a, b, 0.7);
        let (a, b) = (DVec2::from(a), DVec2::from(b));
        let d = b - a;
        for (i, pixel) in patch.pixels.iter().enumerate() {
            let at = DVec2::new((i % size[0]) as f64 - 29.5, (i / size[0]) as f64 - 25.5) / SCALE;
            let t = ((at - a).dot(d) / d.length_squared().max(1e-9)).clamp(0., 1.);
            assert_eq!(pixel[2] != 0, at.distance(a + t * d) < 0.7 + PAVED);
        }
    }
}

#[test]
fn the_kerb_beside_a_line_is_straight_at_any_angle() {
    const SIDE: usize = 80;
    let radius = 0.7;
    for degrees in [0_f64, 3., 17., 45., 71.] {
        let (sin, cos) = degrees.to_radians().sin_cos();
        let mut patch = Patch { corner: [0; 2], size: [SIDE; 2], pixels: vec![[0; 4]; SIDE * SIDE] };
        let middle = SIDE as f64 / SCALE / 2.;
        let on = |along: f64, off: f64| [middle + along * cos - off * sin, middle + along * sin + off * cos];
        patch.protect(on(-15., 0.), on(15., 0.), radius);
        // Metres past the edge between texels, as the shader reads it.
        let past = |p: [f64; 2]| {
            let at = p.map(|v| v * SCALE - 0.5);
            let [u, v] = at.map(f64::fract);
            let texel = |x: usize, y: usize| f64::from(patch.pixels[(at[1] as usize + y) * SIDE + at[0] as usize + x][2]);
            4. - 5.8 / 255. * ((texel(0, 0) * (1. - u) + texel(1, 0) * u) * (1. - v) + (texel(0, 1) * (1. - u) + texel(1, 1) * u) * v)
        };
        for step in -100..=100 {
            for off in [radius, radius + 0.17, radius + 1.] {
                let d = past(on(f64::from(step) * 0.1, off));
                assert!((d - (off - radius)).abs() < 0.05, "{degrees}° {off} m: {d}");
            }
        }
    }
}

#[test]
fn a_mapped_traffic_island_gives_way_to_the_path_and_the_paint() {
    let north = |e: f64| (-20..20).map(move |n| ([e, f64::from(n)], f64::from(n))).collect::<Vec<_>>();
    let track = Track::new(north(0.));
    let island = |e: f64| [[e, 2.6], [e, 4.6]];
    let line = |e: f64| vec![[[e, -3.], [e, 9.]]];
    assert!(clear(&island(-2.6), &track, &[], &[]) && clear(&island(-2.6), &track, &line(-1.5), &[]));
    // In our way, or on the line in the middle of the road.
    assert!(!clear(&island(-1.8), &track, &[], &[]) && !clear(&island(-2.6), &track, &line(-2.5), &[]));
    // It moves away from either as far as the map can be off.
    let moved = |e: f64, line: &[_]| fitted(&island(e), &track, line, &[]).map(|l| (l[0][0] * 10.).round() / 10.);
    assert_eq!([moved(-2.6, &[]), moved(-2.1, &[]), moved(2.1, &[]), moved(-2.6, &line(-2.4)), moved(-0.5, &[])], [Some(-2.6), Some(-2.7), Some(2.7), Some(-3.5), None]);
    // A line that ends before it says nothing.
    assert!(clear(&island(-2.6), &track, &[[[-2.6, -9.], [-2.6, 1.]]], &[]));
    // The car saw the zebra four metres further on than the map has it. Bars
    // right across the island's place leave none.
    let bars = |n: f64| (-5..5).map(|i| f64::from(i) + 0.5).map(|e| [[e, n - 1.5], [e, n + 1.5]]).collect::<Vec<_>>();
    let there = along(&island(-2.6), &track, &[[0., 0.]], &bars(4.));
    assert!((there[0][1] - 6.6).abs() < 0.01 && clear(&there, &track, &[], &bars(4.)) && !clear(&island(-2.6), &track, &[], &bars(4.)));
}
