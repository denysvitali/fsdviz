//! The remembered roadside (`analysis::barriers::memory`) as a texture for
//! the ground and plant layers: signed distance past the edge of the road,
//! confidence, height and what it is to people on foot ([`footing`]). Texels lie on fixed cells of the pose plane, so a
//! new scan changes only what it taught.
use super::super::rounded_byte;
use crate::analysis::barriers::evidence::{CELL, SIZE as CELLS};
use crate::analysis::barriers::outline::Lip;
use glam::{Mat4, Vec2};
use std::rc::Rc;

pub const SIZE: usize = CELLS;
pub const SPAN: f32 = CELL * SIZE as f32;
const RADIUS: f32 = 4.;
const MIN_BANK: f32 = 4.2;
/// From the edge to the middle of what grows along it, metres.
pub const SHRUB: f32 = 0.63;
pub type Mask = Rc<[[u8; 4]]>;

#[derive(Clone)]
pub struct Placement {
    pub mask: Mask,
    pub banks: Rc<[Bank]>,
    pub frame: Mat4,
    pub opacity: f32,
    pub carry: super::onward::Carry,
}

impl Placement {
    /// Scene (x, z, 1) to texture u and v. The spare components carry
    /// opacity and the distance scale in metres.
    pub fn rows(&self) -> [[f32; 4]; 2] {
        let m = self.frame.inverse() * (1. / SPAN);
        [
            [m.x_axis.x, m.z_axis.x, m.w_axis.x + 0.5, self.opacity],
            [m.x_axis.z, m.z_axis.z, m.w_axis.z + 0.5, RADIUS],
        ]
    }

    /// Only show a continuous length of planting. A single green patch
    /// behind a wall may be a lawn between two driveways.
    pub fn plant(&self, out: &mut Vec<Bank>, green: impl Fn(Vec2, Vec2) -> bool) {
        let mut first = out.len();
        let mut distance = 0.;
        let finish = |out: &mut Vec<Bank>, start: usize, distance: f32| {
            if distance < MIN_BANK {
                out.truncate(start);
                return;
            }
            // A clipped hedge has a continuous crown even if the
            // individual returns making up the wall are uneven.
            let run = &mut out[start..];
            let mean = run.iter().map(|p| p.height).sum::<f32>() / run.len() as f32;
            for p in run {
                p.height = mean.clamp(p.height - 0.35, p.height + 0.35);
            }
        };
        for bank in self.banks.iter() {
            let q = bank.placed(self.frame);
            let centre = (q.a + q.b) * 0.5;
            let fits = green(centre, centre + 1.25 * q.outward);
            if !fits || out[first..].last().is_some_and(|last| last.b.distance(q.a) > 0.1) {
                finish(out, first, distance);
                first = out.len();
                distance = 0.;
            }
            if fits {
                distance += q.a.distance(q.b);
                out.push(q);
            }
        }
        finish(out, first, distance);
    }
}

/// Room for low planting immediately behind a sustained high face.
/// This is a candidate only. The land or the photo must also be green.
#[derive(Clone, Copy)]
pub struct Bank {
    pub a: Vec2,
    pub b: Vec2,
    pub height: f32,
    pub along: f32,
    outward: Vec2,
}

impl Bank {
    fn placed(&self, frame: Mat4) -> Self {
        let at = |v: Vec2| {
            let q = frame.transform_point3(glam::Vec3::new(v.x, 0., v.y));
            Vec2::new(q.x, q.z)
        };
        Self { a: at(self.a), b: at(self.b), outward: at(self.outward) - at(Vec2::ZERO), ..*self }
    }
}

pub fn banks<'a>(lines: impl Iterator<Item = &'a Vec<Lip>>) -> Rc<[Bank]> {
    let mut banks = vec![];
    for line in lines {
        let mut along = 0.;
        let mut previous = None;
        for pair in line.windows(2) {
            let (a, b) = (pair[0].at, pair[1].at);
            let h = (pair[0].height + pair[1].height) * 0.5;
            let outward = (b - a).normalize_or_zero().perp();
            let offset = outward * SHRUB;
            let end = b + offset;
            // Nothing grows under the bridge an abutment carries.
            if h > 0.56 && h < super::SPANS && a.distance(b) > 0.25 {
                banks.push(Bank { a: previous.unwrap_or(a + offset), b: end, height: h + 0.85, along, outward });
            }
            along += a.distance(b);
            previous = Some(end);
        }
    }
    banks.into()
}

/// The cell at `p`, metres from the middle.
pub fn cell(p: Vec2) -> Option<usize> {
    let c = ((p + SPAN * 0.5) / CELL).floor();
    (c.min_element() >= 0. && c.max_element() < SIZE as f32).then(|| c.y as usize * SIZE + c.x as usize)
}

/// Metres either side of a sure kerb, or one carried on (`onward.rs`), that go
/// by it whatever is known of the ground.
const GIVEN: f32 = 3.;

/// Distance, confidence, height and kerb in each cell, from the nearest piece
/// of the outline. Confidence is up to a half where the drivable area alone
/// tells road from land, the rest comes with the returns at that piece. Along
/// an `onward` kerb it is whole.
/// 1 at a raised kerb, 0 along a wall and a half where the edge is open. A
/// pavement goes on past a dropped kerb and where no returns show one. A
/// wall that lines the road leaves no room for it, nor do its gaps. It narrows
/// over the last metres before a wall.
pub fn footing(line: &[Lip]) -> Vec<f32> {
    const WALL: f32 = 0.3;
    // Points are half a metre apart: 15 m either way.
    const AROUND: usize = 30;
    const NARROWS: usize = 6;
    let mut walls = vec![0; line.len() + 1];
    for (i, p) in line.iter().enumerate() { walls[i + 1] = walls[i] + usize::from(p.height > WALL); }
    let near = |i: usize, reach: usize| (i.saturating_sub(reach), (i + reach + 1).min(line.len()));
    let mut foot: Vec<f32> = line.iter().enumerate().map(|(i, p)| {
        let (from, to) = near(i, AROUND);
        let share = (walls[to] - walls[from]) as f32 / (to - from) as f32;
        // One extra return at the end of a block mustn't take out a
        // whole pavement. A wall at this point still rules one out.
        let open = if p.height > WALL { 0. } else { ((0.6 - share) / 0.2).clamp(0., 1.) };
        p.kerb + open * 0.5 * (1. - p.kerb)
    }).collect();
    // The kerb across a gate between walls is real, but the short
    // stretch in front of it can't carry a footway through either wall.
    // Keep its height in the mask, and taper the sidewalk separately.
    let mut from = 0;
    for run in line.chunk_by(|a, b| (a.height > WALL) == (b.height > WALL)) {
        let to = from + run.len();
        if run[0].height <= WALL && from > 0 && to < line.len() {
            let span: f32 = run.windows(2).map(|w| w[0].at.distance(w[1].at)).sum();
            let enough = ((span - 12.) / 6.).clamp(0., 1.);
            for f in &mut foot[from..to] { *f *= enough; }
        }
        from = to;
    }
    let least: Vec<f32> = (0..foot.len()).map(|i| { let (from, to) = near(i, NARROWS); foot[from..to].iter().copied().fold(1., f32::min) }).collect();
    (0..foot.len()).map(|i| { let (from, to) = near(i, NARROWS); least[from..to].iter().sum::<f32>() / (to - from) as f32 }).collect()
}

/// Blend the map into a measured kerb along its length. At a junction
/// the first returns may cover only half the opposite pavement. Switching
/// over in one cell puts a moving step where a straight kerb should be.
/// Let the influence run out over eight metres, sooner around a bend.
/// This only affects the fit of the paving where road and land are known.
/// It supplies no missing heights, returns or links across openings.
fn alignment(line: &[Lip]) -> Vec<f32> {
    let mut fit: Vec<_> = line.iter().map(|p| (2. * p.sure).min(1.)).collect();
    let mut sweep = |from: usize, to: usize, along: &mut Vec2| {
        let ab = line[to].at - line[from].at;
        let step = ab.normalize_or_zero();
        let turn = if *along == Vec2::ZERO { 0. } else { step.distance(*along) };
        fit[to] = fit[to].max(fit[from] - ab.length() / 8. - turn);
        *along = step;
    };
    let mut ahead = Vec2::ZERO;
    for i in 1..line.len() { sweep(i - 1, i, &mut ahead); }
    let mut back = Vec2::ZERO;
    for i in (1..line.len()).rev() { sweep(i, i - 1, &mut back); }
    fit
}

#[cfg(test)]
pub fn raster(lines: &[Vec<Lip>], onward: &[Vec<Lip>], known: &[i8]) -> Mask {
    Raster::new(lines, onward).finish(known)
}

/// From one point of a line to the next.
struct Piece {
    a: Lip,
    b: Lip,
    ab: Vec2,
    /// Of `ab`, over its length squared.
    scale: Vec2,
    /// Towards the land at either end, between both neighbours.
    out: [Vec2; 2],
    foot: [f32; 2],
    fit: [f32; 2],
    /// Whether the line ends there, with nothing that carries it on.
    open: [bool; 2],
}

impl Piece {
    /// Metres past an open end, if `delta` from [`Self::project`] leads there.
    fn past(&self, t: f32, delta: Vec2) -> Option<f32> {
        (self.open[0] && t <= 0. || self.open[1] && t >= 1.).then(|| delta.dot(self.ab.normalize_or_zero()).abs())
    }

    /// How far along it a place is, and the way there from it.
    fn project(&self, at: Vec2) -> (f32, Vec2) {
        let from = at - self.a.at;
        let t = from.dot(self.scale).clamp(0., 1.);
        (t, from - self.ab * t)
    }
}

fn centre(i: usize) -> Vec2 {
    (Vec2::new((i % SIZE) as f32, (i / SIZE) as f32) + 0.5) * CELL - SPAN * 0.5
}

const NONE: u32 = u32::MAX;

/// Offers cell `i` a piece, preserving the first one on a tie. A cell can see
/// several competing pieces in both sweeps. Retain the winning distance for
/// the next comparison and the final blend.
#[inline(always)]
fn offer(pieces: &[Piece], cell: &mut (f32, u32), i: usize, k: u32) {
    if k == NONE || cell.1 == k { return; }
    let d2 = pieces[k as usize].project(centre(i)).1.length_squared();
    if d2 < cell.0 { *cell = (d2, k); }
}

/// Offers it the pieces of the cells `around`, a loop for each set of them.
#[inline(always)]
fn visit<const N: usize>(pieces: &[Piece], nearest: &mut [(f32, u32)], i: usize, around: [isize; N]) {
    let mut cell = nearest[i];
    for step in around { offer(pieces, &mut cell, i, nearest[(i as isize + step) as usize].1); }
    nearest[i] = cell;
}

/// Spreads the confidence over the 1.25 m around each cell. From a kerb that is
/// sure to one that isn't it would fall from one cell to the next, and the edge
/// of the road between them would follow their corners like teeth.
fn soften(cells: &mut [[u8; 4]]) {
    const R: isize = 2;
    const SIDE: u16 = 2 * R as u16 + 1;
    // What lies past the grid is as its border.
    let sums = |from: &[u16], step: usize| -> Vec<u16> {
        (0..from.len()).map(|i| {
            let at = (i / step % SIZE) as isize;
            (-R..=R).map(|k| from[i - at as usize * step + (at + k).clamp(0, SIZE as isize - 1) as usize * step]).sum()
        }).collect()
    };
    let sure: Vec<u16> = cells.iter().map(|c| c[1].into()).collect();
    for (cell, sum) in cells.iter_mut().zip(sums(&sums(&sure, 1), SIZE)) { cell[1] = (sum / (SIDE * SIDE)) as u8; }
}

/// A mask in the making. Both sweeps and the finish are much the same work.
pub struct Raster {
    pieces: Vec<Piece>,
    /// The nearest piece to each cell so far, and its distance squared.
    nearest: Vec<(f32, u32)>,
    sweeps: u8,
}

impl Raster {
    pub fn new(lines: &[Vec<Lip>], onward: &[Vec<Lip>]) -> Self {
        let mut pieces = vec![];
        // Two lines that meet, or both ends of a loop, are no ends.
        let ends: Vec<Vec2> = lines.iter().chain(onward).filter(|l| l.len() > 1).flat_map(|l| [l[0].at, l[l.len() - 1].at]).collect();
        let open = |p: Vec2| ends.iter().filter(|q| q.distance_squared(p) < 0.01).count() < 2;
        for line in lines.iter().chain(onward) {
            let n = line.len();
            if n < 2 { continue; }
            let foot = footing(line);
            let fit = alignment(line);
            let normal = |w: &[Lip]| (w[1].at - w[0].at).normalize_or_zero().perp();
            let looped = line[0].at == line[n - 1].at;
            for i in 0..n - 1 {
                let own = normal(&line[i..]);
                let before = if i > 0 { normal(&line[i - 1..]) } else if looped { normal(&line[n - 2..]) } else { own };
                let after = if i + 2 < n { normal(&line[i + 1..]) } else if looped { normal(line) } else { own };
                let ab = line[i + 1].at - line[i].at;
                pieces.push(Piece {
                    a: line[i], b: line[i + 1], ab, scale: ab / ab.length_squared().max(1e-6),
                    out: [own + before, own + after], foot: [foot[i], foot[i + 1]], fit: [fit[i], fit[i + 1]],
                    open: [i == 0 && open(line[0].at), i + 2 == n && open(line[n - 1].at)],
                });
            }
        }
        // Seed the cells along each piece, to sweep the nearest one outwards.
        let mut nearest = vec![(f32::INFINITY, NONE); SIZE * SIZE];
        for (k, p) in pieces.iter().enumerate() {
            let cell = |v: Vec2| ((v + SPAN * 0.5) / CELL).clamp(Vec2::ZERO, Vec2::splat(SIZE as f32 - 1.));
            let (lo, hi) = (cell(p.a.at.min(p.b.at) - CELL), cell(p.a.at.max(p.b.at) + CELL));
            for y in lo.y as usize..=hi.y as usize {
                for x in lo.x as usize..=hi.x as usize {
                    let i = y * SIZE + x;
                    offer(&pieces, &mut nearest[i], i, k as u32);
                }
            }
        }
        Self { pieces, nearest, sweeps: 0 }
    }

    /// Down the grid, then up again. False once it did both.
    pub fn sweep(&mut self) -> bool {
        const N: isize = SIZE as isize;
        if self.pieces.is_empty() { return false; }
        let (pieces, nearest) = (&self.pieces[..], &mut self.nearest[..]);
        match self.sweeps {
            0 => for y in 1..SIZE - 1 {
                for x in 1..SIZE - 1 { visit(pieces, nearest, y * SIZE + x, [-1, -N, -N - 1, -N + 1]); }
                for x in (1..SIZE - 1).rev() { visit(pieces, nearest, y * SIZE + x, [1]); }
            },
            1 => for y in (1..SIZE - 1).rev() {
                for x in (1..SIZE - 1).rev() { visit(pieces, nearest, y * SIZE + x, [1, N, N + 1, N - 1]); }
                for x in 1..SIZE - 1 { visit(pieces, nearest, y * SIZE + x, [-1]); }
            },
            _ => return false,
        }
        self.sweeps += 1;
        true
    }

    /// With what the car `known` of each cell.
    pub fn finish(self, known: &[i8]) -> Mask {
        self.cells(known).into()
    }

    /// The mask's cells, to send from another thread.
    pub fn cells(mut self, known: &[i8]) -> Vec<[u8; 4]> {
        while self.sweep() {}
        let bare = |known: i8| [if known < 0 { 1 } else { 255 }, known.unsigned_abs(), 0, 0];
        if self.pieces.is_empty() { return known.iter().copied().map(bare).collect(); }
        let mut cells: Vec<_> = known.iter().zip(&self.nearest).enumerate().map(|(i, (&known, &(d2, k)))| {
            let seen = f32::from(known.unsigned_abs()) / 127.;
            if k == NONE { return bare(known); }
            let p = &self.pieces[k as usize];
            let (t, delta) = p.project(centre(i));
            let mix = |a: f32, b: f32| a + (b - a) * t;
            let land = delta.dot(p.out[0].lerp(p.out[1], t)) > 0.;
            // As sure up to its end as what carries it on from there. Half
            // measures would swing over to the map and back in between.
            let sure = ((mix(p.a.sure, p.b.sure) - 0.35) / 0.15).clamp(0., 1.);
            let fit = mix(p.fit[0], p.fit[1]);
            let confidence = 0.5 + 0.5 * fit;
            // Beyond the blend the distance saturates. Keep which side and
            // how sure, but no height or footway reaches that far.
            if d2 >= RADIUS * RADIUS {
                return [if land { 255 } else { 1 }, (seen * confidence * 255.) as u8, 0, 0];
            }
            // Past its end a line goes on straight as it fades. The distance to
            // the end itself would be land on one side and road on the other.
            let past = p.past(t, delta);
            let d = past.map_or_else(|| d2.sqrt(), |_| delta.dot(p.out[0].lerp(p.out[1], t).normalize_or_zero()).abs());
            let join = (1. - past.unwrap_or(0.) / GIVEN).max(0.);
            let confidence = 0.5 + 0.5 * fit * join;
            // Nor does it end where the drivable area fades out.
            let seen = seen.max(sure * join * ((RADIUS - d) / (RADIUS - GIVEN)).min(1.));
            [
                rounded_byte(128. + if land { d } else { -d } * (127. / RADIUS)),
                (seen * confidence * 255.) as u8,
                rounded_byte(mix(p.a.height, p.b.height).max(0.12 * mix(p.a.kerb, p.b.kerb)) * 127.),
                (mix(p.foot[0], p.foot[1]) * 255.) as u8,
            ]
        }).collect();
        soften(&mut cells);
        cells
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_pavement_runs_on_past_a_dropped_kerb_but_not_through_the_gaps_of_a_wall() {
        // Half a metre apart: 30 m of kerb with a 4 m driveway in it, 30 m of
        // open edge, then a wall with a 4 m gap.
        let line: Vec<Lip> = (0..240).map(|i| {
            let (height, kerb) = match i { 0..30 | 38..60 => (0.13, 1.), 120..176 | 184..240 => (1.4, 0.), _ => (0., 0.) };
            Lip { at: Vec2::new(0., i as f32 * 0.5), height, kerb, sure: 1., ..Default::default() }
        }).collect();
        let foot = footing(&line);
        assert!(foot[10] == 1. && [34, 80, 100].iter().all(|&i| foot[i] == 0.5));
        assert!([120, 130, 180, 230].iter().all(|&i| foot[i] == 0.), "{:?}", &foot[170..190]);
        assert!((0.15..0.35).contains(&foot[114]) && foot[106..121].windows(2).all(|w| w[1] <= w[0]), "{:?}", &foot[100..124]);
    }
    use crate::analysis::pose::test_pose;
    use glam::{Vec3, Vec4};

    fn sample(mask: &Mask, x: f32, z: f32) -> (f32, u8, u8) {
        let cell = |x: f32| (SIZE as f32 * 0.5 + x / CELL) as usize;
        let [d, strength, height, _] = mask[cell(x) + SIZE * cell(z)];
        ((d as f32 - 128.) * RADIUS / 127., strength, height)
    }

    fn lip(x: f32, z: f32, height: f32) -> Lip {
        Lip { at: Vec2::new(x, z), height, kerb: 0., sure: 1., ..Default::default() }
    }

    #[test]
    fn a_sure_kerb_hands_over_to_an_unsure_one_without_teeth() {
        // The border between them steps to the side every fourth row.
        let border = |y: usize| 100 + y / 4;
        let mut cells: Vec<[u8; 4]> = (0..SIZE * SIZE).map(|i| [9, if i % SIZE < border(i / SIZE) { 255 } else { 127 }, 8, 7]).collect();
        soften(&mut cells);
        let at = |x: usize, y: usize| f32::from(cells[y * SIZE + x][1]);
        // Where it is half way, between cells.
        let half = |y: usize| {
            let x = (0..SIZE - 1).find(|&x| at(x + 1, y) < 191.).unwrap();
            x as f32 + (at(x, y) - 191.) / (at(x, y) - at(x + 1, y))
        };
        for y in 100..140 { assert!((0.05..0.45).contains(&(half(y + 1) - half(y))), "{y}: {}", half(y + 1) - half(y)); }
        assert!(at(0, 0) == 255. && at(SIZE - 1, 0) == 127. && cells.iter().all(|c| (c[0], c[2], c[3]) == (9, 8, 7)));
    }

    #[test]
    fn a_partial_cross_street_blends_along_the_kerb_without_turning_the_corner() {
        let mut line: Vec<_> = (-8..=20).map(|k| {
            let mut p = lip(k as f32 * 0.5, -9., 0.);
            if k > 0 { p.sure = 0.; }
            p
        }).collect();
        let fit = alignment(&line);
        assert_eq!((fit[8], fit[16], fit[24]), (1., 0.5, 0.));
        assert!(fit.windows(2).all(|w| (0. ..=0.063).contains(&(w[0] - w[1]))));
        let blank = raster(&[line.clone()], &[], &vec![0; SIZE * SIZE]);
        assert_eq!(sample(&blank, 2., -9.).1, 0);
        let known = raster(&[line.clone()], &[], &vec![127; SIZE * SIZE]);
        let strength = |x| sample(&known, x, -9.).1;
        assert!(strength(0.) > strength(3.) && strength(3.) > strength(6.) && strength(6.) > strength(9.));
        for p in &mut line[9..] { p.at = Vec2::new(0., -9. + p.at.x); }
        assert_eq!(alignment(&line)[9], 0.);
        line.reverse();
        assert_eq!(alignment(&line)[line.len() - 10], 0.);
    }

    #[test]
    fn a_kerb_between_walls_does_not_gain_an_isolated_sidewalk() {
        let gate = |half: i32| (-52..=52_i32).map(|i| {
            let z = i as f32 * 0.5;
            if i.abs() > half { lip(0., z, 0.45) }
            else { Lip { kerb: 1., ..lip(0., z, 0.) } }
        }).collect::<Vec<_>>();
        let short = gate(10);
        assert_eq!(footing(&short)[52], 0.);
        assert_eq!(footing(&gate(24))[52], 1.);
        let mask = raster(&[short], &[], &vec![127; SIZE * SIZE]);
        assert_eq!(sample(&mask, 0., 0.).2, 15);
    }

    #[test]
    fn the_blend_ends_at_four_metres_but_land_and_confidence_continue() {
        let known = vec![64; SIZE * SIZE];
        let line = vec![lip(0.125, -10., 0.25), lip(0.125, 10., 0.25)];
        let mask = raster(&[line], &[], &known);
        let centre = (SIZE / 2) * SIZE + SIZE / 2;
        // A sure kerb is one also where the drivable area is not.
        assert_eq!(mask[centre - 15], [247, 128, 32, 127]);
        assert_eq!(mask[centre - 8][1], 255);
        assert_eq!(mask[centre - 16], [255, 128, 0, 0]);
        assert_eq!(mask[centre + 24], [1, 128, 0, 0]);

        let bare = raster(&[vec![], vec![Lip::default()]], &[], &[-63, 0, 72]);
        assert_eq!(&*bare, &[[1, 63, 0, 0], [255, 0, 0, 0], [255, 72, 0, 0]]);
    }

    #[test]
    fn an_island_is_land_all_the_way_in_and_road_all_around() {
        // Two arms and a round tip, open at the far end. The land is known.
        let mut line = vec![lip(1., 9., 0.14)];
        line.extend((0..=20).map(|i| {
            let (s, c) = (i as f32 * std::f32::consts::PI / 20.).sin_cos();
            lip(6. - 5. * c, -3. - 5. * s, 0.14)
        }));
        line.push(lip(11., 9., 0.14));
        let known: Vec<_> = (0..SIZE * SIZE).map(|i| {
            let p = (Vec2::new((i % SIZE) as f32, (i / SIZE) as f32) + 0.5) * CELL - SPAN * 0.5;
            let island = (p.x - 6.).abs() < 5. && p.y > -3. || p.distance(Vec2::new(6., -3.)) < 5.;
            if p.y > 9. { 0 } else if island { 127 } else { -127 }
        }).collect();
        let map = raster(&[line], &[], &known);
        for (x, z) in [(0., 0.), (12., 0.), (6., -9.)] {
            let (d, sure, h) = sample(&map, x, z);
            assert!((d + 1.).abs() < 0.2 && sure == 255 && h == 18, "{x} {z}: {d} {sure} {h}");
        }
        for (x, z) in [(2.5, 0.), (9.5, 2.), (6., -6.5)] { assert!((sample(&map, x, z).0 - 1.5).abs() < 0.2); }
        assert!(sample(&map, 6., 0.).0 > 3.9 && sample(&map, -9., 0.).0 < -3.9);
        assert_eq!(sample(&map, 6., 12.).1, 0);
    }

    #[test]
    fn planting_needs_an_extended_green_strip_on_the_far_side_of_a_high_face() {
        // Heading south the land is on the west.
        let side = |height| vec![(-6..=6).map(|z| lip(4., z as f32, height)).collect::<Vec<_>>()];
        let frame = Mat4::from_rotation_y(std::f32::consts::FRAC_PI_2);
        let placement = Placement { mask: raster(&[], &[], &[]), banks: banks(side(1.).iter()), frame, opacity: 1., carry: Default::default() };
        let mut planted = vec![];
        placement.plant(&mut planted, |_, p| p.y < -3. || p.x.abs() < 1.);
        assert!(planted.is_empty());
        placement.plant(&mut planted, |c, p| c.y > -4. && p.y > -3. && p.x > 1.);
        assert_eq!(planted.len(), 5);
        assert!(banks(side(0.14).iter()).is_empty());
    }

    #[test]
    fn registration_is_in_the_memory_frame() {
        let from = test_pose(0., 40., 7., std::f64::consts::FRAC_PI_2, false);
        let car = test_pose(0., 43., 3., 0.4, false);
        let frame = super::super::packet_frame(&crate::analysis::pose::relative(Some(&from), Some(&car)));
        let placement = Placement { mask: raster(&[], &[], &[]), banks: Rc::new([]), frame, opacity: 0.4, carry: Default::default() };
        let [u, v] = placement.rows();
        // The car itself, three metres east and four south of the origin.
        let p = Vec4::new(0., 0., 1., 0.);
        assert!((p.dot(u.into()) - (0.5 + 3. / SPAN)).abs() < 1e-5 && (p.dot(v.into()) - (0.5 + 4. / SPAN)).abs() < 1e-5);
        assert_eq!(u[3], 0.4);
        assert!((frame.transform_point3(Vec3::new(3., 0., 4.))).length() < 1e-4);
    }
}
