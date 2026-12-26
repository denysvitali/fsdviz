//! Street lamps: mapped ones, or where the map has none a plausible row
//! behind the sidewalks of built-up streets (docs/scenery.md § Light). Positions depend only on
//! the tiles, so a lamp never moves as the car passes. Their pools are baked
//! into a ground texture that lights roads, walls and trees alike.
use super::rounded_byte;
use crate::scenery::details::{Class, Details};
use glam::Vec2;
use std::collections::HashMap;

/// Texels of the light field and the metres it spans.
pub const SIZE: usize = 256;
pub const SPAN: f32 = 384.;
const STEP: f32 = SPAN / SIZE as f32;
/// Lamps kept, nearest the anchor first.
pub const LIMIT: usize = 160;
/// Lamps matter within this of the anchor, which trails the car by 48 m.
const REACH: f32 = 250.;
/// Who maps a lamp maps those around it: none are made up this near one.
const MAPPED: f32 = 120.;
/// Inferred lamps stay this far from each other and from junctions, where
/// nobody can tell which corner they would stand on.
const APART: f32 = 13.;
const JUNCTION: f32 = 20.;
/// From the road to an inferred mast: past the sidewalk (ground.wgsl), also
/// where the car finds the kerb a little further out.
const BEHIND: f32 = 2.6;
/// Land this narrow between two carriageways is an island or a median.
const ISLAND: f32 = 14.;
/// From the driven line to a mast: past the kerb of a wide lane, or of the
/// oncoming one. Bends and junctions are wider than mapped.
const KERB_SIDE: f32 = 4.4;
const FAR_SIDE: f32 = 7.2;
/// A bridge's deck past the road on it, with room for the lantern's arm.
const DECK: f32 = 2.;

/// One mast, east/north metres about the anchor.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub struct Lamp {
    pub at: [f32; 2],
    /// Unit vector from the mast to its street.
    pub toward: [f32; 2],
    pub height: f32,
    /// Arm length, 0 for a post-top lantern.
    pub arm: f32,
    /// 0 neutral LED, 0.25 a warm one, 1 sodium.
    pub amber: f32,
    /// 0 hides the mast: the car saw road there.
    pub power: f32,
}

impl Lamp {
    fn new(at: Vec2, toward: Vec2, class: Class, amber: f32) -> Self {
        let (height, arm) = match class {
            Class::Footway | Class::Cycleway | Class::Track | Class::Service | Class::Restricted | Class::Living => (4.6, 0.),
            Class::Residential | Class::Unclassified => (6.4, 0.9),
            Class::Tertiary => (7.6, 1.4),
            _ => (8.8, 1.9),
        };
        Self { at: at.into(), toward: toward.into(), height, arm, amber, power: 0.55 + height * 0.035 }
    }

    /// Below the lantern, where the pool is centred.
    fn foot(&self) -> Vec2 {
        Vec2::from(self.at) + Vec2::from(self.toward) * self.arm
    }
}

/// `Lamp::amber`: about one in seven still burns sodium, and no two orders of
/// LEDs match. `p` is in tile metres, which survive a rebuild.
fn amber([x, y]: [f32; 2]) -> f32 {
    let h = x.to_bits().wrapping_mul(0x9e37_79b1) ^ y.to_bits().wrapping_mul(0x85eb_ca6b);
    let h = (h ^ (h >> 15)).wrapping_mul(0x2c1b_3c6d) >> 16;
    if h.is_multiple_of(7) { 1. } else { (h % 64) as f32 / 256. }
}

struct Way {
    a: Vec2,
    b: Vec2,
    half: f32,
    class: Class,
    /// Its corners.
    low: Vec2,
    high: Vec2,
}

impl Way {
    fn new(a: Vec2, b: Vec2, half: f32, class: Class) -> Self {
        Self { a, b, half, class, low: a.min(b), high: a.max(b) }
    }
}

/// The ways, and by a grid about the anchor those near each place, in order.
struct Ways {
    all: Vec<Way>,
    cells: Vec<Vec<u32>>,
}

impl Ways {
    const CELL: f32 = 32.;
    const ACROSS: usize = (2. * REACH / Self::CELL) as usize + 1;
    /// Farther from its edge nobody asks for a way.
    const ABOUT: f32 = 22.;

    fn new(all: Vec<Way>) -> Self {
        let mut cells = vec![vec![]; Self::ACROSS * Self::ACROSS];
        for (i, w) in all.iter().enumerate() {
            let [low, high] = [w.low - w.half - Self::ABOUT, w.high + w.half + Self::ABOUT].map(Self::cell);
            for y in low[1]..=high[1] {
                for x in low[0]..=high[0] { cells[y * Self::ACROSS + x].push(i as u32); }
            }
        }
        Self { all, cells }
    }

    /// Whatever lies past the grid belongs to its edge.
    fn cell(p: Vec2) -> [usize; 2] {
        ((p + REACH) / Self::CELL).to_array().map(|v| (v as usize).min(Self::ACROSS - 1))
    }

    fn about(&self, p: Vec2) -> impl Iterator<Item = &Way> {
        let [x, y] = Self::cell(p);
        self.cells[y * Self::ACROSS + x].iter().map(|&i| &self.all[i as usize])
    }
}

fn gap(p: Vec2, a: Vec2, b: Vec2) -> (f32, Vec2) {
    let ab = b - a;
    let foot = a + ab * ((p - a).dot(ab) / ab.length_squared().max(1e-6)).clamp(0., 1.);
    (p.distance(foot), foot)
}

/// Whether `p` can be within `reach` of the way, by its bounds. Few are.
fn beside(p: Vec2, w: &Way, reach: f32) -> bool {
    p.cmpge(w.low - reach).all() && p.cmple(w.high + reach).all()
}

fn half_width(class: Class, width: f32) -> f32 {
    let usual = match class {
        Class::Footway | Class::Cycleway => 1.2,
        Class::Track | Class::Service => 1.8,
        Class::Restricted | Class::Living => 2.5,
        Class::Residential | Class::Unclassified => 2.9,
        Class::Tertiary => 3.3,
        Class::Secondary | Class::Primary => 3.7,
        Class::Trunk | Class::Motorway => 5.5,
    };
    if width > 0. { (width * 0.5).clamp(usual * 0.7, 9.) } else { usual }
}

/// A tile placed about the anchor: `x * p.x + y * p.y + origin`.
#[derive(Clone, Copy)]
pub struct Place {
    pub x: Vec2,
    pub y: Vec2,
    pub origin: Vec2,
}

impl Place {
    fn point(&self, p: [f32; 2]) -> Vec2 {
        self.x * p[0] + self.y * p[1] + self.origin
    }
}

/// Points this near are one node of the network.
fn node(p: Vec2) -> [i32; 2] {
    (p * 2.).to_array().map(|v| v.round() as i32)
}

/// Where three arms of streets meet, or more. The map cuts streets there,
/// but also at crossings and where an attribute changes.
fn junctions(ways: &[Way]) -> HashMap<[i32; 2], Vec2> {
    let mut arms: HashMap<[i32; 2], (Vec2, Vec<Vec2>)> = HashMap::new();
    for w in ways.iter().filter(|w| w.class >= Class::Living) {
        for (from, to) in [(w.a, w.b), (w.b, w.a)] {
            let Some(out) = (to - from).try_normalize() else { continue };
            let (_, known) = arms.entry(node(from)).or_insert((from, vec![]));
            if known.iter().all(|k| k.dot(out) < 0.9) { known.push(out); }
        }
    }
    arms.into_iter().filter(|(_, (_, arms))| arms.len() > 2).map(|(k, (at, _))| (k, at)).collect()
}

/// A lit street from one junction to the next, in the same direction however
/// it was digitised.
struct Block {
    line: Vec<Vec2>,
    class: Class,
    half: f32,
    /// Whether it ends at a junction rather than where the map stops.
    ends: [bool; 2],
}

fn blocks(tiles: &[(Place, &Details)], junctions: &HashMap<[i32; 2], Vec2>) -> Vec<Block> {
    let mut pieces: Vec<Option<(Vec<Vec2>, Class, f32)>> = vec![];
    for (place, d) in tiles {
        for road in d.roads.iter().filter(|r| lined(r.class) && !(r.link || r.structure || r.roundabout || r.unpaved)) {
            let half = half_width(road.class, road.width);
            let mut line = vec![];
            for (i, p) in road.line.iter().map(|&p| place.point(p)).enumerate() {
                line.push(p);
                if i > 0 && junctions.contains_key(&node(p)) { pieces.push(Some((std::mem::replace(&mut line, vec![p]), road.class, half))); }
            }
            if line.len() > 1 { pieces.push(Some((line, road.class, half))); }
        }
    }
    let mut at: HashMap<[i32; 2], Vec<usize>> = HashMap::new();
    for (i, piece) in pieces.iter().enumerate() {
        let line = &piece.as_ref().expect("new").0;
        for p in [line[0], line[line.len() - 1]] { at.entry(node(p)).or_default().push(i); }
    }
    let mut out = vec![];
    for i in 0..pieces.len() {
        let Some((mut line, class, mut half)) = pieces[i].take() else { continue };
        for _ in 0..2 {
            // On from the last point, then the same from the first.
            while let Some(k) = Some(node(line[line.len() - 1])).filter(|k| !junctions.contains_key(k)) {
                let Some((mut more, _, width)) = at[&k].iter().find_map(|&j| pieces[j].take_if(|p| p.1 == class)) else { break };
                if node(more[0]) != k { more.reverse(); }
                line.extend(&more[1..]);
                half = half.max(width);
            }
            line.reverse();
        }
        let compass = |p: Vec2| p.dot(Vec2::new(0.6, 0.8));
        if compass(line[0]) > compass(line[line.len() - 1]) { line.reverse(); }
        let ends = [line[0], line[line.len() - 1]].map(|p| junctions.contains_key(&node(p)));
        out.push(Block { line, class, half, ends });
    }
    out
}

/// Lamps around the anchor, the mapped ones first and how many those are.
/// `clearance` is the distance beyond the drawn kerb where known. No mast
/// may stand on the driven side of the street (`route`, in driving order) or
/// in the oncoming lane beside it.
pub fn plan(tiles: &[(Place, &Details)], route: &[Vec2], left_hand: bool, clearance: impl Fn(Vec2) -> Option<f32>) -> (Vec<Lamp>, usize) {
    let mut ways = vec![];
    for (place, d) in tiles {
        for road in &d.roads {
            // A mast by a bridge clears the parapet, one below it the deck.
            let half = half_width(road.class, road.width) + if road.structure { DECK } else { 0. };
            let mut last = None;
            for &p in &road.line {
                let p = place.point(p);
                if let Some(a) = last.replace(p).filter(|a: &Vec2| (*a + p).length() * 0.5 < REACH + a.distance(p) * 0.5) {
                    ways.push(Way::new(a, p, half, road.class));
                }
            }
        }
    }
    let ways = Ways::new(ways);
    let carriageway = |w: &&Way| w.class >= Class::Service;
    // Metres short of clear of the driven street, and the way out.
    let driven = |p: Vec2| route.windows(2).map(|r| {
        let (d, foot) = gap(p, r[0], r[1]);
        let left = (r[1] - r[0]).perp_dot(p - foot) > 0.;
        let need = if left == left_hand { KERB_SIDE } else { FAR_SIDE };
        (d, need, foot)
    }).min_by(|a, b| a.0.total_cmp(&b.0));
    // Off every carriageway, the drawn kerb and the driven street, by `gap`.
    let settle = |from: Vec2, gap_to: f32| -> Option<Vec2> {
        let mut at = from;
        if let Some((_, need, foot)) = driven(at).filter(|(d, need, _)| d < need) {
            at = foot + (at - foot).normalize_or(Vec2::Y) * (need + 0.1);
        }
        for _ in 0..2 {
            for w in ways.about(from).filter(carriageway) {
                if !beside(at, w, w.half + gap_to) { continue; }
                let (d, foot) = gap(at, w.a, w.b);
                if d < w.half + gap_to {
                    at = foot + (at - foot).normalize_or(Vec2::Y) * (w.half + gap_to + 0.3);
                }
            }
        }
        let clear = |p: Vec2| ways.about(p).filter(carriageway).all(|w| !beside(p, w, w.half + gap_to) || gap(p, w.a, w.b).0 >= w.half + gap_to - 0.1)
            && clearance(p).is_none_or(|d| d > gap_to - 0.3)
            && driven(p).is_none_or(|(d, need, _)| d >= need);
        clear(at).then_some(at)
    };

    let mut lamps: Vec<Lamp> = vec![];
    for (place, d) in tiles {
        for &p in &d.lamps {
            let at = place.point(p);
            if at.length() > REACH { continue; }
            let street = ways.about(at).filter(|w| beside(at, w, w.half + 10.)).map(|w| (gap(at, w.a, w.b), w)).filter(|((d, _), w)| *d < w.half + 9.)
                .min_by(|a, b| (a.0.0 - a.1.half).total_cmp(&(b.0.0 - b.1.half)));
            let (toward, class) = street.map_or((Vec2::Y, Class::Footway), |((_, foot), w)| ((foot - at).normalize_or(Vec2::Y), w.class));
            if let Some(moved) = settle(at, 0.6).filter(|q| q.distance(at) < 5.) {
                lamps.push(Lamp::new(moved, toward, class, amber(p)));
            }
        }
    }
    nearest_first(&mut lamps);
    lamps.truncate(LIMIT);
    let mapped = lamps.len();
    let junctions = junctions(&ways.all);
    let isolated = |p: Vec2| {
        let around: Vec<Vec2> = ways.about(p).filter(|w| w.class >= Class::Living && beside(p, w, w.half + ISLAND)).filter_map(|w| {
            let (d, foot) = gap(p, w.a, w.b);
            (d < w.half + ISLAND).then(|| (foot - p).normalize_or_zero())
        }).collect();
        around.iter().any(|a| around.iter().any(|b| a.dot(*b) < -0.5))
    };
    for block in blocks(tiles, &junctions) {
        for (at, toward) in row(&block) {
            if at.length() > REACH
                || lamps[..mapped].iter().any(|l| at.distance(l.at.into()) < MAPPED)
                || lamps[mapped..].iter().any(|l| at.distance(l.at.into()) < APART)
                || junctions.values().any(|j| at.distance(*j) < JUNCTION)
                || !built_up(at, block.class, &ways.all) { continue; }
            // The road can be wider than mapped: step back until clear of it.
            let clear = (0..5).find_map(|k| settle(at - toward * k as f32, BEHIND - 0.3));
            if let Some(at) = clear.filter(|q| q.distance(at) < 5. && !isolated(*q)) {
                // A street gets the same ones throughout.
                lamps.push(Lamp::new(at, toward, block.class, amber(node(block.line[0]).map(|v| (v / 8) as f32))));
            }
        }
    }
    nearest_first(&mut lamps[mapped..]);
    lamps.truncate(LIMIT);
    (lamps, mapped)
}

fn nearest_first(lamps: &mut [Lamp]) {
    lamps.sort_by(|a, b| Vec2::from(a.at).length_squared().total_cmp(&Vec2::from(b.at).length_squared()));
}

fn lined(class: Class) -> bool {
    (Class::Living..=Class::Primary).contains(&class)
}

/// Through roads are lit where homes are near.
fn built_up(at: Vec2, class: Class, ways: &[Way]) -> bool {
    matches!(class, Class::Living | Class::Residential)
        || ways.iter().any(|w| matches!(w.class, Class::Living | Class::Residential) && beside(at, w, 61.) && gap(at, w.a, w.b).0 < 60.)
}

/// Mast positions beside one block, with the direction back to it. Small
/// streets carry one row, always on the same side, wide ones alternate.
fn row(block: &Block) -> Vec<(Vec2, Vec2)> {
    let Block { line, class, half, ends } = block;
    let spacing = match class {
        Class::Living => 26.,
        Class::Residential | Class::Unclassified => 32.,
        Class::Tertiary => 30.,
        _ => 27.,
    };
    let total: f32 = line.windows(2).map(|w| w[0].distance(w[1])).sum();
    let [from, to] = ends.map(|end| if end { JUNCTION } else { 0. });
    let room = total - from - to;
    if room < if ends[0] || ends[1] { 0. } else { 18. } { return vec![]; }
    // Evenly between two junctions. Else count from the one there is: where
    // the map stops moves with the car.
    let count = (room / spacing).round().max(1.);
    let step = if ends[0] == ends[1] { room / count } else { spacing };
    let stations: Vec<f32> = (0..count as usize).map(|k| (k as f32 + 0.5) * step).filter(|t| *t <= room)
        .map(|t| if ends[0] || !ends[1] { from + t } else { total - to - t }).collect();
    let mut out = vec![];
    let mut walked = 0.;
    for w in line.windows(2) {
        let length = w[0].distance(w[1]);
        let along = (w[1] - w[0]).normalize_or_zero();
        for (k, t) in stations.iter().enumerate().filter(|(_, t)| (walked..walked + length).contains(*t)) {
            let side = along.perp();
            // The same compass side however the street was digitised.
            let mut sign = if side.dot(Vec2::new(0.6, 0.8)) > 0. { 1. } else { -1. };
            if *class >= Class::Tertiary && k % 2 == 1 { sign = -sign; }
            out.push((w[0] + along * (t - walked) + side * (sign * (half + BEHIND)), side * -sign));
        }
        walked += length;
    }
    out
}

/// Where the town lies around the anchor: unit-bounded direction and size
/// 0..1, from the residential streets in the loaded tiles.
pub fn town(tiles: &[(Place, &Details)]) -> (Vec2, f32) {
    let (mut toward, mut near, mut total) = (Vec2::ZERO, 0., 0.);
    for (place, d) in tiles {
        for road in d.roads.iter().filter(|r| matches!(r.class, Class::Living | Class::Residential)) {
            for w in road.line.windows(2) {
                let (a, b) = (place.point(w[0]), place.point(w[1]));
                let (mid, length) = ((a + b) * 0.5, a.distance(b));
                let weight = length / (mid.length() + 200.);
                toward += mid.normalize_or_zero() * weight;
                near += weight;
                total += length;
            }
        }
    }
    (toward / near.max(1e-3), 1. - (-total / 5000.).exp())
}

/// The pools of `lamps` about the anchor (scene.wgsl `street_lamps`).
/// Work is bounded: 160 pools of at most 40 × 40 texels.
pub fn bake(lamps: &[Lamp], out: &mut Vec<[u8; 4]>) {
    // Light, amber light, light × direction.
    let mut sum = vec![[0f32; 4]; SIZE * SIZE];
    for lamp in lamps {
        let foot = lamp.foot();
        let (h, reach) = (lamp.height, (lamp.height * 3.2).min(21.));
        let toward = Vec2::from(lamp.toward);
        // Street optics spread along the kerb, a post-top lantern all around.
        let (side, kerb) = if lamp.arm > 0. { (1.2, 0.5) } else { (0.85, 0.85) };
        let extent = reach / f32::min(side, kerb).sqrt();
        let cell = |v: f32| ((v / STEP + SIZE as f32 * 0.5).max(0.) as usize).min(SIZE);
        for y in cell(foot.y - extent)..cell(foot.y + extent + STEP) {
            for x in cell(foot.x - extent)..cell(foot.x + extent + STEP) {
                let p = (Vec2::new(x as f32, y as f32) + 0.5 - SIZE as f32 * 0.5) * STEP;
                let d = foot - p;
                let (across, along) = (d.dot(toward), d.perp_dot(toward));
                let q = across * across * side + along * along * kerb;
                let edge = 1. - q / (reach * reach);
                if edge <= 0. { continue; }
                // Inverse square: the optics make up for the slant.
                let light = lamp.power * edge * edge / (1. + q / (h * h));
                let slope = d / (d.length_squared() + h * h * 0.35).sqrt();
                let s = &mut sum[y * SIZE + x];
                for (s, v) in s.iter_mut().zip([light, light * lamp.amber, light * slope.x, light * slope.y]) {
                    *s += v;
                }
            }
        }
    }
    let byte = |v: f32| rounded_byte(v.clamp(0., 1.) * 255.);
    out.clear();
    out.extend(sum.iter().map(|&[light, amber, x, y]| {
        if light == 0. { return [0, 0, 128, 128]; }
        let n = if light > 1e-4 { light } else { 1e-4 };
        [byte(light), byte(amber / n), byte(x / n * 0.5 + 0.5), byte(y / n * 0.5 + 0.5)]
    }));
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenery::details::Road;

    #[test]
    fn a_place_knows_every_way_near_it() {
        let ways: Vec<Way> = (0..400).map(|i| {
            let a = Vec2::new((i * 37 % 600) as f32 - 300., (i * 91 % 600) as f32 - 300.);
            Way::new(a, a + Vec2::new((i % 9) as f32 * 11. - 40., (i % 7) as f32 * 13. - 40.), 1. + (i % 5) as f32, Class::Service)
        }).collect();
        let ways = Ways::new(ways);
        for p in (0..500).map(|i| Vec2::new((i * 53 % 520) as f32 - 260., (i * 29 % 520) as f32 - 260.)) {
            let near = |w: &&Way| beside(p, w, w.half + Ways::ABOUT);
            let ends = |w: &Way| [w.a, w.b].map(|p| p.to_array().map(f32::to_bits));
            assert!(ways.all.iter().filter(near).map(ends).eq(ways.about(p).filter(near).map(ends)), "{p}");
        }
    }

    const HERE: Place = Place { x: Vec2::X, y: Vec2::Y, origin: Vec2::ZERO };

    fn road(class: Class, line: &[[f32; 2]]) -> Road {
        Road { line: line.to_vec(), class, width: 0., oneway: false, link: false, structure: false, roundabout: false, unpaved: false, covered: false, tunnel: false }
    }

    fn crossroads() -> Details {
        Details {
            roads: vec![road(Class::Residential, &[[-150., 0.], [0., 0.], [150., 0.]]), road(Class::Tertiary, &[[0., -150.], [0., 0.], [0., 150.]])],
            ..Default::default()
        }
    }

    #[test]
    fn inferred_lamps_stand_behind_the_sidewalk_away_from_junctions() {
        let d = crossroads();
        let (lamps, mapped) = plan(&[(HERE, &d)], &[], false, |_| None);
        assert!((10..=20).contains(&lamps.len()) && mapped == 0, "{}", lamps.len());
        for l in &lamps {
            let [x, y] = l.at.map(f32::abs);
            // Half the road, the kerb and the sidewalk: nowhere on them.
            assert!(y > 2.9 + 1.9 && x > 3.3 + 1.9, "{:?}", l.at);
            assert!(Vec2::from(l.at).length() >= JUNCTION, "{:?}", l.at);
            // The arm reaches over its own street.
            assert!(l.foot().abs().min_element() < Vec2::from(l.at).abs().min_element());
        }
        // One side of the small street, both of the wide one.
        assert!(lamps.iter().filter(|l| l.at[1].abs() < 7. && l.at[0].abs() > 9.).all(|l| l.at[1] > 0.));
        let d = Details { roads: vec![road(Class::Tertiary, &[[0., -150.], [0., 150.]]), road(Class::Living, &[[50., -150.], [50., 150.]])], ..Default::default() };
        let (lamps, _) = plan(&[(HERE, &d)], &[], false, |_| None);
        assert!([-1., 1.].iter().all(|s| lamps.iter().filter(|l| l.at[0].abs() < 7. && l.at[0] * s > 0.).count() > 3), "{lamps:?}");
        // Cut at a crossing, a block between two junctions still has its row,
        // however the map digitised it.
        let sides = [-45., 45.].map(|x| road(Class::Residential, &[[x, -30.], [x, 0.], [x, 30.]]));
        let row = |pieces: &[&[[f32; 2]]]| {
            let d = Details { roads: pieces.iter().map(|l| road(Class::Residential, l)).chain(sides.clone()).collect(), ..Default::default() };
            let mut at: Vec<_> = plan(&[(HERE, &d)], &[], false, |_| None).0.iter().map(|l| l.at.map(|v| (v * 8.).round() as i32)).collect();
            at.sort_unstable();
            at
        };
        let whole = row(&[&[[-45., 0.], [45., 0.]]]);
        assert_eq!(whole.len(), 2, "{whole:?}");
        assert_eq!(whole, row(&[&[[10., 0.], [-45., 0.]], &[[10., 0.], [45., 0.]]]));
    }

    #[test]
    fn nothing_is_made_up_on_a_median_or_between_the_arms_of_a_hairpin() {
        // Two carriageways 14 m apart, and a street of its own further north.
        let homes = road(Class::Residential, &[[-150., 60.], [150., 60.]]);
        let d = Details { roads: vec![road(Class::Primary, &[[-150., 0.], [150., 0.]]), road(Class::Primary, &[[150., 14.], [-150., 14.]]), homes], ..Default::default() };
        let (lamps, _) = plan(&[(HERE, &d)], &[], false, |_| None);
        assert!(lamps.len() > 8 && !lamps.iter().any(|l| (0. ..14.).contains(&l.at[1])), "{lamps:?}");
        // The arms close at the west end.
        let d = Details { roads: vec![road(Class::Residential, &[[120., 0.], [0., 0.], [-6., 8.], [0., 16.], [120., 20.]])], ..Default::default() };
        let (lamps, _) = plan(&[(HERE, &d)], &[], false, |_| None);
        assert!(!lamps.is_empty() && !lamps.iter().any(|l| l.at[0] > 0. && (0. ..16.).contains(&l.at[1])), "{lamps:?}");
    }

    #[test]
    fn mapped_lamps_win_and_blocked_ones_are_left_out() {
        let mut d = crossroads();
        d.lamps = vec![[60., 1.], [-60., 30.]];
        let (lamps, mapped) = plan(&[(HERE, &d)], &[], false, |_| None);
        assert_eq!(mapped, 2);
        // On the street in the map: moved to its kerb.
        assert!(lamps[..2].iter().any(|l| (l.at[0] - 60.).abs() < 0.1 && l.at[1] > 3.3 && l.at[1] < 4.5));
        // The mapper was here: nothing is added around them.
        assert!(lamps[2..].iter().all(|l| d.lamps.iter().all(|&m| Vec2::from(l.at).distance(m.into()) >= MAPPED)), "{lamps:?}");
        assert!(plan(&[(HERE, &d)], &[], false, |_| Some(-1.)).0.is_empty());
        // Eastbound, a lane north of the map: more room on the left.
        d.lamps.clear();
        let driven = [Vec2::new(-200., 2.), Vec2::new(200., 2.)];
        let clear = |l: &Lamp| !(0.01 - KERB_SIDE..FAR_SIDE - 0.01).contains(&(l.at[1] - 2.));
        let (lamps, _) = plan(&[(HERE, &d)], &driven, false, |_| None);
        assert!(lamps.len() >= 3 && lamps.iter().all(clear), "{lamps:?}");
    }

    #[test]
    fn open_country_and_motorways_stay_dark() {
        let d = Details { roads: vec![road(Class::Secondary, &[[-200., 0.], [200., 0.]]), road(Class::Motorway, &[[-200., 90.], [200., 90.]])], ..Default::default() };
        assert!(plan(&[(HERE, &d)], &[], false, |_| None).0.is_empty());
        assert_eq!(town(&[(HERE, &d)]).1, 0.);
        let east = Place { origin: Vec2::X * 600., ..HERE };
        let (toward, size) = town(&[(east, &crossroads())]);
        assert!(toward.x > 0.9 && size > 0. && size < 1.);
    }

    #[test]
    fn pools_are_bright_below_the_lantern_and_point_back_to_it() {
        let lamp = Lamp { at: [0.; 2], toward: [1., 0.], height: 6., arm: 1., amber: 1., power: 1. };
        let mut field = vec![];
        bake(&[lamp], &mut field);
        let at = |x: f32, y: f32| field[(y / STEP + 128.) as usize * SIZE + (x / STEP + 128.) as usize];
        assert!(at(1., 0.)[0] > 200 && at(8., 0.)[0] < at(1., 0.)[0] && at(40., 0.)[0] == 0);
        assert!(at(8., 0.)[2] < 90 && at(-7., 0.)[2] > 165 && at(1., 0.)[1] == 255);
        // Farther along the kerb than across it. The next lamp's pool begins
        // before this one ends.
        assert!(at(1., 14.)[0] > at(15., 0.)[0] && at(1., 15.)[0] > 20);
        // Full at the edge of the field, without a panic.
        bake(&[Lamp { at: [191., -191.], ..lamp }, Lamp { at: [400., 0.], ..lamp }], &mut field);
        assert_eq!(field.len(), SIZE * SIZE);
    }
}
