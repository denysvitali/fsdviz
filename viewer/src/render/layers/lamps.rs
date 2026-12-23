//! Street lamps: mapped ones first, otherwise a plausible row along
//! built-up streets (docs/scenery.md § Light). Positions depend only on
//! the tiles, so a lamp never moves as the car passes. Their pools are baked
//! into a ground texture that lights roads, walls and trees alike.
use crate::scenery::details::{Class, Details};
use glam::Vec2;

/// Texels of the light field and the metres it spans.
pub const SIZE: usize = 256;
pub const SPAN: f32 = 384.;
const STEP: f32 = SPAN / SIZE as f32;
/// Lamps kept, nearest the anchor first.
pub const LIMIT: usize = 160;
/// Lamps matter within this of the anchor, which trails the car by 48 m.
const REACH: f32 = 250.;
/// Inferred lamps stay this far from mapped ones and from each other.
const MAPPED: f32 = 45.;
const APART: f32 = 13.;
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
    /// 0 LED, 1 sodium.
    pub amber: f32,
    /// 0 hides the mast: the car saw road there.
    pub power: f32,
}

impl Lamp {
    fn new(at: Vec2, toward: Vec2, class: Class, old: bool) -> Self {
        let (height, arm) = match class {
            Class::Footway | Class::Cycleway | Class::Track | Class::Service | Class::Living => (4.6, 0.),
            Class::Residential | Class::Unclassified => (6.4, 0.9),
            Class::Tertiary => (7.6, 1.4),
            _ => (8.8, 1.9),
        };
        Self { at: at.into(), toward: toward.into(), height, arm, amber: f32::from(u8::from(old)), power: 0.75 + height * 0.035 }
    }

    /// Below the lantern, where the pool is centred.
    fn foot(&self) -> Vec2 {
        Vec2::from(self.at) + Vec2::from(self.toward) * self.arm
    }
}

/// About one in seven still burns sodium. `p` is in tile metres, which
/// survive a rebuild.
fn old([x, y]: [f32; 2]) -> bool {
    let h = x.to_bits().wrapping_mul(0x9e37_79b1) ^ y.to_bits().wrapping_mul(0x85eb_ca6b);
    ((h ^ (h >> 15)).wrapping_mul(0x2c1b_3c6d) >> 16).is_multiple_of(7)
}

struct Way {
    a: Vec2,
    b: Vec2,
    half: f32,
    class: Class,
}

fn gap(p: Vec2, w: &Way) -> (f32, Vec2) {
    let ab = w.b - w.a;
    let foot = w.a + ab * ((p - w.a).dot(ab) / ab.length_squared().max(1e-6)).clamp(0., 1.);
    (p.distance(foot), foot)
}

/// Whether `p` can be within `reach` of the way, by its bounds. Few are.
fn beside(p: Vec2, w: &Way, reach: f32) -> bool {
    p.x >= w.a.x.min(w.b.x) - reach && p.x <= w.a.x.max(w.b.x) + reach
        && p.y >= w.a.y.min(w.b.y) - reach && p.y <= w.a.y.max(w.b.y) + reach
}

fn half_width(class: Class, width: f32) -> f32 {
    let usual = match class {
        Class::Footway | Class::Cycleway => 1.2,
        Class::Track | Class::Service => 1.8,
        Class::Living => 2.5,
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

/// Lamps around the anchor. `clearance` is the distance beyond the drawn
/// kerb where known. No mast may stand on the driven side of the street
/// (`route`, in driving order) or in the oncoming lane beside it.
pub fn plan(tiles: &[(Place, &Details)], route: &[Vec2], left_hand: bool, clearance: impl Fn(Vec2) -> Option<f32>) -> Vec<Lamp> {
    let mut ways = vec![];
    for (place, d) in tiles {
        for road in &d.roads {
            // A mast by a bridge clears the parapet, one below it the deck.
            let half = half_width(road.class, road.width) + if road.structure { DECK } else { 0. };
            let mut last = None;
            for &p in &road.line {
                let p = place.point(p);
                if let Some(a) = last.replace(p).filter(|a: &Vec2| (*a + p).length() * 0.5 < REACH + a.distance(p) * 0.5) {
                    ways.push(Way { a, b: p, half, class: road.class });
                }
            }
        }
    }
    let carriageway = |w: &&Way| w.class >= Class::Service;
    // Metres short of clear of the driven street, and the way out.
    let driven = |p: Vec2| route.windows(2).map(|r| {
        let (d, foot) = gap(p, &Way { a: r[0], b: r[1], half: 0., class: Class::Service });
        let left = (r[1] - r[0]).perp_dot(p - foot) > 0.;
        let need = if left == left_hand { KERB_SIDE } else { FAR_SIDE };
        (d, need, foot)
    }).min_by(|a, b| a.0.total_cmp(&b.0));
    // Off every carriageway, the drawn kerb and the driven street.
    let settle = |mut at: Vec2| -> Option<Vec2> {
        if let Some((_, need, foot)) = driven(at).filter(|(d, need, _)| d < need) {
            at = foot + (at - foot).normalize_or(Vec2::Y) * (need + 0.1);
        }
        for _ in 0..2 {
            for w in ways.iter().filter(carriageway) {
                if !beside(at, w, w.half + 1.) { continue; }
                let (d, foot) = gap(at, w);
                if d < w.half + 0.6 {
                    at = foot + (at - foot).normalize_or(Vec2::Y) * (w.half + 0.9);
                }
            }
        }
        let clear = |p: Vec2| ways.iter().filter(carriageway).all(|w| !beside(p, w, w.half + 1.) || gap(p, w).0 >= w.half + 0.5)
            && clearance(p).is_none_or(|d| d > 0.3)
            && driven(p).is_none_or(|(d, need, _)| d >= need);
        clear(at).then_some(at)
    };

    let mut lamps: Vec<Lamp> = vec![];
    for (place, d) in tiles {
        for &p in &d.lamps {
            let at = place.point(p);
            if at.length() > REACH { continue; }
            let street = ways.iter().filter(|w| beside(at, w, w.half + 10.)).map(|w| (gap(at, w), w)).filter(|((d, _), w)| *d < w.half + 9.)
                .min_by(|a, b| (a.0.0 - a.1.half).total_cmp(&(b.0.0 - b.1.half)));
            let (toward, class) = street.map_or((Vec2::Y, Class::Footway), |((_, foot), w)| ((foot - at).normalize_or(Vec2::Y), w.class));
            if let Some(moved) = settle(at).filter(|q| q.distance(at) < 5.) {
                lamps.push(Lamp::new(moved, toward, class, old(p)));
            }
        }
    }
    let mapped = lamps.len();
    for (place, d) in tiles {
        for road in d.roads.iter().filter(|r| lined(r.class) && !(r.link || r.structure || r.roundabout || r.unpaved)) {
            let line: Vec<Vec2> = road.line.iter().map(|&p| place.point(p)).collect();
            for (at, toward) in row(&line, road.class, half_width(road.class, road.width)) {
                if at.length() > REACH
                    || lamps[..mapped].iter().any(|l| at.distance(l.at.into()) < MAPPED)
                    || lamps[mapped..].iter().any(|l| at.distance(l.at.into()) < APART)
                    || !built_up(at, road.class, &ways) { continue; }
                if let Some(at) = settle(at).filter(|q| q.distance(at) < 5.) {
                    lamps.push(Lamp::new(at, toward, road.class, old(road.line[0])));
                }
            }
        }
    }
    lamps.sort_by(|a, b| Vec2::from(a.at).length_squared().total_cmp(&Vec2::from(b.at).length_squared()));
    lamps.truncate(LIMIT);
    lamps
}

fn lined(class: Class) -> bool {
    (Class::Living..=Class::Primary).contains(&class)
}

/// Through roads are lit where homes are near.
fn built_up(at: Vec2, class: Class, ways: &[Way]) -> bool {
    matches!(class, Class::Living | Class::Residential)
        || ways.iter().any(|w| matches!(w.class, Class::Living | Class::Residential) && beside(at, w, 61.) && gap(at, w).0 < 60.)
}

/// Mast positions beside one street, with the direction back to it. Small
/// streets carry one row, always on the same side, wide ones alternate.
fn row(line: &[Vec2], class: Class, half: f32) -> Vec<(Vec2, Vec2)> {
    let spacing = match class {
        Class::Living => 26.,
        Class::Residential | Class::Unclassified => 32.,
        Class::Tertiary => 30.,
        _ => 27.,
    };
    let total: f32 = line.windows(2).map(|w| w[0].distance(w[1])).sum();
    // Split at every junction: a short piece is one, its lamp would crowd it.
    if total < 18. { return vec![]; }
    let count = (total / spacing).round().max(1.);
    let mut out = vec![];
    let (mut walked, mut next) = (0., 0);
    for w in line.windows(2) {
        let length = w[0].distance(w[1]);
        let along = (w[1] - w[0]).normalize_or_zero();
        while (next as f32) < count {
            let t = (next as f32 + 0.5) * total / count - walked;
            if t > length { break; }
            let side = along.perp();
            // The same compass side however the piece was digitised.
            let mut sign = if side.dot(Vec2::new(0.6, 0.8)) > 0. { 1. } else { -1. };
            if class >= Class::Tertiary && next % 2 == 1 { sign = -sign; }
            out.push((w[0] + along * t + side * (sign * (half + 1.3)), side * -sign));
            next += 1;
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
/// Work is bounded: 160 pools of at most 30 × 30 texels.
pub fn bake(lamps: &[Lamp], out: &mut Vec<[u8; 4]>) {
    // Light, amber light, light × direction.
    let mut sum = vec![[0f32; 4]; SIZE * SIZE];
    for lamp in lamps {
        let foot = lamp.foot();
        let (h, reach) = (lamp.height, (lamp.height * 2.6).min(21.));
        let toward = Vec2::from(lamp.toward);
        let cell = |v: f32| ((v / STEP + SIZE as f32 * 0.5).max(0.) as usize).min(SIZE);
        for y in cell(foot.y - reach)..cell(foot.y + reach + STEP) {
            for x in cell(foot.x - reach)..cell(foot.x + reach + STEP) {
                let p = (Vec2::new(x as f32, y as f32) + 0.5 - SIZE as f32 * 0.5) * STEP;
                let d = foot - p;
                // Street optics spread along the kerb.
                let (across, along) = (d.dot(toward), d.perp_dot(toward));
                let q = (across * across * 1.5 + along * along * 0.8).sqrt();
                let edge = (1. - (q / reach).powi(2)).max(0.);
                let light = lamp.power * edge * edge / (1. + (q / h).powi(2));
                let slope = d / (d.length_squared() + h * h * 0.35).sqrt();
                let s = &mut sum[y * SIZE + x];
                for (s, v) in s.iter_mut().zip([light, light * lamp.amber, light * slope.x, light * slope.y]) {
                    *s += v;
                }
            }
        }
    }
    let byte = |v: f32| (v.clamp(0., 1.) * 255.).round() as u8;
    out.clear();
    out.extend(sum.iter().map(|&[light, amber, x, y]| {
        let n = light.max(1e-4);
        [byte(light), byte(amber / n), byte(x / n * 0.5 + 0.5), byte(y / n * 0.5 + 0.5)]
    }));
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenery::details::Road;

    const HERE: Place = Place { x: Vec2::X, y: Vec2::Y, origin: Vec2::ZERO };

    fn road(class: Class, line: &[[f32; 2]]) -> Road {
        Road { line: line.to_vec(), class, width: 0., oneway: false, link: false, structure: false, roundabout: false, unpaved: false }
    }

    fn crossroads() -> Details {
        Details {
            roads: vec![road(Class::Residential, &[[-150., 0.], [150., 0.]]), road(Class::Tertiary, &[[0., -150.], [0., 150.]])],
            ..Default::default()
        }
    }

    #[test]
    fn inferred_lamps_line_the_streets_and_keep_off_the_carriageway() {
        let d = crossroads();
        let lamps = plan(&[(HERE, &d)], &[], false, |_| None);
        assert!((12..=20).contains(&lamps.len()), "{}", lamps.len());
        for l in &lamps {
            let [x, y] = l.at.map(f32::abs);
            assert!(y > 3.3 && x > 3.7, "{:?}", l.at);
            // The arm reaches over its own street.
            assert!(l.foot().abs().min_element() < Vec2::from(l.at).abs().min_element());
        }
        // One side of the small street, both of the wide one.
        assert!(lamps.iter().filter(|l| l.at[1].abs() < 6. && l.at[0].abs() > 9.).all(|l| l.at[1] > 0.));
        assert!([-1., 1.].iter().all(|s| lamps.iter().any(|l| l.at[0].abs() < 6. && l.at[0] * s > 0. && l.at[1].abs() > 9.)));
    }

    #[test]
    fn mapped_lamps_win_and_blocked_ones_are_left_out() {
        let mut d = crossroads();
        d.lamps = vec![[60., 1.], [-60., 30.]];
        let lamps = plan(&[(HERE, &d)], &[], false, |_| None);
        // On the street in the map: moved to its kerb.
        assert!(lamps.iter().any(|l| (l.at[0] - 60.).abs() < 0.1 && l.at[1] > 3.3 && l.at[1] < 4.5));
        assert!(!lamps.iter().any(|l| (20. ..100.).contains(&l.at[0]) && (l.at[0] - 60.).abs() > 1.));
        assert!(plan(&[(HERE, &d)], &[], false, |_| Some(-1.)).is_empty());
        // Eastbound, a lane north of the map: more room on the left.
        let driven = [Vec2::new(-200., 2.), Vec2::new(200., 2.)];
        let clear = |l: &Lamp| !(0.01 - KERB_SIDE..FAR_SIDE - 0.01).contains(&(l.at[1] - 2.));
        let lamps = plan(&[(HERE, &d)], &driven, false, |_| None);
        assert!(lamps.len() >= 3 && lamps.iter().all(clear), "{lamps:?}");
    }

    #[test]
    fn open_country_and_motorways_stay_dark() {
        let d = Details { roads: vec![road(Class::Secondary, &[[-200., 0.], [200., 0.]]), road(Class::Motorway, &[[-200., 90.], [200., 90.]])], ..Default::default() };
        assert!(plan(&[(HERE, &d)], &[], false, |_| None).is_empty());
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
        // Full at the edge of the field, without a panic.
        bake(&[Lamp { at: [191., -191.], ..lamp }, Lamp { at: [400., 0.], ..lamp }], &mut field);
        assert_eq!(field.len(), SIZE * SIZE);
    }
}
