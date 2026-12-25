//! The mapped streets on and around a band of the driven road, as the map
//! lies where the car came past. The course draws them into the kerb of our
//! own road, once, so nothing about it changes when the map around the car
//! is drawn anew or its registration moves.
use super::kerb::{Widths, CELLS, GRID};
use super::{to_plane, to_scene, Track, BAND};
use crate::analysis::pose::PoseSample;
use crate::render::layers::bridges::ALONGSIDE;
use crate::render::layers::street_map::raster::{union, Near, Segment};
use crate::render::layers::underpass::Cuts;
use glam::Vec2;

/// Streets this far from the middle of a band matter to it, metres.
pub const REACH: f32 = 45.;
/// The map and the poses disagree by this much about our own road.
const SLACK: f32 = 1.5;
/// Kerbs further than this from a texel don't shape it.
const FAR: f32 = 12.;

/// The ground roads around a pose in its scene, and the islands of its
/// roundabouts with their radii.
#[derive(Default)]
pub struct Mapped {
    pub roads: Vec<Segment>,
    pub islands: Vec<(Vec2, f32)>,
    /// Traffic islands at crossings.
    pub refuges: Vec<[Vec2; 2]>,
    /// How many of its tiles still lack street details.
    pub coarse: usize,
}

struct Street {
    segment: Segment,
    /// Rectangle in which a texel can see this kerb.
    bounds: [Vec2; 2],
    /// How far to the right of the path its middle is in each cell
    /// of the band, if it can be our own road there.
    own: [Option<f32>; CELLS],
}

pub(super) struct Streets {
    /// What the places below count from in the pose plane.
    about: [f64; 2],
    roads: Vec<Street>,
    islands: Vec<(Vec2, f32)>,
    /// In the pose plane.
    pub refuges: Vec<[[f64; 2]; 2]>,
    /// Metres of our own road left and right of the path, 0 off the map.
    pub width: Widths,
    /// [`Mapped::coarse`].
    pub coarse: usize,
}

impl Streets {
    /// Those around `middle`, halfway along band `index`.
    pub fn new(mut mapped: Mapped, index: i64, middle: &PoseSample, track: &Track) -> Self {
        let about = [middle.east, middle.north];
        let scene = |p: [f64; 2]| Vec2::from(to_scene(middle, p).map(|v| v as f32));
        let path: Vec<Vec2> = track.points.iter().map(|&(p, _)| scene(p)).collect();
        // What passes below our bridge never meets our road, however deep.
        let cuts = Cuts::under(&mut mapped.roads, &path, &[]);
        let stations = (0..CELLS).map(|c| {
            let (p, [e, n]) = track.place(index as f64 * BAND + (c as f64 + 0.5) * GRID);
            (scene(p), (scene([p[0] + e, p[1] + n]) - scene(p)).normalize_or_zero())
        }).collect::<Vec<_>>();
        // Metres from the path to the right, where the road runs along it.
        let along = |s: &Segment, (p, dir): (Vec2, Vec2)| {
            let ab = (s.b - s.a).normalize_or_zero();
            let t = (p - s.a).dot(ab);
            (dir.perp_dot(ab).abs() < ALONGSIDE && (-0.5..=s.a.distance(s.b) + 0.5).contains(&t)).then(|| dir.perp_dot(s.a + ab * t - p))
        };
        let nearest = |s: &&Segment| stations.iter().filter_map(|&at| along(s, at)).map(f32::abs).fold(f32::INFINITY, f32::min);
        let ours = mapped.roads.iter().filter(|s| nearest(s) < s.half + 4.).min_by(|a, b| nearest(a).total_cmp(&nearest(b)));
        // Decks are part of the ground only while we drive on one.
        let lifted = ours.is_some_and(|s| s.structure);
        let mut roads = vec![];
        for s in &mapped.roads {
            if !s.structure {
                cuts.outside(s.a, s.b, |a, b| roads.push(Segment { a, b, ends: [s.ends[0] || a != s.a, s.ends[1] || b != s.b], ..*s }));
            } else if lifted && nearest(&s) < f32::INFINITY {
                roads.push(*s);
            }
        }
        let mut width = [[0.; 2]; CELLS];
        let plane = |p: Vec2| {
            let [e, n] = to_plane(middle, p.to_array().map(f64::from));
            Vec2::new((e - about[0]) as f32, (n - about[1]) as f32)
        };
        let roads = roads.into_iter().filter(|s| s.near(Vec2::ZERO).d < REACH).map(|s| {
            let mut own = [None; CELLS];
            for (c, &at) in stations.iter().enumerate() {
                let Some(right) = along(&s, at).filter(|d| d.abs() < s.half + SLACK) else { continue };
                own[c] = Some(right);
                for (w, d) in width[c].iter_mut().zip([-right, right]) { *w = f64::max(*w, (s.half + d).into()); }
            }
            let segment = Segment { a: plane(s.a), b: plane(s.b), ..s };
            let reach = Vec2::splat(segment.half + FAR);
            let bounds = [segment.a.min(segment.b) - reach, segment.a.max(segment.b) + reach];
            Street { segment, bounds, own }
        }).collect();
        let refuges = mapped.refuges.iter().map(|l| l.map(|p| to_plane(middle, p.to_array().map(f64::from)))).collect();
        Self { about, refuges, roads, islands: mapped.islands.into_iter().map(|(p, r)| (plane(p), r)).collect(), width, coarse: mapped.coarse }
    }

    /// Whether another look at the map tells the same but for centimetres.
    pub fn agrees(&self, other: &Self) -> bool {
        let same = |a: Vec2, b: Vec2| a.distance_squared(b) < 0.1 * 0.1;
        self.roads.len() == other.roads.len() && self.islands.len() == other.islands.len() && self.refuges.len() == other.refuges.len()
            && self.roads.iter().zip(&other.roads).all(|(a, b)| {
                let (a, b) = (&a.segment, &b.segment);
                same(a.a, b.a) && same(a.b, b.b) && (a.half - b.half).abs() < 0.05
            })
    }

    /// Metres past the kerb at a place `off` metres to the right of `cell` of
    /// the band, and past our own road alone. `laid` is the road the car saw
    /// there. `lip` is how far past its measured kerb the place is, and how
    /// sure: that is the edge of our own road, whatever its map says.
    pub fn past(&self, [e, n]: [f64; 2], (cell, off): (usize, f32), laid: Near, [lip, sure]: [f32; 2]) -> [f32; 2] {
        let p = Vec2::new((e - self.about[0]) as f32, (n - self.about[1]) as f32);
        let island = self.islands.iter().map(|(at, radius)| (radius + 0.6 - p.distance(*at)).clamp(0., 1.)).fold(0., f32::max);
        let mut own = Near { d: laid.d + 3. * island, ..laid };
        let mut meet = [own; 8];
        let mut count = 1;
        for street in &self.roads {
            let [lo, hi] = street.bounds;
            if (p.y < lo.y) | (p.y > hi.y) | (p.x < lo.x) | (p.x > hi.x) { continue; }
            let middle = street.own[cell];
            let near = street.segment.near(p);
            if middle.is_some() { own.d = own.d.min(near.d); }
            // The other half of a road with a median starts past our kerb.
            let other = middle.is_none_or(|m| sure > 0. && m * off.signum() > off.abs() - lip);
            if !other || near.d >= FAR { continue; }
            if count < meet.len() {
                meet[count] = near;
                count += 1;
            } else if let Some(farthest) = meet[1..].iter_mut().max_by(|a, b| a.d.total_cmp(&b.d)).filter(|m| near.d < m.d) {
                // Between many roads the nearest count, whatever their order,
                // or the paving would come and go from texel to texel.
                *farthest = near;
            }
        }
        own.d += (lip - own.d) * sure;
        meet[0] = own;
        [union(&meet[..count]), own.d]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenery::details::Class;

    fn road(a: [f32; 2], b: [f32; 2], half: f32) -> Segment {
        Segment { a: a.into(), b: b.into(), half, ends: [true; 2], structure: false, class: Class::Residential }
    }

    /// North along the band from 0 to 12 m, on a road 8 m wide that lies a
    /// metre to the right of the path, with a side street to the right.
    fn streets(roads: Vec<Segment>) -> Streets {
        let middle = PoseSample { time: 0., meters: 6., east: 0., north: 6., heading: std::f64::consts::FRAC_PI_2, gap: false };
        let track = Track::new((-40..60).map(|m| ([0., f64::from(m)], f64::from(m))).collect());
        Streets::new(Mapped { roads, ..Mapped::default() }, 0, &middle, &track)
    }

    #[test]
    fn our_road_is_as_wide_as_mapped_until_its_kerb_is_measured() {
        let map = streets(vec![road([1., 60.], [1., -60.], 4.), road([1., 0.], [60., 0.], 2.5)]);
        assert!(map.width.iter().all(|w| (w[0] - 3.).abs() < 0.01 && (w[1] - 5.).abs() < 0.01), "{:?}", map.width);
        let past = |e: f64, n: f64, lip: f32, sure: f32| {
            let laid = Near { d: e.abs() as f32 - 2.25, road: Vec2::Y * 2.25, beside: true };
            map.past([e, n], (((n / GRID) as usize).min(CELLS - 1), e as f32), laid, [e.abs() as f32 - lip, sure])[0]
        };
        assert!(past(5., 11.9, 0., 0.).abs() < 0.2 && past(-3., 11.5, 0., 0.).abs() < 0.05);
        // The kerb is a metre nearer, but the side street still joins.
        assert!((past(5., 11.5, 4., 1.) - 1.).abs() < 0.3 && past(8., 6., 4., 1.) < -2.);
        // Their corner is rounded.
        assert!(past(5.5, 9., 0., 0.) < 0.4, "{}", past(5.5, 9., 0., 0.));
    }

    #[test]
    fn the_other_half_of_our_road_goes_on_past_the_median() {
        // Mapped too close, so it passes for our own where no kerb is known.
        let map = streets(vec![road([0., 60.], [0., -60.], 3.5), road([-4.8, 60.], [-4.8, -60.], 3.5)]);
        let past = |e: f64, lip: f32, sure: f32| {
            let laid = Near { d: e.abs() as f32 - 2.25, road: Vec2::Y * 2.25, beside: true };
            map.past([e, 6.], (3, e as f32), laid, [e.abs() as f32 - lip, sure])
        };
        for sure in [0., 0.5, 1.] {
            assert!((past(-4.8, 2.9, sure)[0] + 3.5).abs() < 0.1, "{sure} {:?}", past(-4.8, 2.9, sure));
        }
        // Its paint isn't ours. Our kerb to the right is the measured one.
        assert!(past(-6., 2.9, 1.)[1] > 3. && (past(4., 2.9, 1.)[0] - 1.1).abs() < 0.1);
    }

    #[test]
    fn a_road_beside_a_place_is_paved_however_many_others_are_near() {
        // A bend of an interchange in short pieces, listed before the road.
        let bend = (0..12).map(|i| road([16., i as f32 - 6.], [16., i as f32 - 5.], 3.));
        let map = streets(bend.chain([road([1., 60.], [1., -60.], 4.), road([8., 60.], [8., -60.], 2.)]).collect());
        let laid = Near { d: 5.75, road: Vec2::Y * 2.25, beside: true };
        assert!((map.past([8., 6.], (3, 8.), laid, [0., 0.])[0] + 2.).abs() < 0.1);
    }

    #[test]
    fn a_street_under_our_bridge_stays_out() {
        let deck = Segment { structure: true, ..road([0., 40.], [0., -40.], 4.) };
        let below = road([-60., 0.], [60., 0.], 3.);
        let map = streets(vec![deck, below]);
        let own = |s: &Street| s.own.iter().any(Option::is_some);
        assert_eq!(map.roads.iter().filter(|s| own(s)).count(), 1);
        assert!(map.roads.iter().all(|s| own(s) || s.segment.near(Vec2::ZERO).d > 10.));
        // Nor does a bridge over the street we are on.
        let map = streets(vec![Segment { structure: false, ..deck }, Segment { structure: true, ..below }]);
        assert!(map.roads.len() == 1 && own(&map.roads[0]));
    }
}
