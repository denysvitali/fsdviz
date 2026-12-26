//! How far the chase camera pulls out for the junction we drive through.
//! The map tells where it is. What the camera wants is worked out ten times a
//! second of the drive from the poses up to then, and averaged over the last
//! seconds. So it moves evenly, and a seek shows what playing does.
use crate::analysis::geometry::smoothstep;
use crate::analysis::pose::{through as up_to, PoseSample};
use crate::analysis::route::Pose;
use crate::render::layers::street_map::junctions::{through, Cluster, Near, Passage, Step};
use crate::scenery::details::Class;
use glam::Vec2;
use std::collections::VecDeque;

/// Seconds between looks, and over how many the camera averages them.
const EVERY: f64 = 0.1;
const MEMORY: f64 = 3.2;
/// Metres of road looked at behind and ahead.
const BEHIND: f64 = 100.;
const AHEAD: f32 = 130.;
/// Metres before the stop line where it starts and is all there, and the
/// seconds before for those who drive faster.
const START: f32 = 60.;
const THERE: f32 = 18.;
const EARLY: f32 = 4.8;
/// Metres after a junction until it is out of mind.
const AFTER: f32 = 18.;
/// Metres of road between two junctions over which the camera stays out, and
/// over which it no longer does.
const HOLD: [f32; 2] = [50., 95.];
/// Even one that fits as it is gets a look from above.
const LEAST: f32 = 0.4;

/// How far out the camera is, 0 to 1, and what it looks at then, in the
/// scene's x and z.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct JunctionView {
    pub pull: f32,
    pub aim: Vec2,
}

/// What lies behind draws the view back to the car, no farther.
fn onward(aim: Vec2) -> Vec2 {
    Vec2::new(aim.x, 0.5 * (aim.y - aim.y.hypot(8.)))
}

/// What the camera wants at one moment: how far out, and what it looks at in
/// the plane of the poses.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Wish {
    pull: f32,
    at: [f64; 2],
}

/// Looks at the drive, one after the other.
#[derive(Default)]
pub struct Lookout {
    wishes: VecDeque<(i64, Wish)>,
    /// The time and map of the last frame.
    seen: Option<(f64, u64)>,
}

/// Between the plane of the poses and the metres of a [`Near`]: a rotation,
/// then a shift. The scale of the map is within a thousandth.
#[derive(Clone, Copy, Debug)]
pub struct Place {
    pub pose: PoseSample,
    /// Scene to map.
    pub to_map: glam::Affine2,
}

impl Place {
    fn map(&self, east: f64, north: f64) -> Vec2 {
        let [x, z] = self.pose.to_scene([east, north]);
        self.to_map.transform_point2(Vec2::new(x as f32, z as f32))
    }

    fn plane(&self, at: Vec2) -> [f64; 2] {
        let p = self.to_map.inverse().transform_point2(at);
        let (s, c) = self.pose.heading.sin_cos();
        let (x, z) = (f64::from(p.x), f64::from(p.y));
        [self.pose.east + x * s - z * c, self.pose.north - x * c - z * s]
    }
}

/// The importance of a junction to someone who drives through.
fn weight(cluster: &Cluster, passage: &Passage, kmh: f32) -> f32 {
    if cluster.roundabout() { return 1. - smoothstep(kmh, 75., 100.); }
    let size: f32 = match passage.across {
        Some(Class::Primary | Class::Secondary | Class::Trunk | Class::Motorway) => 1.,
        Some(Class::Tertiary) => 0.85,
        Some(Class::Unclassified) => 0.5,
        Some(Class::Residential) => 0.3,
        Some(_) => 0.15,
        None => return 0.,
    };
    // Where the road ends we have to turn. Who has priority on a fast road
    // drives by.
    if passage.on { size * (1. - smoothstep(kmh, 55., 80.)) } else { size.max(0.6) }
}

/// What the camera wants after `route`, all of the drive there is by then.
/// `fit`: how far out it has to be to show some points, looking at another.
fn wish<P: Pose>(route: &[P], kmh: f32, near: &Near, place: &Place, fit: &impl Fn(&[Vec2], Vec2) -> f32) -> Wish {
    let none = Wish::default();
    let Some(now) = route.last().filter(|p| p.heading().is_finite()) else { return none };
    let car = place.map(now.east(), now.north());
    let toward = |p: &P| {
        let (s, c) = p.heading().sin_cos();
        (place.map(p.east() + c, p.north() + s) - place.map(p.east(), p.north())).normalize_or(Vec2::Y)
    };
    let heading = toward(now);
    // Where we came from.
    let mut way: Vec<(Step, bool)> = vec![];
    let mut last = now;
    for p in route.iter().rev() {
        let back = now.meters() - p.meters();
        if back > BEHIND || last.gap() { break; }
        if last.meters() - p.meters() >= 4. && p.heading().is_finite() {
            way.push((Step { at: place.map(p.east(), p.north()), meters: -back as f32 }, near.structure(place.map(p.east(), p.north()), toward(p))));
        }
        if last.meters() - p.meters() >= 4. || p.gap() { last = p; }
    }
    way.reverse();
    way.push((Step { at: car, meters: 0. }, near.structure(car, heading)));
    let mut ahead = vec![];
    near.ahead(car, heading, AHEAD, &mut ahead);
    way.extend(ahead.into_iter().skip(1));

    let early = START.max(EARLY * kmh / 3.6);
    let mut met: Vec<([f32; 2], f32, Vec2)> = near.clusters.iter().filter_map(|cluster| {
        let passage = through(cluster, &way)?;
        let (span, weight) = (passage.span, weight(cluster, &passage, kmh));
        if weight < 0.02 || span[0] > early + HOLD[1] || span[1] < -AFTER - HOLD[1] { return None; }
        // As seen from the stop line, and from the side of a roundabout.
        let seen = |(stand, dir): (Vec2, Vec2)| {
            let (lo, hi) = cluster.outline.iter().fold((stand, stand), |(lo, hi), &p| (lo.min(p), hi.max(p)));
            let middle = (lo + hi) * 0.5;
            // Map metres to the scene of a car standing there.
            let scene = |p: Vec2| { let d = p - stand; Vec2::new(d.dot(-dir.perp()), -d.dot(dir)) };
            let points: Vec<Vec2> = cluster.outline.iter().map(|&p| scene(p)).collect();
            (fit(&points, onward(scene(middle))), middle)
        };
        let line = along(&way, span[0])?;
        let (mut pull, middle) = seen(line);
        if let Some(ring) = cluster.parts.iter().find(|j| j.ring > 0.) {
            let out = (line.0 - ring.at).normalize_or(Vec2::X);
            pull = pull.max(seen((ring.at + out * (ring.ring - 3.), out.perp())).0);
        }
        Some((span, pull.max(LEAST) * weight, middle))
    }).collect();
    met.sort_by(|a, b| a.0[0].total_cmp(&b.0[0]));
    let mut found = vec![];
    for (i, &([from, to], pull, at)) in met.iter().enumerate() {
        let share = if from > 0. { 1. - smoothstep(from, THERE, early) } else { 1. - smoothstep(-to, 0., AFTER) };
        found.push((pull * share, at));
        if let Some(&([next, _], then, there)) = met.get(i + 1).filter(|n| to < 0. && n.0[0] > 0.) {
            let share = -to / (next - to);
            found.push((pull.min(then) * (1. - smoothstep(next - to, HOLD[0], HOLD[1])), at.lerp(there, share)));
        }
    }
    let pull = found.iter().map(|f| f.0).fold(0., f32::max);
    if pull <= 0. { return none; }
    let sum: f32 = found.iter().map(|f| f.0).sum();
    Wish { pull, at: place.plane(found.iter().map(|f| f.1 * f.0).sum::<Vec2>() / sum) }
}

/// The place and direction so many metres along a way.
fn along(way: &[(Step, bool)], meters: f32) -> Option<(Vec2, Vec2)> {
    way.windows(2).find(|w| w[1].0.meters >= meters).map(|w| {
        let (a, b) = (w[0].0, w[1].0);
        let share = ((meters - a.meters) / (b.meters - a.meters).max(1e-3)).clamp(0., 1.);
        (a.at.lerp(b.at, share), (b.at - a.at).normalize_or(Vec2::Y))
    })
}

impl Lookout {
    /// The view at `time`. `speed` is in km/h.
    pub fn at<P: Pose>(
        &mut self, time: f64, route: &[P], speed: impl Fn(f64) -> f32, near: &Near, place: &Place, fit: impl Fn(&[Vec2], Vec2) -> f32,
    ) -> JunctionView {
        // A map that arrives in a paused replay counts for the past as well.
        if self.seen.replace((time, near.version)).is_some_and(|(t, v)| t == time && v != near.version) { self.wishes.clear(); }
        let first = ((time - MEMORY) / EVERY).floor() as i64 + 1;
        let last = (time / EVERY).floor() as i64;
        self.wishes.retain(|w| (first..=last).contains(&w.0));
        // Not across a seek that lands near.
        if self.wishes.iter().zip(first..).any(|(w, k)| w.0 != k) { self.wishes.clear(); }
        let known = self.wishes.len() as i64;
        for k in first + known..=last {
            let t = k as f64 * EVERY;
            let wish = if near.clusters.is_empty() { Wish::default() } else { wish(up_to(route, t), speed(t), near, place, &fit) };
            self.wishes.push_back((k, wish));
        }
        let (mut all, mut pull, mut aim) = (0., 0., [0.; 2]);
        for &(k, w) in &self.wishes {
            let share = (time - k as f64 * EVERY) / MEMORY;
            let share = 1. - (std::f64::consts::TAU * share).cos();
            all += share;
            pull += share * f64::from(w.pull);
            aim = [0, 1].map(|i| aim[i] + share * f64::from(w.pull) * w.at[i]);
        }
        if pull <= 1e-4 * all { return JunctionView::default(); }
        let [x, z] = place.pose.to_scene(aim.map(|v| v / pull));
        JunctionView { pull: (pull / all) as f32, aim: onward(Vec2::new(x as f32, z as f32)) }
    }
}

#[cfg(test)]
mod tests;
