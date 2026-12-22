//! Overture `transportation`: classified roads. Attributes apply to parts
//! of a segment (`between`, fractions of its length), so it is cut there.
use super::{feature, layer, lines, Value};
use crate::scenery::details::{Class, Details, Road};
use serde::Deserialize;

pub const LAYER: &[u8] = b"segment";
/// Features decoded per frame, and their points.
const BATCH: usize = 1024;
const POINTS: usize = 1 << 16;
const ROADS: usize = 1 << 15;
/// Rules read per attribute.
const RULES: usize = 64;

type Line = Vec<[f32; 2]>;

#[derive(Deserialize)]
struct Rule<T> {
    #[serde(default)]
    between: Option<[f32; 2]>,
    #[serde(alias = "values")]
    value: T,
}

#[derive(Deserialize)]
struct Access<'a> {
    #[serde(default)]
    between: Option<[f32; 2]>,
    access_type: &'a str,
    #[serde(borrow, default)]
    when: Option<When<'a>>,
}

#[derive(Deserialize)]
struct When<'a> {
    #[serde(borrow, default)]
    heading: Option<&'a str>,
    #[serde(borrow, default)]
    mode: Option<Vec<&'a str>>,
}

/// Values with the part of the segment they hold for.
type Parts<T> = Vec<([f32; 2], T)>;

fn whole(between: Option<[f32; 2]>) -> [f32; 2] {
    between.unwrap_or([0., 1.])
}

fn rules<'a, T: Deserialize<'a>>(json: &'a [u8]) -> Parts<T> {
    let list: Vec<Rule<T>> = serde_json::from_slice(json).unwrap_or_default();
    list.into_iter().take(RULES).map(|r| (whole(r.between), r.value)).collect()
}

/// Headings closed to cars: true for travel against the line.
fn closed(json: &[u8]) -> Parts<bool> {
    let list: Vec<Access> = serde_json::from_slice(json).unwrap_or_default();
    let cars = |w: &When| w.mode.as_ref().is_none_or(|m| m.iter().any(|m| matches!(*m, "vehicle" | "motor_vehicle" | "car")));
    list.into_iter().take(RULES).filter(|a| a.access_type == "denied").filter_map(|a| {
        let when = a.when.filter(cars)?;
        Some((whole(a.between), match when.heading? { "backward" => true, "forward" => false, _ => return None }))
    }).collect()
}

fn class(name: &[u8]) -> Option<Class> {
    Some(match name {
        b"motorway" => Class::Motorway,
        b"trunk" => Class::Trunk,
        b"primary" => Class::Primary,
        b"secondary" => Class::Secondary,
        b"tertiary" => Class::Tertiary,
        b"unclassified" => Class::Unclassified,
        b"residential" => Class::Residential,
        b"living_street" => Class::Living,
        b"service" => Class::Service,
        b"track" | b"bridleway" => Class::Track,
        b"cycleway" => Class::Cycleway,
        b"footway" | b"path" | b"steps" | b"pedestrian" => Class::Footway,
        _ => return None,
    })
}

#[derive(Default)]
struct Rules<'a> {
    flags: Parts<Vec<&'a str>>,
    surface: Parts<&'a str>,
    width: Parts<f32>,
    closed: Parts<bool>,
}

impl<'a> Rules<'a> {
    fn cuts(&self) -> Vec<f32> {
        fn ends<T>(parts: &Parts<T>) -> impl Iterator<Item = f32> + '_ {
            parts.iter().flat_map(|p| p.0)
        }
        let mut cuts: Vec<f32> = ends(&self.flags).chain(ends(&self.surface)).chain(ends(&self.width))
            .chain(ends(&self.closed)).chain([0., 1.])
            .filter(|c| (0.0..=1.).contains(c)).collect();
        cuts.sort_unstable_by(f32::total_cmp);
        cuts.dedup_by(|a, b| *a - *b < 1e-4);
        cuts
    }
}

/// What holds at a fraction of the segment, or over most of it when the
/// tile clipped the line and fractions no longer locate anything.
#[derive(Clone, Copy)]
enum At {
    Fraction(f32),
    Mostly,
}

impl At {
    fn any<T>(self, parts: &Parts<T>, wanted: impl Fn(&T) -> bool) -> bool {
        let mut hits = parts.iter().filter(|(_, v)| wanted(v)).map(|(b, _)| *b);
        match self {
            At::Fraction(f) => hits.any(|[a, b]| (a..=b).contains(&f)),
            At::Mostly => hits.map(|[a, b]| b - a).sum::<f32>() > 0.5,
        }
    }

    fn value(self, parts: &Parts<f32>) -> f32 {
        parts.iter().find(|([a, b], _)| match self {
            At::Fraction(f) => (*a..=*b).contains(&f),
            At::Mostly => b - a > 0.5,
        }).map_or(0., |p| p.1)
    }
}

fn road(line: Line, class: Class, soft: bool, rules: &Rules, at: At) -> Road {
    let flag = |name| at.any(&rules.flags, |f| f.contains(&name));
    let unpaved = at.any(&rules.surface, |s| matches!(*s, "unpaved" | "gravel" | "dirt"));
    let paved = at.any(&rules.surface, |s| matches!(*s, "paved" | "paving_stones" | "metal"));
    let (back, ahead) = (at.any(&rules.closed, |b| *b), at.any(&rules.closed, |b| !b));
    let width = at.value(&rules.width);
    let mut road = Road {
        line,
        class,
        width: if (0.5..=60.).contains(&width) { width } else { 0. },
        oneway: back != ahead,
        link: flag("is_link"),
        // A level alone is often tagged on roads that never leave the ground.
        structure: flag("is_bridge") || flag("is_tunnel"),
        roundabout: false,
        unpaved: unpaved || (soft && !paved),
    };
    // A one-way line runs with its traffic.
    if ahead && !back { road.line.reverse(); }
    road
}

/// Cuts `line` at sorted fractions of its length, 0 and 1 included.
fn split(line: &[[f32; 2]], cuts: &[f32]) -> Vec<(f32, Line)> {
    let length = |w: &[[f32; 2]]| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
    let total: f32 = line.windows(2).map(length).sum();
    let mut out = vec![];
    let (mut piece, mut done, mut next) = (vec![line[0]], 0., 1);
    for w in line.windows(2) {
        let step = length(w);
        while next + 1 < cuts.len() && cuts[next] * total <= done + step {
            let t = if step > 0. { ((cuts[next] * total - done) / step).clamp(0., 1.) } else { 0. };
            let p = [w[0][0] + (w[1][0] - w[0][0]) * t, w[0][1] + (w[1][1] - w[0][1]) * t];
            piece.push(p);
            out.push(((cuts[next - 1] + cuts[next]) * 0.5, std::mem::replace(&mut piece, vec![p])));
            next += 1;
        }
        piece.push(w[1]);
        done += step;
    }
    out.push(((cuts[next - 1] + 1.) * 0.5, piece));
    for (_, piece) in &mut out { piece.dedup(); }
    out.retain(|(_, piece)| piece.len() > 1);
    out
}

/// The parts of a line inside the tile, so neighbours meet without overlap.
pub fn clip(line: &[[f32; 2]]) -> Vec<Line> {
    let mut out: Vec<Line> = vec![];
    let mut open = false;
    for w in line.windows(2) {
        let (mut t0, mut t1) = (0f32, 1f32);
        for (a, b) in w[0].into_iter().zip(w[1]) {
            let d = b - a;
            if d == 0. {
                if !(0.0..=1.).contains(&a) { t1 = -1.; }
            } else {
                let (n, f) = ((-a / d).min((1. - a) / d), (-a / d).max((1. - a) / d));
                (t0, t1) = (t0.max(n), t1.min(f));
            }
        }
        if t0 >= t1 {
            open = false;
            continue;
        }
        let at = |t: f32| if t == 1. { w[1] } else { [w[0][0] + (w[1][0] - w[0][0]) * t, w[0][1] + (w[1][1] - w[0][1]) * t] };
        if !open || t0 > 0. { out.push(vec![at(t0)]); }
        if let Some(l) = out.last_mut() { l.push(at(t1)); }
        open = t1 == 1.;
    }
    out
}

/// Adds the roads of one [`BATCH`] of features. False after the last.
pub fn decode(tile: &[u8], batch: usize, roads: &mut Vec<Road>) -> bool {
    let Ok(Some(layer)) = layer(tile, LAYER) else { return false };
    let mut points = POINTS;
    for f in layer.features.iter().skip(batch * BATCH).take(BATCH) {
        if roads.len() >= ROADS || points == 0 { break; }
        let Ok((2, tags, geom)) = feature(f) else { continue };
        let (mut kind, mut soft, mut crosswalk) = (None, false, false);
        let mut rule = Rules::default();
        let read = layer.tags(tags, |key, value| {
            let Value::Text(t) = value else { return };
            match key {
                b"class" => (kind, soft) = (class(t), matches!(t, b"track" | b"path" | b"bridleway")),
                b"subclass" => crosswalk = t == b"crosswalk",
                b"road_flags" => rule.flags = rules(t),
                b"road_surface" => rule.surface = rules(t),
                b"width_rules" => rule.width = rules(t),
                b"access_restrictions" => rule.closed = closed(t),
                _ => {}
            }
        });
        // Crosswalks come as points, with their markings.
        let (Ok(()), Some(kind), false) = (read, kind, crosswalk) else { continue };
        let mut parts = vec![];
        let _ = lines(geom, layer.scale, &mut points, |line| {
            parts.push(line);
            Ok(())
        });
        let inside = |p: Option<&[f32; 2]>| p.is_some_and(|p| p.iter().all(|v| (0.0..=1.).contains(v)));
        if parts.len() == 1 && inside(parts[0].first()) && inside(parts[0].last()) {
            roads.extend(split(&parts[0], &rule.cuts()).into_iter().map(|(at, line)| road(line, kind, soft, &rule, At::Fraction(at))));
        } else {
            roads.extend(parts.into_iter().map(|line| road(line, kind, soft, &rule, At::Mostly)));
        }
    }
    roads.len() < ROADS && layer.features.len() > (batch + 1) * BATCH
}

/// The last step marks roundabouts, then clips: loops need the tile's
/// buffer, drawing must not.
pub fn finish(roads: Vec<Road>, width: f32, out: &mut Details) {
    for road in super::roundabouts::mark(roads, width) {
        out.roads.extend(clip(&road.line).into_iter().map(|line| Road { line, ..road }));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn attributes_hold_for_their_part_of_the_segment() {
        let rule = Rules {
            flags: rules(br#"[{"between":[0.5,1.0],"values":["is_bridge"]}]"#),
            width: rules(br#"[{"value":4.5}]"#),
            closed: closed(br#"[{"access_type":"denied","when":{"heading":"forward"}},{"access_type":"denied","when":{"heading":"backward","mode":["bicycle"]}}]"#),
            ..Rules::default()
        };
        let line = [[0., 0.], [0.2, 0.], [0.4, 0.]];
        let roads: Vec<Road> = split(&line, &rule.cuts()).into_iter()
            .map(|(at, l)| road(l, Class::Service, false, &rule, At::Fraction(at))).collect();
        assert_eq!(roads.iter().map(|r| r.structure).collect::<Vec<_>>(), [false, true]);
        assert_eq!(roads[0].line, [[0.2, 0.], [0., 0.]]);
        assert!(roads.iter().all(|r| r.oneway && r.width == 4.5));
        assert!(!road(line.to_vec(), Class::Service, false, &rule, At::Mostly).structure);
        assert!(rules::<f32>(b"[{").is_empty());
    }

    #[test]
    fn clipping_meets_the_neighbour_at_the_edge() {
        let line = [[0.5, 0.5], [1.5, 0.5], [1.5, 0.7], [0.5, 0.7], [0.4, 0.7]];
        assert_eq!(clip(&line), [vec![[0.5, 0.5], [1., 0.5]], vec![[1., 0.7], [0.5, 0.7], [0.4, 0.7]]]);
        assert!(clip(&[[1.2, 0.], [1.2, 1.]]).is_empty());
    }
}
