//! Overture `transportation`: classified roads. Attributes apply to parts
//! of a segment (`between`, fractions of its length), so it is cut there.
use super::{feature, id, layer, lines, Value};
use crate::scenery::{details::{Class, Details, Fence, Road}, TileId};
use serde::Deserialize;
use std::collections::HashMap;

pub const LAYER: &[u8] = b"segment";
/// Features decoded per frame, and their points.
const BATCH: usize = 1024;
const POINTS: usize = 1 << 16;
const ROADS: usize = 1 << 15;
/// Rules read per attribute.
const RULES: usize = 64;

pub(super) type Line = Vec<[f32; 2]>;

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
    #[serde(borrow, default)]
    recognized: Option<Vec<&'a str>>,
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

#[derive(Clone, Copy, PartialEq, Eq)]
enum Limit {
    NoForward,
    NoBackward,
    Private,
}

/// A private access rule can coexist with either one-way restriction.
fn access(json: &[u8]) -> Parts<Limit> {
    let list: Vec<Access> = serde_json::from_slice(json).unwrap_or_default();
    let cars = |w: &When| w.mode.as_ref().is_none_or(|m| m.iter().any(|m| matches!(*m, "vehicle" | "motor_vehicle" | "car")));
    list.into_iter().take(RULES).filter_map(|a| {
        let when = a.when.filter(cars)?;
        let limit = match a.access_type {
            "denied" if when.heading == Some("backward") => Limit::NoBackward,
            "denied" if when.heading == Some("forward") => Limit::NoForward,
            "allowed" if when.recognized.is_some_and(|v| v.contains(&"as_private")) => Limit::Private,
            _ => return None,
        };
        Some((whole(a.between), limit))
    }).collect()
}

pub(super) fn class(name: &[u8]) -> Option<Class> {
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
    level: Parts<f32>,
    width: Parts<f32>,
    access: Parts<Limit>,
}

impl<'a> Rules<'a> {
    fn cuts(&self) -> Vec<f32> {
        fn ends<T>(parts: &Parts<T>) -> impl Iterator<Item = f32> + '_ {
            parts.iter().flat_map(|p| p.0)
        }
        let mut cuts: Vec<f32> = ends(&self.flags).chain(ends(&self.surface)).chain(ends(&self.level)).chain(ends(&self.width))
            .chain(ends(&self.access)).chain([0., 1.])
            .filter(|c| (0.0..=1.).contains(c)).collect();
        cuts.sort_unstable_by(f32::total_cmp);
        cuts.dedup_by(|a, b| *a - *b < 1e-4);
        cuts
    }
}

/// The segments that cross tile borders and have rules for a part of them.
/// Only the tiles together tell how long one is, so where its parts lie.
#[derive(Default)]
pub struct Borders {
    /// By feature: metres inside a tile, and which of its ends are there.
    seen: HashMap<u64, Vec<(TileId, f32, [bool; 2])>>,
    /// Tiles read before a neighbour changed the length of one of theirs.
    pub outdated: Vec<TileId>,
}

impl Borders {
    fn whole(&self, feature: u64) -> Option<f32> {
        let seen = self.seen.get(&feature)?;
        [0, 1].iter().all(|&e| seen.iter().any(|s| s.2[e])).then(|| seen.iter().map(|s| s.1).sum())
    }

    /// The length of the whole segment in metres, once both ends were seen.
    fn note(&mut self, feature: u64, tile: TileId, metres: f32, ends: [bool; 2]) -> Option<f32> {
        let before = self.whole(feature);
        let seen = self.seen.entry(feature).or_default();
        if !seen.iter().any(|s| s.0 == tile) { seen.push((tile, metres, ends)); }
        let whole = self.whole(feature);
        if whole != before { self.outdated.extend(self.seen[&feature].iter().map(|s| s.0).filter(|t| *t != tile)); }
        whole
    }
}

/// What holds at a fraction of the segment, or over most of it while nothing
/// tells which part of it the tile shows.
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
    let limit = |what| at.any(&rules.access, |l| *l == what);
    let (back, ahead) = (limit(Limit::NoBackward), limit(Limit::NoForward));
    let class = if class == Class::Residential && limit(Limit::Private) { Class::Restricted } else { class };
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
        covered: flag("is_covered") && !flag("is_bridge") && !flag("is_tunnel") && !at.any(&rules.level, |l| *l < 0.),
        tunnel: flag("is_tunnel"),
    };
    // A one-way line runs with its traffic.
    if ahead && !back { road.line.reverse(); }
    road
}

fn step(w: &[[f32; 2]]) -> f32 {
    (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])
}

pub(super) fn length(line: &[[f32; 2]]) -> f32 {
    line.windows(2).map(step).sum()
}

/// The roads of a line that is this part of its segment.
fn roads(line: &[[f32; 2]], [from, to]: [f32; 2], class: Class, soft: bool, rules: &Rules) -> Vec<Road> {
    let mut cuts: Vec<f32> = rules.cuts().into_iter().filter(|c| (from..to).contains(c)).map(|c| (c - from) / (to - from)).collect();
    if cuts.first().is_none_or(|c| *c > 0.) { cuts.insert(0, 0.); }
    cuts.push(1.);
    split(line, &cuts).into_iter().map(move |(at, line)| road(line, class, soft, rules, At::Fraction(from + at * (to - from)))).collect()
}

/// Cuts `line` at sorted fractions of its length, 0 and 1 included.
fn split(line: &[[f32; 2]], cuts: &[f32]) -> Vec<(f32, Line)> {
    let total = length(line);
    let mut out = vec![];
    let (mut piece, mut done, mut next) = (vec![line[0]], 0., 1);
    for w in line.windows(2) {
        let step = step(w);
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
pub fn decode(tile: &[u8], at: TileId, batch: usize, borders: &mut Borders, out: &mut Vec<Road>) -> bool {
    let Ok(Some(layer)) = layer(tile, LAYER) else { return false };
    let mut points = POINTS;
    for f in layer.features.iter().skip(batch * BATCH).take(BATCH) {
        if out.len() >= ROADS || points == 0 { break; }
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
                b"level_rules" => rule.level = rules(t),
                b"access_restrictions" => rule.access = access(t),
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
        let (Some(first), Some(last)) = (parts.first(), parts.last()) else { continue };
        let ends = [inside(first.first()), inside(last.last())];
        if parts.len() == 1 && ends == [true; 2] {
            out.extend(roads(first, [0., 1.], kind, soft, &rule));
            continue;
        }
        // Only a rule for a part of it asks where that part is.
        let width = at.width_m() as f32;
        let whole = (rule.cuts().len() > 2).then(|| id(f)).flatten().and_then(|id| {
            let shown: f32 = parts.iter().flat_map(|l| clip(l)).map(|l| length(&l)).sum();
            borders.note(id, at, shown * width, ends)
        });
        for (k, line) in parts.iter().enumerate() {
            let share = whole.map(|w| (length(line) * width / w).min(1.));
            match share {
                Some(s) if k == 0 && ends[0] => out.extend(roads(line, [0., s], kind, soft, &rule)),
                Some(s) if k + 1 == parts.len() && ends[1] => out.extend(roads(line, [1. - s, 1.], kind, soft, &rule)),
                _ => out.push(road(line.clone(), kind, soft, &rule, At::Mostly)),
            }
        }
    }
    out.len() < ROADS && layer.features.len() > (batch + 1) * BATCH
}

/// The last step marks roundabouts, then clips: loops need the tile's
/// buffer, drawing must not.
pub fn finish(roads: Vec<Road>, width: f32, out: &mut Details) {
    let roads = super::roundabouts::mark(roads, width);
    for line in super::medians::rails(&roads, width) {
        out.barriers.extend(clip(&line).into_iter().map(|l| (Fence::Median, l)));
    }
    for road in roads {
        out.roads.extend(clip(&road.line).into_iter().map(|line| Road { line, ..road }));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_restricted_section_keeps_its_width_and_direction() {
        let rule = Rules {
            width: rules(br#"[{"value":4.5}]"#),
            access: access(br#"[
                {"access_type":"allowed","between":[0.0,0.5],"when":{"recognized":["as_private"]}},
                {"access_type":"denied","when":{"heading":"backward"}}
            ]"#),
            ..Default::default()
        };
        let line = [[0., 0.], [1., 0.]];
        let road = roads(&line, [0., 1.], Class::Residential, false, &rule);
        assert_eq!(road.iter().map(|r| r.class).collect::<Vec<_>>(), [Class::Restricted, Class::Residential]);
        assert!(road.iter().all(|r| r.oneway && r.width == 4.5));
        assert!(roads(&line, [0., 1.], Class::Primary, false, &rule).iter().all(|r| r.class == Class::Primary));
    }

    #[test]
    fn attributes_hold_for_their_part_of_the_segment() {
        let rule = Rules {
            flags: rules(br#"[{"between":[0.5,1.0],"values":["is_bridge"]}]"#),
            width: rules(br#"[{"value":4.5}]"#),
            access: access(br#"[{"access_type":"denied","when":{"heading":"forward"}},{"access_type":"denied","when":{"heading":"backward","mode":["bicycle"]}}]"#),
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
    fn a_tile_is_read_again_only_when_a_neighbour_tells_more() {
        let [a, b, c] = [0, 1, 2].map(|x| TileId { z: 14, x, y: 0 });
        let mut borders = Borders::default();
        assert_eq!(borders.note(7, a, 100., [true, false]), None);
        assert_eq!(borders.note(7, c, 50., [false, true]), Some(150.));
        assert_eq!(std::mem::take(&mut borders.outdated), [a]);
        // The one between them came last.
        assert_eq!(borders.note(7, b, 1700., [false; 2]), Some(1850.));
        assert_eq!(std::mem::take(&mut borders.outdated), [a, c]);
        for tile in [a, b, c] { assert_eq!(borders.note(7, tile, 1., [true; 2]), Some(1850.)); }
        assert!(borders.outdated.is_empty());
    }

    #[test]
    fn covered_is_neither_in_a_tunnel_nor_on_a_lower_level() {
        let covered = |flags: &str, level: &str| {
            let rule = Rules { flags: rules(flags.as_bytes()), level: rules(level.as_bytes()), ..Rules::default() };
            split(&[[0., 0.], [1., 0.]], &rule.cuts()).into_iter().map(|(at, l)| road(l, Class::Primary, false, &rule, At::Fraction(at)).covered).collect::<Vec<_>>()
        };
        assert_eq!(covered(r#"[{"between":[0.1,0.8],"values":["is_covered"]}]"#, ""), [false, true, false]);
        assert_eq!(covered(r#"[{"values":["is_covered","is_tunnel"]}]"#, ""), [false]);
        assert_eq!(covered(r#"[{"values":["is_covered"]}]"#, r#"[{"value":-1,"between":[0.0,0.5]}]"#), [false, true]);
    }

    #[test]
    fn clipping_meets_the_neighbour_at_the_edge() {
        let line = [[0.5, 0.5], [1.5, 0.5], [1.5, 0.7], [0.5, 0.7], [0.4, 0.7]];
        assert_eq!(clip(&line), [vec![[0.5, 0.5], [1., 0.5]], vec![[1., 0.7], [0.5, 0.7], [0.4, 0.7]]]);
        assert!(clip(&[[1.2, 0.], [1.2, 1.]]).is_empty());
    }
}
