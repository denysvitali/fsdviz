//! Acoustic screens and crash barriers. Placement owns the footprint,
//! including every gap. The uncut way sets the rhythm of the uprights.
use super::{mesh, stations, Barrier, Bore, Deck, Geometry, Inputs, Local, Material, Meshes, Shape, Surface, Vertex, P};
use map_core::geom::{bounds, length, overlaps, project, simplify};
use map_core::{Cut, Evidence, Feature, Ground};
use map_format::proto::Finish;

#[cfg(test)]
mod tests;

/// Nominal bay and width of an upright along the wall, in metres.
const BAY: f64 = 4.;
const POST: f64 = 0.15;
/// Metres the footing extends below the lower edge of the ground.
const BURY: f64 = 0.08;

#[derive(Clone, Copy)]
struct Paint(Material, u32, Finish);

const BASE: Paint = Paint(Material::Concrete, 0x96938b, Finish::Unspecified);
const STEEL: Paint = Paint(Material::Metal, 0x586366, Finish::Unspecified);
const CAP: Paint = Paint(Material::Metal, 0x758184, Finish::Unspecified);
const ZINC: Paint = Paint(Material::Metal, 0xaab4ba, Finish::Unspecified);

#[derive(Clone, Copy)]
enum Infill {
    Panels(Paint),
    Clear,
    GuardRail,
    ChainLink,
    /// A bank or masonry wall has no panel frame.
    Solid(Paint),
}

const GLASS: Paint = Paint(Material::Wall, 0xa2c4c6, Finish::Frosted);

impl Infill {
    fn of(f: &Feature) -> Self {
        let materials = f.tag("wall:material").or_else(|| f.tag("material")).or_else(|| f.tag("fence_type")).unwrap_or_default();
        // A mixed list says nothing about where the glazing is. Only open
        // the whole panel when all its materials are transparent.
        let mut names = materials.split(';').map(str::trim).map(|m| match m {
            "acrylic_glass" | "plexiglass" => "glass",
            _ => m,
        });
        let material = names.find(|&m| m != "glass").unwrap_or("glass");
        match material {
            "glass" if !f.is("transparent", "no") => Self::Clear,
            "glass" | "frosted_glass" => Self::Panels(GLASS),
            "wood" | "timber" => Self::Panels(Paint(Material::Wall, 0x987855, Finish::Timber)),
            "metal" | "steel" | "aluminium" | "aluminum" => Self::Panels(Paint(Material::Metal, 0x829598, Finish::Unspecified)),
            "stone" | "gabion" | "masonry" | "cast_stone" => Self::Solid(Paint(Material::Wall, 0x9d9688, Finish::Ashlar)),
            "marble" => Self::Solid(Paint(Material::Wall, 0xd2cfc6, Finish::Marble)),
            "brick" => Self::Solid(Paint(Material::Wall, 0xaa7761, Finish::Ashlar)),
            "earth" | "soil" => Self::Solid(Paint(Material::Wall, 0x857b60, Finish::Unspecified)),
            "concrete" | "reinforced_concrete" | "concrete_block" => Self::Panels(Paint(Material::Wall, 0xb3b1a8, Finish::BoardFormed)),
            _ if f.is("transparent", "yes") => Self::Clear,
            "plastic" | "composite" => Self::Panels(Paint(Material::Wall, 0x839495, Finish::Unspecified)),
            _ => Self::Panels(Paint(Material::Wall, 0x909c94, Finish::BoardFormed)),
        }
    }
}

/// Keep the generic wall path for railings, retaining walls with surveyed
/// tops and other objects which may also carry a source id.
fn source<'a>(inputs: &'a Inputs, b: &Barrier) -> Option<(&'a Feature, Infill)> {
    if !matches!(b.material, Material::Concrete | Material::Metal) || !b.tops.is_empty() { return None; }
    // Inputs are sorted by id. Resolve once per placed piece, before tiling.
    let i = inputs.features.binary_search_by_key(&b.id, |f| f.id).ok()?;
    let f = &inputs.features[i];
    if !matches!(f.evidence, Evidence::Mapped | Evidence::Surveyed | Evidence::Measured) { return None; }
    match b.material {
        Material::Concrete if map_environment::is_noise_screen(f) => Some((f, Infill::of(f))),
        Material::Metal if f.is("barrier", "fence") && f.is("fence_type", "chain_link")
            && !map_environment::is_noise_screen(f) => Some((f, Infill::ChainLink)),
        // A mapped rail can have its own dimensions. The inferred ones
        // carry the motorway's id and the standard crash barrier section.
        Material::Metal if f.is("barrier", "guard_rail") || (f.is("highway", "motorway")
            && f.tag("barrier").is_none() && b.height == 0.75 && b.thickness == 0.12) => Some((f, Infill::GuardRail)),
        _ => None,
    }
}

/// Distances along the placed line for the way's regular posts. Moving
/// onto a shoulder can lengthen a piece. Anchor both ends of each span
/// to the original way so the extra length doesn't shift every post
/// downstream, including those in a neighbouring unit.
fn uprights(way: &[P], line: &[P], pitch: f64, reach: P) -> Vec<f64> {
    let mut out = vec![];
    let mut along = 0.;
    let mut start = project(way, line[0]).0;
    let first = |s: f64| (s / pitch).ceil() as i64;
    for w in line.windows(2) {
        let n = w[0].distance(w[1]);
        if n < 1e-8 { continue; }
        let advance = project(way, w[1]).0 - start;
        // At a hairpin or the seam of a closed ring the nearest point
        // can jump to another leg. Keep nominal spacing in that case.
        let span = if (advance - n).abs() > n / 2. { n } else { advance };
        // Limit repetition to the unit plus room for a post on its rim.
        if let Some([lo, hi]) = within(w[0], (w[1] - w[0]) / span, span, [-reach, reach]) {
            for i in first(start + lo)..first(start + hi) {
                out.push(along + n * (i as f64 * pitch - start) / span);
            }
        }
        start += span;
        along += n;
    }
    out
}

pub struct Barriers<'a> {
    pub plain: Vec<&'a Barrier>,
    screens: Vec<Screen<'a>>,
    /// Last segment pointing outwards, only on provisional motorway rails.
    pub approaches: Vec<[P; 2]>,
}

#[derive(Clone, Copy)]
enum Foot<'a> {
    Ground,
    Cut(&'a Cut),
    Roof(&'a Deck),
}

struct Screen<'a> {
    line: Vec<P>,
    /// Next point on the other side of either end, if the run continues.
    adjacent: [Option<P>; 2],
    bounds: [P; 2],
    length: f64,
    uprights: Vec<f64>,
    half: f64,
    height: f64,
    infill: Infill,
    foot: Foot<'a>,
}

/// Two ways can describe a single continuous rail. Share the section and
/// post at an exact join, even when the ways run in opposite directions.
/// Never reach across a gap or join through a step in the ground.
fn join_rails(screens: &mut [Screen]) {
    let mut ends = std::collections::BTreeMap::new();
    for (i, s) in screens.iter().enumerate() {
        if !matches!(s.infill, Infill::GuardRail) || s.adjacent[0].is_some() { continue; }
        let last = s.line.len() - 1;
        for (end, k, near) in [(0, 0, 1), (1, last, last - 1)] {
            let point = s.line[k];
            ends.entry(point.to_array().map(f64::to_bits)).or_insert_with(Vec::new).push((i, end, point, s.line[near]));
        }
    }
    for pair in ends.values() {
        let &[(i, first, p, a), (j, second, _, b)] = pair.as_slice() else { continue };
        let (s, t) = (&screens[i], &screens[j]);
        if s.height != t.height || s.half != t.half || (a - p).dot(b - p) > 0. { continue; }
        let same = match (s.foot, t.foot) {
            (Foot::Ground, Foot::Ground) => true,
            (Foot::Cut(a), Foot::Cut(b)) => std::ptr::eq(a, b),
            (Foot::Roof(a), Foot::Roof(b)) => std::ptr::eq(a, b),
            _ => false,
        };
        if same {
            screens[i].adjacent[first] = Some(b);
            screens[j].adjacent[second] = Some(a);
        }
    }
}

impl<'a> Barriers<'a> {
    pub fn new(inputs: &Inputs, barriers: &'a [Barrier], ground: &'a Ground, decks: &'a [Deck], hoods: &[Shape]) -> Self {
        let mut out = Self { plain: vec![], screens: vec![], approaches: vec![] };
        let mut inferred = vec![];
        let reach = P::splat(inputs.frame.side / 2. + POST);
        for b in barriers {
            let Some((f, infill)) = source(inputs, b) else { out.plain.push(b); continue };
            let Some(&first) = b.line.first() else { continue };
            let mut way: Vec<P> = match &f.geometry {
                Geometry::Line(nodes) => nodes.iter().map(|n| n.1).collect(),
                Geometry::Area(area) => area.rings.iter().map(|r| r.iter().chain(r.first()).copied().collect::<Vec<_>>())
                    .min_by(|a, b| project(a, first).1.total_cmp(&project(b, first).1)).unwrap_or_default(),
                Geometry::Point(_) => continue,
            };
            // Inferred rails follow the direction of travel.
            if matches!(infill, Infill::GuardRail) && f.is("highway", "motorway") && matches!(f.tag("oneway"), Some("-1" | "reverse")) {
                way.reverse();
            }
            let bay = if matches!(infill, Infill::ChainLink) { 2.5 } else { BAY };
            let pitch = bay * inputs.frame.metre(way.first().copied().unwrap_or(first));
            // Never interpolate up from a cut floor to a bank or through the
            // mouth of a tunnel. The two ends at a step have different feet.
            let extent = bounds(&b.line);
            // Shoulder clearance checks can leave many collinear samples.
            // Only discard redundant points, never cut across a bend.
            let line = if matches!(infill, Infill::GuardRail) { simplify(&b.line, 1e-6) } else { b.line.clone() };
            let mut parts = vec![(line, Foot::Ground)];
            for cut in ground.cuts.iter().filter(|c| overlaps(c.bounds, extent)) {
                parts = super::split_on(parts, &cut.shape, Foot::Cut(cut));
            }
            for (deck, hood) in decks.iter().zip(hoods).filter(|r| overlaps(r.1.bounds(), extent)) {
                parts = super::split_on(parts, hood, Foot::Roof(deck));
            }
            for (line, foot) in parts {
                let length = length(&line);
                if length < 0.01 { continue; }
                let uprights = if matches!(infill, Infill::Solid(_)) { vec![] } else { uprights(&way, &line, pitch, reach) };
                let adjacent = if line.first() == line.last() { [Some(line[line.len() - 2]), Some(line[1])] } else { [None; 2] };
                if matches!(infill, Infill::GuardRail) && f.tag("barrier").is_none() && matches!(foot, Foot::Ground) {
                    inferred.push(out.screens.len());
                }
                out.screens.push(Screen {
                    adjacent, bounds: bounds(&line), line, length, uprights,
                    half: b.thickness / 2., height: b.height, infill, foot,
                });
            }
        }
        join_rails(&mut out.screens);
        for i in inferred {
            let s = &out.screens[i];
            let k = s.line.len() - 1;
            for (end, a, b) in [(0, 1, 0), (1, k - 1, k)] {
                if s.adjacent[end].is_none() { out.approaches.push([s.line[a], s.line[b]]); }
            }
        }
        out
    }

    /// At either level, once per sixteenth of the unit.
    pub fn screens(&self, meshes: &mut Meshes, local: &Local, surface: &Surface) {
        for s in self.screens.iter().filter(|s| overlaps(s.bounds, local.rim)) {
            s.draw(meshes, local, surface);
        }
    }
}

impl Foot<'_> {
    fn section(self, surface: &Surface, at: P, side: P) -> Section {
        // The overview fills in cuts and has no tunnel hoods.
        let mut foot = surface.at(at);
        let mut bottom = foot;
        if surface.stride == 1 {
            // Sink the plinth into the downhill side, staying on the same
            // surface even when its edge is just outside a cut.
            let edges = [at - side, at + side];
            match self {
                Self::Ground => bottom = edges.into_iter().map(|p| surface.at(p)).fold(foot, f64::min),
                Self::Cut(cut) => {
                    foot = surface.ground.floor(at);
                    bottom = edges.into_iter().map(|p| cut.at(surface.ground, p)).fold(foot, f64::min);
                }
                Self::Roof(deck) => {
                    foot = foot.max(deck.ceiling(at, foot) + Bore::COVER);
                    bottom = foot;
                }
            }
        }
        Section { at, side, foot, bottom }
    }
}

/// The portion of an edge inside the tile in metres from its start. A line
/// right on a boundary belongs to the tile east or north of it.
fn within(a: P, d: P, length: f64, [lo, hi]: [P; 2]) -> Option<[f64; 2]> {
    let (mut from, mut to) = (0_f64, length);
    for i in 0..2 {
        if d[i] == 0. {
            if a[i] < lo[i] || a[i] >= hi[i] { return None; }
        } else {
            let (p, q) = ((lo[i] - a[i]) / d[i], (hi[i] - a[i]) / d[i]);
            from = from.max(p.min(q));
            to = to.min(p.max(q));
        }
    }
    (from < to).then_some([from, to])
}

/// A cross section. Even the outermost steel stays inside the width that
/// placement found room for. Neighbouring spans share the section at a bend.
#[derive(Clone, Copy)]
struct Section {
    at: P,
    side: P,
    foot: f64,
    bottom: f64,
}

impl Section {
    fn lerp(self, other: Self, t: f64) -> Self {
        Self {
            at: self.at.lerp(other.at, t), side: self.side.lerp(other.side, t),
            foot: self.foot + (other.foot - self.foot) * t, bottom: self.bottom + (other.bottom - self.bottom) * t,
        }
    }
}

struct Draw<'a> {
    meshes: &'a mut Meshes,
    local: &'a Local,
    height: f64,
}

impl Draw<'_> {
    /// Normally open where the next strip meets it. Widths at the bottom
    /// and top are fractions of the permitted thickness. Negative depths
    /// are relative to the downhill edge of the footing.
    fn strip(&mut self, run: [Section; 2], Paint(material, rgb, finish): Paint, [base, top]: [f64; 2], [low, high]: [f64; 2], ends: [bool; 2], lids: [bool; 2]) {
        let [a, b] = run.map(|s| {
            let corner = |side, h| Vertex {
                at: self.local.at(s.at + s.side * side, s.foot + h),
                // Height above the foot keeps timber courses parallel to the
                // plinth even on a slope.
                uv: if material == Material::Wall { [h, self.height].map(|v| (v * 100.).round() as i32) } else { [0; 2] },
            };
            let low = if low < 0. { s.bottom - s.foot + low } else { low };
            [corner(-base, low), corner(base, low), corner(top, high), corner(-top, high)]
        });
        let out = mesh(self.meshes, material);
        let mut face = |[a, b, c, d]: [Vertex; 4]| {
            out.edge();
            out.finished([a, b, c], rgb, finish);
            out.finished([a, c, d], rgb, finish);
        };
        face([a[0], b[0], b[3], a[3]]);
        face([b[1], a[1], a[2], b[2]]);
        if ends[0] { face([a[1], a[0], a[3], a[2]]); }
        if ends[1] { face([b[0], b[1], b[2], b[3]]); }
        if lids[0] { face([a[1], b[1], b[0], a[0]]); }
        if lids[1] { face([a[3], b[3], b[2], a[2]]); }
    }

    /// Two pressed ribs visible from either carriageway. The folds catch
    /// the light on their own. Close only the exposed edges.
    fn rail(&mut self, run: [Section; 2], sill: f64, ends: [bool; 2]) {
        let widths = [0.65, 1., 0.4, 1., 0.65];
        let quarter = (self.height - sill) / 4.;
        for i in 0..4 {
            let heights = [i, i + 1].map(|k| sill + k as f64 * quarter);
            self.strip(run, ZINC, [widths[i], widths[i + 1]], heights, ends, [i == 0, i == 3]);
        }
    }

    /// One two-sided silhouette from afar. Give it the same owner as its
    /// detailed replacement, even where rounding would put it on a border.
    fn far(&mut self, run: [Section; 2], Paint(material, rgb, _): Paint, top: f64) {
        let out = mesh(self.meshes, material);
        out.part(self.local.part((self.local.rim[0] + self.local.rim[1]) / 2.));
        out.edge();
        super::wall(out, self.local, run.map(|s| s.at), run.map(|s| s.bottom - BURY), run.map(|s| s.foot + top), rgb);
        out.part(0);
    }
}

/// Use the deck's uncut centreline for the posts on either side. The
/// station of a post must survive cuts at terrain cells and tile edges.
pub(super) fn bridge_rail(meshes: &mut Meshes, local: &Local, deck: &Deck, ends: [P; 2], median: bool) {
    let along = (ends[1] - ends[0]).normalize();
    let side = along.perp() * 0.06;
    let run = ends.map(|at| {
        let foot = deck.height(at);
        Section { at, side, foot, bottom: foot }
    });
    let mut draw = Draw { meshes, local, height: if median { 0.85 } else { 1.05 } };
    let sill = if median {
        draw.rail(run, 0.51, [false; 2]);
        0.51
    } else {
        draw.strip(run, ZINC, [0.96; 2], [0.89, 1.05], [false; 2], [true; 2]);
        draw.strip(run, STEEL, [0.67; 2], [0.45, 0.53], [false; 2], [true; 2]);
        0.89
    };
    let [a, b] = ends.map(|p| project(&deck.line, p).0);
    let step = 2.5;
    let first = |s: f64| ((s - 1.) / step).ceil() as i32;
    for i in first(a.min(b))..first(a.max(b)) {
        let section = run[0].lerp(run[1], (1. + step * f64::from(i) - a) / (b - a));
        let post = [-0.055, 0.055].map(|d| Section { at: section.at + d * along, ..section });
        draw.strip(post, CAP, [0.73; 2], [0.07, sill], [true; 2], [false; 2]);
    }
}

/// The ground survey stops one panel short of a bridge to keep posts
/// off the deck. Splice the beam only to a real, aligned median beam
/// on the same level, leaving all surveyed openings and merges alone.
pub(super) fn splices(meshes: &mut Meshes, local: &Local, surface: &Surface, deck: &Deck, roads: &super::Roads,
    approaches: &[[P; 2]], median: &[[P; 2]]) {
    if median.is_empty() { return; }
    let total = length(&deck.line);
    let mut draw = Draw { meshes, local, height: 0.75 };
    for &[before, from] in approaches {
        let direction = (from - before).normalize_or_zero();
        let target = median.iter().flat_map(|&[a, b]| [[a, b], [b, a]]).filter_map(|[to, next]| {
            let span = from.distance(to);
            if !(0.1..=3.2).contains(&span) { return None; }
            let along = (to - from) / span;
            if direction.dot(along) < 0.96 || (next - to).normalize_or_zero().dot(along) < 0.96 { return None; }
            let s = project(&deck.line, to).0;
            (s.min(total - s) < 1.5).then_some((span, to, along))
        }).min_by(|a, b| a.0.total_cmp(&b.0));
        let Some((_, to, along)) = target else { continue };
        if !local.owns(to) || !local.owns(from) { continue; }
        let side = along.perp() * 0.06;
        let start = Foot::Ground.section(surface, from, side);
        let height = deck.height(to);
        if (height - start.foot).abs() > 0.32 { continue; }
        let beam = map_core::geom::stroke(&[from, to], 0.16, map_core::geom::Cap::Butt);
        let blocked = |way: &Shape| overlaps(beam.bounds(), way.bounds()) && !beam.and(way).is_empty();
        if blocked(&roads.asphalt) || blocked(&roads.sidewalk)
            || roads.decks.iter().any(|d| (d.height(to) - height).abs() < 1.5 && blocked(&d.asphalt)) { continue; }
        let end = Section { at: to, side, foot: height + 0.10, bottom: height };
        draw.rail([start, end], 0.44, [false; 2]);
    }
}

impl Screen<'_> {
    fn draw(&self, meshes: &mut Meshes, local: &Local, surface: &Surface) {
        let mut draw = Draw { meshes, local, height: self.height };
        let sill = match self.infill {
            Infill::GuardRail => self.height - (self.height * 0.55).min(0.31),
            _ => (self.height * 0.18).min(0.44),
        };
        let overview = match (surface.stride, self.infill) {
            (1, _) => None,
            // Like other rails, too low to show from afar.
            (_, Infill::GuardRail | Infill::ChainLink) => return,
            (_, Infill::Solid(p) | Infill::Panels(p)) => Some((p, self.height)),
            (_, Infill::Clear) => Some((BASE, sill)),
        };
        let last = self.line.len() - 1;
        let mut station = 0.;
        for (i, w) in self.line.windows(2).enumerate() {
            let (a, b) = (w[0], w[1]);
            let n = a.distance(b);
            if n < 1e-8 { continue; }
            let d = (b - a) / n;
            let start = station;
            station += n;
            let Some([from, to]) = within(a, d, n, local.rim) else { continue };
            let normal = |u: P| (d + u.normalize_or_zero()).try_normalize().unwrap_or(d).perp() * self.half;
            let prev = if i == 0 { self.adjacent[0].unwrap_or(a) } else { self.line[i - 1] };
            let next = if i + 1 == last { self.adjacent[1].unwrap_or(b) } else { self.line[i + 2] };
            let left = normal(a - prev);
            let right = normal(next - b);
            // Shape clipping leaves edges along a cut's rim in the outside
            // piece. Ground::floor includes that rim.
            let foot = match self.foot {
                Foot::Ground if surface.stride == 1 => surface.ground.cuts.iter()
                    .find(|c| c.contains((a + b) / 2.) && c.contains(a) && c.contains(b))
                    .map_or(Foot::Ground, Foot::Cut),
                other => other,
            };
            let mut sections = stations(surface, a + d * from, a + d * to).into_iter().map(|p| {
                let along = (p - a).dot(d);
                (start + along, foot.section(surface, p, left.lerp(right, along / n)))
            }).peekable();
            let Some((mut lo, mut p)) = sections.next() else { continue };
            while let Some((mut hi, mut q)) = sections.next() {
                // Continue a straight beam across terrain triangles on the
                // same grade. Compare every sample with the original slope
                // so small changes cannot accumulate over a long run.
                if matches!(self.infill, Infill::GuardRail) {
                    let grade = (q.foot - p.foot) / (hi - lo);
                    while let Some(next) = sections.next_if(|(s, r)| (r.foot - p.foot - grade * (s - lo)).abs() < 0.002) {
                        (hi, q) = next;
                    }
                }
                if let Some((paint, top)) = overview {
                    draw.far([p, q], paint, top);
                } else {
                    self.detail(&mut draw, [p, q], [lo, hi], sill);
                }
                (lo, p) = (hi, q);
            }
        }
    }

    fn detail(&self, draw: &mut Draw, run: [Section; 2], [a, b]: [f64; 2], sill: f64) {
        let ends = [self.adjacent[0].is_none() && a < 1e-6, self.adjacent[1].is_none() && b > self.length - 1e-6];
        if let Infill::Solid(paint) = self.infill {
            draw.strip(run, paint, [1.; 2], [-BURY, self.height], ends, [false, true]);
            return;
        }
        if let Infill::ChainLink = self.infill {
            // A single sheet between posts, with the strands running on
            // diagonals. The poles and top rail still cast real shadows.
            let top = self.height - 0.035;
            let corner = |i: usize, d: f64, z: f64| {
                let at = draw.local.at(run[i].at, run[i].foot + z);
                (at, P::new(d + z, d - z) / 0.088)
            };
            let grid = [corner(0, a, 0.04), corner(1, b, 0.04), corner(1, b, top), corner(0, a, top)];
            mesh(draw.meshes, Material::Translucent).net(grid, 0x45534b);
            draw.strip(run, STEEL, [0.9; 2], [top, self.height], ends, [true; 2]);
            self.posts(draw, run, [a, b], [-BURY, top], 0.);
            return;
        }
        if let Infill::GuardRail = self.infill {
            draw.rail(run, sill, ends);
            self.posts(draw, run, [a, b], [-BURY, sill], 0.);
            return;
        }
        let cap = self.height - 0.085_f64.min(self.height * 0.08);
        draw.strip(run, BASE, [1.; 2], [-BURY, sill], ends, [false, true]);
        draw.strip(run, CAP, [1.; 2], [cap, self.height], ends, [true, true]);
        let width = POST.min(self.length * 0.25);
        let rim = if let Infill::Panels(paint) = self.infill {
            // A few courses of recessed panels, with a dark seal at the joints.
            // Finer grain and boards come from the surface finish.
            let count = ((cap - sill) / 0.85).round().clamp(1., 5.) as usize;
            let mut bottom = sill;
            for i in 1..=count {
                let top = sill + (cap - sill) * i as f64 / count as f64;
                let seam = if i == count { 0. } else { 0.032 };
                draw.strip(run, paint, [0.62; 2], [bottom, top - seam], [false; 2], [false; 2]);
                if seam > 0. { draw.strip(run, STEEL, [0.62; 2], [top - seam, top], [false; 2], [false; 2]); }
                bottom = top;
            }
            0.
        } else {
            // Solid meshes have no alpha and the building glass finish shows
            // rooms. Tint the four edges and leave the sightline open.
            let edge = ((cap - sill) * 0.1).min(width / 2.);
            draw.strip(run, GLASS, [0.26; 2], [sill, sill + edge], [false; 2], [false, true]);
            draw.strip(run, GLASS, [0.26; 2], [cap - edge, cap], [false; 2], [true, false]);
            edge
        };
        self.posts(draw, run, [a, b], [sill, cap], rim);
    }

    fn posts(&self, draw: &mut Draw, run: [Section; 2], [a, b]: [f64; 2], [sill, cap]: [f64; 2], rim: f64) {
        let (paint, depth, width) = match self.infill {
            Infill::GuardRail => (CAP, 0.65, 0.12),
            Infill::ChainLink => (STEEL, 1., 0.055),
            _ => (STEEL, 0.95, POST),
        };
        let width = width.min(self.length * 0.25);
        // Intersect the width of each post with this span, too. A post can
        // straddle a tile edge, a bend or a change of slope.
        let slice = |from: f64, to: f64| {
            let (lo, hi) = (a.max(from), b.min(to));
            if hi - lo < 1e-6 { return None; }
            let part = [lo, hi].map(|s| run[0].lerp(run[1], (s - a) / (b - a)));
            let first = lo - from < 1e-6 && (self.adjacent[0].is_none() || from > 0.);
            let last = to - hi < 1e-6 && (self.adjacent[1].is_none() || to < self.length);
            Some((part, [first, last]))
        };
        let mut post = |from: f64, to: f64| {
            if let Some((part, ends)) = slice(from, to) {
                draw.strip(part, paint, [depth; 2], [sill, cap], ends, [false; 2]);
            }
            if rim > 0. {
                if let Some((part, ends)) = slice(from - rim, to + rim) {
                    draw.strip(part, GLASS, [0.26; 2], [sill + rim, cap - rim], ends, [false; 2]);
                }
            }
        };
        // Half a post on either side of a join. At openings each end gets
        // a full post on the inside of the accepted footprint.
        let [first, last] = self.adjacent.map(|p| if p.is_some() { width / 2. } else { width });
        post(0., first);
        post(self.length - last, self.length);
        let reach = width / 2. + rim;
        let first = self.uprights.partition_point(|&s| s + reach <= a);
        for &centre in &self.uprights[first..] {
            if centre - reach >= b { break; }
            if centre > 3. * width && centre < self.length - 3. * width {
                post(centre - width / 2., centre + width / 2.);
            }
        }
    }
}

#[cfg(test)]
mod guardrails {
    use super::*;
    use map_core::{fixture, Polygon};
    use map_format::RENDER_EXTENT;
    use std::collections::BTreeSet;

    fn rail(line: &[P]) -> (Inputs, Barrier) {
        let mut inputs = fixture::town();
        inputs.terrain.heights.fill(410.);
        inputs.features.retain(|f| f.is("highway", "motorway"));
        let way = &mut inputs.features[0];
        way.geometry = Geometry::Line(line.iter().enumerate().map(|(i, &p)| (i as u64, p)).collect());
        let b = Barrier { id: way.id, material: Material::Metal, line: line.to_vec(), height: 0.75, thickness: 0.12, tops: vec![] };
        (inputs, b)
    }

    #[test]
    fn only_the_mapped_rail_or_a_motorway_crash_barrier_gets_a_beam() {
        let (mut inputs, mut b) = rail(&[P::ONE, P::splat(20.)]);
        let beam = |i: &Inputs, b: &Barrier| matches!(source(i, b), Some((_, Infill::GuardRail)));
        assert!(beam(&inputs, &b));
        b.thickness = 0.1;
        assert!(!beam(&inputs, &b));
        b.thickness = 0.12;
        b.height = 1.4;
        assert!(!beam(&inputs, &b));
        b.height = 0.75;
        for (key, value) in [("highway", "primary"), ("highway", "motorway_link"), ("barrier", "fence"), ("barrier", "railing")] {
            inputs.features[0].tags = [(key.into(), value.into())].into();
            assert!(!beam(&inputs, &b));
        }
        inputs.features[0].tags = [("barrier".into(), "guard_rail".into())].into();
        b.height = 0.9;
        assert!(beam(&inputs, &b));
        b.tops = vec![412.; 2];
        assert!(!beam(&inputs, &b));
        b.tops.clear();
        b.material = Material::Concrete;
        assert!(!beam(&inputs, &b));
    }

    #[test]
    fn only_a_clear_level_approach_continues_to_the_median() {
        let (mut inputs, b) = rail(&[P::new(3., 5.), P::new(7., 5.)]);
        let ground = Ground::new(&inputs.frame, &inputs.terrain);
        let surface = Surface { ground: &ground, stride: 1 };
        let bounds = [P::ZERO, P::splat(32.)];
        let local = Local { tile: inputs.frame.tile, bounds, rim: bounds, base: 410., grain: [1.; 2] };
        let deck = Deck {
            structure: map_core::Structure::Bridge, layer: 1,
            line: vec![P::new(9., 9.), P::new(29., 9.)], heights: vec![410.; 2],
            asphalt: Shape::default(), outline: Shape::default(), roads: vec![], bore: Bore::STREET,
        };
        let joins = |inputs: &Inputs, roads: &map_core::Roads, deck: &Deck, y| {
            let rails = Barriers::new(inputs, std::slice::from_ref(&b), &ground, &[], &[]);
            let mut meshes = Meshes::new();
            splices(&mut meshes, &local, &surface, deck, roads, &rails.approaches, &[[P::new(9., y), P::new(10., y)]]);
            !meshes.is_empty()
        };
        let mut roads = map_core::Roads::default();
        assert!(joins(&inputs, &roads, &deck, 5.1));
        assert!(!joins(&inputs, &roads, &deck, 6.));
        let mut raised = deck.clone();
        raised.heights.fill(410.9);
        assert!(!joins(&inputs, &roads, &raised, 5.));
        roads.asphalt = Polygon::rectangle([P::new(7.8, 4.), P::new(8., 6.)]).into();
        assert!(!joins(&inputs, &roads, &deck, 5.));
        roads.asphalt = Shape::default();
        inputs.features[0].tags = [("barrier".into(), "guard_rail".into())].into();
        assert!(!joins(&inputs, &roads, &deck, 5.));
    }

    /// Finished triangles from all the detail tiles, in one frame in mm.
    fn faces(inputs: &Inputs, ground: &Ground, rails: &[Barrier]) -> Vec<[[i32; 3]; 3]> {
        let built = Barriers::new(inputs, rails, ground, &[], &[]);
        assert!(built.plain.is_empty());
        let mut out = vec![];
        for tile in inputs.frame.tile.descendants(16) {
            let bounds = inputs.frame.bounds(tile);
            let local = Local { tile, bounds, rim: bounds, base: 410., grain: [1.; 2] };
            let mut meshes = Meshes::new();
            built.screens(&mut meshes, &local, &Surface { ground, stride: 1 });
            let Some(steel) = meshes.remove(&(Material::Metal as i32)) else { continue };
            let mesh = steel.finish();
            let step = (bounds[1].x - bounds[0].x) / RENDER_EXTENT;
            let point = |i: u32| {
                let [x, y, h] = mesh.vertices[i as usize].at;
                let mm = |v: f64| (v * 1000.).round() as i32;
                [mm(bounds[0].x + f64::from(x) * step), mm(bounds[1].y - f64::from(y) * step), h]
            };
            for t in mesh.indices.chunks_exact(3) { out.push([t[0], t[1], t[2]].map(point)); }
        }
        assert!(!out.is_empty());
        out
    }

    #[test]
    fn folded_beam_closes_only_at_the_ends_and_preserves_the_gap() {
        let p = |x| P::new(x, 30.);
        let line = [p(-20.), p(15.), P::new(21., 38.)];
        let (mut inputs, rail) = rail(&line);
        inputs.features[0].tags = [("barrier".into(), "guard_rail".into())].into();
        let ground = Ground::new(&inputs.frame, &inputs.terrain);
        let parts = [Barrier { line: vec![p(-11.), p(5.5)], ..rail.clone() }, Barrier { line: vec![p(8.5), line[1], line[2]], ..rail }];
        let mut edges = BTreeSet::new();
        let mut seam = BTreeSet::new();
        let mut post = BTreeSet::new();
        for t in faces(&inputs, &ground, &parts) {
            assert!(t.iter().all(|v| v[0] <= 5504) || t.iter().all(|v| v[0] >= 8496));
            for [x, y, z] in t {
                assert!(project(&line, P::new(x.into(), y.into()) / 1000.).1 < 0.065);
                if x == 0 && z >= 440 { seam.insert([y, z]); }
                if z < 440 && x.abs() < 3000 { post.insert(x); }
            }
            // Neither half of the beam or post may cap the tile edge.
            assert!(!t.iter().all(|v| v[0] == 0));
            if t.iter().all(|v| v[2] >= 440) {
                for (i, j) in [(0, 1), (1, 2), (2, 0)] { assert!(edges.insert([t[i], t[j]]), "{t:?}"); }
            } else {
                assert!(t.iter().all(|v| v[2] <= 440));
                assert!(t.iter().all(|v| v[0] < 1900) || t.iter().all(|v| v[0] > 2100));
            }
        }
        assert_eq!(seam.len(), 10);
        assert!(edges.iter().all(|&[a, b]| edges.contains(&[b, a])));
        assert_eq!(post.len(), 3, "{post:?}");
        assert!(post.iter().zip([-60, 0, 60]).all(|(&x, p)| (x - p).abs() < 5));
    }

    #[test]
    fn two_ways_ending_at_the_same_point_share_one_post_and_no_caps() {
        let p = |x| P::new(x, 30.);
        let (mut inputs, west) = rail(&[p(-12.), p(0.)]);
        let (mut other, mut east) = rail(&[p(12.), p(0.)]);
        east.id = map_core::Id::new(map_core::Kind::OsmWay, 100);
        other.features[0].id = east.id;
        inputs.features.extend(other.features);
        let ground = Ground::new(&inputs.frame, &inputs.terrain);
        let mut post = BTreeSet::new();
        for t in faces(&inputs, &ground, &[west, east]) {
            assert!(!t.iter().all(|v| v[0] == 0), "internal cap at the join: {t:?}");
            for [x, _, z] in t {
                if z < 0 && x.abs() < 1000 { post.insert(x); }
            }
        }
        assert_eq!(post.len(), 3, "{post:?}");
        assert!(post.iter().zip([-60, 0, 60]).all(|(&x, p)| (x - p).abs() < 5));
    }

    #[test]
    fn finished_motorway_rails_cross_the_way_split_and_leave_the_ramp_open() {
        let mut inputs = fixture::town();
        inputs.terrain.heights.fill(410.);
        inputs.features.clear();
        let mut way = |id, class: &str, nodes: &[(u64, f64, f64)]| {
            inputs.features.push(Feature {
                id: map_core::Id::new(map_core::Kind::OsmWay, id), source: 0, evidence: Evidence::Mapped,
                tags: [("highway".into(), class.into()), ("lanes".into(), "2".into()), ("width".into(), "8".into())].into(),
                geometry: Geometry::Line(nodes.iter().map(|&(i, x, y)| (i, P::new(x, y))).collect()),
            });
        };
        way(1, "motorway", &[(1, -150., 50.), (2, 0., 50.)]);
        way(2, "motorway", &[(2, 0., 50.), (3, 55., 50.), (4, 150., 50.)]);
        way(3, "motorway", &[(5, 150., 59.2), (6, -150., 59.2)]);
        way(4, "motorway_link", &[(3, 55., 50.), (7, 150., 15.)]);
        let (roads, mut ground) = map_roads::build(&inputs);
        let mut env = map_environment::build(&inputs, &roads, &mut ground);
        let marks = map_core::Markings::default();
        let world = crate::tiles::World::new(&inputs, &roads, &ground, &marks, &mut env);
        let mut joined = 0;
        for tile in inputs.frame.tile.descendants(16) {
            let [lo, hi] = inputs.frame.bounds(tile);
            if !(lo.y..hi.y).contains(&50.) || lo.x > 0. || hi.x < 0. { continue; }
            let rendered = world.detail(tile);
            let steel = rendered.meshes.iter().find(|m| m.kind() == Material::Metal).unwrap().decode().unwrap();
            assert!(steel.runs.iter().any(|r| r.rgb == ZINC.1));
            let step = (hi.x - lo.x) / RENDER_EXTENT;
            let mut median = false;
            for f in steel.indices.chunks_exact(3) {
                let t = [f[0], f[1], f[2]].map(|i| {
                    let [x, y, _] = steel.vertices[i as usize].at;
                    P::new(lo.x + f64::from(x) * step, hi.y - f64::from(y) * step)
                });
                assert!(!t.iter().all(|p| p.x.abs() < 0.001), "cap on the tile edge: {t:?}");
                median |= t.iter().any(|p| p.x.abs() < 0.001 && (54. ..55.2).contains(&p.y));
                // A long face can span a ramp even if both ends are clear.
                assert!(roads.asphalt.clip(&[t[0], t[1], t[2], t[0]], true).is_empty(), "steel on the pavement: {t:?}");
            }
            joined += usize::from(median);
        }
        assert_eq!(joined, 2);
    }

    #[test]
    fn steel_steps_onto_the_cut_floor_and_tracks_its_grade() {
        let p = |x| P::new(x, 30.);
        let (inputs, rail) = rail(&[p(10.), p(210.)]);
        let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
        for i in 0..ground.heights.len() {
            let x = ground.node(i).x;
            ground.heights[i] += x * 0.04 + (x / 10.).sin() * 0.6;
        }
        let shape = Polygon::rectangle([p(45.) - 5., p(155.) + 5.]);
        let mut floor = std::collections::HashMap::new();
        ground.around(p(100.), 85., |i, _| { floor.insert(i, ground.heights[i] - 4.); });
        ground.cuts.push(Cut::new(0, shape.into(), floor));
        let mut seen = [false; 2];
        for t in faces(&inputs, &ground, &[rail]) {
            let h = t.map(|[x, _, z]| 410. + f64::from(z) * 0.001 - ground.at(p(f64::from(x) * 0.001)));
            let cut = h[0] < -2.;
            let rise = if cut { 4. } else { 0. };
            assert!(h.iter().all(|&z| (-0.085..=0.755).contains(&(z + rise))), "{t:?}");
            if cut {
                assert!(t.iter().all(|v| (39996..=160004).contains(&v[0])));
            } else {
                assert!(t.iter().all(|v| v[0] <= 40004) || t.iter().all(|v| v[0] >= 159996));
            }
            if h.iter().all(|&z| z + rise > 0.74) {
                let x = f64::from(t.iter().map(|v| v[0]).sum::<i32>()) / 3000.;
                let top = 410. + f64::from(t.iter().map(|v| v[2]).sum::<i32>()) / 3000.;
                assert!((top + rise - ground.at(p(x)) - 0.75).abs() < 0.01);
                seen[usize::from(cut)] = true;
            }
        }
        assert_eq!(seen, [true; 2]);
    }

    #[test]
    fn a_straight_shoulder_does_not_pay_for_every_placement_sample() {
        let (inputs, mut rail) = rail(&[P::new(10., 30.), P::new(210., 30.)]);
        rail.line = (10..=210).map(|x| P::new(f64::from(x), 37.)).collect();
        let ground = Ground::new(&inputs.frame, &inputs.terrain);
        let rails = [rail];
        let count = faces(&inputs, &ground, &rails).len();
        assert!(count < 600, "{count} triangles in 200 metres");
        let tile = inputs.frame.tile;
        let bounds = inputs.frame.bounds(tile);
        let local = Local { tile, bounds, rim: bounds, base: 410., grain: [8., 50.] };
        let mut overview = Meshes::new();
        Barriers::new(&inputs, &rails, &ground, &[], &[]).screens(&mut overview, &local, &Surface { ground: &ground, stride: 4 });
        assert!(overview.is_empty());
    }
}
