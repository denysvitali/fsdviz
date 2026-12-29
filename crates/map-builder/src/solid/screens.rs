//! Acoustic screens. Placement owns the footprint, including every gap. Only
//! the spacing of the uprights comes from the original, uncut way.
use super::{mesh, stations, Barrier, Bore, Deck, Geometry, Inputs, Local, Material, Meshes, Shape, Surface, Vertex, P};
use map_core::geom::{bounds, length, overlaps, project};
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

#[derive(Clone, Copy)]
enum Infill {
    Panels(Paint),
    Clear,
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
fn source<'a>(inputs: &'a Inputs, b: &Barrier) -> Option<&'a Feature> {
    if b.material != Material::Concrete || !b.tops.is_empty() { return None; }
    // Inputs are sorted by id. Resolve once per placed piece, before tiling.
    let i = inputs.features.binary_search_by_key(&b.id, |f| f.id).ok()?;
    let f = &inputs.features[i];
    (matches!(f.evidence, Evidence::Mapped | Evidence::Surveyed | Evidence::Measured) && map_environment::is_noise_screen(f)).then_some(f)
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
}

#[derive(Clone, Copy)]
enum Foot<'a> {
    Ground,
    Cut(&'a Cut),
    Roof(&'a Deck),
}

struct Screen<'a> {
    line: Vec<P>,
    closed: bool,
    bounds: [P; 2],
    length: f64,
    uprights: Vec<f64>,
    half: f64,
    height: f64,
    infill: Infill,
    foot: Foot<'a>,
}

impl<'a> Barriers<'a> {
    pub fn new(inputs: &Inputs, barriers: &'a [Barrier], ground: &'a Ground, decks: &'a [Deck], hoods: &[Shape]) -> Self {
        let mut out = Self { plain: vec![], screens: vec![] };
        let reach = P::splat(inputs.frame.side / 2. + POST);
        for b in barriers {
            let Some(f) = source(inputs, b) else { out.plain.push(b); continue };
            let Some(&first) = b.line.first() else { continue };
            let way: Vec<P> = match &f.geometry {
                Geometry::Line(nodes) => nodes.iter().map(|n| n.1).collect(),
                Geometry::Area(area) => area.rings.iter().map(|r| r.iter().chain(r.first()).copied().collect::<Vec<_>>())
                    .min_by(|a, b| project(a, first).1.total_cmp(&project(b, first).1)).unwrap_or_default(),
                Geometry::Point(_) => continue,
            };
            let pitch = BAY * inputs.frame.metre(way.first().copied().unwrap_or(first));
            let infill = Infill::of(f);
            // Never interpolate up from a cut floor to a bank or through the
            // mouth of a tunnel. The two ends at a step have different feet.
            let extent = bounds(&b.line);
            let mut parts = vec![(b.line.clone(), Foot::Ground)];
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
                out.screens.push(Screen {
                    closed: line.first() == line.last(), bounds: bounds(&line), line, length, uprights,
                    half: b.thickness / 2., height: b.height, infill, foot,
                });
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
    /// A rectangular section, normally open where the next piece meets it.
    /// `width` is a fraction of the permitted thickness. Negative depths
    /// are relative to the downhill edge of the footing.
    fn strip(&mut self, run: [Section; 2], Paint(material, rgb, finish): Paint, width: f64, [low, high]: [f64; 2], ends: [bool; 2], lids: [bool; 2]) {
        let [a, b] = run.map(|s| {
            let corner = |side, h| Vertex {
                at: self.local.at(s.at + s.side * side, s.foot + h),
                // Height above the foot keeps timber courses parallel to the
                // plinth even on a slope.
                uv: if material == Material::Wall { [h, self.height].map(|v| (v * 100.).round() as i32) } else { [0; 2] },
            };
            let low = if low < 0. { s.bottom - s.foot + low } else { low };
            [corner(-width, low), corner(width, low), corner(width, high), corner(-width, high)]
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

    /// One two-sided silhouette from afar. Give it the same owner as its
    /// detailed replacement, even where rounding would put it on a border.
    fn far(&mut self, run: [Section; 2], infill: Infill, sill: f64) {
        let Paint(material, rgb, _) = match infill {
            Infill::Solid(p) | Infill::Panels(p) => p,
            Infill::Clear => BASE,
        };
        let top = if matches!(infill, Infill::Clear) { sill } else { self.height };
        let out = mesh(self.meshes, material);
        out.part(self.local.part((self.local.rim[0] + self.local.rim[1]) / 2.));
        out.edge();
        super::wall(out, self.local, run.map(|s| s.at), run.map(|s| s.bottom - BURY), run.map(|s| s.foot + top), rgb);
        out.part(0);
    }
}

impl Screen<'_> {
    fn draw(&self, meshes: &mut Meshes, local: &Local, surface: &Surface) {
        let mut draw = Draw { meshes, local, height: self.height };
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
            let prev = if self.closed && i == 0 { last - 1 } else { i.saturating_sub(1) };
            let next = if self.closed && i + 1 == last { 1 } else { (i + 2).min(last) };
            let left = normal(a - self.line[prev]);
            let right = normal(self.line[next] - b);
            // Shape clipping leaves edges along a cut's rim in the outside
            // piece. Ground::floor includes that rim.
            let foot = match self.foot {
                Foot::Ground if surface.stride == 1 => surface.ground.cuts.iter()
                    .find(|c| c.contains((a + b) / 2.) && c.contains(a) && c.contains(b))
                    .map_or(Foot::Ground, Foot::Cut),
                other => other,
            };
            for pair in stations(surface, a + d * from, a + d * to).windows(2) {
                let points = [pair[0], pair[1]];
                let run = points.map(|p| foot.section(surface, p, left.lerp(right, (p - a).dot(d) / n)));
                let sill = (self.height * 0.18).min(0.44);
                if surface.stride == 1 {
                    self.detail(&mut draw, run, points.map(|p| start + (p - a).dot(d)), sill);
                } else {
                    draw.far(run, self.infill, sill);
                }
            }
        }
    }

    fn detail(&self, draw: &mut Draw, run: [Section; 2], [a, b]: [f64; 2], sill: f64) {
        let ends = [!self.closed && a < 1e-6, !self.closed && b > self.length - 1e-6];
        let cap = self.height - 0.085_f64.min(self.height * 0.08);
        if let Infill::Solid(paint) = self.infill {
            draw.strip(run, paint, 1., [-BURY, self.height], ends, [false, true]);
            return;
        }
        draw.strip(run, BASE, 1., [-BURY, sill], ends, [false, true]);
        draw.strip(run, CAP, 1., [cap, self.height], ends, [true, true]);
        let width = POST.min(self.length * 0.25);
        let rim = if let Infill::Panels(paint) = self.infill {
            // A few courses of recessed panels, with a dark seal at the joints.
            // Finer grain and boards come from the surface finish.
            let count = ((cap - sill) / 0.85).round().clamp(1., 5.) as usize;
            let mut bottom = sill;
            for i in 1..=count {
                let top = sill + (cap - sill) * i as f64 / count as f64;
                let seam = if i == count { 0. } else { 0.032 };
                draw.strip(run, paint, 0.62, [bottom, top - seam], [false; 2], [false; 2]);
                if seam > 0. { draw.strip(run, STEEL, 0.62, [top - seam, top], [false; 2], [false; 2]); }
                bottom = top;
            }
            0.
        } else {
            // Solid meshes have no alpha and the building glass finish shows
            // rooms. Tint the four edges and leave the sightline open.
            let edge = ((cap - sill) * 0.1).min(width / 2.);
            draw.strip(run, GLASS, 0.26, [sill, sill + edge], [false; 2], [false, true]);
            draw.strip(run, GLASS, 0.26, [cap - edge, cap], [false; 2], [true, false]);
            edge
        };

        // Intersect the width of each post with this span, too. A post can
        // straddle a tile edge, a bend or a change of slope.
        let slice = |from: f64, to: f64| {
            let (lo, hi) = (a.max(from), b.min(to));
            if hi - lo < 1e-6 { return None; }
            let part = [lo, hi].map(|s| run[0].lerp(run[1], (s - a) / (b - a)));
            let first = lo - from < 1e-6 && (!self.closed || from > 0.);
            let last = to - hi < 1e-6 && (!self.closed || to < self.length);
            Some((part, [first, last]))
        };
        let mut post = |from: f64, to: f64| {
            if let Some((part, ends)) = slice(from, to) {
                draw.strip(part, STEEL, 0.95, [sill, cap], ends, [false; 2]);
            }
            if rim > 0. {
                if let Some((part, ends)) = slice(from - rim, to + rim) {
                    draw.strip(part, GLASS, 0.26, [sill + rim, cap - rim], ends, [false; 2]);
                }
            }
        };
        // A closed ring has one post across the join. At openings each
        // end gets a full post on the inside of the accepted footprint.
        let end = if self.closed { width / 2. } else { width };
        post(0., end);
        post(self.length - end, self.length);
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
