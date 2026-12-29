//! Asphalt, sidewalks and islands at ground level.
use crate::graph::{opposite, Arm, Network};
use crate::index::{cross, Index};
use crate::tags;
use map_core::geom::{at, offset, stroke, Cap};
use map_core::{geom, Evidence, Feature, Frame, Geometry, Inputs, Photo, Polygon, Roads, Shape, Site, Structure, P};
use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};

mod roundabouts;
use roundabouts::Circuits;

/// The widest median that is an island, kerb to kerb.
const MEDIAN: f64 = 4.5;
/// How far a kerb return may reach along a road.
const RETURN: f64 = 14.;
const REFUGE: f64 = 0.725;

/// From `left` to `right` metres beside a line.
pub fn band(line: &[P], left: f64, right: f64) -> Shape {
    if left + right < 0.05 { return Shape::default(); }
    let shift = (left - right) / 2.;
    if shift.abs() < 1e-6 { stroke(line, left + right, Cap::Butt) } else { stroke(&offset(line, shift), left + right, Cap::Butt) }
}

#[derive(Default)]
struct Survey {
    road: Shape,
    walk: Shape,
    island: Shape,
}

impl Survey {
    fn new(inputs: &Inputs, net: &Network, circles: &Circuits, cycles: &Shape) -> Self {
        let of = |kind: &str| {
            let ground = |f: &&Feature| f.is("survey:surface", kind) && tags::structure(&f.tags) == Structure::Ground;
            Shape::union(inputs.features.iter().filter(ground).filter_map(|f| match &f.geometry { Geometry::Area(p) => Some(p.clone()), _ => None }))
        };
        let (island, walk, road) = (of("island"), of("walk"), of("road"));
        let walk = walk.minus(&island);
        // Surveys count footpaths and yards as roads too.
        let driven = net.roads.iter().filter(|r| r.structure == Structure::Ground).flat_map(|r| stroke(&r.line, r.width + 6., Cap::Round).0);
        // A kerb can flare well outside both approach widths. In the turn
        // keep the survey's curve all the way to the adjoining sidewalks.
        let returns = net.arms.values().filter_map(|arms| {
            let mut ground = arms.iter().filter(|a| net.roads[a.road].structure == Structure::Ground);
            if ground.clone().count() < 3 { return None; }
            let arm = ground.find(|a| net.roads[a.road].class != "service")?;
            let line = &net.roads[arm.road].line;
            let node = if arm.start { *line.first()? } else { *line.last()? };
            let radius = RETURN * net.frame.metre(node);
            Some(Polygon::new(vec![(0..24).map(|i| node + P::from_angle(TAU * f64::from(i) / 24.) * radius).collect()]))
        });
        // A wide paved apron, or a paved middle, may reach much farther
        // inwards than the usual allowance either side of a centreline.
        let road = if road.is_empty() { road } else {
            let flares = net.arms.values().filter_map(|arms| Fork::new(net, arms)).flat_map(|fork| fork.surveyed(&road, &walk, &island));
            // A separate asphalt cycle track has surveyed kerbs too, but
            // its centreline is deliberately outside the driving network.
            let tracks = cycles.buffer(1.);
            road.and(&Shape::union(driven.chain(returns).chain(circles.interiors().cloned()).chain(flares).chain(tracks.0)))
        };
        Self { road: road.minus(&walk).minus(&island), walk, island }
    }
}

/// The survey's outline, for many short lines against one large shape.
struct Kerbs<'a> {
    shape: &'a Shape,
    rings: Vec<Vec<P>>,
}

impl<'a> Kerbs<'a> {
    fn new(shape: &'a Shape) -> Self {
        Self { shape, rings: shape.0.iter().flat_map(|p| &p.rings).map(|r| r.iter().chain(r.first()).copied().collect()).collect() }
    }

    fn index(&self) -> Index<'_> {
        Index::new(self.rings.iter().map(|r| &r[..]))
    }

    /// The parts of a line, and whether each is inside.
    fn split(&self, index: &Index, line: &[P]) -> Vec<(bool, Vec<P>)> {
        if self.rings.is_empty() { return vec![(false, line.to_vec())]; }
        let mut cuts = vec![0.];
        let mut along = 0.;
        for w in line.windows(2) {
            let n = w[0].distance(w[1]);
            for (r, j) in index.segments(geom::bounds(w)) {
                if let Some((s, _)) = cross([w[0], w[1]], [self.rings[r][j], self.rings[r][j + 1]]) { cuts.push(along + s * n); }
            }
            along += n;
        }
        cuts.push(along);
        cuts.sort_by(f64::total_cmp);
        cuts.windows(2).filter(|c| c[1] - c[0] > 0.02).filter_map(|c| {
            let (middle, _) = at(line, (c[0] + c[1]) / 2.)?;
            Some((self.shape.contains(middle), geom::slice(line, c[0], c[1])))
        }).collect()
    }
}

/// Fills gaps of up to 1.4 m beside mapped paths. In pieces: the time that buffers
/// take grows much faster than the shape.
fn close(all: &Shape, walks: &Shape, [lo, hi]: [P; 2]) -> Vec<Polygon> {
    if walks.is_empty() || all.is_empty() { return vec![]; }
    let size = hi - lo;
    if size.max_element() < 150. {
        // Without needles, and a little into what they join: a filling that only
        // touches it may merge in one unit and be a crumb in the next.
        let seams = all.close(1.4).minus(all).buffer(-0.02).buffer(0.04).and(&walks.buffer(1.4));
        return seams.and(&Polygon::rectangle([lo, hi]).into()).0;
    }
    let half = if size.x > size.y { P::new(size.x / 2., size.y) } else { P::new(size.x, size.y / 2.) };
    let part = |[lo, hi]: [P; 2]| {
        // Enough that the cut edge doesn't matter inside.
        let window = Polygon::rectangle([lo - 5., hi + 5.]).into();
        close(&all.and(&window), &walks.and(&window), [lo, hi])
    };
    let (mut seams, more) = rayon::join(|| part([lo, lo + half]), || part([hi - half, hi]));
    seams.extend(more);
    seams
}

/// An arc about `o`, the short way round.
fn arc(o: P, from: P, to: P) -> impl Iterator<Item = P> {
    let (r, start) = (from.distance(o), (from - o).to_angle());
    let sweep = (from - o).angle_to(to - o);
    let n = (sweep.abs() / 0.16).ceil().max(1.) as i32;
    (0..=n).map(move |k| o + P::from_angle(start + sweep * f64::from(k) / f64::from(n)) * r)
}

struct Corner {
    asphalt: Vec<Polygon>,
    sidewalk: Vec<Polygon>,
}

/// Where the facing edges of two arms first meet. Both run away from the
/// node, `a` clockwise of `b`. A further offset by a radius gives the centre
/// of the circle tangent to both edges.
fn meet(a: &[P], b: &[P], ha: f64, hb: f64) -> Option<P> {
    let (u, v) = (offset(a, ha), offset(b, -hb));
    u.windows(2).find_map(|p| v.windows(2).find_map(|q| cross([p[0], p[1]], [q[0], q[1]]).map(|(s, _)| p[0].lerp(p[1], s))))
}

/// Fill up to the arc, following each centre line to the point of tangency.
fn fillet(a: &[P], b: &[P], o: P, r: f64) -> Option<Polygon> {
    let toward = |p: &P| o + (*p - o).normalize_or_zero() * r;
    let arc = arc(o, toward(a.last()?), toward(b.last()?));
    Some(Polygon::new(vec![arc.chain(b.iter().rev().copied()).chain(a.iter().copied()).collect()]))
}

/// One corner of a junction. Widths are half the road's and the sidewalk's.
fn corner(a: &[P], b: &[P], [ha, hb]: [f64; 2], [wa, wb]: [f64; 2], radius: f64, gap: f64, m: f64) -> Option<Corner> {
    // Acute forks between diverging carriageways meet at a narrow splitter nose
    // rather than an 8 m street corner, and their kerbs separate farther out.
    let mut r = if gap < 0.85 {
        let t = ((gap - 0.5) / 0.35).clamp(0., 1.);
        (1.0 + (radius - 1.0) * t * t) * m
    } else {
        radius * m
    };
    while r > 0.6 * m {
        if let Some(o) = meet(a, b, ha + r, hb + r) {
            let ((sa, _), (sb, _)) = (geom::project(a, o), geom::project(b, o));
            let gore = if gap < 0.85 { ((ha + hb + 2. * r) / gap.sin().max(0.22) + 4. * m).min(36. * m) } else { 0. };
            let reach = |line: &[P], half: f64| (half + RETURN * m).max(gore).min(geom::length(line) * 0.95);
            if sa < reach(a, hb) && sb < reach(b, ha) {
                let (a, b) = (geom::slice(a, 0., sa), geom::slice(b, 0., sb));
                let walk = if wa > 0. && wb > 0. && gap >= 0.7 { vec![fillet(&a, &b, o, (r - wa.min(wb)).max(0.2))?] } else { vec![] };
                return Some(Corner { asphalt: vec![fillet(&a, &b, o, r)?], sidewalk: walk });
            }
        }
        r *= 0.75;
    }
    None
}

/// Extends an arm past short split nodes along a straight continuation of the
/// same carriageway, up to `limit` metres, so a kerb return or taper isn't cut
/// off by a crossing node a few metres from a fork.
fn outward(net: &Network, arm: Arm, limit: f64, m: f64, follow: impl Fn(&[Arm], Arm) -> bool) -> Vec<P> {
    let mut line = net.outward(arm);
    let mut cur = arm;
    let mut seen = vec![arm.road];
    while geom::length(&line) < limit {
        let r = &net.roads[cur.road];
        let node = if cur.start { r.to } else { r.from };
        let Some(arms) = net.arms.get(&node) else { break };
        let end_dir = line.windows(2).rev().find_map(|w| (w[1] - w[0]).try_normalize()).unwrap_or(P::ZERO);
        let mut next = arms.iter().filter(|a| {
            let o = &net.roads[a.road];
            a.road != cur.road && !seen.contains(&a.road) && o.structure == Structure::Ground
                && o.oneway == r.oneway && (o.width - r.width).abs() < 0.5 * m && end_dir.dot(a.away) > 0.92
                && follow(arms, **a)
        });
        let (Some(&go), None) = (next.next(), next.next()) else { break };
        seen.push(go.road);
        line.extend(net.outward(go).into_iter().skip(1));
        cur = go;
    }
    geom::slice(&line, 0., limit)
}

#[derive(Clone, Copy)]
enum Taper<'a> {
    Street,
    Ramp { deck: bool, rails: &'a [[P; 2]] },
}

/// Even a slight bend can leave a slit across the whole carriageway.
/// Join the exact butt caps on the outside, including at equal widths.
fn cap_gap(common: &[P], branch: &[P], reach: f64) -> Option<Polygon> {
    let ((p, t), (_, u)) = (at(common, 0.)?, at(branch, 0.)?);
    (t.perp_dot(u) * reach > 0.).then(|| Polygon::new(vec![vec![p, p - t.perp() * reach, p + u.perp() * reach]]))
}

/// Smooth outer transition from a wider trunk's edge at a multi-arm split or
/// merge to an outer branch's edge.
fn split_taper(narrow: &[P], wide: &[P], narrow_sign: f64, [narrow_half, wide_half]: [f64; 2], kind: Taper, m: f64) -> Option<Polygon> {
    let len = geom::length(narrow);
    let delta = wide_half - narrow_half;
    if delta < 0.1 * m { return None; }
    let (node, start_dir) = at(narrow, 0.)?;
    // Match `Cap::Butt`'s exact end tangent on the wider road so no wedge opens at `node`.
    let (_, wide_dir) = at(wide, 0.)?;
    let p0 = node + wide_dir.perp() * (-narrow_sign * wide_half);
    let t0 = -wide_dir;
    let street = matches!(kind, Taper::Street);
    let reach = if street { (delta * 5.).clamp(6. * m, 22. * m) } else { (delta * 12.).clamp(12. * m, 30. * m) };
    let mut n = reach.min(len * 0.85);
    // End before an exit bends away. A chord to the far side of the
    // bend cuts across the verge instead of following the ramp.
    let (p1, end_dir) = loop {
        if n < 0.5 * m { return None; }
        let (p, dir) = at(narrow, n)?;
        let edge = p + dir.perp() * (narrow_sign * narrow_half);
        if street || n < 4. * m || dir.dot(t0) > 0.7 && t0.perp_dot(edge - p0) * narrow_sign < m { break (edge, dir); }
        n *= 0.75;
    };
    if (p0 - node).dot(start_dir.perp() * narrow_sign) < 0.2 * narrow_half || (p1 - p0).dot(t0) < 0.5 * m { return None; }
    let span = p0.distance(p1);
    let h = (span * 0.4).min(n * 0.45);
    let (m0, m1) = (t0 * h, end_dir * h);
    let steps = (span / (1.5 * m)).ceil().clamp(6., 24.) as usize;
    let curve = (0..=steps).map(|k| {
        let t = k as f64 / steps as f64;
        let (t2, t3) = (t * t, t * t * t);
        let p = p0 * (2. * t3 - 3. * t2 + 1.) + m0 * (t3 - 2. * t2 + t) + p1 * (-2. * t3 + 3. * t2) + m1 * (t3 - t2);
        // Only the extra wedge can be shortened by a barrier. Never cut
        // a notch into the carriageway if the map puts a rail on top of it.
        let Taper::Ramp { rails, .. } = kind else { return p };
        if rails.is_empty() { return p; }
        let centre = at(narrow, n * t).map_or(node, |v| v.0);
        let stop = rails.iter().filter_map(|&[a, b]| {
            // Meet a parallel rail one sample early so a chord between
            // samples cannot run over its first post.
            let along = (b - a).normalize_or_zero();
            let lead = if along.dot(t0).abs() > 0.92 { along * (1.5 * span / steps as f64) } else { P::ZERO };
            cross([centre, p], [a - lead, b + lead]).map(|v| v.0)
        }).fold(1., f64::min);
        centre.lerp(p, stop)
    });
    let mut ring = geom::slice(narrow, 0., n);
    ring.extend(curve.rev());
    if !matches!(kind, Taper::Ramp { deck: true, .. }) {
        let lap = wide_dir * (0.15 * m);
        ring.extend([*ring.last()? + lap, node + lap]);
    }
    Some(Polygon::new(vec![ring]))
}

/// One incoming and two outgoing carriageways, or the reverse. Right and
/// left are seen looking away from the common arm, for either flow.
struct Fork<'a> {
    net: &'a Network,
    stem: Arm,
    right: Arm,
    left: Arm,
    node: P,
    m: f64,
}

impl<'a> Fork<'a> {
    fn new(net: &'a Network, arms: &[Arm]) -> Option<Self> {
        let &[a, b, c] = arms else { return None };
        let road = |a: Arm| &net.roads[a.road];
        if !arms.iter().any(|&a| ramp(&road(a).class)) || !arms.iter().all(|&a| ramp_arm(road(a))) { return None; }
        let (stem, right, left) = if a.start == b.start { (c, a, b) } else if a.start == c.start { (b, c, a) } else { (a, b, c) };
        let (s, r, l) = (road(stem), road(right), road(left));
        if stem.start == right.start || r.structure != Structure::Ground || l.structure != Structure::Ground || r.layer != l.layer
            || s.structure != Structure::Bridge && (s.structure != Structure::Ground || s.layer != r.layer) { return None; }
        let gap = right.away.angle_to(left.away);
        if !(1e-4..0.85).contains(&gap.abs()) || stem.away.dot(right.away).max(stem.away.dot(left.away)) > -0.6 { return None; }
        let (right, left) = if gap < 0. { (left, right) } else { (right, left) };
        let node = if stem.start { s.line[0] } else { *s.line.last()? };
        Some(Self { net, stem, right, left, node, m: net.frame.metre(node) })
    }

    /// Past short changes of tagging, never another fork, a change of level,
    /// or a change in either paved edge.
    fn line(&self, arm: Arm, edges: Option<&[[f64; 2]]>) -> Vec<P> {
        let net = self.net;
        let r = &net.roads[arm.road];
        outward(net, arm, 90. * self.m, self.m, |arms, a| {
            let o = &net.roads[a.road];
            arms.len() == 2 && a.start == arm.start && o.class == r.class && o.layer == r.layer && ramp_arm(o)
                && edges.is_none_or(|e| (0..2).all(|k| (e[a.road][k] - e[arm.road][k]).abs() < 0.1 * self.m))
        })
    }

    /// A merging lane and its shoulder can be on the same side of both
    /// axes. Allow one more lane in the survey window, only on the piece
    /// connected to the junction. A separate path stays out.
    fn surveyed(&self, road: &Shape, walk: &Shape, island: &Shape) -> Vec<Polygon> {
        if !road.contains(self.node) { return vec![]; }
        let arms = [self.stem, self.right, self.left];
        let strips = arms.into_iter().filter(|a| self.net.roads[a.road].structure == Structure::Ground).flat_map(|a| {
            let line = self.line(a, None);
            stroke(&line, self.net.roads[a.road].width + 14. * self.m, Cap::Butt).0
        });
        road.and(&Shape::union(strips)).minus(walk).minus(island).0.into_iter().filter(|p| p.contains(self.node)).collect()
    }

    fn pave(&self, edges: &[[f64; 2]], kerbs: &Kerbs<'_>, index: &Index, mapped: &Separators, out: &mut Vec<Polygon>) -> Vec<Polygon> {
        let net = self.net;
        let line = |a| {
            let path = self.line(a, Some(edges));
            if kerbs.rings.is_empty() { return path; }
            kerbs.split(index, &path).into_iter().next().filter(|(inside, part)| {
                !inside && part.first().is_some_and(|p| p.distance(self.node) < 0.01 * self.m)
            })
                .map(|(_, part)| part).unwrap_or_default()
        };
        let (a, b) = (line(self.right), line(self.left));
        let half = |arm: Arm, left: bool| edges[arm.road][usize::from(arm.start != left)];
        let inner = [half(self.right, true), half(self.left, false)];
        let layer = net.roads[self.right.road].layer;
        let islands = mapped.between(layer, &a, &b);
        let reach = 100. * self.m;
        let rails: Vec<_> = mapped.rails.iter().filter_map(|&(l, w)| {
            (l == layer && geom::overlaps([self.node - reach, self.node + reach], geom::bounds(&w))).then_some(w)
        }).collect();
        let photo = mapped.photo.as_ref().filter(|_| islands.is_empty());
        if let Some(nose) = gore(&a, &b, inner, self.m, photo, &rails) {
            out.extend(nose.minus(&islands).0);
        }

        // Retain the cap of a bridge as a target. Dropping it would treat
        // the ground arms as a hairpin and pave a semicircle under the deck.
        let deck = net.roads[self.stem.road].structure == Structure::Bridge;
        let common = if deck { net.outward(self.stem) } else { line(self.stem) };
        let kind = Taper::Ramp { deck, rails: &rails };
        for (arm, branch, sign) in [(self.right, &a, -1.), (self.left, &b, 1.)] {
            let (outer, from) = (half(arm, sign > 0.), half(self.stem, sign < 0.));
            let taper = if from > outer {
                split_taper(branch, &common, sign, [outer, from], kind, self.m)
            } else if !deck {
                split_taper(&common, branch, -sign, [from, outer], kind, self.m)
            } else { None };
            if let Some(p) = taper { out.push(p); }
            out.extend(cap_gap(&common, branch, sign * outer.min(from)));
        }
        islands.0
    }
}

fn ramp(class: &str) -> bool {
    matches!(class, "motorway_link" | "trunk_link")
}

fn ramp_arm(r: &map_core::Road) -> bool {
    matches!(tags::kind(&r.class), "motorway" | "trunk") && r.oneway && !r.unpaved && !r.roundabout
        && r.left.sidewalk == 0. && r.right.sidewalk == 0. && r.lanes <= 5
}

#[derive(Default)]
struct Separators<'a> {
    islands: Vec<(i32, &'a Polygon)>,
    rails: Vec<(i32, [P; 2])>,
    photo: Option<GroundPhoto<'a>>,
}

/// Aerial paint on a crossing deck can't confirm a ground surface.
struct GroundPhoto<'a> {
    image: &'a Photo,
    bridges: Vec<([P; 2], &'a Polygon)>,
}

impl<'a> Separators<'a> {
    fn new(inputs: &'a Inputs, roads: &'a Roads) -> Self {
        let photo = inputs.photo.as_ref().map(|image| {
            let bridges = roads.decks.iter().filter(|d| d.structure == Structure::Bridge)
                .flat_map(|d| &d.outline.0).map(|p| (p.bounds(), p)).collect();
            GroundPhoto { image, bridges }
        });
        let mut out = Self { photo, ..Self::default() };
        for f in &inputs.features {
            let island = f.is("area:highway", "traffic_island") && !f.is("traffic_island", "painted") && !matches!(f.tag("kerb"), Some("no" | "flush"));
            let rail = matches!(f.tag("barrier"), Some("guard_rail" | "jersey_barrier" | "retaining_wall"));
            if !(island || rail) || f.evidence != Evidence::Mapped || f.tag("survey:surface").is_some() || tags::structure(&f.tags) != Structure::Ground { continue; }
            let Ok(layer) = f.tag("layer").unwrap_or("0").parse() else { continue };
            match &f.geometry {
                Geometry::Area(p) if island => out.islands.push((layer, p)),
                Geometry::Line(l) if rail => out.rails.extend(l.windows(2).map(|w| (layer, [w[0].1, w[1].1]))),
                _ => {}
            }
        }
        out
    }

    /// Accept whole mapped splitters between these arms. Trim only the
    /// inferred fillet. The lanes and any surveyed kerbs still win.
    fn between(&self, layer: i32, a: &[P], b: &[P]) -> Shape {
        if self.islands.is_empty() || a.len() < 2 || b.len() < 2 { return Shape::default(); }
        let sector = Shape::from(Polygon::new(vec![a.iter().chain(b.iter().rev()).copied().collect()]));
        let bounds = sector.bounds();
        Shape(self.islands.iter().filter(|&&(l, p)| {
            l == layer && geom::overlaps(bounds, p.bounds()) && Shape::from(p.clone()).minus(&sector).is_empty()
        }).map(|&(_, p)| p.clone()).collect())
    }
}

/// The paved tip can extend under several more bars of hatching. Sample at
/// quarter, half and three-quarter width between the two kerbs. Require a
/// regular run of bright bars on asphalt, confirmed on another track.
fn hatching(photo: &GroundPhoto<'_>, a: &[P], b: &[P], [ha, hb]: [f64; 2], [sa, sb]: [f64; 2], m: f64) -> Option<(f64, f64)> {
    let step = 0.25 * m;
    let reach = (geom::length(a) - sa).min(geom::length(b) - sb).min(26. * m);
    let edges = |s: f64| {
        let ((p, t), (q, u)) = (at(a, sa + s)?, at(b, sb + s)?);
        Some((p + t.perp() * ha, q - u.perp() * hb))
    };
    let mut rows = vec![];
    'along: for i in 0..=(reach / step) as usize {
        let (p, q) = edges(i as f64 * step)?;
        if p.distance(q) > 5. * m { break; }
        let mut row = [0.; 3];
        for (v, f) in row.iter_mut().zip([0.25, 0.5, 0.75]) {
            let at = p.lerp(q, f);
            if photo.bridges.iter().any(|(bounds, deck)| geom::overlaps(*bounds, [at, at]) && deck.contains(at)) { return None; }
            let [r, g, b] = photo.image.at(at)?;
            *v = r.min(g).min(b);
            // Stop at a verge even if a fence beyond it catches the sun.
            if *v < r.max(g).max(b) * 0.7 { break 'along; }
        }
        rows.push(row);
    }
    let peaks = [0, 1, 2].map(|k| rows.windows(9).enumerate().filter_map(|(i, w)| {
        let low = |r: &[[f32; 3]]| r.iter().map(|p| p[k]).fold(f32::INFINITY, f32::min);
        let (l, r, v) = (low(&w[..3]), low(&w[6..]), w[4][k]);
        (v >= w[3][k] && v > w[5][k] && l.min(r) > 65. && v > 150_f32.max(l.max(r) * 1.14 + 10.)).then_some(i + 4)
    }).collect::<Vec<_>>());
    let mut end = 0;
    for (k, track) in peaks.iter().enumerate() {
        for w in track.windows(3) {
            // Pitch 1.25–5 m in quarter-metre samples. A diagonal bar
            // reaches the neighbouring track up to 1.5 m further along.
            let (p, q) = (w[1] - w[0], w[2] - w[1]);
            if !(5..=20).contains(&p) || !(5..=20).contains(&q) || p.abs_diff(q) > 3 { continue; }
            if peaks.iter().enumerate().any(|(i, other)| i.abs_diff(k) == 1 && other.windows(2).any(|t| {
                t[0].abs_diff(w[1]) <= 6 && t[1].abs_diff(w[2]) <= 6 && (t[1] - t[0]).abs_diff(q) <= 3
            })) { end = end.max(w[2]); }
        }
    }
    if end == 0 { return None; }
    let run = end as f64 * step;
    let (p, q) = edges((run + 1.5 * m).min(reach))?;
    let radius = (p.distance(q) / 2.).min(2.25 * m);
    (radius > 0.85 * m).then_some((radius, run + 3. * m))
}

/// A link can run beside the main lanes for many metres after its first
/// turn. Round only the tip where the paved edges actually part. A long,
/// narrow gap that opens out again farther on stays open.
fn gore(a: &[P], b: &[P], [ha, hb]: [f64; 2], m: f64, photo: Option<&GroundPhoto<'_>>, rails: &[[P; 2]]) -> Option<Shape> {
    let tip = meet(a, b, ha, hb)?;
    let (start, other) = (geom::project(a, tip).0, geom::project(b, tip).0);
    let marked = photo.and_then(|p| hatching(p, a, b, [ha, hb], [start, other], m));
    let plain = [0.85, 0.6, 0.4].map(|r| (r * m, RETURN * m));
    marked.into_iter().chain(plain).find_map(|(r, reach)| {
        let o = meet(a, b, ha + r, hb + r)?;
        let side = |line: &[P], from, half: f64| {
            let (s, d) = geom::project(line, o);
            if s < from || s - from > reach || s > geom::length(line) - m || (d - half - r).abs() > 0.15 * m { return None; }
            Some((geom::slice(line, (from - m).max(0.), s), at(line, s)?.1))
        };
        let ((a, ta), (b, tb)) = (side(a, start, ha)?, side(b, other, hb)?);
        if ta.perp_dot(tb) <= 0. || ta.dot(tb) < 0.5 { return None; }
        let nose = Shape::from(fillet(&a, &b, o, r)?);
        let bounds = nose.bounds();
        if rails.iter().any(|w| geom::overlaps(bounds, geom::bounds(w)) && !nose.clip(w, true).is_empty()) { return None; }
        Some(nose)
    })
}

fn radius(class: &str) -> f64 {
    match tags::kind(class) {
        "motorway" | "trunk" | "primary" => 8.,
        "secondary" => 7.,
        "tertiary" | "busway" => 6.,
        "service" => 3.5,
        _ => 5.,
    }
}

/// Kerb returns, the outside of bends, and tapers where a width changes.
fn junction(net: &Network, edges: &[[f64; 2]], arms: &[Arm], circles: &Circuits, out: &mut Corner) {
    // At a straight abutment use the deck width as a target for the
    // approach. Only the ground side can receive a taper.
    let structure = |a: &Arm| net.roads[a.road].structure;
    let abutment = arms.len() == 2 && arms.iter().any(|a| structure(a) == Structure::Bridge)
        && arms.iter().any(|a| structure(a) == Structure::Ground);
    let auxiliary = arms.len() == 2 && arms[0].start != arms[1].start && arms.iter().all(|a| ramp_arm(&net.roads[a.road]))
        && (abutment || net.roads[arms[0].road].layer == net.roads[arms[1].road].layer);
    let mut arms: Vec<(f64, Arm, Vec<P>)> = arms.iter().filter(|a| abutment || structure(a) == Structure::Ground)
        .map(|&a| {
            let r = &net.roads[a.road];
            let node = if a.start { r.line[0] } else { r.line[r.line.len() - 1] };
            let m = net.frame.metre(node);
            (a.away.to_angle(), a, outward(net, a, 45. * m, m, |_, _| true))
        }).collect();
    if arms.len() < 2 { return; }
    arms.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.road.cmp(&b.1.road)));
    for i in 0..arms.len() {
        let (a, b) = (&arms[i], &arms[(i + 1) % arms.len()]);
        let mut gap = b.0 - a.0;
        if gap <= 0. { gap += TAU; }
        let (ra, rb) = (&net.roads[a.1.road], &net.roads[b.1.road]);
        // The corner is to the left of `a` and to the right of `b`.
        let half = [
            edges[a.1.road][usize::from(!a.1.start)],
            edges[b.1.road][usize::from(b.1.start)],
        ];
        let walks = [if a.1.start { ra.left } else { ra.right }.sidewalk, if b.1.start { rb.right } else { rb.left }.sidewalk];
        let both = walks[0] > 0. && walks[1] > 0.;
        let node = a.2[0];
        let m = net.frame.metre(node);
        let straight = (gap - PI).abs() < 0.3;
        if abutment && !straight { return; }
        let mut filled = false;
        // Between circulating arms this is a bend. Looking for the return
        // of a side street can take us all the way across a small island.
        let bend = circles.lane[a.1.road] && circles.lane[b.1.road];
        if !bend && gap < PI - 0.12 && !(straight && arms.len() == 2) {
            if let Some(c) = corner(&a.2, &b.2, half, walks, radius(&ra.class).min(radius(&rb.class)), gap, m) {
                // A tight entry can double back on itself. Resolve its
                // winding alone so it cannot cancel the approach lane.
                if circles.lane[a.1.road] || circles.lane[b.1.road] {
                    out.asphalt.extend(Shape::union(c.asphalt).0);
                } else {
                    out.asphalt.extend(c.asphalt);
                }
                out.sidewalk.extend(c.sidewalk);
                filled = true;
            }
        } else if !abutment && gap > PI + 0.02 {
            let pie = |r: f64| {
                let from = node + P::from_angle(a.0 + PI / 2.) * r;
                let n = ((gap - PI) / 0.16).ceil() as i32;
                let ring = (0..=n).map(|k| node + (from - node).rotate(P::from_angle((gap - PI) * f64::from(k) / f64::from(n))));
                Polygon::new(vec![std::iter::once(node).chain(ring).collect()])
            };
            let r = if arms.len() == 2 && straight { half[0].max(half[1]) } else { half[0].min(half[1]) };
            out.asphalt.push(pie(r));
            if both { out.sidewalk.push(pie(r + walks[0].min(walks[1]))); }
        }
        if arms.len() == 2 && straight {
            let taper = |from: f64, to: f64, list: &mut Vec<Polygon>| {
                // Along the narrower road, on its side of the corner.
                let (arm, other, sign) = if from < to { (a, b, 1.) } else { (b, a, -1.) };
                if structure(&arm.1) != Structure::Ground { return; }
                let line = &arm.2;
                let (narrow, wide) = (from.min(to), from.max(to));
                let n = ((wide - narrow) * 12.).min(24. * m).min(geom::length(line) * 0.8);
                if wide - narrow < 0.1 || n < 0.5 { return; }
                if auxiliary { list.extend(cap_gap(&other.2, line, sign * wide)); }
                let run = geom::slice(line, 0., n);
                let mut along = 0.;
                let mut outer = vec![];
                for (k, p) in offset(&run, sign).into_iter().enumerate() {
                    if k > 0 { along += run[k].distance(run[k - 1]); }
                    let t = along / n;
                    outer.push(run[k] + (p - run[k]) * (wide + (narrow - wide) * t * t * (3. - 2. * t)));
                }
                list.push(Polygon::new(vec![run.into_iter().chain(outer.into_iter().rev()).collect()]));
            };
            taper(half[0], half[1], &mut out.asphalt);
            if both { taper(half[0] + walks[0], half[1] + walks[1], &mut out.sidewalk); }
        } else if !filled && (gap - PI).abs() < 0.75 && (half[0] - half[1]).abs() > 0.1 {
            let (narrow, wide, sign, nh, wh) = if half[0] < half[1] {
                (&a.2, &b.2, 1., half[0], half[1])
            } else {
                (&b.2, &a.2, -1., half[1], half[0])
            };
            if let Some(p) = split_taper(narrow, wide, sign, [nh, wh], Taper::Street, m) { out.asphalt.push(p); }
            if both {
                let (nw, ww) = if half[0] < half[1] { (nh + walks[0], wh + walks[1]) } else { (nh + walks[1], wh + walks[0]) };
                if let Some(p) = split_taper(narrow, wide, sign, [nw, ww], Taper::Street, m) { out.sidewalk.push(p); }
            }
        }
    }
}

/// Ribbons between two carriageways of one road: `island` where it makes a
/// median, `fill` where only paint parts them, `apart` for all.
struct Between {
    island: Vec<Polygon>,
    fill: Vec<Polygon>,
    apart: Vec<Polygon>,
}

fn between(net: &Network) -> Between {
    let mut out = Between { island: vec![], fill: vec![], apart: vec![] };
    let index = Index::roads(&net.roads);
    for (i, road) in net.roads.iter().enumerate() {
        if !road.oneway || road.roundabout || road.structure != Structure::Ground { continue; }
        let mut before: Option<(P, P, f64)> = None;
        // By segment, so that it doesn't matter where a unit sees it end.
        let steps = road.line.windows(2).flat_map(|w| {
            let count = (w[0].distance(w[1]) / net.frame.metre(w[0]) / 3.).ceil().max(1.) as usize;
            let along = (w[1] - w[0]).normalize_or_zero();
            (0..=count).map(move |k| (w[0].lerp(w[1], k as f64 / count as f64), along))
        });
        for (p, along) in steps {
            let here = Some((p, along)).and_then(|(p, along)| {
                let m = net.frame.metre(p);
                let twin = opposite(net, &index, i, p, along, 12.).map(|(_, q, gap)| (p, q, gap));
                // Parallel lanes split off for buses or a turn. A ramp can
                // share the mainline's ref on the far side of a separator.
                if ramp(&road.class) { return twin; }
                twin.or_else(|| index.near(p, road.width / 2. + 12. * m).into_iter().find_map(|n| {
                    let other = &net.roads[n.line];
                    let gap = (n.distance - (road.width + other.width) / 2.) / m;
                    let same = n.line != i && other.oneway && other.structure == Structure::Ground && other.layer == road.layer
                        && !ramp(&other.class) && !road.name.is_empty() && other.name == road.name;
                    (same && gap < 0.8 && n.along.dot(along) > 0.95 && along.dot(n.at - p).abs() < 0.2).then_some((p, n.at, 0.))
                }))
            });
            if let (Some(a), Some(b)) = (before, here) {
                if a.1.distance(b.1) < 3. * a.0.distance(b.0) + 0.5 && a.1.distance(b.1) > 0.05 {
                    let quad = Polygon::quad([a.0, b.0, b.1, a.1]);
                    let gap = a.2.max(b.2);
                    if gap <= 0.6 { out.fill.push(quad.clone()); } else if gap <= MEDIAN { out.island.push(quad.clone()); }
                    out.apart.push(quad);
                }
            }
            before = here;
        }
    }
    out
}

/// Paved paths and squares. Separate asphalt cycle tracks stay at road level.
fn paths(inputs: &Inputs) -> (Shape, Shape) {
    let (mut walks, mut cycles) = (vec![], vec![]);
    for f in &inputs.features {
        let class = f.tag("highway").unwrap_or("");
        if !matches!(class, "footway" | "pedestrian" | "path" | "cycleway") || tags::structure(&f.tags) != Structure::Ground || tags::unpaved(&f.tags)
            || ["indoor", "covered"].iter().any(|k| tags::set(&f.tags, k)) || f.tag("layer").is_some_and(|l| l != "0")
            || f.tag("tunnel").is_some_and(|t| t != "no") || f.is("footway", "crossing") || f.is("cycleway", "crossing") || f.is("path", "crossing") {
            continue;
        }
        let paved = f.tag("surface").is_some() || matches!(class, "pedestrian" | "cycleway") || f.is("footway", "sidewalk");
        if !paved { continue; }
        let out = if class == "cycleway" && f.is("surface", "asphalt") && f.evidence == Evidence::Mapped { &mut cycles } else { &mut walks };
        match &f.geometry {
            Geometry::Area(p) => out.push(p.clone()),
            Geometry::Line(nodes) => {
                let line: Vec<P> = nodes.iter().map(|n| n.1).filter(|p| p.is_finite()).collect();
                let usual = match class { "pedestrian" => 4., "cycleway" => 2.5, _ => 2. };
                let width = f.tag("width").and_then(|w| tags::metres(w, 0.8, 20.)).unwrap_or(usual);
                out.extend(stroke(&line, width, Cap::Butt).0);
            }
            Geometry::Point(_) => {}
        }
    }
    (Shape::union(walks), Shape::union(cycles))
}

/// Two rounded halves with a level gap between them for whoever crosses.
fn refuge(p: P, along: P) -> Vec<Polygon> {
    [-1., 1.].into_iter().map(|sign| {
        let (axis, side) = (along * sign, along.perp() * REFUGE);
        let (a, b) = (p + axis * 2., p + axis * 4.);
        let tip = (0..=6).map(|k| b + P::from_angle(side.to_angle() - PI * sign * f64::from(k) / 6.) * REFUGE);
        Polygon::new(vec![[a - side, a + side].into_iter().chain(tip).collect()])
    }).collect()
}

/// Small enough to be known in full wherever a part of it is.
fn whole(p: &Polygon, frame: &Frame) -> bool {
    let [lo, hi] = p.bounds();
    (hi - lo).max_element() < 100. * frame.metre(lo)
}

/// Drops crumbs and needles left between edges that nearly coincide.
fn tidy(shape: Shape, thin: f64, frame: &Frame) -> Shape {
    Shape(shape.0.into_iter().filter(|p| {
        let around: f64 = p.rings.iter().map(|r| geom::length(r) + r[0].distance(r[r.len() - 1])).sum();
        let area = p.area();
        { let m = frame.metre(p.rings[0][0]); !whole(p, frame) || area > 0.8 * m * m && 2. * area / around > thin * m }
    }).collect())
}

/// Without a land survey, OpenStreetMap centrelines can sit 1–2.5 m off the
/// painted lanes. For whole roads (<= 200 m, identical in neighbouring units),
/// align asymmetric `[left_half, right_half]` edges to clear painted lane
/// dividers in the aerial photo so kerbs match the real lanes.
fn photo_edges(inputs: &Inputs, net: &Network, survey: &Survey) -> Vec<[f64; 2]> {
    const WHOLE: f64 = 200.;
    const STEP: f64 = 0.1;
    const FLANK: usize = 5;
    let mut edges: Vec<[f64; 2]> = net.roads.iter().map(|r| [r.width / 2., r.width / 2.]).collect();
    let Some(photo) = &inputs.photo else { return edges };
    let buildings: Vec<([P; 2], &Polygon)> = inputs.features.iter().filter_map(|f| {
        let raised = ["min_height", "building:min_level", "layer"].iter().any(|k| f.tag(k).is_some_and(|v| v != "0"));
        match &f.geometry {
            Geometry::Area(p) if tags::set(&f.tags, "building") && !raised && !matches!(f.tag("building"), Some("roof" | "carport")) => Some((p.bounds(), p)),
            _ => None,
        }
    }).collect();

    for (i, road) in net.roads.iter().enumerate() {
        let m = net.frame.metre(road.line[0]);
        let len_m = geom::length(&road.line) / m;
        if road.structure != Structure::Ground || road.unpaved || road.roundabout || road.lanes < 2
            || matches!(road.class.as_str(), "service" | "track" | "footway" | "cycleway" | "path" | "pedestrian")
            || !(20. ..=WHOLE).contains(&len_m)
        { continue; }
        let Some((mid_p, _)) = at(&road.line, geom::length(&road.line) / 2.) else { continue };
        if survey.road.contains(mid_p) { continue; }

        let [a, b] = road.carriageway();
        let n_lanes = road.lanes as usize;
        let lane_w = (a - b) / n_lanes as f64;
        if lane_w < 2.2 { continue; }
        let borders: Vec<f64> = (0..=n_lanes).map(|k| a - lane_w * k as f64).collect();
        let middle = (!road.oneway).then(|| {
            if road.forward > 0 { road.lanes.saturating_sub(road.forward) as usize } else { n_lanes / 2 }
        });
        let half = road.width / 2.;
        let max_shift = (road.width * 0.25).min(2.6 * m);
        let span = half + max_shift + 1.0 * m;
        let cols = (2. * span / (STEP * m)).ceil() as usize + 1 + 2 * FLANK;
        let mid_col = (cols - 1) as f64 / 2.;
        let offset_of = |c: usize| (c as f64 - mid_col) * STEP * m;
        let col_of = |off: f64| (off / (STEP * m) + mid_col).round() as isize;

        let sample_step = 1.5 * m;
        let start = 6. * m;
        let end = geom::length(&road.line) - 6. * m;
        if end <= start + 6. * m { continue; }
        let mut prof = vec![0f64; cols];
        let mut rows = 0usize;
        let mut s = start;
        let mut row_l = vec![0f32; cols];
        let mut row_w = vec![0f32; cols];
        let mut row_y = vec![0f32; cols];
        while s <= end {
            if let Some((p, along)) = at(&road.line, s) {
                let mut ok = true;
                for c in 0..cols {
                    let Some([r, g, b]) = photo.at(p + along.perp() * offset_of(c)) else { ok = false; break };
                    row_l[c] = (r + g + b) / 3.;
                    row_w[c] = r.min(g).min(b);
                    row_y[c] = (r.min(g) - b - 4. - g * 0.043).max(0.);
                }
                if ok {
                    rows += 1;
                    for c in FLANK..cols - FLANK {
                        let (la, lb) = (row_l[c - FLANK], row_l[c + FLANK]);
                        let (low, high) = (la.min(lb), la.max(lb));
                        // Even asphalt on both sides: kerbs, cars, shadows and roofs fail here.
                        if low < 18. || high - low > 4. + 0.2 * high { continue; }
                        let wing_w = row_w[c - FLANK].max(row_w[c + FLANK]);
                        let wr = if row_w[c] > 28. { ((row_w[c] - wing_w * 1.05) / (6. + 0.16 * wing_w)).clamp(0., 1.) } else { 0. };
                        let wing_y = row_y[c - FLANK].max(row_y[c + FLANK]);
                        let yr = ((row_y[c] - wing_y) / 22.).clamp(0., 1.);
                        prof[c] += f64::from(wr.max(yr));
                    }
                }
            }
            s += sample_step;
        }
        if rows < 6 { continue; }
        for v in &mut prof { *v /= rows as f64; }
        let peak = |off: f64| -> f64 {
            let c = col_of(off);
            (-2..=2).filter_map(|d| usize::try_from(c + d).ok().and_then(|u| prof.get(u)).copied()).fold(0., f64::max)
        };
        let eval = |dx: f64| -> (f64, f64) {
            let mut div_score = 0.;
            for (k, &b) in borders.iter().enumerate().take(n_lanes).skip(1) {
                let w = if middle == Some(k) { 2. } else { 1. };
                div_score += w * peak(b + dx);
            }
            let ctr_pen: f64 = borders.windows(2).map(|w| peak((w[0] + w[1]) / 2. + dx)).sum();
            (div_score, div_score - 1.2 * ctr_pen - 0.03 * (dx / m).abs())
        };

        let (_, base_score) = eval(0.);
        let mut best = (0., 0., base_score);
        let steps = (max_shift / (0.1 * m)).floor() as i32;
        for step in -steps..=steps {
            let dx = f64::from(step) * 0.1 * m;
            let (left_h, right_h) = (half + dx, half - dx);
            if left_h < 1.2 * m || right_h < 1.2 * m { continue; }
            let (div_s, score) = eval(dx);
            if score > best.2 { best = (dx, div_s, score); }
        }
        let (dx, div_s, score) = best;
        if dx.abs() < 0.35 * m || div_s < 0.35 || score < base_score + 0.18 { continue; }
        let (left_h, right_h) = (half + dx, half - dx);
        // Never shift a road's kerb into a building.
        let hits_building = (1..=5).any(|k| {
            let Some((p, along)) = at(&road.line, geom::length(&road.line) * f64::from(k) / 6.) else { return false };
            let edge = p + along.perp() * if dx > 0. { left_h } else { -right_h };
            buildings.iter().any(|(bb, poly)| geom::overlaps(*bb, [edge, edge]) && poly.contains(edge))
        });
        if !hits_building { edges[i] = [left_h, right_h]; }
    }
    edges
}

/// Shoulders extend the paved surface without moving the lane paint. Where
/// a survey gives the outline we use that instead. Don't infer extra asphalt
/// at toll fans, ramps, in roadworks or on a width mapped edge to edge.
pub(super) fn shoulders(inputs: &Inputs) -> impl Fn(&map_core::Road) -> Option<[f64; 2]> + '_ {
    let mainlines: BTreeMap<_, _> = inputs.features.iter().filter(|f| f.is("highway", "motorway")).map(|f| (f.id, &f.tags)).collect();
    move |road| {
        if !road.oneway || road.unpaved || road.structure == Structure::Tunnel { return None; }
        let tags = mainlines.get(&road.id)?;
        Some(shoulder_widths(road, tags, inputs.frame.metre(road.line[0])))
    }
}

fn shoulder_widths(road: &map_core::Road, tags: &map_core::Tags, m: f64) -> [f64; 2] {
    let reverse = matches!(tags.get("oneway").map(String::as_str), Some("-1" | "reverse"));
    // A span can be narrower than its approaches. Require mapped
    // shoulders on the bridge itself, and keep surveyed decks intact.
    let default = road.structure == Structure::Ground && road.lanes >= 2 && (road.speed == 0 || road.speed >= 80)
        && !tags.contains_key("width") && !tags.contains_key("est_width") && !tags.contains_key("construction");
    [0, 1].map(|i| {
        let side = ["left", "right"][i ^ usize::from(reverse)];
        let specific = tags.get(&format!("shoulder:{side}")).or_else(|| tags.get("shoulder:both"));
        let usual = if i == 0 { 0.5 } else { 2.5 };
        let width = tags.get(&format!("shoulder:{side}:width")).or_else(|| tags.get("shoulder:both:width"))
            .or_else(|| tags.get("shoulder:width").filter(|_| i == 1)).and_then(|v| tags::metres(v, 0., 5.));
        let present = match specific.or_else(|| tags.get("shoulder")).map(String::as_str) {
            Some("no" | "none") => false,
            Some("left" | "right") => tags.get("shoulder").is_some_and(|v| v == side),
            Some("yes" | "both" | "hard") => true,
            _ => default || width.is_some(),
        };
        m * if present { width.unwrap_or(usual) } else { 0. }
    })
}

pub fn build(inputs: &Inputs, net: &Network, sites: &[Site], out: &mut Roads) {
    let circles = Circuits::new(inputs, net);
    let (paths, cycles) = paths(inputs);
    let survey = Survey::new(inputs, net, &circles, &cycles);
    let mut edges = photo_edges(inputs, net, &survey);
    let shoulders = shoulders(inputs);
    for (road, edge) in net.roads.iter().zip(&mut edges) {
        if road.structure != Structure::Ground { continue; }
        if let Some(extra) = shoulders(road) {
            for i in 0..2 { edge[i] = edge[i].max(road.width / 2. + extra[i]); }
        }
    }
    let mut circulating = circles.paving(&survey);
    let mut aprons = crate::tolls::tapers(inputs, net, out);
    aprons.extend(out.toll_fans.iter().map(|f| f.apron.clone()));
    let mut paved = Corner { asphalt: aprons, sidewalk: vec![] };
    let (kerbs, squares) = (Kerbs::new(&survey.road), Kerbs::new(&survey.walk));
    let (kerbs_index, squares_index) = (kerbs.index(), squares.index());
    // Where one drives across a square or a long sidewalk.
    let mut lanes = vec![];
    for (i, road) in net.roads.iter().enumerate().filter(|(_, r)| r.structure == Structure::Ground) {
        let [left_h, right_h] = edges[i];
        // Surveyed kerbs replace those guessed from the width.
        for (_, line) in kerbs.split(&kerbs_index, &road.line).into_iter().filter(|part| !part.0) {
            for (inside, part) in squares.split(&squares_index, &line) {
                // A driveway crosses a sidewalk without interrupting it.
                if inside && (road.class != "service" || geom::length(&part) > 6. * net.frame.metre(road.line[0])) { lanes.extend(band(&part, left_h, right_h).0); }
            }
            let surface = if circles.lane[i] { &mut circulating } else { &mut paved.asphalt };
            surface.extend(band(&line, left_h, right_h).0);
            if road.left.sidewalk > 0. { paved.sidewalk.extend(band(&line, left_h + road.left.sidewalk, 0.).0); }
            if road.right.sidewalk > 0. { paved.sidewalk.extend(band(&line, 0., right_h + road.right.sidewalk).0); }
        }
    }
    let separators = Separators::new(inputs, out);
    let mut splitters = vec![];
    for arms in net.arms.values() {
        let road = &net.roads[arms[0].road];
        let node = if arms[0].start { road.line[0] } else { road.line[road.line.len() - 1] };
        if survey.road.contains(node) { continue; }
        circulating.extend(circles.join(arms, &edges, node));
        if let Some(fork) = Fork::new(net, arms) {
            splitters.extend(fork.pave(&edges, &kerbs, &kerbs_index, &separators, &mut paved.asphalt));
        } else {
            junction(net, &edges, arms, &circles, &mut paved);
        }
    }
    for f in &inputs.features {
        match &f.geometry {
            Geometry::Area(p) if f.is("highway", "service") && tags::structure(&f.tags) == Structure::Ground && !tags::unpaved(&f.tags) => paved.asphalt.push(p.clone()),
            Geometry::Point(p) if f.tag("highway").is_some_and(|h| h == "turning_circle") => {
                // On the road's end, unless the map has it elsewhere.
                if net.arms.get(&f.id.number()).is_some_and(|a| net.roads[a[0].road].structure == Structure::Ground) && !survey.road.contains(*p) {
                    let r = f.tag("diameter").and_then(|d| tags::metres(d, 6., 40.)).unwrap_or(12.) / 2.;
                    paved.asphalt.push(Polygon::new(vec![(0..32).map(|k| *p + P::from_angle(TAU * f64::from(k) / 32.) * r).collect()]));
                }
            }
            _ => {}
        }
    }
    let between = between(net);
    paved.asphalt.extend(between.fill);
    let lanes = Shape::union(lanes).minus(&survey.island);
    // Keep the circulating pavement separate through the junction
    // fills. Crossing refuges on the approaches must leave it clear.
    let (circulating, mapped) = circles.surfaces(inputs, &survey, circulating);
    let asphalt = Shape(paved.asphalt).or(&circulating).minus(&survey.walk).minus(&survey.island).or(&survey.road).or(&lanes);
    // Crumbs of a guessed width that stick out behind surveyed sidewalks.
    let roads = Index::new(net.roads.iter().map(|r| if r.structure == Structure::Ground { &r.line[..] } else { &[] }));
    let mut asphalt = Shape(asphalt.0.into_iter().filter(|p| {
        if p.area() > 60. * net.frame.metre(p.rings[0][0]).powi(2) || !whole(p, &net.frame) { return true; }
        // A short cycle track or painted centre can have no driving line.
        if !cycles.is_empty() && !cycles.and(&p.clone().into()).is_empty() { return true; }
        if !mapped.is_empty() && !mapped.and(&p.clone().into()).is_empty() { return true; }
        roads.segments(p.bounds()).into_iter().any(|(r, j)| {
            let w = [net.roads[r].line[j], net.roads[r].line[j + 1]];
            let ring = &p.rings[0];
            p.contains(w[0]) || p.contains(w[1]) || (0..ring.len()).any(|i| cross(w, [ring[i], ring[(i + 1) % ring.len()]]).is_some())
        })
    }).collect());

    // A mapped splitter can be smaller than the holes we clean up.
    let splitters = Shape(splitters).minus(&survey.walk);
    let protected = |p| survey.island.contains(p) || survey.walk.contains(p) || splitters.contains(p);
    // Holes: the middle of a roundabout is an island, crumbs are road.
    let mut islands = survey.island.0.clone();
    islands.extend(mapped.0.iter().cloned());
    for polygon in &mut asphalt.0 {
        let outer = polygon.rings.remove(0);
        polygon.rings.retain(|hole| {
            let solid = Polygon::new(vec![hole.clone()]);
            let m = net.frame.metre(hole[0]);
            let area = solid.area() / (m * m);
            if protected(solid.centroid()) { return true; }
            if !whole(&solid, &net.frame) { return true; }
            let middle = area < 3000. && circles.encloses(hole);
            if middle {
                // Even an off-centre survey patch owns its footprint.
                let part = Shape::from(solid.clone());
                if [&mapped, &survey.island, &survey.walk].into_iter().any(|s| !s.is_empty() && !s.and(&part).is_empty()) { return true; }
            }
            if area < 4. || 2. * area / (geom::length(hole) + hole[0].distance(hole[hole.len() - 1])) * m < 0.35 {
                // A small hole cut by the survey is still real.
                return middle && hole.iter().all(|&p| !kerbs_index.near(p, 0.01 * m).is_empty());
            }
            if middle { islands.push(solid); }
            true
        });
        polygon.rings.insert(0, outer);
    }
    let medians = tidy(Shape::union(between.island).minus(&asphalt), 0.3, &net.frame);
    islands.extend(medians.0);
    islands.extend(splitters.0);
    let mut refuges = vec![];
    for site in sites.iter().filter(|s| s.island) {
        let road = &net.roads[site.road];
        let [left, right] = road.carriageway();
        // Without room beside it the refuge is between two carriageways, or
        // only painted.
        if road.oneway || road.structure != Structure::Ground || left - right < 6.4 * net.frame.metre(road.line[0]) { continue; }
        let n = geom::length(&road.line);
        if site.station < 5. || site.station > n - 5. { continue; }
        let Some((p, along)) = at(&road.line, site.station) else { continue };
        if survey.road.contains(p) { continue; }
        refuges.extend(refuge(p + along.perp() * (left + right) / 2., along));
    }
    // A crossing on an approach may have room for only the far half.
    if !circulating.is_empty() { refuges.retain(|p| circulating.and(&p.clone().into()).is_empty()); }
    let refuges = Shape::union(refuges).and(&asphalt);
    let asphalt = asphalt.minus(&refuges);
    islands.extend(refuges.0);
    let island = Shape::union(islands).minus(&asphalt);

    // Outside the survey use the mapped width. Never turn a refuge,
    // median or surveyed sidewalk into a piece of road.
    let asphalt = if cycles.is_empty() { asphalt } else { asphalt.or(&cycles.minus(&survey.walk).minus(&island)) };
    // Join a path to the sidewalk or kerb it runs along.
    let walks = Shape::union(paved.sidewalk).or(&paths).minus(&Shape::union(between.apart));
    let walks = walks.or(&survey.walk);
    let seams = close(&walks.or(&asphalt), &paths, paths.bounds());
    let buildings = inputs.features.iter().filter_map(|f| {
        let raised = ["min_height", "building:min_level", "layer"].iter().any(|k| f.tag(k).is_some_and(|v| v != "0"));
        match &f.geometry {
            Geometry::Area(p) if tags::set(&f.tags, "building") && !raised && !matches!(f.tag("building"), Some("roof" | "carport")) => Some(p),
            _ => None,
        }
    });
    // In one step: each overlay goes over the whole unit.
    let taken = Shape(asphalt.0.iter().chain(&island.0).chain(buildings).cloned().collect());
    let sidewalk = Shape(walks.0.into_iter().chain(seams).collect()).minus(&taken);
    out.asphalt = asphalt;
    out.sidewalk = tidy(sidewalk, 0.2, &net.frame);
    out.island = island;
}
