//! Things that stand up: walls, buildings, bridges and tunnels.
use crate::drape::{cells, stations, Builder, Local, Surface};
use map_core::geom::{self, bounds, length, offset};
use map_core::{Barrier, Building, Cut, Deck, Geometry, Inputs, Platform, Polygon, Roads, Roof, Shape, Structure, Wire, P};
use map_format::mesh::Vertex;
use map_format::proto::{GroundFloor, Material, Run};
use std::collections::{BTreeMap, HashMap};

pub type Meshes = BTreeMap<i32, Builder>;

pub fn mesh(meshes: &mut Meshes, material: Material) -> &mut Builder {
    meshes.entry(material as i32).or_default()
}

/// A wall seen from the right of a → b, between two heights at each end.
pub fn wall(out: &mut Builder, local: &Local, [a, b]: [P; 2], low: [f64; 2], high: [f64; 2], rgb: u32) {
    let [la, lb] = [local.at(a, low[0]), local.at(b, low[1])];
    let [ha, hb] = [local.at(a, high[0]), local.at(b, high[1])];
    out.face([la, lb, hb], rgb);
    out.face([la, hb, ha], rgb);
}

/// Walls up from the edges of a shape that `sides` takes, following the
/// ground, but not where a tile was cut.
pub fn curtain(out: &mut Builder, local: &Local, surface: &Surface, shape: &Shape, sides: impl Fn(P, P) -> bool, heights: impl Fn(P) -> [f64; 2]) {
    for ring in shape.0.iter().flat_map(|p| &p.rings) {
        for i in 0..ring.len() {
            let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
            if on_rim(local, a, b) { continue; }
            out.edge();
            for w in stations(surface, a, b).windows(2) {
                let [p, q] = [w[0], w[1]];
                if !sides(p, q) { continue; }
                let ([lp, hp], [lq, hq]) = (heights(p), heights(q));
                if hp > lp || hq > lq { wall(out, local, [p, q], [lp, lq], [hp.max(lp), hq.max(lq)], 0); }
            }
        }
    }
}

/// Whether an edge runs along the rim of the tile.
fn on_rim(local: &Local, a: P, b: P) -> bool {
    let [lo, hi] = local.rim;
    [(a.x, b.x, lo.x, hi.x), (a.y, b.y, lo.y, hi.y)].into_iter()
        .any(|(a, b, lo, hi)| [lo, hi].iter().any(|k| (a - k).abs() < 2e-3 && (b - k).abs() < 2e-3))
}

/// A roof is the lowest of a few planes above the eaves: (gradient, offset).
type Plane = (P, f64);

fn above_eaves(planes: &[Plane], p: P) -> f64 {
    planes.iter().map(|(g, c)| g.dot(p) + c).fold(f64::INFINITY, f64::min).max(0.)
}

/// The tightest box around an outline: its middle, the long axis and half
/// the extents along and across.
fn frame(ring: &[P]) -> (P, P, P) {
    let mut best = (f64::INFINITY, (P::ZERO, P::X, P::ZERO));
    for i in 0..ring.len() {
        let d = (ring[(i + 1) % ring.len()] - ring[i]).normalize_or_zero();
        if d == P::ZERO { continue; }
        let turned: Vec<P> = ring.iter().map(|p| P::new(p.dot(d), p.dot(d.perp()))).collect();
        let [lo, hi] = bounds(&turned);
        let (size, middle) = (hi - lo, (lo + hi) / 2.);
        if size.x * size.y < best.0 - 1e-6 {
            let centre = d * middle.x + d.perp() * middle.y;
            best = (size.x * size.y, if size.x >= size.y { (centre, d, size / 2.) } else { (centre, d.perp(), P::new(size.y, size.x) / 2.) });
        }
    }
    best.1
}

fn planes(b: &Building) -> Vec<Plane> {
    let (centre, along, half) = frame(&b.polygon.rings[0]);
    if b.roof == Roof::Flat || b.roof_height < 0.2 || half.y < 0.5 { return vec![(P::ZERO, 0.)]; }
    let rise = b.roof_height;
    // Zero at `reach` from the middle on that side, `rise` at `run` inwards.
    let side = |d: P, reach: f64, run: f64| (-d * (rise / run), (reach + centre.dot(d)) * rise / run);
    let across = along.perp();
    let mut planes = vec![side(across, half.y, half.y), side(-across, half.y, half.y)];
    let run = match b.roof {
        Roof::Hipped => half.y,
        Roof::Pyramidal => half.x,
        _ => return planes,
    };
    planes.extend([side(along, half.x, run), side(-along, half.x, run)]);
    planes
}

/// The side of a line where `g · p + c <= 0`, as far as buildings go.
fn half_plane(g: P, c: f64, near: P) -> Shape {
    let n = g.normalize();
    let foot = near - n * ((near.dot(g) + c) / g.length());
    let (t, far) = (n.perp() * 1000., n * 1000.);
    Polygon::quad([foot - t, foot + t, foot + t - far, foot - t - far]).into()
}

/// What stands around a wall and decides on its windows.
pub struct Around<'a> {
    buildings: &'a [Building],
    /// By cells of [`CELL`] metres.
    near: HashMap<[i32; 2], Vec<u32>>,
    shops: HashMap<[i32; 2], Vec<P>>,
    /// Where people walk or drive.
    streets: [&'a Shape; 2],
}

const CELL: f64 = 24.;

fn cell(p: P) -> [i32; 2] {
    (p / CELL).floor().to_array().map(|v| v as i32)
}

impl<'a> Around<'a> {
    pub fn new(inputs: &Inputs, buildings: &'a [Building], streets: [&'a Shape; 2]) -> Self {
        let mut near: HashMap<_, Vec<_>> = HashMap::new();
        for (i, b) in buildings.iter().enumerate() {
            let [lo, hi] = b.polygon.bounds().map(cell);
            for x in lo[0]..=hi[0] { for y in lo[1]..=hi[1] { near.entry([x, y]).or_default().push(i as u32); } }
        }
        let mut shops: HashMap<_, Vec<_>> = HashMap::new();
        for f in &inputs.features {
            let Geometry::Point(p) = f.geometry else { continue };
            let open = f.tag("shop").is_some_and(|s| s != "vacant")
                || f.tag("amenity").is_some_and(|a| matches!(a, "restaurant" | "cafe" | "bar" | "pub" | "fast_food" | "bank" | "pharmacy" | "ice_cream" | "post_office"));
            if open { shops.entry(cell(p)).or_default().push(p); }
        }
        Self { buildings, near, shops, streets }
    }

    /// At how many of three places along a wall another building stands before
    /// it and is so high at least.
    fn covered(&self, a: P, c: P, high: f64) -> usize {
        let out = -(c - a).normalize_or_zero().perp();
        [0.2, 0.5, 0.8].into_iter().filter(|&t| {
            let p = a.lerp(c, t) + out * 0.5;
            self.near.get(&cell(p)).is_some_and(|l| l.iter().map(|&i| &self.buildings[i as usize])
                .any(|o| o.min_height < 0.5 && o.height - o.roof_height > high && o.polygon.contains(p)))
        }).count()
    }

    /// The bits of `Run::walls`.
    fn wall(&self, b: &Building, a: P, c: P, eaves: f64) -> u32 {
        let n = a.distance(c);
        if n < 0.3 { return 0; }
        let along = (c - a) / n;
        let out = -along.perp();
        if self.covered(a, c, eaves * 0.75) > 1 { return 2; }
        if b.min_height > 0. || n < 2.5 { return 0; }
        let p = a.lerp(c, 0.5);
        if ![2.5, 6., 11.].iter().any(|d| self.streets.iter().any(|s| s.contains(p + out * *d))) { return 0; }
        let retail = matches!(b.usage.as_str(), "retail" | "commercial" | "supermarket" | "kiosk" | "hotel");
        let [x, y] = cell(p);
        let sells = |s: &P| {
            let q = *s - a;
            (-1. ..n + 1.).contains(&q.dot(along)) && (-9. ..3.).contains(&q.dot(out))
        };
        u32::from(retail || (-1..2).any(|i| (-1..2).any(|j| self.shops.get(&[x + i, y + j]).is_some_and(|l| l.iter().any(sells)))))
    }
}

fn ground(usage: &str) -> GroundFloor {
    match usage {
        "" => GroundFloor::Unknown,
        "restaurant" | "cafe" | "bar" | "pub" | "fast_food" | "ice_cream" | "biergarten" | "food_court" => GroundFloor::Food,
        "bank" | "post_office" | "bureau_de_change" | "cinema" | "theatre" | "library" | "clinic" | "doctors" | "dentist" | "veterinary" | "kindergarten"
        | "office" => GroundFloor::Service,
        _ => GroundFloor::Shop,
    }
}

/// `part` is [`Local::part`] of its middle. Where there is one it is only seen
/// from afar: walls between neighbours aren't.
pub fn building(meshes: &mut Meshes, local: &Local, surface: &Surface, around: &Around, b: &Building, part: u32) {
    let Some(ring) = b.polygon.rings.first().filter(|r| r.len() > 2) else { return };
    let foot = ring.iter().map(|&p| surface.at(p)).fold(f64::INFINITY, f64::min);
    let planes = planes(b);
    let rise = if planes.len() > 1 { b.roof_height } else { 0. };
    let eaves = foot + (b.height - rise).max(b.min_height + 0.2);
    let top = |p: P| eaves + above_eaves(&planes, p);
    let floor = if b.min_height > 0. { foot + b.min_height } else { foot - 0.3 };

    // Canopies and sheds have no windows.
    let material = if b.levels == 0 || b.height - b.min_height < 2.4 { Material::Wall } else { Material::Facade };
    let walls = mesh(meshes, material);
    let facade = material == Material::Facade;
    walls.part(part);
    // Centimetres.
    let grain = if part > 0 { 10. } else { 1. };
    let looks = Run { rgb: b.wall_rgb, ..Default::default() };
    walls.begin(if facade { Run { front: b.front as i32, levels: b.levels, built: b.built[1], ground: ground(&b.ground_use) as i32, ..looks } } else { looks });
    for ring in &b.polygon.rings {
        let mut along = 0.;
        for i in 0..ring.len() {
            let (a, c) = (ring[i], ring[(i + 1) % ring.len()]);
            let n = a.distance(c);
            if part > 0 && around.covered(a, c, [a, a.lerp(c, 0.5), c].map(top).into_iter().fold(0., f64::max) - foot - 0.2) == 3 {
                along += n;
                continue;
            }
            // The roof line bends where two planes cross.
            let mut at = vec![0., 1.];
            for (i, p) in planes.iter().enumerate() {
                for q in &planes[i + 1..] {
                    let (s, e) = ((p.0 - q.0).dot(a) + p.1 - q.1, (p.0 - q.0).dot(c) + p.1 - q.1);
                    if s * e < 0. { at.push(s / (s - e)); }
                }
            }
            at.sort_by(f64::total_cmp);
            if facade { walls.wall(around.wall(b, a, c, eaves - foot)); } else { walls.edge(); }
            for w in at.windows(2) {
                let corner = |t: f64, height: f64| Vertex {
                    at: local.at(a.lerp(c, t), height),
                    uv: [along + n * t, height - foot].map(|v| (v * 100. / grain).round() as i32 * grain as i32),
                };
                let (p, q) = (a.lerp(c, w[0]), a.lerp(c, w[1]));
                let quad = [corner(w[0], floor), corner(w[1], floor), corner(w[1], top(q)), corner(w[0], top(p))];
                walls.textured([quad[0], quad[1], quad[2]], b.wall_rgb);
                walls.textured([quad[0], quad[2], quad[3]], b.wall_rgb);
            }
            along += n;
        }
    }

    let roof = mesh(meshes, if planes.len() > 1 { Material::RoofTile } else { Material::RoofFlat });
    roof.part(part);
    let near = b.polygon.centroid();
    for (i, p) in planes.iter().enumerate() {
        let mut part = Shape::from(b.polygon.clone());
        for (j, q) in planes.iter().enumerate() {
            let g = p.0 - q.0;
            if i != j && g.length() > 1e-9 { part = part.and(&half_plane(g, p.1 - q.1, near)); }
        }
        roof.edge();
        for piece in &part.0 {
            let (points, faces) = piece.triangulate();
            for f in faces {
                roof.face(f.map(|i| local.at(points[i as usize], top(points[i as usize]))), b.roof_rgb);
            }
        }
    }
    if b.min_height > 0. {
        let (points, faces) = b.polygon.triangulate();
        roof.edge();
        for [a, b, c] in faces { roof.face([a, c, b].map(|i| local.at(points[i as usize], floor)), 0); }
    }
}

/// A wall or fence with some thickness, cut at the tile's edge.
pub fn barrier(meshes: &mut Meshes, local: &Local, surface: &Surface, b: &Barrier) {
    let half = b.thickness.max(0.04) / 2.;
    let out = mesh(meshes, b.material);
    for part in local.shape().clip(&b.line, true) {
        for w in part.windows(2) {
            let side = (w[1] - w[0]).normalize_or_zero().perp() * half;
            if side == P::ZERO { continue; }
            for s in stations(surface, w[0], w[1]).windows(2) {
                let low = [s[0], s[1]].map(|p| surface.at(p) - 0.1);
                let high = if b.tops.is_empty() { low.map(|h| h + 0.1 + b.height) } else { [s[0], s[1]].map(|p| geom::value(&b.line, &b.tops, p)) };
                block(out, local, [s[0], s[1]], side, low, high);
            }
        }
    }
}

/// Thin prisms, straight between a wire's points. Cut at the tile's edge.
pub fn wire(meshes: &mut Meshes, local: &Local, w: &Wire, foot: impl Fn(P) -> f64) {
    let out = mesh(meshes, Material::Metal);
    let r = if w.contact { 0.013 } else { 0.009 };
    let tops: Vec<f64> = w.line.iter().zip(&w.heights).map(|(p, h)| foot(*p) + h).collect();
    for part in local.shape().clip(&w.line, true) {
        for e in part.windows(2) {
            let side = (e[1] - e[0]).normalize_or_zero().perp() * r;
            out.edge();
            let ring = |p: P| { let h = geom::value(&w.line, &tops, p); [local.at(p, h + r), local.at(p + side, h - r), local.at(p - side, h - r)] };
            let (a, b) = (ring(e[0]), ring(e[1]));
            for k in 0..3 {
                let next = (k + 1) % 3;
                out.face([a[k], a[next], b[next]], 0x33383b);
                out.face([a[k], b[next], b[k]], 0x33383b);
            }
        }
    }
}

/// Cut at the tile's edge.
pub fn platform(meshes: &mut Meshes, local: &Local, p: &Platform) {
    let out = mesh(meshes, p.material);
    for part in &Shape::from(p.polygon.clone()).and(&local.shape()).0 {
        let (points, faces) = part.triangulate();
        out.edge();
        for f in faces { out.face(f.map(|i| local.at(points[i as usize], p.top)), p.rgb); }
        for ring in &part.rings {
            for i in 0..ring.len() {
                let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
                if on_rim(local, a, b) { continue; }
                out.edge();
                wall(out, local, [a, b], [p.bottom; 2], [p.top; 2], p.rgb);
            }
        }
    }
    let Some(foot) = p.piles else { return };
    for ring in &p.polygon.rings {
        let mut left = 0.;
        for i in 0..ring.len() {
            let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
            // A pile about every four metres, inside the edge.
            let n = a.distance(b);
            let along = (b - a) / n.max(1e-9);
            while left < n {
                let middle = a + along * left + along.perp() * 0.2;
                left += 4.;
                if !local.owns(middle) { continue; }
                let (u, v) = (along * 0.11, along.perp() * 0.11);
                let corners = [middle - u - v, middle + u - v, middle + u + v, middle - u + v];
                for k in 0..4 {
                    out.edge();
                    wall(out, local, [corners[k], corners[(k + 1) % 4]], [foot; 2], [p.bottom; 2], 0x4d453c);
                }
            }
            left -= n;
        }
    }
}

/// Two long sides and the top.
fn block(out: &mut Builder, local: &Local, [a, b]: [P; 2], side: P, low: [f64; 2], high: [f64; 2]) {
    out.edge();
    wall(out, local, [a - side, b - side], low, high, 0);
    out.edge();
    wall(out, local, [b + side, a + side], [low[1], low[0]], [high[1], high[0]], 0);
    out.edge();
    let [p, q, r, s] = [local.at(a - side, high[0]), local.at(b - side, high[1]), local.at(b + side, high[1]), local.at(a + side, high[0])];
    out.face([p, q, r], 0);
    out.face([p, r, s], 0);
}

/// Clear height inside a tunnel, and what covers it at least.
const INSIDE: f64 = 5.2;
const COVER: f64 = 0.6;
const SLAB: f64 = 0.9;
const KERB: f64 = 0.12;

/// Where a tunnel is too shallow for a roof, so the ground is open above it.
/// Ground surfaces leave this out.
pub fn cutting(deck: &Deck, surface: &Surface) -> Shape {
    if deck.structure != Structure::Tunnel { return Shape::default(); }
    let total = length(&deck.line);
    let steps = (total / 2.).ceil().max(1.) as usize;
    let shallow = |s: f64| geom::at(&deck.line, s).is_none_or(|(p, _)| surface.at(p) - deck.height(p) < INSIDE + COVER);
    let mut open = Shape::default();
    let mut start = None;
    for i in 0..=steps {
        let s = total * i as f64 / steps as f64;
        match (shallow(s), start) {
            (true, None) => start = Some(s),
            (false, Some(from)) => {
                open = open.or(&across(deck, from, s));
                start = None;
            }
            _ => {}
        }
    }
    if let Some(from) = start { open = open.or(&across(deck, from, total)); }
    open.and(&deck.outline)
}

fn across(deck: &Deck, from: f64, to: f64) -> Shape {
    geom::stroke(&geom::slice(&deck.line, from, to), 60., geom::Cap::Butt)
}

/// What a wall keeps back: beyond it, the ground or another cut. `raised` says
/// how high the paving at a place is above either.
pub fn retain(meshes: &mut Meshes, local: &Local, surface: &Surface, roads: &Roads, raised: impl Fn(P) -> f64) {
    let ground = surface.ground;
    let area = [local.rim[0] - 1., local.rim[1] + 1.];
    let decks: Vec<&Deck> = roads.decks.iter().filter(|d| geom::overlaps(d.outline.bounds(), area)).collect();
    let cuts: Vec<&Cut> = ground.cuts.iter().filter(|c| geom::overlaps(c.bounds, area)).collect();
    for cut in &cuts {
        for ring in cut.shape.and(&local.shape()).0.iter().flat_map(|p| &p.rings) {
            for i in 0..ring.len() {
                let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
                if on_rim(local, a, b) { continue; }
                let out = -(b - a).normalize_or_zero().perp();
                mesh(meshes, Material::Concrete).edge();
                for w in stations(surface, a, b).windows(2) {
                    let beyond = (w[0] + w[1]) / 2. + out * 0.1;
                    let floor = w.iter().map(|&p| cut.at(ground, p)).collect::<Vec<_>>();
                    let other = cuts.iter().find(|c| !std::ptr::eq(**c, *cut) && c.rows.contains(beyond));
                    let bank = |p: P| other.map_or_else(|| surface.at(p), |c| c.at(ground, p));
                    // The wall between two cuts is the lower one's.
                    if other.is_some_and(|_| floor[0] + floor[1] > bank(w[0]) + bank(w[1])) { continue; }
                    // Over the mouth of a tunnel only.
                    let under = |p: P| decks.iter().find(|d| d.structure == Structure::Tunnel && d.outline.contains(beyond)).map(|d| if solid_above(d, surface, beyond) { d.height(p) + INSIDE } else { f64::INFINITY });
                    let low = [0, 1].map(|k| under(w[k]).map_or(floor[k], |h| h.max(floor[k])));
                    let high = [0, 1].map(|k| bank(w[k]));
                    let [mine, theirs] = [-0.1, 0.1].map(|d| raised((w[0] + w[1]) / 2. + out * d));
                    let step = (high[0] + high[1] - floor[0] - floor[1]) / 2.;
                    if step.abs() + mine + theirs < 0.02 || low[0].is_infinite() { continue; }
                    // Whoever walks or drives above a wall is kept from falling.
                    // It rises with the drop.
                    let lip = [0, 1].map(|k| ((high[k] - floor[k]).abs() / DROP - 0.5).clamp(0., 1.) * PARAPET);
                    let some = lip[0] + lip[1] > 0.02;
                    let concrete = mesh(meshes, Material::Concrete);
                    if step > 0. {
                        let high = high.map(|h| h + theirs);
                        wall(concrete, local, [w[1], w[0]], [low[1], low[0]], [high[1].max(low[1]) + lip[1], high[0].max(low[0]) + lip[0]], 0);
                        if some { coping(concrete, local, [w[1], w[0]], out * THICK, [high[1].max(low[1]), high[0].max(low[0])], [lip[1], lip[0]]); }
                    } else {
                        let floor = [floor[0] + mine, floor[1] + mine];
                        wall(concrete, local, [w[0], w[1]], [high[0] - 0.1, high[1] - 0.1], [floor[0] + lip[0], floor[1] + lip[1]], 0);
                        if some { coping(concrete, local, [w[0], w[1]], -out * THICK, floor, lip); }
                    }
                }
            }
        }
    }
}

/// Has a full parapet.
const DROP: f64 = 0.9;
const PARAPET: f64 = 0.85;
const THICK: f64 = 0.22;

/// The top and the far side of a parapet whose near side is a wall seen from
/// the right of a → b.
fn coping(out: &mut Builder, local: &Local, [a, b]: [P; 2], away: P, foot: [f64; 2], lip: [f64; 2]) {
    let top = [foot[0] + lip[0], foot[1] + lip[1]];
    out.edge();
    let [p, q, r, s] = [local.at(a, top[0]), local.at(b, top[1]), local.at(b + away, top[1]), local.at(a + away, top[0])];
    out.face([p, q, r], 0);
    out.face([p, r, s], 0);
    out.edge();
    wall(out, local, [b + away, a + away], [foot[1] - 0.1, foot[0] - 0.1], [top[1], top[0]], 0);
    out.edge();
}

/// Whether a tunnel has its roof there.
fn solid_above(deck: &Deck, surface: &Surface, p: P) -> bool {
    surface.at(p) - deck.height(p) >= INSIDE + COVER
}

/// Banks around water, seen from it, and the steps between a river's levels.
pub fn shore(meshes: &mut Meshes, local: &Local, surface: &Surface, wet: &[(Shape, f64)], water: &[(Shape, f64)]) {
    let water: Vec<_> = water.iter().filter(|w| geom::overlaps(w.0.bounds(), local.rim)).collect();
    for (shape, level) in wet {
        for ring in shape.0.iter().flat_map(|p| &p.rings) {
            for k in 0..ring.len() {
                let (a, b) = (ring[k], ring[(k + 1) % ring.len()]);
                let beyond = (a + b) / 2. - (b - a).normalize_or_zero().perp() * 0.05;
                if let Some((_, other)) = water.iter().find(|w| w.1 != *level && w.0.contains(beyond)) {
                    // Downhill under the lower one. A step would throw a shadow.
                    let away = -(b - a).normalize_or_zero().perp() * (level - other) * 10.;
                    if other < level {
                        let [p, q, r, s] = [local.at(a, *level), local.at(a + away, *other), local.at(b + away, *other), local.at(b, *level)];
                        let out = mesh(meshes, Material::Water);
                        out.face([p, q, r], 0);
                        out.face([p, r, s], 0);
                    }
                    continue;
                }
                if on_rim(local, a, b) { continue; }
                let out = mesh(meshes, Material::Concrete);
                out.edge();
                for w in stations(surface, a, b).windows(2) {
                    let high = [w[1], w[0]].map(|p| surface.at(p).max(level - 0.3));
                    if high.iter().any(|&h| h > level - 0.3) { wall(out, local, [w[1], w[0]], [level - 0.3; 2], high, 0); }
                }
            }
        }
    }
}

pub fn deck(meshes: &mut Meshes, local: &Local, surface: &Surface, deck: &Deck, open: &Shape, decks: &[Deck]) {
    let tile = local.shape();
    let outline = deck.outline.and(&tile);
    if outline.is_empty() { return; }
    let asphalt = deck.asphalt.and(&outline);
    let step = surface.step();
    let flat = |out: &mut Builder, shape: &Shape, raise: f64, up: bool| {
        out.edge();
        cells(shape, local.rim, step, &mut |piece| {
            out.fan(up, piece, |p| local.at(p, deck.height(p) + raise));
        });
    };
    let walk = outline.minus(&asphalt);
    flat(mesh(meshes, Material::Asphalt), &asphalt, 0., true);
    flat(mesh(meshes, Material::Paving), &walk, KERB, true);
    curtain(mesh(meshes, Material::Kerb), local, surface, &walk, |_, _| true, |p| [deck.height(p), deck.height(p) + KERB]);
    let total = length(&deck.line);
    // The ends stay open for traffic.
    let sides: Vec<[P; 2]> = deck.outline.0.iter().flat_map(|p| &p.rings).flat_map(|r| (0..r.len()).map(|i| [r[i], r[(i + 1) % r.len()]]))
        .filter(|[a, b]| {
            let middle = (*a + *b) / 2.;
            let (s, _) = geom::project(&deck.line, middle);
            let along = geom::at(&deck.line, s).map_or(P::X, |a| a.1);
            let end = s < 0.3 || s > total - 0.3;
            !end || (*b - *a).normalize_or_zero().dot(along).abs() > 0.7
        }).collect();
    let run = |emit: &mut dyn FnMut(P, P)| {
        for [a, b] in &sides {
            for part in tile.clip(&[*a, *b], true) {
                for w in part.windows(2) {
                    for s in stations(surface, w[0], w[1]).windows(2) { emit(s[0], s[1]); }
                }
            }
        }
    };
    if deck.structure == Structure::Tunnel {
        let inside = |p: P| {
            let road = deck.height(p);
            if open.contains(p) { [road, surface.at(p).max(road)] } else { [road, road + INSIDE] }
        };
        let lining = mesh(meshes, Material::TunnelLining);
        run(&mut |a, b| {
            lining.edge();
            // A wall belongs to the stretch its middle is in.
            let middle = inside((a + b) / 2. + (b - a).normalize_or_zero().perp() * 0.3);
            let covered = middle[1] - middle[0] == INSIDE;
            let height = |p: P| if covered { deck.height(p) + INSIDE } else { surface.at(p).max(deck.height(p)) };
            wall(lining, local, [b, a], [deck.height(b), deck.height(a)], [height(b), height(a)], 0);
        });
        let covered = outline.minus(open);
        flat(mesh(meshes, Material::TunnelLining), &covered, INSIDE, false);
        // The front above the mouth.
        let front = mesh(meshes, Material::Concrete);
        for part in &open.and(&tile).0 {
            for i in 0..part.rings[0].len() {
                let (a, b) = (part.rings[0][i], part.rings[0][(i + 1) % part.rings[0].len()]);
                let beyond = (a + b) / 2. - (b - a).normalize_or_zero().perp() * 0.3;
                if on_rim(local, a, b) || !covered.contains(beyond) { continue; }
                front.edge();
                for w in stations(surface, a, b).windows(2) {
                    let low = [w[1], w[0]].map(|p| deck.height(p) + INSIDE);
                    let high = [w[1], w[0]].map(|p| surface.at(p) + 0.6);
                    wall(front, local, [w[1], w[0]], low, [high[0].max(low[0]), high[1].max(low[1])], 0);
                }
            }
        }
        return;
    }
    flat(mesh(meshes, Material::Concrete), &outline, -SLAB, false);
    // One bridge has no edge where its decks meet.
    let bounds = deck.outline.bounds();
    let near: Vec<&Deck> = decks.iter().filter(|o| !std::ptr::eq(*o, deck) && o.structure == Structure::Bridge && geom::overlaps(o.outline.bounds(), bounds)).collect();
    let beside = |a: P, b: P| {
        let p = (a + b) / 2. - (b - a).normalize_or_zero().perp() * 0.15;
        near.iter().find(|o| (o.height(p) - deck.height(p)).abs() < 1.5 && o.outline.contains(p))
    };
    let edge = mesh(meshes, Material::Concrete);
    run(&mut |a, b| {
        edge.edge();
        if let Some(o) = beside(a, b) {
            let [low, high] = [[a, b].map(|p| o.height(p) - 0.02), [a, b].map(|p| deck.height(p))];
            if high[0] + high[1] > low[0] + low[1] { wall(edge, local, [a, b], [low[0].min(high[0]), low[1].min(high[1])], high, 0); }
            return;
        }
        let h = [a, b].map(|p| deck.height(p));
        wall(edge, local, [a, b], h.map(|h| h - SLAB), h.map(|h| h + KERB), 0);
    });
    let rail = mesh(meshes, Material::Metal);
    run(&mut |a, b| {
        if beside(a, b).is_some() { return; }
        let line = offset(&[a, b], 0.12);
        if let [a, b] = line[..] {
            let h = [a, b].map(|p| deck.height(p));
            // A gap below, so that it reads as a railing.
            block(rail, local, [a, b], (b - a).normalize().perp() * 0.04, h.map(|h| h + 0.85), h.map(|h| h + 1.05));
            block(rail, local, [a, b], (b - a).normalize().perp() * 0.02, h.map(|h| h + 0.45), h.map(|h| h + 0.52));
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_core::{Evidence, Ground, Id, Terrain};
    use map_format::TileId;

    fn house(roof: Roof) -> Building {
        Building {
            id: Id(1), polygon: Polygon::rectangle([P::new(10., 10.), P::new(30., 20.)]), height: 12., min_height: 0., levels: 3,
            roof, roof_height: 4., wall_rgb: 0xd0c0a0, roof_rgb: 0x904030, front: map_core::Front::Stucco, usage: "house".into(), height_evidence: Evidence::Mapped,
            levels_evidence: Evidence::Mapped, ground_use: String::new(), built: [0; 2],
        }
    }

    /// Volume by the divergence theorem: right only if closed and outward.
    fn volume(meshes: Meshes, scale: f64) -> f64 {
        meshes.into_values().map(Builder::finish).map(|t| t.indices.chunks(3).map(|f| {
            let [a, b, c] = [f[0], f[1], f[2]].map(|i| {
                let [x, y, h] = t.vertices[i as usize].at.map(f64::from);
                glam::DVec3::new(x * scale, -y * scale, h / 1000.)
            });
            a.dot(b.cross(c)) / 6.
        }).sum::<f64>()).sum()
    }

    #[test]
    fn a_long_pier_is_cut_at_the_edge_of_a_tile() {
        let frame = map_core::Frame::new(TileId { z: 14, x: 8580, y: 5737 });
        // From the unit's middle, a corner of four tiles, two tiles far.
        let pier = Platform { id: Id(1), material: Material::Concrete, rgb: 1, polygon: Polygon::rectangle([P::new(-3., -700.), P::new(5., 20.)]), top: 2., bottom: 1.5, piles: Some(0.) };
        let mut top = 0.;
        for tile in frame.tile.descendants(16) {
            let local = Local { tile, bounds: frame.bounds(tile), rim: frame.bounds(tile), base: 0., grain: [1.; 2] };
            let mut meshes = Meshes::new();
            platform(&mut meshes, &local, &pier);
            for t in meshes.into_values().map(Builder::finish) {
                // Only a pile's corner may stand over the edge.
                assert!(t.vertices.iter().all(|v| v.at[..2].iter().all(|c| (-60..=65536 + 60).contains(c))), "{tile}");
                top += t.indices.chunks(3).map(|f| {
                    let [a, b, c] = [f[0], f[1], f[2]].map(|i| t.vertices[i as usize].at.map(f64::from));
                    if [a, b, c].iter().any(|v| v[2] != 2000.) { return 0.; }
                    ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])).abs() / 2.
                }).sum::<f64>() * (frame.side / 4. / 65536.).powi(2);
            }
        }
        assert!((top - 8. * 720.).abs() < 1., "{top}");
    }

    #[test]
    fn roofs_close_their_buildings() {
        let frame = map_core::Frame::new(TileId { z: 14, x: 8580, y: 5737 });
        let ground = Ground::new(&frame, &Terrain::default());
        let surface = Surface { ground: &ground, stride: 1 };
        let tile = frame.tile.descendants(16).find(|t| frame.bounds(*t)[0].cmple(P::splat(5.)).all() && frame.bounds(*t)[1].cmpge(P::splat(40.)).all()).unwrap();
        let local = Local { tile, bounds: frame.bounds(tile), rim: frame.bounds(tile), base: 0., grain: [1.; 2] };
        let scale = (local.bounds[1].x - local.bounds[0].x) / 65536.;
        for (roof, expected) in [
            (Roof::Flat, 2400.), (Roof::Gabled, 1600. + 400.),
            // Of the attic the hips take away a third of the box at each end.
            (Roof::Hipped, 1600. + 400. - 2. * (5. * 10. * 4. / 6.)), (Roof::Pyramidal, 1600. + 800. / 3.),
        ] {
            let mut meshes = Meshes::new();
            building(&mut meshes, &local, &surface, &Around::new(&Inputs { features: vec![], ..map_core::fixture::town() }, &[], [&Shape::default(); 2]), &house(roof), 0);
            // The walls start 0.3 m below the ground, where the open bottom
            // leaves out a third of that slab.
            let v = volume(meshes, scale) + 200. * 0.3 / 3.;
            assert!((v - expected - 200. * 0.3).abs() < 3., "{roof:?}: {v} {expected}");
        }
    }
}
