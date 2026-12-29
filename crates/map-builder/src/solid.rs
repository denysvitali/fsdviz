//! Things that stand up: walls, buildings, bridges and tunnels.
use crate::drape::{cells, stations, Builder, Local, Surface};
use map_core::geom::{self, length};
use map_core::{Barrier, Building, Bore, Cut, Deck, Geometry, Inputs, P, Platform, Polygon, Roads, Roof, Shape, Structure, Wire};
use map_format::mesh::Vertex;
use map_format::proto::{Finish, GroundFloor, Material, Run};
use std::collections::{BTreeMap, HashMap};

mod abutments;
pub mod dividers;
mod gallery;
pub mod gantries;
mod garages;
pub mod landmarks;
mod lining;
mod screens;
pub use abutments::{Abutments, BridgeBed};
pub use gallery::{Gallery, Shelters};
pub use garages::Landing;
pub use screens::Barriers;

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

fn planes(b: &Building) -> Vec<Plane> {
    let (centre, along, half) = geom::oriented_box(&b.polygon.rings[0]);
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

/// Verified streetside shops retain the surveyed building and roof.
struct Shopfront {
    apron: Polygon,
    upper: map_core::Front,
    wall_rgb: u32,
}

impl Shopfront {
    fn faces(&self, a: P, b: P) -> bool {
        // The probe is half a metre outside the wall.
        a.distance(b) >= 2.5 && self.apron.contains(a.midpoint(b) - 0.5 * (b - a).normalize().perp())
    }
}

/// What stands around a wall and decides on its windows.
pub struct Around<'a> {
    inputs: &'a Inputs,
    buildings: &'a [Building],
    /// By cells of [`CELL`] metres.
    near: HashMap<[i32; 2], Vec<u32>>,
    shops: HashMap<[i32; 2], Vec<P>>,
    frontages: BTreeMap<map_core::Id, Shopfront>,
    /// Where people walk or drive.
    streets: [&'a Shape; 2],
}

const CELL: f64 = 24.;

fn cell(p: P) -> [i32; 2] {
    (p / CELL).floor().to_array().map(|v| v as i32)
}

impl<'a> Around<'a> {
    pub fn new(inputs: &'a Inputs, buildings: &'a [Building], streets: [&'a Shape; 2]) -> Self {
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
        Self { inputs, buildings, near, shops, frontages: BTreeMap::new(), streets }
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
        if let Some(shop) = self.frontages.get(&b.id) { return u32::from(shop.faces(a, c)); }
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

fn wall_heights(surface: &Surface, b: &Building, planes: &[Plane]) -> [f64; 3] {
    let foot = b.polygon.rings[0].iter().map(|&p| surface.at(p)).fold(f64::INFINITY, f64::min);
    let rise = if planes.len() > 1 { b.roof_height } else { 0. };
    let eaves = foot + (b.height - rise).max(b.min_height + 0.2);
    let floor = if b.min_height > 0. { foot + b.min_height } else { foot - 0.3 };
    [floor, foot, eaves]
}

/// `part` is [`Local::part`] of its middle. Where there is one it is only seen
/// from afar: walls between neighbours aren't.
pub fn building(meshes: &mut Meshes, local: &Local, surface: &Surface, around: &Around, b: &Building, part: u32) {
    if b.polygon.rings.first().is_none_or(|r| r.len() < 3) { return; }
    let planes = planes(b);
    let [floor, foot, eaves] = wall_heights(surface, b, &planes);
    let top = |p: P| eaves + above_eaves(&planes, p);

    // Canopies and sheds have no windows.
    let parking = garages::parking(b);
    let material = if parking || b.levels == 0 || b.height - b.min_height < 2.4 { Material::Wall } else { Material::Facade };
    let walls = mesh(meshes, material);
    let facade = material == Material::Facade;
    walls.part(part);
    // Centimetres.
    let grain = if part > 0 { 10. } else { 1. };
    let shop = around.frontages.get(&b.id);
    // A colour change starts a new run, so the vertices must use the
    // same colour as the storeys and window hints they belong to.
    let wall_rgb = shop.map_or(b.wall_rgb, |s| s.wall_rgb);
    // Decks fill the wall to the eaves. Keep any mapped gables above.
    let decks = parking && part == 0;
    if decks {
        garages::walls(walls, local, surface, around, b, [floor, foot + b.min_height, eaves]);
    } else {
        let front = shop.map_or(b.front, |s| s.upper);
        let use_at_street = if shop.is_some() && b.ground_use.is_empty() { GroundFloor::Shop } else { ground(&b.ground_use) };
        let looks = Run { rgb: wall_rgb, ..Default::default() };
        walls.begin(if facade { Run {
            front: front as i32, levels: b.levels, built: b.built[1], ground: use_at_street as i32, ..looks
        } } else { looks });
    }
    let rings = if decks && planes.len() == 1 { &[][..] } else { b.polygon.rings.as_slice() };
    for ring in rings {
        let floor = if decks { eaves } else { floor };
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
            let mut base = foot;
            if facade {
                let bits = around.wall(b, a, c, eaves - foot);
                walls.wall(bits);
                if bits & 1 != 0 {
                    // On a hill the lowest corner can be a storey below the
                    // street. Keep the sill level and meet the low end of
                    // this shop. Only move its windows, never the shell.
                    let street = surface.at(a).min(surface.at(a.midpoint(c))).min(surface.at(c));
                    // Leave a storey under the eaves. The packed façade UV
                    // can reach ten metres below the sill.
                    base = street.min(eaves - 3.1).min(floor + 10.).max(foot);
                }
            } else {
                walls.edge();
            }
            for w in at.windows(2) {
                let corner = |t: f64, height: f64| Vertex {
                    at: local.at(a.lerp(c, t), height),
                    uv: [along + n * t, height - base].map(|v| (v * 100. / grain).round() as i32 * grain as i32),
                };
                let (p, q) = (a.lerp(c, w[0]), a.lerp(c, w[1]));
                let quad = [corner(w[0], floor), corner(w[1], floor), corner(w[1], top(q)), corner(w[0], top(p))];
                walls.textured([quad[0], quad[1], quad[2]], wall_rgb);
                walls.textured([quad[0], quad[2], quad[3]], wall_rgb);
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

/// Where the support changes, keep the two heights on separate pieces.
fn split_on<T: Copy>(parts: Vec<(Vec<P>, T)>, area: &Shape, support: T) -> Vec<(Vec<P>, T)> {
    let mut out = vec![];
    for (line, on) in parts {
        out.extend(area.clip(&line, true).into_iter().map(|l| (l, support)));
        out.extend(area.clip(&line, false).into_iter().map(|l| (l, on)));
    }
    out
}

/// A wall or fence with some thickness, cut at the tile's edge.
/// One above a tunnel stands on its roof where that shows.
pub fn barrier(meshes: &mut Meshes, local: &Local, surface: &Surface, b: &Barrier, roofs: &[(&Deck, &Shape)], shrubs: &mut Vec<map_format::mesh::Copy>) {
    let hedge = b.material == Material::Woodland;
    let half = b.thickness.max(0.04) / 2.;
    // A hedge has a denser, shaded core. Foliage cards break up the
    // silhouette and let some sunlight through at the tips. A terrain
    // texture would stretch its top row over the whole upright face.
    let out = mesh(meshes, if hedge { Material::Wall } else { b.material });
    let mut parts: Vec<(Vec<P>, Option<&Deck>)> = local.shape().clip(&b.line, true).into_iter().map(|l| (l, None)).collect();
    let bounds = geom::bounds(&b.line);
    for (deck, hood) in roofs.iter().filter(|r| geom::overlaps(r.1.bounds(), bounds)) {
        parts = split_on(parts, hood, Some(*deck));
    }
    for (part, on) in parts {
        let foot = |p: P| { let h = surface.at(p); on.map_or(h, |d| h.max(d.ceiling(p, h) + Bore::COVER)) };
        if hedge {
            let length = length(&part);
            let spacing = (b.thickness * 0.64).clamp(0.5, 1.15);
            let count = (length / spacing).ceil() as u32;
            for i in 0..count {
                let Some((p, _)) = geom::at(&part, length * (f64::from(i) + 0.5) / f64::from(count)) else { continue };
                if !local.owns(p) { continue; }
                let at = local.at(p, foot(p));
                let seed = (at[0] * 37 + at[1] * 103).rem_euclid(6283);
                shrubs.push(map_format::mesh::Copy {
                    at, yaw: seed, height: (b.height * f64::from(920 + seed % 161)) as i32,
                    width: (b.thickness.max(0.48) * 1120.) as i32, crown: 0,
                });
            }
        }
        for w in part.windows(2) {
            let side = (w[1] - w[0]).normalize_or_zero().perp() * half;
            if side == P::ZERO { continue; }
            for s in stations(surface, w[0], w[1]).windows(2) {
                let low = [s[0], s[1]].map(|p| foot(p) - 0.1);
                let high = if b.tops.is_empty() { low.map(|h| h + 0.1 + b.height) } else { [0, 1].map(|k| geom::value(&b.line, &b.tops, s[k]).max(low[k])) };
                if hedge {
                    // Hide the solid spine inside the widest part of the
                    // shrubs. Above it the crowns narrow and gaps show sky.
                    let core = [0, 1].map(|k| low[k] + 0.49 * (high[k] - low[k]));
                    block(out, local, [s[0], s[1]], side * 0.29, low, core, 0x25361a);
                } else {
                    block(out, local, [s[0], s[1]], side, low, high, 0);
                }
            }
        }
    }
}

/// Thin prisms, straight between a wire's points. Cut at the tile's edge.
pub fn wire(meshes: &mut Meshes, local: &Local, w: &Wire, foot: impl Fn(P) -> f64) {
    let out = mesh(meshes, Material::Metal);
    let (r, colour) = match w.kind {
        map_core::WireKind::Contact => (0.013, 0x33383b),
        map_core::WireKind::Cable => (0.009, 0x33383b),
        map_core::WireKind::Arm => (0.057, 0x7b8489),
    };
    let tops: Vec<f64> = w.line.iter().zip(&w.heights).map(|(p, h)| foot(*p) + h).collect();
    for part in local.shape().clip(&w.line, true) {
        for e in part.windows(2) {
            let side = (e[1] - e[0]).normalize_or_zero().perp() * r;
            out.edge();
            let ring = |p: P| { let h = geom::value(&w.line, &tops, p); [local.at(p, h + r), local.at(p + side, h - r), local.at(p - side, h - r)] };
            let (a, b) = (ring(e[0]), ring(e[1]));
            for k in 0..3 {
                let next = (k + 1) % 3;
                out.face([a[k], a[next], b[next]], colour);
                out.face([a[k], b[next], b[k]], colour);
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
        // A long, thin triangle along a curved span can flip when snapped
        // to tile coordinates. Apply the same winding check as road decks.
        for f in faces {
            out.tinted_fan(true, &f.map(|i| points[i as usize]), |q| local.at(q, p.top), p.rgb);
        }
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
fn block(out: &mut Builder, local: &Local, [a, b]: [P; 2], side: P, low: [f64; 2], high: [f64; 2], rgb: u32) {
    out.edge();
    wall(out, local, [a - side, b - side], low, high, rgb);
    out.edge();
    wall(out, local, [b + side, a + side], [low[1], low[0]], [high[1], high[0]], rgb);
    out.edge();
    let [p, q, r, s] = [local.at(a - side, high[0]), local.at(b - side, high[1]), local.at(b + side, high[1]), local.at(a + side, high[0])];
    out.face([p, q, r], rgb);
    out.face([p, r, s], rgb);
}

pub(crate) const SLAB: f64 = 0.9;
const KERB: f64 = 0.12;

/// Where the roof of a shallow tunnel shows above the ground. Ground surfaces
/// leave this out, or they would cross the road. On a slope it may show on one
/// side only.
pub fn hood(deck: &Deck, surface: &Surface) -> Shape {
    if deck.structure != Structure::Tunnel { return Shape::default(); }
    /// Metres between two places that are looked at, across the tunnel.
    const ASIDE: f64 = 1.5;
    let total = length(&deck.line);
    let steps = (total / 2.).ceil().max(1.) as usize;
    // From the outline's farthest corner, which of a bend is no wider.
    let reach = deck.outline.0.iter().flat_map(|p| &p.rings[0]).map(|p| geom::project(&deck.line, *p).1).fold(0., f64::max);
    let sides = (reach / ASIDE).ceil() as i32;
    let rows: Vec<Vec<(P, bool)>> = (0..=steps).filter_map(|i| {
        let (p, along) = geom::at(&deck.line, total * i as f64 / steps as f64)?;
        // A road on its own graded sheet can cover a tunnel even where
        // the terrain underneath sits below the roof.
        Some((-sides..=sides).map(|k| {
            let q = p + along.perp() * (f64::from(k) * ASIDE);
            (q, !deck.buried(q, surface.ground.floor(q)))
        }).collect())
    }).collect();
    let mut open = vec![];
    for w in rows.windows(2) {
        // As long as they are open side by side, one piece.
        let shows = |k: usize| [w[0][k], w[0][k + 1], w[1][k], w[1][k + 1]].iter().any(|c| c.1);
        let mut k = 0;
        while k + 1 < w[0].len() {
            if !shows(k) { k += 1; continue; }
            let from = k;
            while k + 1 < w[0].len() && shows(k) { k += 1; }
            open.push(Polygon::new(vec![vec![w[0][from].0, w[0][k].0, w[1][k].0, w[1][from].0]]));
        }
    }
    Shape::union(open).and(&deck.outline)
}

/// The bank and its retaining face must both finish below a bridge,
/// including the raised kerb of a lower street.
pub fn bank_limit(deck: &Deck, p: P) -> f64 {
    deck.height(p) - map_core::RAISED - 0.03
}

fn split(cuts: &mut Vec<P>, start: P, p: P) {
    if cuts.iter().any(|q| q.distance(p) < 0.001) { return; }
    let i = cuts.partition_point(|q| q.distance_squared(start) < p.distance_squared(start));
    cuts.insert(i, p);
}

/// What a wall keeps back: beyond it, the ground or another cut. `raised` says
/// how high the paving at a place is above either.
pub fn retain(meshes: &mut Meshes, local: &Local, surface: &Surface, roads: &Roads, beds: &[BridgeBed], landings: &[Landing], raised: impl Fn(P) -> f64) {
    let ground = surface.ground;
    let area = [local.rim[0] - 1., local.rim[1] + 1.];
    let decks: Vec<&Deck> = roads.decks.iter().filter(|d| geom::overlaps(d.outline.bounds(), area)).collect();
    let cuts: Vec<&Cut> = ground.cuts.iter().filter(|c| geom::overlaps(c.bounds, area)).collect();
    let tunnels: Vec<(&Deck, Vec<[P; 2]>)> = decks.iter().filter(|d| d.structure == Structure::Tunnel).map(|d| (*d, ends_of(d).collect())).collect();
    let bridges: Vec<_> = decks.iter().filter(|d| d.structure == Structure::Bridge)
        .flat_map(|d| ends_of(d).map(move |end| (*d, end))).collect();
    let covered: Vec<_> = roads.decks.iter().zip(beds).filter(|(_, bed)| !bed.clearance.is_empty())
        .map(|(d, bed)| (d, bed, bed.clearance.bounds())).filter(|(_, _, b)| geom::overlaps(*b, area)).collect();
    for cut in &cuts {
        let landings: Vec<_> = landings.iter().filter(|l| l.cut == cut.id).collect();
        for ring in cut.shape.and(&local.shape()).0.iter().flat_map(|p| &p.rings) {
            for i in 0..ring.len() {
                let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
                if on_rim(local, a, b) { continue; }
                let out = -(b - a).normalize_or_zero().perp();
                mesh(meshes, Material::Concrete).edge();
                let mut panels = stations(surface, a, b);
                for landing in &landings {
                    landing.split(&mut panels, [a, b], out);
                }
                for (_, bed, bounds) in &covered {
                    if geom::overlaps(*bounds, geom::bounds(&[a, b])) {
                        bed.split_wall(&mut panels, [a, b], out);
                    }
                }
                for w in panels.windows(2) {
                    let beyond = (w[0] + w[1]) / 2. + out * 0.1;
                    let floor = w.iter().map(|&p| cut.at(ground, p)).collect::<Vec<_>>();
                    let other = cuts.iter().find(|c| !std::ptr::eq(**c, *cut) && c.rows.contains(beyond));
                    let bank = |p: P| other.map_or_else(|| surface.at(p), |c| c.at(ground, p));
                    // The wall between two cuts is the lower one's.
                    if other.is_some_and(|_| floor[0] + floor[1] > bank(w[0]) + bank(w[1])) { continue; }
                    // Over the mouth of a tunnel only.
                    // A bend there leaves the two outlines a little apart.
                    let middle = (w[0] + w[1]) / 2.;
                    let mouth = |d: &Deck, ends: &[[P; 2]]| ends.iter().any(|e| geom::project(e, middle).1 < 1.3) && (cut.at(ground, middle).min(bank(middle)) - d.height(middle)).abs() < 1.5;
                    let below = tunnels.iter().find(|(d, ends)| mouth(d, ends) || d.outline.contains(beyond)).map(|t| t.0);
                    let under = |p: P| below.map(|d| d.ceiling(p, surface.at(beyond)));
                    let low = [0, 1].map(|k| under(w[k]).map_or(floor[k], |h| h.max(floor[k])));
                    let high = [0, 1].map(|k| bank(w[k]));
                    let [mine, theirs] = [-0.1, 0.1].map(|d| raised((w[0] + w[1]) / 2. + out * d));
                    let step = (high[0] + high[1] - floor[0] - floor[1]) / 2.;
                    if step.abs() + mine + theirs < 0.02 { continue; }
                    // A pavement can follow the edge of a cut back to level
                    // ground. Its riser belongs to this seam, not either
                    // surface's own curtain. Rounding the bare heights must
                    // not switch it to the unraised side of the street.
                    if below.is_none() && mine != theirs && step.abs() < map_core::RAISED {
                        let kerb = mesh(meshes, Material::Kerb);
                        kerb.edge();
                        let base = [0, 1].map(|k| floor[k].min(high[k]) - 0.02);
                        let top = [0, 1].map(|k| (floor[k] + mine).max(high[k] + theirs));
                        if mine > theirs {
                            wall(kerb, local, [w[0], w[1]], base, top, 0);
                        } else {
                            wall(kerb, local, [w[1], w[0]], [base[1], base[0]], [top[1], top[0]], 0);
                        }
                        continue;
                    }
                    // Whoever walks or drives above a wall is kept from falling.
                    // It rises with the drop.
                    // The approach can itself be a raised cut. Keep its
                    // abutment, but leave the way onto the bridge open.
                    let level = |d: &Deck| (cut.at(ground, middle).max(bank(middle)) - d.height(middle)).abs() < 1.;
                    // At a bridge the cut can be either the lower street
                    // or the approach itself, with a bank higher still.
                    // Keep the retaining face, but no coping in the slab.
                    let overhead = covered.iter().filter(|(d, bed, bounds)| {
                        geom::overlaps(*bounds, [middle; 2]) && bed.clearance.contains(middle) && (0..2).any(|k| {
                            let road = d.height(w[k]);
                            floor[k] < road + 1. && floor[k].max(high[k]) + PARAPET > road - SLAB
                        })
                    }).map(|c| c.0).min_by(|a, b| a.height(middle).total_cmp(&b.height(middle)));
                    let landing = overhead.is_some() || bridges.iter().any(|(d, end)| geom::project(end, middle).1 < 1.3 && level(d))
                        || step < 0. && other.is_none() && landings.iter().any(|l| l.joins(middle, out, cut.at(ground, middle)));
                    // A wing wall can follow a high bank below the deck.
                    // The entire panel must have room behind the cut.
                    let wing = if step > 0. && below.is_none() && other.is_none() && theirs == 0. {
                        covered.iter().find(|(d, bed, bounds)| geom::overlaps(*bounds, [middle; 2])
                            && bed.on_verge(middle, out) && overhead.is_none_or(|o| std::ptr::eq(o, *d))
                            && (2.5..=10.).contains(&(d.height(middle) - SLAB - cut.at(ground, middle))))
                    } else { None };
                    let lip = [0, 1].map(|k| {
                        let drop = high[k] - floor[k];
                        let usual = (drop.abs() / DROP - 0.5).clamp(0., 1.) * PARAPET;
                        let lip = if landing { 0. } else { usual };
                        let Some((d, bed, _)) = wing else { return lip };
                        let Some(crest) = bed.crest(surface, w[k], out) else { return lip };
                        let h = high[k].max(low[k]);
                        let rise = (crest - h) * ((drop - 0.05) / 0.25).clamp(0., 1.);
                        lip.max(usual.max(rise).min(d.height(w[k]) - SLAB - 0.05 - h))
                    });
                    let some = lip[0] + lip[1] > 0.02;
                    let concrete = mesh(meshes, Material::Concrete);
                    if step > 0. {
                        let high = [0, 1].map(|k| {
                            let h = overhead.map_or(high[k], |d| high[k].min(bank_limit(d, w[k])));
                            h + theirs
                        });
                        wall(concrete, local, [w[1], w[0]], [low[1], low[0]], [high[1].max(low[1]) + lip[1], high[0].max(low[0]) + lip[0]], 0);
                        if some { coping(concrete, local, [w[1], w[0]], out * THICK, [high[1].max(low[1]), high[0].max(low[0])], [lip[1], lip[0]]); }
                    } else {
                        let floor = [floor[0] + mine, floor[1] + mine];
                        // A street over the mouth of a tunnel has its road down there.
                        let foot = [0, 1].map(|k| under(w[k]).map_or(high[k] - 0.1, |h| h.max(high[k] - 0.1)).min(floor[k]));
                        wall(concrete, local, [w[0], w[1]], foot, [floor[0] + lip[0], floor[1] + lip[1]], 0);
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

/// Banks around water, seen from it, and the steps between a river's levels.
pub fn shore(meshes: &mut Meshes, local: &Local, surface: &Surface, wet: &[(Shape, f64, bool)], water: &[(Shape, f64)], bank: &dyn Fn(P) -> f64) {
    let water: Vec<_> = water.iter().filter(|w| geom::overlaps(w.0.bounds(), local.rim)).collect();
    for (shape, level, pool) in wet {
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
                let out = mesh(meshes, if *pool { Material::Concrete } else { Material::Wall });
                out.edge();
                for w in stations(surface, a, b).windows(2) {
                    let edge = [w[1], w[0]];
                    let high = edge.map(|p| bank(p).max(level - 0.3));
                    if high.iter().all(|&h| h <= level - 0.3) { continue; }
                    if *pool {
                        wall(out, local, edge, [level - 0.3; 2], high, 0);
                    } else {
                        quay(out, local, edge, *level, high);
                    }
                }
            }
        }
    }
}

/// Keep the foot under the surface so rounding never opens a slit. Give
/// the renderer the height above water at both ends for a continuous wet
/// line along the wall even where the land on top of it rises and falls.
fn quay(out: &mut Builder, local: &Local, edge: [P; 2], level: f64, high: [f64; 2]) {
    let cm = |h: f64| ((h - level) * 100.).round() as i32;
    let vertex = |i: usize, h| Vertex { at: local.at(edge[i], h), uv: [cm(h), cm(high[i]).max(1)] };
    let [a, b] = [0, 1].map(|i| vertex(i, level - 0.3));
    let [c, d] = [1, 0].map(|i| vertex(i, high[i]));
    out.finished([a, b, c], 0x938e81, Finish::Quay);
    out.finished([a, c, d], 0x938e81, Finish::Quay);
}

/// Edges of a deck's outline, and whether one closes an end of it.
fn rim(deck: &Deck) -> impl Iterator<Item = ([P; 2], bool)> + '_ {
    let total = length(&deck.line);
    // Sharing pavement between decks can leave long slivers under
    // a millimetre wide. Extruding one makes a second bridge fascia
    // or a full-height wall across a joining tunnel. Check whole rings
    // before clipping, so a real edge can still cross a tile seam.
    let rings = deck.outline.0.iter().flat_map(|p| &p.rings).filter(move |r| {
        if r.len() < 3 { return false; }
        let perimeter = length(r) + r[0].distance(r[r.len() - 1]);
        geom::ring_area(r).abs() > 0.001 * perimeter
    });
    rings.flat_map(|r| (0..r.len()).map(|i| [r[i], r[(i + 1) % r.len()]])).map(move |[a, b]| {
        let (s, _) = geom::project(&deck.line, (a + b) / 2.);
        let along = geom::at(&deck.line, s).map_or(P::X, |a| a.1);
        // Adjoining spans can end at staggered stations. Where they
        // share a median, its transverse return is still an open end.
        let cap = if deck.structure == Structure::Bridge { 2_f64.min(total / 4.) } else { 0.3 };
        ([a, b], (s < cap || s > total - cap) && (b - a).normalize_or_zero().dot(along).abs() <= 0.7)
    })
}

/// Whether one of two decks begins or ends on the other.
fn meet(a: &Deck, b: &Deck) -> bool {
    let on = |a: &Deck, b: &Deck| [a.line[0], a.line[a.line.len() - 1]].iter().any(|p| geom::project(&b.line, *p).1 < 1.);
    on(a, b) || on(b, a)
}

fn ends_of(deck: &Deck) -> impl Iterator<Item = [P; 2]> + '_ {
    rim(deck).filter(|e| e.1).map(|e| e.0)
}

/// A separately mapped motorway exit can run through the same tunnel
/// without sharing a node. Require sustained overlap of the carriageways
/// themselves. Adjacent sidewalks and a crossing in plan aren't enough.
fn shared_passage(a: &Deck, b: &Deck, roads: &Roads) -> bool {
    if a.layer != b.layer { return false; }
    if roads.shared_bores.iter().any(|[i, j]| {
        a.roads.contains(i) && b.roads.contains(j) || a.roads.contains(j) && b.roads.contains(i)
    }) { return true; }
    let follows = |main: &map_core::Road, link: &map_core::Road| {
        if !main.oneway || !link.oneway || main.lanes < 2 || link.lanes != 1
            || !matches!((main.class.as_str(), link.class.as_str()), ("motorway", "motorway_link") | ("trunk", "trunk_link")) { return false; }
        let half = (main.width + link.width) * 0.5;
        let mut run = 0;
        let n = (length(&link.line) / 6.) as usize;
        for k in 0..=n {
            let Some((p, dir)) = geom::at(&link.line, k as f64 * 6.) else { break };
            let (s, distance) = geom::project(&main.line, p);
            if distance < half - 0.15 && (a.height(p) - b.height(p)).abs() < 0.45
                && geom::at(&main.line, s).is_some_and(|(_, along)| along.dot(dir) > 0.985) {
                run += 1;
                if run == 4 { return true; }
            } else { run = 0; }
        }
        false
    };
    a.roads.iter().filter_map(|&i| roads.roads.get(i)).any(|r| {
        b.roads.iter().filter_map(|&i| roads.roads.get(i)).any(|s| follows(r, s) || follows(s, r))
    })
}

// Where another joins it there is no wall between them. Two bores side by
// side have one.
fn joining<'a>(deck: &Deck, roads: &'a Roads) -> Vec<&'a Deck> {
    let decks = &roads.decks;
    let [lo, hi] = deck.outline.bounds();
    decks.iter().filter(|o| !std::ptr::eq(*o, deck) && o.structure == Structure::Tunnel
        && geom::overlaps(o.outline.bounds(), [lo - 0.16, hi + 0.16]) && (meet(deck, o) || shared_passage(deck, o, roads))).collect()
}

fn joined(deck: &Deck, near: &[&Deck], a: P, b: P) -> bool {
    let p = (a + b) / 2. - (b - a).normalize_or_zero().perp() * 0.15;
    near.iter().any(|o| (o.height(p) - deck.height(p)).abs() < 1.5 && o.outline.contains(p))
}

/// Walls and ceiling of a tunnel, all the way, and from outside whatever of it
/// the ground doesn't cover (`hood`).
#[expect(clippy::too_many_arguments)]
fn bore(meshes: &mut Meshes, local: &Local, surface: &Surface, deck: &Deck, hood: &Shape, roads: &Roads, [outline, asphalt, walk]: [&Shape; 3], gallery: &Gallery) {
    let decks = &roads.decks;
    let tile = local.shape();
    let ceiling = |p: P| deck.ceiling(p, surface.at(p));
    let top = |p: P| ceiling(p) + Bore::COVER;
    let near = joining(deck, roads);
    let joins: Vec<_> = near.iter().map(|&d| lining::Join::new(d)).collect();
    let joined = |a: P, b: P| {
        let p = (a + b) / 2. - (b - a).normalize_or_zero().perp() * 0.15;
        joins.iter().find(|o| o.touches(p, deck.height(p)))
    };
    let run = |edges: &[[P; 2]], mouth: bool, emit: &mut dyn FnMut(P, P)| {
        for edge in edges {
            for part in tile.clip(edge, true) {
                for w in part.windows(2) {
                    let (a, b) = (w[0], w[1]);
                    let mut points = if mouth { gallery.cuts(deck, surface, decks, a, b) } else { stations(surface, a, b) };
                    if !joins.is_empty() {
                        for join in &joins { join.split(a, b, &mut points); }
                        points.sort_by(|p, q| (*p - a).dot(b - a).total_cmp(&(*q - a).dot(b - a)));
                        points.dedup_by(|p, q| p.distance_squared(*q) < 1e-8);
                    }
                    for s in points.windows(2) { emit(s[0], s[1]); }
                }
            }
        }
    };
    let mut profile = lining::Profile::new(deck, &near, local, surface);
    let lining = mesh(meshes, Material::TunnelLining);
    let mut side = |a, b| {
        if let Some(join) = joined(a, b) { return join.close(lining, local, surface, deck, [a, b]); }
        if let Some(profile) = &mut profile { return profile.side(surface, a, b); }
        lining.edge();
        // One two-sided wall down to the ground. Extend to the slab
        // top so differently tessellated ceiling edges leave no gap.
        let foot = |p| deck.height(p).min(surface.at(p) - 0.1);
        wall(lining, local, [b, a], [foot(b), foot(a)], [top(b), top(a)], 0);
    };
    if !gallery.walls(local, &mut side) {
        let sides: Vec<_> = rim(deck).filter(|e| !e.1).map(|e| e.0).collect();
        run(&sides, false, &mut side);
    }
    lining.edge();
    if let Some(profile) = profile {
        profile.draw(lining, local, surface, asphalt, walk);
    } else {
        cells(outline, local.rim, surface.step(), &mut |piece| lining.fan(false, piece, |p| local.at(p, ceiling(p))));
    }
    // The face above each mouth, from the ceiling up. Not where it goes on.
    let ends: Vec<[P; 2]> = ends_of(deck).collect();
    if !joins.is_empty() {
        run(&ends, false, &mut |a, b| {
            if let Some(join) = joined(a, b) { join.close(lining, local, surface, deck, [a, b]); }
        });
    }
    let out = mesh(meshes, Material::Concrete);
    gallery.draw(out, local, deck);
    // Set the face just inside the cut wall before clipping. A face exactly
    // on a tile boundary would otherwise be discarded by both tiles.
    let faces: Vec<_> = ends.iter().map(|&[a, b]| {
        let inward = (b - a).normalize_or_zero().perp() * 0.03;
        [a + inward, b + inward]
    }).collect();
    let bank = |ends: [P; 2], low: [f64; 2]| {
        let high = gallery.bank_height(deck, decks, surface, ends);
        [0, 1].map(|k| low[k].max(high[k]))
    };
    run(&faces, true, &mut |a, b| {
        if joined(a, b).is_some() { return; }
        out.edge();
        wall(out, local, [a, b], [ceiling(a), ceiling(b)], bank([a, b], [top(a), top(b)]), 0);
    });
    let hood = hood.and(&tile);
    if hood.is_empty() { return; }
    out.edge();
    cells(&hood, local.rim, surface.step(), &mut |piece| out.fan(true, piece, |p| local.at(p, top(p))));
    gallery.seal(out, local, surface, deck, &hood);
    for ring in hood.0.iter().flat_map(|p| &p.rings) {
        for i in 0..ring.len() {
            let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
            // The mouths have their faces.
            let mouth = |p: P| ends.iter().any(|e| geom::project(e, p).1 < 0.05);
            if on_rim(local, a, b) || mouth((a + b) / 2.) { continue; }
            for w in gallery.cuts(deck, surface, decks, a, b).windows(2) {
                // Leave the same opening in the outer shell as in the lining.
                if joined(w[0], w[1]).is_some() { continue; }
                out.edge();
                // Never overlap the lining with coplanar concrete, or
                // its triangles flicker through the inside of the bore.
                let ends = [w[0], w[1]];
                let low = ends.map(top);
                let high = bank(ends, low);
                if high != low && !gallery.framed(ends) { wall(out, local, ends, low, high, 0); }
            }
        }
    }
}

/// Keep the actual planes of the carriageway for markings. Re-evaluating
/// a curved profile on an arrow's own vertices gives a different surface.
#[derive(Default)]
pub struct Pavement(Vec<([P; 3], [f64; 3])>);

impl Pavement {
    pub fn paint(&self, out: &mut Builder, local: &Local, shape: &Shape, lift: f64, rgb: u32) {
        let area = shape.bounds();
        for &(triangle, heights) in &self.0 {
            if !geom::overlaps(area, geom::bounds(&triangle)) { continue; }
            let [a, b, c] = triangle;
            let (u, v) = (b - a, c - a);
            let det = u.perp_dot(v);
            if det.abs() < 1e-9 { continue; }
            let at = |p: P| {
                let s = (p - a).perp_dot(v) / det;
                let t = u.perp_dot(p - a) / det;
                let [ha, hb, hc] = heights;
                local.at(p, ha + s * (hb - ha) + t * (hc - ha) + lift)
            };
            for part in shape.and(&Polygon::new(vec![triangle.to_vec()]).into()).0 {
                let (points, faces) = part.triangulate();
                for f in faces { out.tinted_fan(true, &f.map(|i| points[i as usize]), at, rgb); }
            }
        }
    }
}

/// A pair of separate, opposing motorway decks can share a raised
/// median. A ramp merging into its neighbour must remain open. Use the
/// mapped traffic direction, as a deck can be built in either order.
fn shared_median(roads: &Roads, deck: &Deck, other: &Deck, middle: P, along: P) -> bool {
    let travel = |d: &Deck| {
        let mut closest = f64::INFINITY;
        let mut direction = None;
        for &i in &d.roads {
            let road = roads.roads.get(i)?;
            if road.class != "motorway" || !road.oneway || road.lanes < 2 { return None; }
            let (s, distance) = geom::project(&road.line, middle);
            if distance < closest {
                closest = distance;
                direction = Some((road.id, geom::at(&road.line, s)?.1));
            }
        }
        direction
    };
    let (Some((id, a)), Some((neighbour, b))) = (travel(deck), travel(other)) else { return false };
    id < neighbour && along.dot(a).abs() > 0.93 && a.dot(b) < -0.93
}

pub fn deck(meshes: &mut Meshes, local: &Local, surface: &Surface, deck: &Deck, (open, gallery): (&Shape, &Gallery), roads: &Roads, (approach, rails): (&Shape, &[[P; 2]])) -> Pavement {
    let mut pavement = Pavement::default();
    let decks = &roads.decks;
    let tile = local.shape();
    let outline = deck.outline.and(&tile);
    if outline.is_empty() { return pavement; }
    let mut asphalt = deck.asphalt.and(&outline);
    if deck.structure == Structure::Bridge && !approach.is_empty() {
        // The end of a ramp may project a little beyond the wider deck
        // carrying it. Extend the road across that remnant of the apron
        // before subtracting the walk, or both its top and its two kerbs
        // will stand up in a lane. Preserve the walk over a lower road.
        let mut joint = outline.and(approach).minus(&asphalt);
        joint.0.retain(|p| p.rings[0].iter().all(|&q| (surface.ground.floor(q) - deck.height(q)).abs() < 1.5));
        if !joint.is_empty() { asphalt = asphalt.or(&joint); }
    }
    let step = surface.step();
    // Meet the bank at the very same vertices as its terrain grid. Only
    // match ends with a paved continuation on this level.
    let ends: Vec<_> = if deck.structure == Structure::Bridge {
        [0., length(&deck.line)].into_iter().filter_map(|s| {
            let (p, along) = geom::at(&deck.line, s)?;
            let inward = if s == 0. { along } else { -along };
            (approach.contains(p - inward * 0.25) && (surface.at(p) - deck.height(p)).abs() < 0.75).then_some((p, inward))
        }).collect()
    } else { vec![] };
    let height = |p: P| {
        let h = deck.height(p);
        if ends.iter().any(|&(end, inward)| (p - end).dot(inward).abs() < 0.01)
            && (surface.at(p) - h).abs() < 0.75 { surface.at(p) } else { h }
    };
    let flat = |out: &mut Builder, shape: &Shape, raise: f64, up: bool| {
        out.edge();
        cells(shape, local.rim, step, &mut |piece| {
            out.fan(up, piece, |p| local.at(p, height(p) + raise));
        });
    };
    let walk = outline.minus(&asphalt);
    let road = mesh(meshes, Material::Asphalt);
    road.edge();
    cells(&asphalt, local.rim, step, &mut |piece| {
        let points = [piece[0], piece[1], piece[2]];
        let levels = points.map(height);
        road.fan(true, piece, |p| local.at(p, height(p)));
        if deck.structure == Structure::Bridge { pavement.0.push((points, levels)); }
    });
    flat(mesh(meshes, Material::Paving), &walk, KERB, true);
    // Tiny differences between the two end caps can leave a sliver
    // across the lanes. Only a real strip of sidewalk has a kerb.
    let sidewalk = |a: P, b: P| walk.contains((a + b) / 2. + (b - a).normalize_or_zero().perp() * 0.03);
    curtain(mesh(meshes, Material::Kerb), local, surface, &walk, sidewalk, |p| [height(p), height(p) + KERB]);
    if deck.structure == Structure::Tunnel {
        bore(meshes, local, surface, deck, open, roads, [&outline, &asphalt, &walk], gallery);
        if !roads.shared_bores.is_empty() { dividers::inside(mesh(meshes, Material::Concrete), local, deck, roads); }
        return pavement;
    }
    // The carriageway stays open at the ends.
    let sides: Vec<[P; 2]> = rim(deck).filter(|e| !e.1).map(|e| e.0).collect();
    let run = |emit: &mut dyn FnMut(P, P)| {
        for [a, b] in &sides {
            for part in tile.clip(&[*a, *b], true) {
                for w in part.windows(2) {
                    for s in stations(surface, w[0], w[1]).windows(2) { emit(s[0], s[1]); }
                }
            }
        }
    };
    flat(mesh(meshes, Material::Concrete), &outline, -SLAB, false);
    // One bridge has no edge where its decks meet.
    let bounds = deck.outline.bounds();
    let near: Vec<&Deck> = decks.iter().filter(|o| !std::ptr::eq(*o, deck) && o.structure == Structure::Bridge && geom::overlaps(o.outline.bounds(), bounds)).collect();
    let beside = |a: P, b: P| {
        let p = (a + b) / 2. - (b - a).normalize_or_zero().perp() * 0.15;
        near.iter().find(|o| (o.height(p) - deck.height(p)).abs() < 1.5 && o.outline.contains(p))
    };
    let edge = mesh(meshes, Material::Concrete);
    abutments::fascia(edge, local, surface, roads, deck, &walk, &height);
    run(&mut |a, b| {
        edge.edge();
        if let Some(o) = beside(a, b) {
            let [low, high] = [[a, b].map(|p| o.height(p) - 0.02), [a, b].map(|p| deck.height(p))];
            if high[0] + high[1] > low[0] + low[1] { wall(edge, local, [a, b], [low[0].min(high[0]), low[1].min(high[1])], high, 0); }
            return;
        }
        let h = [a, b].map(|p| deck.height(p));
        // Only a raised walk has a lip. On an overlapping approach the
        // vertical face stops at the pavement, even at a tiny ramp return.
        let lip = if sidewalk(a, b) { KERB } else { 0. };
        wall(edge, local, [a, b], h.map(|h| h - SLAB), h.map(|h| h + lip), 0);
    });
    let mut median = vec![];
    run(&mut |a, b| {
        let Some(along) = (b - a).try_normalize() else { return };
        let normal = along.perp();
        let mut inset = 0.12;
        let other = beside(a, b);
        if let Some(o) = other {
            if !shared_median(roads, deck, o, a.midpoint(b), along) { return; }
            inset = 0.04;
        }
        let ends = [a, b].map(|p| p + inset * normal);
        let supports = |p: P| {
            deck.outline.contains(p) && !deck.asphalt.contains(p)
                && ((surface.ground.floor(p) - deck.height(p)).abs() >= 1.5 || !approach.contains(p))
                && !near.iter().any(|o| (o.height(p) - deck.height(p)).abs() < 1.5 && o.asphalt.contains(p))
        };
        let p = ends[0].midpoint(ends[1]);
        // Require a continuous ledge beneath the beam. Check beyond the
        // clipped segment to keep a short last piece at a real tile seam.
        if !supports(p) || !(supports(p + along * 0.75) || supports(p - along * 0.75)) { return; }
        if other.is_some_and(|o| deck.asphalt.contains(p + normal * 0.21)
            || o.asphalt.contains(p - normal * 0.29) || (o.height(p) - deck.height(p)).abs() > 0.34) { return; }
        let mut railing = |span| {
            screens::bridge_rail(meshes, local, deck, span, other.is_some());
            if other.is_some() { median.push(span); }
        };
        if gallery.covered.is_empty() { return railing(ends); }
        for part in gallery.covered.clip(&ends, false) {
            for w in part.windows(2) { railing([w[0], w[1]]); }
        }
    });
    screens::splices(meshes, local, surface, deck, roads, rails, &median);
    pavement
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_core::{Evidence, Ground, Id, Terrain};
    use map_format::TileId;

    pub(super) fn house(roof: Roof) -> Building {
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
    fn clipped_hedges_have_a_core_and_foliage_on_the_local_ground() {
        let frame = map_core::Frame::new(TileId { z: 14, x: 8580, y: 5737 });
        let ground = Ground::new(&frame, &Terrain::default());
        let surface = Surface { ground: &ground, stride: 1 };
        let bounds = [P::ZERO, P::splat(16.)];
        let local = Local { tile: frame.tile, bounds, rim: bounds, base: 0., grain: [1.; 2] };
        let mut b = Barrier { id: Id(1), material: Material::Woodland, line: vec![P::new(-3., 7.), P::new(23., 7.)],
            thickness: 0.8, height: 1.4, tops: vec![] };
        let mut m = Meshes::new();
        let mut shrubs = vec![];
        barrier(&mut m, &local, &surface, &b, &[], &mut shrubs);
        assert!(m.contains_key(&(Material::Wall as i32)) && !m.contains_key(&(Material::Woodland as i32)));
        assert!((24..=32).contains(&shrubs.len()));
        assert!(shrubs.iter().all(|c| c.at[0] > 0 && c.at[0] < 65536 && c.at[2] == 0 && (1260..1550).contains(&c.height)));
        let spine = m.remove(&(Material::Wall as i32)).unwrap().finish();
        assert!(spine.vertices.iter().all(|v| v.at[2] <= 700));
        b.material = Material::Concrete;
        shrubs.clear();
        barrier(&mut m, &local, &surface, &b, &[], &mut shrubs);
        assert!(shrubs.is_empty());
    }

    #[test]
    fn quay_measures_from_the_lake_on_a_sloping_bank() {
        let tile = TileId { z: 14, x: 8580, y: 5737 };
        let bounds = [P::ZERO, P::splat(65536.)];
        let local = Local { tile, bounds, rim: bounds, base: 410., grain: [1.; 2] };
        let mut wall = Builder::default();
        quay(&mut wall, &local, [P::new(2., 3.), P::new(7., 4.)], 408., [408.7, 410.5]);
        let triangles = wall.finish();
        assert_eq!(triangles.indices.len(), 6);
        let mut heights: Vec<_> = triangles.vertices.iter().map(|v| v.uv).collect();
        heights.sort_unstable();
        assert_eq!(heights, [[-30, 70], [-30, 250], [70, 70], [250, 250]]);
        assert!(triangles.runs.iter().all(|r| r.finish() == Finish::Quay));
    }

    #[test]
    fn platform_slivers_cannot_flip_after_rounding() {
        let tile = TileId { z: 14, x: 8580, y: 5737 };
        let bounds = [P::ZERO, P::splat(65536.)];
        let local = Local { tile, bounds, rim: bounds, base: 0., grain: [1.; 2] };
        let mut meshes = Meshes::new();
        // The first triangle turns clockwise after rounding to whole units.
        for y in [110.6, 108.] {
            let polygon = Polygon::new(vec![vec![P::splat(100.), P::new(110.4, y), P::new(119.6, 121.4)]]);
            platform(&mut meshes, &local, &Platform { id: Id(1), material: Material::Ballast, rgb: 0, polygon, top: 2., bottom: 1., piles: None });
        }
        let t = meshes.into_values().next().unwrap().finish();
        let tops = t.indices.chunks_exact(3).filter(|f| f.iter().all(|&i| t.vertices[i as usize].at[2] == 2000));
        assert_eq!(tops.count(), 1);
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
    fn a_staggered_median_does_not_put_a_rail_across_the_approach() {
        let line = vec![P::ZERO, P::new(40., 0.)];
        let asphalt = geom::stroke(&line, 10., geom::Cap::Butt);
        let median = Polygon::rectangle([P::new(0.65, 4.9), P::new(39.35, 6.)]);
        let outline = asphalt.or(&median.into());
        let bridge = Deck { structure: Structure::Bridge, layer: 1, heights: vec![2.; 2], asphalt, outline, line, roads: vec![], bore: Bore::STREET };
        let mut ends = 0;
        for ([a, b], end) in rim(&bridge) {
            assert_eq!(end, (b.y - a.y).abs() > 0.1);
            ends += usize::from(end);
        }
        assert_eq!(ends, 4);
    }

    #[test]
    fn a_shared_tunnel_floor_does_not_extrude_a_rounding_sliver_across_the_lane() {
        let line = vec![P::new(4., 22.), P::new(60., 22.)];
        let mut deck = Deck {
            structure: Structure::Tunnel, layer: -1, heights: vec![395.; 2],
            asphalt: geom::stroke(&line, 4., geom::Cap::Butt), outline: geom::stroke(&line, 6., geom::Cap::Butt),
            line, roads: vec![0], bore: Bore::STREET,
        };
        let before: Vec<_> = rim(&deck).collect();
        // The outline cut at a skew service spur closes almost exactly
        // on itself. The leftover triangle crosses the entire ramp.
        deck.outline.0[0].rings.push(vec![P::new(32., 20.), P::new(33., 24.), P::new(32.001, 20.)]);
        assert_eq!(rim(&deck).collect::<Vec<_>>(), before);
        deck.outline.0[0].rings.push(Polygon::rectangle([P::new(35., 19.25), P::new(38., 19.5)]).rings.remove(0));
        assert_eq!(rim(&deck).count(), before.len() + 4, "retain the walls of a real recess");
    }

    #[test]
    fn adjacent_tunnel_walls_remain_between_unrelated_passages() {
        let (mut roads, _) = map_roads::build(&map_core::fixture::town());
        let pair = |index, from, to| {
            let line = vec![from, to];
            Deck {
                structure: Structure::Tunnel, layer: -1, heights: vec![395.; 2],
                asphalt: geom::stroke(&line, 7., geom::Cap::Butt), outline: geom::stroke(&line, 8., geom::Cap::Butt),
                line, roads: vec![index], bore: Bore::STREET,
            }
        };
        let a = pair(0, P::new(4., 22.), P::new(60., 22.));
        let mut b = pair(1, P::new(4., 17.), P::new(60., 17.));
        for (i, d) in [&a, &b].into_iter().enumerate() {
            let r = &mut roads.roads[i];
            r.class = ["motorway", "motorway_link"][i].into();
            r.width = [7.5, 4.][i];
            r.oneway = true;
            r.lanes = [2, 1][i];
            r.line = d.line.clone();
        }
        assert!(shared_passage(&a, &b, &roads) && shared_passage(&b, &a, &roads));
        b.layer = -2;
        assert!(!shared_passage(&a, &b, &roads));
        b.layer = -1;
        b.heights.fill(401.);
        assert!(!shared_passage(&a, &b, &roads));
        b.heights.fill(395.);
        roads.roads[1].line.reverse();
        assert!(!shared_passage(&a, &b, &roads));
        roads.roads[1].line = vec![P::new(4., 15.8), P::new(60., 15.8)];
        assert!(!shared_passage(&a, &b, &roads));
        roads.roads[1].line = vec![P::new(4., 17.), P::new(14., 17.)];
        assert!(!shared_passage(&a, &b, &roads));
    }

    #[test]
    fn one_beam_with_posts_between_opposing_motorway_decks_but_none_at_a_merge() {
        let inputs = map_core::fixture::town();
        let (mut roads, ground) = map_roads::build(&inputs);
        let surface = Surface { ground: &ground, stride: 1 };
        let bounds = [P::ZERO, P::splat(64.)];
        let local = Local { tile: inputs.frame.tile, bounds, rim: bounds, base: 400., grain: [1.; 2] };
        let make = |index, line: Vec<P>| Deck {
            structure: Structure::Bridge, layer: 1, heights: vec![410.; 2],
            asphalt: geom::stroke(&line, 7., geom::Cap::Butt), outline: geom::stroke(&line, 8., geom::Cap::Butt),
            line, roads: vec![index], bore: Bore::STREET,
        };
        roads.decks = vec![make(0, vec![P::new(2., 28.), P::new(61., 28.)]), make(1, vec![P::new(61., 36.), P::new(2., 36.)])];
        for (i, d) in roads.decks.iter().enumerate() {
            let r = &mut roads.roads[i];
            r.id = Id(i as u64 + 1);
            r.class = "motorway".to_string();
            r.line = d.line.clone();
            r.oneway = true;
            r.lanes = 2;
        }
        let median = |roads: &Roads| {
            roads.decks.iter().map(|d| {
                let mut meshes = Meshes::new();
                deck(&mut meshes, &local, &surface, d, (&Shape::default(), &Gallery::default()), roads, (&Shape::default(), &[]));
                let rails = meshes.remove(&(Material::Metal as i32)).unwrap().finish();
                rails.vertices.into_iter().filter(|v| (v.at[1] - 32768).abs() < 300).collect::<Vec<_>>()
            }).collect::<Vec<_>>()
        };
        let both = median(&roads);
        assert!(both[0].iter().any(|p| p.at[2] == 10850));
        assert!(both[0].iter().filter(|p| p.at[2] == 10070).count() > 20);
        assert!(both[1].is_empty());
        roads.roads[1].line.reverse();
        assert!(median(&roads).iter().all(Vec::is_empty));
        roads.roads[1].line.reverse();
        roads.roads[1].class = "motorway_link".into();
        assert!(median(&roads).iter().all(Vec::is_empty));
    }

    #[test]
    fn bridge_walk_and_rails_keep_clear_of_level_pavement() {
        let frame = map_core::Frame::new(TileId { z: 14, x: 8580, y: 5737 });
        let ground = Ground::new(&frame, &Terrain { origin: P::splat(-2000.), step: 4000., columns: 2, heights: vec![0.; 4] });
        let surface = Surface { ground: &ground, stride: 1 };
        let bounds = [P::ZERO, P::splat(64.)];
        let local = Local { tile: frame.tile, bounds, rim: bounds, base: 0., grain: [1.; 2] };
        let line = vec![P::new(5., 32.), P::new(60., 32.)];
        let asphalt = geom::stroke(&line, 10., geom::Cap::Butt);
        let outline = geom::stroke(&line, 11., geom::Cap::Butt);
        let roads = Roads { asphalt: Polygon::rectangle([P::new(0., 32.), P::splat(64.)]).into(), ..Default::default() };
        for height in [0., 6.] {
            let bridge = Deck { structure: Structure::Bridge, layer: 1, heights: vec![height; 2], asphalt: asphalt.clone(), outline: outline.clone(), line: line.clone(), roads: vec![], bore: Bore::STREET };
            let mut meshes = Meshes::new();
            deck(&mut meshes, &local, &surface, &bridge, (&Shape::default(), &Gallery::default()), &roads, (&roads.asphalt, &[]));
            let rail = meshes.remove(&(Material::Metal as i32)).unwrap().finish();
            assert!(rail.vertices.iter().any(|v| v.at[1] > 32768));
            assert_eq!(rail.vertices.iter().any(|v| v.at[1] < 32768), height > 0.);
            for material in [Material::Kerb, Material::Paving] {
                let walk = meshes.remove(&(material as i32)).unwrap().finish();
                assert!(walk.vertices.iter().any(|v| v.at[1] > 32768));
                assert_eq!(walk.vertices.iter().any(|v| v.at[1] < 32768), height > 0.);
            }
            let road = meshes.remove(&(Material::Asphalt as i32)).unwrap().finish();
            let to_bank = local.at(P::new(5., 37.5), height)[1];
            assert_eq!(road.vertices.iter().any(|v| v.at[1] <= to_bank), height == 0.);
        }
    }

    #[test]
    fn sidewalk_closes_both_sides_of_a_level_cut() {
        let frame = map_core::Frame::new(TileId { z: 14, x: 8580, y: 5737 });
        let mut ground = Ground::new(&frame, &Terrain::default());
        let bounds = [P::new(50., 20.), P::new(70., 40.)];
        let local = Local { tile: frame.tile, bounds, rim: bounds, base: 0., grain: [1.; 2] };
        let cut = Polygon::rectangle([P::new(60., 15.), P::new(90., 45.)]);
        ground.cuts.push(Cut::new(0, cut.into(), Default::default()));
        let surface = Surface { ground: &ground, stride: 1 };
        for inside in [false, true] {
            let mut meshes = Meshes::new();
            retain(&mut meshes, &local, &surface, &Roads::default(), &[], &[], |p| if (p.x > 60.) == inside { map_core::RAISED } else { 0. });
            let kerb = meshes.remove(&(Material::Kerb as i32)).unwrap().finish();
            let mut length = 0;
            for t in kerb.indices.chunks_exact(3) {
                let mut rim = t.iter().map(|&i| kerb.vertices[i as usize].at).filter(|p| p[2] == 120);
                if let (Some(a), Some(b)) = (rim.next(), rim.next()) { length += (a[1] - b[1]).abs(); }
            }
            assert_eq!(length, 65536);
        }
    }

    #[test]
    fn the_abutment_stops_at_the_bridge_surface() {
        let frame = map_core::Frame::new(TileId { z: 14, x: 8580, y: 5737 });
        let mut ground = Ground::new(&frame, &Terrain::default());
        let approach = Polygon::rectangle([P::new(60., 24.), P::new(90., 36.)]);
        ground.cuts.push(Cut::new(0, approach.into(), (0..ground.heights.len()).map(|i| (i, 2.)).collect()));
        let surface = Surface { ground: &ground, stride: 1 };
        let bounds = [P::new(50., 20.), P::new(70., 40.)];
        let local = Local { tile: frame.tile, bounds, rim: bounds, base: 0., grain: [1.; 2] };
        let line = vec![P::new(20., 30.), P::new(60., 30.)];
        let outline = geom::stroke(&line, 12., geom::Cap::Butt);
        let deck = Deck { structure: Structure::Bridge, layer: 1, heights: vec![2.; 2], asphalt: outline.clone(), outline, line, roads: vec![], bore: Bore::STREET };
        let roads = Roads { decks: vec![deck], ..Default::default() };
        let mut meshes = Meshes::new();
        retain(&mut meshes, &local, &surface, &roads, &[], &[], |_| 0.);
        let wall = meshes.remove(&(Material::Concrete as i32)).unwrap().finish();
        // Across the road there is only the supporting wall. The side
        // parapets still rise above the approach.
        let middle = |v: &&Vertex| (v.at[1] - 32768).abs() < 15000;
        assert!(wall.vertices.iter().filter(middle).any(|v| v.at[2] == 2000));
        assert!(wall.vertices.iter().filter(middle).all(|v| v.at[2] <= 2000));
        assert!(wall.vertices.iter().any(|v| v.at[2] > 2500));
    }

    #[test]
    fn a_portal_on_the_tile_boundary_keeps_its_face() {
        let frame = map_core::Frame::new(TileId { z: 14, x: 8580, y: 5737 });
        let ground = Ground::new(&frame, &Terrain { origin: P::splat(-2000.), step: 4000., columns: 2, heights: vec![0.; 4] });
        let surface = Surface { ground: &ground, stride: 1 };
        let bounds = [P::ZERO, P::splat(64.)];
        let local = Local { tile: frame.tile, bounds, rim: bounds, base: 0., grain: [1.; 2] };
        let line = vec![P::new(0., 32.), P::new(64., 32.)];
        let outline = geom::stroke(&line, 14., geom::Cap::Butt);
        let tunnel = Deck { structure: Structure::Tunnel, layer: -1, heights: vec![0.; 2], asphalt: outline.clone(), outline, line, roads: vec![0], bore: Bore::STREET };
        // The far portal also crosses a lower tunnel in plan.
        let lower = vec![P::new(64., 10.), P::new(64., 54.)];
        let outline = geom::stroke(&lower, 14., geom::Cap::Butt);
        let crossing = Deck { line: lower, heights: vec![-10.; 2], asphalt: outline.clone(), outline, ..tunnel.clone() };
        let roads = Roads { decks: vec![tunnel, crossing], ..Default::default() };
        let decks = &roads.decks;
        let mut meshes = Meshes::new();
        deck(&mut meshes, &local, &surface, &decks[0], (&hood(&decks[0], &surface), &Gallery::default()), &roads, (&Shape::default(), &[]));
        let concrete = meshes.remove(&(Material::Concrete as i32)).unwrap().finish();
        for x in [0, 65536] {
            assert!(concrete.vertices.iter().any(|v| (v.at[0] - x).abs() < 40 && (v.at[1] - 32768).abs() < 6000 && v.at[2] == 4300), "no face at {x}");
        }
    }

    #[test]
    fn a_tunnel_roof_does_not_cut_through_the_raised_carriageway_above() {
        let frame = map_core::Frame::new(TileId { z: 14, x: 8580, y: 5737 });
        let mut ground = Ground::new(&frame, &Terrain::default());
        ground.heights.fill(2.);
        let upper = Polygon::rectangle([P::new(-7., -20.), P::new(7., 20.)]);
        let heights = (0..ground.heights.len()).filter(|&i| ground.node(i).x.abs() < 20.).map(|i| (i, 8.)).collect();
        ground.cuts.push(Cut::new(0, upper.into(), heights));
        let line = vec![P::new(-20., 0.), P::new(20., 0.)];
        let outline = geom::stroke(&line, 6., geom::Cap::Butt);
        let tunnel = Deck { structure: Structure::Tunnel, layer: -1, heights: vec![0.; 2], asphalt: outline.clone(), outline, line, roads: vec![0], bore: Bore::STREET };
        let open = hood(&tunnel, &Surface { ground: &ground, stride: 1 });
        for x in [-15., -4., 0., 4., 15.] {
            assert_eq!(open.contains(P::new(x, 0.)), x.abs() > 7.);
        }
    }

    #[test]
    fn a_hill_on_one_side_only_leaves_the_road_open() {
        let frame = map_core::Frame::new(TileId { z: 14, x: 8580, y: 5737 });
        let mut ground = Ground::new(&frame, &Terrain::default());
        // Into a hill that drops to a lake on one side.
        for i in 0..ground.heights.len() {
            let p = ground.node(i);
            ground.heights[i] = (p.x - 20.) * 0.4 + ((p.y - 30.) * 2.).clamp(-12., 12.);
        }
        let surface = Surface { ground: &ground, stride: 1 };
        let tile = frame.tile.descendants(16).find(|t| frame.bounds(*t)[0].cmple(P::splat(5.)).all() && frame.bounds(*t)[1].cmpge(P::splat(60.)).all()).unwrap();
        let local = Local { tile, bounds: frame.bounds(tile), rim: frame.bounds(tile), base: 0., grain: [1.; 2] };
        let line = vec![P::new(20., 30.), P::new(60., 30.)];
        let outline = geom::stroke(&line, 9., geom::Cap::Butt);
        let tunnel = Deck { structure: Structure::Tunnel, layer: -1, heights: vec![0.; 2], asphalt: outline.clone(), outline, line, roads: vec![0], bore: Bore::STREET };
        let open = hood(&tunnel, &surface);
        for i in 0..40 * 9 {
            let p = P::new(20.5 + f64::from(i % 40), 26. + f64::from(i / 40));
            assert!(open.contains(p) || surface.at(p) > tunnel.ceiling(p, surface.at(p)), "the hill goes through the tunnel at {p}");
            // Up the hill it is buried.
            assert!(p.x < 40. || p.y < 32. || !open.contains(p), "{p}");
        }
        let mut meshes = Meshes::new();
        deck(&mut meshes, &local, &surface, &tunnel, (&open, &Gallery::default()), &Roads::default(), (&Shape::default(), &[]));
        let concrete = meshes.remove(&(Material::Concrete as i32)).unwrap().finish();
        let scale = (local.bounds[1].x - local.bounds[0].x) / 65536.;
        for v in &concrete.vertices {
            let [x, y, h] = v.at.map(f64::from);
            let off = ((local.bounds[1].y - y * scale) - 30.).abs().min((local.bounds[0].y + y * scale - 30.).abs());
            assert!(off > 4.3 || h > 4200., "{:.1} {off:.1} {h}", local.bounds[0].x + x * scale);
        }
        // Where the roof ends under the hill, a wall closes the gap up to it.
        let highest = concrete.vertices.iter().filter(|v| (22. ..58.).contains(&(local.bounds[0].x + f64::from(v.at[0]) * scale))).map(|v| v.at[2]).max().unwrap();
        assert!(f64::from(highest) > (Bore::STREET.inside + Bore::COVER) * 1000. + 50., "{highest}");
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
