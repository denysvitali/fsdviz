//! Buildings of the 3D map: walls, eaves, ridged or flat roofs, then
//! chimneys, balconies, shop canopies and rooftop units while the chunk has
//! room. Satellite and the AP pane keep the plainer mesh of the parent.
use super::detail::Builder;
use super::roof::{self, End, Joint, Wing};
use super::style::{Style, Top};
use super::{area, bounds, open_roof, passage, segment_distance, snorm, ChunkMesh, Part, Plan, Vertex, CHUNK_VERTICES};
use crate::render::layers::street_map::network;
use crate::scenery::details::Class;
use crate::scenery::mvt::overture::{Roof, Use};
use glam::{Vec2, Vec3};

// Materials beyond detail.rs's, bits 20–23 of the id (buildings_map.wgsl).
pub const TRIM: u32 = 5;
/// Walls of homes and flats where shutters are not the custom.
const BARE_HOME: u32 = 6;
const BARE_FLATS: u32 = 12;
const TILES: u32 = 7;
const GABLE: u32 = 8;
const DECK: u32 = 9;
pub const SPILL: u32 = 10;
/// An apartment wall with balconies: their shade and French windows.
const BALCONIES: u32 = 11;
/// Wall flags above the storey count (bits 24–29).
const UNDER_GABLE: u32 = 1 << 30;
const SHOP: u32 = 1 << 31;

/// Of sidewalk along a street, which no balcony reaches over.
const WALK: f32 = 2.;
/// So many shops in a tile, and its shops are mapped.
const MAPPED: usize = 12;

const EAVES: f32 = 0.5;
const VERGE: f32 = 0.3;
const FASCIA: f32 = 0.2;
const PARAPET: f32 = 0.55;
/// Parts that no longer fit before a full chunk stops trying.
const MAX_MISSES: usize = 8;

const COPING: [u8; 4] = [196, 193, 186, 255];
const GUTTER: [u8; 4] = [112, 96, 84, 255];
const PLANT: [u8; 4] = [158, 162, 164, 255];
/// A canopy's top.
const FLAT: [u8; 3] = [176, 178, 177];

fn opaque([r, g, b]: [u8; 3]) -> [u8; 4] {
    [r, g, b, 255]
}

/// What the extras need once every building stands.
struct Built {
    id: u32,
    style: Style,
    eaves: f32,
    floors: u8,
    /// Main ridge, its half width and rise.
    ridge: Option<([Vec2; 2], f32, f32)>,
    /// Outer edges with shops below.
    shops: Vec<usize>,
    /// Outer edges with balconies, while there is room.
    balconies: Vec<usize>,
}

/// A stretch of a street on the ground.
struct Street {
    ends: [Vec2; 2],
    half: f32,
    /// Taller houses on it have shops.
    main: bool,
}

impl Street {
    fn away(&self, p: Vec2) -> f32 {
        segment_distance(p.into(), self.ends[0].into(), self.ends[1].into())
    }
}

/// Whether what stands `out` metres out from the wall p–q stays `walk` metres
/// off every street.
fn clear(p: Vec2, q: Vec2, out: f32, walk: f32, streets: &[Street]) -> bool {
    let front = (q - p).normalize_or_zero().perp() * -out;
    [0., 0.25, 0.5, 0.75, 1.].iter().all(|&t| streets.iter().all(|s| s.away(p.lerp(q, t) + front) > s.half + walk))
}

/// Like [`super::mesh_chunk`], for the 3D map. Far chunks go without `fine`
/// parts that would be under a pixel or two: extras, parapets and fascias.
pub fn mesh_chunk(plan: &Plan, chunk: usize, cap: usize, fine: bool, earcut: &mut earcut::Earcut<f32>, out: &mut ChunkMesh) -> bool {
    out.vertices.clear();
    out.indices.clear();
    let cap = cap.min(CHUNK_VERTICES);
    let ids = plan.chunks.get(chunk).map_or(&[][..], |c| c.as_slice());
    let streets = streets(plan, ids);
    let mut built = Vec::with_capacity(ids.len());
    let mut misses = 0;
    for &id in ids {
        let start = (out.vertices.len(), out.indices.len());
        let b = building(plan, id, &streets, fine, earcut, out);
        if out.vertices.len() > cap {
            out.vertices.truncate(start.0);
            out.indices.truncate(start.1);
            misses += 1;
            if misses == MAX_MISSES {
                break;
            }
            continue;
        }
        built.extend(b);
    }
    for b in built.iter().filter(|_| fine) {
        extras(plan, b, &streets, cap, out);
    }
    misses == 0
}

/// The streets near the chunk.
fn streets(plan: &Plan, ids: &[u32]) -> Vec<Street> {
    let boxes: Vec<[f32; 2]> = ids.iter().flat_map(|&i| [plan.parts[i as usize].min, plan.parts[i as usize].max]).collect();
    let (lo, hi) = bounds(&boxes);
    let (lo, hi) = (Vec2::from(lo) - 20., Vec2::from(hi) + 20.);
    plan.roads.iter().filter(|r| !r.structure && r.class >= Class::Service)
        .flat_map(|r| {
            let main = matches!(r.class, Class::Tertiary | Class::Secondary | Class::Primary) && !r.link;
            r.line.windows(2).map(move |w| Street { ends: [w[0].into(), w[1].into()], half: network::half(r), main })
        })
        .filter(|Street { ends: [a, b], .. }| a.min(*b).cmple(hi).all() && a.max(*b).cmpge(lo).all())
        .collect()
}

/// A wall faces a street within 16 m of its middle.
fn faces_street(a: Vec2, b: Vec2, streets: &[Street]) -> bool {
    let mid = (a + b) * 0.5;
    // Halfway out along the normal: walls round the back stay farther away.
    let front = mid - (b - a).normalize_or_zero().perp() * 6.;
    streets.iter().filter(|s| s.main).any(|s| {
        let d = s.away(front);
        d < 10. && d < s.away(mid)
    })
}

/// The outer edges with shops: the one nearest to each mapped shop, and on a
/// main street those of taller buildings, unless shops are mapped but none near.
fn shops(plan: &Plan, part: &Part, ring: &[[f32; 2]], b: &Built, streets: &[Street]) -> Vec<usize> {
    let n = ring.len();
    let edge = |i: usize| (Vec2::from(ring[i]), Vec2::from(ring[(i + 1) % n]));
    let within = |reach: f32| plan.shops.iter().filter(move |s| (0..2).all(|k| (part.min[k] - reach..part.max[k] + reach).contains(&s[k])));
    let mut out = Vec::new();
    for &shop in within(2.) {
        if plan.distance(b.id, shop) > 2. { continue; }
        // The mapped point is often in the middle: prefer the front.
        let away = |i: usize| { let (p, q) = edge(i); segment_distance(shop, p.into(), q.into()) - if faces_street(p, q, streets) { 8. } else { 0. } };
        let front = (0..n).filter(|&i| edge(i).0.distance_squared(edge(i).1) > 16.).min_by(|&i, &j| away(i).total_cmp(&away(j)));
        out.extend(front.filter(|i| !out.contains(i)));
    }
    let tall = part.design.usage == Use::Commercial || (b.style.usage == Use::Apartments && b.floors >= 3);
    if tall && b.eaves > 3.4 && (plan.shops.len() < MAPPED || within(30.).next().is_some()) {
        out.extend((0..n).filter(|&i| { let (p, q) = edge(i); p.distance_squared(q) > 36. && faces_street(p, q, streets) && !out.contains(&i) }).collect::<Vec<_>>());
    }
    out
}

fn building(plan: &Plan, id: u32, streets: &[Street], fine: bool, earcut: &mut earcut::Earcut<f32>, out: &mut ChunkMesh) -> Option<Built> {
    let part = &plan.parts[id as usize];
    if part.canopy() {
        let [r, g, b] = part.design.roof_colour.unwrap_or(FLAT);
        open_roof::mesh(plan, id, (DECK, [r, g, b, 255]), fine, earcut, out);
        return None;
    }
    let rings: Vec<&[[f32; 2]]> = plan.rings[part.rings.clone()].iter().map(|r| &plan.points[r.clone()]).collect();
    let net = rings.iter().map(|r| area(r)).sum::<f64>() as f32;
    let style = Style::of(part, net, plan.palette);
    let mut b = Built { id, style, eaves: style.height, floors: 1, ridge: None, shops: Vec::new(), balconies: Vec::new() };
    let covering = covering(part, &rings, &style, net, fine);
    let rise = match &covering {
        Covering::Wings(_, rise) | Covering::Slopes(_, _, rise) => *rise,
        Covering::Deck(_) => 0.,
    };
    b.eaves -= rise;
    let height = b.eaves - part.min_height;
    b.floors = style.floors(part, height);
    let wings: &[Wing] = if let Covering::Wings(w, _) = &covering { w } else { &[] };
    if part.min_height == 0. && b.eaves > 3. && !matches!(style.usage, Use::Industrial | Use::Barn | Use::Shed) {
        b.shops = shops(plan, part, rings[0], &b, streets);
    }
    let pitch = b.eaves / f32::from(b.floors);
    // Far walls keep the shade of balconies they go without.
    if part.min_height == 0. && style.usage == Use::Apartments && (2..=12).contains(&b.floors) && (2.45..4.6).contains(&pitch) && style.roll(2) < 0.7 {
        let n = rings[0].len();
        b.balconies = (0..n).filter(|i| !b.shops.contains(i)).filter(|&i| {
            let (p, q) = (Vec2::from(rings[0][i]), Vec2::from(rings[0][(i + 1) % n]));
            (7.0..=46.0).contains(&p.distance(q)) && clear(p, q, 1.1, WALK, streets)
        }).collect();
    }
    let start = (out.vertices.len(), out.indices.len());
    walls(part, &rings, &b, wings, out);
    passage::open(plan, id, start, out);
    let mut m = Builder { out, id };
    match &covering {
        Covering::Wings(wings, rise) => {
            let main = &wings[0];
            b.ridge = Some((main.ridge(), main.width() * 0.5, *rise));
            for (w, own) in wings.iter().zip(rises(wings, *rise, style.pitch)) {
                wing(&mut m, w, b.eaves, own, &style, fine);
            }
        }
        Covering::Slopes(inner, run, rise) => {
            slopes(&mut m, &rings, inner, (b.eaves, *rise, *run), &style);
            let top: Vec<Vec<[f32; 2]>> = inner.iter().map(|r| r.iter().map(|&p| p.into()).collect()).collect();
            cap(&mut m, &top, style.height, TILES, opaque(style.roof), earcut);
        }
        Covering::Deck(Some(inner)) => {
            parapet(&mut m, &rings, inner, style.height, &style);
            let top: Vec<Vec<[f32; 2]>> = inner.iter().map(|r| r.iter().map(|&p| p.into()).collect()).collect();
            cap(&mut m, &top, style.height - PARAPET, DECK, opaque(style.roof), earcut);
        }
        Covering::Deck(None) => cap(&mut m, &rings, style.height, DECK, opaque(style.roof), earcut),
    }
    if part.min_height > 0. {
        cap(&mut m, &rings, -part.min_height, TRIM, opaque(style.walls), earcut);
    }
    Some(b)
}

enum Covering {
    /// Flat, inside a parapet where the walls leave room for one.
    Deck(Option<Vec<Vec<Vec2>>>),
    Wings(Vec<Wing>, f32),
    /// Inner outline of the slopes, their run and rise.
    Slopes(Vec<Vec<Vec2>>, f32, f32),
}

/// Wings over the outline and the rise of the main one.
fn pitched(part: &Part, ring: &[[f32; 2]], end: End, pitch: f32) -> Option<(Vec<Wing>, f32)> {
    let mut wings = roof::wings(ring, end).filter(|w| w[0].width() <= 19.)?;
    // A joined wing needs its open end against its neighbour.
    if part.design.across && end == End::Gable && wings.len() == 1 {
        wings[0].quad.rotate_left(1);
    }
    let rise = if part.design.rise > 0. { part.design.rise } else { pitch * 0.5 * wings[0].width() };
    Some((wings, rise))
}

/// The same roof for Satellite's own mesher: each wing with its rise, the
/// highest first. None where the 3D map has no ridge either.
pub fn ridged(plan: &Plan, part: &Part) -> Option<Vec<(Wing, f32)>> {
    if part.rings.len() != 1 || part.min_height > 0. { return None; }
    let ring = &plan.points[plan.rings[part.rings.start].clone()];
    let style = Style::of(part, area(ring) as f32, plan.palette);
    let Top::Pitched(end) = style.top else { return None };
    let most = (style.height - 2.5).min(style.height * 0.45);
    let (wings, rise) = pitched(part, ring, end, style.pitch).filter(|_| most > 0.6)?;
    let rises = rises(&wings, rise.min(most), style.pitch);
    Some(wings.into_iter().zip(rises).collect())
}

fn covering(part: &Part, rings: &[&[[f32; 2]]], style: &Style, area: f32, fine: bool) -> Covering {
    let walls = style.height - part.min_height;
    // Leave a storey below the eaves.
    let most = (walls - 2.5).min(walls * 0.45);
    if most > 0.6 {
        if let (Top::Pitched(end), 1) = (style.top, rings.len()) {
            if let Some((wings, rise)) = pitched(part, rings[0], end, style.pitch) {
                return Covering::Wings(wings, rise.min(most));
            }
        }
        if style.top != Top::Flat {
            // A mansard has steep sides around a nearly level top.
            let mansard = part.design.roof == Roof::Mansard;
            let runs = if mansard { [1.4, 1., 0.6] } else { [3.2, 2., 1.2] };
            for run in runs {
                let rise = if part.design.rise > 0. { part.design.rise } else if mansard { 2.8 } else { run * (style.pitch + 0.25) };
                let rise = rise.min(most);
                if let Some(inner) = roof::inset(rings, run) {
                    return Covering::Slopes(inner, run, rise);
                }
            }
        }
    }
    Covering::Deck(if fine && area > 45. && walls > 2.5 { roof::inset(rings, 0.32) } else { None })
}

/// One quad per edge. Storeys, shops and gables are drawn by the shader.
fn walls(part: &Part, rings: &[&[[f32; 2]]], b: &Built, wings: &[Wing], out: &mut ChunkMesh) {
    let (lo, hi) = (part.min_height, b.eaves);
    let kind = match b.style.usage {
        Use::Apartments if !b.style.shutters => BARE_FLATS,
        Use::Unknown | Use::Shed | Use::House if !b.style.shutters => BARE_HOME,
        Use::Unknown | Use::Canopy | Use::Shed => 0,
        Use::House => 1,
        Use::Apartments => 2,
        Use::Commercial => 3,
        Use::Industrial | Use::Barn => 4,
    };
    let outer = rings[0];
    let length = |i: usize| Vec2::from(outer[i]).distance_squared(outer[(i + 1) % outer.len()].into());
    // Shops have their own doors.
    let entrance = (0..outer.len()).filter(|i| !b.shops.contains(i)).max_by(|&i, &j| length(i).total_cmp(&length(j)));
    for (r, ring) in rings.iter().enumerate() {
        for i in 0..ring.len() {
            let (p, q) = (Vec2::from(ring[i]), Vec2::from(ring[(i + 1) % ring.len()]));
            let len = p.distance(q);
            if len < 1e-3 {
                continue;
            }
            let shop = r == 0 && b.shops.contains(&i);
            let flags = if shop { SHOP } else { 0 } | if under_gable(p, q, wings) { UNDER_GABLE } else { 0 };
            let kind = if r == 0 && b.balconies.contains(&i) { BALCONIES } else { kind };
            let id = b.id | (kind << 20) | (u32::from(b.floors.min(63)) << 24);
            let u = if lo == 0. && r == 0 && Some(i) == entrance { -127 } else { 127 };
            let mut normal = snorm([(q.y - p.y) / len, (p.x - q.x) / len, 0.]);
            let base = out.vertices.len() as u32;
            for (at, h, u, v) in [(p, lo, 0, 0), (q, lo, u, 0), (q, hi, u, 255), (p, hi, 0, 255)] {
                normal[3] = u;
                let [red, green, blue] = b.style.walls;
                out.vertices.push(Vertex {
                    position: at.extend(h).to_array(),
                    wall: [len, hi - lo].map(|m| (100. * m).round() as u16),
                    normal,
                    colour: [red, green, blue, v],
                    id: id | flags,
                });
            }
            out.indices.extend([0, 1, 2, 0, 2, 3].map(|k| base + k));
        }
    }
}

fn under_gable(p: Vec2, q: Vec2, wings: &[Wing]) -> bool {
    let mid = ((p + q) * 0.5).into();
    wings.iter().any(|w| (0..2).any(|e| {
        let (a, b) = (w.quad[2 * e], w.quad[2 * e + 1]);
        w.ends[e] == End::Gable && segment_distance(mid, a.into(), b.into()) < 0.5
            && (b - a).normalize_or_zero().dot((q - p).normalize_or_zero()) > 0.9
    }))
}

/// A tiled slope: (corner, 0 at the eaves or 255 at the ridge). `length` is
/// from eaves to ridge along the slope, `centre` keeps the photo off gardens.
fn slope(m: &mut Builder, corners: &[(Vec3, u8)], length: f32, centre: Vec2, colour: [u8; 3]) {
    let points = [corners[0].0, corners[1].0, corners[2].0];
    let Some(normal) = (points[1] - points[0]).cross(points[2] - points[0]).try_normalize() else { return };
    let kind = (TILES << 20) | (((length * 10.).round() as u32).min(255) << 24);
    m.fan(corners.iter().map(|&(p, v)| Vertex {
        position: p.to_array(),
        wall: (centre - p.truncate()).to_array().map(|d| (32768. + 100. * d).round() as u16),
        normal: snorm(normal.to_array()),
        colour: [colour[0], colour[1], colour[2], v],
        id: kind,
    }));
}

/// How far each wing's ridge is above the eaves. Narrow annexes stay lower.
fn rises(wings: &[Wing], main: f32, pitch: f32) -> Vec<f32> {
    let mut out: Vec<f32> = Vec::with_capacity(wings.len());
    for w in wings {
        let own = main.min(pitch * 0.65 * w.width());
        out.push(match w.joint {
            Joint::Free => main,
            Joint::Under(i) => own.min(out[i]),
            Joint::Level(i) => out[i],
        });
    }
    out
}

/// A gabled, hipped or joined roof over one wing, with projecting eaves.
fn wing(m: &mut Builder, w: &Wing, eaves: f32, rise: f32, style: &Style, fine: bool) {
    let [a, b, c, d] = w.quad;
    let [start, stop] = w.ridge();
    let half = w.width() * 0.5;
    let length = start.distance(stop);
    let Some(along) = (stop - start).try_normalize() else { return };
    let (right, left) = (-(c - b).normalize_or_zero().perp(), -(a - d).normalize_or_zero().perp());
    let drop = EAVES * rise / half;
    let low = eaves - drop;
    let out = |e: End| match e { End::Gable => VERGE, End::Hip => EAVES, End::Open => 0. };
    let reach = [-along * out(w.ends[0]), along * out(w.ends[1])];
    let corner = |p: Vec2, side: Vec2, e: usize| (p + side * EAVES + reach[e]).extend(low);
    let [a1, b1, c1, d1] = [corner(a, left, 0), corner(b, right, 0), corner(c, right, 1), corner(d, left, 1)];
    // Equal pitch on every side of a hip.
    let peak = |p: Vec2, inward: Vec2, e: usize| match w.ends[e] {
        End::Hip => p + inward * half.min(length * 0.5),
        _ => p + reach[e],
    }.extend(eaves + rise);
    let (p, q) = (peak(start, along, 0), peak(stop, -along, 1));
    let centre = (start + stop) * 0.5;
    let run = (half + EAVES).hypot(rise + drop);
    let edge = |m: &mut Builder, a: Vec3, b: Vec3| if fine { m.strip(a, b, FASCIA, GUTTER) };
    let hips = w.ends.contains(&End::Hip) && p.distance_squared(q) < 0.01;
    for (x, y, z, t) in [(b1, c1, q, p), (d1, a1, p, q)] {
        let corners = [(x, 0), (y, 0), (z, 255), (t, 255)];
        slope(m, &corners[..if hips { 3 } else { 4 }], run, centre, style.roof);
        edge(m, x, y);
    }
    let underside = Vec3::Z * -FASCIA;
    for (e, x, y, top, wall) in [(0, a1, b1, p, [a, b]), (1, c1, d1, q, [c, d])] {
        match w.ends[e] {
            End::Hip => {
                slope(m, &[(x, 0), (y, 0), (top, 255)], run, centre, style.roof);
                edge(m, x, y);
            }
            End::Gable => {
                gable(m, wall, eaves, rise, style.walls);
                edge(m, x, top);
                edge(m, top, y);
                if fine {
                    // The two sloping verges project past the end wall.
                    // Close their undersides back to the gable. Its ideal
                    // rectangle and the surveyed wall can be a little apart,
                    // so return the sill into the eaves without a coplanar
                    // strip over the plaster.
                    let [l, peak, r] = [x, top, y].map(|p| p + underside);
                    let inset = reach[e].extend(0.);
                    let trim = opaque(style.walls);
                    m.face(&[l, l - inset, peak - inset, peak], TRIM, trim);
                    m.face(&[peak, peak - inset, r - inset, r], TRIM, trim);
                    m.face(&[l - 1.25 * inset, r - 1.25 * inset, wall[1].extend(eaves), wall[0].extend(eaves)], TRIM, trim);
                }
            }
            End::Open => {}
        }
    }
    if !fine {
        return;
    }
    // Seen from the street, up to the gable walls.
    let back = |p: Vec3, e: usize| p + underside - if w.ends[e] == End::Gable { reach[e].extend(0.) } else { Vec3::ZERO };
    m.face(&[back(a1, 0), back(d1, 1), back(c1, 1), back(b1, 0)], TRIM, opaque(style.walls));
}

fn gable(m: &mut Builder, [a, b]: [Vec2; 2], eaves: f32, rise: f32, colour: [u8; 3]) {
    let size = [a.distance(b) * 0.5, rise];
    let side = (b - a).normalize_or_zero();
    let mut normal = snorm([side.y, -side.x, 0.]);
    let corners = [(a, eaves, -127, 0), (b, eaves, 127, 0), ((a + b) * 0.5, eaves + rise, 0, 255)];
    m.fan(corners.into_iter().map(|(p, h, u, v)| {
        normal[3] = u;
        Vertex {
            position: p.extend(h).to_array(),
            wall: size.map(|s| (100. * s).round() as u16),
            normal,
            colour: [colour[0], colour[1], colour[2], v],
            id: GABLE << 20,
        }
    }));
}

/// Tiled slopes from the walls in to `inner`.
fn slopes(m: &mut Builder, rings: &[&[[f32; 2]]], inner: &[Vec<Vec2>], (eaves, rise, run): (f32, f32, f32), style: &Style) {
    let (lo, hi) = bounds(rings[0]);
    let centre = (Vec2::from(lo) + Vec2::from(hi)) * 0.5;
    for (ring, top) in rings.iter().zip(inner) {
        for i in 0..ring.len() {
            let j = (i + 1) % ring.len();
            let (a, b) = (Vec2::from(ring[i]).extend(eaves), Vec2::from(ring[j]).extend(eaves));
            let (c, d) = (top[j].extend(eaves + rise), top[i].extend(eaves + rise));
            slope(m, &[(a, 0), (b, 0), (c, 255), (d, 255)], run.hypot(rise), centre, style.roof);
        }
    }
}

/// A coping round the wall tops and the inner face down to the deck.
fn parapet(m: &mut Builder, rings: &[&[[f32; 2]]], inner: &[Vec<Vec2>], top: f32, style: &Style) {
    for (ring, inside) in rings.iter().zip(inner) {
        for i in 0..ring.len() {
            let j = (i + 1) % ring.len();
            let (a, b) = (Vec2::from(ring[i]).extend(top), Vec2::from(ring[j]).extend(top));
            let (c, d) = (inside[j].extend(top), inside[i].extend(top));
            m.face(&[a, b, c, d], TRIM, COPING);
            m.strip(c, d, PARAPET, opaque(style.walls));
        }
    }
}

/// A flat polygon with holes, facing down for a negative height.
pub fn cap<R: AsRef<[[f32; 2]]>>(m: &mut Builder, rings: &[R], height: f32, kind: u32, colour: [u8; 4], earcut: &mut earcut::Earcut<f32>) {
    let mut flat: Vec<[f32; 2]> = Vec::new();
    let mut holes = Vec::new();
    for (k, r) in rings.iter().enumerate() {
        if k > 0 {
            holes.push(flat.len() as u32);
        }
        flat.extend_from_slice(r.as_ref());
    }
    let mut triangles: Vec<u32> = Vec::new();
    earcut.earcut_slice(&flat, &holes, &mut triangles);
    let up = height >= 0.;
    let base = m.out.vertices.len() as u32;
    m.out.vertices.extend(flat.iter().map(|p| Vertex {
        position: [p[0], p[1], height.abs()],
        wall: [0; 2],
        normal: snorm([0., 0., if up { 1. } else { -1. }]),
        colour,
        id: m.id | (kind << 20),
    }));
    for t in triangles.chunks_exact(3) {
        let [a, b, c] = [0, 1, 2].map(|k| Vec2::from(flat[t[k] as usize]));
        let ccw = (b - a).perp_dot(c - a) > 0.;
        let (i, j) = if ccw == up { (t[1], t[2]) } else { (t[2], t[1]) };
        m.out.indices.extend([base + t[0], base + i, base + j]);
    }
}

fn extras(plan: &Plan, b: &Built, streets: &[Street], cap: usize, out: &mut ChunkMesh) {
    let part = &plan.parts[b.id as usize];
    let ring = &plan.points[plan.rings[part.rings.start].clone()];
    let mut m = Builder { out, id: b.id };
    let room = |m: &Builder, vertices: usize| m.out.vertices.len() + vertices <= cap;
    let edge = |i: usize| (Vec2::from(ring[i]).extend(0.), (Vec2::from(ring[(i + 1) % ring.len()]) - Vec2::from(ring[i])).extend(0.));
    for &i in &b.shops {
        let (a, u) = edge(i);
        shopfront(&mut m, a, u, b, (i as u32, clear(a.truncate(), (a + u).truncate(), 1.5, 0.3, streets)), cap);
    }
    if let Some((ridge, half, rise)) = b.ridge {
        if b.eaves > 4. && b.style.roll(0) < 0.8 && room(&m, 20) {
            chimney(&mut m, ridge, half, b.eaves + rise, b.style.roll(1));
        }
    } else if b.style.top == Top::Flat && b.eaves > 6. {
        units(&mut m, plan, part, b, cap);
    }
    let floors = u32::from(b.floors);
    for &i in &b.balconies {
        let (a, u) = edge(i);
        if room(&m, 36 * (floors as usize - 1)) {
            m.balconies(a, u, floors, b.eaves / floors as f32);
        }
    }
}

/// Awnings over some of the shops, and the light their windows throw on the
/// pavement at night. A shop is two bays wide and every third an entrance
/// (`street_shop` in buildings_map.wgsl).
fn shopfront(m: &mut Builder, a: Vec3, u: Vec3, b: &Built, (wall, awnings): (u32, bool), cap: usize) {
    const AWNINGS: [[u8; 4]; 6] = [[84, 88, 88, 255], [128, 58, 50, 255], [62, 84, 70, 255], [198, 188, 166, 255], [66, 76, 96, 255], [172, 148, 112, 255]];
    let length = u.length();
    let along = u / length;
    let v = Vec3::Z.cross(along);
    let level = (b.eaves / f32::from(b.floors)).min(3.4) - 0.45;
    let bays = (length / 3.6).round().max(1.);
    let width = 2. * length / bays;
    for unit in (0..(bays / 2.).ceil() as u32).filter(|unit| unit % 3 != 2) {
        let roll = |k: u32| b.style.roll(64 + 7 * wall + 3 * unit + k);
        if !awnings || roll(0) > 0.35 || m.out.vertices.len() + 12 > cap { continue; }
        let from = unit as f32 * width;
        let [p, q] = [from + 0.3, (from + width).min(length) - 0.3].map(|d| a + along * d);
        let colour = AWNINGS[(roll(2) * AWNINGS.len() as f32) as usize % AWNINGS.len()];
        let [high, low] = [level + 0.1, level - 0.45].map(|h| Vec3::Z * h);
        let out = v * (0.9 + 0.5 * roll(1));
        let [front, back] = [p - out + low, q - out + low];
        // The cloth, its valance and the shade below.
        m.face(&[front, back, q + high, p + high], TRIM, colour);
        m.strip(front, back, 0.2, colour);
        m.face(&[p + high, q + high, back, front], TRIM, colour.map(|c| (u16::from(c) * 7 / 10) as u8));
    }
    if m.out.vertices.len() + 4 > cap { return; }
    let reach = 3.2;
    // Above the kerb. Drawn as light only.
    let ground = a + Vec3::Z * 0.16;
    let corners = [(ground - v * reach, 0, 255), (ground - v * reach + u, 127, 255), (ground + u, 127, 0), (ground, 0, 0)];
    m.fan(corners.into_iter().map(|(p, along, out)| Vertex {
        position: p.to_array(),
        wall: [length, reach].map(|s| (100. * s).round() as u16),
        normal: [0, 0, 127, along],
        colour: [255, 255, 255, out],
        id: SPILL << 20,
    }));
}

fn chimney(m: &mut Builder, [p, q]: [Vec2; 2], half: f32, ridge: f32, roll: f32) {
    let Some(along) = (q - p).try_normalize() else { return };
    let length = p.distance(q);
    // Clear of hipped ends.
    let at = p + along * (length * 0.5 + (length * 0.5 - half).max(0.) * (roll - 0.5)) + along.perp() * half * 0.28;
    m.block(at, along * 0.62, 0.5, ridge - half * 0.4, ridge + 0.55, [176, 160, 146, 255]);
}

/// Lift housings and air handling, clear of the parapet.
fn units(m: &mut Builder, plan: &Plan, part: &Part, b: &Built, cap: usize) {
    let (lo, hi) = (Vec2::from(part.min), Vec2::from(part.max));
    let area = (hi - lo).element_product();
    let count = match area { a if a < 90. => 0, a if a < 300. => 1, a if a < 900. => 2, _ => 4 };
    let rings = &plan.rings[part.rings.clone()];
    let ring = &plan.points[rings[0].clone()];
    let along = (0..ring.len()).map(|i| Vec2::from(ring[(i + 1) % ring.len()]) - Vec2::from(ring[i]))
        .max_by(|a, b| a.length_squared().total_cmp(&b.length_squared())).unwrap_or(Vec2::X).normalize_or(Vec2::X);
    let deck = b.style.height - PARAPET;
    for k in 0..count {
        if m.out.vertices.len() + 20 > cap {
            return;
        }
        let roll = |i: u32| b.style.roll(8 + 4 * k + i);
        let at = lo + (hi - lo) * (0.25 + 0.5 * Vec2::new(roll(0), roll(1)));
        let housing = k == 0 && b.floors >= 4;
        let size = if housing { Vec2::new(3.4, 2.8) } else { Vec2::new(1.3 + 1.2 * roll(2), 1.1 + 0.5 * roll(3)) };
        let clear = size.length() * 0.5 + 0.7;
        let inside = plan.distance(b.id, at.into()) == 0.;
        let free = rings.iter().all(|r| {
            let r = &plan.points[r.clone()];
            (0..r.len()).all(|i| segment_distance(at.into(), r[i], r[(i + 1) % r.len()]) > clear)
        });
        if inside && free {
            let (height, colour) = if housing { (2.4, opaque(b.style.walls)) } else { (1. + 0.5 * roll(3), PLANT) };
            m.block(at, along * size.x, size.y, deck, deck + height, colour);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::{tests::plan_of, CHUNKS};
    use super::*;

    fn mesh(plan: &Plan, cap: usize) -> (ChunkMesh, bool) {
        let mut out = ChunkMesh::default();
        let whole = mesh_chunk(plan, plan.parts[0].chunk as usize, cap, true, &mut earcut::Earcut::new(), &mut out);
        for t in out.indices.chunks_exact(3) {
            let [a, b, c] = [0, 1, 2].map(|k| out.vertices[t[k] as usize]);
            let [p, q, r] = [a, b, c].map(|v| Vec3::from(v.position));
            let n = Vec3::new(f32::from(a.normal[0]), f32::from(a.normal[1]), f32::from(a.normal[2])) / 127.;
            assert!((q - p).cross(r - p).normalize().dot(n) > 0.95, "{a:?} {b:?} {c:?}");
        }
        (out, whole)
    }

    #[test]
    fn a_gabled_house_keeps_its_peak_and_overhangs_its_walls() {
        let mut plan = plan_of(&[[0., 0.], [12., 0.], [12., 8.], [0., 8.]], 9.);
        plan.parts[0].design.roof = Roof::Gable;
        plan.parts[0].design.rise = 2.5;
        let (out, whole) = mesh(&plan, CHUNK_VERTICES);
        assert!(whole);
        let kind = |k: u32| out.vertices.iter().filter(move |v| (v.id >> 20) & 15 == k);
        // The chimney is trim: tiles peak at the mapped height.
        assert!((kind(TILES).map(|v| v.position[2]).fold(0., f32::max) - 9.).abs() < 1e-3);
        assert_eq!((kind(TILES).count(), kind(GABLE).count()), (8, 6));
        assert!(kind(TILES).any(|v| v.position[1] < -0.4) && kind(TILES).any(|v| v.position[1] > 8.4));
        assert!(kind(1).all(|v| v.position[2] <= 6.5));
        // From below, the boards run all the way out to the fascia
        // on both slopes at both ends.
        let soffits: Vec<_> = kind(TRIM).filter(|v| v.normal[2] < -1 && v.normal[1] != 0).collect();
        assert_eq!(soffits.len(), 16);
        for end in [-VERGE, 12. + VERGE] {
            assert_eq!(soffits.iter().filter(|v| (v.position[0] - end).abs() < 1e-4).count(), 4);
        }
        // The two short walls run on into the gables.
        assert_eq!(kind(1).filter(|v| v.id & UNDER_GABLE != 0).count(), 8);
    }

    #[test]
    fn mapped_orientation_and_mansard_rise_shape_the_roof() {
        let mut plan = plan_of(&[[0., 0.], [18., 0.], [18., 9.], [0., 9.]], 15.);
        plan.parts[0].design.roof = Roof::Gable;
        plan.parts[0].design.across = true;
        let [p, q] = ridged(&plan, &plan.parts[0]).unwrap()[0].0.ridge();
        assert!((p.x - q.x).abs() < 0.01 && (p.y - q.y).abs() > 8.);
        plan.parts[0].design.roof = Roof::Mansard;
        plan.parts[0].design.rise = 3.2;
        let (out, _) = mesh(&plan, CHUNK_VERTICES);
        let tiles = out.vertices.iter().filter(|v| (v.id >> 20) & 15 == TILES);
        assert!(tiles.clone().any(|v| (v.position[2] - 11.8).abs() < 0.01));
        assert!(tiles.clone().any(|v| (v.position[2] - 15.).abs() < 0.01 && v.normal[2] == 127));
        assert!(tiles.filter(|v| v.colour[3] == 0).all(|v| v.normal[2] < 80));
    }

    #[test]
    fn every_roof_slope_starts_at_its_own_walls_eaves_and_moves_with_them() {
        use crate::render::layers::buildings_mesh::{bounds, segment_distance, tests::plan_of_ring};
        let plans: [&[[f32; 2]]; 6] = [
            &[[0., 0.], [14., 0.], [14., 8.], [0., 8.]],
            // L, T and U.
            &[[0., 0.], [20., 0.], [20., 8.], [8., 8.], [8., 18.], [0., 18.]],
            &[[0., 0.], [20., 0.], [20., 8.], [13., 8.], [13., 15.], [6., 15.], [6., 8.], [0., 8.]],
            &[[0., 0.], [24., 0.], [24., 15.], [17., 15.], [17., 8.], [7., 8.], [7., 15.], [0., 15.]],
            // A shallow strip across part of the house's end, and past it.
            &[[0., 0.], [14., 0.], [14., 4.], [15.4, 4.], [15.4, 12.], [14., 12.], [14., 8.], [0., 8.]],
            // The main ridge ends in a cross wing, and a porch is elsewhere.
            &[[0., 0.], [16., 0.], [16., -3.], [23., -3.], [23., 11.], [16., 11.], [16., 8.], [6., 8.], [6., 9.4], [4., 9.4], [4., 8.], [0., 8.]],
        ];
        for (n, ring) in plans.into_iter().enumerate() {
            for roof in [Roof::Gable, Roof::Hip] {
                let mut plan = plan_of_ring(ring, 8.4);
                (plan.parts[0].min, plan.parts[0].max) = bounds(ring);
                plan.parts[0].design.roof = roof;
                let (out, _) = mesh(&plan, CHUNK_VERTICES);
                let kind = |k: u32| out.vertices.iter().filter(move |v| (v.id >> 20) & 15 == k);
                let eaves = out.vertices.iter().filter(|v| (v.id >> 20) & 15 < 5).map(|v| v.position[2]).fold(0., f32::max);
                let low: Vec<_> = kind(TILES).filter(|v| v.colour[3] == 0).collect();
                assert!(low.len() >= 4 && eaves > 4., "{n} {roof:?}: {} slopes, eaves {eaves}", low.len());
                for v in low {
                    let [x, y, z] = v.position;
                    assert!((eaves - 0.7..=eaves).contains(&z), "{n} {roof:?}: {z} under {eaves}");
                    // Over a wall, or where it runs on inside the house.
                    let away = (0..ring.len()).map(|i| segment_distance([x, y], ring[i], ring[(i + 1) % ring.len()])).fold(f32::MAX, f32::min);
                    assert!(away < 0.8 || plan.distance(0, [x, y]) == 0., "{n} {roof:?}: {away} m off the walls");
                }
                assert!(kind(TILES).all(|v| v.position[2] <= 8.401));
                // Walls and roof find the same shift in buildings.wgsl.
                assert!(out.vertices.iter().all(|v| v.id & 0xfffff == 0));
            }
        }
    }

    #[test]
    fn flat_roofs_get_a_parapet_and_full_chunks_drop_whole_buildings() {
        let mut plan = plan_of(&[[0., 0.], [20., 0.], [20., 14.], [0., 14.]], 12.);
        plan.parts[0].design.roof = Roof::Flat;
        let (out, _) = mesh(&plan, CHUNK_VERTICES);
        let deck: Vec<_> = out.vertices.iter().filter(|v| (v.id >> 20) & 15 == DECK).collect();
        assert_eq!(deck.len(), 4);
        assert!(deck.iter().all(|v| (v.position[2] - (12. - PARAPET)).abs() < 1e-3));
        let (none, whole) = mesh(&plan, 30);
        assert!(!whole && none.vertices.is_empty() && none.indices.is_empty());
    }

    #[test]
    fn shops_face_the_main_street_only() {
        let mut plan = plan_of(&[[0., 0.], [20., 0.], [20., 12.], [0., 12.]], 14.);
        plan.parts[0].design.usage = Use::Apartments;
        let spill = |plan: &Plan| mesh(plan, CHUNK_VERTICES).0.vertices.iter().filter(|v| (v.id >> 20) & 15 == SPILL).map(|v| v.position[1]).fold(f32::NAN, f32::min);
        assert!(spill(&plan).is_nan());
        plan.roads.push(crate::scenery::details::Road {
            line: vec![[-40., -9.], [60., -9.]], class: Class::Primary, width: 0., oneway: false,
            link: false, structure: false, roundabout: false, unpaved: false, covered: false, tunnel: false,
        });
        assert!((spill(&plan) + 3.2).abs() < 0.01);
        // Where shops are mapped, only near them. One off the street has its own window.
        plan.shops = vec![[500., 500.]; MAPPED];
        assert!(spill(&plan).is_nan());
        plan.shops[0] = [10., 6.];
        assert!((spill(&plan) + 3.2).abs() < 0.01);
        plan.parts[0].design.usage = Use::House;
        plan.roads.clear();
        plan.shops[0] = [10., 12.5];
        assert!(spill(&plan) > 0.);
    }

    #[test]
    fn walls_know_their_balconies_and_rails_their_size() {
        let mut plan = plan_of(&[[0., 0.], [20., 0.], [20., 5.], [0., 5.]], 12.);
        plan.parts[0].design.usage = Use::Apartments;
        plan.parts[0].design.roof = Roof::Flat;
        let mut seen = 0;
        for east in 0..20 {
            // The look follows the place.
            plan.parts[0].min[0] = 8. * east as f32;
            plan.parts[0].max[0] = plan.parts[0].min[0] + 20.;
            let (out, _) = mesh(&plan, CHUNK_VERTICES);
            let walls = out.vertices.iter().filter(|v| (v.id >> 20) & 15 == BALCONIES).count();
            let rails: Vec<_> = out.vertices.iter().filter(|v| (v.id >> 20) & 15 == TRIM && v.wall[1] == 80).collect();
            // The two long walls, three storeys each, three sides of a rail.
            assert!(matches!((walls, rails.len()), (0, 0) | (8, 72)), "{walls} {}", rails.len());
            assert!(rails.iter().all(|v| [99, 800].contains(&v.wall[0])));
            seen += walls;
        }
        assert!((8..160).contains(&seen));
    }

    #[test]
    fn balconies_never_reach_over_a_street_or_its_sidewalk() {
        // Two storeys of rails on the south side, by the street's distance.
        let south = |street: f32| (0..20).any(|east| {
            let mut plan = plan_of(&[[0., 0.], [20., 0.], [20., 5.], [0., 5.]], 12.);
            plan.parts[0].design.usage = Use::Apartments;
            plan.parts[0].design.roof = Roof::Flat;
            (plan.parts[0].min[0], plan.parts[0].max[0]) = (8. * east as f32, 8. * east as f32 + 20.);
            plan.roads.push(crate::scenery::details::Road {
                line: vec![[-200., street], [400., street]], class: Class::Residential, width: 6., oneway: false,
                link: false, structure: false, roundabout: false, unpaved: false, covered: false, tunnel: false,
            });
            mesh(&plan, CHUNK_VERTICES).0.vertices.iter().any(|v| v.wall[1] == 80 && v.position[1] < -0.5)
        });
        assert!(!south(-5.) && south(-9.));
    }

    #[test]
    fn a_real_tile_fits_the_budget_with_sound_geometry() {
        let tile = crate::scenery::TileId { z: 14, x: 8549, y: 5810 };
        let plan = Plan::decode(tile, include_bytes!("../../../scenery/testdata/14-8549-5810.pbf")).unwrap();
        let (mut out, mut plain, mut ec) = (ChunkMesh::default(), ChunkMesh::default(), earcut::Earcut::new());
        let mut total = (0, 0);
        for c in 0..CHUNKS * CHUNKS {
            mesh_chunk(&plan, c, CHUNK_VERTICES, false, &mut ec, &mut out);
            let far = out.vertices.len();
            assert!(mesh_chunk(&plan, c, CHUNK_VERTICES, true, &mut ec, &mut out));
            assert!(far <= out.vertices.len());
            super::super::mesh_chunk(&plan, c, CHUNK_VERTICES, &mut ec, &mut plain);
            total = (total.0 + out.vertices.len(), total.1 + plain.vertices.len());
            assert!(out.indices.iter().all(|&i| (i as usize) < out.vertices.len()));
            assert!(out.vertices.iter().all(|v| v.position.iter().all(|x| x.is_finite())));
        }
        assert!(total.0 < 5 * total.1, "{total:?}");
    }
}
