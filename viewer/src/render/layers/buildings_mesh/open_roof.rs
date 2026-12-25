//! Open roofs on posts: over the pumps of a filling station, a carport, a
//! market. The map calls them roofs, and they have no walls to draw.
use super::detail::Builder;
use super::map::{cap, TRIM};
use super::{roof, segment_distance, ChunkMesh, Part, Plan};
use crate::scenery::mvt::overture::{Height, Use};
use glam::Vec2;

/// Trucks fit under this one, metres.
const TALL: f32 = 4.9;
/// A roof this close to a fuel point covers its pumps, metres.
const PUMPS: f32 = 25.;
/// Roofs from here up stand on columns, lower ones on thin posts, metres.
const HIGH: f32 = 3.5;
/// Posts keep this far from the middle of a mapped road, metres.
const CLEAR: f32 = 1.8;

const FASCIA: [u8; 4] = [222, 224, 222, 255];
const SOFFIT: [u8; 4] = [206, 208, 206, 255];
const POST: [u8; 4] = [168, 172, 174, 255];

/// Makes `part` a canopy if the map says so. `size` in square metres,
/// `fuel`: mapped fuel points, local metres. OpenFreeMap has no name for a roof, but where the point
/// lies inside a plain rectangle, that is the canopy nine times out of ten.
/// The nearest building beside the point is as often a home.
pub fn raise(part: &mut Part, rings: &[&[[f32; 2]]], size: f32, fuel: &[[f32; 2]]) {
    let design = &mut part.design;
    if design.usage == Use::Unknown && design.height != Height::Mapped && part.min_height == 0. && rings.len() == 1
        && (30.0..=900.).contains(&size) && fuel.iter().any(|&p| super::winds(rings[0], p)) {
        let outline: Vec<Vec2> = rings[0].iter().map(|&p| p.into()).collect();
        if roof::tightest(&outline, f32::MAX).is_some_and(|b| b.0 >= 0.9) { design.usage = Use::Canopy; }
    }
    if design.usage != Use::Canopy { return; }
    let middle = (Vec2::from(part.min) + Vec2::from(part.max)) * 0.5;
    // Few heights are mapped. Those that are suggest these by size, and a
    // model's estimate or a count of storeys can only raise them.
    if design.height != Height::Mapped || design.floors > 0 {
        let typical = match size {
            _ if fuel.iter().any(|&p| middle.distance(p.into()) < PUMPS) => TALL,
            a if a < 40. => 2.8,
            a if a < 80. => 3.4,
            a if a < 1500. => TALL,
            _ => 8.,
        };
        part.height = if design.height == Height::Missing { typical } else { typical.max(part.height) };
    }
    if part.min_height == 0. {
        part.height = part.height.max(2.3);
        part.min_height = part.height - if part.height > 4. { 0.5 } else { 0.2 };
    }
}

/// Where the posts stand: rows under the roof's box, off the mapped roads.
fn posts(plan: &Plan, id: u32) -> Vec<Vec2> {
    let part = &plan.parts[id as usize];
    let outline: Vec<Vec2> = plan.points[plan.rings[part.rings.start].clone()].iter().map(|&p| p.into()).collect();
    let Some((_, [a, b, _, d])) = roof::tightest(&outline, f32::MAX) else { return vec![] };
    let (lo, hi) = (Vec2::from(part.min) - CLEAR, Vec2::from(part.max) + CLEAR);
    let roads: Vec<_> = plan.roads.iter().filter(|r| !r.structure).flat_map(|r| r.line.windows(2))
        .filter(|w| [0, 1].iter().all(|&k| w[0][k].min(w[1][k]) < hi[k] && w[0][k].max(w[1][k]) > lo[k])).collect();
    // Rows `inset` from the edges, or one in the middle when that leaves
    // them closer than `least`.
    let rows = |inset: f32, gap: f32, least: f32| -> Vec<Vec2> {
        let row = |length: f32| {
            let span = length - 2. * inset;
            let n = if span < least { 0 } else { ((span / gap).ceil() as usize).clamp(1, 9) };
            (0..=n).map(move |i| if n == 0 { 0.5 } else { (inset + span * i as f32 / n as f32) / length })
        };
        row(a.distance(b)).flat_map(|x| row(a.distance(d)).map(move |y| a + (b - a) * x + (d - a) * y))
            .filter(|&p| plan.distance(id, p.into()) == 0. && roads.iter().all(|w| segment_distance(p.into(), w[0], w[1]) > CLEAR))
            .collect()
    };
    if part.min_height < HIGH { return rows(0.4, 4.5, 1.2); }
    // A tall roof overhangs its posts, unless a lane takes their place.
    let within = rows(2.5, 9., 3.5);
    if within.len() > 1 { within } else { rows(0.4, 9., 1.2) }
}

/// `deck`: material and colour of the top. Posts are too thin to see far off.
pub fn mesh(plan: &Plan, id: u32, deck: (u32, [u8; 4]), near: bool, earcut: &mut earcut::Earcut<f32>, out: &mut ChunkMesh) {
    let part = &plan.parts[id as usize];
    let rings: Vec<&[[f32; 2]]> = plan.rings[part.rings.clone()].iter().map(|r| &plan.points[r.clone()]).collect();
    let mut m = Builder { out, id };
    cap(&mut m, &rings, part.height, deck.0, deck.1, earcut);
    cap(&mut m, &rings, -part.min_height, TRIM, SOFFIT, earcut);
    for ring in &rings {
        for (i, &a) in ring.iter().enumerate() {
            let edge = [a, ring[(i + 1) % ring.len()]].map(|p| Vec2::from(p).extend(part.height));
            m.strip(edge[0], edge[1], part.height - part.min_height, FASCIA);
        }
    }
    if !near { return; }
    let width = if part.min_height < HIGH { 0.14 } else { 0.35 };
    for at in posts(plan, id) {
        m.block(at, Vec2::X * width, width, 0., part.min_height, POST);
    }
}

#[cfg(test)]
mod tests {
    use super::super::{area, bounds, map, mesh_chunk, tests::plan_of, CHUNK_VERTICES};
    use super::*;
    use crate::scenery::details::{Class, Road};

    const PLAIN: [[f32; 2]; 4] = [[0., 0.], [18., 0.], [18., 9.], [0., 9.]];

    fn raised(ring: &[[f32; 2]], usage: Use, height: Height, fuel: [f32; 2]) -> Part {
        let mut part = plan_of(&PLAIN, 5.).parts[0].clone();
        (part.min, part.max) = bounds(ring);
        (part.design.usage, part.design.height) = (usage, height);
        raise(&mut part, &[ring], area(ring) as f32, &[fuel]);
        part
    }

    #[test]
    fn a_plain_box_around_a_fuel_point_is_a_canopy_and_a_shop_is_not() {
        let part = raised(&PLAIN, Use::Unknown, Height::Missing, [9., 4.]);
        assert!(part.canopy() && part.height == TALL && (part.min_height - 4.4).abs() < 1e-4);
        let shop = [[0., 0.], [18., 0.], [18., 9.], [9., 9.], [9., 20.], [0., 20.]];
        for (ring, usage, height, fuel) in [
            (&shop[..], Use::Unknown, Height::Missing, [4., 4.]),
            (&PLAIN[..], Use::Unknown, Height::Mapped, [9., 4.]),
            (&PLAIN[..], Use::Commercial, Height::Missing, [9., 4.]),
            (&PLAIN[..], Use::Unknown, Height::Missing, [9., -4.]),
        ] {
            let part = raised(ring, usage, height, fuel);
            assert!(!part.canopy() && part.min_height == 0. && part.height == 5.);
        }
    }

    #[test]
    fn a_mapped_roof_is_as_high_as_its_size_unless_it_covers_pumps() {
        let car = [[0., 0.], [6., 0.], [6., 5.], [0., 5.]];
        let far = [200., 0.];
        assert_eq!(raised(&car, Use::Canopy, Height::Missing, far).height, 2.8);
        assert_eq!(raised(&car, Use::Canopy, Height::Missing, [14., 0.]).height, TALL);
        assert_eq!(raised(&PLAIN, Use::Canopy, Height::Missing, far).height, TALL);
        // plan_of gives 5 m: a mapped height wins, an estimate only raises.
        assert_eq!(raised(&car, Use::Canopy, Height::Mapped, far).height, 5.);
        assert_eq!(raised(&car, Use::Canopy, Height::Estimated, far).height, 5.);
    }

    #[test]
    fn both_views_draw_a_slab_on_posts_that_leave_the_road_free() {
        let mut plan = plan_of(&PLAIN, 5.);
        plan.parts[0].design.usage = Use::Canopy;
        plan.parts[0].min_height = 4.5;
        let mut earcut = earcut::Earcut::new();
        let feet = |plan: &Plan, out: &ChunkMesh| {
            assert!(out.vertices.iter().all(|v| [0., 4.5, 5.].contains(&v.position[2]) && v.id & 0xfffff == 0));
            assert!(out.vertices.iter().any(|v| v.position[2] == 4.5 && v.normal[2] < -120), "seen from below");
            let feet: Vec<_> = out.vertices.iter().filter(|v| v.position[2] == 0.).map(|v| [v.position[0], v.position[1]]).collect();
            assert!(feet.iter().all(|&p| plan.distance(0, p) == 0.));
            feet
        };
        let chunk = usize::from(plan.parts[0].chunk);
        let views = |plan: &Plan, earcut: &mut earcut::Earcut<f32>| {
            let (mut a, mut b) = (ChunkMesh::default(), ChunkMesh::default());
            assert!(mesh_chunk(plan, chunk, CHUNK_VERTICES, earcut, &mut a) && map::mesh_chunk(plan, chunk, CHUNK_VERTICES, true, earcut, &mut b));
            let (a, b) = (feet(plan, &a), feet(plan, &b));
            assert_eq!(a, b);
            a
        };
        let all = views(&plan, &mut earcut);
        assert_eq!(all.len(), 2 * 4 * posts(&plan, 0).len());
        plan.roads.push(Road {
            line: vec![[posts(&plan, 0)[0].x, -20.], [posts(&plan, 0)[0].x, 30.]], class: Class::Service, width: 0., oneway: false,
            link: false, structure: false, roundabout: false, unpaved: false, covered: false, tunnel: false,
        });
        let fewer = views(&plan, &mut earcut);
        assert!(!fewer.is_empty() && fewer.len() < all.len());
        // A lane down the middle of a narrow one sends them to the edges.
        let mut narrow = plan_of(&[[0., 0.], [9., 0.], [9., 6.], [0., 6.]], 5.);
        (narrow.parts[0].design.usage, narrow.parts[0].min_height) = (Use::Canopy, 4.5);
        assert_eq!(posts(&narrow, 0).iter().map(|p| p.y).collect::<Vec<_>>(), [3., 3.]);
        narrow.roads.push(Road { line: vec![[-20., 3.], [30., 3.]], ..plan.roads[0].clone() });
        assert!(posts(&narrow, 0).len() == 4 && posts(&narrow, 0).iter().all(|p| (p.y - 3.).abs() > 2.5));
        // A full chunk drops it whole.
        let mut out = ChunkMesh::default();
        assert!(!mesh_chunk(&plan, chunk, 40, &mut earcut, &mut out) && out.vertices.is_empty() && out.indices.is_empty());
    }
}
