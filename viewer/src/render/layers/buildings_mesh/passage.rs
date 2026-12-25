//! Roads through buildings. Where the map takes a road through a tunnel no
//! longer than the building above it, the building stands and its walls open
//! for the road. A tunnel that runs on below the town leaves them whole.
use super::detail::Builder;
use super::{map::TRIM, segment_distance, ChunkMesh, Plan, Vertex};
use crate::render::layers::street_map::network;
use crate::scenery::details::Class;
use glam::{Vec2, Vec3};

/// The tunnel ends so near the walls, metres.
const PORTAL: f32 = 15.;
/// Between the road and the sides.
const VERGE: f32 = 0.8;
/// Room above the road. A tunnel with a lining of its own (bridges/tunnel.rs)
/// needs more, and no sides.
const CLEAR: f32 = 5.;
const LINED: (f32, f32) = (60., 6.6);
/// The least there can be under one storey.
const LEAST: f32 = 3.8;
const SIDES: [u8; 4] = [150, 148, 143, 255];
const CEILING: [u8; 4] = [112, 111, 108, 255];

#[derive(Clone, Debug)]
pub struct Passage {
    pub part: u32,
    line: Vec<Vec2>,
    half: f32,
    clear: f32,
    lined: bool,
}

impl Passage {
    /// Within it, or `off` metres beside it.
    pub fn near(&self, p: [f32; 2], off: f32) -> bool {
        self.line.windows(2).any(|w| segment_distance(p, w[0].into(), w[1].into()) < self.half + off)
    }
}

pub fn find(plan: &Plan) -> Vec<Passage> {
    let mut out: Vec<Passage> = vec![];
    for r in plan.roads.iter().filter(|r| (r.tunnel || r.covered) && r.class >= Class::Service && r.line.len() > 1) {
        let line: Vec<Vec2> = r.line.iter().map(|&p| p.into()).collect();
        let length: f32 = line.windows(2).map(|w| w[0].distance(w[1])).sum();
        let lined = length >= LINED.0;
        let mut seen: Vec<u32> = vec![];
        for w in line.windows(2) {
            let steps = (w[0].distance(w[1]) / 4.).ceil().max(1.);
            for i in 0..steps as u32 {
                let p = w[0].lerp(w[1], (i as f32 + 0.5) / steps).to_array();
                plan.near(p, 0., |id| if !seen.contains(&id) && plan.inside(id, p) { seen.push(id); });
            }
        }
        for part in seen {
            let p = &plan.parts[part as usize];
            let clear = if lined { LINED.1 } else { CLEAR }.min(p.height - 1.);
            if p.min_height > 0. || p.canopy() || clear < LEAST { continue; }
            let mut line = line.clone();
            let mut emerges = || {
                line.reverse();
                let [a, b] = [line[line.len() - 2], line[line.len() - 1]];
                if !plan.inside(part, b.into()) { return plan.distance(part, b.into()) < PORTAL; }
                // The map may end the tunnel short of the outline.
                let along = (b - a).normalize_or_zero();
                let out = (1..=2 * PORTAL as i32).map(|m| b + along * m as f32).find(|&p| !plan.inside(part, p.into()));
                line.extend(out.map(|p| p + along));
                out.is_some()
            };
            if !emerges() || !emerges() { continue; }
            out.push(Passage { part, line, half: network::half(r) + VERGE, clear, lined });
        }
    }
    out
}

/// Where segments a–b and c–d cross, as shares of both.
fn crossing(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> Option<(f32, f32)> {
    let (u, v) = (b - a, d - c);
    let det = u.perp_dot(v);
    let (s, t) = ((c - a).perp_dot(v) / det, (c - a).perp_dot(u) / det);
    (det.abs() > 1e-4 && (0. ..=1.).contains(&s) && (0. ..=1.).contains(&t)).then_some((s, t))
}

/// Opens the walls of building `id`, four vertices each from `from` on, and
/// lines what the road runs through.
pub fn open(plan: &Plan, id: u32, from: (usize, usize), out: &mut ChunkMesh) {
    let ours = || plan.passages.iter().filter(move |p| p.part == id);
    if ours().next().is_none() { return; }
    let walls: Vec<[Vertex; 4]> = out.vertices[from.0..].chunks_exact(4).map(|w| [w[0], w[1], w[2], w[3]]).collect();
    out.vertices.truncate(from.0);
    out.indices.truncate(from.1);
    for wall in walls {
        let [a, b] = [0, 1].map(|k| Vec2::new(wall[k].position[0], wall[k].position[1]));
        let (length, top) = (a.distance(b), wall[2].position[2]);
        // From, to and height of the openings along it.
        let mut gaps: Vec<(f32, f32, f32)> = ours().flat_map(|p| p.line.windows(2).filter_map(move |w| {
            let (at, _) = crossing(a, b, w[0], w[1])?;
            let slant = ((b - a) / length).perp_dot((w[1] - w[0]).normalize_or_zero()).abs().max(0.35);
            let wide = p.half / slant / length;
            Some(((at - wide).max(0.), (at + wide).min(1.), p.clear))
        })).collect();
        gaps.sort_by(|p, q| p.0.total_cmp(&q.0));
        // The same wall between two shares of its length, from `low` up: its
        // windows stay where they were.
        let mut piece = |s: f32, t: f32, low: f32| {
            if (t - s) * length < 0.05 || low >= top { return; }
            let base = out.vertices.len() as u32;
            let across = |v: &Vertex, share: f32| (f32::from(v.normal[3]) * share).round() as i8;
            for (share, h) in [(s, low), (t, low), (t, top), (s, top)] {
                let at = a.lerp(b, share);
                let mut v = Vertex { position: [at.x, at.y, h], ..wall[1] };
                v.normal[3] = across(&wall[1], share);
                v.colour[3] = (255. * h / top).round() as u8;
                out.vertices.push(v);
            }
            out.indices.extend([0, 1, 2, 0, 2, 3].map(|k| base + k));
        };
        let mut done = 0.;
        for (s, t, clear) in gaps {
            piece(done, s, 0.);
            piece(s.max(done), t, clear);
            done = t.max(done);
        }
        piece(done, 1., 0.);
    }
    let rings: Vec<&[[f32; 2]]> = plan.rings[plan.parts[id as usize].rings.clone()].iter().map(|r| &plan.points[r.clone()]).collect();
    let mut m = Builder { out, id };
    for p in ours().filter(|p| !p.lined) {
        for w in p.line.windows(2) {
            // The stretches inside.
            let mut cuts = vec![0., 1.];
            for ring in &rings {
                cuts.extend((0..ring.len()).filter_map(|i| crossing(ring[i].into(), ring[(i + 1) % ring.len()].into(), w[0], w[1])).map(|c| c.1));
            }
            cuts.sort_by(f32::total_cmp);
            for c in cuts.windows(2) {
                let [from, to] = [c[0], c[1]].map(|t| w[0].lerp(w[1], t));
                if from.distance(to) < 0.1 || !plan.inside(id, ((from + to) * 0.5).into()) { continue; }
                let side = (to - from).normalize().perp() * p.half;
                let [a, b, c, d] = [from + side, to + side, to - side, from - side].map(|p| p.extend(0.));
                let up = Vec3::Z * p.clear;
                m.face(&[a, b, b + up, a + up], TRIM, SIDES);
                m.face(&[c, d, d + up, c + up], TRIM, SIDES);
                m.face(&[a + up, b + up, c + up, d + up], TRIM, CEILING);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::{map, mesh_chunk, tests::plan_of, CHUNK_VERTICES};
    use super::*;
    use crate::scenery::details::Road;

    /// A block 40 m wide and 20 m deep with a tunnel straight through it.
    fn plan(from: f32, to: f32, tunnel: bool) -> Plan {
        let mut plan = plan_of(&[[0., 0.], [40., 0.], [40., 20.], [0., 20.]], 12.);
        plan.index();
        plan.roads.push(Road {
            line: vec![[20., from], [20., to]], class: Class::Secondary, width: 6.4, oneway: false,
            link: false, structure: tunnel, roundabout: false, unpaved: false, covered: false, tunnel,
        });
        plan.passages = find(&plan);
        plan
    }

    #[test]
    fn only_a_tunnel_as_short_as_the_building_is_a_passage() {
        assert_eq!(plan(-2., 22., true).passages.len(), 1);
        assert!(plan(-2., 22., false).passages.is_empty());
        assert!(plan(-200., 220., true).passages.is_empty());
        assert!(plan(-60., -30., true).passages.is_empty());
        // One that ends short of the walls still opens both.
        let short = plan(6., 12., true).passages.remove(0).line;
        assert!(short[0].y < 0. && short[short.len() - 1].y > 20., "{short:?}");
        // Elsewhere the building gives way like any other.
        let plan = plan(-2., 22., true);
        assert!(plan.passes(0, [22., 10.], 0.) && !plan.passes(0, [32., 10.], 3.));
    }

    #[test]
    fn walls_open_for_the_road_in_both_views_and_stand_beside_it() {
        let plan = plan(-2., 22., true);
        let chunk = plan.parts[0].chunk as usize;
        let mut earcut = earcut::Earcut::new();
        for view in 0..2 {
            let mut out = ChunkMesh::default();
            if view == 0 { mesh_chunk(&plan, chunk, CHUNK_VERTICES, &mut earcut, &mut out); } else { map::mesh_chunk(&plan, chunk, CHUNK_VERTICES, true, &mut earcut, &mut out); }
            // Upright triangles across the line y = 0 at eye level.
            let hit = |x: f32, z: f32| out.indices.chunks_exact(3).any(|t| {
                let [a, b, c] = [0, 1, 2].map(|k| Vec3::from(out.vertices[t[k] as usize].position));
                if [a, b, c].iter().any(|p| p.y.abs() > 0.01) { return false; }
                let p = Vec2::new(x, z);
                let [a, b, c] = [a, b, c].map(|p| Vec2::new(p.x, p.z));
                let s = [(b - a).perp_dot(p - a), (c - b).perp_dot(p - b), (a - c).perp_dot(p - c)];
                s.iter().all(|v| *v >= 0.) || s.iter().all(|v| *v <= 0.)
            });
            assert!(!hit(20., 1.5) && !hit(16.5, 1.5) && !hit(23.5, 4.5), "view {view}");
            assert!(hit(20., 6.) && hit(10., 1.5) && hit(30., 1.5) && hit(15.5, 1.5), "view {view}");
            for t in out.indices.chunks_exact(3) {
                let [a, b, c] = [0, 1, 2].map(|k| out.vertices[t[k] as usize]);
                let [p, q, r] = [a, b, c].map(|v| Vec3::from(v.position));
                let n = Vec3::new(f32::from(a.normal[0]), f32::from(a.normal[1]), f32::from(a.normal[2])) / 127.;
                assert!((q - p).cross(r - p).normalize().dot(n) > 0.9, "view {view}: {p} {q} {r} {n}");
            }
        }
    }
}
