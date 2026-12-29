//! Avalanche galleries. A gallery in a tunnel shares the tunnel's roof.
//! On a surface road or bridge the roof stands on its own supports.
mod shelters;

use crate::index::{cross, Index};
use crate::tags;
use map_core::{geom, Bore, Deck, Feature, Ground, Inputs, Road, Roads, Structure, Terrain, P};
use std::collections::HashMap;

/// Which side of a road, looking along its line.
#[derive(Clone, Copy)]
enum Opening {
    Mapped(f64),
    Downhill,
}

fn feature<'a>(inputs: &'a Inputs, road: &Road) -> Option<&'a Feature> {
    let features = &inputs.features;
    Some(&features[features.binary_search_by_key(&road.id, |f| f.id).ok()?])
}

fn opening(inputs: &Inputs, road: &Road) -> Option<Opening> {
    let f = feature(inputs, road)?;
    if !matches!(f.tag("tunnel"), Some("avalanche_protector" | "yes" | "true" | "1")) { return None; }
    side(inputs, f)
}

fn side(inputs: &Inputs, f: &Feature) -> Option<Opening> {
    if f.is("location", "underground") { return None; }
    // Some galleries use tunnel=yes with the explicit open side. A
    // negative layer, covered=yes or a name on its own says nothing.
    let side = match (f.tag("avalanche_protector:left"), f.tag("avalanche_protector:right")) {
        (Some("open"), None | Some("no" | "closed")) => 1.,
        (None | Some("no" | "closed"), Some("open")) => -1.,
        (None, None) if f.is("tunnel", "avalanche_protector") => return Some(Opening::Downhill),
        _ => return None,
    };
    // The tags refer to the OSM way, before the graph turned one-way roads.
    let reverse = tags::section(&f.tags, inputs.country)?.reverse;
    Some(Opening::Mapped(if reverse { -side } else { side }))
}

/// A gallery can continue over a local street on a bridge. A mapped
/// opening describes the roof. Require the opposite carriageway to be a
/// matching bridge crossing the very same street before raising the road.
pub(crate) fn bridges(inputs: &Inputs, roads: &mut [Road]) {
    fn crosses(a: &Road, b: &Road) -> bool {
        a.line.windows(2).any(|u| b.line.windows(2).any(|v| cross([u[0], u[1]], [v[0], v[1]]).is_some()))
    }
    let mut changes = vec![];
    for (i, road) in roads.iter().enumerate() {
        if !road.oneway || !matches!(road.class.as_str(), "motorway" | "trunk")
            || !matches!(road.structure, Structure::Ground | Structure::Tunnel)
            || !matches!(opening(inputs, road), Some(Opening::Mapped(_))) { continue; }
        let m = inputs.frame.metre(road.line[0]);
        if geom::length(&road.line) > 60. * m { continue; }
        let last = |r: &Road| r.line[r.line.len() - 1];
        let along = (last(road) - road.line[0]).normalize_or_zero();
        for peer in roads.iter().filter(|r| r.structure == Structure::Bridge && r.oneway && r.class == road.class) {
            let opposite = (last(peer) - peer.line[0]).normalize_or_zero();
            if along.dot(opposite) > -0.97 || road.line[0].distance(last(peer)) > 22. * m
                || last(road).distance(peer.line[0]) > 22. * m { continue; }
            if roads.iter().any(|r| r.structure == Structure::Ground && r.class != road.class
                && r.layer < peer.layer && crosses(road, r) && crosses(peer, r)) {
                changes.push((i, peer.layer));
                break;
            }
        }
    }
    for (i, layer) in changes {
        roads[i].structure = Structure::Bridge;
        roads[i].layer = layer;
    }
}

/// A continuous roof over a surface road or bridge. The sections run
/// along the road in order, before clipping to individual render tiles.
#[derive(Clone, Debug, PartialEq)]
pub struct Shelter {
    /// Index into `Roads::roads`.
    pub road: usize,
    /// Whether the columns are to the left looking along the road.
    pub open_left: bool,
    pub sections: Vec<ShelterSection>,
}

/// Support centrelines in unit coordinates, allowing up to 0.40 m
/// across each support. All three heights are absolute, in metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShelterSection {
    /// Distance along `Road::line` in the unit's frame.
    pub station: f64,
    pub open: P,
    pub wall: P,
    /// Start the columns and solid wall here, including on a bridge.
    pub open_z: f64,
    pub wall_z: f64,
    /// Underside of the roof. The slab adds `Bore::COVER` above it.
    pub ceiling: f64,
}

/// Open tunnel sides and free-standing roofs for one unit.
#[derive(Default)]
pub struct Galleries {
    // A deck's first road identifies it within its unit. Only index
    // decks containing a mapped gallery, so ordinary tunnels cost one lookup.
    cells: HashMap<(usize, i32, i32), Vec<(usize, f64)>>,
    shelters: Vec<Shelter>,
}

fn cell(p: P) -> (i32, i32) {
    ((p.x / 24.).floor() as i32, (p.y / 24.).floor() as i32)
}

impl Galleries {
    /// Build once for a unit, after fitting its road and ground heights.
    pub fn new(inputs: &Inputs, roads: &Roads, ground: &Ground) -> Self {
        let mut out = Self { shelters: shelters::build(inputs, roads, ground), ..Self::default() };
        let mut bores = None;
        for deck in roads.decks.iter().filter(|d| d.structure == Structure::Tunnel) {
            let sides: Vec<_> = deck.roads.iter().map(|&i| opening(inputs, &roads.roads[i])).collect();
            if sides.iter().all(Option::is_none) { continue; }
            let neighbours = bores.get_or_insert_with(|| Index::new(roads.decks.iter().map(|d| {
                if d.structure == Structure::Tunnel { &d.line[..] } else { &[] }
            })));
            let rim = geom::Rows::new(&deck.outline);
            let mut i = 0;
            for (&r, opening) in deck.roads.iter().zip(sides) {
                let road = &roads.roads[r];
                // The deck only subdivides the roads' segments, but may
                // follow any of them backwards, even in a mixed chain.
                let forward = deck.line[i].distance(road.line[0]) < 1e-5;
                let reach = road.width / 2. + road.left.sidewalk.max(road.right.sidewalk).max(1.) + 2.;
                let mut left = geom::length(&road.line);
                while left > 1e-6 && i + 1 < deck.line.len() {
                    let (a, b) = (deck.line[i], deck.line[i + 1]);
                    let p = (a + b) * 0.5;
                    let normal = (b - a).normalize_or_zero().perp();
                    let sign = opening.and_then(|side| {
                        let sign = match side {
                            Opening::Mapped(s) => if forward { s } else { -s },
                            Opening::Downhill => downhill(ground, p, normal)?,
                        };
                        // Use the actual rim. Two bores can have their
                        // walks narrowed where they share a divider.
                        let outward = normal * sign;
                        let ray = [p, p + outward * reach];
                        let t = rim.edges(geom::bounds(&ray))
                            .filter_map(|edge| cross(ray, edge).map(|v| v.0)).reduce(f64::min)?;
                        let wall = p.lerp(ray[1], t);
                        let h = (deck.heights[i] + deck.heights[i + 1]) * 0.5;
                        if !exposed(&inputs.terrain, ground, deck.bore, h, wall, outward) { return None; }
                        let outside = [wall, wall + outward * 12.];
                        (!blocked(roads, neighbours, deck, h, outside)).then_some(sign)
                    }).unwrap_or(0.);
                    // Keep closed neighbours in the index too. Otherwise
                    // an opening would extend past the end of its way.
                    let (lo, hi) = (cell(a.min(b) - reach), cell(a.max(b) + reach));
                    for x in lo.0..=hi.0 {
                        for y in lo.1..=hi.1 { out.cells.entry((deck.roads[0], x, y)).or_default().push((i, sign)); }
                    }
                    left -= a.distance(b);
                    i += 1;
                }
            }
        }
        out.cells.retain(|_, segments| segments.iter().any(|&(_, sign)| sign != 0.));
        out
    }

    /// Roofs that need their own slab. Tunnel decks never appear here.
    pub fn shelters(&self) -> &[Shelter] {
        &self.shelters
    }

    /// Whether the side edge with midpoint `p` in this unit should admit daylight.
    pub fn open(&self, deck: &Deck, p: P) -> bool {
        if deck.structure != Structure::Tunnel { return false; }
        let Some(&key) = deck.roads.first() else { return false };
        let (x, y) = cell(p);
        let Some(near) = self.cells.get(&(key, x, y)) else { return false };
        let (mut opening, mut wall) = (f64::INFINITY, f64::INFINITY);
        for &(i, sign) in near {
            let (a, b) = (deck.line[i], deck.line[i + 1]);
            let d = b - a;
            let t = (p - a).dot(d) / d.length_squared();
            let dist = p.distance_squared(a + d * t.clamp(0., 1.));
            if d.perp_dot(p - a) * sign > 0. && (i > 0 || t >= 0.) && (i + 2 < deck.line.len() || t <= 1.) {
                opening = opening.min(dist);
            } else {
                wall = wall.min(dist);
            }
        }
        // At a joint roundoff can put either segment a little closer.
        // Keep the wall on a tie, whichever way the deck runs.
        opening + 1e-9 < wall
    }
}

/// A ground triangle can carry the roof out over the cliff. Look about
/// one cell beyond the rim for 1.5 m of daylight. If only the finer
/// terrain sees the drop, the ground must catch up in the next cell.
fn exposed(terrain: &Terrain, ground: &Ground, bore: Bore, h: f64, wall: P, outward: P) -> bool {
    if terrain.at(wall).is_none() { return false; }
    let limit = h + bore.low - 1.5;
    if ground.at(wall) <= limit { return true; }
    let [a, b, c] = [4., 8., 12.].map(|d| wall + outward * d);
    let (Some(near), Some(far)) = (terrain.at(a), terrain.at(b)) else { return false };
    let falling = |x: f64, y: f64| x < h + bore.depth() && x.min(y) <= limit;
    falling(ground.at(a), ground.at(b)) || falling(near, far) && ground.at(c) <= limit
}

/// A parallel bore can sit on the downhill side. Leave its divider
/// intact where the two cross sections overlap in height.
fn blocked(roads: &Roads, neighbours: &Index, deck: &Deck, h: f64, outside: [P; 2]) -> bool {
    for (k, j) in neighbours.segments(geom::bounds(&outside)) {
        let other = &roads.decks[k];
        if std::ptr::eq(other, deck) { continue; }
        let line = [other.line[j], other.line[j + 1]];
        if let Some((_, u)) = cross(outside, line) {
            let z = other.heights[j] + u * (other.heights[j + 1] - other.heights[j]);
            if z < h + deck.bore.depth() && h < z + other.bore.depth() { return true; }
        }
    }
    false
}

/// Look beyond the roof and road shoulders. A weak crossfall or a
/// different low side farther out is too little to choose a wall.
fn downhill(ground: &Ground, p: P, normal: P) -> Option<f64> {
    let fall = |d| ground.at(p - normal * d) - ground.at(p + normal * d);
    let (near, far) = (fall(16.), fall(32.));
    (near.abs() >= 2. && far.abs() >= 3. && near.signum() == far.signum()).then_some(near.signum())
}

#[cfg(test)]
mod shelter_tests;

#[cfg(test)]
mod tests {
    use super::*;
    use map_core::{fixture, Evidence, Feature, Geometry, Id, Kind};

    const GALLERY: &str = "tunnel=avalanche_protector covered=yes layer=-1";
    const TUNNEL: &str = "tunnel=yes covered=yes layer=-1";

    pub(super) fn plan(ways: &[(&str, &[[i32; 2]])]) -> Inputs {
        let mut inputs = fixture::town();
        inputs.features = ways.iter().enumerate().map(|(i, &(tags, line))| {
            let nodes = line.iter().map(|&[x, y]| ((x + 500) as u64 * 1000 + (y + 500) as u64, P::new(x.into(), y.into())));
            Feature {
                id: Id::new(Kind::OsmWay, i as u64), source: 0, evidence: Evidence::Mapped,
                geometry: Geometry::Line(nodes.collect()),
                tags: format!("highway=motorway lanes=2 {tags}").split_whitespace().map(|s| s.split_once('=').unwrap())
                    .map(|(k, v)| (k.into(), v.into())).collect(),
            }
        }).collect();
        inputs
    }

    /// Straight roads at 400 m, on a hillside with the given crossfall.
    /// Fix the deck level so these tests are independent of grade fitting.
    pub(super) fn site(ways: &[(&str, i32, i32, i32)], slope: f64) -> (Inputs, Roads, Ground) {
        let lines: Vec<_> = ways.iter().map(|&(_, a, b, y)| [[a, y], [b, y]]).collect();
        let inputs = plan(&ways.iter().zip(&lines).map(|(w, l)| (w.0, &l[..])).collect::<Vec<_>>());
        let (mut roads, mut ground) = crate::build(&inputs);
        for deck in &mut roads.decks { deck.heights.fill(400.); }
        for i in 0..ground.heights.len() { ground.heights[i] = 400. + slope * ground.node(i).y; }
        (inputs, roads, ground)
    }

    fn sides(g: &Galleries, d: &Deck, x: f64, y: f64) -> [bool; 2] {
        [5., -5.].map(|offset| g.open(d, P::new(x, y + offset)))
    }

    #[test]
    fn mapped_sides_follow_the_way_even_when_the_graph_reverses_it() {
        for (tag, expected) in [
            ("avalanche_protector:left=open", [true, false]),
            ("avalanche_protector:right=open", [false, true]),
            ("avalanche_protector:left=open oneway=-1", [true, false]),
            ("avalanche_protector:right=open avalanche_protector:left=no lanes:backward=2", [false, true]),
            ("avalanche_protector:left=open avalanche_protector:right=open", [false, false]),
        ] {
            let (inputs, roads, ground) = site(&[(&format!("{GALLERY} {tag}"), -60, 60, 0)], 0.);
            let g = Galleries::new(&inputs, &roads, &ground);
            assert_eq!(sides(&g, &roads.decks[0], 0., 0.), expected, "{tag}");
        }
    }

    #[test]
    fn a_reversed_gallery_way_does_not_open_the_rest_of_its_bore() {
        let middle = format!("{GALLERY} avalanche_protector:left=open");
        let (inputs, roads, ground) = site(&[(TUNNEL, -60, -12, 0), (&middle, 12, -12, 0), (TUNNEL, 12, 60, 0)], 0.);
        assert_eq!(roads.decks.len(), 1);
        let g = Galleries::new(&inputs, &roads, &ground);
        for x in [-12.1, -12., -11.9, 0., 11.9, 12., 12.1] {
            assert_eq!(sides(&g, &roads.decks[0], x, 0.), [false, x.abs() < 12.], "{x}");
        }
    }

    #[test]
    fn opposite_side_tags_meet_at_a_solid_joint() {
        let left = format!("{GALLERY} avalanche_protector:left=open");
        let right = format!("{GALLERY} avalanche_protector:right=open");
        let (inputs, roads, ground) = site(&[(&left, -60, 0, 0), (&right, 0, 60, 0)], 0.);
        assert_eq!(roads.decks.len(), 1);
        let g = Galleries::new(&inputs, &roads, &ground);
        for x in [-0.001, 0., 0.001] {
            assert_eq!(sides(&g, &roads.decks[0], x, 0.), [x < 0., x > 0.]);
        }
    }

    #[test]
    fn an_explicit_open_side_can_mark_a_gallery_on_tunnel_yes() {
        let marked = format!("{TUNNEL} avalanche_protector:right=open");
        let (inputs, roads, ground) = site(&[(&marked, -40, 40, 0)], 0.);
        let g = Galleries::new(&inputs, &roads, &ground);
        let d = &roads.decks[0];
        assert_eq!(sides(&g, d, 0., 0.), [false, true]);
        assert_eq!(sides(&g, d, 41., 0.), [false; 2]);
        assert_eq!(sides(&Galleries::default(), d, 0., 0.), [false; 2]);
        assert!(g.shelters().is_empty());
        assert!(Galleries::default().shelters().is_empty());
    }

    #[test]
    fn only_an_exposed_valley_side_opens() {
        let (inputs, roads, mut ground) = site(&[(GALLERY, -80, 80, 0)], 0.35);
        let deck = &roads.decks[0];
        let check = |ground: &Ground| sides(&Galleries::new(&inputs, &roads, ground), deck, 0., 0.);
        assert_eq!(check(&ground), [false, true]);
        for z in &mut ground.heights { *z = 800. - *z; }
        assert_eq!(check(&ground), [true, false]);
        for z in &mut ground.heights { *z += 12.; }
        assert_eq!(check(&ground), [false; 2]);
        ground.heights.fill(400.);
        assert_eq!(check(&ground), [false; 2]);
        // A dip beside the road, with the larger hillside falling the other way.
        for i in 0..ground.heights.len() {
            let y = ground.node(i).y;
            ground.heights[i] = 400. + if y.abs() < 22. { 0.4 * y } else { -0.4 * y };
        }
        assert_eq!(check(&ground), [false; 2]);
    }

    #[test]
    fn a_steep_drop_just_outside_the_roof_leaves_room_for_daylight() {
        let (mut inputs, roads, mut ground) = site(&[(GALLERY, -80, 80, 0)], 0.8);
        let deck = &roads.decks[0];
        for z in &mut ground.heights { *z += 9.; }
        assert!(ground.at(P::new(0., -5.)) > 400. + deck.bore.low);
        assert_eq!(sides(&Galleries::new(&inputs, &roads, &ground), deck, 0., 0.), [false, true]);
        inputs.terrain.heights.fill(f32::NAN);
        assert_eq!(sides(&Galleries::new(&inputs, &roads, &ground), deck, 0., 0.), [false; 2]);
    }

    #[test]
    fn a_drop_in_the_finer_terrain_needs_confirmation_beyond_the_roof() {
        let (mut inputs, roads, mut ground) = site(&[(GALLERY, -80, 80, 0)], 0.75);
        let t = &mut inputs.terrain;
        for (i, z) in t.heights.iter_mut().enumerate() {
            *z = (407.5 + 0.75 * (t.origin.y + (i / t.columns) as f64 * t.step)) as f32;
        }
        for z in &mut ground.heights { *z += 14.; }
        let check = |ground: &Ground| sides(&Galleries::new(&inputs, &roads, ground), &roads.decks[0], 0., 0.);
        assert_eq!(check(&ground), [false, true]);
        for z in &mut ground.heights { *z += 6.; }
        assert_eq!(check(&ground), [false; 2]);
    }

    #[test]
    fn only_the_outside_of_parallel_galleries_faces_the_valley() {
        let (inputs, mut roads, ground) = site(&[(GALLERY, -80, 80, 0), (GALLERY, 80, 0, -12)], 0.4);
        let g = Galleries::new(&inputs, &roads, &ground);
        let [upper, lower] = &roads.decks[..] else { panic!("two bores") };
        assert_eq!(sides(&g, upper, -40., 0.), [false, true]);
        assert_eq!(sides(&g, upper, 40., 0.), [false; 2]);
        assert_eq!(sides(&g, lower, 40., -12.), [false, true]);
        // A separate tunnel altogether below the road does not block it.
        roads.decks[1].heights.fill(390.);
        let g = Galleries::new(&inputs, &roads, &ground);
        assert_eq!(sides(&g, &roads.decks[0], 40., 0.), [false, true]);
    }

    #[test]
    fn a_neighbouring_bore_and_generic_tunnels_keep_their_walls() {
        let (inputs, roads, ground) = site(&[(GALLERY, -60, 60, 0), (TUNNEL, 60, -60, -12)], 0.4);
        assert_eq!(roads.decks.len(), 2);
        let g = Galleries::new(&inputs, &roads, &ground);
        for d in &roads.decks {
            assert_eq!(sides(&g, d, 0., d.line[0].y), [false; 2]);
        }
        for tags in [
            TUNNEL,
            "covered=yes layer=-1 name=Galerie",
            "bridge=yes tunnel=avalanche_protector avalanche_protector:right=open",
            "tunnel=building_passage covered=yes layer=-1 avalanche_protector:right=open",
            "tunnel=avalanche_protector covered=yes layer=-1 avalanche_protector:right=closed",
        ] {
            let (inputs, roads, ground) = site(&[(tags, -60, 60, 0)], 0.4);
            let g = Galleries::new(&inputs, &roads, &ground);
            assert_eq!(sides(&g, &roads.decks[0], 0., 0.), [false; 2], "{tags}");
        }
    }
}
