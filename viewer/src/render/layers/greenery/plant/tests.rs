use super::*;

#[test]
fn traffic_prunes_a_crown_near_the_kerb() {
    let pruned = |past| { let mut tree = street_tree([10., 20.], 8.); tree.prune(past); tree.radius };
    let free = street_tree([10., 20.], 8.).radius;
    assert!((pruned(0.6) - 1.8).abs() < 1e-5 && pruned(-1.) == LEAST && pruned(3.) == free);
    let mut thicket = Plant { species: Species::Thicket, radius: 5., ..street_tree([10., 20.], 8.) };
    thicket.prune(4.);
    assert!((thicket.radius - 4.2).abs() < 1e-5);
    thicket.height = 25.;
    thicket.prune(0.5);
    assert!(thicket.radius == LEAST && thicket.height == 10.);
    // Neighbours don't touch.
    assert!(street_tree([10., 20.], 5.).radius < 2.5);
}

use crate::render::layers::street_map::network::tests::road;
use crate::scenery::details::Tree;
use crate::scenery::mvt::{Buildings, Footprint};

pub const TILE: TileId = TileId { z: 14, x: 8533, y: 5761 };
/// The chunk whose north-west corner is the tile's centre.
pub const CHUNK: TileId = TileId { z: 18, x: 8533 * 16 + 8, y: 5761 * 16 + 8 };

/// Woodland west of x = 60 with a road through it, bare to the east.
pub fn wood() -> Plan {
    let mut plan = Plan::new(TILE, &Buildings::default());
    plan.land = Areas {
        points: vec![[-300., -300.], [60., -300.], [60., 300.], [-300., 300.]],
        rings: std::iter::once(0..4).collect(),
        patches: vec![Patch::new(0..1, Surface::Wood)],
        ..Default::default()
    };
    plan.roads = vec![road(Class::Residential, false, &[[-200., -50.], [200., -50.]])];
    plan
}

#[test]
fn woodland_is_dense_stable_and_off_the_road() {
    let plan = wood();
    let site = Site { plan: &plan, details: &[], canopy: None };
    let (plants, _) = plant(CHUNK, &site, &Photo::default());
    assert_eq!(plants, plant(CHUNK, &site, &Photo::default()).0);
    assert!((90..160).contains(&plants.len()), "{}", plants.len());
    assert!(plants.iter().all(|p| p.at.x < 64. && (p.at.y + 50.).abs() > 4.8 && p.at.x >= 0.));
    // The photo adds trees beyond the mapped wood without moving any.
    let photo = Photo { known: [u16::MAX; CELLS], green: [u16::MAX; CELLS], ..Default::default() };
    let (more, _) = plant(CHUNK, &site, &photo);
    assert!(more.len() > plants.len() + 20);
    assert!(plants.iter().all(|p| more.iter().any(|q| q.at == p.at)));
}

#[test]
fn invented_garden_trees_keep_off_the_verge() {
    let mut plan = wood();
    plan.land.patches[0].surface = Surface::Residential;
    plan.roads = vec![road(Class::Residential, false, &[[-200., -50.], [200., -50.]]), road(Class::Footway, false, &[[30., -200.], [30., 200.]])];
    let photo = Photo { known: [u16::MAX; CELLS], green: [u16::MAX; CELLS], quarter: [u32::MAX; CELLS] };
    let edge = |photo: &Photo| plant(CHUNK, &Site { plan: &plan, details: &[], canopy: None }, photo).0.iter().map(|p| (p.at.y + 50.).abs() - 2.8).fold(f32::MAX, f32::min);
    assert!((VERGE..8.).contains(&edge(&Photo::default())));
    // One in the photo is really there.
    assert!(edge(&photo) < VERGE);
}

#[test]
fn bushes_grow_on_railway_land_clear_of_the_trains() {
    let mut plan = wood();
    plan.roads.clear();
    plan.land.patches[0].surface = Surface::Railway;
    plan.land.track(vec![[-300., -50.], [300., -50.]], 1.435, crate::scenery::mvt::ground::TrackBed::Ballast, 1.);
    let (plants, _) = plant(CHUNK, &Site { plan: &plan, details: &[], canopy: None }, &Photo::default());
    assert!((20..80).contains(&plants.len()), "{}", plants.len());
    assert!(plants.iter().filter(|p| p.species == Species::Bush).count() * 5 > plants.len() * 4);
    assert!(plants.iter().all(|p| (p.at.y + 50.).abs() - 0.4 * p.radius > 5.));
}

/// Trees over 3 m stand in 22–47% of real garden cells
/// (docs/scenery.md). Stay below that: ours can hide the road.
#[test]
fn gardens_are_leafy_but_not_a_wood() {
    let mut plan = wood();
    plan.land.patches[0].surface = Surface::Residential;
    plan.land.points = vec![[-300., -300.], [300., -300.], [300., 300.], [-300., 300.]];
    let (plants, _) = plant(CHUNK, &Site { plan: &plan, details: &[], canopy: None }, &Photo::default());
    let crowns: f32 = plants.iter().filter(|p| p.height > 3.).map(|p| std::f32::consts::PI * p.radius * p.radius).sum();
    let share = f64::from(crowns) / CHUNK.width_m().powi(2);
    assert!((0.12..0.3).contains(&share), "{share}");
}

#[test]
fn unmapped_land_around_a_house_is_its_garden() {
    // Plants per square metre within 12 m of a building `size` metres wide.
    let trees = |size: f32| {
        let s = size * 0.5;
        let at = |e: f32, n: f32| [0.5 + e / TILE.width_m() as f32, 0.5 - n / TILE.width_m() as f32];
        let plan = Plan::new(TILE, &Buildings {
            points: vec![at(50. - s, -50. + s), at(50. + s, -50. + s), at(50. + s, -50. - s), at(50. - s, -50. - s)],
            rings: std::iter::once(0..4).collect(),
            footprints: vec![Footprint { rings: 0..1, height: 8., min_height: 0., colour: None, design: Default::default() }],
            ..Default::default()
        });
        let (plants, _) = plant(CHUNK, &Site { plan: &plan, details: &[], canopy: None }, &Photo::default());
        plants.iter().filter(|p| (s + 1.5..s + 12.).contains(&(p.at - Vec2::new(50., -50.)).abs().max_element())).count() as f32 / ((size + 24.).powi(2) - (size + 3.).powi(2))
    };
    assert!(trees(11.) > 1.6 * trees(40.), "{} {}", trees(11.), trees(40.));
}

#[test]
fn no_crown_grows_into_a_deck_but_bushes_fit_below() {
    let mut plan = wood();
    let deck = |structure| crate::scenery::details::Road { structure, ..road(Class::Motorway, true, &[[-200., -30.], [200., -60.]]) };
    plan.roads = vec![deck(true)];
    let tree = |x, y| Tree { at: [x, y], height: 12., conifer: false };
    let details = [(TILE, Rc::new(Details { trees: vec![tree(20., -38.), tree(20., -80.)], ..Default::default() }))];
    let (plants, _) = plant(CHUNK, &Site { plan: &plan, details: &details, canopy: None }, &Photo::default());
    let gap = |p: &Plant| (p.at - Vec2::new(0., -45.)).perp_dot(Vec2::new(400., -30.).normalize()).abs() - 5.;
    assert!(plants.iter().filter(|p| p.height > CLEARANCE).all(|p| gap(p) > p.radius + 1.));
    assert_eq!(plants.iter().filter(|p| p.height == 12.).count(), 1);
    assert!(plants.len() > 40);
}

#[test]
fn mapped_trees_and_hedges_stand_where_they_are() {
    let mut plan = wood();
    plan.land = Areas::default();
    let tree = |x, y| Tree { at: [x, y], height: 12., conifer: false };
    let details = Details {
        trees: vec![tree(20., -20.), tree(30., -50.), tree(-20., -20.)],
        barriers: vec![(Fence::Hedge, vec![[10., -30.], [10., -80.]])],
        ..Default::default()
    };
    let details = [(TILE, Rc::new(details))];
    let (plants, pieces) = plant(CHUNK, &Site { plan: &plan, details: &details, canopy: None }, &Photo::default());
    // One is on the road and one in the next chunk.
    let trees: Vec<_> = plants.iter().filter(|p| p.species != Species::Bush).collect();
    assert_eq!(trees.len(), 1);
    assert!(trees[0].at.distance(Vec2::new(20., -20.)) < 0.01 && trees[0].height == 12.);
    assert!((6..9).contains(&pieces.len()), "the road cuts the hedge");
    assert!(pieces.iter().all(|p| ((p.a.y + p.b.y) * 0.5 + 50.).abs() > 3.));
}

#[test]
fn either_bank_supports_a_quay_railing_but_open_water_does_not() {
    for ends in [[-Vec2::Y, Vec2::Y], [Vec2::Y, -Vec2::Y]] {
        let bank = |p: Vec2| p.x < 1.25;
        assert!(!on_water(Item::Railing, ends, bank));
        assert!(on_water(Item::Bench, ends, bank));
        assert!(on_water(Item::Railing, ends, |_| true));
    }
}

#[test]
fn furniture_belongs_to_one_chunk_and_both_ends_clear_the_street() {
    use crate::scenery::region::{Fixture, Region};
    let mut plan = wood();
    plan.roads[0].width = 6.;
    let furniture = vec![
        Fixture { at: [25., -20.], half: [0., -0.04], kind: Item::Bollard },
        Fixture { at: [50., -45.], half: [1., 0.], kind: Item::Bench },
        Fixture { at: [70., -60.], half: [0., -1.05], kind: Item::Railing },
        Fixture { at: [60., -45.], half: [0., -0.09], kind: Item::Lamp },
        Fixture { at: [31., -46.8], half: [0., -0.09], kind: Item::Lamp },
        Fixture { at: [64., -36.], half: [1.24, 0.], kind: Item::Rack },
        // The supporting line clears the kerb but a hoop would extend over it.
        Fixture { at: [48., -46.74], half: [1.24, 0.], kind: Item::Rack },
        // The centre clears the road at -47 m but one end overlaps it.
        Fixture { at: [32., -46.3], half: [0., 1.], kind: Item::Bench },
        Fixture { at: [26., -50.], half: [0., -0.04], kind: Item::Bollard },
        Fixture { at: [-10., -20.], half: [0., -1.05], kind: Item::Railing },
    ];
    let regional = Some(Region { bounds: [[-120., -120.], [120., 0.]], furniture, ..Default::default() });
    let details = [(TILE, Rc::new(Details { regional, ..Default::default() }))];
    let site = Site { plan: &plan, details: &details, canopy: None };
    let (_, pieces) = plant(CHUNK, &site, &Photo::default());
    assert_eq!(pieces.iter().map(|p| p.kind).collect::<Vec<_>>(),
        [Item::Bollard, Item::Bench, Item::Railing, Item::Lamp, Item::Rack].map(PieceKind::Furniture));
    assert_eq!((pieces[1].a, pieces[1].b), (Vec2::new(49., -45.), Vec2::new(51., -45.)));
    assert!((pieces[2].a.distance(pieces[2].b) - 2.1).abs() < 1e-5);
}

#[test]
fn the_survey_owns_only_its_side_of_a_chunk_and_keeps_the_junction_clear() {
    use crate::scenery::region::Region;
    let plan = wood();
    let tree = |x| Tree { at: [x, -20.], height: 12., conifer: false };
    let survey = Details {
        trees: vec![tree(5.), tree(15.), tree(25.)],
        regional: Some(Region { bounds: [[0., -150.], [50., 0.]], ..Default::default() }),
        land: Areas {
            points: vec![[10., -30.], [40., -30.], [40., -10.], [10., -10.],
                         [20., -25.], [30., -25.], [30., -15.], [20., -15.]],
            rings: vec![0..4, 4..8],
            patches: vec![Patch::new(0..2, Surface::Carriageway)],
            ..Default::default()
        },
        ..Default::default()
    };
    let details = [(TILE, Rc::new(survey)), (TILE, Rc::new(Details { trees: vec![tree(5.), tree(80.)], ..Default::default() }))];
    let photo = Photo { known: [u16::MAX; CELLS], green: [u16::MAX; CELLS], ..Default::default() };
    let (plants, _) = plant(CHUNK, &Site { plan: &plan, details: &details, canopy: None }, &photo);
    let surveyed: Vec<_> = plants.iter().filter_map(|p| (p.at.x < 50.).then_some(p.at.x)).collect();
    assert_eq!(surveyed, [5., 25.], "one trunk beside the road and one on the island");
    assert!(plants.iter().any(|p| p.at.x == 80.) && plants.iter().any(|p| p.at.x > 50. && !p.placed));
}

#[test]
fn known_trees_replace_invented_ones_and_keep_off_the_road() {
    use super::super::crowns::tests::tile;
    let plan = wood();
    // The map has a wood in the west with a road 50 m south of the
    // corner. In truth a hedgerow lines the road and one tree stands in
    // the open east of the wood.
    let metres = tile(|x, y| if (45. ..51.).contains(&y) { 9. } else { (20. - 4. * (x - 80.).hypot(y - 20.)).max(0.) });
    let canopy = |metres: &[u8]| plant(CHUNK, &Site { plan: &plan, details: &[], canopy: Some(Canopy::new(CHUNK, CHUNK.ancestor(16), metres)) }, &Photo::default()).0;
    let plants = canopy(&metres);
    assert!(plants.iter().any(|p| p.at.distance(Vec2::new(80., -20.)) < 2. && p.height > 15.), "{plants:?}");
    let row: Vec<_> = plants.iter().filter(|p| p.at.y < -40.).collect();
    assert_eq!(row.len() + 1, plants.len());
    assert!(row.len() > 10 && row.iter().all(|p| p.species == Species::Thicket && (p.at.y + 50.).abs() > 2.8 + 1.5));
    // No heights at all: the map's wood stays.
    assert!(canopy(&vec![0; 512 * 512]).len() > 90);
}

#[test]
fn the_map_tells_firs_from_beeches_and_no_bough_hangs_over_the_road() {
    use super::super::crowns::tests::tile;
    let plan = wood();
    let conifers = |needles: f32, canopy: Option<Canopy>| {
        let mut land = wood().land;
        land.patches[0].needles = Some([needles; 2]);
        let details = [(TILE, Rc::new(Details { land, ..Default::default() }))];
        let mut plants = plant(CHUNK, &Site { plan: &plan, details: &details, canopy }, &Photo::default()).0;
        // The wood ends 60 m to the east.
        plants.retain(|p| p.at.x < 55.);
        let all = plants.iter().filter(|p| p.species != Species::Bush).count();
        (plants.into_iter().filter(|p| p.species == Species::Conifer).collect::<Vec<_>>(), all)
    };
    let metres = tile(|_, y| if (45. ..55.).contains(&y) { 0. } else { 22. });
    for heights in [None, Some(&metres)] {
        let canopy = || heights.map(|m| Canopy::new(CHUNK, CHUNK.ancestor(16), m));
        let (firs, all) = conifers(0.95, canopy());
        assert!(firs.len() * 10 > all * 6, "{} of {all}", firs.len());
        assert!(conifers(0., canopy()).0.is_empty());
        assert!(firs.iter().all(|p| (p.at.y + 50.).abs() - BOUGHS * p.radius > 3.1), "{firs:?}");
    }
}
