use super::*;
use map_format::mesh::differences;
use map_format::object::seal;
use map_format::proto::{Area, Building, Line, Marking, Polygon, Prop, Shard, TileEntry};
use std::future::Future;
use std::task::{Context, Poll, Waker};

const ID: TileId = TileId { z: 14, x: 8580, y: 5737 };
const HALF: i32 = 1 << 17;
const EDGE: i32 = 1 << 18;

fn now<T>(future: impl Future<Output = T>) -> T {
    match std::pin::pin!(future).poll(&mut Context::from_waker(Waker::noop())) {
        Poll::Ready(value) => value,
        Poll::Pending => panic!("a store in memory never waits"),
    }
}

fn square(from: i32, to: i32) -> Line {
    Line::new([[from, from], [to, from], [to, to], [from, to]])
}

fn polygon(rings: Vec<Line>) -> Option<Polygon> {
    Some(Polygon { rings })
}

fn town() -> SemanticTile {
    let evidence = Evidence::Surveyed as i32;
    let prop = |model: Model, yaw, evidence: Evidence| Prop { model: model as i32, x: HALF, y: HALF / 2, yaw, height_mm: 9000, width_mm: 2000, evidence: evidence as i32 };
    SemanticTile {
        x: ID.x, y: ID.y,
        roads: vec![
            proto::Road { line: Some(Line::new([[0, HALF], [EDGE, HALF]])), class: "primary_link".into(), width_cm: 750, oneway: true, structure: Structure::Tunnel as i32, ..Default::default() },
            proto::Road { line: Some(Line::new([[0, 0], [9, 9]])), class: "proposed".into(), ..Default::default() },
        ],
        areas: vec![
            Area { material: Material::Woodland as i32, polygon: polygon(vec![square(0, EDGE)]) },
            Area { material: Material::Asphalt as i32, polygon: polygon(vec![square(0, HALF), square(9, 99)]) },
            Area { material: Material::Land as i32, polygon: polygon(vec![square(0, EDGE)]) },
        ],
        paint: vec![
            proto::Paint { material: Material::PaintYellow as i32, kind: Marking::Zebra as i32, polygon: polygon(vec![square(0, HALF), square(HALF / 4, HALF / 2)]), evidence, ..Default::default() },
            proto::Paint { material: Material::PaintWhite as i32, polygon: polygon(vec![square(0, HALF)]), evidence: Evidence::Procedural as i32, ..Default::default() },
        ],
        crossings: vec![proto::Crossing { x: HALF, y: EDGE, zebra: true, yellow: true, ..Default::default() }],
        buildings: vec![
            Building { polygon: polygon(vec![square(0, HALF), square(9, 99)]), height_cm: 1250, levels: 3, roof: Roof::Gabled as i32, roof_height_cm: 300, wall_rgb: 0xc0b0a0, r#use: "apartments".into(), height_evidence: evidence, ..Default::default() },
            Building { polygon: polygon(vec![square(0, HALF)]), height_cm: 900, height_evidence: Evidence::Inferred as i32, ..Default::default() },
        ],
        props: vec![
            prop(Model::TreeConifer, 0, Evidence::Measured), prop(Model::Bench, 0, Evidence::Mapped), prop(Model::Lamp, 1571, Evidence::Surveyed),
            prop(Model::Lamp, 0, Evidence::Procedural), prop(Model::Railing, 0, Evidence::Inferred), prop(Model::TrafficLight, 0, Evidence::Inferred),
        ],
        tracks: vec![proto::Track { line: Some(Line::new([[0, HALF], [EDGE, HALF]])), gauge_mm: 1000, bridge: false }],
        wires: vec![
            proto::Wire { line: Some(Line::new([[0, HALF], [HALF, HALF], [EDGE, HALF]])), height_cm: vec![550, 560, 300], contact: true, evidence: Evidence::Inferred as i32 },
            proto::Wire { line: Some(Line::new([[0, 0], [EDGE, 0]])), height_cm: vec![800, 800], contact: false, evidence: Evidence::Procedural as i32 },
        ],
    }
}

#[test]
fn a_tile_becomes_the_details_of_the_other_sources() {
    let d = details(&town()).unwrap();
    let [road] = &d.roads[..] else { panic!("{:?}", d.roads) };
    assert_eq!((road.class, road.width, road.line.as_slice()), (Class::Primary, 7.5, &[[0., 0.5], [1., 0.5]][..]));
    assert!(road.link && road.oneway && road.structure && road.tunnel);
    assert_eq!(d.land.patches.iter().map(|p| (p.surface, p.rings.len())).collect::<Vec<_>>(), [(Surface::Carriageway, 2), (Surface::Wood, 1)]);
    assert_eq!(d.crossings, [Crossing { at: [0.5, 1.], zebra: true, yellow: true, signals: false, island: false }]);
    assert_eq!(d.trees, [Tree { at: [0.5, 0.25], height: 9., conifer: true }]);
    // Those made up aren't taken for lamps the car could see.
    assert_eq!(d.lamps, [[0.5, 0.25]]);
    let [track] = &d.land.tracks[..] else { panic!("{:?}", d.land.tracks) };
    assert_eq!((track.gauge, track.bed, &d.land.points[track.line.clone()]), (1., TrackBed::Street, &[[0., 0.5], [1., 0.5]][..]));
    let region = d.regional.unwrap();
    // The bench faces north, the lamp reaches east.
    let halves: Vec<_> = region.furniture.iter().map(|f| (f.kind, f.half.map(|v| (v * 100.).round()))).collect();
    assert_eq!(halves, [(Item::Bench, [-100., 0.]), (Item::Lamp, [9., 0.]), (Item::Railing, [-100., 0.])]);
    // Spans that are made up stay out, and so does what hangs too low.
    assert_eq!(region.wires, [Wire { ends: [[0., 0.5], [0.5, 0.5]], heights: [5.5, 5.6], contact: true }]);
    let [paint] = &region.paint[..] else { panic!("{:?}", region.paint) };
    assert_eq!(paint.colour, Colour::Yellow);
    assert!((area(&paint.points) - 2. * (0.25 - 1. / 64.)).abs() < 1e-9, "the hole stays open");
    let buildings = region.buildings.unwrap();
    let [flat, guess] = &buildings.footprints[..] else { panic!("{buildings:?}") };
    assert_eq!((flat.height, flat.colour, flat.design.floors, flat.design.usage, flat.design.roof), (12.5, Some([0xc0, 0xb0, 0xa0]), 3, overture::Use::Apartments, overture::Roof::Gable));
    let signs: Vec<_> = buildings.rings[flat.rings.clone()].iter().map(|r| area(&buildings.points[r.clone()]) > 0.).collect();
    assert_eq!(signs, [true, false]);
    assert_eq!([flat.design.height, guess.design.height], [overture::Height::Mapped, overture::Height::Missing]);
}

#[test]
fn an_empty_or_broken_tile_hides_nothing() {
    assert!(details(&SemanticTile { x: ID.x, y: ID.y, ..Default::default() }).is_none());
    type Damage = fn(&mut SemanticTile);
    for damage in [
        (|t| t.roads[0].line.as_mut().unwrap().x.push(1)) as Damage,
        |t| t.roads[0].line = None,
        |t| t.areas[0].polygon.as_mut().unwrap().rings[0].x = differences([0, EDGE + 1, 9, 9]),
        |t| t.paint[0].polygon = None,
        |t| t.crossings[0].x = -1,
        |t| t.props[0].y = i32::MIN,
        |t| t.wires[0].height_cm.truncate(1),
        |t| t.buildings[0].polygon.as_mut().unwrap().rings[0].y = differences([i32::MAX, i32::MIN, 0, 7]),
        |t| t.props = vec![t.props[0]; PROPS + 1],
    ] {
        let mut tile = town();
        damage(&mut tile);
        assert!(details(&tile).is_none());
    }
}

#[derive(Clone, Default)]
struct Memory(BTreeMap<String, Vec<u8>>);

impl Files for Memory {
    async fn get(&self, path: &str, max: usize) -> Option<Vec<u8>> {
        self.0.get(path).filter(|b| b.len() <= max).cloned()
    }
}

/// Channel `rolling` only, as the builder writes it.
fn store() -> Memory {
    let mut files = Memory::default();
    let mut put = |(object, bytes): (Object, Vec<u8>)| {
        files.0.insert(object.path(), bytes);
        Some(object)
    };
    let entry = TileEntry { z: 14, x: ID.x, y: ID.y, semantic: put(seal(&town())), ..Default::default() };
    // Lies about where it is.
    let wrong = TileEntry { x: ID.x + 1, ..entry.clone() };
    let index = put(seal(&TileIndex { tiles: vec![entry, wrong] }));
    let (x, y) = shard(ID);
    publish(&mut files, &Snapshot { format: FORMAT, shards: vec![Shard { x, y, index }], ..Default::default() }, "rolling");
    files
}

fn publish(files: &mut Memory, snapshot: &Snapshot, channel: &str) {
    let bytes = snapshot.encode_to_vec();
    let id = snapshot_id(&bytes);
    files.0.insert(format!("snapshots/{id}.pb"), bytes);
    files.0.insert(format!("channels/{channel}.pb"), Channel { snapshot: id, previous: vec![] }.encode_to_vec());
}

#[test]
fn reads_the_best_channel_there_is() {
    let mut files = store();
    let store = now(Store::open(files.clone())).unwrap();
    assert_eq!(now(store.read(ID)), Some(town()));
    assert!(store.shards.keys().eq([&shard(ID)]));
    for id in [TileId { x: ID.x + 1, ..ID }, TileId { x: ID.x + 2, ..ID }, TileId { x: 1, ..ID }] {
        assert!(now(store.read(id)).is_none());
    }
    // One from the future doesn't hide the one that can be read.
    publish(&mut files, &Snapshot { format: FORMAT + 1, ..Default::default() }, "stable");
    assert_eq!(now(Store::open(files.clone())).unwrap().shards.len(), 1);
    publish(&mut files, &Snapshot { format: FORMAT, ..Default::default() }, "stable");
    assert!(now(Store::open(files.clone())).unwrap().shards.is_empty());
}

#[test]
fn damage_anywhere_ends_without_a_tile() {
    let files = store();
    for path in files.0.keys() {
        for damage in [|b: &mut Vec<u8>| b.clear(), |b: &mut Vec<u8>| b[2] ^= 4, |b: &mut Vec<u8>| b.push(0)] {
            let mut broken = files.clone();
            damage(broken.0.get_mut(path).unwrap());
            assert!(now(Store::open(broken)).and_then(|s| now(s.read(ID))).is_none(), "{path}");
        }
    }
}

#[cfg(feature = "native")]
#[test]
fn a_folder_goes_first_and_the_embedded_tiles_step_in() {
    use crate::scenery::regional::{worker, TILES};
    use std::fs;
    let root = std::env::temp_dir().join(format!("fsdviz-maps-{}", std::process::id()));
    let files = store();
    for (path, bytes) in &files.0 {
        let file = root.join(path);
        fs::create_dir_all(file.parent().unwrap()).unwrap();
        fs::write(file, bytes).unwrap();
    }
    let maps = folder::Maps::open(&root).unwrap();
    assert_eq!(worker::read(ID, Some(&maps), None).unwrap().crossings.len(), 1);
    let ((x, y), _, _) = TILES.iter().find(|t| t.0 != (ID.x, ID.y)).unwrap();
    assert!(worker::read(TileId { x: *x, y: *y, z: 14 }, Some(&maps), None).is_some());
    // Links lead nowhere.
    fs::rename(root.join("objects"), root.join("elsewhere")).unwrap();
    std::os::unix::fs::symlink(root.join("elsewhere"), root.join("objects")).unwrap();
    assert!(folder::Maps::open(&root).unwrap().read(ID).is_none());
    fs::remove_dir_all(&root).unwrap();
    assert!(folder::Maps::open(&root).is_none());
}

/// `FSDVIZ_MAPS=DIR FSDVIZ_TILE=8580/5737 cargo test --features native --lib
/// a_real_tile -- --ignored --nocapture`
#[cfg(feature = "native")]
#[test]
#[ignore = "needs a map store"]
fn a_real_tile() {
    let id = std::env::var("FSDVIZ_TILE").map_or(ID, |t| {
        let (x, y) = t.split_once('/').unwrap();
        TileId { z: 14, x: x.parse().unwrap(), y: y.parse().unwrap() }
    });
    let start = std::time::Instant::now();
    let maps = folder::Maps::open(std::env::var_os("FSDVIZ_MAPS").unwrap().as_ref()).expect("a readable store");
    let opened = start.elapsed();
    let d = maps.read(id).expect("a readable tile");
    let r = d.regional.unwrap();
    println!("opened in {opened:?}, read in {:?}", start.elapsed() - opened);
    println!("{} roads, {} areas, {} crossings, {} trees, {} lamps, {} paint, {} fixtures, {} buildings", d.roads.len(), d.land.patches.len(),
        d.crossings.len(), d.trees.len(), d.lamps.len(), r.paint.len(), r.furniture.len(), r.buildings.unwrap().footprints.len());
}
