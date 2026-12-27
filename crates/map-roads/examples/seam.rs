//! Builds pairs of neighbouring units and says where they disagree on their
//! common edge: `seam <region.toml> <cache>`.
use map_core::{geom, Frame, Ground, Roads, Shape, Side, P};
use map_core::ground::{APRON, CELLS};
use map_format::TileId;
use map_ingest::{Library, Region};

struct Unit {
    frame: Frame,
    bare: Ground,
    roads: Roads,
    ground: Ground,
}

/// Heights at the edge's nodes, then deck heights and surfaces across it, in
/// thousandths of the edge: metres differ between rows of tiles.
fn compare(a: &Unit, b: &Unit, east: bool) -> f64 {
    let n = Ground::NODES;
    let there = |p: P| { let (lat, lon) = a.frame.unproject(p); b.frame.project(lat, lon) };
    let mut worst: Vec<(f64, P)> = (0..=CELLS).map(|k| {
        let (i, j) = if east { ((APRON + k) * n + APRON + CELLS, (APRON + k) * n + APRON) } else { (APRON * n + APRON + k, (APRON + CELLS) * n + APRON + k) };
        ((a.ground.heights[i] - b.ground.heights[j]).abs(), a.ground.node(i))
    }).collect();
    worst.sort_by(|p, q| q.0.total_cmp(&p.0));
    println!("{} | {}: ground {:.4} m", a.frame.tile, b.frame.tile, worst[0].0);
    for (d, p) in worst.iter().filter(|w| w.0 > 0.001).take(6) { println!("  {:.1} mm at {p:.0} {:.5?}", d * 1000., a.frame.unproject(*p)); }
    let bare = (0..=CELLS).map(|k| {
        let (i, j) = if east { ((APRON + k) * n + APRON + CELLS, (APRON + k) * n + APRON) } else { (APRON * n + APRON + k, (APRON + CELLS) * n + APRON + k) };
        (a.bare.heights[i] - b.bare.heights[j]).abs()
    }).fold(0., f64::max);
    println!("  terrain before any road: {:.1} mm", bare * 1000.);
    let half = a.frame.side / 2.;
    let edge = if east { [P::new(half, -half), P::new(half, half)] } else { [P::new(-half, -half), P::new(half, -half)] };
    let edge: Vec<P> = (0..=200).map(|k| edge[0].lerp(edge[1], f64::from(k) / 200.)).collect();
    let other: Vec<P> = edge.iter().map(|&p| there(p)).collect();
    let cuts = |shape: &Shape, edge: &[P]| -> Vec<[f64; 2]> {
        let mut out: Vec<[f64; 2]> = shape.clip(edge, true).iter().map(|l| [l[0], l[l.len() - 1]].map(|p| geom::project(edge, p).0 / geom::length(edge) * 1000.)).map(|[a, b]| [a.min(b), a.max(b)]).collect();
        out.sort_by(|a, b| a[0].total_cmp(&b[0]));
        // Pieces that touch are one, whatever the overlay made of them.
        out.dedup_by(|b, a| { let touch = b[0] - a[1] < 0.02; if touch { a[1] = a[1].max(b[1]); } touch });
        out.retain(|c| c[1] - c[0] > 0.01);
        out
    };
    let mut sections = vec![("asphalt", cuts(&a.roads.asphalt, &edge), cuts(&b.roads.asphalt, &other)), ("sidewalk", cuts(&a.roads.sidewalk, &edge), cuts(&b.roads.sidewalk, &other)), ("island", cuts(&a.roads.island, &edge), cuts(&b.roads.island, &other))];
    let decks = |u: &Unit, edge: &[P]| -> Vec<(u64, [f64; 2], f64)> {
        let mut out: Vec<_> = u.roads.decks.iter().flat_map(|d| {
            let id = u.roads.roads[d.roads[0]].id.0;
            cuts(&d.outline, edge).into_iter().filter_map(move |c| Some((id, c, d.height(geom::at(edge, (c[0] + c[1]) / 2000. * geom::length(edge))?.0)))).collect::<Vec<_>>()
        }).collect();
        out.sort_by(|a, b| a.1[0].total_cmp(&b.1[0]));
        out
    };
    let (da, db) = (decks(a, &edge), decks(b, &other));
    sections.push(("deck", da.iter().map(|d| d.1).collect(), db.iter().map(|d| d.1).collect()));
    // Why: the roads near the edge that aren't the same.
    for r in &a.roads.roads {
        let to_edge = |p: &P| if east { (p.x - half).abs() } else { (p.y + half).abs() };
        if !r.line.iter().any(|p| to_edge(p) < 30. && p.abs().max_element() < half + 30.) { continue; }
        let Some(s) = b.roads.roads.iter().find(|s| s.id == r.id && s.from == r.from && s.to == r.to) else {
            println!("  only in the first: {} {} {:.0} m", r.id.describe(), r.name, geom::length(&r.line));
            continue;
        };
        let same = |a: Side, b: Side| [(a.sidewalk, b.sidewalk), (a.parking, b.parking), (a.cycle, b.cycle)].iter().all(|(a, b)| (a - b).abs() < 0.01);
        if (r.width - s.width).abs() > 0.01 || !same(r.left, s.left) || !same(r.right, s.right) { println!("  {}: {} {:?} {:?} and {} {:?} {:?}", r.id.describe(), r.width, r.left, r.right, s.width, s.left, s.right); }
        if r.line.len() != s.line.len() { println!("  {}: {} and {} points", r.id.describe(), r.line.len(), s.line.len()); }
    }
    let mut most = worst[0].0;
    for (name, x, y) in sections {
        if x.len() != y.len() {
            println!("  {name}: {} and {} pieces\n    {x:.2?}\n    {y:.2?}", x.len(), y.len());
            most = most.max(1.);
            continue;
        }
        let off = x.iter().zip(&y).flat_map(|(x, y)| [(x[0] - y[0]).abs(), (x[1] - y[1]).abs()]).fold(0., f64::max) * a.frame.side / 1000.;
        println!("  {name}: {} pieces, {:.1} mm", x.len(), off * 1000.);
        for (x, y) in x.iter().zip(y.iter()).filter(|(x, y)| (x[0] - y[0]).abs().max((x[1] - y[1]).abs()) > 0.005) { println!("    {x:.3?} {y:.3?}"); }
        most = most.max(off);
    }
    for (x, y) in da.iter().zip(&db) {
        println!("  deck height at {:.0}: {:.3} and {:.3}", x.1[0], x.2, y.2);
        most = most.max((x.2 - y.2).abs());
    }
    most
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [region, cache] = &args[..] else { panic!("seam <region.toml> <cache>") };
    let region = Region::read(region.as_ref()).unwrap();
    let library = Library::open(&region, cache.as_ref()).unwrap();
    let units: Vec<Unit> = region.units.iter().map(|&t| {
        let inputs = library.inputs(t).unwrap();
        let (roads, ground) = map_roads::build(&inputs);
        Unit { frame: inputs.frame, bare: Ground::new(&inputs.frame, &inputs.terrain), roads, ground }
    }).collect();
    let find = |t: TileId| units.iter().find(|u| u.frame.tile == t);
    let mut worst: f64 = 0.;
    for a in &units {
        let t = a.frame.tile;
        for (next, east) in [(TileId { x: t.x + 1, ..t }, true), (TileId { y: t.y + 1, ..t }, false)] {
            if let Some(b) = find(next) { worst = worst.max(compare(a, b, east)); }
        }
    }
    println!("worst: {:.1} mm", worst * 1000.);
    if worst > 0.005 { std::process::exit(1); }
}
