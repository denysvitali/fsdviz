//! Draws a window of a unit's roads and ground as SVG on stdout.
//!
//! `draw town <x> <y> <half width>`, metres in the made-up town, or
//! `draw <region.toml> <cache> <latitude> <longitude> <half width>`.
use map_core::{fixture, Divider, Geometry, Shape, P};
use map_format::{TileId, UNIT};
use map_ingest::{Library, Region};
use std::fmt::Write;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let number = |i: usize| args[i].parse::<f64>().expect("a number");
    let (inputs, middle, half) = match args.len() {
        4 => (fixture::town(), P::new(number(1), number(2)), number(3)),
        5 => {
            let region = Region::read(args[0].as_ref()).unwrap();
            let unit = TileId::containing(number(2).to_radians(), number(3).to_radians(), UNIT);
            let inputs = Library::open(&region, args[1].as_ref()).unwrap().inputs(unit).unwrap();
            let middle = inputs.frame.project(number(2), number(3));
            (inputs, middle, number(4))
        }
        _ => panic!("draw town <x> <y> <half width> | draw <region.toml> <cache> <latitude> <longitude> <half width>"),
    };
    eprintln!("{middle:.0} {half} in {:?}, {} m", inputs.frame.tile, inputs.frame.side);
    let start = std::time::Instant::now();
    let (roads, ground) = map_roads::build(&inputs);
    eprintln!("{} roads, {} sites, {} decks in {:.1?}", roads.roads.len(), roads.sites.len(), roads.decks.len(), start.elapsed());
    for note in &roads.notes { eprintln!("{:.0} {}", note.at, note.text); }
    let (lo, hi) = (middle - half, middle + half);
    let scale = 1400. / (2. * half);
    let at = |p: P| format!("{:.1} {:.1}", (p.x - lo.x) * scale, (hi.y - p.y) * scale);
    let mut svg = String::from("<svg xmlns='http://www.w3.org/2000/svg' width='1400' height='1400'><rect width='1400' height='1400' fill='#b9cfa5'/>\n");
    let near = |b: [P; 2]| map_core::geom::overlaps(b, [lo, hi]);
    let window = Shape::from(map_core::Polygon::rectangle([lo, hi]));
    let mut fill = |shape: &Shape, style: &str| {
        for polygon in shape.and(&window).0 {
            let path: String = polygon.rings.iter().map(|r| format!("M{}Z", r.iter().map(|&p| at(p)).collect::<Vec<_>>().join("L"))).collect();
            writeln!(svg, "<path d='{path}' fill-rule='evenodd' {style}/>").unwrap();
        }
    };
    for f in &inputs.features {
        if let (Geometry::Area(p), Some(_)) = (&f.geometry, f.tag("building")) { fill(&p.clone().into(), "fill='#c9a58a'"); }
    }
    fill(&roads.sidewalk, "fill='#ddd' stroke='#888'");
    fill(&roads.asphalt, "fill='#666' stroke='#222'");
    fill(&roads.island, "fill='#e8c860' stroke='#864'");
    for deck in &roads.decks {
        fill(&deck.outline, "fill='#88b' fill-opacity='0.6' stroke='#22a'");
        fill(&deck.asphalt, "fill='#446' fill-opacity='0.6'");
    }
    for road in roads.roads.iter().filter(|r| near(map_core::geom::bounds(&r.line))) {
        let line = road.line.iter().map(|&p| at(p)).collect::<Vec<_>>().join("L");
        let colour = if road.divider == Divider::None { "#fff" } else { "#fb0" };
        writeln!(svg, "<path d='M{line}' fill='none' stroke='{colour}'/>").unwrap();
        for p in &road.line { writeln!(svg, "<circle cx='{:.1}' cy='{:.1}' r='1.5' fill='red'/>", (p.x - lo.x) * scale, (hi.y - p.y) * scale).unwrap(); }
    }
    // Contours every half metre.
    for i in 0..ground.heights.len() {
        let n = map_core::Ground::NODES;
        if i % n + 1 == n || i / n + 1 == n { continue; }
        for t in [[i, i + 1, i + n], [i + n + 1, i + n, i + 1]] {
            let corners = t.map(|k| (ground.node(k), ground.heights[k] * 2.));
            if !near(map_core::geom::bounds(&corners.map(|c| c.0))) { continue; }
            let [low, high] = [corners.iter().map(|c| c.1).fold(f64::INFINITY, f64::min), corners.iter().map(|c| c.1).fold(f64::NEG_INFINITY, f64::max)];
            for level in low.ceil() as i64..=high.floor() as i64 {
                let cut: Vec<P> = (0..3).filter_map(|k| {
                    let (a, b) = (corners[k], corners[(k + 1) % 3]);
                    let f = (level as f64 - a.1) / (b.1 - a.1);
                    (0. ..=1.).contains(&f).then(|| a.0.lerp(b.0, f))
                }).collect();
                if let [a, b, ..] = cut[..] { writeln!(svg, "<path d='M{}L{}' stroke='#06f' stroke-opacity='0.5'/>", at(a), at(b)).unwrap(); }
            }
        }
    }
    println!("{svg}</svg>");
}
