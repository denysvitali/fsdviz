//! Draws windows of a unit from above, beside its photo if there is one, as
//! `<out>0.ppm` and so on:
//! `environment <out> <region.toml> <cache> <unit> (<x> <y> <half width>)…`, or
//! `environment <out> town (<x> <y> <half width>)…` for the made-up town.
use map_core::{fixture, Environment, Inputs, Material, Model, Roads, Shape, P};
use std::io::Write;
use std::path::Path;
use std::time::Instant;

const SIDE: usize = 1000;

struct Canvas {
    lo: P,
    scale: f64,
    rgb: Vec<[u8; 3]>,
}

impl Canvas {
    fn at(&self, p: P) -> P {
        let q = (p - self.lo) * self.scale;
        P::new(q.x, SIDE as f64 - q.y)
    }

    fn place(&self, x: usize, y: usize) -> P {
        self.lo + P::new(x as f64 + 0.5, (SIDE - y) as f64 - 0.5) / self.scale
    }

    fn fill(&mut self, rings: &[Vec<P>], rgb: u32) {
        let rings: Vec<Vec<P>> = rings.iter().map(|r| r.iter().map(|&p| self.at(p)).collect()).collect();
        for y in 0..SIDE {
            let row = y as f64 + 0.5;
            let mut cuts: Vec<f64> = rings.iter().flat_map(|r| (0..r.len()).filter_map(move |i| {
                let (a, b) = (r[i], r[(i + 1) % r.len()]);
                ((a.y > row) != (b.y > row)).then(|| (b.x - a.x) * (row - a.y) / (b.y - a.y) + a.x)
            })).collect();
            cuts.sort_by(f64::total_cmp);
            for c in cuts.chunks_exact(2) {
                for x in c[0].round().clamp(0., SIDE as f64) as usize..c[1].round().clamp(0., SIDE as f64) as usize { self.rgb[y * SIDE + x] = rgb.to_be_bytes()[1..].try_into().unwrap(); }
            }
        }
    }

    fn shape(&mut self, shape: &Shape, rgb: u32) {
        for p in &shape.0 { self.fill(&p.rings, rgb); }
    }

    fn line(&mut self, line: &[P], width: f64, rgb: u32) {
        self.shape(&map_core::geom::stroke(line, width.max(1.2 / self.scale), map_core::geom::Cap::Butt), rgb);
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let views = if args.get(1).is_some_and(|a| a == "town") { 2 } else { 4 };
    let numbers: Vec<f64> = args.iter().skip(views).map(|a| a.parse().unwrap()).collect();
    assert!(!numbers.is_empty() && numbers.len().is_multiple_of(3), "environment <out> town|<region.toml> <cache> <unit> (<x> <y> <half width>)…");
    let inputs = if views == 2 { fixture::town() } else {
        let region = map_ingest::Region::read(Path::new(&args[1])).unwrap();
        let library = map_ingest::Library::open(&region, Path::new(&args[2])).unwrap();
        library.inputs(region.units[args[3].parse::<usize>().unwrap()]).unwrap()
    };
    let (roads, ground) = map_roads::build(&inputs);
    let clock = Instant::now();
    let env = map_environment::build(&inputs, &roads, &ground);
    let count = |m: Model| env.props.iter().filter(|p| p.model == m).count();
    eprintln!("{} in {:.2?}: {} buildings, {} barriers, {} layers of land, {} of water", inputs.frame.tile, clock.elapsed(), env.buildings.len(), env.barriers.len(), env.land.len(), env.water.len());
    for m in [Model::TreeBroadleaf, Model::TreeConifer, Model::TreePalm, Model::Shrub, Model::Lamp, Model::TrafficLight, Model::SignCrossing, Model::Bollard, Model::Bench, Model::BusShelter, Model::BicycleRack] {
        eprintln!("  {m:?}: {}", count(m));
    }
    for (shape, h) in env.water.iter().filter(|w| w.0.area() > 400.) { eprintln!("  water {:.0} m² at {h:.2} m", shape.area()); }
    for n in env.notes.iter().take(25) { eprintln!("  {:.0} {}", n.at, n.text); }
    for (i, view) in numbers.chunks_exact(3).enumerate() {
        draw(&inputs, &roads, &env, P::new(view[0], view[1]), view[2], &format!("{}{i}.ppm", args[0]));
    }
}

fn draw(inputs: &Inputs, roads: &Roads, env: &Environment, middle: P, half: f64, path: &str) {
    let lo = middle - half;
    let mut c = Canvas { lo, scale: SIDE as f64 / (2. * half), rgb: vec![[0xd6, 0xd2, 0xc6]; SIDE * SIDE] };
    for (material, shape) in &env.land {
        c.shape(shape, match material {
            Material::Grass => 0xa5c882, Material::Woodland => 0x6f9a5c, Material::Farmland => 0xd8cf96, Material::Sand => 0xe8d9a8, Material::Rock => 0x9c958a,
            Material::Gravel => 0xbfb39c, Material::Paving => 0xd9c8c8, Material::Asphalt => 0x9a9aa2, Material::Pitch => 0xc47a5a, Material::Ballast => 0x7a6a62,
            Material::Rail => 0x202020, Material::Water => 0x5a9ad8, _ => 0xff00ff,
        });
    }
    for (shape, _) in &env.water { c.shape(shape, 0x78b4e6); }
    c.shape(&roads.sidewalk, 0xf0f0f0);
    c.shape(&roads.asphalt, 0x606068);
    c.shape(&roads.island, 0xe0d8a0);
    for d in &roads.decks { c.shape(&d.outline, if d.structure == map_core::Structure::Bridge { 0x8088a8 } else { 0xb8a8c8 }); }
    for b in &env.buildings {
        c.fill(&b.polygon.rings, b.roof_rgb);
        for r in &b.polygon.rings { c.line(&r.iter().chain(r.first()).copied().collect::<Vec<_>>(), 0.3, if b.min_height > 0. { 0x2040ff } else { 0x402018 }); }
    }
    for b in &env.barriers { c.line(&b.line, b.thickness, if b.material == Material::Woodland { 0x2f6a20 } else { 0xb03090 }); }
    for p in &env.props {
        let tree = match p.model { Model::TreeBroadleaf => 0x4f9a3a, Model::TreeConifer => 0x1f5a40, Model::TreePalm => 0xa8c020, Model::Shrub => 0x7ab050, _ => 0 };
        let round = |r: f64| vec![(0..14).map(|i| p.at + P::from_angle(f64::from(i) * 0.449) * r).collect::<Vec<P>>()];
        if tree != 0 {
            c.fill(&round(p.width / 2.), tree);
            c.fill(&round(0.3), 0x3a2010);
            continue;
        }
        let rgb = match p.model { Model::Lamp => 0xffe000, Model::TrafficLight => 0xff2010, Model::SignCrossing => 0x1040ff, Model::Bollard => 0xff8000, Model::BusShelter => 0x00d0d0, _ => 0xe000e0 };
        c.fill(&round(0.7), rgb);
        c.line(&[p.at, p.at + P::new(p.yaw.sin(), p.yaw.cos()) * 2.5], 0.35, rgb);
    }
    let photo = inputs.photo.as_ref();
    let mut out = std::io::BufWriter::new(std::fs::File::create(path).unwrap());
    writeln!(out, "P6 {} {SIDE} 255", if photo.is_some() { 2 * SIDE } else { SIDE }).unwrap();
    for y in 0..SIDE {
        for x in 0..SIDE { out.write_all(&c.rgb[y * SIDE + x]).unwrap(); }
        for x in 0..SIDE * usize::from(photo.is_some()) {
            let rgb = photo.and_then(|photo| photo.at(c.place(x, y))).unwrap_or_default();
            out.write_all(&rgb.map(|v| v as u8)).unwrap();
        }
    }
}
