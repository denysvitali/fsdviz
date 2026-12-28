//! Shows what was made of a region's photo.
//!
//! ```text
//! look REGION.toml CACHE OUT sites               crossings, 24 a sheet
//! look REGION.toml CACHE OUT missed              those only tags or rules know
//! look REGION.toml CACHE OUT decoys              zebras found where none is mapped
//! look REGION.toml CACHE OUT stops               the measured stop lines
//! look REGION.toml CACHE OUT at LAT LON METRES…  places from above
//! look REGION.toml CACHE OUT roads SKIP COUNT    100 m of random roads, straightened
//! ```
//! Writes OUT.0.png and on.
use map_core::{geom, Evidence, Id, Inputs, Marking, Markings, Material, Roads, Site, P};
use map_format::TileId;
use std::error::Error;

struct Image {
    width: usize,
    rgb: Vec<u8>,
}

impl Image {
    fn new(width: usize, height: usize) -> Self {
        Self { width, rgb: vec![0; width * height * 3] }
    }

    fn set(&mut self, x: usize, y: usize, c: [u8; 3]) {
        let i = (y * self.width + x) * 3;
        if x < self.width && i < self.rgb.len() { self.rgb[i..i + 3].copy_from_slice(&c); }
    }

    fn save(&self, path: &str) -> Result<(), Box<dyn Error>> {
        let mut encoder = png::Encoder::new(std::io::BufWriter::new(std::fs::File::create(path)?), self.width as u32, (self.rgb.len() / 3 / self.width) as u32);
        encoder.set_color(png::ColorType::Rgb);
        encoder.write_header()?.write_image_data(&self.rgb)?;
        Ok(())
    }
}

/// Metres ahead of and to the left of a view's middle, to the world and back.
struct View<'a> {
    world: &'a dyn Fn(P) -> P,
    view: &'a dyn Fn(P) -> P,
    middle: P,
    /// Metres: across and ahead, or for a road ahead and across.
    size: [f64; 2],
    /// Left to right instead of upwards.
    lying: bool,
}

/// A view with outlines: green for detected paint, orange for the rest, blue
/// for the asphalt.
fn draw(image: &mut Image, corner: [usize; 2], scale: f64, inputs: &Inputs, roads: &Roads, paint: Option<&Markings>, v: &View) {
    let [width, height] = v.size.map(|s| (s * scale) as usize);
    for i in 0..width * height {
        let (x, y) = ((i % width) as f64 / scale - v.size[0] / 2., v.size[1] / 2. - (i / width) as f64 / scale);
        let q = if v.lying { P::new(x, y) } else { P::new(y, -x) };
        let c = inputs.photo.as_ref().and_then(|p| p.at((v.world)(q))).unwrap_or_default();
        image.set(corner[0] + i % width, corner[1] + i / width, c.map(|v| v as u8));
    }
    let reach = v.size[0].hypot(v.size[1]);
    let mut trace = |ring: &[P], c: [u8; 3]| for (i, &a) in ring.iter().enumerate() {
        let b = ring[(i + 1) % ring.len()];
        let n = (a.distance(b) * scale * 1.5).ceil();
        if !geom::overlaps(geom::bounds([&a, &b]), [v.middle - reach, v.middle + reach]) { continue; }
        for k in 0..=n as usize {
            let q = (v.view)(a.lerp(b, k as f64 / n.max(1.)));
            let q = if v.lying { q } else { P::new(-q.y, q.x) };
            let (x, y) = ((v.size[0] / 2. + q.x) * scale, (v.size[1] / 2. - q.y) * scale);
            if x >= 0. && y >= 0. && x < width as f64 && y < height as f64 { image.set(corner[0] + x as usize, corner[1] + y as usize, c); }
        }
    };
    let Some(paint) = paint else { return };
    for ring in roads.asphalt.0.iter().flat_map(|p| &p.rings) { trace(ring, [60, 130, 255]); }
    for p in &paint.paint {
        let c = match p.evidence {
            Evidence::Detected if p.material == Material::PaintRed => [255, 0, 0],
            Evidence::Detected => [0, 255, 60],
            _ => [255, 130, 0],
        };
        for ring in &p.polygon.rings { trace(ring, c); }
    }
}

/// Both halves of a square around a place: the photo, then with outlines.
#[allow(clippy::too_many_arguments)]
fn square(image: &mut Image, corners: [[usize; 2]; 2], pixels: usize, inputs: &Inputs, roads: &Roads, m: &Markings, [at, along]: [P; 2], side: f64) {
    let world = |q: P| at + along * q.x + along.perp() * q.y;
    let view = |p: P| P::new((p - at).dot(along), (p - at).dot(along.perp()));
    let v = View { world: &world, view: &view, middle: at, size: [side; 2], lying: false };
    for (corner, paint) in corners.into_iter().zip([None, Some(m)]) { draw(image, corner, pixels as f64 / side, inputs, roads, paint, &v); }
}

/// Roads worth lines, straightened, in an order that has nothing to do with
/// the place.
fn straightened(out: &str, inputs: &Inputs, roads: &Roads, m: &Markings, [skip, count]: [usize; 2]) -> Result<(), Box<dyn Error>> {
    const LONG: f64 = 100.;
    const WIDE: f64 = 16.;
    let [lo, hi] = inputs.frame.bounds(inputs.frame.tile);
    let mut pieces: Vec<(u64, usize, f64)> = vec![];
    for (i, r) in roads.roads.iter().enumerate() {
        let n = geom::length(&r.line);
        if r.width < 5.5 || n < 30. || r.unpaved || r.roundabout || r.structure != map_core::Structure::Ground || matches!(r.class.as_str(), "service" | "track") { continue; }
        for k in 0..(n / LONG).ceil() as usize {
            let middle = (k as f64 + 0.5) * n / (n / LONG).ceil();
            let Some((p, _)) = geom::at(&r.line, middle) else { continue };
            if !geom::overlaps([lo, hi], [p, p]) || inputs.photo.as_ref().is_none_or(|f| f.at(p).is_none()) { continue; }
            pieces.push((((p.x * 100.) as i64 as u64 ^ (p.y * 100.) as i64 as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15), i, middle));
        }
    }
    pieces.sort_by_key(|p| p.0);
    println!("{} pieces of road", pieces.len());
    let chosen: Vec<_> = pieces.into_iter().skip(skip).take(count).collect();
    for (sheet, pieces) in chosen.chunks(4).enumerate() {
        let mut image = Image::new(1600, 4 * 420);
        for (k, &(_, road, middle)) in pieces.iter().enumerate() {
            let r = &roads.roads[road];
            let n = geom::length(&r.line);
            let place = |s: f64| geom::at(&r.line, s).unwrap_or_default();
            let world = |q: P| {
                let s = middle + q.x;
                let (p, along) = place(s);
                p + along * (s - s.clamp(0., n)) + along.perp() * q.y
            };
            let view = |p: P| {
                let (s, _) = geom::project(&r.line, p);
                let (q, along) = place(s);
                P::new(s - middle + (p - q).dot(along) * f64::from(u8::from(s < 1e-6 || s > n - 1e-6)), (p - q).dot(along.perp()))
            };
            let v = View { world: &world, view: &view, middle: place(middle).0, size: [LONG, 13.], lying: true };
            let (lat, lon) = inputs.frame.unproject(v.middle);
            println!("{sheet}.{k} {lat:.6} {lon:.6} {} | {} {:.1} m, {} lanes, {n:.0} m long, at {middle:.0}", r.name, r.class, r.width, r.lanes);
            for (half, paint) in [None, Some(m)].into_iter().enumerate() { draw(&mut image, [0, k * 420 + half * 209], WIDE, inputs, roads, paint, &v); }
        }
        image.save(&format!("{out}.{sheet}.png"))?;
    }
    Ok(())
}

/// Asks for a crossing every 25 m, away from all that are mapped.
fn decoys(roads: &mut Roads) {
    let place = |s: &Site| geom::at(&roads.roads[s.road].line, s.station).map(|a| a.0);
    let mapped: Vec<P> = roads.sites.iter().filter_map(place).collect();
    let mut sites = vec![];
    for (road, r) in roads.roads.iter().enumerate() {
        for i in 0..(geom::length(&r.line) / 25.) as usize {
            let site = Site { id: Id(0), road, station: 12.5 + 25. * i as f64, zebra: false, signals: false, island: false };
            if place(&site).is_some_and(|p| mapped.iter().all(|m| m.distance(p) > 20.)) { sites.push(site); }
        }
    }
    roads.sites = sites;
}

fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [region, cache, out, mode, rest @ ..] = &args[..] else { return Err("see the source".into()) };
    let region = map_ingest::Region::read(region.as_ref())?;
    let library = map_ingest::Library::open(&region, cache.as_ref())?;
    let number = |i: usize| rest.get(i).map(|v| v.parse::<f64>()).transpose();
    if mode == "at" {
        if rest.is_empty() || !rest.len().is_multiple_of(3) { return Err("expected LAT LON METRES triples".into()); }
        // Each unit has its own frame and photo. Keep only one in memory.
        let mut places = std::collections::BTreeMap::new();
        for (k, place) in rest.chunks_exact(3).enumerate() {
            let [lat, lon, side] = [0, 1, 2].map(|i| place[i].parse::<f64>());
            let (lat, lon, side) = (lat?, lon?, side?);
            if !(-85. ..=85.).contains(&lat) || !(-180. ..=180.).contains(&lon) || !side.is_finite() || side <= 0. {
                return Err("invalid coordinates or side length".into());
            }
            let unit = TileId::containing(lat.to_radians(), lon.to_radians(), 14);
            places.entry(unit).or_insert_with(Vec::new).push((k, lat, lon, side));
        }
        for (unit, views) in places {
            let inputs = library.inputs(unit)?;
            let (roads, _) = map_roads::build(&inputs);
            let m = map_markings::build(&inputs, &roads);
            for (k, lat, lon, side) in views {
                let at = inputs.frame.project(lat, lon);
                let mut image = Image::new(1610, 800);
                square(&mut image, [[0, 0], [810, 0]], 800, &inputs, &roads, &m, [at, P::Y], side);
                image.save(&format!("{out}.{k}.png"))?;
            }
        }
        return Ok(());
    }
    let unit = TileId::containing(region.start.0.to_radians(), region.start.1.to_radians(), 14);
    let inputs = library.inputs(unit)?;
    let (mut roads, _) = map_roads::build(&inputs);
    if mode == "decoys" { decoys(&mut roads); }
    let clock = std::time::Instant::now();
    let m = map_markings::build(&inputs, &roads);
    println!("{unit}: {} roads, {} sites, {} polygons in {:.1?}", roads.roads.len(), roads.sites.len(), m.paint.len(), clock.elapsed());
    if mode == "roads" { return straightened(out, &inputs, &roads, &m, [number(0)?.unwrap_or(0.) as usize, number(1)?.unwrap_or(24.) as usize]); }
    if mode == "stops" {
        let stops: Vec<_> = m.paint.iter().filter(|p| p.kind == Marking::Stop && p.evidence == Evidence::Detected).collect();
        for (sheet, stops) in stops.chunks(24).enumerate() {
            let mut image = Image::new(6 * 330, 8 * 330);
            for (k, p) in stops.iter().enumerate() {
                let at = p.polygon.centroid();
                let ring = &p.polygon.rings[0];
                let edge = (0..ring.len()).map(|i| ring[(i + 1) % ring.len()] - ring[i]).max_by(|a, b| a.length().total_cmp(&b.length())).unwrap_or(P::X);
                println!("{sheet}.{k:<2} {:.2} {:?}", p.confidence, inputs.frame.unproject(at));
                square(&mut image, [0, 1].map(|half| [k % 6 * 330, (k / 6 * 2 + half) * 330]), 324, &inputs, &roads, &m, [at, edge.perp().normalize()], 24.);
            }
            image.save(&format!("{out}.{sheet}.png"))?;
        }
        return Ok(());
    }
    let [lo, hi] = inputs.frame.bounds(unit);
    let shown: Vec<usize> = (0..roads.sites.len()).filter(|&i| geom::overlaps([lo, hi], [m.crossings[i].at; 2])).collect();
    let seen = |i: &&usize| m.crossings[**i].evidence == Evidence::Detected;
    println!("{} of {} crossings detected", shown.iter().filter(seen).count(), shown.len());
    let shown: Vec<usize> = shown.into_iter().filter(|i| mode != "decoys" || seen(&i)).collect();
    for kind in [Marking::Lane, Marking::Edge, Marking::Cycle, Marking::Bus, Marking::Stop] {
        let of = |e: bool| m.paint.iter().filter(|p| p.kind == kind && (p.evidence == Evidence::Detected) == e).count();
        println!("{kind:?}: {} detected, {} not", of(true), of(false));
    }
    let shown: Vec<usize> = shown.into_iter().filter(|i| mode != "missed" || m.crossings[*i].zebra && !seen(&i)).collect();
    for (sheet, sites) in shown.chunks(24).enumerate() {
        let mut image = Image::new(6 * 330, 8 * 330);
        for (k, &i) in sites.iter().enumerate() {
        let (s, c) = (&roads.sites[i], &m.crossings[i]);
        let (lat, lon) = inputs.frame.unproject(c.at);
        let tags = inputs.features.binary_search_by_key(&Id(s.id.0), |f| f.id).ok().map(|j| &inputs.features[j].tags);
        println!("{sheet}.{k:<2} {:?} {} bars {:.2} | {lat:.6} {lon:.6} {} {:.1} m | {}{}{}| {}", c.evidence, c.stripes, c.confidence, roads.roads[s.road].name, roads.roads[s.road].width,
            if s.zebra { "zebra " } else { "" }, if s.signals { "signals " } else { "" }, if s.island { "island " } else { "" },
            tags.map(|t| t.iter().filter(|t| t.0.starts_with("crossing")).map(|t| format!("{}={} ", t.0, t.1)).collect::<String>()).unwrap_or_default());
        let at = geom::at(&roads.roads[s.road].line, s.station).map_or(c.at, |a| a.0);
        square(&mut image, [0, 1].map(|half| [k % 6 * 330, (k / 6 * 2 + half) * 330]), 324, &inputs, &roads, &m, [at, c.along], 24.);
    }
    image.save(&format!("{out}.{sheet}.png"))?;
    }
    Ok(())
}
