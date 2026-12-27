//! Shows what was made of a region's photo.
//!
//! ```text
//! look REGION.toml CACHE OUT.png sites               crossings, 24 a sheet
//! look REGION.toml CACHE OUT.png missed              those only tags or rules know
//! look REGION.toml CACHE OUT.png decoys              zebras found where none is mapped
//! look REGION.toml CACHE OUT.png at LAT LON METRES…  places from above
//! ```
//! With several images, OUT.png.0 and on.
use map_core::{geom, Evidence, Frame, Id, Inputs, Marking, Markings, Material, Roads, Site, P};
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

/// `side` metres around a place, with outlines: green for detected paint,
/// orange for the rest, blue for the asphalt.
#[allow(clippy::too_many_arguments)]
fn draw(image: &mut Image, corner: [usize; 2], pixels: usize, inputs: &Inputs, roads: &Roads, paint: Option<&Markings>, [at, along]: [P; 2], side: f64) {
    let scale = pixels as f64 / side;
    for i in 0..pixels * pixels {
        let q = P::new((i % pixels) as f64 / scale - side / 2., side / 2. - (i / pixels) as f64 / scale);
        let c = inputs.photo.as_ref().and_then(|p| p.at(at - along.perp() * q.x + along * q.y)).unwrap_or_default();
        image.set(corner[0] + i % pixels, corner[1] + i / pixels, c.map(|v| v as u8));
    }
    let mut trace = |ring: &[P], c: [u8; 3]| for (i, &a) in ring.iter().enumerate() {
        let b = ring[(i + 1) % ring.len()];
        let n = (a.distance(b) * scale * 1.5).ceil();
        if !geom::overlaps(geom::bounds([&a, &b]), [at - side, at + side]) { continue; }
        for k in 0..=n as usize {
            let d = a.lerp(b, k as f64 / n.max(1.)) - at;
            let (x, y) = ((side / 2. - d.dot(along.perp())) * scale, (side / 2. - d.dot(along)) * scale);
            if x >= 0. && y >= 0. && x < pixels as f64 && y < pixels as f64 { image.set(corner[0] + x as usize, corner[1] + y as usize, c); }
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
    let place = if mode == "at" { number(0)?.zip(number(1)?) } else { None };
    let (lat, lon) = place.unwrap_or((region.start.0, region.start.1));
    let unit = TileId::containing(lat.to_radians(), lon.to_radians(), 14);
    let inputs = library.inputs(unit)?;
    let (mut roads, _) = map_roads::build(&inputs);
    if mode == "decoys" { decoys(&mut roads); }
    let clock = std::time::Instant::now();
    let m = map_markings::build(&inputs, &roads);
    println!("{unit}: {} roads, {} sites, {} polygons in {:.1?}", roads.roads.len(), roads.sites.len(), m.paint.len(), clock.elapsed());
    if mode == "at" {
        for (k, place) in rest.chunks_exact(3).enumerate() {
            let [lat, lon, side] = [0, 1, 2].map(|i| place[i].parse::<f64>());
            let at = Frame::new(unit).project(lat?, lon?);
            let mut image = Image::new(1610, 800);
            for (i, paint) in [None, Some(&m)].into_iter().enumerate() { draw(&mut image, [i * 810, 0], 800, &inputs, &roads, paint, [at, P::Y], side.clone()?); }
            image.save(&format!("{out}.{k}"))?;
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
        for (half, paint) in [None, Some(&m)].into_iter().enumerate() {
            draw(&mut image, [k % 6 * 330, (k / 6 * 2 + half) * 330], 324, &inputs, &roads, paint, [at, c.along], 24.);
        }
    }
    image.save(&format!("{out}.{sheet}"))?;
    }
    Ok(())
}
