//! Fetches a region and says what is known about each of its units:
//! `cargo run --release -p map-ingest --example inspect -- regions/ch/lugano.toml <cache>`
use map_core::{Evidence, Geometry, Sheet};
use map_ingest::{fetch, Error, Library, Region};
use std::path::Path;
use std::time::Instant;

fn main() -> Result<(), Error> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [region, cache] = &args[..] else { return Err(Error("Usage: inspect <region.toml> <cache>".into())) };
    let region = Region::read(Path::new(region))?;
    let clock = Instant::now();
    for s in fetch(&region, Path::new(cache))? { println!("{:12} {:24} {}", s.id, s.version, s.credit); }
    println!("fetched in {:.1?}", clock.elapsed());
    let clock = Instant::now();
    let library = Library::open(&region, Path::new(cache))?;
    println!("opened in {:.1?}, {} distant tiles, missing {:?}", clock.elapsed(), library.backdrop().len(), library.missing());
    for &unit in &region.units {
        let clock = Instant::now();
        let digest = library.digest(unit)?;
        println!("{unit}: digest {:02x}{:02x}… in {:.1?}", digest[0], digest[1], clock.elapsed());
        let clock = Instant::now();
        let inputs = library.inputs(unit)?;
        println!("  inputs in {:.1?}", clock.elapsed());
        let count = |f: &dyn Fn(&map_core::Feature) -> bool| inputs.features.iter().filter(|x| f(x)).count();
        println!(
            "  {} features: {} points, {} lines, {} areas, {} surveyed, {} highways, {} buildings", inputs.features.len(),
            count(&|f| matches!(f.geometry, Geometry::Point(_))), count(&|f| matches!(f.geometry, Geometry::Line(_))),
            count(&|f| matches!(f.geometry, Geometry::Area(_))), count(&|f| f.evidence == Evidence::Surveyed),
            count(&|f| f.tag("highway").is_some() && matches!(f.geometry, Geometry::Line(_))), count(&|f| f.tag("building").is_some()),
        );
        let known: Vec<f32> = inputs.terrain.heights.iter().copied().filter(|h| h.is_finite()).collect();
        let (lo, hi) = known.iter().fold((f32::MAX, f32::MIN), |(a, b), &h| (a.min(h), b.max(h)));
        println!("  terrain {}² at {} m, {} unknown, {lo:.1} to {hi:.1} m", inputs.terrain.columns, inputs.terrain.step, inputs.terrain.heights.len() - known.len());
        for sheet in inputs.photo.iter().flat_map(|p| &p.sheets) {
            let blocks = sheet.blocks.iter().flatten().count();
            println!("  photo {} of {} blocks, {} MB, {:.3} m", blocks, sheet.blocks.len(), (blocks * Sheet::BLOCK * Sheet::BLOCK * 3) >> 20, sheet.matrix.determinant().abs().sqrt().recip());
        }
    }
    for &tile in library.backdrop() {
        let relief = library.relief(tile, 128)?;
        let Some(relief) = relief else { println!("{tile}: no relief"); continue };
        let (lo, hi) = relief.heights.iter().fold((f32::MAX, f32::MIN), |(a, b), &h| (a.min(h), b.max(h)));
        println!("{tile}: {lo:.0} to {hi:.0} m, {} colours", relief.rgb.len());
    }
    Ok(())
}
