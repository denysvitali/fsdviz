//! Compare photographed paint with the actual surface of a saved render.
mod diff;
mod raster;

use crate::{current, store::Result, Options};
use map_core::{Frame, P};
use map_format::{TileId, UNIT};
use map_ingest::{Library, Region};
use raster::{ASPHALT, OTHER, PAVING, WHITE, YELLOW};
use std::{collections::BTreeMap, fs, io::Write, path::Path};

fn png(path: &Path, n: usize, pixels: &[[u8; 3]]) -> Result<()> {
    let mut encoder = png::Encoder::new(std::io::BufWriter::new(fs::File::create(path)?), n as u32, n as u32);
    encoder.set_color(png::ColorType::Rgb);
    encoder.write_header()?.write_image_data(pixels.as_flattened())?;
    Ok(())
}

fn point(center: P, n: usize, x: usize, y: usize) -> P {
    let r = (n as f64 - 1.) / 2.;
    center + P::new(x as f64 - r, r - y as f64) * 0.1
}

fn site(s: &str) -> Result<(TileId, P, usize)> {
    let v: Vec<_> = s.split(',').collect();
    let [lat, lon, width] = v[..] else { return Err("expected LAT,LON,METRES".into()) };
    let (lat, lon, width) = (lat.parse::<f64>()?, lon.parse::<f64>()?, width.parse::<usize>()?);
    if !(-85. ..=85.).contains(&lat) || !(-180. ..180.).contains(&lon) || !(8..=200).contains(&width) {
        return Err(format!("invalid coordinates or width (8–200 metres): {s}").into());
    }
    let id = TileId::containing(lat.to_radians(), lon.to_radians(), UNIT);
    Ok((id, Frame::new(id).project(lat, lon), width * 10))
}

/// True if the completed audit found differences. Keep input failures
/// distinct from the review status returned to CI.
pub(super) fn run(o: &Options, region: &Region, partitioned: bool, sites: &[String], out: &Path) -> Result<bool> {
    if sites.is_empty() {
        return Err("supply at least one LAT,LON,METRES".into());
    }
    let mut groups = BTreeMap::<_, Vec<_>>::new();
    for (i, s) in sites.iter().enumerate() {
        let (unit, center, n) = site(s)?;
        groups.entry(unit).or_default().push((i, center, n));
    }
    let snapshot = current(o)?;
    let tiles = o.store.tiles(&snapshot)?;
    // The regional build distributes the same list across its parts.
    // Outside a partitioned build, never silently skip requested sites.
    if partitioned {
        // Neighbouring parts also carry terrain-only overview tiles.
        groups.retain(|unit, _| tiles.get(unit).is_some_and(|t| t.semantic.is_some()));
        if groups.is_empty() {
            println!("No comparison sites in this part");
            return Ok(false);
        }
    }
    let library = Library::open(region, &o.cache)?;
    fs::create_dir_all(out)?;
    let mut page = fs::File::create(out.join("index.html"))?;
    writeln!(page, "{}", include_str!("compare/report.html"))?;
    writeln!(page, "<small>Snapshot {}</small>", map_format::object::snapshot_id(&prost::Message::encode_to_vec(&snapshot)))?;
    let mut csv = fs::File::create(out.join("differences.csv"))?;
    writeln!(csv, "site,kind,colour,latitude,longitude,area_m2,left_px,top_px,right_px,bottom_px")?;
    let mut failed = 0;
    let mut checked = 0;
    for (unit, group) in groups {
        if !library.units().contains(&unit) {
            return Err(format!("{unit} outside the cached region").into());
        }
        let inputs = library.inputs(unit)?;
        let photo = inputs.photo.as_ref().ok_or_else(|| format!("{unit}: no orthophoto"))?;
        let source = &library.sources()[photo.source as usize];
        println!("{} {} · {} · {:.2} m/px", source.id, source.version, source.credit, photo.resolution);
        for (i, center, n) in group {
            let road = raster::render(&o.store, &tiles, &inputs.frame, center, n)?;
            let aerial: Vec<_> =
                (0..n * n).map(|j| photo.at(point(center, n, j % n, j / n)).unwrap_or_default().map(|v| v.round() as u8)).collect();
            let mut total = 0;
            let mut valid = 0;
            let mut lit = 0;
            for (j, &m) in road.iter().enumerate() {
                if matches!(m, ASPHALT | WHITE | YELLOW) {
                    total += 1;
                    valid += usize::from(aerial[j] != [0; 3]);
                    lit += usize::from(aerial[j].iter().any(|&v| v >= 70));
                }
            }
            let label = &sites[i];
            if photo.resolution > 0.21 {
                return Err(format!("{label}: orthophoto too coarse ({:.2} m/px)", photo.resolution).into());
            }
            if total < 400 || valid * 10 < total * 9 || lit * 4 < total {
                return Err(format!("{label}: insufficient road or orthophoto coverage ({valid}/{total} road pixels, {lit} lit)").into());
            }
            let (findings, overlay) = diff::compare(&aerial, &road, n);
            let render: Vec<_> = road
                .iter()
                .map(|&p| match p {
                    ASPHALT => [78, 81, 89],
                    WHITE => [255; 3],
                    YELLOW => [255, 202, 48],
                    OTHER => [184, 92, 99],
                    PAVING => [176, 171, 161],
                    _ => [29, 38, 48],
                })
                .collect();
            png(&out.join(format!("{i}-photo.png")), n, &aerial)?;
            png(&out.join(format!("{i}-render.png")), n, &render)?;
            png(&out.join(format!("{i}-overlay.png")), n, &overlay)?;
            println!("{i} · {label} · {} discrepancies", findings.len());
            let credit = format!("{} {} · {}", source.id, source.version, source.credit)
                .replace('&', "&amp;")
                .replace('<', "&lt;")
                .replace('>', "&gt;");
            let (lat, lon) = inputs.frame.unproject(center);
            writeln!(
                page,
                r#"<section><h2>{i} · {lat:.7}, {lon:.7} · {} m</h2>
<p>{} discrepancies · {credit} · © OpenStreetMap contributors</p>
<figure><img src="{i}-photo.png" alt="Orthophoto"><img src="{i}-render.png" alt="Road meshes"><img src="{i}-overlay.png" alt="Paint comparison"></figure>
</section>"#,
                n / 10,
                findings.len()
            )?;
            for f in &findings {
                let [l, t, r, b] = f.bounds;
                let (lat, lon) = inputs.frame.unproject(point(center, n, (l + r) / 2, (t + b) / 2));
                let colour = if f.paint == WHITE { "white" } else { "yellow" };
                writeln!(csv, "{i},{},{colour},{lat:.7},{lon:.7},{:.2},{l},{t},{r},{b}", f.kind, f.pixels as f64 / 100.)?;
            }
            checked += 1;
            failed += usize::from(!findings.is_empty());
        }
    }
    writeln!(page, "</html>")?;
    println!("Paint discrepancies at {failed}/{checked} locations · {}", out.display());
    Ok(failed > 0)
}
