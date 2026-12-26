//! Replays the road snap on a recording against cached imagery:
//! `FSDVIZ_FSDLOG=drive.fsdv2 FSDVIZ_TILES=dir FSDVIZ_TIMES=59,62 cargo test --release --features native --lib snap_replay -- --ignored --nocapture`.
//! `FSDVIZ_TIMES=a..b` looks every 250 ms like the viewer; `FSDVIZ_PNG=1` writes
//! top-down views. Missing tiles go to `$FSDVIZ_TILES/need.txt` (`url path`
//! per line, z19); fetch them and run again. `FSDVIZ_GOOGLE_SESSION` (from
//! `createSession` with the built-in key) replays on Google imagery.
use super::photos::{lane_edges, Photos};
use crate::scenery::snap::{photo::{estimate, Field, Luma}, Clock, Observation};
use std::rc::Rc;
use crate::analysis::geo::Registration;
use crate::analysis::pose::{display_pose, poses_at};
use crate::scenery::tile::{around, google_tile_url, imagery_source};
use crate::scenery::Google;

fn recording() -> crate::log::model::Log {
    let bytes = std::fs::read(std::env::var("FSDVIZ_FSDLOG").unwrap()).unwrap();
    let mut builder = crate::log::LogBuilder::new();
    for chunk in bytes.chunks(1 << 20) {
        builder.push(chunk);
    }
    builder.finish().unwrap()
}

#[test]
#[ignore = "needs FSDVIZ_FSDLOG and FSDVIZ_TILES"]
fn snap_replay() {
    let log = recording();
    let dir = std::path::PathBuf::from(std::env::var("FSDVIZ_TILES").unwrap());
    let times: Vec<f64> = std::env::var("FSDVIZ_TIMES").unwrap().split(',').filter_map(|t| t.parse().ok()).collect();
    let mut registration = Registration::default();
    let mut need = String::new();
    let session = std::env::var("FSDVIZ_GOOGLE_SESSION").ok();
    let google = if session.is_some() { Google::On } else { Google::Off };
    let mut snap = crate::scenery::snap::Snap::default();
    // FSDVIZ_TIMES=a..b: every 250 ms through the lock, as the viewer looks.
    let times = match std::env::var("FSDVIZ_TIMES").unwrap().split_once("..") {
        Some((a, b)) => {
            let (a, b): (f64, f64) = (a.parse().unwrap(), b.parse().unwrap());
            (0..((b - a) * 4.) as usize).map(|i| a + i as f64 * 0.25).collect()
        }
        None => times,
    };
    for t in times {
        let poses = poses_at(&log.poses, &log.route, t);
        let Some(pose) = display_pose(&log, poses, t, false) else { eprintln!("{t}: no pose"); continue };
        let Some(geo) = registration.at(&log.route, poses, Some(&pose), t) else { eprintln!("{t}: no geo"); continue };
        let raw = geo.corrected(0., 0., 0.);
        let (lat, lon) = geo.car();
        let mut photos = Photos::default();
        for tile in around(lat, lon, 90., 19, 64) {
            let source = imagery_source(tile, google);
            let path = dir.join(format!("{source:?}-{}-{}-{}.jpg", tile.z, tile.x, tile.y));
            let Ok(bytes) = std::fs::read(&path) else {
                let url = match &session {
                    Some(s) => google_tile_url(tile, s, &std::env::var("FSDVIZ_GOOGLE_TILES_KEY").unwrap()),
                    None => source.url(tile, None).unwrap(),
                };
                need += &format!("{url} {}\n", path.display());
                continue;
            };
            let img = image::load_from_memory(&bytes).unwrap().to_rgba8();
            let luma = Rc::new(Luma::from_rgba(img.width(), img.height(), img.as_raw()));
            let corners = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)].map(|(u, v)| {
                let (lat, lon) = tile.lat_lon(u, v);
                let s = raw.to_scene(lat, lon);
                [s.x, s.z]
            });
            photos.add(&corners, [0., 0., 1., 1.], luma);
        }
        let edges = lane_edges(&log, t);
        let e = estimate(&photos, &edges);
        snap.step(t, t * 1000., geo.quality, Observation::Sample(e), Clock::Wall);
        let i = log.lanes.packets.sample(t).unwrap();
        let styles: Vec<_> = log.lanes.packets.items(i).iter().map(|l| (l.ego, l.styles)).collect();
        eprintln!("{t}: {lat:.6},{lon:.6} q={:.2} err={:.1} tiles={} styles={styles:?} → {e:?} snap={:.2}/{:.2}", geo.quality, geo.error, photos.0.len(), snap.right, snap.confidence);
        for edge in &edges {
            let near = edge.points.iter().min_by(|a, b| a[1].abs().total_cmp(&b[1].abs()));
            eprintln!("   edge painted={} x@car={:?} n={}", edge.painted, near.map(|p| p[0]), edge.points.len());
        }
        if std::env::var("FSDVIZ_PNG").is_err() { continue; }
        // Top-down view: x −15..15 m, z −70..20 m at 10 cm; edges red
        // where drawn uncorrected, green where the estimate puts the photo.
        let (w, h) = (300u32, 900u32);
        let mut out = image::RgbImage::new(w, h);
        for py in 0..h {
            for px in 0..w {
                let (x, z) = (f64::from(px) * 0.1 - 15., f64::from(py) * 0.1 - 70.);
                let l = photos.luma(x, z).unwrap_or(0.) as u8;
                out.put_pixel(px, py, image::Rgb([l, l, l]));
            }
        }
        let mut mark = |x: f64, z: f64, c: [u8; 3]| {
            let (px, py) = (((x + 15.) * 10.) as i64, ((z + 70.) * 10.) as i64);
            if (0..i64::from(w)).contains(&px) && (0..i64::from(h)).contains(&py) {
                out.put_pixel(px as u32, py as u32, image::Rgb(c));
            }
        };
        for edge in &edges {
            for w in edge.points.windows(2) {
                for s in 0..200 {
                    let f = f64::from(s) / 200.;
                    let p = [w[0][0] + (w[1][0] - w[0][0]) * f, w[0][1] + (w[1][1] - w[0][1]) * f];
                    mark(p[0], p[1], if edge.painted { [255, 0, 0] } else { [255, 160, 0] });
                    if let Some(e) = e {
                        // In uncorrected photo coordinates, lanes sit at x − right.
                        mark(p[0] - e.right + e.yaw.tan() * -p[1], p[1], [0, 255, 0]);
                    }
                }
            }
        }
        for dz in -10..10 { mark(0., f64::from(dz) * 0.1, [0, 128, 255]); }
        out.save(dir.join(format!("snap-{t}.png"))).unwrap();
    }
    std::fs::write(dir.join("need.txt"), need).unwrap();
}
