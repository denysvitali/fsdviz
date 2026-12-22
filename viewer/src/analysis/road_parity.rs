//! Env-gated parity of the road surface analysis with the TypeScript viewer
//! on real recordings (never committed: private drive data). The goldens
//! come from a throwaway vitest dumper (`road-<name>.json` and `.bin`).
//!
//! `FSDVIZ_FSDLOG=town.fsdv2 FSDVIZ_GOLDEN=road-town.json cargo test --release --lib road_parity -- --ignored --nocapture`
use std::io::Read;

use serde_json::Value as J;

use super::distant_road::DistantRoad;
use super::footprints::footprints;
use super::surface::Surface;
use super::terrain::{ScanAverages, ScanChannel, Timeline, COUNT};
use crate::log::{Log, LogBuilder};

fn hash(bytes: &[u8]) -> (u32, u64) {
    let mut h: u32 = 0x811c9dc5;
    for &b in bytes {
        h = (h ^ b as u32).wrapping_mul(16777619);
    }
    (h, bytes.iter().map(|&b| b as u64).sum())
}

fn same_hash(j: &J, bytes: &[u8]) -> bool {
    let (h, s) = hash(bytes);
    j[0].as_u64() == Some(h as u64) && j[1].as_u64() == Some(s)
}

fn f(j: &J) -> f64 {
    j.as_f64().unwrap_or(f64::NAN)
}

fn load(path: &str) -> Log {
    let mut file = std::fs::File::open(path).unwrap();
    let mut b = LogBuilder::new();
    let mut chunk = vec![0; 1 << 20];
    loop {
        let n = file.read(&mut chunk).unwrap();
        if n == 0 {
            break;
        }
        b.push(&chunk[..n]);
    }
    b.finish().unwrap()
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-9 * (1.0 + a.abs().max(b.abs())) || (a.is_nan() && b.is_nan())
}

#[test]
#[ignore = "needs FSDVIZ_FSDLOG and FSDVIZ_GOLDEN recordings"]
fn road_parity() {
    let log = load(&std::env::var("FSDVIZ_FSDLOG").expect("FSDVIZ_FSDLOG"));
    let golden = std::env::var("FSDVIZ_GOLDEN").expect("FSDVIZ_GOLDEN");
    let ts: J = serde_json::from_reader(std::io::BufReader::new(std::fs::File::open(&golden).unwrap())).unwrap();
    let bin = std::fs::read(golden.replace(".json", ".bin")).unwrap_or_default();
    let started = std::time::Instant::now();
    let tl = Timeline::new(&log);
    let built = started.elapsed();
    let mut bad: Vec<String> = vec![];
    let mut fail = |what: String| {
        if bad.len() < 40 {
            println!("MISMATCH {what}");
        }
        bad.push(what);
    };

    // Timeline.
    let scans = ts["scans"].as_array().unwrap();
    if scans.len() != tl.scans.len() {
        fail(format!("scans {} vs {}", tl.scans.len(), scans.len()));
    }
    for (i, (s, j)) in tl.scans.iter().zip(scans).enumerate() {
        let pose_ok = match (s.pose, j[3].as_array()) {
            (None, None) => true,
            (Some(p), Some(q)) => [p.time, p.east, p.north, p.heading, p.meters].iter().zip(q).all(|(a, b)| close(*a, f(b))),
            _ => false,
        };
        let points = s.points.map_or(-1, |p| p as i64);
        if !close(s.time, f(&j[0])) || (s.gap as u64) != j[1].as_u64().unwrap() || Some(points) != j[2].as_i64() || !pose_ok {
            fail(format!("scan {i}: {s:?} vs {j}"));
        }
    }
    let keys = ts["keys"].as_array().unwrap();
    if keys.len() != tl.keys.len() {
        fail(format!("keys {} vs {}", tl.keys.len(), keys.len()));
    }
    for (k, j) in tl.keys.iter().zip(keys) {
        if !close(k.time, f(&j[0])) || !close(k.end, f(&j[1])) || Some(k.first as u64) != j[2].as_u64() || Some(k.last as u64) != j[3].as_u64() {
            fail(format!("key {k:?} vs {j}"));
        }
    }
    let anchors: Vec<u64> = ts["anchors"].as_array().unwrap().iter().map(|a| a.as_u64().unwrap()).collect();
    if anchors != tl.anchors.iter().map(|k| k.first as u64).collect::<Vec<_>>() {
        fail(format!("anchors: {} vs {}", tl.anchors.len(), anchors.len()));
    }

    // Poses, brackets and rear windows at sample times.
    let triple = |b: Option<super::terrain::Brackets>, j: &J| match (b, j.as_array()) {
        (None, None) => true,
        (Some(b), Some(q)) => Some(b.a.first as u64) == q[0].as_u64() && Some(b.b.first as u64) == q[1].as_u64() && close(b.mix, f(&q[2])),
        _ => false,
    };
    let samples = ts["samples"].as_array().unwrap();
    for s in samples {
        let t = f(&s["t"]);
        let pose = tl.pose_at(&log, t);
        let pose_ok = match (pose, s["pose"].as_array()) {
            (None, None) => true,
            (Some(p), Some(q)) => [p.time, p.east, p.north, p.heading, p.meters].iter().zip(q).all(|(a, b)| close(*a, f(b))),
            _ => false,
        };
        let br = tl.brackets(&log, t, pose.as_ref());
        let rear = br.and_then(|_| tl.rear_window(pose.as_ref()));
        if !pose_ok || !triple(br, &s["br"]) || !triple(rear, &s["rear"]) {
            fail(format!("sample {t}: {pose:?} {br:?} {rear:?} vs {s}"));
        }
    }

    // Averages, footprints, surface encoding.
    let mut avg = ScanAverages::new(false);
    let (mut full, mut fast) = (Surface::new(false), Surface::new(true));
    let mut out: [Vec<u8>; 3] = std::array::from_fn(|_| vec![0; COUNT]);
    let mut blobs = 0;
    let mut diffs = vec![];
    let t_avg = std::time::Instant::now();
    let entries = ts["averages"].as_array().unwrap();
    for e in entries {
        let first = e["first"].as_u64().unwrap();
        let key = *tl.anchors.iter().find(|k| k.first as u64 == first).unwrap();
        let scan = log.raster.value(tl.scan(&key).raster as usize);
        let mut has = [false; 3];
        for ch in ScanChannel::ALL {
            if ch.blob(scan).is_none() {
                continue;
            }
            let name = ["pixels", "area", "feature"][ch as usize];
            match avg.read(ch, &log, &tl, &key, &mut out[ch as usize]) {
                Ok(()) => {
                    has[ch as usize] = true;
                    if !same_hash(&e[name], &out[ch as usize]) {
                        fail(format!("anchor {first} {name} average"));
                    }
                }
                Err(_) if e[name] == "err" => {}
                Err(_) => fail(format!("anchor {first} {name} read failed")),
            }
        }
        let [pixels, area, _] = &mut out;
        let t = key.time;
        let tracks = log.tracks.sample(t).map_or(&[][..], |i| log.tracks.items(i));
        if has[1] {
            let bays = log.autopark.sample(t).map_or(&[][..], |i| log.autopark.items(i));
            let speed = log.speed.sample(t).map(|&v| v as f64);
            let yaw = log.motion.sample(t).map(|m| m.yaw_rate as f64);
            footprints(area, tracks, bays, Some(pixels), speed, yaw);
            if !same_hash(&e["footArea"], area) || !same_hash(&e["footEdges"], pixels) {
                fail(format!("anchor {first} footprints"));
            }
        }
        // Byte-level diff against the full rasters (pixels, area pairs, as
        // stamped with footprints).
        if has[1] && blobs < 6 && bin.len() >= (blobs + 2) * COUNT {
            for (k, rs) in [&pixels[..], &area[..]].into_iter().enumerate() {
                let ts = &bin[(blobs + k) * COUNT..][..COUNT];
                let n = ts.iter().zip(rs).filter(|(a, b)| a != b).count();
                let max = ts.iter().zip(rs).map(|(a, b)| a.abs_diff(*b)).max().unwrap();
                diffs.push(format!("anchor {first} ch{k}: {n} cells differ (max {max})"));
            }
            blobs += 2;
        }
        let points = tl.scan(&key).points.map(|p| (&log.points, p as usize));
        let area = has[1].then_some(&area[..]);
        full.update(0, pixels, tracks, points, area);
        fast.update(0, pixels, tracks, points, area);
        let profile: Vec<u8> = fast.layers[0].profile.iter().flat_map(|v| v.to_le_bytes()).collect();
        if !same_hash(&e["full"], &full.layers[0].data) {
            fail(format!("anchor {first} full surface"));
        }
        if !same_hash(&e["fast"], &fast.layers[0].data) || !same_hash(&e["profile"], &profile) {
            fail(format!("anchor {first} fast surface"));
        }
    }
    let averaged = t_avg.elapsed();

    // Distant road mosaic.
    let mut road = DistantRoad::default();
    for m in ts["mosaics"].as_array().unwrap() {
        let (cx, cz) = (f(&m["cx"]), f(&m["cz"]));
        road.update(&log, &tl, cx, cz, 0.0, f64::INFINITY);
        if !same_hash(&m["hash"], road.asphalt()) {
            fail(format!("mosaic at {}", f(&m["t"])));
        }
    }
    println!(
        "{golden}: {} scans, {} keys, {} anchors (timeline {built:.2?}), {} samples, {} anchors averaged+encoded in {averaged:.2?}",
        tl.scans.len(),
        tl.keys.len(),
        tl.anchors.len(),
        samples.len(),
        entries.len()
    );
    for d in diffs {
        println!("  {d}");
    }
    assert!(bad.is_empty(), "{} mismatches", bad.len());
}
