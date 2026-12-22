//! Env-gated parity of markings, cycle lanes, crossings, signal heads,
//! barriers and road symbols with the TypeScript viewer on real recordings
//! (never committed: private drive data). `FSDVIZ_GOLDEN` comes from a
//! throwaway TypeScript dumper over the same file.
//!
//! `FSDVIZ_FSDLOG=town.fsdv2 FSDVIZ_GOLDEN=paint-town.json cargo test --release --lib paint_parity -- --ignored --nocapture`
use std::io::Read;

use serde_json::Value as J;

use super::barriers::raised_edges;
use super::crossings::Crossings;
use super::markings::{cycle_lanes, trace_packet, Line};
use super::pose::{drive_poses, pose_at, with_poses};
use super::road_paint::paint_rules;
use super::signal_map::SignalMap;
use super::signs::road_symbols;
use super::terrain::COUNT;
use crate::log::{lz4, LogBuilder};

fn nums(v: &J) -> Vec<f64> {
    v.as_array().unwrap().iter().map(|x| x.as_f64().unwrap_or(f64::NAN)).collect()
}

/// Worst absolute difference of two row lists, or `None` on a count mismatch.
fn compare(ts: &J, rust: &[Vec<f64>]) -> Option<f64> {
    let rows = ts.as_array().unwrap();
    if rows.len() != rust.len() {
        return None;
    }
    let mut worst = 0f64;
    for (a, b) in rows.iter().zip(rust) {
        let a = nums(a);
        if a.len() != b.len() {
            return None;
        }
        for (x, y) in a.iter().zip(b) {
            worst = worst.max((x - y).abs());
        }
    }
    Some(worst)
}

struct Tally {
    name: &'static str,
    same: usize,
    total: usize,
    worst: f64,
    misses: Vec<String>,
}

impl Tally {
    fn new(name: &'static str) -> Self {
        Self { name, same: 0, total: 0, worst: 0.0, misses: vec![] }
    }
    fn add(&mut self, what: String, result: Option<f64>, tolerance: f64) {
        self.total += 1;
        match result {
            Some(w) if w <= tolerance => {
                self.same += 1;
                self.worst = self.worst.max(w);
            }
            _ => self.misses.push(format!("{what}: {result:?}")),
        }
    }
    fn report(&self) -> bool {
        println!("{:>8}: {}/{} match (worst {:.2e})", self.name, self.same, self.total, self.worst);
        for m in self.misses.iter().take(5) {
            println!("          miss {m}");
        }
        self.same == self.total
    }
}

fn line_row(l: &Line) -> Vec<f64> {
    vec![l.x, l.z, l.dx, l.dz, l.length, l.dash, l.yellow as u8 as f64]
}

#[test]
#[ignore = "needs FSDVIZ_FSDLOG and FSDVIZ_GOLDEN recordings"]
fn paint_parity() {
    let path = std::env::var("FSDVIZ_FSDLOG").expect("FSDVIZ_FSDLOG");
    let golden = std::env::var("FSDVIZ_GOLDEN").expect("FSDVIZ_GOLDEN");
    let mut file = std::fs::File::open(&path).unwrap();
    let mut b = LogBuilder::new();
    let mut chunk = vec![0; 1 << 20];
    loop {
        let n = file.read(&mut chunk).unwrap();
        if n == 0 {
            break;
        }
        b.push(&chunk[..n]);
    }
    let log = b.finish().unwrap();
    let ts: J = serde_json::from_reader(std::io::BufReader::new(std::fs::File::open(golden).unwrap())).unwrap();

    let rules = paint_rules(log.route.first().map(|f| (f.lat, f.lon)));
    let r = &ts["rules"];
    assert_eq!(
        [rules.yellow_lines, rules.yellow_crossings, rules.yellow_cycle_lanes],
        [r["yellowLines"].as_bool().unwrap(), r["yellowCrossings"].as_bool().unwrap(), r["yellowCycleLanes"].as_bool().unwrap()]
    );

    let mut lines = Tally::new("lines");
    let mut segments = 0;
    for p in ts["lines"].as_array().unwrap() {
        let i = p["index"].as_u64().unwrap() as usize;
        let rows: Vec<Vec<f64>> = trace_packet(&log.points, i).iter().map(line_row).collect();
        segments += rows.len();
        lines.add(format!("packet {i}"), compare(&p["lines"], &rows), 1e-9);
    }

    let (mut flags, mut bars) = (Tally::new("cycle"), Tally::new("crossing"));
    let mut buf = vec![0u8; COUNT];
    let mut crossings = Crossings::default();
    let unpack = |b: Option<crate::log::Blob>, buf: &mut [u8]| {
        b.and_then(|b| log.blob(b)).and_then(|x| lz4::unpack(x, buf)) == Some(COUNT)
    };
    for s in ts["scans"].as_array().unwrap() {
        let i = s["index"].as_u64().unwrap() as usize;
        let scan = log.raster.value(i);
        let t = log.raster.time(i);
        let own = log.points.packets.index_at(t).map(|p| trace_packet(&log.points, p)).unwrap_or_default();
        let area = unpack(scan.area, &mut buf).then(|| cycle_lanes(&own, &buf, None));
        match (area, s["flags"].as_array()) {
            (Some(f), Some(g)) => {
                let same = f.len() == g.len() && f.iter().zip(g).all(|(a, b)| *a as u64 == b.as_u64().unwrap());
                flags.add(format!("scan {i}"), same.then_some(0.0), 0.0);
            }
            (None, None) => {}
            (a, _) => flags.add(format!("scan {i} area {}", a.is_some()), None, 0.0),
        }
        let stripes = unpack(scan.feature, &mut buf).then(|| crossings.stripes(&buf, &own));
        match (stripes, s["bars"].as_array()) {
            (Some(st), Some(_)) => {
                let rows: Vec<Vec<f64>> = st.iter().map(|b| vec![b.x, b.z, b.c, b.s, b.span]).collect();
                bars.add(format!("scan {i}"), compare(&s["bars"], &rows), 1e-6);
            }
            (None, None) => {}
            (a, _) => bars.add(format!("scan {i} feature {}", a.is_some()), None, 0.0),
        }
    }

    let mut heads = Tally::new("signals");
    let mut map = SignalMap::new();
    with_poses!(drive_poses(&log.poses, &log.route), route => {
        let golden: Vec<(f64, &J)> =
            ts["signals"].as_array().unwrap().iter().map(|s| (s["time"].as_f64().unwrap(), &s["heads"])).collect();
        let mut k = 0;
        let mut t = 0.0f64;
        while t < log.duration && k < golden.len() {
            let time = (t * 1000.0).round() / 1000.0;
            let placed = map.place(&log.signals, route, time, pose_at(route, time).as_ref());
            if !placed.is_empty() {
                let rows: Vec<Vec<f64>> =
                    placed.iter().map(|o| vec![o.x, o.y, o.height, o.state as f64, o.yaw]).collect();
                let result = if (golden[k].0 - time).abs() < 1e-9 { compare(golden[k].1, &rows) } else { None };
                heads.add(format!("t {time}"), result, 1e-6);
                k += 1;
            }
            t += 0.2;
        }
        if k < golden.len() {
            heads.add(format!("{} TypeScript times unseen", golden.len() - k), None, 0.0);
        }
    });

    let mut rails = Tally::new("barriers");
    for e in ts["barriers"].as_array().unwrap() {
        let i = e["index"].as_u64().unwrap() as usize;
        let runs = raised_edges(log.edges.items(i));
        let golden = e["runs"].as_array().unwrap();
        let same = runs.len() == golden.len()
            && runs.iter().zip(golden).all(|(r, g)| {
                let rows: Vec<Vec<f64>> = r.iter().map(|p| vec![p.x, p.z, p.h]).collect();
                compare(g, &rows).is_some_and(|w| w < 1e-9)
            });
        rails.add(format!("edges {i}"), same.then_some(0.0), 0.0);
    }

    let mut symbols = Tally::new("symbols");
    for s in ts["symbols"].as_array().unwrap() {
        let i = s["index"].as_u64().unwrap() as usize;
        let rows: Vec<Vec<f64>> = road_symbols(log.landmarks.items(i))
            .iter()
            .map(|o| vec![o.kind as f64, o.value as f64, o.x, o.y, o.height, o.yaw])
            .collect();
        symbols.add(format!("objects {i}"), compare(&s["symbols"], &rows), 1e-9);
    }

    println!("{path}: {segments} traced segments compared");
    let all = [&lines, &flags, &bars, &heads, &rails, &symbols].map(|t| t.report());
    assert!(all.iter().all(|&ok| ok), "parity mismatches above");
}
