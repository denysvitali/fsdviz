use super::*;
use crate::analysis::lane_history::LaneHistory;
use crate::analysis::markings::trace_packet;
use crate::analysis::pose::relative;
use crate::analysis::terrain::Timeline;

fn recording() -> crate::log::Log {
    use std::io::Read;
    let mut file = std::fs::File::open(std::env::var("FSDVIZ_FSDLOG").unwrap()).unwrap();
    let mut builder = crate::log::LogBuilder::new();
    let mut buf = vec![0; 1 << 20];
    loop {
        let n = file.read(&mut buf).unwrap();
        if n == 0 { break; }
        builder.push(&buf[..n]);
    }
    builder.finish().unwrap()
}

/// Over a whole clip: how far fits lie from their own scan's trace
/// within 20 m, and how far lines move sideways from scan to scan.
#[test]
#[ignore = "needs FSDVIZ_FSDLOG recording"]
fn lane_fit_stability() {
    let log = recording();
    let tl = Timeline::new(&log);
    let mut history = LaneHistory::default();
    let (mut off, mut fitted, mut traced) = (vec![], vec![], vec![]);
    let mut spent = std::time::Duration::ZERO;
    for w in tl.keys.windows(2) {
        let (a, b) = (tl.scan(&w[0]), tl.scan(&w[1]));
        let (Some(p), Some(q), false) = (a.points, b.points, b.gap) else { continue };
        let old = history.fit(&log, &tl, &w[0]);
        let started = std::time::Instant::now();
        let new = history.fit(&log, &tl, &w[1]);
        spent += started.elapsed();
        let raw = [p, q].map(|p| Traced::new(&trace_packet(&log.points, p as usize)));
        let back = relative(b.pose.as_ref(), a.pose.as_ref());
        for n in new.curves.iter().flatten().filter(|n| n.p[0].hypot(n.p[1]) < 20.0 && n.alpha > 0.5) {
            let (there, dir) = (moved(&back, n.p), turned(&back, n.dir));
            off.extend(raw[1].field.at(n.p, n.dir, SAME).map(|v| v.0.abs()));
            fitted.extend(old.at(there, dir, SAME).map(|v| v.0.abs()));
            if let Some((d, _)) = raw[1].field.at(n.p, n.dir, SAME) {
                traced.extend(raw[0].field.at(there, dir, SAME).map(|v| (v.0 - d).abs()));
            }
        }
    }
    println!("{} scans, {:?} each", tl.keys.len(), spent / tl.keys.len() as u32);
    for (name, v) in [("off trace", &mut off), ("fit moves", &mut fitted), ("trace moves", &mut traced)] {
        v.sort_by(f64::total_cmp);
        let at = |q: f64| v[(q * (v.len() - 1) as f64) as usize];
        println!("{name}: n {} median {:.3} p95 {:.3} p99 {:.3} m", v.len(), at(0.5), at(0.95), at(0.99));
    }
}

fn spread(name: &str, mut v: Vec<f64>) {
    if v.is_empty() { return; }
    v.sort_by(f64::total_cmp);
    let at = |q: f64| v[(q * (v.len() - 1) as f64) as usize];
    println!("{name}: n {} median {:.3} p95 {:.3} worst {:.3} ms", v.len(), at(0.5), at(0.95), at(1.0));
}

/// Run in release: milliseconds per scan and per step.
#[test]
#[ignore = "needs FSDVIZ_FSDLOG recording"]
fn lane_fit_cost() {
    let log = recording();
    let tl = Timeline::new(&log);
    let time = |f: &mut dyn FnMut()| {
        let started = std::time::Instant::now();
        f();
        started.elapsed().as_secs_f64() * 1e3
    };
    let (mut trace, mut index, mut whole) = (vec![], vec![], vec![]);
    let mut history = LaneHistory::default();
    for k in &tl.keys {
        let Some(p) = tl.scan(k).points else { continue };
        let mut lines = vec![];
        trace.push(time(&mut || lines = trace_packet(&log.points, p as usize)));
        index.push(time(&mut || { std::hint::black_box(Traced::new(&lines)); }));
        whole.push(time(&mut || { history.fit(&log, &tl, k); }));
    }
    let mut stages = std::collections::BTreeMap::<&str, Vec<f64>>::new();
    for w in tl.keys.windows(1).skip(10) {
        history.steps(&log, &tl, &w[0], |name, units, ms| {
            stages.entry(name).or_default().push(ms);
            stages.entry("us per unit").or_default().push(if units > 50 { ms * 1e3 / units as f64 } else { 0.0 });
        });
    }
    for (name, v) in stages {
        println!("{name}: {:.3} ms per scan", v.iter().sum::<f64>() / tl.keys.len() as f64);
        spread(name, v);
    }
    println!("{:.1} scans/s", tl.keys.len() as f64 / log.duration);
    spread("trace", trace);
    spread("index", index);
    spread("scan, trace included", whole);
}

/// `FSDVIZ_FSDLOG=clip FSDVIZ_AT=14,24 FSDVIZ_OUT=/tmp/x`: traces of the last scans
/// (`x-14.txt`: scan, x, z, x2, z2, dash, yellow) and the fitted curves
/// (`x-14-fit.txt`, alpha for the scan), to plot side by side.
#[test]
#[ignore = "needs FSDVIZ_FSDLOG recording"]
fn lane_fit_dump() {
    use std::io::Write;
    let log = recording();
    let out = std::env::var("FSDVIZ_OUT").unwrap();
    for t in std::env::var("FSDVIZ_AT").unwrap().split(',') {
        let time: f64 = t.parse().unwrap();
        let mut tl = Timeline::default();
        tl.update_at(&log, time);
        let Some(last) = tl.keys.last() else { println!("{t}: no scans"); continue };
        let mut file = std::fs::File::create(format!("{out}-{t}.txt")).unwrap();
        for (age, (packet, r)) in LaneHistory::pooled(&tl, last).into_iter().enumerate() {
            println!("{t} scan {age} from ({:.1}, {:.1})", r.dx, r.dz);
            for l in trace_packet(&log.points, packet as usize) {
                let (a, b) = (moved(&r, [l.x, l.z]), moved(&r, [l.x + l.dx * l.length, l.z + l.dz * l.length]));
                writeln!(file, "{age} {:.3} {:.3} {:.3} {:.3} {} {}", a[0], a[1], b[0], b[1], l.dash, l.yellow as u8).unwrap();
            }
        }
        let started = std::time::Instant::now();
        let fitted = LaneHistory::default().fit(&log, &tl, last);
        println!("{t} fit in {:?}", started.elapsed());
        let mut file = std::fs::File::create(format!("{out}-{t}-fit.txt")).unwrap();
        for c in &fitted.curves {
            println!("  {:.1} m from {:.1?} to {:.1?} dash {}", (c.len() - 1) as f64 * STEP, c[0].p, c[c.len() - 1].p, c[0].look.style.dash);
            for w in c.windows(2) {
                writeln!(file, "{} {:.3} {:.3} {:.3} {:.3} {} 0", w[0].alpha, w[0].p[0], w[0].p[1], w[1].p[0], w[1].p[1], w[0].look.style.dash).unwrap();
            }
        }
    }
}
