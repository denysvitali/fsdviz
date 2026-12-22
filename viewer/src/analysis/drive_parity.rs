//! Env-gated comparison of the drive-level analysis with the TypeScript
//! viewer on real recordings (never committed: private drive data).
//! `FSDVIZ_GOLDEN` is the JSON of a throwaway TypeScript dumper with the same
//! summaries as [`dump`] (autopilot, chapters, forecasts, settlement,
//! indoor spans, town plans of the three longest pose sections, and track
//! motion, velocity, bodies and trails at sampled times).
//!
//! `FSDVIZ_FSDLOG=drive.fsdv2 FSDVIZ_GOLDEN=analysis.json cargo test --release --lib drive_parity -- --ignored --nocapture`
use std::io::Read;

use serde_json::{json, Value as J};

use super::autopilot::autopilot;
use super::forecast::{current_forecast, recorded, samples};
use super::indoor::{indoor_at, Indoor};
use super::journey::chapters;
use super::pose::{drive_poses, pose_at, with_poses};
use super::settlement::Settlement;
use super::terrain::Timeline;
use super::town::{Section, TownPlan};
use super::track_motion::track_motion;
use super::traffic_body::{shape, traffic_bodies};
use super::trails::trails;
use super::valley::Corridor;
use super::velocity::velocity;
use crate::log::{Log, LogBuilder};

fn num(v: f64) -> J {
    serde_json::Number::from_f64(v).map_or(J::Null, J::Number)
}

fn opt(v: Option<f64>) -> J {
    v.map_or(J::Null, num)
}

fn dump(log: &Log) -> J {
    let ap = autopilot(log);
    let events: Vec<J> = ap
        .events
        .iter()
        .map(|e| json!([e.kind.as_str(), e.time, e.counted, e.signalled.map(|s| s.as_str()), opt(e.speed.map(|s| s as f64))]))
        .collect();
    let mut out = json!({
        "autopilot": {"spans": ap.spans.iter().map(|s| json!([s.start, s.end])).collect::<Vec<_>>(), "events": events},
        "chapters": chapters(log).iter().map(|c| json!([c.kind.as_str(), c.time, c.end, c.label])).collect::<Vec<_>>(),
    });
    let mut fc = vec![];
    let step = (log.forecasts.len() / 150).max(1);
    for i in (0..log.forecasts.len()).step_by(step) {
        let t = log.forecasts.time(i) + 0.01;
        let Some((time, plan)) = current_forecast(log, t) else {
            fc.push(json!([t, null]));
            continue;
        };
        let path = samples(plan);
        let rec = recorded(log, time, &path);
        let l = path.last().unwrap();
        let r = rec.last();
        fc.push(json!([
            t, time, path.len(), l.x, l.z, l.meters, l.speed, l.seconds, l.heading, l.acceleration, rec.len(),
            opt(r.map(|r| r.x)), opt(r.map(|r| r.z)), opt(r.and_then(|r| r.speed))
        ]));
    }
    out["forecasts"] = json!(fc);
    let mut urb = Settlement::default();
    urb.update(log);
    out["settlement"] = json!(urb.states());
    let mut at = vec![];
    let mut t = 0.0;
    while t <= log.duration {
        at.push(urb.at_time(t));
        t += 5.0;
    }
    out["settlementAt"] = json!(at);
    let mut indoor = Indoor::default();
    let spans = indoor.update(log).to_vec();
    out["indoor"] = json!(spans.iter().map(|s| json!([s.start, s.end, s.fade_in, s.fade_out])).collect::<Vec<_>>());
    let frames = Timeline::new(log);
    let mut corridor = Corridor::default();
    let sections: Vec<Section> = with_poses!(drive_poses(&log.poses, &log.route), route => {
        corridor.update(route, 0.0);
        corridor.sections().iter().map(|s| Section { time: s.time, end: s.end }).collect()
    });
    let mut longest = sections.clone();
    let len = |s: &Section| s.end.min(log.duration) - s.time;
    longest.sort_by(|a, b| len(b).total_cmp(&len(a)));
    longest.truncate(3);
    let sheltered = |t: f64| [-5.0, 0.0, 5.0].iter().any(|d| indoor_at(&spans, t + d) > 0.0);
    let urban = |t: f64| urb.at_time(t);
    out["town"] = J::Array(
        longest
            .iter()
            .map(|&s| {
                let mut plan = TownPlan::default();
                plan.update(log, &frames, s, &urban, &sheltered, 0.0);
                let lots = plan.lots();
                let fields: Vec<_> = (0..20).map(|k| plan.fields(s.time + len(&s) * k as f64 / 20.0)).collect();
                json!({
                    "time": s.time,
                    "end": if s.end.is_finite() { num(s.end) } else { J::Null },
                    "count": lots.len(),
                    "sums": [lots.iter().map(|l| l.east).sum::<f64>(), lots.iter().map(|l| l.north).sum::<f64>(),
                        lots.iter().map(|l| l.width + l.depth + l.height).sum::<f64>(), lots.iter().filter(|l| l.pitched).count()],
                    "first": lots.iter().take(8).map(|l| json!([l.east, l.north, l.angle, l.width, l.depth, l.height, l.style, l.pitched])).collect::<Vec<_>>(),
                    "fields": fields,
                })
            })
            .collect(),
    );
    let mut tm = vec![];
    let tstep = (log.tracks.len() / 300).max(1);
    let mut i = 0;
    while i + 1 < log.tracks.len() {
        let t = (log.tracks.time(i) + log.tracks.time(i + 1)) / 2.0;
        i += tstep;
        let row = with_poses!(drive_poses(&log.poses, &log.route), route => {
            let pose = pose_at(route, t);
            let tracks = track_motion(&log.tracks, route, t, pose.as_ref()).map(|c| c.into_owned()).unwrap_or_default();
            let speed = log.speed.sample(t).map(|&v| v as f64);
            let yaw = log.motion.sample(t).map(|m| m.yaw_rate as f64);
            let (mut closing, mut ground) = (0.0, 0.0);
            for tr in &tracks {
                let v = velocity(tr, speed, yaw);
                closing += v.closing.unwrap_or(0.0);
                ground += v.speed.unwrap_or(0.0);
            }
            let bodies = traffic_bodies(&tracks, false);
            let tl = trails(&log.tracks, route, t, None);
            let sum = |f: &dyn Fn(&crate::log::Track) -> f64| tracks.iter().map(f).sum::<f64>();
            json!([t, tracks.len(), sum(&|x| x.x as f64), sum(&|x| x.y as f64), sum(&|x| x.yaw as f64), closing, ground,
                bodies.len(), bodies.iter().map(|b| b.track.length as f64).sum::<f64>(), tracks.iter().map(|x| shape(x) as u32).sum::<u32>(),
                tl.len(), tl.iter().map(|x| x.points.len()).sum::<usize>(), tl.iter().map(|x| x.points.iter().map(|p| p.z).sum::<f64>()).sum::<f64>()])
        });
        tm.push(row);
    }
    out["tracks"] = json!(tm);
    out
}

/// Differences between two JSON values, numbers within `tol` (relative
/// to max(1, |a|)).
fn diff(path: &str, a: &J, b: &J, tol: f64, out: &mut Vec<String>) {
    match (a, b) {
        (J::Number(x), J::Number(y)) => {
            let (x, y) = (x.as_f64().unwrap(), y.as_f64().unwrap());
            if (x - y).abs() > tol * x.abs().max(1.0) {
                out.push(format!("{path}: ts {x} rs {y}"));
            }
        }
        (J::Array(x), J::Array(y)) => {
            if x.len() != y.len() {
                out.push(format!("{path}: ts {} items, rs {}", x.len(), y.len()));
            }
            for (i, (x, y)) in x.iter().zip(y).enumerate() {
                diff(&format!("{path}[{i}]"), x, y, tol, out);
            }
        }
        (J::Object(x), J::Object(y)) => {
            for (k, v) in x {
                diff(&format!("{path}.{k}"), v, y.get(k).unwrap_or(&J::Null), tol, out);
            }
        }
        _ if a != b => out.push(format!("{path}: ts {a} rs {b}")),
        _ => {}
    }
}

#[test]
#[ignore = "needs FSDVIZ_FSDLOG and FSDVIZ_GOLDEN recordings"]
fn drive_parity() {
    let path = std::env::var("FSDVIZ_FSDLOG").expect("FSDVIZ_FSDLOG");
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
    let started = std::time::Instant::now();
    let rs = dump(&log);
    println!("{path}: analysis in {:.2?}", started.elapsed());
    let golden = std::env::var("FSDVIZ_GOLDEN").expect("FSDVIZ_GOLDEN");
    let ts: J = serde_json::from_reader(std::io::BufReader::new(std::fs::File::open(golden).unwrap())).unwrap();
    let mut all = 0;
    for (k, v) in ts.as_object().unwrap() {
        // Track sums: interpolated tracks are float32 in the Rust log.
        let tol = if k == "tracks" { 1e-4 } else { 1e-6 };
        let mut out = vec![];
        diff(k, v, &rs[k], tol, &mut out);
        println!("  {k:>14}: {}", if out.is_empty() { "ok".to_string() } else { format!("{} MISMATCHES", out.len()) });
        for m in out.iter().take(8) {
            println!("      {m}");
        }
        all += out.len();
    }
    assert_eq!(all, 0, "analysis differs from the TypeScript viewer");
}
