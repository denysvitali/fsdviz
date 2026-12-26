//! Env-gated checks against real recordings (never committed: private
//! drive data). `FSDVIZ_FSDLOG=<file>` measures decoding time and memory;
//! with `FSDVIZ_GOLDEN=<json>` from the TypeScript decoder it also compares
//! every stream and sampled inspector details.
//!
//! `FSDVIZ_FSDLOG=drive.fsdv2 cargo test --release --lib parity -- --ignored --nocapture`
use std::alloc::{GlobalAlloc, Layout, System};
use std::io::{Read, Seek, SeekFrom};
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};

use serde_json::{json, Value as J};

use super::details::Value;
use super::*;

/// Counts live heap bytes so the parity run can report the peak while
/// loading (the WebAssembly memory high-water mark, which never shrinks).
struct Counting;
static LIVE: AtomicUsize = AtomicUsize::new(0);
static PEAK: AtomicUsize = AtomicUsize::new(0);

unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        let n = LIVE.fetch_add(l.size(), Relaxed) + l.size();
        PEAK.fetch_max(n, Relaxed);
        unsafe { System.alloc(l) }
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        LIVE.fetch_sub(l.size(), Relaxed);
        unsafe { System.dealloc(p, l) }
    }
}

#[global_allocator]
static COUNTING: Counting = Counting;

/// Decodes `FSDVIZ_FSDLOG`, read a page at a time as in the browser.
pub fn recording() -> (String, Log) {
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
    (path, b.finish().unwrap())
}

/// The path and the JSON of `FSDVIZ_GOLDEN`, if set.
pub fn golden() -> Option<(String, J)> {
    let path = std::env::var("FSDVIZ_GOLDEN").ok()?;
    let file = std::io::BufReader::new(std::fs::File::open(&path).unwrap());
    Some((path, serde_json::from_reader(file).unwrap()))
}

pub fn num(v: f64) -> J {
    serde_json::Number::from_f64(v).map_or(J::Null, J::Number)
}

fn ind(i: Option<Indicator>) -> J {
    json!(i.map_or(0, |i| i as u8))
}

fn sum<T>(items: &[T], f: impl Fn(&T) -> f64) -> f64 {
    items.iter().fold(0.0, |a, x| a + f(x))
}

fn bytes_sum(b: &[u8]) -> f64 {
    b.iter().map(|&x| x as f64).sum()
}

fn rows<T>(s: &Stream<T>, f: impl Fn(f64, &T) -> Vec<J>) -> J {
    J::Array(s.iter().map(|(t, v)| J::Array([vec![num(t)], f(t, v)].concat())).collect())
}

fn lists<H, T>(s: &Series<H, T>, f: impl Fn(&H, &[T]) -> Vec<J>) -> J {
    J::Array((0..s.len()).map(|i| J::Array([vec![num(s.time(i))], f(s.head(i), s.items(i))].concat())).collect())
}

/// The same summaries as the TypeScript dumper.
fn summary(log: &Log, bytes: &dyn Fn(Blob) -> Vec<u8>) -> J {
    let f = |v: f32| num(v as f64);
    fn obs<T: Copy + Into<ObsPoint>>(s: &Lists<T>) -> J {
        lists(s, |_, p| {
            vec![
                json!(p.len()),
                num(sum(p, |&o| o.into().x as f64)),
                num(sum(p, |&o| o.into().y as f64)),
                num(sum(p, |&o| o.into().z as f64)),
                num(sum(p, |&o| o.into().color as f64)),
            ]
        })
    }
    json!({
        "records": log.records,
        "duration": log.duration,
        "startMs": log.start_ms,
        "warning": log.warning,
        "speed": rows(&log.speed, |_, v| vec![f(*v)]),
        "motion": rows(&log.motion, |_, m| vec![f(m.steering), f(m.longitudinal), f(m.lateral), f(m.yaw_rate), ind(m.indicator)]),
        "engaged": rows(&log.engaged, |_, v| vec![json!(v)]),
        "interventions": rows(&log.interventions, |_, v| vec![json!(v)]),
        "engaging": rows(&log.available, |_, v| vec![json!(v)]),
        "compass": rows(&log.compass, |_, v| vec![f(*v)]),
        "remaining": rows(&log.remaining, |_, v| vec![f(*v)]),
        "targets": rows(&log.targets, |_, v| vec![num(v.lat), num(v.lon)]),
        "route": log.route.iter().map(|p| json!([num(p.time), num(p.lat), num(p.lon), f(p.heading), num(p.east), num(p.north), num(p.meters), p.gap as u8])).collect::<Vec<_>>(),
        "poses": log.poses.iter().map(|p| json!([num(p.time), p.frame, num(p.east), num(p.north), num(p.ox), num(p.oy), f(p.heading), num(p.meters), p.gap as u8])).collect::<Vec<_>>(),
        "tracks": lists(&log.tracks, |_, v| {
            let rates: Vec<_> = v.iter().filter_map(|t| t.rates()).collect();
            vec![
                json!(v.len()),
                num(sum(v, |t| t.x as f64)),
                num(sum(v, |t| t.y as f64)),
                num(sum(v, |t| t.yaw as f64)),
                num(sum(v, |t| t.width as f64 + t.height as f64 + t.length as f64)),
                num(sum(v, |t| t.id as f64)),
                num(sum(v, |t| t.kind as f64)),
                json!(rates.len()),
                num(sum(&rates, |r| r.0 as f64 + r.1 as f64)),
                num(sum(v, |t| t.indicator.map_or(0.0, |i| i as u8 as f64))),
            ]
        }),
        "landmarks": lists(&log.landmarks, |_, v| vec![
            json!(v.len()),
            num(sum(v, |l| l.x as f64 + l.y as f64 + l.height as f64 + l.yaw as f64)),
            num(sum(v, |l| l.value as f64)),
            num(sum(v, |l| l.kind as f64)),
            num(sum(v, |l| l.state() as f64)),
            json!(v.iter().map(|l| l.label()).collect::<Vec<_>>().join("|")),
        ]),
        "objects": lists(&log.objects, |_, v| vec![json!(v.len()), num(sum(v, |o| o.x as f64 + o.y as f64 + o.height as f64))]),
        "signals": lists(&log.signals, |_, v| vec![
            json!(v.len()),
            num(sum(v, |o| o.x as f64 + o.y as f64 + o.height as f64)),
            num(sum(v, |o| o.state as f64)),
        ]),
        "lanes": lists(&log.lanes.packets, |_, lanes| {
            let lines: Vec<[&[LanePoint]; 3]> = lanes.iter().map(|l| log.lanes.lines(l)).collect();
            let pts: Vec<&LanePoint> = lines.iter().flatten().flat_map(|l| l.iter()).collect();
            vec![
                json!(lanes.len()),
                json!(pts.len()),
                num(sum(&pts, |p| p.x as f64 + p.dx as f64 + p.y as f64 + p.dy as f64)),
                json!(lanes.iter().map(|l| l.len.map(|n| n.to_string()).join(",")).collect::<Vec<_>>().join(";")),
            ]
        }),
        "points": lists(&log.points.packets, |_, g| vec![
            json!(g.len()),
            num(sum(g, |g| g.len as f64)),
            num(sum(g, |g| g.kind as f64)),
            num(sum(g, |g| g.color as f64)),
            num(sum(g, |g| sum(log.points.points(g), |p| p.x as f64 + p.y as f64))),
            num(sum(g, |g| sum(log.points.points(g), |p| p.direction as f64))),
        ]),
        "forecasts": rows(&log.forecasts, |_, p| vec![f(p.duration), num(p.data.iter().map(|&v| v as f64).sum())]),
        "raster": rows(&log.raster, |_, s| {
            let opt = |b: Option<Blob>| match b {
                Some(b) => [json!(b.len()), num(bytes_sum(&bytes(b)))],
                None => [json!(-1), json!(-1)],
            };
            let [al, asum] = opt(s.area);
            let [fl, fsum] = opt(s.feature);
            vec![json!(s.frame), json!(s.value.len()), num(bytes_sum(&bytes(s.value))), al, asum, fl, fsum]
        }),
        "parking": rows(&log.parking, |_, p| {
            let dense: Vec<usize> = (0..DENSE_TILES).filter(|&i| p.dense[i].is_some()).collect();
            vec![
                json!(p.id), num(p.pose.x), num(p.pose.y), num(p.pose.angle),
                json!(p.surface.jpeg.len()), num(bytes_sum(&bytes(p.surface.jpeg))),
                f(p.surface.x), f(p.surface.y), f(p.surface.z), json!(p.surface.layers),
                json!(dense.iter().map(|i| i.to_string()).collect::<Vec<_>>().join(",")),
                num(sum(&dense, |&i| {
                    let t = p.dense[i].unwrap();
                    t.jpeg.len() as f64 + t.x as f64 + t.y as f64 + t.z as f64 + t.layers as f64
                })),
            ]
        }),
        "autopark": lists(&log.autopark, |&h, b| vec![
            json!(log.text(h)),
            json!(b.len()),
            num(sum(b, |b| b.x as f64 + b.y as f64 + b.dx as f64 + b.dy as f64 + b.length as f64 + b.width as f64)),
        ]),
        "proximity": rows(&log.proximity, |_, r| vec![num(r.iter().map(|&v| v as f64).sum())]),
        "volumes": lists(&log.volumes, |h, runs| vec![
            json!(h.occupied),
            json!(runs.len()),
            num(sum(runs, |&r| r as f64)),
            num(h.origin_cm.iter().map(|&v| v as f64).sum()),
            num(h.extent_cm.iter().map(|&v| v as f64).sum()),
        ]),
        "edges": obs(&log.edges),
        "linePoints": obs(&log.line_points),
        "lagu": obs(&log.lagu),
    })
}

fn value(v: &Value) -> J {
    match v {
        Value::Num(n) => num(*n),
        Value::Text(s) => json!(s),
        Value::Nums(v) => J::Array(v.iter().map(|&x| num(x)).collect()),
        Value::I16(v) => json!(v),
        Value::F32(v) => J::Array(v.iter().map(|&x| num(x as f64)).collect()),
        Value::U8(v) => json!(v),
        Value::U16(v) => json!(v),
    }
}

/// Differences of two JSON values: numbers beyond `tol` (relative to
/// max(1, |a|)), anything else unless equal.
pub fn diff(path: &str, a: &J, b: &J, tol: f64, out: &mut Vec<String>) {
    match (a, b) {
        (J::Number(x), J::Number(y)) => {
            let (x, y) = (x.as_f64().unwrap(), y.as_f64().unwrap());
            if (x - y).abs() > tol * x.abs().max(1.0) {
                out.push(format!("{path}: ts {x} rust {y}"));
            }
        }
        (J::Array(x), J::Array(y)) => {
            if x.len() != y.len() {
                out.push(format!("{path}: ts {} items rust {}", x.len(), y.len()));
            }
            for (i, (p, q)) in x.iter().zip(y).enumerate() {
                diff(&format!("{path}[{i}]"), p, q, tol, out);
            }
        }
        (J::Object(x), J::Object(y)) => {
            for (k, p) in x {
                match y.get(k) {
                    Some(q) => diff(&format!("{path}.{k}"), p, q, tol, out),
                    None => out.push(format!("{path}.{k}: missing in rust")),
                }
            }
        }
        _ if a == b => {}
        _ => out.push(format!("{path}: ts {a} rust {b}")),
    }
}

/// Rounding of f32 against f64.
const TOLERANCE: f64 = 1e-6;

fn read_at(file: &mut std::fs::File, offset: u64, size: usize) -> Vec<u8> {
    let mut buf = vec![0; size];
    file.seek(SeekFrom::Start(offset)).unwrap();
    file.read_exact(&mut buf).unwrap();
    buf
}

#[test]
#[ignore = "needs FSDVIZ_FSDLOG (and FSDVIZ_GOLDEN) recordings"]
fn parity() {
    let base = LIVE.load(Relaxed);
    PEAK.store(base, Relaxed);
    let started = std::time::Instant::now();
    let (path, log) = recording();
    let elapsed = started.elapsed();
    let heap = log.heap();
    let total: usize = heap.iter().map(|h| h.1).sum();
    let packets: usize = log.channels.iter().map(|c| c.packets.len()).sum();
    let peak = PEAK.load(Relaxed) - base;
    println!(
        "{path}: {} records, {packets} packets in {elapsed:.2?}; heap {:.1} MiB, peak while loading {:.1} MiB",
        log.records,
        total as f64 / 1048576.0,
        peak as f64 / 1048576.0
    );
    for (k, v) in heap.iter().filter(|h| h.1 > 0) {
        println!("  {k:>12} {:>8.2} MiB", *v as f64 / 1048576.0);
    }
    let Some((_, ts)) = golden() else { return };
    let cache = std::cell::RefCell::new((0, Vec::new()));
    let file = std::cell::RefCell::new(std::fs::File::open(&path).unwrap());
    let record = |offset: u64, size: usize| {
        let block = super::block::lookup(&log.blocks, offset).unwrap();
        let mut hit = cache.borrow_mut();
        if hit.0 != block.physical {
            let bytes = read_at(&mut file.borrow_mut(), block.physical, block.stored);
            *hit = (block.physical, block.expand(&bytes).unwrap());
        }
        block.record(&hit.1, offset, size).unwrap().to_vec()
    };
    let bytes = |b: Blob| match log.blob(b) {
        Some(x) => x.to_vec(),
        None => {
            let (offset, size) = b.record().unwrap();
            decode::extract(b, &record(offset, size)).unwrap()
        }
    };
    let rs = summary(&log, &bytes);
    let mut out = vec![];
    for (k, v) in ts.as_object().unwrap() {
        if k == "channels" || k == "samples" {
            continue;
        }
        let before = out.len();
        diff(k, v, &rs[k], TOLERANCE, &mut out);
        let n = v.as_array().map_or(1, Vec::len);
        println!("  {k:>14}: {n} {}", if out.len() == before { "ok" } else { "MISMATCH" });
    }
    for (id, c) in ts["channels"].as_object().unwrap() {
        let r = log.channel(id.parse().unwrap()).expect("channel");
        let status: String = r
            .packets
            .iter()
            .map(|p| match p.status() {
                Status::Read => 'r',
                Status::Empty => 'e',
                Status::Unsupported => 'u',
            })
            .collect();
        let times: f64 = r.packets.iter().map(|p| p.time).sum();
        let mine = json!({"count": r.packets.len(), "empty": r.empty, "unsupported": r.unsupported, "times": times, "status": status});
        diff(&format!("channel {id}"), c, &mine, TOLERANCE, &mut out);
    }
    let samples = ts["samples"].as_array().unwrap();
    for s in samples {
        let (id, index) = (s["id"].as_u64().unwrap() as u8, s["index"].as_u64().unwrap() as usize);
        let p = log.channel(id).unwrap().packets[index];
        let i = log.inspect(id, index, &record(p.offset(), p.size())).unwrap();
        let details: Vec<J> = i.details.iter().map(|(l, v)| json!([l, value(v)])).collect();
        let status = match i.status {
            Status::Read => "read",
            Status::Empty => "empty",
            Status::Unsupported => "unsupported",
        };
        let mine = json!({
            "id": s["id"], "index": index, "time": i.time, "status": status,
            "sequence": i.sequence.map(|v| v.to_string()), "ticks": i.ticks.map(|v| v.to_string()),
            "details": details,
        });
        diff(&format!("sample {id}#{index}"), s, &mine, TOLERANCE, &mut out);
    }
    println!("  {} inspector samples, {} channels", samples.len(), log.channels.len());
    assert!(out.is_empty(), "{} mismatches\n{}", out.len(), out[..out.len().min(40)].join("\n"));
}
