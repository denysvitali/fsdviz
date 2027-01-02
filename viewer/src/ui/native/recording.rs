//! Recorded input for the hidden benchmark only. Unpack the archive on a
//! bounded producer thread. The draw loop sees the same checksummed frames,
//! overlap windows and clock as Live, paced by the recorded timestamps.
use super::{Clock, Window};
use crate::log::{block::{Block, HEADER, MAGIC}, frame::Framer};
use std::{io::{self, Read}, sync::mpsc::{sync_channel, Receiver}, thread, time::Duration};

const END: &str = "Recording ended before the benchmark finished";
const INVALID: &str = "Invalid benchmark recording";
// Match fsdlog.streamFrames. A display slot may consume several batches.
const BATCH_NS: i64 = 4_000_000;

pub(in crate::ui) struct Batch {
    at: i64,
    max_gap: i64,
    pub frames: Vec<u8>,
}

type Item = Result<Batch, &'static str>;

pub(in crate::ui) fn pump(mut file: impl Read, skip: i64, mut send: impl FnMut(Batch) -> bool) -> Result<(), &'static str> {
    if skip < 0 {
        return Err(INVALID);
    }
    let mut magic = [0; 8];
    file.read_exact(&mut magic).map_err(|_| INVALID)?;
    if &magic != MAGIC {
        return Err("Expected an FSDLOG v2 recording");
    }
    let mut start = None;
    let mut previous = None;
    let mut first = None;
    let mut batch = Batch { at: 0, max_gap: 0, frames: vec![] };
    let mut opened = 0;
    let mut stored = vec![];
    loop {
        let mut header = [0; HEADER];
        if file.read(&mut header[..1]).map_err(|_| INVALID)? == 0 {
            if !batch.frames.is_empty() {
                send(batch);
            }
            return Err(END);
        }
        file.read_exact(&mut header[1..]).map_err(|_| INVALID)?;
        let block = Block::parse(&header, 8, 0)?;
        stored.resize(block.stored, 0);
        file.read_exact(&mut stored).map_err(|_| INVALID)?;
        let bytes = block.expand(&stored)?;
        let mut wire = Framer::new();
        wire.push(&bytes);
        while let Some(record) = wire.next() {
            let r = record.map_err(|_| INVALID)?;
            if previous.replace(r.time_ns).is_some_and(|ns| ns > r.time_ns) {
                return Err("Recording timestamps moved backwards");
            }
            let offset = r.time_ns.checked_sub(*start.get_or_insert(r.time_ns)).ok_or(INVALID)?;
            if offset < skip {
                continue;
            }
            let at = offset - *first.get_or_insert(offset);
            // Measure the actual record spacing, independent of batching,
            // USB read-ahead and how long the last frame spent on the GPU.
            let gap = at - batch.at;
            if gap > 1_000_000_000 {
                return Err("Gap in benchmark recording");
            }
            let i = r.offset as usize;
            let j = wire.offset() as usize;
            if !batch.frames.is_empty() && (at - opened >= BATCH_NS || batch.frames.len() + j - i > 256 * 1024) {
                if !send(batch) {
                    return Ok(());
                }
                batch = Batch { at, max_gap: 0, frames: vec![] };
                opened = at;
            }
            batch.at = at;
            batch.max_gap = batch.max_gap.max(gap);
            batch.frames.extend_from_slice(&bytes[i..j]);
        }
        if wire.pending() != 0 {
            return Err(INVALID);
        }
    }
}

pub(super) struct Recording {
    pub live: Window,
    max_gap: i64,
    rx: Receiver<Item>,
    next: Batch,
}

impl Recording {
    pub fn open(skip: i64) -> Result<Self, &'static str> {
        let (tx, rx) = sync_channel(4);
        thread::spawn(move || {
            let result = pump(io::stdin().lock(), skip, |batch| tx.send(Ok(batch)).is_ok());
            if let Err(e) = result {
                let _ = tx.send(Err(e));
            }
        });
        // Seeking and initial disk I/O happen before the warm-up clock.
        let next = rx.recv().map_err(|_| END)??;
        Ok(Self { live: Window::default(), max_gap: 0, rx, next })
    }

    pub fn next_ms(&self) -> f64 {
        self.next.at as f64 * 1e-6
    }

    pub fn max_gap_ms(&self) -> f64 {
        self.max_gap as f64 * 1e-6
    }

    pub fn advance(&mut self, elapsed: Duration, clock: &mut Clock) -> Result<(), &'static str> {
        while self.next.at <= elapsed.as_nanos() as i64 {
            self.max_gap = self.max_gap.max(self.next.max_gap);
            if self.live.push(&self.next.frames)? {
                clock.receive(self.live.drive.duration(), self.next_ms());
            }
            self.next = self.rx.recv().map_err(|_| END)??;
        }
        Ok(())
    }
}

/// Time the rolling decoder and selected CPU layers without a display or GPU.
#[test]
#[ignore = "needs FSDVIZ_FSDLOG recording"]
fn benchmark_live_cpu() {
    use crate::analysis::{landmark_hold::Held, obstacles::Obstacle, parking::{feed::Feed, tracer::{Trace, Tracer}}, parking_objects,
        pose::{display_pose, drive_poses, with_poses}, signs::{is_marking, is_plate, speed_face},
        track_motion::display_tracks, traffic_body::traffic_bodies};
    use std::time::Instant;

    let file = std::fs::File::open(std::env::var("FSDVIZ_FSDLOG").unwrap()).unwrap();
    let mut window = Window::default();
    let mut decode = Duration::ZERO;
    let mut samples = vec![];
    let mut peak = 0;
    let mut counts = [0; 3];
    let mut held = [Held::new(|k| is_marking(k) || is_plate(k) || speed_face(k).is_some()), Held::new(|k| Obstacle::from_class(k).is_some())];
    let (mut feed, mut tracer, mut trace, mut paint) = (Feed::default(), Tracer::default(), Trace::default(), vec![]);
    let result = pump(file, 0, |batch| {
        let start = Instant::now();
        window.push(&batch.frames).unwrap();
        window.take_rollover();
        decode += start.elapsed();
        if batch.at * 60 < samples.len() as i64 * 1_000_000_000 { return true; }
        let log = window.drive.log();
        let start = Instant::now();
        let time = log.duration;
        let poses = drive_poses(&log.poses, &log.route);
        let pose = display_pose(&log, poses, time, false);
        let now = pose.as_ref();
        let tracks = with_poses!(poses, route => display_tracks(&log.tracks, route, time, now, crate::analysis::pose::Sampling::Live, false));
        let mut bodies = traffic_bodies(&tracks);
        if let Some(p) = now { parking_objects::reconstruct(&log, time, p, &mut bodies); }
        let signs = held[0].at(&log.landmarks, poses, time, now);
        let obstacles = held[1].at(&log.landmarks, poses, time, now);
        counts[0] += bodies.len();
        counts[1] += signs.len();
        counts[2] += obstacles.len();
        std::hint::black_box((bodies, signs, obstacles));
        samples.push(start.elapsed());
        // The pane's worker does this off-thread.
        feed.follow(&log, time, true);
        while let (restart, [shot, ..]) = feed.rest(trace.done) {
            let start = Instant::now();
            let mask = image::load_from_memory(shot.jpeg.bytes.as_ref().unwrap()).unwrap().into_luma8().into_raw();
            tracer.fold(restart, shot.time, shot.scan(mask, shot.kerb.as_ref().and_then(|k| k.bytes.as_deref())));
            trace = tracer.read();
            paint.push(start.elapsed());
        }
        if samples.len() % 30 == 1 { peak = peak.max(log.heap().iter().map(|(_, n)| n).sum::<usize>()); }
        samples.len() < 1800
    });
    assert!(matches!(result, Ok(()) | Err(END)), "{result:?}");
    samples.sort_unstable();
    eprintln!("{} frames, {counts:?} objects, decode {decode:?}, layers {:?} p95 {:?}, peak heap {peak}",
        samples.len(), samples.iter().sum::<Duration>(), samples[samples.len() * 95 / 100]);
    if paint.is_empty() { return; }
    paint.sort_unstable();
    eprintln!("{} surface scans, paint {:?} each, p95 {:?}", paint.len(), paint.iter().sum::<Duration>() / paint.len() as u32, paint[paint.len() * 95 / 100]);
}

/// Play a recording through every layer on a device that draws nothing, and
/// list what each stage of a live frame costs: the average, the worst, and how
/// often a stage alone took over half a refresh. `FSDVIZ_LOOK=map` for the map.
#[test]
#[ignore = "needs FSDVIZ_FSDLOG recording"]
fn benchmark_live_frames() {
    use crate::render::{ledger, quality::{LiveDetail, LiveLighting}, renderer::Renderer, trace, x11, Gpu};
    use crate::ui::{layers::{DisplayMode, Layer, Layers}, scene::{rehearsal::Town, Frame, Scene}};
    use std::{collections::BTreeMap, time::Instant};

    let var = |name: &str| std::env::var(name).ok();
    let number = |name: &str, or: f64| var(name).map_or(or, |v| v.parse().unwrap());
    let file = std::fs::File::open(var("FSDVIZ_FSDLOG").unwrap()).unwrap();
    let length = number("FSDVIZ_SECONDS", 120.);
    let mode = if var("FSDVIZ_LOOK").as_deref() == Some("map") { DisplayMode::Map } else { DisplayMode::Satellite };
    let window = x11::Window { xid: 0, width: 740, height: 1100 };
    let scene = Scene::on(Renderer::with_gpu(window, Gpu::dummy(window.width, window.height), None));
    let (mut scene, _) = super::prepare(scene, "Model3", r#"{"color":0,"metallic":0,"roughness":0.5,"trim":"black"}"#).unwrap();
    scene.set_scenery(Box::new(Town::of(var("FSDVIZ_TILES").map(Into::into))));
    scene.set_live_detail(LiveDetail { lighting: LiveLighting::Full, scale: 1., replay: false });
    scene.live_camera(false, (0., 0.), 1., true);
    let layers = Layers::default().with(Layer::Hills, true).show(mode);
    let mut live = Window::default();
    let (mut frames, mut totals, mut seen) = (0_u32, vec![], vec![]);
    let mut stages: BTreeMap<&str, (f64, f64, u32)> = BTreeMap::new();
    trace::enable(trace::Reader::Page, true);
    let result = pump(file, (number("FSDVIZ_START", 0.) * 1e9) as i64, |batch| {
        let decoding = trace::span("decode");
        live.push(&batch.frames).unwrap();
        drop(decoding);
        if live.take_rollover() {
            let _span = trace::span("rollover");
            scene.reset_history();
        }
        if batch.at * 60 < i64::from(frames) * 1_000_000_000 { return true; }
        frames += 1;
        let now = batch.at as f64 * 1e-6;
        let start = Instant::now();
        let time = live.drive.log().duration;
        scene.draw(&Frame { layers, ..Frame::live(&live.drive, time) }, &live.drive, now);
        let ms = start.elapsed().as_secs_f64() * 1000.;
        trace::end_frame();
        ledger::take();
        let report = trace::take();
        totals.push(ms);
        seen.push((ms, report.stages.iter().map(|s| (s.name, s.worst)).collect::<Vec<_>>()));
        let mut slow: Vec<_> = report.stages.iter().filter(|s| s.worst > 0.).collect();
        for s in &slow {
            let e = stages.entry(s.name).or_default();
            *e = (e.0 + s.ms, e.1.max(s.worst), e.2 + u32::from(s.worst > 8.));
        }
        if ms > 16. {
            slow.sort_by(|a, b| b.worst.total_cmp(&a.worst));
            let top: Vec<_> = slow.iter().take(4).map(|s| format!("{} {:.1}", s.name, s.worst)).collect();
            eprintln!("{:8.2} s {ms:6.1} ms  {}", now / 1000., top.join(", "));
        }
        // In real time: work on other threads has the rest of the frame.
        std::thread::sleep(Duration::from_secs_f64(1. / 60.).saturating_sub(start.elapsed()));
        now < 1000. * length
    });
    trace::enable(trace::Reader::Page, false);
    assert!(matches!(result, Ok(()) | Err(END)), "{result:?}");
    let count = totals.len() as f64;
    let mean = totals.iter().sum::<f64>() / count;
    totals.sort_unstable_by(f64::total_cmp);
    let at = |q: f64| totals[((count - 1.) * q) as usize];
    eprintln!("{count} frames: mean {mean:.2} ms, p95 {:.2}, p99 {:.2}, worst {:.1}", at(0.95), at(0.99), at(1.));
    // What the slowest hundredth of them spent it on.
    seen.sort_by(|a, b| b.0.total_cmp(&a.0));
    seen.truncate((seen.len() / 100).max(1));
    let slow = |name: &str| seen.iter().flat_map(|f| &f.1).filter(|s| s.0 == name).map(|s| s.1).sum::<f64>() / seen.len() as f64;
    let mut stages: Vec<_> = stages.into_iter().collect();
    stages.sort_by(|a, b| b.1.0.total_cmp(&a.1.0));
    for (name, (sum, worst, over)) in stages { eprintln!("{name:>20} {:7.3} mean {worst:7.1} worst {over:5} over 8 ms {:6.2} when slow", sum / count, slow(name)); }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::log::frame::{crc32, encode};

    fn file(times: &[i64]) -> Vec<u8> {
        let mut out = MAGIC.to_vec();
        for &ns in times {
            let mut record = vec![];
            encode(&mut record, ns, b"source", b"frame");
            let size = (record.len() as u32).to_le_bytes();
            out.extend(size);
            out.extend(size);
            out.extend(crc32(&record).to_le_bytes());
            out.extend(record);
        }
        out
    }

    #[test]
    fn seeks_by_record_time_and_keeps_whole_frames_across_blocks() {
        let first = 1_800_000_000_000_000_000;
        let bytes = file(&[first, first + 2, first + 3, first + 20_000_002]);
        let mut batches = vec![];
        let result = pump(&bytes[..], 2, |batch| { batches.push(batch); true });
        assert_eq!(result, Err(END));
        assert_eq!(batches.iter().map(|b| b.at).collect::<Vec<_>>(), [1, 20_000_000]);
        let mut wire = Framer::new();
        for batch in batches {
            wire.push(&batch.frames);
        }
        for ns in [first + 2, first + 3, first + 20_000_002] {
            assert_eq!(wire.next().unwrap().unwrap().time_ns, ns);
        }
        assert_eq!(wire.pending(), 0);
        assert_eq!(pump(&bytes[..], i64::MAX, |_| panic!()), Err(END));
        assert_eq!(pump(&bytes[..], 0, |_| false), Ok(()));
    }

    #[test]
    fn coalesces_bursts_from_the_first_record_without_crossing_the_live_flush_interval() {
        let input = file(&[0, 3_999_999, 4_000_000, 8_500_000, 12_499_999, 12_500_000]);
        let mut times = vec![];
        let result = pump(&input[..], 0, |b| { times.push(b.at); true });
        assert_eq!(result, Err(END));
        assert_eq!(times, [3_999_999, 4_000_000, 12_499_999, 12_500_000]);
    }

    #[test]
    fn reports_the_gap_between_records_without_counting_seek_or_batch_delay() {
        let input = file(&[0, 500_000_000, 501_000_000, 510_000_000, 511_000_000, 651_000_000, 653_000_000]);
        let mut gaps = vec![];
        assert_eq!(pump(&input[..], 500_000_000, |b| { gaps.push(b.max_gap); true }), Err(END));
        assert_eq!(gaps, [1_000_000, 9_000_000, 140_000_000]);
    }

    #[test]
    fn rejects_corrupt_truncated_or_discontinuous_input() {
        let check = |data: &[u8]| pump(data, 0, |_| true).unwrap_err();
        let mut bytes = file(&[1, 2]);
        assert_eq!(check(&bytes[..bytes.len()-1]), INVALID);
        *bytes.last_mut().unwrap() ^= 1;
        assert_eq!(check(&bytes), "Block checksum mismatch");
        assert_eq!(check(&file(&[1, 0])), "Recording timestamps moved backwards");
        assert_eq!(check(&file(&[1, 1_000_000_002])), "Gap in benchmark recording");
    }
}
