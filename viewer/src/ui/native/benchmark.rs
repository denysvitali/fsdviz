//! Exercise EGL on its unnamed warm-up surface with a recorded or built-in
//! drive. No capture, window switch or vehicle input.
use super::{observed_ms, prepare, recording::Recording, Clock, Frame, Scene};
use crate::{
    analysis::route::add_pose,
    log::model::{Indicator, Lane, LanePoint, Log, Motion, Track},
    render::{quality::{LiveLighting, Quality}, x11},
    ui::model::Drive,
};
use serde::Serialize;
use std::{io::{self, Write}, thread, time::{Duration, Instant}};

const WARM: Duration = Duration::from_secs(4);
const SAMPLE: Duration = Duration::from_secs(15);

// A moving three-lane scene sampled at 20 Hz. The same eight tracks move
// relative to the ego car throughout. Exercise both ego and traffic lamps.
fn drive() -> Drive {
    let mut log = Log::default();
    for i in 0..=(WARM + SAMPLE).as_secs() * 20 + 2 {
        let time = i as f64 / 20.;
        let t = time as f32;
        log.duration = time;
        add_pose(&mut log.poses, time, 0, t * 15., 0., 0.);
        log.speed.push(time, 54.);
        log.motion.push(time, Motion {
            indicator: (7.0..10.0).contains(&t).then_some(Indicator::Left),
            ..Motion::default()
        });
        for lane in [-1, 0, 1] {
            let centre = lane as f32 * 3.6;
            let start = log.lanes.points.len() as u32;
            for y in [centre, centre + 1.8, centre - 1.8] {
                for x in [-15., 85.] {
                    log.lanes.points.push(LanePoint { x, y, dx: 100., dy: 0. });
                }
            }
            let styles = [if lane == 1 { 4 } else { 6 }, if lane == -1 { 4 } else { 6 }];
            log.lanes.packets.stage(Lane { ego: lane == 0, start, len: [2; 3], styles }).unwrap();
        }
        log.lanes.packets.commit(time, ());
        for id in 1..=8 {
            let lane = id % 3;
            let phase = 0.42 * t + id as f32;
            let a = [19., 11., 7.][lane as usize];
            log.tracks.stage(Track {
                x: a + 18. * ((id - 1) / 3) as f32 + 3. * phase.sin(),
                y: [0., 3.6, -3.6][lane as usize],
                yaw: 0., width: 1.9, height: 1.55, length: 4.8,
                vx: 1.26 * phase.cos(), vy: 0., yaw_rate: 0.,
                id, kind: if lane == 1 { 8 } else { 1 },
                alert: Default::default(),
                indicator: (id == 2 && (12.0..15.0).contains(&t)).then_some(Indicator::Right),
            }).unwrap();
        }
        log.tracks.commit(time, ());
    }
    Drive::from_log(log)
}

#[derive(Serialize)]
struct ResultData {
    adapter: String,
    recorded: bool,
    peak_tracks: usize,
    max_gap_ms: f64,
    software: bool,
    msaa: u32,
    frames: usize,
    native: usize,
    full: usize,
    smallest: (u32, u32),
    seconds: f64,
    slowest: usize,
    p95_ms: f64,
}

fn drain(scene: &Scene) -> Result<(), String> {
    scene.renderer().gpu.device.poll(wgpu::PollType::Wait {
        submission_index: None, timeout: Some(Duration::from_secs(3)),
    }).map(|_| ()).map_err(|e| e.to_string())
}

// Minimum count in any complete one-second interval. A window has its
// fewest frames just before another submission. Include the GPU drain in
// the last frame interval and count the first interval from time zero.
fn cadence(times: &[Duration]) -> (usize, f64) {
    let mut intervals = Vec::with_capacity(times.len());
    let (mut first, mut minimum) = (0, times.len());
    let mut previous = Duration::ZERO;
    for (i, &time) in times.iter().enumerate() {
        intervals.push(time - previous);
        previous = time;
        if time > Duration::from_secs(1) {
            while time - times[first] > Duration::from_secs(1) {
                first += 1;
            }
            minimum = minimum.min(i - first);
        }
    }
    intervals.sort_unstable();
    let p95 = intervals[(intervals.len() * 95).div_ceil(100) - 1];
    (minimum, p95.as_secs_f64() * 1000.)
}

pub fn benchmark(window: x11::Window, model: &str, finish: &str, night: bool, start: Option<i64>) -> Result<(), String> {
    let (mut scene, mut clock) = prepare(pollster::block_on(super::Scene::native(window))?, model, finish)?;
    scene.set_night(night);
    let recording = start.map(Recording::open).transpose()?;
    let result = measure(&mut scene, &mut clock, (window.width, window.height), recording)?;
    let mut output = io::stdout().lock();
    serde_json::to_writer(&mut output, &result).map_err(|e| e.to_string())?;
    output.flush().map_err(|e| e.to_string())
}

fn measure(scene: &mut Scene, clock: &mut Clock, size: (u32, u32), mut recording: Option<Recording>) -> Result<ResultData, String> {
    let built_in = recording.is_none().then(drive);
    let mut peak_tracks = 0;
    let mut times = Vec::with_capacity(920);
    let (mut native, mut full, mut smallest) = (0, 0, size);
    let origin = Instant::now();
    let mut start = None;
    let mut misses = 0;
    loop {
        let elapsed = origin.elapsed();
        let ms = elapsed.as_secs_f64() * 1000.;
        let drive = if let Some(input) = &mut recording {
            input.advance(elapsed, clock)?;
            if input.live.take_rollover() {
                scene.reset_history();
            }
            &input.live.drive
        } else {
            let arrival = (ms / 50.).floor() * 50.;
            clock.receive(arrival / 1000., arrival);
            built_in.as_ref().expect("built-in drive")
        };
        if let Some(time) = clock.tick(ms) {
            let log = drive.log();
            if observed_ms(&log, time).is_none() {
                if elapsed >= WARM {
                    return Err("Missing scene observations in benchmark recording".into());
                }
                continue;
            }
            if let Some(i) = log.tracks.index_at(time) {
                peak_tracks = peak_tracks.max(log.tracks.items(i).len());
            }
            drop(log);
            let detail = clock.budget.detail();
            // The wall-clock result includes decoding. Time only the
            // actual draw for adaptive detail and overload pacing.
            let draw_start = origin.elapsed().as_secs_f64() * 1000.;
            scene.set_live_detail(detail);
            if !scene.draw(&Frame::live(drive, time), drive, ms) {
                // An EGL timeout can skip a frame. Keep the elapsed time
                // in the sample without counting a submission.
                misses += 1;
                if misses >= 5 {
                    return Err("EGL benchmark surface unavailable for five consecutive frames".into());
                }
                continue;
            }
            misses = 0;
            let drawn = scene.draw_size();
            let draw_ms = origin.elapsed().as_secs_f64() * 1000. - draw_start;
            clock.native_draw(drawn, draw_start, draw_ms, true);
            if let Some(since) = start {
                smallest = smallest.min(drawn);
                if drawn == size {
                    native += 1;
                    full += usize::from(detail.lighting == LiveLighting::Full);
                }
                let elapsed = Instant::now().duration_since(since);
                if elapsed >= SAMPLE {
                    drain(scene)?;
                    times.push(since.elapsed());
                    break;
                }
                times.push(elapsed);
            } else if origin.elapsed() >= WARM {
                drain(scene)?;
                start = Some(Instant::now());
            }
        } else if elapsed >= WARM && ms - drive.duration() * 1000. > 1000. {
            return Err("Benchmark recording stopped advancing".into());
        }
        let now = origin.elapsed().as_secs_f64() * 1000.;
        let mut wait = clock.wait_ms(now);
        if let Some(input) = recording.as_ref().filter(|_| !clock.pending()) {
            wait = wait.max(input.next_ms() - now);
        }
        if wait > 0. {
            thread::sleep(Duration::from_secs_f64(wait / 1000.));
        }
    }
    let (slowest, p95_ms) = cadence(&times);
    let r = scene.renderer();
    Ok(ResultData {
        adapter: r.gpu.adapter.clone(),
        recorded: recording.is_some(),
        peak_tracks,
        max_gap_ms: recording.as_ref().map_or(0., Recording::max_gap_ms),
        software: scene.quality() == Quality::Fast,
        msaa: r.msaa(), frames: times.len(), native, full, smallest,
        seconds: times.last().unwrap().as_secs_f64(), slowest, p95_ms,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn measures_rolling_seconds_including_stalls_across_boundaries() {
        for rate in [49, 50, 60] {
            let at = |i| Duration::from_secs_f64(i as f64 / rate as f64);
            let times: Vec<_> = (1..=3 * rate).map(at).collect();
            let (minimum, p95) = cadence(&times);
            assert_eq!(minimum, rate);
            assert!((p95 - 1000. / rate as f64).abs() < 1e-5);
        }
        let times: Vec<_> = (1..=180).filter(|i| !(51..=70).contains(i))
            .map(|i| Duration::from_secs_f64(i as f64 / 60.)).collect();
        assert_eq!(cadence(&times).0, 40);
        assert_eq!(cadence(&[Duration::from_secs(2)]).0, 0);
    }

    #[test]
    fn moving_scene_spans_the_whole_sample() {
        let drive = drive();
        let log = drive.log();
        assert!(log.duration > (WARM + SAMPLE).as_secs_f64());
        assert!(log.poses.last().unwrap().meters > 280.);
        for i in [0, 203, 380] {
            assert_eq!(log.lanes.packets.items(i).len(), 3);
            assert_eq!(log.tracks.items(i).len(), 8);
        }
        assert_ne!(log.tracks.items(1)[0].x, log.tracks.items(380)[0].x);
    }
}
