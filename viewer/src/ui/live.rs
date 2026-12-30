//! Keep the recent scene and overlap windows to retain sparse observations.
use super::model::Drive;
use crate::log::frame::Framer;

#[cfg(any(test, target_arch = "wasm32"))]
pub(super) mod preview;
mod clock;
pub(super) use clock::Clock;

#[derive(Default)]
pub(super) struct Window {
    wire: Framer,
    pub drive: Drive,
    since: f64,
    next: Option<(Drive, f64)>,
    changed: bool,
}

impl Window {
    pub fn take_rollover(&mut self) -> bool {
        std::mem::take(&mut self.changed)
    }

    pub fn push(&mut self, mut bytes: &[u8]) -> Result<bool, &'static str> {
        let mut updated = false;
        while let Some(item) = self.wire.next_in(&mut bytes) {
            let r = item.map_err(|_| "Invalid live frame")?;
            let Ok((now, bytes, count)) = self.drive.reading(|b| {
                b.live_record(r).map(|()| (b.log().duration, b.live_bytes(), b.log().records))
            }) else {
                continue;
            };
            updated = true;
            if let Some((next, start)) = &self.next {
                let ready = next.reading(|b| {
                    b.live_record(r).map(|()| {
                        now - start >= 1. || b.live_bytes() >= 2 << 20 || b.log().records >= 2048
                    })
                })?;
                if ready {
                    next.inherit(&self.drive);
                    (self.drive, self.since) = self.next.take().unwrap();
                    self.changed = true;
                }
            } else if now - self.since >= 9. || bytes >= 8 << 20 || count >= 8192 {
                let next = Drive::new();
                self.drive.reading(|old| next.reading(|b| b.continue_live(old)));
                self.next = Some((next, now));
            }
        }
        Ok(updated)
    }
}

#[test]
fn fragmented_live_feed_rolls_over_without_losing_the_current_sample() {
    use crate::log::{block::Block, frame::crc32};
    let file = include_bytes!("../../testdata/speed.fsdv2");
    let mut bytes = Block::parse(&file[8..20], 8, 0)
        .unwrap()
        .expand(&file[20..])
        .unwrap();
    // The fixture holds two equal-length speed records. Replay only the first.
    bytes.truncate(bytes.len() / 2);
    let mut live = Window::default();
    let mut swaps = 0;
    for i in 0..300 {
        bytes[..8].copy_from_slice(&(i as i64 * 100_000_000).to_le_bytes());
        let crc = crc32(&[&bytes[..14], &bytes[18..]].concat());
        bytes[14..18].copy_from_slice(&crc.to_le_bytes());
        assert!(!live.push(&bytes[..17]).unwrap());
        assert!(live.push(&bytes[17..]).unwrap());
        swaps += usize::from(live.take_rollover());
        assert!(!live.take_rollover());
        assert!((live.drive.duration() - i as f64 * 0.1).abs() < 1e-8);
        // At 10 Hz, at most 20 s of speed history plus this window.
        assert!(live.drive.log().speed.len() <= 301);
        assert!(live.drive.speed_at(live.drive.duration()).is_some());
    }
    assert_eq!(swaps, 3);
    bytes[20] ^= 1;
    assert!(live.push(&bytes).is_err());
}

/// Feed the exact same checksummed records through both decoders. Sample
/// across window boundaries, including the newest observations.
#[test]
#[ignore = "needs FSDVIZ_FSDLOG recording"]
fn live_window_parity() {
    use crate::analysis::parking::feed::Feed;
    use crate::log::block::{Block, HEADER, MAGIC};
    use std::io::{Read, ErrorKind};
    fn ground(log: &crate::log::model::Log, time: f64) -> Vec<crate::log::model::Landmark> {
        use crate::analysis::{landmark_hold::held, pose::{display_pose, poses_at}};
        let poses = poses_at(&log.poses, &log.route, time);
        let now = display_pose(log, poses, time, false);
        held(&log.landmarks, poses, time, now.as_ref(), |k| !(2..=27).contains(&k))
    }
    fn road_grid(log: &crate::log::model::Log, time: f64) -> Option<f64> {
        let mut shown = None;
        crate::analysis::world::World::default().section(log, time, &mut shown);
        shown.map(|s| s.samples[0].pose.meters)
    }
    fn registration(log: &crate::log::Log, time: f64) -> Option<crate::analysis::geo::GeoFrame> {
        use crate::analysis::{geo::Registration, pose::{display_pose, poses_at}};
        let poses = poses_at(&log.poses, &log.route, time);
        let now = display_pose(log, poses, time, false);
        Registration::default().at(&log.route, poses, now.as_ref(), time)
    }
    fn roadside(drive: &Drive, time: f64) -> Option<Vec<Vec<crate::analysis::barriers::outline::Lip>>> {
        let mut memory = drive.roadside.borrow_mut();
        memory.follow(&drive.log(), time);
        let [_, known] = memory.at(time, crate::analysis::barriers::memory::EASE);
        known.map(|(side, _)| side.outline.lines.clone())
    }
    let mut file = std::fs::File::open(std::env::var("FSDVIZ_FSDLOG").unwrap()).unwrap();
    let mut magic = [0; 8];
    file.read_exact(&mut magic).unwrap();
    assert_eq!(&magic, MAGIC);
    let archive = Drive::new();
    archive.push(&magic);
    let mut live = Window::default();
    let (mut samples, mut swaps, mut peak) = (0, 0, 0);
    let mut min_overlap = f64::INFINITY;
    let mut paint = Feed::default();
    let mut prev = 0.;
    let mut header = [0; HEADER];
    loop {
        if let Err(e) = file.read_exact(&mut header) {
            assert_eq!(e.kind(), ErrorKind::UnexpectedEof);
            break;
        }
        let block = Block::parse(&header, 8, 0).unwrap();
        let mut data = vec![0; block.stored];
        file.read_exact(&mut data).unwrap();
        let records = block.expand(&data).unwrap();
        let base = live.wire.offset();
        let mut sent = 0;
        for part in records.chunks(64 << 10) {
            let updated = live.push(part).unwrap();
            // Replay votes on object classes using future reports too.
            // Give both decoders the same prefix, including at rollovers
            // inside a block. Repack only complete records as a raw block.
            let end = (live.wire.offset() - base) as usize;
            if end > sent {
                let batch = &records[sent..end];
                let size = batch.len() as u32;
                let crc = crate::log::frame::crc32(batch);
                archive.push(&[size, size, crc].map(u32::to_le_bytes).concat());
                archive.push(batch);
                sent = end;
            }
            if !updated { continue; }
            let now = live.drive.duration();
            assert_eq!(now, archive.duration());
            assert!(now >= prev);
            prev = now;
            let rolled = live.take_rollover();
            let log = live.drive.log();
            paint.follow(&log, now, true);
            if rolled {
                swaps += 1;
                min_overlap = min_overlap.min(now - live.since);
                peak = peak.max(log.heap().iter().map(|v| v.1).sum::<usize>());
                assert_eq!(ground(&log, now), ground(&archive.log(), now), "ground objects changed at {now:.3}");
                assert!(roadside(&live.drive, now) == roadside(&archive, now), "roadside changed at {now:.3}");
                assert!(registration(&log, now) == registration(&archive.log(), now), "map registration changed at {now:.3}");
                let mut sought = Feed::default();
                sought.follow(&archive.log(), now, false);
                assert!(paint == sought, "remembered paint changed at {now:.3}");
                let camera = |l: &crate::log::Log| crate::analysis::clearance::park_view(l, now);
                assert_eq!(camera(&log), camera(&archive.log()), "park view changed at {now:.3}");
                if log.raster.sample(now).is_none() && log.lanes.packets.index_at(now).is_some() {
                    assert_eq!(road_grid(&log, now), road_grid(&archive.log(), now), "road grid shifted at {now:.3}");
                }
            }
            let time = now;
            let expected = archive.turn_signal(time);
            let shown = live.drive.turn_signal(time);
            assert_eq!(shown.map(|x| x.0), expected.map(|x| x.0), "at {time}");
            if let (Some(a), Some(b)) = (shown, expected) {
                assert!((a.1 - b.1).abs() < 1e-6, "blink restarted at {time}");
            }
            if let Some(p) = log.poses.last() {
                let all = archive.log();
                let i = all.poses.partition_point(|a| a.time < p.time);
                assert!(all.poses[i..].iter().take_while(|a| a.time == p.time).any(|a| a == p));
            }
            if let Some((_, tile)) = log.parking.last() {
                assert!(log.blob(tile.surface.jpeg).is_some());
            }
            samples += 1;
        }
        assert_eq!(sent, records.len());
    }
    assert!(samples > 0);
    eprintln!("{samples} samples, {swaps} swaps, minimum overlap {min_overlap:.3} s, peak new history {peak} bytes");
}
