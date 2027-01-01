//! Stream once through the car's bounded live window. Only the first and
//! last block timestamps are needed in advance to choose the sample times.
use super::live::Window;
use crate::analysis::{audit_curbs::Curbs, audit_geo::AuditGeo};
use crate::log::{block::{Block, Decoder, HEADER, MAGIC}, frame::{parse_in_block, Record}};
use serde_json::{json, Value};
use std::{fs::File, io::{Read, Seek, SeekFrom}};
use xxhash_rust::xxh3::xxh3_64;

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;
const SECOND: i64 = 1_000_000_000;
const LENGTH: i64 = 5 * SECOND;
const STEP: i64 = SECOND / 10;
/// Kerbs ease over from scan to scan within a fifth of a second. Only steps
/// as fine as a display's tell a jump from that.
const FINE: i64 = 6;

// Uniform start within each equal-duration stratum, including the last
// valid nanosecond. Adding another drive doesn't change existing samples.
fn starts(duration: i64, count: usize, seed: &str) -> Vec<i64> {
    let n = (duration / LENGTH).min(count as i64);
    let boundary = |i: i64| (duration as i128 * i as i128 / n as i128) as i64;
    (0..n).map(|i| {
        let start = boundary(i);
        let choices = boundary(i + 1) - start - LENGTH + 1;
        let hash = xxh3_64(format!("{seed}/{i}").as_bytes());
        start + (hash % choices as u64) as i64
    }).collect()
}

fn record(data: &[u8]) -> Result<Record<'_>> {
    Ok(parse_in_block(data, 0).ok_or("Incomplete record")?.map_err(|_| "Invalid record")?)
}

fn expand(file: &mut File, block: Block, decoder: &mut Decoder) -> Result<Vec<u8>> {
    file.seek(SeekFrom::Start(block.physical))?;
    let mut bytes = vec![0; block.stored];
    file.read_exact(&mut bytes)?;
    Ok(block.expand_with(&bytes, decoder)?)
}

struct Replay {
    file: File,
    decoder: Decoder,
    blocks: std::vec::IntoIter<Block>,
    data: Vec<u8>,
    cursor: usize,
    previous: i64,
    live: Window,
}

impl Replay {
    fn advance(&mut self, until: i64) -> Result<()> {
        loop {
            let begin = self.cursor;
            while self.cursor < self.data.len() {
                let r = record(&self.data[self.cursor..])?;
                if r.time_ns < self.previous { return Err("Recording timestamps moved backwards".into()); }
                if r.time_ns > until { break; }
                self.previous = r.time_ns;
                self.cursor += r.size();
            }
            if begin < self.cursor {
                self.live.push(&self.data[begin..self.cursor])?;
            }
            if self.cursor < self.data.len() { break; }
            let Some(block) = self.blocks.next() else { break };
            self.data = expand(&mut self.file, block, &mut self.decoder)?;
            self.cursor = 0;
        }
        Ok(())
    }
}

pub fn measure(mut file: File, count: usize, seed: &str) -> Result<Value> {
    if !(1..=100).contains(&count) { return Err("Expected 1 to 100 samples".into()); }
    let size = file.metadata()?.len();
    let mut magic = [0; 8];
    file.read_exact(&mut magic)?;
    if &magic != MAGIC { return Err("Expected FSDLOG v2".into()); }
    let mut blocks = Vec::new();
    let mut offset = 8;
    while offset < size {
        let mut header = [0; HEADER];
        file.seek(SeekFrom::Start(offset))?;
        file.read_exact(&mut header)?;
        let block = Block::parse(&header, offset + HEADER as u64, 0)?;
        offset = block.physical + block.stored as u64;
        if offset > size { return Err("Incomplete block".into()); }
        blocks.push(block);
    }
    let mut decoder = Decoder::default();
    let mut blocks = blocks.into_iter();
    let data = expand(&mut file, blocks.next().ok_or("Empty recording")?, &mut decoder)?;
    let origin = record(&data)?.time_ns;
    let tail;
    let mut rest = if let Some(&last) = blocks.as_slice().last() {
        tail = expand(&mut file, last, &mut decoder)?;
        &tail[..]
    } else { &data[..] };
    let mut end = origin;
    while !rest.is_empty() {
        let r = record(rest)?;
        if r.time_ns < end { return Err("Invalid recording duration".into()); }
        end = r.time_ns;
        rest = &rest[r.size()..];
    }
    let duration = end.checked_sub(origin).ok_or("Duration overflow")?;
    let mut replay = Replay { file, decoder, blocks, data, cursor: 0, previous: origin, live: Window::default() };
    let mut windows = vec![];
    let seconds = |t: i64| t as f64 / SECOND as f64;
    for start in starts(duration, count, seed) {
        let mut geo = AuditGeo::default();
        let mut curbs = Curbs::default();
        let mut frames = vec![];
        // Prime the lane fit and crossing votes with already received scans.
        let warmup = (start / STEP).min(10);
        for i in -warmup..50 {
            let t = start + i * STEP;
            for back in (0..if i > 0 { FINE } else { 1 }).rev() {
                let now = origin + t - back * STEP / FINE;
                replay.advance(now)?;
                if replay.live.take_rollover() { geo.reset_history(); }
                let drive = &replay.live.drive;
                let log = drive.log();
                if i >= 0 && seconds(now - replay.previous) <= 0.5 { curbs.push(&log, log.duration, &mut drive.roadside.borrow_mut()); }
            }
            let log = replay.live.drive.log();
            let age = seconds(origin + t - replay.previous);
            let mut frame = if age <= 0.5 {
                json!(geo.frame(&log, log.duration))
            } else {
                json!({"crossingCoverage":false, "crossings":[]})
            };
            if i < 0 { continue; }
            frame["t"] = json!(seconds(t));
            frame["age"] = json!(age);
            frames.push(frame);
        }
        windows.push(json!({"start":seconds(start), "frames":frames, "curbs":curbs.finish()}));
    }
    Ok(json!({"duration":seconds(duration), "windows":windows}))
}

#[test]
fn reproducible_complete_stratified_samples() {
    assert!(starts(LENGTH - 1, 5, "a").is_empty());
    assert_eq!(starts(2 * LENGTH, 5, "a"), [0, LENGTH]);
    let samples = starts(50 * SECOND, 5, "a");
    assert_eq!(samples, starts(50 * SECOND, 5, "a"));
    assert_ne!(samples, starts(50 * SECOND, 5, "b"));
    for (i, &start) in samples.iter().enumerate() {
        assert!((i as i64 * 2 * LENGTH..=(i as i64 * 2 + 1) * LENGTH).contains(&start));
    }
}
