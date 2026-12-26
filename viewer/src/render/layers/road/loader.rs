//! Reads the blocks of a recording that hold the scans and contours around
//! the playhead.
use crate::log::block::{lookup, Block};
use crate::log::decode::{parse_contour, record_payload};
use crate::log::model::{Blob, Log};
use crate::render::frame::RecordFile;
use std::cell::RefCell;
use std::collections::HashSet;
use std::rc::Rc;

type ReadyBlock = (Block, Option<Rc<Vec<u8>>>);

#[derive(Default)]
pub(super) struct RasterLoader {
    ready: Rc<RefCell<Vec<ReadyBlock>>>,
    in_flight: HashSet<u64>,
    failed: HashSet<u64>,
    pub had_miss: bool,
    scratch: Vec<u8>,
}

impl RasterLoader {
    pub fn reset(&mut self) {
        self.ready.borrow_mut().clear();
        self.in_flight.clear();
        self.failed.clear();
        self.had_miss = false;
    }

    pub fn drain(&mut self, log: &Log) -> (bool, bool) {
        let done: Vec<_> = self.ready.borrow_mut().drain(..).collect();
        let (mut rasters, mut contours) = (false, false);
        for (block, result) in done {
            self.in_flight.remove(&block.physical);
            match result {
                Some(data) => {
                    let (r, c) = extract_block_data(log, block, &data, &mut self.scratch);
                    rasters |= r;
                    contours |= c;
                }
                None => {
                    self.failed.insert(block.physical);
                }
            }
        }
        (rasters, contours)
    }

    pub fn fetch(&mut self, file: &RecordFile, log: &Log, time: f64, playing: bool, signals_only: bool) {
        let mut targets = log.raster_cache.take_wanted();
        targets.extend(log.contour_cache.take_wanted());
        if !targets.is_empty() {
            self.had_miss = true;
        }
        // Prefetch a few seconds around the playhead so sequential playback stays hit-free.
        let back = if playing { 0.5 } else { 1.5 };
        let until = time + if playing { 6.0 } else { 2.5 };
        if !signals_only {
            if let Some(start) = log.raster.index_at((time - back).max(0.0)) {
                let mut i = start;
                while i < log.raster.len() && log.raster.time(i) <= until {
                    let scan = log.raster.value(i);
                    for blob in [Some(scan.value), scan.area].into_iter().flatten() {
                        if let Some((offset, _)) = blob.record() {
                            if !log.raster_cache.contains(offset) {
                                targets.push(offset);
                            }
                        }
                    }
                    i += 1;
                }
            }
        }
        if let Some(start) = log.proximity_records.index_at((time - back).max(0.0)) {
            let mut i = start;
            let mut skip_before = 0u64;
            while i < log.proximity_records.len() && log.proximity_records.time(i) <= until {
                if let Some((offset, _)) = log.proximity_records.value(i).record() {
                    if offset >= skip_before && !log.contour_cache.contains(offset) {
                        targets.push(offset);
                        if let Some(b) = lookup(&log.blocks, offset) {
                            skip_before = b.logical + b.size as u64;
                        }
                    }
                }
                i += 1;
            }
        }
        // A seek waits for all that the roadside remembers (barriers/memory.rs).
        let most = if playing { 2 } else { 5 };
        for offset in targets {
            if self.in_flight.len() >= most {
                break;
            }
            let Some(block) = lookup(&log.blocks, offset) else { continue };
            if self.in_flight.contains(&block.physical) || self.failed.contains(&block.physical) {
                continue;
            }
            self.in_flight.insert(block.physical);
            let (file, ready) = (file.clone(), self.ready.clone());
            wasm_bindgen_futures::spawn_local(async move {
                let res = file.read_block(offset).await.ok().map(|(_, data)| data);
                ready.borrow_mut().push((block, res));
            });
        }
    }
}

fn extract_block_data(
    log: &Log,
    block: Block,
    data: &[u8],
    scratch: &mut Vec<u8>,
) -> (bool, bool) {
    let end = block.logical + block.size as u64;
    let n = log.raster.len();
    let mut lo = 0;
    let mut hi = n;
    while lo < hi {
        let mid = lo + (hi - lo) / 2;
        if log.raster.value(mid).value.record().map_or(0, |(o, _)| o) < block.logical {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    let mut rasters = false;
    for i in lo.saturating_sub(2)..n {
        let scan = log.raster.value(i);
        if scan.value.record().is_some_and(|(o, _)| o >= end) {
            break;
        }
        for blob in [Some(scan.value), scan.area].into_iter().flatten() {
            let Blob::Record { offset, size, start, len } = blob else { continue };
            if offset < block.logical || offset + u64::from(size) > end {
                continue;
            }
            let Ok(record) = block.record(data, offset, size as usize) else { continue };
            let Ok(payload) = record_payload(record, scratch) else { continue };
            if let Some(bytes) = payload.get(start as usize..start as usize + len as usize) {
                log.raster_cache.insert(offset, bytes);
                rasters = true;
            }
        }
    }
    // Type 15 proximity contours live in the same 2-second blocks: extract them for free.
    let pn = log.proximity_records.len();
    let (mut lo, mut hi) = (0, pn);
    while lo < hi {
        let mid = lo + (hi - lo) / 2;
        if log.proximity_records.value(mid).record().map_or(0, |(o, _)| o) < block.logical {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    let mut contours = false;
    for i in lo..pn {
        let Blob::Record { offset, size, start, len } = *log.proximity_records.value(i) else { continue };
        if offset >= end {
            break;
        }
        if offset < block.logical || offset + u64::from(size) > end {
            continue;
        }
        let Ok(record) = block.record(data, offset, size as usize) else { continue };
        let Ok(payload) = record_payload(record, scratch) else { continue };
        if let Some(bytes) = payload.get(start as usize..start as usize + len as usize) {
            if let Some(parsed) = parse_contour(bytes) {
                log.contour_cache.insert(offset, parsed);
                contours = true;
            }
        }
    }
    (rasters, contours)
}
