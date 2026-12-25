//! Disposable, private cache of decoded columns. Large point clouds and
//! blobs span several pages. No packet bytes or parking JPEGs are copied.
//! The block index still addresses the original FSDLOG, including records
//! whose contents this version of the decoder doesn't understand.
use super::{BevPoint, Column, Log};
use bincode::{config, Decode, Encode};
use xxhash_rust::xxh3::xxh3_128_with_seed;

/// Bump when the layout *or decoder semantics* change.
pub const VERSION: u64 = 14;
pub const MAX_PAGE: usize = 64 << 20;

fn encode(value: impl Encode, page: &mut Vec<u8>) -> Option<()> {
    struct Bounded<'a>(&'a mut Vec<u8>);
    impl bincode::enc::write::Writer for Bounded<'_> {
        fn write(&mut self, bytes: &[u8]) -> Result<(), bincode::error::EncodeError> {
            if self.0.len() + bytes.len() > MAX_PAGE - 16 {
                return Err(bincode::error::EncodeError::UnexpectedEnd);
            }
            self.0.extend_from_slice(bytes);
            Ok(())
        }
    }
    bincode::encode_into_writer(value, Bounded(page), config::legacy()).ok()?;
    Some(())
}

fn decode<T: Decode<()>>(data: &[u8]) -> Option<T> {
    let (value, n) = bincode::decode_from_slice(data, config::legacy().with_limit::<MAX_PAGE>()).ok()?;
    (n == data.len()).then_some(value)
}

// Legacy bincode encodes fixed-width numeric arrays contiguously on
// little-endian hosts. Copy them a chunk at a time without interpreting
// millions of i16s individually. Keep the original encoder and format.
#[cfg(target_endian = "little")]
fn bulk_stream<T: bytemuck::Pod>(mut data: &[u8]) -> Option<super::Stream<T>> {
    use super::Column;
    fn length(data: &mut &[u8]) -> Option<usize> {
        let (n, rest) = data.split_first_chunk::<8>()?;
        *data = rest;
        u64::from_le_bytes(*n).try_into().ok()
    }
    fn column<T: bytemuck::Pod>(data: &mut &[u8]) -> Option<Column<T>> {
        let count = length(data)?;
        let mut chunks = Vec::new();
        for i in 0..count {
            let n = length(data)?;
            if n == 0 || n > Column::<T>::CAP || (i + 1 < count && n != Column::<T>::CAP) {
                return None;
            }
            let (chunk, rest) = data.split_at_checked(n * size_of::<T>())?;
            chunks.push(bytemuck::pod_collect_to_vec(chunk));
            *data = rest;
        }
        Some(Column { chunks })
    }
    let time = column(&mut data)?;
    let value = column(&mut data)?;
    (time.len() == value.len() && data.is_empty()).then_some(super::Stream { time, value })
}

#[cfg(target_endian = "big")]
use decode as bulk_stream;

macro_rules! read_field {
    (proximity, $data:expr) => { bulk_stream($data) };
    (proximity_cm, $data:expr) => { bulk_stream($data) };
    (forecasts, $data:expr) => { bulk_stream($data) };
    ($field:ident, $data:expr) => { decode($data) };
}

// The detection points alone can exceed MAX_PAGE. Group their existing
// chunks into pages of at most 6 MiB. Keep every boundary: a group can
// leave a gap and the indices in PointGroup span those gaps.
const POINT_CHUNKS: usize = 8;

fn pack_points(chunks: &[Vec<BevPoint>], page: &mut Vec<u8>) -> Option<()> {
    for chunk in chunks {
        encode(bytemuck::cast_slice::<_, u8>(chunk), page)?;
    }
    Some(())
}

fn restore_points(chunks: &mut [Vec<BevPoint>], mut bytes: &[u8]) -> Option<()> {
    for chunk in chunks {
        let (data, n): (&[u8], _) = bincode::borrow_decode_from_slice(bytes, config::legacy()).ok()?;
        let size = size_of::<BevPoint>();
        if data.is_empty() || data.len() > Column::<BevPoint>::CAP * size || !data.len().is_multiple_of(size) {
            return None;
        }
        *chunk = bytemuck::pod_collect_to_vec(data);
        bytes = &bytes[n..];
    }
    bytes.is_empty().then_some(())
}

// Assign stable page numbers to both reads and writes. Exhaustive destructuring
// makes adding a new column a compile error until the layout is updated.
macro_rules! columns {
    ($($field:ident),+) => {
        const NAMES: &[&str] = &["header", "points", $(stringify!($field)),+];
        const FIXED: usize = NAMES.len();

        pub fn pages(log: &Log) -> usize {
            FIXED + log.blobs.chunks.len() + log.points.points.chunks.len().div_ceil(POINT_CHUNKS)
        }

        pub fn pack(log: &Log, key: u64, index: usize, page: &mut Vec<u8>) -> Option<()> {
            let Log { blobs, points, raster_cache: _, contour_cache: _, $($field),+ } = log;
            page.clear();
            let mut at = 2;
            if index == 0 {
                encode((blobs.chunks.len(), points.points.chunks.len()), page)?;
            } else if index == 1 {
                encode((points.frame, &points.packets), page)?;
            } else if index >= FIXED {
                let i = index - FIXED;
                if let Some(chunk) = blobs.chunks.get(i) {
                    encode(chunk, page)?;
                } else {
                    let group = points.points.chunks.chunks(POINT_CHUNKS).nth(i - blobs.chunks.len())?;
                    pack_points(group, page)?;
                }
            } else {
                $(
                    if at == index {
                        encode($field, page)?;
                    }
                    at += 1;
                )+
                debug_assert_eq!(at, FIXED);
            }
            let hash = xxh3_128_with_seed(page, key ^ index as u64);
            page.extend(hash.to_le_bytes());
            Some(())
        }

        pub fn restore(log: &mut Log, key: u64, index: usize, page: &[u8]) -> Option<()> {
            let (bytes, check) = page.split_at_checked(page.len().checked_sub(16)?)?;
            if page.len() > MAX_PAGE || xxh3_128_with_seed(bytes, key ^ index as u64).to_le_bytes() != check {
                return None;
            }
            if index == 0 {
                let (blobs, chunks): (usize, usize) = decode(bytes)?;
                if blobs > 128 || chunks > 2048 {
                    return None;
                }
                log.blobs.chunks = vec![vec![]; blobs];
                log.points.points.chunks = vec![vec![]; chunks];
                return Some(());
            }
            if index == 1 {
                (log.points.frame, log.points.packets) = decode(bytes)?;
                return Some(());
            }
            if index >= FIXED {
                let i = index - FIXED;
                if let Some(chunk) = log.blobs.chunks.get_mut(i) {
                    *chunk = decode(bytes)?;
                    return Some(());
                }
                let group = log.points.points.chunks.chunks_mut(POINT_CHUNKS).nth(i - log.blobs.chunks.len())?;
                return restore_points(group, bytes);
            }
            let mut at = 2;
            $(
                if at == index {
                    log.$field = read_field!($field, bytes)?;
                    return Some(());
                }
                at += 1;
            )+
            debug_assert_eq!(at, FIXED);
            None
        }
    }
}

columns!(
    blocks, start_ms, duration, records, sequence, warning, channels, speed, motion, brakes, openings, poses, engaged,
    interventions, available, gears, tracks, landmarks, objects, signals, lanes, route, remaining,
    nav_states, planner, destination, furniture,
    notices, compass, proximity, proximity_cm, proximity_records, edges, line_points, lagu, raster, forecasts,
    autopark, texts, volumes, parking, targets, matches, map_edges, park_poses
);

/// Queue large independent columns together so decompression of the next
/// one can overlap restoration of this one. Read the header before any
/// variable-length data so the reader knows how many pages to expect.
pub fn restore_order() -> [usize; FIXED] {
    let mut order = std::array::from_fn(|i| i);
    order[1..].sort_by_key(|&i| !matches!(NAMES[i],
        "channels" | "tracks" | "lanes" | "proximity" | "edges" | "lagu" | "forecasts" | "texts" | "volumes"));
    order
}

#[test]
fn point_pages_preserve_group_offsets_across_gaps() {
    use super::PointGroup;

    let mut log = Log::default();
    let cap = Column::<BevPoint>::CAP;
    let cloud = &mut log.points;
    cloud.frame = 7;
    // As when push_group moves a group to a new chunk, each starts
    // a whole chunk after the last even when the last has room left.
    for i in 0..=POINT_CHUNKS {
        let len = cap / 2 + i;
        let p = BevPoint { x: -(i as i16), y: 200, direction: -99 };
        cloud.points.chunks.push(vec![p; len]);
        cloud.packets.stage(PointGroup { kind: 2, color: 1, start: (i * cap) as u32, len: len as u32 }).unwrap();
        cloud.packets.commit(i as f64, ());
    }
    let blob = log.blobs.add(&[23, 5]);
    let mut page = vec![];
    let mut restored = Log::default();
    let fixed = restore_order();
    assert_eq!(pages(&log), FIXED + 3);
    for i in fixed.into_iter().chain(FIXED..pages(&log)) {
        pack(&log, 3, i, &mut page).unwrap();
        restore(&mut restored, 3, i, &page).unwrap();
        assert_eq!(pages(&restored), pages(&log));
    }
    assert_eq!(restored.blob(blob), log.blob(blob));
    assert_eq!(restored.points.frame, log.points.frame);
    for (a, b) in restored.points.packets.all_items().zip(log.points.packets.all_items()) {
        assert_eq!(a, b);
        assert_eq!(restored.points.points(a), log.points.points(b));
    }
    assert_eq!(restored.points.packets.len(), POINT_CHUNKS + 1);
    assert!(pack(&log, 3, pages(&log), &mut page).is_none());
}

#[test]
fn point_chunks_reject_incomplete_and_trailing_data() {
    let mut page = vec![];
    let mut dest = [vec![]];
    pack_points(&[vec![BevPoint { x: -1, y: 2, direction: 3 }]], &mut page).unwrap();
    assert!(restore_points(&mut dest, &page[..page.len() - 1]).is_none());
    page.push(0);
    assert!(restore_points(&mut dest, &page).is_none());
    page.clear();
    encode(&[3u8; 5][..], &mut page).unwrap();
    assert!(restore_points(&mut dest, &page).is_none());
}

#[test]
fn restore_visits_each_fixed_page_once_after_the_header() {
    let mut order = restore_order();
    assert_eq!(order[0], 0);
    order.sort_unstable();
    assert_eq!(order, std::array::from_fn(|i| i));
}

#[test]
fn numeric_pages_match_the_standard_codec_across_chunk_boundaries() {
    use super::{Forecast, Stream, FORECAST_POINTS, FORECAST_STRIDE};
    let mut proximity = Stream::default();
    let mut forecasts = Stream::default();
    for i in 0..2101 {
        let t = i as f64 / 20.;
        proximity.push(t, [i as i16 - 1500; 720]);
        forecasts.push(t, Forecast { duration: t as f32, data: [i as i16; FORECAST_STRIDE * FORECAST_POINTS] });
    }
    let mut page = vec![];
    encode(&proximity, &mut page).unwrap();
    let copy: Stream<[i16; 720]> = bulk_stream(&page).unwrap();
    assert!(copy.iter().eq(proximity.iter()));
    assert!(bulk_stream::<[i16; 720]>(&page[..page.len() - 1]).is_none());
    page.clear();
    encode(&forecasts, &mut page).unwrap();
    let copy: Stream<Forecast> = bulk_stream(&page).unwrap();
    assert!(copy.iter().eq(forecasts.iter()));
    page.push(0);
    assert!(bulk_stream::<Forecast>(&page).is_none());
}

#[test]
#[ignore = "needs FSDVIZ_FSDLOG recording"]
fn benchmark_cache() {
    use std::io::Read;
    use std::time::{Duration, Instant};

    let mut f = std::fs::File::open(std::env::var("FSDVIZ_FSDLOG").expect("FSDVIZ_FSDLOG")).unwrap();
    let mut b = super::LogBuilder::new();
    let mut page = vec![0; 1 << 20];
    let started = Instant::now();
    loop {
        let n = f.read(&mut page).unwrap();
        if n == 0 { break; }
        b.push(&page[..n]);
    }
    let source = b.finish().unwrap();
    assert!(source.warning.is_empty());
    let cold = started.elapsed();
    let mut copy = Log::default();
    let (mut bytes, mut write, mut read) = (0, Duration::ZERO, Duration::ZERO);
    for i in 0..pages(&source) {
        let at = Instant::now();
        pack(&source, 100, i, &mut page).unwrap();
        write += at.elapsed();
        bytes += page.len();
        let at = Instant::now();
        restore(&mut copy, 100, i, &page).unwrap();
        read += at.elapsed();
    }
    for i in 0..pages(&source) {
        pack(&source, 100, i, &mut page).unwrap();
        let check = page[page.len()-16..].to_vec();
        pack(&copy, 100, i, &mut page).unwrap();
        assert!(page.ends_with(&check));
    }
    eprintln!("{} records, {bytes} bytes, cold {cold:?}, encode {write:?}, restore {read:?}", copy.records);
}
