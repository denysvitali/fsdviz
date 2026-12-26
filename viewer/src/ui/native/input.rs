//! The records on stdin: window state with FSD frames, tile answers and
//! the choice of background.
use crate::scenery::{wire, Fetched, TileKey};
use crate::ui::layers::DisplayMode;
use std::{io::{self, Read}, sync::mpsc};

pub(super) struct Batch {
    pub width: u16,
    pub height: u16,
    pub night: bool,
    pub state: u16,
    pub preflight: bool,
    pub parked: bool,
    pub held: bool,
    pub drag: (f32, f32),
    pub zoom: f32,
    pub reset: bool,
    /// QtCar's AP pane is collapsed (`GUI_clusterTargetState` Normal).
    pub collapsed: bool,
    /// What the last background record asked for.
    pub background: DisplayMode,
    pub records: Vec<u8>,
}

/// One stdin record after the startup assets.
enum Input {
    Batch(Batch),
    Tile(TileKey, Fetched),
    Background(DisplayMode),
}

/// Header flags of a background record. No batch or tile answer has them.
const BACKGROUND_FLAG: u8 = 0x80;

/// A width-0 header with only [`BACKGROUND_FLAG`] and byte 9 set, and no payload.
fn background(header: &[u8; 15]) -> Option<DisplayMode> {
    let quiet = header[..8].iter().chain(&header[10..]).all(|&b| b == 0);
    if !quiet || header[8] != BACKGROUND_FLAG {
        return None;
    }
    match header[9] {
        0 => Some(DisplayMode::Satellite),
        1 => Some(DisplayMode::Map),
        2 => Some(DisplayMode::Hybrid),
        _ => None,
    }
}

impl Input {
    fn read(input: &mut impl Read) -> io::Result<Self> {
        let mut header = [0; 15];
        input.read_exact(&mut header)?;
        // Other records use width 0, which no batch has.
        if header[..4] == [0; 4] {
            if let Some(mode) = background(&header) {
                return Ok(Input::Background(mode));
            }
            let len = wire::response_len(&header).ok_or(io::ErrorKind::InvalidData)?;
            let mut payload = vec![0; len];
            input.read_exact(&mut payload)?;
            let (key, fetched) = wire::decode_response(payload).ok_or(io::ErrorKind::InvalidData)?;
            return Ok(Input::Tile(key, fetched));
        }
        Batch::parse(input, header).map(Input::Batch)
    }
}

impl Batch {
    #[cfg(test)]
    fn read(input: &mut impl Read) -> io::Result<Self> {
        let mut header = [0; 15];
        input.read_exact(&mut header)?;
        Self::parse(input, header)
    }

    fn parse(input: &mut impl Read, header: [u8; 15]) -> io::Result<Self> {
        let width = u16::from_le_bytes([header[0], header[1]]);
        let height = u16::from_le_bytes([header[2], header[3]]);
        let len = u32::from_le_bytes(header[4..8].try_into().unwrap());
        let flags = header[8];
        let preflight = flags & 2 != 0;
        let parked = flags & 4 != 0;
        let held = flags & 8 != 0;
        let pinch = flags & 16 != 0;
        let reset = flags & 32 != 0;
        if flags & !127 != 0 || (preflight && (held || reset)) || (pinch && !held) || (reset && held) {
            return Err(io::ErrorKind::InvalidData.into());
        }
        if !(200..=4096).contains(&width) || !(200..=4096).contains(&height) || !(1..=256 * 1024).contains(&len) {
            return Err(io::ErrorKind::InvalidData.into());
        }
        let mut records = vec![0; len as usize];
        input.read_exact(&mut records)?;
        let dx = i16::from_le_bytes([header[9], header[10]]);
        let dy = i16::from_le_bytes([header[11], header[12]]);
        let (drag, zoom) = if pinch {
            if !(4096..=16384).contains(&dx) || dy != 0 {
                return Err(io::ErrorKind::InvalidData.into());
            }
            ((0., 0.), f32::from(dx) / 8192.)
        } else if held {
            ((f32::from(dx), f32::from(dy)), 1.)
        } else {
            ((0., 0.), 1.)
        };
        let state = u16::from_le_bytes([header[13], header[14]]);
        Ok(Self { width, height, state, drag, zoom, reset, night: flags & 1 != 0, preflight, parked, held, collapsed: flags & 64 != 0, background: DisplayMode::Satellite, records })
    }
}

// Capture flushes up to every 4 ms. Let the reader stay ahead through a
// missed refresh without depending on thread wakeups between each packet.
// Never drop a batch: a single record can straddle two of them.
pub(super) const QUEUE: usize = 16;

/// Tile answers go to `tiles`, never ahead of or instead of a batch.
/// A full tile queue drops the answer: the cache times it out and asks
/// again. Without scenery, answers are validated and dropped.
pub(super) fn batches(tiles: Option<mpsc::SyncSender<(TileKey, Fetched)>>) -> mpsc::Receiver<Batch> {
    let (tx, rx) = mpsc::sync_channel(QUEUE);
    std::thread::spawn(move || {
        let mut input = io::stdin().lock();
        let mut background = DisplayMode::Satellite;
        loop {
            match Input::read(&mut input) {
                Ok(Input::Background(mode)) => background = mode,
                Ok(Input::Batch(batch)) => {
                    let batch = Batch { background, ..batch };
                    if tx.send(batch).is_err() {
                        break;
                    }
                }
                Ok(Input::Tile(key, fetched)) => {
                    if let Some(tiles) = &tiles {
                        let _ = tiles.try_send((key, fetched));
                    }
                }
                Err(_) => break,
            }
        }
    });
    rx
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn batches_are_bounded_and_complete() {
        let packet = |w: u16, h: u16, n: u32| {
            let mut bytes = Vec::from(w.to_le_bytes());
            bytes.extend(h.to_le_bytes());
            bytes.extend(n.to_le_bytes());
            bytes.push(9);
            bytes.extend((-15_i16).to_le_bytes());
            bytes.extend(20_i16.to_le_bytes());
            bytes.extend(0x8021_u16.to_le_bytes());
            bytes.extend(b"abc");
            bytes
        };
        let batch = Batch::read(&mut packet(740, 1100, 3).as_slice()).unwrap();
        assert_eq!((batch.width, batch.height), (740, 1100));
        assert_eq!(batch.records, b"abc");
        assert_eq!(batch.drag, (-15., 20.));
        assert_eq!(batch.state, 0x8021);
        assert!(batch.night && !batch.preflight);
        let mut warm = packet(740, 1100, 3);
        for flags in [2, 3, 6, 7] {
            warm[8] = flags;
            let batch = Batch::read(&mut warm.as_slice()).unwrap();
            assert!(batch.preflight);
            assert_eq!(batch.night, flags & 1 != 0);
            assert_eq!(batch.parked, flags & 4 != 0);
        }
        let mut invalid = packet(740, 1100, 3);
        invalid[8] = 12;
        let held = Batch::read(&mut invalid.as_slice()).unwrap();
        assert!(held.parked && held.held);
        invalid[8] = 8;
        assert!(Batch::read(&mut invalid.as_slice()).unwrap().held);
        invalid[8] = 24;
        assert!(Batch::read(&mut invalid.as_slice()).is_err());
        invalid[9..13].copy_from_slice(&4096_u32.to_le_bytes());
        let pinch = Batch::read(&mut invalid.as_slice()).unwrap();
        assert_eq!((pinch.zoom, pinch.drag), (0.5, (0., 0.)));
        invalid[8] = 32;
        assert!(Batch::read(&mut invalid.as_slice()).unwrap().reset);
        invalid[8] = 64 | 4;
        let folded = Batch::read(&mut invalid.as_slice()).unwrap();
        assert!(folded.collapsed && folded.parked);
        for flags in [10, 16, 26, 34, 40, 128] {
            invalid[8] = flags;
            assert!(Batch::read(&mut invalid.as_slice()).is_err());
        }
        for (w, h, n) in [(0, 800, 3), (800, 4097, 3), (800, 500, 0), (800, 500, 4), (800, 500, 262145)] {
            assert!(Batch::read(&mut packet(w, h, n).as_slice()).is_err());
        }
    }

    #[test]
    fn tile_answers_interleave_with_batches_and_are_strictly_checked() {
        use crate::scenery::{Source, TileId};
        let key = TileKey { source: Source::OpenFreeMap, tile: TileId { z: 14, x: 8580, y: 5737 } };
        let mut stream = wire::encode_response(key, &Fetched::Ok(vec![1, 2]));
        let mut batch = Vec::from(740_u16.to_le_bytes());
        batch.extend(1100_u16.to_le_bytes());
        batch.extend(1_u32.to_le_bytes());
        batch.extend([0; 7]);
        batch.push(b'x');
        stream.extend(&batch);
        stream.extend(wire::encode_response(key, &Fetched::Missing));
        let mut input = stream.as_slice();
        assert!(matches!(Input::read(&mut input), Ok(Input::Tile(k, Fetched::Ok(b))) if k == key && b == [1, 2]));
        assert!(matches!(Input::read(&mut input), Ok(Input::Batch(b)) if b.records == b"x"));
        assert!(matches!(Input::read(&mut input), Ok(Input::Tile(_, Fetched::Missing))));
        assert!(Input::read(&mut input).is_err());
        // Backgrounds: byte 9, and nothing else but the flag.
        let mut record = [0; 15];
        record[8] = BACKGROUND_FLAG;
        for (byte, mode) in [(0, DisplayMode::Satellite), (1, DisplayMode::Map), (2, DisplayMode::Hybrid)] {
            record[9] = byte;
            assert!(matches!(Input::read(&mut record.as_slice()), Ok(Input::Background(m)) if m == mode));
        }
        for (at, byte) in [(9, 3), (8, BACKGROUND_FLAG | 1), (4, 1), (10, 1), (14, 1)] {
            let mut bad = record;
            bad[at] = byte;
            assert!(Input::read(&mut bad.as_slice()).is_err());
        }
        // A width-0 header that isn't a valid tile answer stops the stream.
        let mut bad = wire::encode_response(key, &Fetched::Failed);
        bad[13] = 1;
        assert!(Input::read(&mut bad.as_slice()).is_err());
    }
}
