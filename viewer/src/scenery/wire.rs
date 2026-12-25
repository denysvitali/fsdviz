//! Native AP pane tile records (docs/scenery.md § Native protocol).
//! The renderer asks on stdout; the Go controller fetches and answers on
//! stdin between FSD batches.
//!
//! Request (stdout, 11 bytes): tag 1 · source · z · x u32 LE · y u32 LE.
//! Frame replies start with 60 and counters records with 0.
//!
//! Response (stdin): a 15-byte header shaped like a batch header but
//! with width = height = 0 (batches need ≥ 200), flags = 0x40 and every
//! other byte zero except the u32 LE payload length at 4..8; then the
//! payload: source · z · status · 0 · x u32 LE · y u32 LE · body.
//! Status 0 = ok (body 1..=MAX_TILE_BYTES), 1 = missing, 2 = failed,
//! 3 = refused (Google declined: no key, off, daily cap, 401/403/429;
//! all three with an empty body).
use super::cache::{Fetched, TileKey, TileSource, MAX_TILE_BYTES};
use super::tile::{Google, Source, TileId};
use std::cell::RefCell;
use std::rc::Rc;
use std::sync::mpsc;
use std::time::{Duration, Instant};

/// After a refusal the AP pane uses the free sources this long.
const REFUSED: Duration = Duration::from_secs(300);

pub const REQUEST_TAG: u8 = 1;
pub const REQUEST_LEN: usize = 11;
/// Batch header flag bit marking a tile response.
pub const TILE_FLAG: u8 = 0x40;
pub const RESPONSE_HEAD: usize = 12;

pub fn encode_request(key: TileKey) -> [u8; REQUEST_LEN] {
    let mut out = [0; REQUEST_LEN];
    out[0] = REQUEST_TAG;
    out[1] = key.source as u8;
    out[2] = key.tile.z;
    out[3..7].copy_from_slice(&key.tile.x.to_le_bytes());
    out[7..11].copy_from_slice(&key.tile.y.to_le_bytes());
    out
}

fn key(source: u8, z: u8, x: &[u8], y: &[u8]) -> Option<TileKey> {
    let source = Source::from_byte(source)?;
    let (x, y) = (u32::from_le_bytes(x.try_into().ok()?), u32::from_le_bytes(y.try_into().ok()?));
    let tile = TileId::new(z, x, y).filter(|t| t.z <= source.max_zoom())?;
    Some(TileKey { source, tile })
}

/// Inverse of [`encode_request`] (the Go side mirrors it).
pub fn decode_request(b: &[u8; REQUEST_LEN]) -> Option<TileKey> {
    (b[0] == REQUEST_TAG).then(|| key(b[1], b[2], &b[3..7], &b[7..11])).flatten()
}

/// The payload length of a tile response header, or None when `header`
/// is not a valid one (it may still be a batch header).
pub fn response_len(header: &[u8; 15]) -> Option<usize> {
    let len = u32::from_le_bytes(header[4..8].try_into().ok()?) as usize;
    let quiet = header[..4].iter().chain(&header[9..]).all(|&b| b == 0);
    (quiet && header[8] == TILE_FLAG && (RESPONSE_HEAD..=RESPONSE_HEAD + MAX_TILE_BYTES).contains(&len)).then_some(len)
}

/// A response payload (after the header).
pub fn decode_response(mut payload: Vec<u8>) -> Option<(TileKey, Fetched)> {
    let head: [u8; RESPONSE_HEAD] = payload.get(..RESPONSE_HEAD)?.try_into().ok()?;
    let key = key(head[0], head[1], &head[4..8], &head[8..12])?;
    let body = payload.len() - RESPONSE_HEAD;
    let fetched = match (head[2], head[3], body) {
        (0, 0, 1..=MAX_TILE_BYTES) => {
            payload.drain(..RESPONSE_HEAD);
            Fetched::Ok(payload)
        }
        (1, 0, 0) => Fetched::Missing,
        (2, 0, 0) => Fetched::Failed,
        (3, 0, 0) if key.source == Source::Google => Fetched::Refused,
        _ => return None,
    };
    Some((key, fetched))
}

/// Header and payload of a response (tests; the Go side writes these).
pub fn encode_response(key: TileKey, fetched: &Fetched) -> Vec<u8> {
    let (status, body): (u8, &[u8]) = match fetched {
        Fetched::Ok(b) => (0, b),
        Fetched::Missing => (1, &[]),
        Fetched::Failed => (2, &[]),
        Fetched::Refused => (3, &[]),
    };
    let mut out = vec![0; 15];
    out[4..8].copy_from_slice(&((RESPONSE_HEAD + body.len()) as u32).to_le_bytes());
    out[8] = TILE_FLAG;
    out.extend([key.source as u8, key.tile.z, status, 0]);
    out.extend(key.tile.x.to_le_bytes());
    out.extend(key.tile.y.to_le_bytes());
    out.extend_from_slice(body);
    out
}

/// Request bytes waiting for the renderer loop to write to stdout.
pub type Outbox = Rc<RefCell<Vec<u8>>>;

/// The native [`TileSource`]: requests queue in the outbox, responses
/// arrive from the stdin reader thread.
pub struct Pipe {
    rx: mpsc::Receiver<(TileKey, Fetched)>,
    out: Outbox,
    /// Google routing the controller enabled (it holds the key).
    google: Google,
    refused_at: Option<Instant>,
}

/// Answers the stdin thread keeps before dropping (the cache allows
/// `Limits::NATIVE.in_flight` = 4 outstanding requests; a dropped answer
/// times out and is asked again).
pub const ANSWERS: usize = 8;

impl Pipe {
    pub fn new(google: Google) -> (Pipe, mpsc::SyncSender<(TileKey, Fetched)>, Outbox) {
        let (tx, rx) = mpsc::sync_channel(ANSWERS);
        let out = Outbox::default();
        (Pipe { rx, out: out.clone(), google, refused_at: None }, tx, out)
    }
}

impl TileSource for Pipe {
    fn fetch(&mut self, key: TileKey) {
        self.out.borrow_mut().extend(encode_request(key));
    }
    fn poll(&mut self, done: &mut Vec<(TileKey, Fetched)>) {
        for (key, fetched) in self.rx.try_iter().take(ANSWERS) {
            if fetched == Fetched::Refused {
                self.refused_at = Some(Instant::now());
            }
            done.push((key, fetched));
        }
    }
    fn google(&self) -> Google {
        match self.refused_at {
            Some(at) if at.elapsed() < REFUSED => Google::Off,
            _ => self.google,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn k() -> TileKey {
        TileKey { source: Source::SwissImage, tile: TileId { z: 17, x: 68404, y: 45898 } }
    }

    fn split(record: &[u8]) -> ([u8; 15], Vec<u8>) {
        (record[..15].try_into().unwrap(), record[15..].to_vec())
    }

    #[test]
    fn requests_round_trip_and_reject_bad_keys() {
        let r = encode_request(k());
        assert_eq!(r, [1, 1, 17, 0x34, 0x0b, 0x01, 0x00, 0x4a, 0xb3, 0x00, 0x00]);
        assert_eq!(decode_request(&r), Some(k()));
        let mut bad = r;
        bad[1] = 4;
        assert_eq!(decode_request(&bad), None);
        bad = encode_request(TileKey { source: Source::Google, tile: TileId { z: 21, x: 0, y: 0 } });
        assert_eq!(decode_request(&bad), None, "Google stops at z20");
        bad = r;
        bad[2] = 15; // x out of range at z15
        assert_eq!(decode_request(&bad), None);
        bad = encode_request(TileKey { source: Source::OpenFreeMap, tile: TileId { z: 15, x: 0, y: 0 } });
        assert_eq!(decode_request(&bad), None, "OpenFreeMap stops at z14");
        let terrain = TileKey { source: Source::Mapterhorn, tile: TileId { z: 15, x: 17161, y: 11476 } };
        assert_eq!((encode_request(terrain)[1], decode_request(&encode_request(terrain))), (7, Some(terrain)));
    }

    #[test]
    fn responses_are_strictly_validated() {
        for fetched in [Fetched::Ok(vec![1, 2, 3]), Fetched::Missing, Fetched::Failed] {
            let (h, p) = split(&encode_response(k(), &fetched));
            assert_eq!(response_len(&h), Some(p.len()));
            assert_eq!(decode_response(p), Some((k(), fetched)));
        }
        // Refusals are Google's only.
        let g = TileKey { source: Source::Google, tile: k().tile };
        assert_eq!(decode_response(split(&encode_response(g, &Fetched::Refused)).1), Some((g, Fetched::Refused)));
        assert_eq!(decode_response(split(&encode_response(k(), &Fetched::Refused)).1), None);
        let (h, p) = split(&encode_response(k(), &Fetched::Ok(vec![7])));
        for i in (0..4).chain(9..15) {
            let mut bad = h;
            bad[i] = 1;
            assert_eq!(response_len(&bad), None, "header byte {i}");
        }
        let mut bad = h;
        bad[8] = TILE_FLAG | 1;
        assert_eq!(response_len(&bad), None);
        bad = h;
        bad[4..8].copy_from_slice(&((RESPONSE_HEAD + MAX_TILE_BYTES + 1) as u32).to_le_bytes());
        assert_eq!(response_len(&bad), None);
        bad[4..8].copy_from_slice(&11u32.to_le_bytes());
        assert_eq!(response_len(&bad), None);
        for (i, v) in [(0, 9), (1, 21), (2, 4), (3, 1)] {
            let mut q = p.clone();
            q[i] = v;
            assert_eq!(decode_response(q), None, "payload byte {i}");
        }
        // Ok needs a body; missing and failed must not carry one.
        assert_eq!(decode_response(split(&encode_response(k(), &Fetched::Ok(vec![]))).1), None);
        let mut q = split(&encode_response(k(), &Fetched::Missing)).1;
        q.push(0);
        assert_eq!(decode_response(q), None);
        assert_eq!(decode_response(vec![0; 5]), None);
    }

    #[test]
    fn the_pipe_queues_requests_and_drains_answers() {
        let (mut pipe, tx, out) = Pipe::new(Google::On);
        pipe.fetch(k());
        pipe.fetch(k());
        assert_eq!(out.borrow().len(), 2 * REQUEST_LEN);
        for _ in 0..ANSWERS {
            tx.try_send((k(), Fetched::Missing)).unwrap();
        }
        assert!(tx.try_send((k(), Fetched::Missing)).is_err(), "bounded");
        let mut done = vec![];
        pipe.poll(&mut done);
        assert_eq!(done.len(), ANSWERS);
        // A refusal switches Google off for a while.
        assert_eq!(pipe.google(), Google::On);
        tx.try_send((TileKey { source: Source::Google, tile: k().tile }, Fetched::Refused)).unwrap();
        pipe.poll(&mut done);
        assert_eq!(pipe.google(), Google::Off);
    }
}
