//! The car decodes the same z14 vectors as the website. The index is local
//! in both builds, so there is no request when outside published coverage.
use super::{Scenery, TileId, TileState};
use std::io::Read;

pub(super) const MAX_DECOMPRESSED: usize = 8 << 20;

type Entry = ((u32, u32), &'static str, &'static [u8]);
static TILES: &[Entry] = include!(concat!(env!("OUT_DIR"), "/regional.rs"));

fn entry(id: TileId) -> Option<&'static Entry> {
    if id.z != 14 {
        return None;
    }
    TILES.binary_search_by_key(&(id.x, id.y), |t| t.0).ok().map(|i| &TILES[i])
}

pub fn path(id: TileId) -> Option<&'static str> {
    entry(id).map(|t| t.1)
}

#[cfg(feature = "native")]
mod folder;
#[cfg(any(feature = "native", target_arch = "wasm32", test))]
pub mod maps;
#[cfg(feature = "native")]
mod mirror;

/// Where the map's store is, if there may be one.
#[cfg(feature = "native")]
pub fn maps_folder() -> Option<&'static std::path::Path> {
    maps::folder::directory()
}

#[cfg(target_arch = "wasm32")]
pub fn maps_address() -> Option<std::rc::Rc<str>> {
    maps::web::base()
}

#[cfg(target_arch = "wasm32")]
pub use maps::web::covered as maps_covered;

pub(super) fn known(id: TileId) -> bool {
    #[cfg(feature = "native")]
    if maps::folder::known(id) || mirror::known(id) {
        return true;
    }
    #[cfg(target_arch = "wasm32")]
    if maps::web::configured() {
        return true;
    }
    path(id).is_some()
}

pub fn tile(scenery: &mut Scenery, id: TileId) -> TileState {
    let Some(record) = entry(id) else { return TileState::Missing };
    if !record.2.is_empty() {
        return TileState::Ready(record.2.into());
    }
    #[cfg(all(target_arch = "wasm32", any(feature = "dashboard", feature = "capture")))]
    {
        use js_sys::{WebAssembly::Module, Uint8Array};
        use wasm_bindgen::JsCast;

        // Each compressed tile is its own section. Only a nearby tile
        // enters this instance's memory, once, when its loader needs it.
        let sections = Module::custom_sections(wasm_bindgen::module().unchecked_ref(), record.1);
        if sections.length() == 1 {
            let bytes = Uint8Array::new(&sections.get(0));
            if bytes.length() <= 4 << 20 {
                return TileState::Ready(bytes.to_vec().into());
            }
        }
    }
    #[cfg(all(target_arch = "wasm32", not(any(feature = "dashboard", feature = "capture"))))]
    if scenery.online() {
        return scenery.optional(super::Source::Regional, id);
    }
    #[cfg(any(not(target_arch = "wasm32"), feature = "dashboard", feature = "capture"))]
    let _ = scenery;
    TileState::Missing
}

/// Only the compiler's single-segment frames with a known, bounded output
/// size and checksum. Check the header before allocating a decoder window.
pub fn inflate(bytes: &[u8]) -> Option<Vec<u8>> {
    if bytes.len() < 9 || bytes[..4] != [0x28, 0xb5, 0x2f, 0xfd] {
        return None;
    }
    let length = match bytes[4] {
        0x24 => bytes[5] as usize,
        0x64 => 256 + u16::from_le_bytes(bytes[5..7].try_into().ok()?) as usize,
        0xa4 => u32::from_le_bytes(bytes[5..9].try_into().ok()?) as usize,
        _ => return None,
    };
    if length == 0 || length > MAX_DECOMPRESSED {
        return None;
    }
    let mut out = Vec::with_capacity(length + 1);
    let decoder = ruzstd::decoding::StreamingDecoder::new(bytes).ok()?;
    decoder.take(length as u64 + 1).read_to_end(&mut out).ok()?;
    let expected = u32::from_le_bytes(bytes[bytes.len() - 4..].try_into().ok()?);
    (out.len() == length && xxhash_rust::xxh64::xxh64(&out, 0) as u32 == expected).then_some(out)
}

/// A map tile can describe thousands of buildings and markings. Keep
/// decompression and protobuf parsing off the AP drawing thread. Only one
/// job is in flight, so a GPS jump never leaves a backlog of old requests.
#[cfg(feature = "native")]
pub(super) mod worker {
    use super::{entry, inflate, maps::folder::{self, Maps}, mirror, TileId};
    use crate::scenery::details::Details;
    use std::{sync::mpsc, task::Poll};

    fn decode(bytes: &[u8]) -> Option<Details> {
        let data = inflate(bytes)?;
        let mut d = Details::default();
        crate::scenery::region::decode(&data, &mut d);
        d.regional.as_ref()?;
        Some(d)
    }

    pub(super) fn read(id: TileId, maps: Option<&Maps>, installed: Option<&mirror::Mirror>) -> Option<Details> {
        maps.and_then(|m| m.read(id)).or_else(|| installed.and_then(|m| m.read(id)).and_then(|bytes| decode(&bytes))).or_else(|| decode(entry(id)?.2))
    }

    pub struct Thread {
        send: mpsc::SyncSender<TileId>,
        done: mpsc::Receiver<(TileId, Option<Details>)>,
        running: bool,
    }

    impl Thread {
        fn start() -> Option<Self> {
            let (send, jobs) = mpsc::sync_channel(1);
            let (finished, done) = mpsc::sync_channel(1);
            std::thread::Builder::new()
                .name("regional".into())
                .spawn(move || {
                    let maps = folder::installed();
                    let installed = mirror::installed();
                    while let Ok(id) = jobs.recv() {
                        if finished.send((id, read(id, maps.as_ref(), installed))).is_err() {
                            break;
                        }
                    }
                })
                .ok()?;
            Some(Self { send, done, running: false })
        }

        fn poll(&mut self, id: TileId) -> Option<Poll<Option<Details>>> {
            if self.running {
                match self.done.try_recv() {
                    Ok((key, details)) => {
                        self.running = false;
                        if id == key {
                            return Some(Poll::Ready(details));
                        }
                    }
                    Err(mpsc::TryRecvError::Empty) => return Some(Poll::Pending),
                    Err(mpsc::TryRecvError::Disconnected) => return None,
                }
            }
            self.send.try_send(id).ok()?;
            self.running = true;
            Some(Poll::Pending)
        }
    }

    #[derive(Default)]
    pub struct Worker(std::cell::OnceCell<Option<Thread>>);

    impl Worker {
        pub fn poll(&mut self, id: TileId) -> Poll<Option<Details>> {
            self.0.get_or_init(Thread::start);
            // If the worker couldn't start, only the embedded data is safe to use here.
            self.0.get_mut().and_then(Option::as_mut).and_then(|t| t.poll(id)).unwrap_or_else(|| Poll::Ready(read(id, None, None)))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_bad_and_oversized_frames() {
        for bytes in [&[][..], &[0; 128], &[0x28, 0xb5, 0x2f, 0xfd, 0xa4, 1, 0, 128, 0]] {
            assert!(inflate(bytes).is_none());
        }
    }

    #[test]
    #[cfg(feature = "native")]
    fn car_can_read_every_published_vector_tile_without_a_network() {
        let mut scenery = Scenery::offline();
        let mut marks = 0;
        for &((x, y), url, data) in TILES {
            let id = TileId { z: 14, x, y };
            assert_eq!(path(id), Some(url));
            let TileState::Ready(compressed) = tile(&mut scenery, id) else { panic!("{url} unavailable") };
            let raw = inflate(&compressed).unwrap_or_else(|| panic!("Invalid frame {url}"));
            let mut details = crate::scenery::details::Details::default();
            crate::scenery::region::decode(&raw, &mut details);
            let region = details.regional.unwrap_or_else(|| panic!("Could not decode {url}"));
            assert!(region.buildings.is_some(), "Invalid buildings {url}");
            marks += region.paint.len();
            let mut corrupt = data.to_vec();
            *corrupt.last_mut().unwrap() ^= 1;
            assert!(inflate(&corrupt).is_none());
        }
        assert!(marks > 0);
        assert!(!scenery.pump(0.));
    }
}
