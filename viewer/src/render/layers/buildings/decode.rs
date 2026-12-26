//! Decodes and plans tiles off the frame where the platform allows.
use crate::render::layers::buildings_mesh::Plan;
use crate::scenery::TileId;

/// A worker thread with at most two tiles in flight.
#[cfg(feature = "native")]
pub struct Decoder {
    jobs: Option<std::sync::mpsc::SyncSender<(TileId, Vec<u8>)>>,
    done: Option<std::sync::mpsc::Receiver<(TileId, Option<Plan>)>>,
    busy: usize,
}

#[cfg(feature = "native")]
impl Default for Decoder {
    fn default() -> Self {
        let (jobs, rx) = std::sync::mpsc::sync_channel::<(TileId, Vec<u8>)>(2);
        let (tx, done) = std::sync::mpsc::sync_channel(4);
        let spawned = std::thread::Builder::new().name("buildings".into()).spawn(move || {
            while let Ok((id, bytes)) = rx.recv() {
                if tx.send((id, Plan::decode(id, &bytes))).is_err() {
                    break;
                }
            }
        });
        match spawned {
            Ok(_) => Decoder { jobs: Some(jobs), done: Some(done), busy: 0 },
            Err(_) => Decoder { jobs: None, done: None, busy: 0 },
        }
    }
}

#[cfg(feature = "native")]
impl Decoder {
    pub fn idle(&self) -> bool {
        self.busy < 2
    }

    pub fn submit(&mut self, id: TileId, bytes: &[u8], out: &mut Vec<(TileId, Option<Plan>)>) {
        match &self.jobs {
            Some(jobs) if jobs.try_send((id, bytes.to_vec())).is_ok() => self.busy += 1,
            // No thread: decode here.
            _ => out.push((id, Plan::decode(id, bytes))),
        }
    }

    pub fn poll(&mut self, out: &mut Vec<(TileId, Option<Plan>)>) {
        if let Some(done) = &self.done {
            while let Ok(r) = done.try_recv() {
                self.busy = self.busy.saturating_sub(1);
                out.push(r);
            }
        }
    }
}

/// The browser has one thread: one tile per frame.
#[cfg(not(feature = "native"))]
#[derive(Default)]
pub struct Decoder {
    decoded: bool,
}

#[cfg(not(feature = "native"))]
impl Decoder {
    pub fn idle(&self) -> bool {
        !self.decoded
    }

    pub fn submit(&mut self, id: TileId, bytes: &[u8], out: &mut Vec<(TileId, Option<Plan>)>) {
        self.decoded = true;
        out.push((id, Plan::decode(id, bytes)));
    }

    #[cfg(target_arch = "wasm32")]
    pub fn upgrade(&mut self, tile: &mut super::tile::Tile, bytes: &[u8], out: &mut Vec<(TileId, Option<Plan>)>) {
        self.decoded = true;
        if let Some(plan) = tile.upgrade(bytes) {
            out.push((tile.id, Some(plan)));
        }
    }

    pub fn poll(&mut self, _out: &mut Vec<(TileId, Option<Plan>)>) {
        self.decoded = false;
    }
}
