//! Decodes and plans tiles off the frame where the platform allows.
use crate::render::layers::buildings_mesh::Plan;
use crate::scenery::TileId;

type Output = (TileId, Option<Plan>);

#[cfg(feature = "native")]
mod native {
    use super::{Output, Plan, TileId};
    use super::super::tile::{Data, Tile};
    use crate::scenery::{details::Details, mvt::ground::{Areas, TrackBed}, region::Region};
    use std::collections::VecDeque;
    use std::sync::{mpsc, Arc};

    enum Work {
        Base(Vec<u8>),
        Survey(Option<Arc<Plan>>, Box<Details>),
    }

    impl Work {
        fn run(self, id: TileId) -> (Output, bool) {
            match self {
                Self::Base(bytes) => ((id, Plan::decode(id, &bytes)), false),
                Self::Survey(base, details) => {
                    let plan = Plan::regional(id, base.map(Arc::unwrap_or_clone), &details);
                    ((id, plan), true)
                }
            }
        }
    }

    /// At most two jobs in flight. A survey can arrive while both are
    /// busy. Keep that work only as long as its tile is still wanted.
    pub struct Decoder {
        jobs: Option<mpsc::SyncSender<(TileId, Work)>>,
        done: Option<mpsc::Receiver<(Output, bool)>>,
        queued: VecDeque<(TileId, Work)>,
        active: Vec<TileId>,
    }

    impl Default for Decoder {
        fn default() -> Self {
            let (jobs, rx) = mpsc::sync_channel::<(TileId, Work)>(2);
            let (tx, done) = mpsc::sync_channel(2);
            let spawned = std::thread::Builder::new().name("buildings".into()).spawn(move || {
                while let Ok((id, work)) = rx.recv() {
                    if tx.send(work.run(id)).is_err() { break; }
                }
            }).is_ok();
            Self { jobs: spawned.then_some(jobs), done: spawned.then_some(done), queued: VecDeque::new(), active: vec![] }
        }
    }

    impl Decoder {
        pub fn idle(&self) -> bool {
            self.active.len() < 2
        }

        pub fn pending(&self, id: TileId) -> bool {
            self.active.contains(&id) || self.queued.iter().any(|w| w.0 == id)
        }

        fn send(&mut self, id: TileId, work: Work, out: &mut Vec<Output>) -> bool {
            let work = if let Some(jobs) = &self.jobs {
                match jobs.try_send((id, work)) {
                    Ok(()) => { self.active.push(id); return true; }
                    Err(mpsc::TrySendError::Full(job)) => { self.queued.push_front(job); return false; }
                    Err(mpsc::TrySendError::Disconnected((_, work))) => work,
                }
            } else { work };
            // Thread creation failed. Use the same calculation here.
            out.push(work.run(id).0);
            true
        }

        pub fn submit(&mut self, id: TileId, bytes: &[u8], out: &mut Vec<Output>) {
            self.send(id, Work::Base(bytes.to_vec()), out);
        }

        pub fn finish(&mut self, t: &Tile, raw: Option<Plan>, out: &mut Vec<Output>) {
            let Some(d) = &t.regional else { out.push((t.id, raw)); return };
            let previous = raw.map(Arc::new).or_else(|| match &t.data {
                Data::Planned(plan) => Some(plan.clone()),
                _ => None,
            });
            // Only retain the layers the planner uses. In particular,
            // never clone all paint polygons on the drawing thread.
            let details = Details {
                regional: d.regional.as_ref().map(|r| Region {
                    bounds: r.bounds, buildings: r.buildings.clone(), ..Default::default()
                }),
                roads: if previous.as_ref().is_none_or(|p| p.roads.is_empty()) { d.roads.clone() } else { vec![] },
                land: match previous.as_ref() {
                    None => d.land.clone(),
                    Some(p) if p.land.tracks.is_empty() && p.land.patches.is_empty() => d.land.clone(),
                    Some(p) => {
                        // Do not clone a city's parcel polygons to supply
                        // a handful of trams on top of an existing map.
                        let mut land = Areas::default();
                        for t in &d.land.tracks {
                            if p.land.tracks.is_empty() || t.bed == TrackBed::Bridge {
                                land.track(d.land.points[t.line.clone()].to_vec(), t.gauge, t.bed, 1.);
                            }
                        }
                        land
                    }
                },
                ..Default::default()
            };
            let work = Work::Survey(previous, Box::new(details));
            if self.idle() { self.send(t.id, work, out); }
            else { self.queued.push_back((t.id, work)); }
        }

        pub fn poll(&mut self, keep: &[TileId], raw: &mut Vec<Output>, ready: &mut Vec<Output>) {
            if let Some(done) = &self.done {
                while let Ok((result, surveyed)) = done.try_recv() {
                    self.active.retain(|&id| id != result.0);
                    if !keep.contains(&result.0) { continue; }
                    if surveyed { ready.push(result); } else { raw.push(result); }
                }
            }
            self.queued.retain(|(id, _)| keep.contains(id));
            while self.idle() {
                let Some((id, work)) = self.queued.pop_front() else { break };
                if !self.send(id, work, ready) { break; }
            }
        }
    }
}

#[cfg(feature = "native")]
pub use native::Decoder;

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

    pub fn submit(&mut self, id: TileId, bytes: &[u8], out: &mut Vec<Output>) {
        self.decoded = true;
        out.push((id, Plan::decode(id, bytes)));
    }

    #[cfg(target_arch = "wasm32")]
    pub fn upgrade(&mut self, tile: &mut super::tile::Tile, bytes: &[u8], out: &mut Vec<Output>) {
        self.decoded = true;
        if let Some(plan) = tile.upgrade(bytes) {
            out.push((tile.id, Some(plan)));
        }
    }

    pub fn finish(&mut self, t: &mut super::tile::Tile, plan: Option<Plan>, ready: &mut Vec<Output>) {
        let base = plan.or_else(|| t.take_plan());
        ready.push((t.id, t.combine(base)));
    }

    pub fn poll(&mut self, _keep: &[TileId], _raw: &mut Vec<Output>, _ready: &mut Vec<Output>) {
        self.decoded = false;
    }
}
