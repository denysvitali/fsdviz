//! Fills [`Nearby`]: asks for the tiles around the car and along its road,
//! decodes them one step per frame and hands renderers only what is near.
use super::details::{Details, Nearby, Road};
use super::mvt::{base, ground, surfaces, segments::{self, Borders}};
use super::tile::{around, TileId};
use super::{Bytes, TileState};
use crate::analysis::route::local_position;
use std::rc::Rc;

/// Detail is complete this far from the car, metres.
const REACH: f64 = 400.;
/// The car may drive this far before the cut is renewed.
const DRIFT: f64 = 100.;
/// It looks around again after this far, metres.
const STEP: f64 = 2.;
/// Tiles are dropped this far beyond their use.
const KEEP: f64 = 150.;
/// Leaves fetch slots for streets and imagery.
const PENDING: usize = 2;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Theme {
    Roads,
    Base,
    Surfaces,
    Region,
}

impl Theme {
    fn zoom(self) -> u8 {
        match self {
            Theme::Roads | Theme::Surfaces | Theme::Region => 14,
            Theme::Base => 13,
        }
    }

    /// Its tiles are loaded this far to either side of the road ahead: what
    /// people on foot use there, and the land beside it (street_map/town.rs).
    pub const fn beside(self) -> f64 {
        match self {
            Theme::Roads => 300.,
            Theme::Base | Theme::Surfaces | Theme::Region => 65.,
        }
    }
}

/// One tile, decoded a layer at a time.
struct Decoder {
    bytes: Bytes,
    step: usize,
    /// Every road is read, roundabouts are next.
    last: bool,
    roads: Vec<Road>,
    out: Details,
}

impl Decoder {
    fn new(bytes: Bytes) -> Self {
        Self { bytes, step: 0, last: false, roads: vec![], out: Details::default() }
    }

    /// True once finished.
    fn step(&mut self, theme: Theme, id: TileId, borders: &mut Borders) -> bool {
        let step = self.step;
        self.step += 1;
        match theme {
            Theme::Region => {
                if step == 0 {
                    let Some(raw) = super::regional::inflate(&self.bytes) else { return true };
                    self.bytes = raw.into();
                } else {
                    super::region::decode(&self.bytes, &mut self.out);
                    return true;
                }
            }
            Theme::Roads if self.last => {
                segments::finish(std::mem::take(&mut self.roads), id.width_m() as f32, &mut self.out);
                return true;
            }
            Theme::Roads => self.last = !segments::decode(&self.bytes, id, step, borders, &mut self.roads),
            Theme::Surfaces => {
                surfaces::decode(&self.bytes, &mut self.out);
                return true;
            }
            Theme::Base => {
                base::decode(&self.bytes, base::LAYERS[step], id, &mut self.out);
                return self.step == base::LAYERS.len();
            }
        }
        false
    }
}

enum Data {
    Waiting,
    Decoding(Box<Decoder>),
    /// The whole tile in tile units, and the part near the anchor in metres.
    Ready(Rc<Details>, Option<Rc<Details>>),
    Empty,
}

struct Slot {
    theme: Theme,
    id: TileId,
    data: Data,
}

#[derive(Default)]
pub struct Loader {
    scope: Scope,
    #[cfg(feature = "native")]
    worker: super::regional::worker::Worker,
    #[cfg(target_arch = "wasm32")]
    maps: super::regional::maps::web::Maps,
    slots: Vec<Slot>,
    anchor: Option<(f64, f64)>,
    /// Kept for the drive: a few dozen roads per tile.
    borders: Borders,
    /// Those of which something is near.
    shown: Vec<Rc<Details>>,
    /// A tile read again, now that its neighbours are known.
    again: Option<(TileId, Box<Decoder>)>,
    /// The car and then its road when everything around them had been read.
    /// Empty while something is missing.
    settled: Vec<(f64, f64)>,
}

#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum Scope {
    #[default]
    General,
    WithRegions,
    RegionsOnly,
}

/// Nearest first, then along the `road`.
fn wanted((lat, lon): (f64, f64), road: &[(f64, f64)], more: f64, scope: Scope) -> Vec<(Theme, TileId)> {
    // Its radius bounds their number: tiles are smaller to the far north.
    let near = |(lat, lon), radius, t: Theme| around(lat, lon, radius, t.zoom(), 16).into_iter().enumerate().map(move |(i, id)| (i, t, id));
    let themes: &[Theme] = match scope {
        Scope::General => &[Theme::Roads, Theme::Base],
        Scope::WithRegions => &[Theme::Region, Theme::Roads, Theme::Base],
        Scope::RegionsOnly => &[Theme::Region],
    };
    let known = |(_, t, id): &(usize, Theme, TileId)| *t != Theme::Region || super::regional::known(*id);
    let mut all: Vec<_> = themes.iter().flat_map(|&t| near((lat, lon), REACH + DRIFT + more, t)).filter(known).collect();
    // Only used for ground cover around the car. No need to prefetch
    // along the future route or query the server for missing regions.
    if scope != Scope::RegionsOnly {
        all.extend(near((lat, lon), REACH + DRIFT + more, Theme::Surfaces).filter(|(_, _, id)| surfaces::pack(*id).is_some()));
    }
    all.sort_by_key(|t| t.0);
    for &at in road {
        for (i, t, id) in themes.iter().flat_map(|&t| near(at, t.beside() + more, t)).filter(known) {
            if !all.iter().any(|a| (a.1, a.2) == (t, id)) { all.push((i, t, id)); }
        }
    }
    all.into_iter().map(|(_, theme, id)| (theme, id)).collect()
}

impl Loader {
    /// A car and an offline capture need no supplementary web requests.
    pub fn regions(&mut self, local_only: bool) {
        let scope = if local_only { Scope::RegionsOnly } else { Scope::WithRegions };
        if self.scope != scope {
            self.scope = scope;
            self.settled.clear();
        }
    }

    /// A map store is still answering.
    #[cfg(target_arch = "wasm32")]
    pub fn loading(&self) -> bool {
        self.maps.loading()
    }

    /// One frame's work around (lat, lon) and the places the `road` goes
    /// through. True while more is waiting.
    pub fn update(&mut self, (lat, lon): (f64, f64), road: &[(f64, f64)], out: &mut Nearby, mut ask: impl FnMut(Theme, TileId) -> TileState) -> bool {
        // Until the car has moved on, the same tiles are wanted.
        let here = |at: (f64, f64)| { let (e, n) = local_position(at, (lat, lon)); e.hypot(n) < STEP };
        if (!out.tiles.is_empty() || self.slots.is_empty()) && self.settled.split_first().is_some_and(|(at, along)| along == road && here(*at)) { return false; }
        let want = wanted((lat, lon), road, 0., self.scope);
        let keep = wanted((lat, lon), road, KEEP, self.scope);
        let mut changed = false;
        self.slots.retain(|s| {
            let kept = keep.contains(&(s.theme, s.id));
            changed |= !kept && matches!(s.data, Data::Ready(..) | Data::Empty);
            kept
        });
        for &(theme, id) in &want {
            if !self.slots.iter().any(|s| (s.theme, s.id) == (theme, id)) {
                self.slots.push(Slot { theme, id, data: Data::Waiting });
            }
        }
        let order = |s: &Slot| want.iter().position(|w| *w == (s.theme, s.id)).unwrap_or(usize::MAX);
        self.slots.sort_by_key(order);

        let (mut pending, mut busy) = (0, false);
        for s in self.slots.iter_mut().take(want.len()) {
            if pending >= PENDING { break; }
            if !matches!(s.data, Data::Waiting) { continue; }
            #[cfg(feature = "native")]
            if s.theme == Theme::Region {
                if !busy {
                    busy = true;
                    if let std::task::Poll::Ready(tile) = self.worker.poll(s.id) {
                        s.data = tile.map_or(Data::Empty, |d| Data::Ready(Rc::new(d), None));
                        changed = true;
                    }
                }
                continue;
            }
            #[cfg(target_arch = "wasm32")]
            if s.theme == Theme::Region {
                match self.maps.poll(s.id) {
                    std::task::Poll::Ready(None) => {}
                    std::task::Poll::Ready(Some(tile)) => {
                        (s.data, changed) = (Data::Ready(Rc::new(tile), None), true);
                        continue;
                    }
                    std::task::Poll::Pending => continue,
                }
            }
            match ask(s.theme, s.id) {
                TileState::Ready(bytes) => {
                    s.data = Data::Decoding(Box::new(Decoder::new(bytes)));
                }
                TileState::Missing => (s.data, changed) = (Data::Empty, true),
                TileState::Pending => pending += 1,
                TileState::Failed if matches!(s.theme, Theme::Surfaces | Theme::Region) => (s.data, changed) = (Data::Empty, true),
                TileState::Failed => {}
            }
        }
        if let Some(s) = self.slots.iter_mut().find(|s| matches!(s.data, Data::Decoding(_))) {
            busy = true;
            if let Data::Decoding(d) = &mut s.data {
                if d.step(s.theme, s.id, &mut self.borders) { s.data = Data::Ready(Rc::new(std::mem::take(&mut d.out)), None); }
            }
        }

        if !busy && pending == 0 { busy = self.reread(&mut ask); }

        let moved = self.anchor.is_none_or(|a| {
            let (east, north) = local_position(a, (lat, lon));
            east.hypot(north) > DRIFT
        });
        if moved { self.anchor = Some((lat, lon)); }
        let coverage: Vec<_> = self.slots.iter().filter_map(|s| match &s.data {
            Data::Ready(all, _) => Some((s.id, all.regional.as_ref()?.bounds)),
            _ => None,
        }).collect();
        let coverage_changed = coverage.iter().copied().ne(out.whole.iter().filter_map(|(_, id, d)| Some((*id, d.as_ref()?.regional.as_ref()?.bounds))));
        for s in &mut self.slots {
            if let Data::Ready(all, near) = &mut s.data {
                if moved || near.is_none() || (coverage_changed && s.theme == Theme::Base) {
                    let mut local = cut(all, s.id, (lat, lon));
                    if s.theme == Theme::Base && !coverage.is_empty() {
                        // The z13 point layer and surveyed z14 tiles often
                        // describe the same tree or lamppost.
                        let outside = |p: [f32; 2]| {
                            let (lat, lon) = crate::analysis::route::geographic(s.id.center(), p[0].into(), p[1].into());
                            let (x, y) = super::tile::mercator(lat, lon, 14);
                            !coverage.iter().any(|(id, [lo, hi])| {
                                let (u, v) = ((x - f64::from(id.x)) as f32, (y - f64::from(id.y)) as f32);
                                (lo[0]..=hi[0]).contains(&u) && (lo[1]..=hi[1]).contains(&v)
                            })
                        };
                        local.trees.retain(|t| outside(t.at));
                        local.lamps.retain(|&p| outside(p));
                        local.crossings.retain(|c| outside(c.at));
                    }
                    *near = Some(Rc::new(local));
                    changed = true;
                }
            }
        }
        out.pending = self.slots.iter().any(|s| {
            matches!(s.data, Data::Waiting | Data::Decoding(_)) && s.id == TileId::containing(lat, lon, s.theme.zoom())
        });
        if changed || out.tiles.is_empty() { self.publish(out); }
        let read = !busy && want.iter().all(|w| self.slots.iter().any(|s| (s.theme, s.id) == *w && matches!(s.data, Data::Ready(..) | Data::Empty)));
        self.settled.clear();
        if read { self.settled.extend(std::iter::once(&(lat, lon)).chain(road)); }
        busy
    }

    /// A step of reading an outdated tile again. True while more is waiting.
    fn reread(&mut self, mut ask: impl FnMut(Theme, TileId) -> TileState) -> bool {
        let ready = |s: &&mut Slot, id: TileId| s.theme == Theme::Roads && s.id == id && matches!(s.data, Data::Ready(..));
        if let Some((id, decoder)) = &mut self.again {
            if !decoder.step(Theme::Roads, *id, &mut self.borders) { return true; }
            let (id, decoder) = self.again.take().unwrap();
            if let Some(s) = self.slots.iter_mut().find(|s| ready(s, id)) {
                let same = matches!(&s.data, Data::Ready(old, _) if old.roads == decoder.out.roads);
                if !same { s.data = Data::Ready(Rc::new(decoder.out), None); }
            }
        } else if let Some(id) = self.borders.outdated.pop() {
            self.borders.outdated.retain(|t| *t != id);
            if self.slots.iter_mut().any(|s| ready(&s, id)) {
                match ask(Theme::Roads, id) {
                    TileState::Ready(bytes) => self.again = Some((id, Box::new(Decoder::new(bytes)))),
                    TileState::Pending => self.borders.outdated.push(id),
                    TileState::Missing | TileState::Failed => {}
                }
            }
        }
        self.again.is_some() || !self.borders.outdated.is_empty()
    }

    fn publish(&mut self, out: &mut Nearby) {
        let whole: Vec<_> = self.slots.iter().filter_map(|s| match &s.data {
            Data::Ready(all, _) => Some((s.theme, s.id, Some(all.clone()))),
            Data::Empty => Some((s.theme, s.id, None)),
            _ => None,
        }).collect();
        let of = |(theme, id, all): &(Theme, TileId, Option<Rc<Details>>)| (*theme, *id, all.as_ref().map(Rc::as_ptr));
        out.loaded += u64::from(!whole.iter().map(of).eq(out.whole.iter().map(of)));
        out.whole = whole;
        let old = (std::mem::take(&mut self.shown), std::mem::take(&mut out.tiles));
        // Far along the road nothing of a tile is near.
        for s in &self.slots {
            if let Data::Ready(all, Some(near)) = &s.data {
                if near.is_empty() { continue; }
                self.shown.push(all.clone());
                out.tiles.push((s.id, near.clone()));
            }
        }
        out.content += u64::from(!same(old.0.iter(), self.shown.iter()));
        out.revision += u64::from(!same(old.1.iter().map(|t| &t.1), out.tiles.iter().map(|t| &t.1)));
    }
}

/// Whether both hold the same tiles. Their order changes on the way.
fn same<'a>(a: impl ExactSizeIterator<Item = &'a Rc<Details>>, b: impl ExactSizeIterator<Item = &'a Rc<Details>> + Clone) -> bool {
    a.len() == b.len() && a.into_iter().all(|a| b.clone().any(|b| Rc::ptr_eq(a, b)))
}

/// The square around the car, in tile units.
struct Window {
    lo: [f32; 2],
    hi: [f32; 2],
}

impl Window {
    fn new(id: TileId, (lat, lon): (f64, f64)) -> Self {
        let (x, y) = super::tile::mercator(lat, lon, id.z);
        let (u, v) = (x - f64::from(id.x), y - f64::from(id.y));
        let r = (REACH + DRIFT) / id.width_m();
        Window { lo: [(u - r) as f32, (v - r) as f32], hi: [(u + r) as f32, (v + r) as f32] }
    }

    fn holds(&self, p: [f32; 2]) -> bool {
        (0..2).all(|i| (self.lo[i]..=self.hi[i]).contains(&p[i]))
    }

    /// Whether the points' bounding box reaches the window.
    fn touches(&self, points: &[[f32; 2]]) -> bool {
        (0..2).all(|i| points.iter().any(|p| p[i] <= self.hi[i]) && points.iter().any(|p| p[i] >= self.lo[i]))
    }

    /// The runs of a line that reach the window, whole segments only.
    fn runs<'a>(&'a self, line: &'a [[f32; 2]]) -> impl Iterator<Item = &'a [[f32; 2]]> + 'a {
        let mut start = 0;
        std::iter::from_fn(move || {
            while start + 1 < line.len() && !self.touches(&line[start..start + 2]) { start += 1; }
            if start + 1 >= line.len() { return None; }
            let first = start;
            while start + 1 < line.len() && self.touches(&line[start..start + 2]) { start += 1; }
            Some(&line[first..=start])
        })
    }
}

fn cut(all: &Details, id: TileId, car: (f64, f64)) -> Details {
    let w = Window::new(id, car);
    // The regional decoder bounds all coordinates to a single z14 tile.
    // Project thousands of paint vertices with a second-order expansion
    // of inverse Mercator at its centre (under 0.1 mm error).
    let width = id.width_m();
    let bend = std::f64::consts::PI * id.center().0.sin() / f64::from(1 << id.z);
    let place = |p: [f32; 2]| {
        if all.regional.is_some() {
            let (u, v) = (f64::from(p[0]) - 0.5, 0.5 - f64::from(p[1]));
            [(u * width) as f32, (v * width * (1. - v * bend)) as f32]
        } else {
            let (east, north) = id.local(f64::from(p[0]), f64::from(p[1]));
            [east as f32, north as f32]
        }
    };
    let line = |l: &[[f32; 2]]| l.iter().map(|&p| place(p)).collect::<Vec<_>>();
    let mut out = Details::default();
    if let Some(region) = all.regional.as_ref().filter(|r| w.touches(&r.bounds)) {
        let [a, b] = region.bounds.map(place);
        out.regional = Some(super::region::Region {
            bounds: [[a[0], b[1]], [b[0], a[1]]],
            paint: region.paint.iter().filter(|p| w.touches(&p.points)).map(|p| super::region::Paint {
                points: line(&p.points), colour: p.colour,
            }).collect(),
            furniture: region.furniture.iter().filter(|p| w.holds(p.at)).map(|p| super::region::Fixture {
                at: place(p.at), ..*p
            }).collect(),
            wires: region.wires.iter().filter(|p| w.touches(&p.ends)).filter_map(|wire| {
                let ends = wire.ends.map(place);
                let [a, b] = ends;
                let length = (a[0] - b[0]).hypot(a[1] - b[1]);
                // Height is surveyed at both endpoints. Do not draw a
                // corrupt span across half the city, or a vertical speck.
                (0.05..=91.).contains(&length).then_some(super::region::Wire { ends, ..*wire })
            }).collect(),
            // Buildings use the whole tile, never the moving cut.
            buildings: None,
        });
    }
    out.trees.extend(all.trees.iter().filter(|t| w.holds(t.at)).map(|t| super::details::Tree { at: place(t.at), ..*t }));
    out.lamps.extend(all.lamps.iter().filter(|p| w.holds(**p)).map(|&p| place(p)));
    out.crossings.extend(all.crossings.iter().filter(|c| w.holds(c.at)).map(|c| super::details::Crossing { at: place(c.at), ..*c }));
    for (fence, l) in &all.barriers {
        out.barriers.extend(w.runs(l).map(|l| (*fence, line(l))));
    }
    for road in &all.roads {
        // The frames of a gallery count from its end.
        if road.covered && w.touches(&road.line) {
            out.roads.push(Road { line: line(&road.line), ..*road });
            continue;
        }
        out.roads.extend(w.runs(&road.line).map(|l| Road { line: line(l), ..*road }));
    }
    for patch in &all.land.patches {
        let rings = &all.land.rings[patch.rings.clone()];
        if !rings.first().is_some_and(|r| w.touches(&all.land.points[r.clone()])) { continue; }
        let start = out.land.rings.len();
        for ring in rings {
            let first = out.land.points.len();
            out.land.points.extend(all.land.points[ring.clone()].iter().map(|&p| place(p)));
            out.land.rings.push(first..out.land.points.len());
        }
        out.land.patches.push(ground::Patch { rings: start..out.land.rings.len(), ..patch.clone() });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::super::{details::Class, mvt::tests::way};
    use super::*;

    /// Cut from Overture 2026-12-16.0 in Lucerne, provenance dropped.
    /// © OpenStreetMap contributors (ODbL).
    const BASE: &[u8] = include_bytes!("testdata/base-13-4285-2879.pbf");
    const ROADS: &[u8] = include_bytes!("testdata/transportation-14-8570-5759.pbf");

    fn at(lat: f64, lon: f64) -> (f64, f64) {
        (lat.to_radians(), lon.to_radians())
    }

    fn answer(theme: Theme, id: TileId) -> TileState {
        match (theme, id.x, id.y) {
            (Theme::Base, 4285, 2879) => TileState::Ready(BASE.into()),
            (Theme::Roads, 8570, 5759) => TileState::Ready(ROADS.into()),
            _ => TileState::Missing,
        }
    }

    #[test]
    fn real_tiles_fill_the_surroundings_a_step_per_frame() {
        let (mut loader, mut near) = (Loader::default(), Nearby::default());
        let car = at(47.0457, 8.309);
        let frames = (1..20).find(|_| !loader.update(car, &[], &mut near, answer)).unwrap();
        assert!((5..12).contains(&frames), "{frames}");
        assert_eq!(near.tiles.len(), 2);
        let sum = |f: fn(&Details) -> usize| near.tiles.iter().map(|(_, d)| f(d)).sum::<usize>();
        assert!(sum(|d| d.trees.len()) > 10 && sum(|d| d.lamps.len()) > 5);
        assert!(sum(|d| d.crossings.iter().filter(|c| c.zebra && c.yellow).count()) > 0);
        assert!(sum(|d| d.roads.iter().filter(|r| r.class == Class::Secondary && r.oneway).count()) > 0);
        assert!(sum(|d| d.roads.iter().filter(|r| r.roundabout).count()) > 0);
        assert!(sum(|d| d.land.patches.len()) > 0);
        // Everything lies where the car is, in metres from the tile's centre.
        for (id, d) in &near.tiles {
            let here = local_position(id.center(), car);
            for p in d.trees.iter().map(|t| t.at).chain(d.lamps.iter().copied()) {
                assert!((f64::from(p[0]) - here.0).hypot(f64::from(p[1]) - here.1) < 750.);
            }
        }
        let revision = near.revision;
        assert!(!loader.update(car, &[], &mut near, answer));
        assert_eq!(near.revision, revision, "a parked car changes nothing");
        // Far away both are dropped, and consumers hear of it.
        loader.update(at(46.0, 7.0), &[], &mut near, |_, _| TileState::Pending);
        assert!(near.tiles.is_empty() && near.revision != revision);
    }

    #[test]
    fn a_tile_far_along_the_road_counts_as_loaded() {
        let (mut loader, mut near) = (Loader::default(), Nearby::default());
        let (car, road) = (at(47.0457, 8.28), [at(47.0457, 8.309)]);
        assert!((0..20).any(|_| !loader.update(car, &road, &mut near, answer)));
        assert_eq!(near.whole.iter().filter(|w| w.2.is_some()).count(), 2);
        // Nothing of it is near.
        assert!(near.tiles.is_empty() && near.revision == 0 && near.loaded > 0);
        let loaded = near.loaded;
        assert!(!loader.update(car, &road, &mut near, answer));
        assert_eq!(near.loaded, loaded);
    }

    #[test]
    fn parts_of_a_road_lie_where_they_are_across_a_tile_border() {
        // 2096 units long, covered from 0.2 to 0.8 of that. Tiles show 80 more.
        let west = TileId { z: 14, x: 8570, y: 5759 };
        let flags = r#"[{"between":[0.2,0.8],"values":["is_covered"]}]"#;
        let tiles = [way(1 << 60, &[[3000, 2048], [4176, 2048]], flags), way(1 << 60, &[[-80, 2048], [1000, 2048]], flags)];
        let covered = |near: &Nearby| -> Vec<[f32; 2]> {
            let mut out: Vec<_> = near.tiles.iter().flat_map(|(id, d)| d.roads.iter().filter(|r| r.covered).map(|r| {
                [r.line[0], r.line[r.line.len() - 1]].map(|p| (p[0] / id.width_m() as f32 + 0.5 + (id.x - west.x) as f32) * 4096.)
            })).collect();
            out.sort_by(|a, b| a[0].total_cmp(&b[0]));
            out
        };
        let car = west.lat_lon(0.98, 0.5);
        for first in [0, 1] {
            let (mut loader, mut near) = (Loader::default(), Nearby::default());
            let mut settle = |both: bool| {
                let answer = |theme, id: TileId| match (theme, id.x.checked_sub(west.x), id.y) {
                    (Theme::Roads, Some(k @ (0 | 1)), 5759) if both || k == first => TileState::Ready(tiles[k as usize].clone().into()),
                    (Theme::Roads, Some(0 | 1), 5759) => TileState::Pending,
                    _ => TileState::Missing,
                };
                assert!((0..30).any(|_| !loader.update(car, &[], &mut near, answer)));
                covered(&near)
            };
            // Most of it is covered, and nothing tells where.
            assert_eq!(settle(false).len(), 1);
            let parts = settle(true);
            let wanted = [[3419.2, 4096.], [4096., 4676.8]];
            assert!(parts.len() == 2 && parts.iter().flatten().zip(wanted.iter().flatten()).all(|(a, b)| (a - b).abs() < 1.), "{parts:?}");
        }
    }

    #[test]
    fn the_map_waits_only_for_its_own_detail_tiles() {
        let (mut loader, mut near) = (Loader::default(), Nearby::default());
        let car = at(47.366, 8.534);
        loader.update(car, &[], &mut near, |_, _| TileState::Pending);
        assert!(near.pending);
        loader.update(car, &[], &mut near, |theme, id| {
            if id == TileId::containing(car.0, car.1, theme.zoom()) { TileState::Missing } else { TileState::Pending }
        });
        assert!(!near.pending);
    }

    #[test]
    fn at_most_two_tiles_load_at_once() {
        let mut asked = vec![];
        // A corner shared by four tiles of either theme.
        let corner = TileId { z: 13, x: 4285, y: 2879 }.lat_lon(0., 0.);
        Loader::default().update(corner, &[], &mut Nearby::default(), |theme, id| {
            asked.push((theme, id));
            TileState::Pending
        });
        assert_eq!(asked.iter().map(|a| a.0).collect::<Vec<_>>(), [Theme::Roads, Theme::Base]);
    }

    #[test]
    fn corrupt_tiles_end_empty_without_panicking() {
        for (theme, tile, id) in [(Theme::Base, BASE, TileId { z: 13, x: 4285, y: 2879 }), (Theme::Roads, ROADS, TileId { z: 14, x: 8570, y: 5759 })] {
            for i in 0..200 {
                let mut bytes = tile.to_vec();
                for k in 0..4 {
                    let at = (i * 7919 + k * 104_729) % bytes.len();
                    bytes[at] ^= (1 + i + k) as u8;
                }
                let (mut d, mut borders) = (Decoder::new(bytes.into()), Borders::default());
                while !d.step(theme, id, &mut borders) {}
                cut(&d.out, id, id.center());
            }
        }
    }

    #[test]
    fn measured_bounds_and_paint_project_to_the_same_local_frame() {
        use super::super::region::{Colour, Fixture, Item, Paint, Region, Wire};
        for lat in [0., 46., 52., 80.] {
            let (lat, lon) = at(lat, 8.);
            let id = TileId::containing(lat, lon, 14);
            let corners = [[0., 0.], [1., 0.], [1., 1.], [0., 1.]];
            let seat = Fixture { at: [0.5, 0.5], half: [0.6, -0.8], kind: Item::Bench };
            let region = Region {
                bounds: [corners[0], corners[2]],
                paint: vec![Paint { points: corners.to_vec(), colour: Colour::Yellow }],
                furniture: vec![seat],
                wires: vec![
                    Wire { ends: [[0.495, 0.5], [0.505, 0.5]], heights: [5., 5.5], contact: true },
                    Wire { ends: [[0., 0.5], [1., 0.5]], heights: [5., 5.], contact: true },
                ],
                buildings: None,
            };
            let all = Details { regional: Some(region), ..Details::default() };
            let local = cut(&all, id, id.center()).regional.unwrap();
            let [lo, hi] = local.bounds;
            assert_eq!(local.furniture, [Fixture { at: [0., 0.], ..seat }]);
            assert_eq!(local.wires.len(), 1);
            assert_eq!(local.wires[0].heights, [5., 5.5]);
            let [a, b] = local.wires[0].ends;
            assert!(a[0] < 0. && b[0] > 0. && a[1] == b[1]);
            assert!(lo[0] < 0. && lo[1] < 0. && hi[0] > 0. && hi[1] > 0.);
            assert_eq!(local.paint[0].colour, Colour::Yellow);
            for (p, [u, v]) in local.paint[0].points.iter().zip(corners) {
                let (e, n) = id.local(u.into(), v.into());
                assert!((e - f64::from(p[0])).hypot(n - f64::from(p[1])) < 0.0002);
            }
        }
    }

    #[cfg(feature = "native")]
    #[test]
    fn embedded_detail_needs_no_host_requests_and_unloads_after_a_jump() {
        let (mut loader, mut near) = (Loader::default(), Nearby::default());
        loader.regions(true);
        let car = at(47.3716, 8.5412);
        let ask = |_, _| panic!("unexpected external map request");
        let until = std::time::Instant::now() + std::time::Duration::from_secs(60);
        while loader.update(car, &[], &mut near, ask) {
            assert!(std::time::Instant::now() < until, "stalled regional loader");
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        assert!(!near.pending);
        assert!(near.tiles.iter().any(|(_, d)| d.regional.as_ref().is_some_and(|d| !d.paint.is_empty())));
        assert!(near.whole.iter().any(|(_, _, t)| t.as_ref().is_some_and(|t| !t.roads.is_empty())));
        assert!(!loader.update(at(0., 0.), &[], &mut near, ask));
        assert!(near.tiles.is_empty() && near.whole.is_empty() && !near.pending);
    }

    #[test]
    fn long_lines_keep_only_the_runs_near_the_car() {
        let w = Window { lo: [0.4; 2], hi: [0.6; 2] };
        let line = [[0., 0.5], [0.1, 0.5], [0.5, 0.5], [0.9, 0.5], [0.9, 0.9], [0.5, 0.9], [0.5, 0.55]];
        let runs: Vec<_> = w.runs(&line).map(<[_]>::len).collect();
        assert_eq!(runs, [3, 2]);
    }
}
