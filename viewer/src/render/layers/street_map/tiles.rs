//! A [`Network`] per loaded tile, rebuilt only when its own data changes.
use super::arcs::{self, Piece};
use super::network::Network;
use super::strokes::Style;
use crate::render::layers::underpass::{Cuts, Decks};
use crate::analysis::road_paint::{left_hand, paint_rules};
use crate::analysis::route::local_position;
use crate::render::layers::buildings_mesh::{tile_bounds, GroundKey, Plan};
use crate::scenery::details::{Class, Crossing, Details, Nearby, Road};
use crate::scenery::TileId;
use glam::Vec2;
use std::rc::Rc;

/// Crossings just past the border still interrupt lines on this side.
const MARGIN: f32 = 30.;

#[derive(Clone)]
pub struct Tile {
    pub id: TileId,
    /// What the network was built from.
    ground: GroundKey,
    sources: Vec<Rc<Details>>,
    /// The tiles around it when we looked for arcs there, with their details.
    beside: Vec<(GroundKey, Vec<Rc<Details>>)>,
    /// What they hold of the roundabouts on our border.
    arcs: Vec<Road>,
    /// Its roads are those of the plain map, not of street details.
    pub coarse: bool,
    pub network: Rc<Network>,
    /// Where the roads and paint give way to the deck we drive, in this tile's metres.
    pub cuts: Cuts,
    /// Bridges on the ground over its railways.
    pub decks: Decks,
}

fn style(tile: TileId) -> Style {
    let rules = paint_rules(Some(tile.center()));
    Style { yellow_crossings: rules.yellow_crossings, yellow_lines: rules.yellow_lines, teeth: rules.yellow_crossings, left: left_hand(tile.center()) }
}

fn related(a: TileId, b: TileId) -> bool {
    let z = a.z.min(b.z);
    a.ancestor(z) == b.ancestor(z)
}

fn has_streets(details: &Details) -> bool {
    details.roads.iter().any(|r| r.class >= Class::Service)
}

/// Metres from the centre of `to` to that of `from`.
fn moved(from: TileId, to: TileId) -> Vec2 {
    let (e, n) = local_position(to.center(), from.center());
    Vec2::new(e as f32, n as f32)
}

fn details_of(tile: TileId, details: &Nearby) -> Vec<(TileId, Rc<Details>)> {
    details.tiles.iter().filter(|(id, d)| {
        if d.regional.is_some() { *id == tile } else { related(*id, tile) }
    }).cloned().collect()
}

/// Keep the runs of a base road outside the rectangular survey. A long
/// segment can cross both borders without a single vertex inside.
fn outside(road: &Road, by: Vec2, [lo, hi]: [Vec2; 2], out: &mut Vec<Road>) {
    let mut open = false;
    for w in road.line.windows(2) {
        let (a, b) = (Vec2::from(w[0]) + by, Vec2::from(w[1]) + by);
        let (mut enter, mut leave) = (0f32, 1f32);
        for k in 0..2 {
            let d = b[k] - a[k];
            if d == 0. {
                if a[k] < lo[k] || a[k] > hi[k] { leave = -1.; }
            } else {
                let (s, t) = ((lo[k] - a[k]) / d, (hi[k] - a[k]) / d);
                enter = enter.max(s.min(t));
                leave = leave.min(s.max(t));
            }
        }
        if enter >= leave { (enter, leave) = (1., 1.); }
        for [start, end] in [[0., enter], [leave, 1.]] {
            if start >= end { continue; }
            if start > 0. || !open {
                out.push(Road { line: vec![a.lerp(b, start).into()], ..*road });
            }
            out.last_mut().expect("open road").line.push(a.lerp(b, end).into());
        }
        open = enter == 1. || leave < 1.;
    }
}

/// The roads of a tile about the centre of `about`, those `within` reach.
fn piece(plan: &Plan, near: &[(TileId, Rc<Details>)], about: TileId, within: impl Fn(&Road, Vec2) -> bool) -> Piece {
    // Details can come in coarser tiles with their own centre.
    let (from, base) = near.iter().find(|(_, d)| d.regional.is_none() && has_streets(d)).map_or((plan.tile, &plan.roads), |(id, d)| (*id, &d.roads));
    let (by, (lo, hi)) = (moved(plan.tile, about), tile_bounds(plan.tile));
    let mut roads = vec![];
    let mut add = |source: &[Road], shift: Vec2, clip| {
        for r in source.iter().filter(|r| r.line.iter().any(|&p| within(r, Vec2::from(p) + shift))) {
            if let Some(bounds) = clip {
                outside(r, shift, bounds, &mut roads);
            } else {
                roads.push(Road { line: r.line.iter().map(|&p| (Vec2::from(p) + shift).into()).collect(), ..*r });
            }
        }
    };
    let region = near.iter().find_map(|(_, d)| {
        let region = d.regional.as_ref()?;
        add(&d.roads, by, None);
        Some(region.bounds.map(|p| Vec2::from(p) + by))
    });
    add(base, moved(from, about), region);
    Piece { roads, bounds: [Vec2::from(lo) + by, Vec2::from(hi) + by] }
}

fn inside([lo, hi]: [Vec2; 2], margin: f32) -> impl Fn(Vec2) -> bool {
    move |p| p.cmpge(lo - margin).all() && p.cmple(hi + margin).all()
}

/// Its own roads and the arcs of its roundabouts beyond the border.
fn roads(plan: &Plan, near: &[(TileId, Rc<Details>)], beside: &[&Plan], details: &Nearby) -> [Vec<Road>; 2] {
    let (lo, hi) = tile_bounds(plan.tile);
    let bounds = [lo, hi].map(Vec2::from);
    let (own, reach) = (inside(bounds, MARGIN), inside(bounds, arcs::REACH));
    let beside = beside.iter().map(|p| {
        piece(p, &details_of(p.tile, details), plan.tile, |r, p| r.class > Class::Service && !r.structure && reach(p))
    }).collect();
    arcs::join(piece(plan, near, plan.tile, |_, p| own(p)), beside)
}

fn build(plan: &Plan, near: &[(TileId, Rc<Details>)], roads: impl Iterator<Item = Road>) -> Network {
    let (lo, hi) = tile_bounds(plan.tile);
    let bounds = [lo, hi].map(Vec2::from);
    let within = inside(bounds, MARGIN);
    let crossings: Vec<Crossing> = near.iter().flat_map(|(id, d)| {
        let by = moved(*id, plan.tile);
        d.crossings.iter().map(move |c| Crossing { at: (Vec2::from(c.at) + by).into(), ..*c })
    }).filter(|c| within(c.at.into())).collect();
    let decks = Decks::new(plan.bridges.iter().flat_map(|b| b.pieces()));
    let mut network = Network::build(roads, &crossings, &plan.land, &decks, bounds, style(plan.tile));
    if let Some(region) = near.iter().find_map(|(_, d)| d.regional.as_ref()) {
        network.regional(region, bounds);
    }
    network
}

/// Brings `tiles` in line with `plans`, one network at a time. True until
/// there is nothing left to change.
pub fn refresh<'a>(tiles: &mut Vec<Tile>, plans: impl Iterator<Item = &'a Plan>, details: &Nearby) -> bool {
    let plans: Vec<_> = plans.collect();
    let mut changed = false;
    let mut old = std::mem::take(tiles);
    for &plan in &plans {
        let mut near = details_of(plan.tile, details);
        if let Some(local) = details.marked.get(&plan.tile) {
            near.push((plan.tile, Rc::clone(local)));
        }
        let kept = old.iter().position(|t| t.id == plan.tile).map(|i| old.swap_remove(i));
        let next: Vec<_> = plans.iter().copied().filter(|p| {
            p.tile != plan.tile && p.tile.z == plan.tile.z && p.tile.x.abs_diff(plan.tile.x) < 2 && p.tile.y.abs_diff(plan.tile.y) < 2
        }).collect();
        let streets = |id: TileId| details.tiles.iter().filter(move |(d, all)| {
            if all.regional.is_some() { *d == id } else { related(*d, id) && has_streets(all) }
        }).map(|d| &d.1);
        // Details withdrawn under load still describe the same streets.
        let same = |t: &Tile| t.ground == plan.ground_key && near.iter().all(|(_, d)| t.sources.iter().any(|s| Rc::ptr_eq(s, d)));
        let looked = |t: &Tile| next.iter().all(|p| {
            t.beside.iter().any(|(key, seen)| *key == p.ground_key && streets(key.id).all(|d| seen.iter().any(|s| Rc::ptr_eq(s, d))))
        });
        tiles.push(match kept {
            // Another new one is up to the next call.
            Some(t) if changed || same(&t) && looked(&t) => t,
            None if changed => continue,
            kept => {
                changed = true;
                let [own, arcs] = roads(plan, &near, &next, details);
                let beside = next.iter().map(|p| (p.ground_key, streets(p.tile).cloned().collect())).collect();
                match kept {
                    // Most borders cut no roundabout.
                    Some(t) if same(&t) && t.arcs == arcs => Tile { beside, ..t },
                    _ => {
                        let (network, coarse) = (Rc::new(build(plan, &near, own.into_iter().chain(arcs.iter().cloned()))), !near.iter().any(|(_, d)| has_streets(d)));
                        Tile { id: plan.tile, ground: plan.ground_key, sources: near.into_iter().map(|n| n.1).collect(), beside, arcs, coarse, network, cuts: Cuts::default(), decks: Decks::default() }
                    }
                }
            }
        });
    }
    changed || !old.is_empty()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::render::layers::street_map::network::tests::road;

    #[test]
    fn a_partial_region_keeps_both_ends_of_the_base_road() {
        let id = TileId { z: 14, x: 8549, y: 5810 };
        let mut plan = Plan::new(id, &Default::default());
        let line = [[-90., 0.], [-80., 0.], [80., 0.], [90., 0.]];
        plan.roads = vec![road(Class::Residential, false, &line)];
        let base = Details { roads: vec![road(Class::Primary, false, &line)], ..Default::default() };
        let region = crate::scenery::region::Region {
            bounds: [[-40., -40.], [40., 40.]],
            paint: vec![crate::scenery::region::Paint { points: vec![[2., -1.], [4., -1.], [4., 1.], [2., 1.]], colour: crate::scenery::region::Colour::Yellow }],
            ..Default::default()
        };
        let street = road(Class::Secondary, false, &[[-40., 0.], [40., 0.]]);
        let area = Details { regional: Some(region), roads: vec![street.clone()], ..Default::default() };
        let mut details = Nearby { tiles: vec![(id, Rc::new(base)), (id, Rc::new(area))], ..Default::default() };
        for class in [Class::Primary, Class::Residential] {
            let cut = piece(&plan, &details.tiles, id, |_, _| true);
            assert_eq!(cut.roads, [
                street.clone(),
                road(class, false, &[[-90., 0.], [-80., 0.], [-40., 0.]]),
                road(class, false, &[[40., 0.], [80., 0.], [90., 0.]]),
            ]);
            let mut tiles = vec![];
            assert!(refresh(&mut tiles, std::iter::once(&plan), &details));
            let n = &tiles[0].network;
            assert_eq!(n.region, [-40., -40., 40., 40.]);
            assert_eq!(n.strokes.iter().filter(|s| s.sweep > 0.).count(), 1);
            assert!(n.strokes.iter().filter(|s| s.sweep == 0.).all(|s| s.ends.iter().any(|p| p.x.abs() >= 39.)));
            assert!(!refresh(&mut tiles, std::iter::once(&plan), &details));
            details.tiles.remove(0);
        }
    }

    #[test]
    fn local_crossings_follow_the_coarse_road() {
        let id = TileId::containing(47.3769_f64.to_radians(), 8.5417_f64.to_radians(), 14);
        let (lat, lon) = id.center();
        let mut near = Nearby::default();
        let data = format!("[[{},{}]]", lat.to_degrees(), lon.to_degrees());
        near.load_marked(data.as_bytes()).unwrap();
        assert!(near.load_marked(b"[[99,0]]").is_err());
        let mut plan = Plan::new(id, &Default::default());
        plan.roads = vec![road(Class::Residential, false, &[[-50., 0.], [50., 0.]])];
        let mut tiles = vec![];
        refresh(&mut tiles, std::iter::once(&plan), &near);
        assert!(tiles[0].coarse);
        assert_eq!(tiles[0].network.zebras.len(), 1);
    }

    #[test]
    fn only_new_details_rebuild_a_tile_and_replace_its_roads() {
        let id = TileId { z: 14, x: 8549, y: 5810 };
        let mut plan = Plan::new(id, &Default::default());
        plan.roads = vec![road(Class::Residential, false, &[[0., 0.], [50., 0.]])];
        let mut near = Nearby::default();
        let mut tiles = vec![];
        assert!(refresh(&mut tiles, std::iter::once(&plan), &near));
        assert!(!refresh(&mut tiles, std::iter::once(&plan), &near));
        assert_eq!((tiles[0].network.ways[0].class, tiles[0].coarse), (Class::Residential, true));
        // A coarser parent tile, placed about its own centre.
        let parent = id.ancestor(13);
        let (e, n) = local_position(parent.center(), id.center());
        let at = [e as f32 + 10., n as f32];
        let roads = vec![road(Class::Primary, false, &[at, [at[0] + 80., at[1]]]), road(Class::Footway, false, &[at, [0., 0.]])];
        near.tiles = vec![(parent, Rc::new(Details { roads, ..Default::default() })), (TileId { x: 1, ..id }, Rc::default())];
        assert!(refresh(&mut tiles, std::iter::once(&plan), &near));
        let ways = &tiles[0].network.ways;
        assert_eq!((ways.len(), ways[0].class, tiles[0].coarse), (1, Class::Primary, false));
        assert!(ways[0].line[0].distance(Vec2::new(10., 0.)) < 1.);
        assert!(!refresh(&mut tiles, std::iter::once(&plan), &near));
        assert!(refresh(&mut tiles, std::iter::empty(), &near) && tiles.is_empty());
        let other = Plan::new(TileId { y: id.y + 1, ..id }, &Default::default());
        let mut step = || (refresh(&mut tiles, [&plan, &other].into_iter(), &near), tiles.len());
        assert_eq!([step(), step(), step()], [(true, 1), (true, 2), (false, 2)]);
        // The next one only makes them look for arcs in it.
        let (built, third) = (tiles[0].network.clone(), Plan::new(TileId { x: id.x + 1, ..id }, &Default::default()));
        let mut step = || (refresh(&mut tiles, [&plan, &other, &third].into_iter(), &near), tiles.len());
        assert_eq!([step(), step(), step(), step()], [(true, 2), (true, 2), (true, 3), (false, 3)]);
        assert!(Rc::ptr_eq(&tiles[0].network, &built));
    }

    #[test]
    fn traffic_side_follows_the_country() {
        let at = |lat: f64, lon: f64| style(TileId::containing(lat.to_radians(), lon.to_radians(), 14));
        assert!(at(51.5, -0.1).left && at(35.6, 139.7).left && at(-33.9, 151.2).left);
        assert!(!at(47.4, 8.5).left && !at(50.95, 1.85).left && !at(49.6, -1.6).left && !at(40.7, -74.).left);
        assert!(at(47.4, 8.5).teeth && !at(48.8, 2.3).teeth && at(40.7, -74.).yellow_lines);
    }
}
