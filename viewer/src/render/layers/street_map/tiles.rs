//! A [`Network`] per loaded tile, rebuilt only when its own data changes.
use super::network::Network;
use super::strokes::Style;
use crate::render::layers::underpass::{Cuts, Decks};
use crate::analysis::road_paint::{left_hand, paint_rules};
use crate::analysis::route::local_position;
use crate::render::layers::buildings_mesh::{tile_bounds, Plan};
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
    sources: Vec<Rc<Details>>,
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

fn build(plan: &Plan, near: &[(TileId, Rc<Details>)]) -> Network {
    let centre = plan.tile.center();
    // Details can come in coarser tiles with their own centre.
    let moved = |id: TileId| {
        let (e, n) = local_position(centre, id.center());
        Vec2::new(e as f32, n as f32)
    };
    let (lo, hi) = tile_bounds(plan.tile);
    let (lo, hi) = (Vec2::from(lo), Vec2::from(hi));
    let within = |p: Vec2| p.cmpge(lo - MARGIN).all() && p.cmple(hi + MARGIN).all();
    let crossings: Vec<Crossing> = near.iter().flat_map(|(id, d)| {
        let by = moved(*id);
        d.crossings.iter().map(move |c| Crossing { at: (Vec2::from(c.at) + by).into(), ..*c })
    }).filter(|c| within(c.at.into())).collect();
    let better = near.iter().find(|(_, d)| has_streets(d));
    let roads: Vec<Road> = match better {
        Some((id, d)) => {
            let by = moved(*id);
            d.roads.iter()
                .filter(|r| r.line.iter().any(|&p| within(Vec2::from(p) + by)))
                .map(|r| Road { line: r.line.iter().map(|&p| (Vec2::from(p) + by).into()).collect(), ..*r })
                .collect()
        }
        None => plan.roads.clone(),
    };
    let decks = Decks::new(plan.bridges.iter().flat_map(|b| b.pieces()));
    Network::build(roads.into_iter(), &crossings, &plan.land, &decks, [lo, hi], style(plan.tile))
}

/// Brings `tiles` in line with `plans`, one new network at a time. True until
/// there is nothing left to change.
pub fn refresh<'a>(tiles: &mut Vec<Tile>, plans: impl Iterator<Item = &'a Plan>, details: &Nearby) -> bool {
    let mut changed = false;
    let mut old = std::mem::take(tiles);
    for plan in plans {
        let near: Vec<_> = details.tiles.iter().filter(|(id, _)| related(*id, plan.tile)).cloned().collect();
        let kept = old.iter().position(|t| t.id == plan.tile).map(|i| old.swap_remove(i));
        // Details withdrawn under load still describe the same streets.
        let same = |t: &Tile| near.iter().all(|(_, d)| t.sources.iter().any(|s| Rc::ptr_eq(s, d)));
        tiles.push(match kept {
            // Another new one is up to the next call.
            Some(t) if changed || same(&t) => t,
            None if changed => continue,
            _ => {
                changed = true;
                let (network, coarse) = (Rc::new(build(plan, &near)), !near.iter().any(|(_, d)| has_streets(d)));
                Tile { id: plan.tile, sources: near.into_iter().map(|n| n.1).collect(), coarse, network, cuts: Cuts::default(), decks: Decks::default() }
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
    }

    #[test]
    fn traffic_side_follows_the_country() {
        let at = |lat: f64, lon: f64| style(TileId::containing(lat.to_radians(), lon.to_radians(), 14));
        assert!(at(51.5, -0.1).left && at(35.6, 139.7).left && at(-33.9, 151.2).left);
        assert!(!at(47.4, 8.5).left && !at(50.95, 1.85).left && !at(49.6, -1.6).left && !at(40.7, -74.).left);
        assert!(at(47.4, 8.5).teeth && !at(48.8, 2.3).teeth && at(40.7, -74.).yellow_lines);
    }
}
