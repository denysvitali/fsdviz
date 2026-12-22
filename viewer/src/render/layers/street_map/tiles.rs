//! A [`Network`] per loaded tile, rebuilt only when its own data changes.
use super::network::Network;
use super::strokes::Style;
use crate::render::layers::underpass::Cuts;
use crate::analysis::road_paint::paint_rules;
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
    pub network: Rc<Network>,
    /// Where the roads and paint give way to the deck we drive, in this tile's metres.
    pub cuts: Cuts,
}

/// South, west, north, east, degrees: Britain and Ireland, Japan,
/// Australia and New Zealand, southern Africa, India.
const LEFT: [[f64; 4]; 5] = [[49.9, -10.7, 60.9, 1.8], [30., 129.5, 45.6, 146.], [-48., 110., -9., 180.], [-35., 16., -17., 36.], [7., 68., 30., 89.]];

/// Whether traffic keeps left at `lat`, `lon` (radians).
pub fn left_hand((lat, lon): (f64, f64)) -> bool {
    let (y, x) = (lat.to_degrees(), lon.to_degrees());
    // Calais and Cherbourg share the box of southern England.
    let france = x < 2. && (y > 49. && y < 51.1 && x > 1.4 || y > 49. && y < 50. && x > -2.);
    !france && LEFT.iter().any(|b| (b[0]..=b[2]).contains(&y) && (b[1]..=b[3]).contains(&x))
}

fn style(tile: TileId) -> Style {
    let rules = paint_rules(Some(tile.center()));
    Style { yellow_crossings: rules.yellow_crossings, yellow_lines: rules.yellow_lines, teeth: rules.yellow_crossings, left: left_hand(tile.center()) }
}

fn related(a: TileId, b: TileId) -> bool {
    let z = a.z.min(b.z);
    a.ancestor(z) == b.ancestor(z)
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
    let better = near.iter().find(|(_, d)| d.roads.iter().any(|r| r.class >= Class::Service));
    let roads: Vec<Road> = match better {
        Some((id, d)) => {
            let by = moved(*id);
            d.roads.iter()
                .map(|r| Road { line: r.line.iter().map(|&p| (Vec2::from(p) + by).into()).collect(), ..r.clone() })
                .filter(|r| r.line.iter().any(|&p| within(p.into())))
                .collect()
        }
        None => plan.roads.clone(),
    };
    Network::build(roads.into_iter(), &crossings, [lo, hi], style(plan.tile))
}

/// Brings `tiles` in line with `plans`. True when any network changed.
pub fn refresh<'a>(tiles: &mut Vec<Tile>, plans: impl Iterator<Item = &'a Plan>, details: &Nearby) -> bool {
    let mut changed = false;
    let mut old = std::mem::take(tiles);
    for plan in plans {
        let near: Vec<_> = details.tiles.iter().filter(|(id, _)| related(*id, plan.tile)).cloned().collect();
        let kept = old.iter().position(|t| t.id == plan.tile).map(|i| old.swap_remove(i));
        // Details withdrawn under load still describe the same streets.
        let same = |t: &Tile| near.iter().all(|(_, d)| t.sources.iter().any(|s| Rc::ptr_eq(s, d)));
        tiles.push(match kept {
            Some(t) if same(&t) => t,
            _ => {
                changed = true;
                Tile { id: plan.tile, network: Rc::new(build(plan, &near)), sources: near.into_iter().map(|n| n.1).collect(), cuts: Cuts::default() }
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
        assert_eq!(tiles[0].network.ways[0].class, Class::Residential);
        // A coarser parent tile, placed about its own centre.
        let parent = id.ancestor(13);
        let (e, n) = local_position(parent.center(), id.center());
        let at = [e as f32 + 10., n as f32];
        let roads = vec![road(Class::Primary, false, &[at, [at[0] + 80., at[1]]]), road(Class::Footway, false, &[at, [0., 0.]])];
        near.tiles = vec![(parent, Rc::new(Details { roads, ..Default::default() })), (TileId { x: 1, ..id }, Rc::default())];
        assert!(refresh(&mut tiles, std::iter::once(&plan), &near));
        let ways = &tiles[0].network.ways;
        assert_eq!((ways.len(), ways[0].class), (1, Class::Primary));
        assert!(ways[0].line[0].distance(Vec2::new(10., 0.)) < 1.);
        assert!(!refresh(&mut tiles, std::iter::once(&plan), &near));
        assert!(refresh(&mut tiles, std::iter::empty(), &near) && tiles.is_empty());
    }

    #[test]
    fn traffic_side_follows_the_country() {
        let at = |lat: f64, lon: f64| style(TileId::containing(lat.to_radians(), lon.to_radians(), 14));
        assert!(at(51.5, -0.1).left && at(35.6, 139.7).left && at(-33.9, 151.2).left);
        assert!(!at(47.4, 8.5).left && !at(50.95, 1.85).left && !at(49.6, -1.6).left && !at(40.7, -74.).left);
        assert!(at(47.4, 8.5).teeth && !at(48.8, 2.3).teeth && at(40.7, -74.).yellow_lines);
    }
}
