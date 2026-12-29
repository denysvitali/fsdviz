//! Everything that isn't the road: buildings, ground cover, water, plants and
//! street furniture.
//!
//! Neighbouring units must agree on whatever both see. So places come from
//! mapped points, distances along whole features or a lattice over the world,
//! and choices from hashes of ids and lattice cells. Nothing is counted across
//! a unit.
mod buildings;
mod crowd;
mod edges;
mod fixtures;
mod forecourt;
mod gantries;
mod garages;
mod index;
mod lamps;
mod land;
#[cfg(test)]
mod piers;
mod plants;
mod street;
mod tags;
mod terraces;
mod tolls;
mod wires;

pub use gantries::{toll_gantries, TollGantry};
pub use land::planted_median;
pub use street::is_noise_screen;

use crowd::Crowd;
use index::{Blocks, Segments};
use map_core::{Environment, Frame, Ground, Id, Inputs, Paint, Polygon, Prop, Road, Roads, Shape, Structure, P};

/// Between anything upright and the asphalt.
const CLEAR: f64 = 0.62;

/// Props are inside the unit, so each belongs to one. Buildings and barriers
/// are whole or cut a little beyond its edge.
/// Shapes the ground at the water's edge.
pub fn build(inputs: &Inputs, roads: &Roads, ground: &mut Ground) -> Environment {
    build_with_paint(inputs, roads, ground, &[])
}

/// As [`build`], with lane paint available to match the trim of toll
/// canopies to repeated colour markings on the approach.
pub fn build_with_paint(inputs: &Inputs, roads: &Roads, ground: &mut Ground, paint: &[Paint]) -> Environment {
    build_with_anchors(inputs, roads, ground, paint, &[])
}

/// Keep these building outlines in the margin too. A neighbouring building
/// can own objects in this unit even when none of its walls crosses the edge.
pub fn build_with_anchors(inputs: &Inputs, roads: &Roads, ground: &mut Ground, paint: &[Paint], anchors: &[Id]) -> Environment {
    let mut environment = compile(inputs, roads, ground, 0., paint, anchors);
    gantries::reserve(inputs, roads, ground, &mut environment);
    environment
}

fn compile(inputs: &Inputs, roads: &Roads, ground: &mut Ground, reach: f64, paint: &[Paint], anchors: &[Id]) -> Environment {
    let frame = &inputs.frame;
    let asphalt = Segments::of(frame, &roads.asphalt);
    let (buildings, mut notes) = buildings::build(inputs, roads, ground, &asphalt, &Blocks::new(frame, &roads.asphalt), reach, anchors);
    let (water, shore) = land::water(inputs, ground);
    edges::banks(inputs, &shore, &asphalt, ground);
    let land = land::land(inputs, roads);
    let mut solids = Segments::new(frame);
    for (i, b) in buildings.iter().enumerate() { solids.area(&b.polygon.rings, i as u32); }
    let mut site = Site {
        wet: land::wet(frame, &water, &land),
        keep: keep_free(frame, roads),
        garages: edges::underground(inputs),
        lines: road_lines(frame, roads),
        walks: Segments::of(frame, &roads.sidewalk),
        water: &water,
        buildings: &buildings,
        inputs, roads, ground, asphalt, solids, land,
        roofs: buildings.iter().map(|b| if b.min_height > 0. { b.min_height } else { 0. }).collect(),
        half: frame.side / 2. + reach,
    };
    let (booths, dividers) = tolls::build(&mut site, paint);
    let mut props = street::props(&site);
    let mut overhead = lamps::build(&site, &mut props);
    let mut barriers = street::barriers(&site, &mut props);
    barriers.extend(dividers);
    let (mut platforms, strips) = edges::build(&site, &mut props, &mut barriers);
    platforms.extend(booths);
    let mut crowd = Crowd::new(props);
    fixtures::mapped(&site, &mut crowd);
    let mut props = crowd.all;
    plants::props(&site, &mut props);
    let mut crowd = Crowd::new(props);
    overhead.extend(wires::build(&site, &mut crowd, &platforms));
    terraces::build(&site, &mut crowd);
    fixtures::bicycles(&site, &mut crowd);
    fixtures::pits(&site, &Segments::of(frame, &strips), &mut crowd);
    fixtures::streets(&site, &mut crowd);
    forecourt::build(&site, &crowd, &barriers, &mut platforms);
    let mut props = crowd.all;
    props.retain(|p| site.owns(p.at));
    let background = land::unmapped(&site);
    let mut layers = vec![(map_core::Material::Paving, strips)];
    layers.extend(site.land.layers);
    notes.retain(|n| n.at.abs().max_element() <= frame.side / 2.);
    let edge = Shape::from(Polygon::rectangle([P::splat(-frame.side / 2. - 60.), P::splat(frame.side / 2. + 60.)]));
    let water = water.into_iter().map(|(s, h)| (s.and(&edge), h)).filter(|w| !w.0.is_empty()).collect();
    let mut environment = Environment { buildings, props, barriers, platforms, wires: overhead, land: layers, water, notes };
    // Aerial colour sees the deck, so guessed paving says nothing about
    // the ground below it. Use the mapped layers and finished furniture.
    #[cfg(test)]
    if reach == 0. { piers::build(inputs, roads, ground, &mut environment); }
    environment.land = background.into_iter().chain(environment.land)
        .map(|(m, s)| (m, s.and(&edge))).filter(|l| !l.1.is_empty()).collect();
    environment
}

/// Crossings with room to walk up to them, and bridges: a prop stands on the
/// ground, so there it would stick through the deck.
fn keep_free(frame: &Frame, roads: &Roads) -> Segments {
    let mut out = Segments::new(frame);
    let mut n = 0;
    for site in &roads.sites {
        let Some(road) = roads.roads.get(site.road) else { continue };
        if let Some((at, along)) = map_core::geom::at(&road.line, site.station) {
            let (u, v) = (along * 2.2, along.perp() * (road.width / 2. + 1.6));
            out.area(&Polygon::quad([at - u - v, at + u - v, at + u + v, at - u + v]).rings, n);
            n += 1;
        }
    }
    for deck in roads.decks.iter().filter(|d| d.structure == Structure::Bridge) {
        out.area(deck.outline.0.iter().flat_map(|p| &p.rings), n);
        n += 1;
    }
    out
}

fn road_lines(frame: &Frame, roads: &Roads) -> Segments {
    let mut out = Segments::new(frame);
    for (i, road) in roads.roads.iter().enumerate().filter(|r| r.1.structure == Structure::Ground) { out.line(&road.line, i as u32); }
    out
}

/// What decides where things may stand.
struct Site<'a> {
    inputs: &'a Inputs,
    roads: &'a Roads,
    ground: &'a Ground,
    asphalt: Segments,
    /// Raised by a kerb.
    walks: Segments,
    /// With the height of each.
    water: &'a [(Shape, f64)],
    /// Buildings, by index into `roofs`: the height of their undersides.
    solids: Segments,
    roofs: Vec<f64>,
    buildings: &'a [map_core::Building],
    wet: Segments,
    keep: Segments,
    garages: index::Points,
    /// Centre lines of roads on the ground, by index.
    lines: Segments,
    land: land::Land,
    /// Props go this far from the unit's middle.
    half: f64,
}

impl Site<'_> {
    fn owns(&self, p: P) -> bool {
        p.cmpge(P::splat(-self.half)).all() && p.cmplt(P::splat(self.half)).all()
    }

    /// The same with a little beyond, for what decides about its neighbours.
    fn owns_near(&self, p: P) -> bool {
        p.abs().max_element() < self.half + 20.
    }

    /// Whether something of this radius and height may stand here, `gap` from
    /// the asphalt.
    fn free(&self, p: P, gap: f64, radius: f64, height: f64) -> bool {
        !self.asphalt.within(p, gap) && !self.wet.within(p, radius) && !self.keep.within(p, radius.min(0.3)) && !self.built(p, radius, height)
    }

    fn built(&self, p: P, radius: f64, height: f64) -> bool {
        let low = |i: u32| self.roofs[i as usize] < height + 0.1;
        self.solids.nearest_of(p, radius, low).is_some() || self.solids.containing(p).into_iter().any(low)
    }

    /// The surface of the water there.
    fn level(&self, p: P) -> Option<f64> {
        self.wet.containing(p).iter().find_map(|&i| Some(self.water.get(i as usize)?.1))
    }

    /// Whether people walk or drive there.
    fn paved(&self, p: P) -> bool {
        self.walks.contains(p) || self.asphalt.contains(p) || matches!(self.land.at(p), Some(map_core::Material::Paving | map_core::Material::Asphalt))
    }

    /// The place itself, or the nearest one `gap` beside the asphalt if that
    /// is within `limit`: widths are often estimates, mapped points better.
    fn beside(&self, p: P, gap: f64, limit: f64) -> Option<P> {
        let mut q = p;
        for _ in 0..4 {
            let inside = self.asphalt.contains(q);
            let Some((edge, _, d)) = self.asphalt.nearest(q, if inside { limit } else { gap }) else { return (!inside).then_some(q) };
            let out = (if inside { edge - q } else { q - edge }).try_normalize()?;
            q = if inside { edge + out * (gap + 0.01) } else { q + out * (gap + 0.01 - d) };
            if q.distance(p) > limit + gap { return None; }
        }
        (!self.asphalt.within(q, gap)).then_some(q)
    }

    fn road(&self, i: u32) -> &Road {
        &self.roads.roads[i as usize]
    }

    /// The direction from here to the nearest road.
    fn to_road(&self, p: P, reach: f64) -> Option<P> {
        self.lines.nearest(p, reach).and_then(|(q, ..)| (q - p).try_normalize())
    }
}

fn prop(model: map_core::Model, at: P, yaw: f64, [height, width]: [f64; 2], evidence: map_core::Evidence) -> Prop {
    Prop { model, at, yaw, height, width, evidence, foot: None, crown: 0. }
}

#[cfg(test)]
mod tests;
