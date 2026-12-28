//! The water stays in the normal terrain pass, clipped at tile boundaries.
//! Each basin's fittings travel together in the tile owning its centre.
use super::{catalog, obj, frame, mesh, Feature, Local, Meshes, Model, Paint, Site, LIBRARY, V};
use map_core::{Environment, Geometry, Inputs, Shape, P};
use map_format::proto::{Finish::Unspecified as Plain, Material::{Concrete, Metal}};

const STONE: Paint = (Concrete, 0xe8e3d6, Plain);
const STEEL: Paint = (Metal, 0xc3cbcc, Plain);

struct Basin {
    index: usize,
    name: &'static str,
    pool: &'static catalog::Pool,
    shape: Option<catalog::Shape>,
    props: Vec<obj::Geometry>,
}

pub struct Pools(Vec<Basin>);

fn sites() -> impl Iterator<Item = (&'static Site, &'static catalog::Pool)> {
    LIBRARY.sites.iter().filter_map(|site| match &site.poi.feature {
        Some(Feature::Pool(p)) => Some((site, p)),
        _ => None,
    })
}

fn matching(inputs: &Inputs, site: &Site, pool: &catalog::Pool) -> Option<usize> {
    if !site.nearby(&inputs.frame) { return None; }
    let i = inputs.features.binary_search_by_key(&site.parts[0], |f| f.id).ok()?;
    let f = &inputs.features[i];
    let Geometry::Area(p) = &f.geometry else { return None };
    if !f.is("leisure", "swimming_pool") || f.is("indoor", "yes") || f.is("access", "private")
        || matches!(f.tag("location"), Some("roof" | "indoor" | "underground"))
        || p.rings.len() != 1 || !(0.88..1.12).contains(&(p.area() / pool.area)) { return None; }
    let [lo, hi] = p.bounds();
    (lo.midpoint(hi).distance(site.centre(&inputs.frame)) < 5.).then_some(i)
}

fn axes(ring: &[P]) -> (P, P, P) {
    let (centre, axis, half) = frame(ring);
    (centre, if axis.y < 0. { -axis } else { axis }, half)
}

impl Pools {
    /// Apply the summer layout before the normal covered-water filter.
    pub fn summer(inputs: &mut Inputs) {
        for (site, pool) in sites().filter(|(_, p)| p.seasonal_cover) {
            if let Some(i) = matching(inputs, site, pool) {
                inputs.features[i].tags.remove("covered");
            }
        }
    }

    pub fn place(inputs: &Inputs, environment: &mut Environment) -> Self {
        let mut found = vec![];
        let mut decks = vec![];
        for (site, pool) in sites() {
            let Some(i) = matching(inputs, site, pool) else { continue };
            let Geometry::Area(p) = &inputs.features[i].geometry else { continue };
            // Only fit a whole outline. A lake containing the pool, or a cut
            // at the unit margin, must never acquire the pool's colour.
            let original = Shape::from(p.clone());
            let Some(index) = environment.water.iter().position(|(s, _)| {
                s.0.len() == 1 && (s.area() - p.area()).abs() < 1. && original.minus(s).area() < 1.
            }) else { continue };
            let props = pool.props.iter().zip(site.props(pool)).map(|(g, text)| {
                obj::Geometry::read(text).unwrap_or_else(|line| panic!("{}: invalid OBJ at line {line}", g.obj))
            }).collect();
            found.push(Basin { index, name: &site.poi.name, pool, shape: site.shape(pool), props });
            if let &[x, y, u, v] = pool.apron.as_slice() {
                let (centre, d, _) = axes(&p.rings[0]);
                decks.push(map_core::Polygon::quad([(x,y), (u,y), (u,v), (x,v)].map(|(x,y)| centre + d * x + d.perp() * y)));
            }
            decks.extend(original.buffer(pool.deck).0);
        }
        if !decks.is_empty() { environment.land.push((map_core::Material::Paving, Shape::union(decks))); }
        Self(found)
    }

    pub fn names(&self) -> impl Iterator<Item = &'static str> + '_ {
        self.0.iter().map(|b| b.name)
    }

    pub fn tint(&self, index: usize) -> u32 {
        self.0.iter().find(|b| b.index == index).map_or(0, |b| b.pool.rgb)
    }

    pub fn draw(&self, meshes: &mut Meshes, local: &Local, environment: &Environment) {
        for b in &self.0 {
            let (basin, foot) = &environment.water[b.index];
            let ring = &basin.0[0].rings[0];
            let (centre, along, mut half) = axes(ring);
            if !local.owns(centre) { continue; }
            let part = local.part(centre);
            let mut m = Model { meshes, local, centre, along, part, height: None, foot: *foot };
            m.coping(basin);
            if let Some(shape) = &b.shape {
                let x = match shape.origin() { catalog::shape::Origin::Centre => 0., catalog::shape::Origin::End => -half.x };
                m.shape(shape, x);
            }
            for (group, model) in b.pool.props.iter().zip(&b.props) {
                for at in &group.at {
                    let origin = centre + along * at.x + along.perp() * at.y;
                    let direction = along.rotate(P::from_angle(at.degrees.to_radians()));
                    model.draw_scaled(&mut Model { meshes: m.meshes, local, centre: origin, along: direction,
                        height: None, foot: *foot + at.z, part }, at.scale.unwrap_or(1.));
                }
            }
            if let Some(lanes) = b.pool.lanes {
                if let Some(inset) = lanes.edge_inset {
                    let (&a, &b) = ring.iter().zip(ring.iter().cycle().skip(1))
                        .max_by(|(a, b), (c, d)| a.distance_squared(**b).total_cmp(&c.distance_squared(**d))).unwrap();
                    half = P::new(a.distance(b), lanes.width * f64::from(lanes.count)) / 2.;
                    m.along = (b - a).normalize();
                    m.centre = a.midpoint(b) + m.along.perp() * (inset + half.y);
                }
                m.lanes(half, lanes);
            }
        }
    }
}

impl Model<'_> {
    fn coping(&mut self, basin: &Shape) {
        let out = mesh(self.meshes, Concrete);
        out.part(self.part);
        out.edge();
        for p in basin.buffer(0.55).minus(basin).0 {
            let (points, faces) = p.triangulate();
            for f in faces {
                out.tinted_fan(true, &f.map(|i| points[i as usize]), |p| self.local.at(p, self.foot + 0.16), STONE.1);
            }
            for ring in p.rings {
                for (&a, &b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
                    out.edge();
                    super::super::wall(out, self.local, [a, b], [self.foot - 0.35; 2], [self.foot + 0.16; 2], STONE.1);
                }
            }
        }
    }

    fn lanes(&mut self, half: P, lanes: catalog::Lanes) {
        let count = lanes.count;
        let l = half.x;
        let width = 2. * half.y / f64::from(count);
        if !(1.8..3.2).contains(&width) || !(14. ..27.).contains(&l) { return; }
        for i in 0..count {
            let y = (f64::from(i) + 0.5) * width - half.y;
            let stripe = |x: f64, y: f64| V::new(x, y, 0.055);
            let x = l - 1.6;
            self.face((Concrete, 0x14688d, Plain), [stripe(-x, y - 0.12), stripe(x, y - 0.12), stripe(x, y + 0.12), stripe(-x, y + 0.12)]);
            if self.part != 0 { continue; }
            for end in [-1., 1.] {
                self.block((Concrete, 0x135376, Plain), [end * x, y, 0.055], [0.24, 1.1, 0.025]);
                if lanes.blocks {
                    self.beam(STEEL, V::new(end * (l + 0.56), y, 0.15), V::new(end * (l + 0.19), y, 0.78), 0.32, 0.18);
                    self.block(STEEL, [end * (l + 0.16), y, 0.77], [0.72, 0.62, 0.08]);
                }
            }
            if i == 0 || !lanes.ropes { continue; }
            let rope = y - width / 2.;
            let sections = (l / 1.25).round() as i32;
            let length = l / f64::from(sections);
            for j in -sections..sections {
                let x = (f64::from(j) + 0.5) * length;
                let rgb = if x.abs() > l - 5. { lanes.end_rgb } else if j % 2 == 0 { lanes.rope_rgb } else { 0xf1f1e4 };
                let at = |x, y| V::new(x, y, 0.11);
                let (a, b) = (x - length / 2., x + length / 2.);
                self.face((Metal, rgb, Plain), [at(a, rope - 0.075), at(b, rope - 0.075), at(b, rope + 0.075), at(a, rope + 0.075)]);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_core::{fixture, Evidence, Feature, Frame, Polygon};
    use map_format::{TileId, UNIT};
    use std::collections::BTreeSet;

    #[test]
    fn pool_fittings_have_one_owner_and_require_the_original_basin() {
        let mut ways = BTreeSet::new();
        for (site, pool) in sites() {
            assert!(ways.insert(site.parts[0]));
            let (lat, lon) = (site.poi.lat, site.poi.lon);
            let frame = Frame::new(TileId::containing(lat.to_radians(), lon.to_radians(), UNIT));
            let centre = frame.project(lat, lon);
            let half = P::new(25., pool.area / 100.);
            let polygon = Polygon::rectangle([centre - half, centre + half]);
            let mut inputs = fixture::town();
            inputs.frame = frame;
            inputs.features = vec![Feature {
                id: site.parts[0], source: 0, evidence: Evidence::Mapped,
                tags: [("leisure".into(), "swimming_pool".into())].into(),
                geometry: Geometry::Area(polygon.clone()),
            }];
            inputs.features[0].tags.insert("covered".into(), "yes".into());
            inputs.features[0].tags.insert("indoor".into(), "yes".into());
            Pools::summer(&mut inputs);
            assert!(inputs.features[0].is("covered", "yes"));
            inputs.features[0].tags.remove("indoor");
            Pools::summer(&mut inputs);
            assert_eq!(inputs.features[0].is("covered", "yes"), !pool.seasonal_cover);
            inputs.features[0].tags.remove("covered");
            let mut env = Environment { water: vec![(polygon.into(), 408.)], ..Default::default() };
            let pools = Pools::place(&inputs, &mut env);
            assert_eq!(pools.names().collect::<Vec<_>>(), [site.poi.name.as_str()]);
            assert_ne!(pools.tint(0), 0);
            assert_eq!(pools.tint(1), 0);
            let render = |tile| {
                let bounds = frame.bounds(tile);
                let local = Local { tile, bounds, rim: bounds, base: 408., grain: [1.; 2] };
                let mut meshes = Meshes::new();
                pools.draw(&mut meshes, &local, &env);
                meshes.into_values().map(|out| {
                    let triangles = out.finish();
                    assert!(triangles.runs.iter().all(|r| r.part == local.part(centre)));
                    triangles.indices.len()
                }).sum::<usize>()
            };
            let detail: Vec<_> = frame.tile.descendants(16).map(render).filter(|&n| n > 0).collect();
            assert_eq!(detail.len(), 1);
            let overview = render(frame.tile);
            assert!(overview > 0 && detail[0] >= overview);
            if pool.lanes.is_some_and(|l| l.blocks) { assert!(detail[0] > overview); }
            env.water[0].0 = env.water[0].0.buffer(2.);
            assert_eq!(Pools::place(&inputs, &mut env).tint(0), 0);
        }
    }
}
