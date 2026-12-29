//! The water stays in the normal terrain pass, clipped at tile boundaries.
//! Each basin's fittings travel together in the tile owning its centre.
use super::{axes, catalog, ground::Layer, keep, mesh, Feature, Local, Meshes, Model, Paint, Site, Surface, LIBRARY, V};
use crate::drape::Builder;
use map_format::{mesh::Vertex, proto::{Material, Run}};
use map_core::{Environment, Geometry, Inputs, Polygon, Shape, P};
use map_format::proto::{Finish::{Ribbed, Unspecified as Plain}, Material::{Concrete, Metal}};

const STONE: Paint = (Concrete, 0xe8e3d6, Plain);
const STEEL: Paint = (Metal, 0xc3cbcc, Plain);

struct Basin {
    index: usize,
    site: &'static Site,
    pool: &'static catalog::Pool,
    shape: Option<catalog::Shape>,
    deck: Layer,
    course: Option<Course>,
}

/// One frame for the markings on the bottom, the floating dividers and
/// the blocks. Derive it from the complete outline, never a tile fragment.
#[derive(Clone, Copy)]
struct Course {
    centre: P,
    along: P,
    half: P,
    width: f64,
    lanes: catalog::Lanes,
}

impl Course {
    fn fit(ring: &[P], lanes: catalog::Lanes) -> Option<Self> {
        let (centre, along, half) = if let Some(inset) = lanes.edge_inset {
            let (&a, &b) = ring.iter().zip(ring.iter().cycle().skip(1))
                .max_by(|(a, b), (c, d)| a.distance_squared(**b).total_cmp(&c.distance_squared(**d)))?;
            let half = P::new(a.distance(b), lanes.width * f64::from(lanes.count)) / 2.;
            let along = (b - a).normalize();
            (a.midpoint(b) + along.perp() * (inset + half.y), along, half)
        } else {
            let (centre, along, mut half) = axes(ring);
            if lanes.width > 0. {
                let side = lanes.width * f64::from(lanes.count) * 0.5;
                if side > half.y + 0.1 { return None; }
                half.y = side;
            }
            (centre, along, half)
        };
        let width = 2. * half.y / f64::from(lanes.count);
        if !(1.8..=3.2).contains(&width) || !(14. ..=27.).contains(&half.x) { return None; }
        Some(Self { centre, along, half, width, lanes })
    }

    fn uv(self, p: P) -> [i32; 2] {
        let delta = p - self.centre;
        let x = delta.dot(self.along) / self.half.x;
        let y = (delta.dot(self.along.perp()) + self.half.y) / self.width;
        [(8192. * x).round() as i32, (512. * y).round() as i32]
    }
}

pub struct Pools(Vec<Basin>);

fn sites() -> impl Iterator<Item = (&'static Site, &'static catalog::Pool)> {
    LIBRARY.sites.iter().filter_map(|site| match &site.poi.feature {
        Some(Feature::Pool(p)) => Some((site, p)),
        _ => None,
    })
}

fn matching(inputs: &Inputs, site: &Site, pool: &catalog::Pool) -> Result<usize, String> {
    let i = site.find(inputs)?;
    let f = &inputs.features[i];
    let Geometry::Area(p) = &f.geometry else { return Err("the pool is not an area".into()) };
    if !f.is("leisure", "swimming_pool") || f.is("indoor", "yes") || f.is("access", "private")
        || matches!(f.tag("location"), Some("roof" | "indoor" | "underground")) { return Err("not tagged as a public outdoor pool".into()); }
    if p.rings.len() != 1 { return Err("the pool has a hole".into()); }
    if !(0.88..1.12).contains(&(p.area() / pool.area)) { return Err(format!("the pool covers {:.0} m², not {}", p.area(), pool.area)); }
    let [lo, hi] = p.bounds();
    let away = lo.midpoint(hi).distance(site.centre(&inputs.frame));
    if away < 5. { Ok(i) } else { Err(format!("the pool is {away:.0} m away")) }
}

// The scan can mistake lamp heads or parasols for thin crowns. A
// surveyed garden plan replaces automatic planting only on its own apron.
fn clear_apron(props: &mut Vec<map_core::Prop>, apron: &Polygon) {
    use map_core::{Evidence, Model};
    props.retain(|p| p.evidence == Evidence::Mapped
        || !matches!(p.model, Model::TreeBroadleaf | Model::TreeConifer | Model::TreePalm | Model::Shrub)
        || !apron.contains(p.at));
}

impl Pools {
    /// Apply the summer layout before the normal covered-water filter.
    pub fn summer(inputs: &mut Inputs) {
        for (site, pool) in sites().filter(|(s, p)| p.seasonal_cover && s.nearby(&inputs.frame)) {
            if let Ok(i) = matching(inputs, site, pool) {
                inputs.features[i].tags.remove("covered");
            }
        }
    }

    pub fn place(inputs: &Inputs, environment: &mut Environment) -> Self {
        let mut found = vec![];
        for (site, pool) in sites().filter(|(s, _)| s.nearby(&inputs.frame)) {
            let Some(i) = keep(&inputs.frame, site, matching(inputs, site, pool), &mut environment.notes) else { continue };
            let Geometry::Area(p) = &inputs.features[i].geometry else { continue };
            // Only fit a whole outline. A lake containing the pool, or a cut
            // at the unit margin, must never acquire the pool's colour.
            let original = Shape::from(p.clone());
            let whole = environment.water.iter().position(|(s, _)| {
                s.0.len() == 1 && (s.area() - p.area()).abs() < 1. && original.minus(s).area() < 1.
            }).ok_or_else(|| "its water is covered, cut or part of a larger one".into());
            let Some(index) = keep(&inputs.frame, site, whole, &mut environment.notes) else { continue };
            let (basin, foot) = &environment.water[index];
            let (centre, d, _) = axes(&basin.0[0].rings[0]);
            let mut deck = original.buffer(pool.deck);
            if !pool.apron.is_empty() {
                let ring = catalog::apron(&pool.apron).into_iter().map(|p| centre + d * p.x + d.perp() * p.y).collect();
                let apron = Polygon::new(vec![ring]);
                if pool.replace_apron_vegetation { clear_apron(&mut environment.props, &apron); }
                deck = deck.or(&apron.into());
            }
            super::plant(&mut environment.props, &site.layout().planting, centre, d, *foot);
            found.push(Basin {
                course: pool.lanes.and_then(|l| Course::fit(&p.rings[0], l)),
                index, site, pool, shape: (!pool.shape.is_empty()).then(|| site.shape(&pool.shape)),
                deck: Layer::deck(deck, pool.deck_rgb, &basin.0[0].rings[0], *foot + pool.rim_height.unwrap_or(0.16), pool.deck_finish()),
            });
        }
        Self(found)
    }

    pub fn names(&self) -> impl Iterator<Item = &'static str> + '_ {
        self.0.iter().map(|b| b.site.poi.name.as_str())
    }

    pub fn tint(&self, index: usize) -> u32 {
        self.0.iter().find(|b| b.index == index).map_or(0, |b| b.pool.rgb)
    }

    pub fn water(&self, index: usize, out: &mut Builder, local: &Local, water: &Shape, level: f64) -> bool {
        let Some(b) = self.0.iter().find(|b| b.index == index) else { return false };
        let rgb = b.pool.rgb;
        out.begin(Run { rgb, pool_lanes: b.course.map_or(0, |c| c.lanes.count), ..Default::default() });
        for p in &water.0 {
            let (points, faces) = p.triangulate();
            for f in faces {
                out.mapped_fan(true, &f.map(|i| points[i as usize]), |p| Vertex {
                    at: local.at(p, level), uv: b.course.map_or([0; 2], |c| c.uv(p)),
                }, rgb);
            }
        }
        true
    }

    pub fn decks(&self, meshes: &mut Meshes, local: &Local, surface: &Surface, rest: &mut Shape) {
        for b in &self.0 {
            let surface_kind = match b.pool.deck_material() {
                Material::Gravel => Material::Gravel,
                _ => Material::Paving,
            };
            b.deck.draw(meshes, local, surface, rest, surface_kind);
        }
    }

    pub fn lamps(&self, local: &Local, environment: &Environment, out: &mut Vec<map_format::mesh::Copy>) {
        for b in &self.0 {
            if b.site.layout().lamp.is_empty() { continue; }
            let (basin, foot) = &environment.water[b.index];
            let (centre, along, _) = axes(&basin.0[0].rings[0]);
            super::fixtures(local, &b.site.layout().lamp, centre, along, *foot, out);
        }
    }

    pub fn draw(&self, meshes: &mut Meshes, local: &Local, environment: &Environment) {
        for b in &self.0 {
            let (basin, foot) = &environment.water[b.index];
            let ring = &basin.0[0].rings[0];
            let (centre, along, half) = axes(ring);
            let part = local.part(centre);
            let mut m = Model { meshes, local, centre, along, part, height: None, foot: *foot };
            m.furnish(b.site.pieces(), None, None);
            if !local.owns(centre) { continue; }
            let rim = b.pool.rim_height.unwrap_or(0.16);
            m.coping(basin, b.pool.rim_width.unwrap_or(0.55), rim);
            if let Some(shape) = &b.shape {
                let x = match shape.origin() { catalog::shape::Origin::Centre => 0., catalog::shape::Origin::End => -half.x };
                m.shape(shape, x);
            }
            if let Some(course) = b.course.filter(|_| part == 0) {
                m.along = course.along;
                m.centre = course.centre;
                m.lanes(course, rim);
            }
        }
    }
}

impl Model<'_> {
    fn coping(&mut self, basin: &Shape, width: f64, rim: f64) {
        let out = mesh(self.meshes, Concrete);
        out.part(self.part);
        out.edge();
        for p in basin.buffer(width).minus(basin).0 {
            let (points, faces) = p.triangulate();
            for f in faces {
                out.tinted_fan(true, &f.map(|i| points[i as usize]), |p| self.local.at(p, self.foot + rim), STONE.1);
            }
            for ring in p.rings {
                for (&a, &b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
                    out.edge();
                    super::super::wall(out, self.local, [a, b], [self.foot - 0.35; 2], [self.foot + rim; 2], STONE.1);
                }
            }
        }
    }

    fn lanes(&mut self, Course { lanes, half, width, .. }: Course, rim: f64) {
        let l = half.x;
        for i in 0..lanes.count {
            let y = (f64::from(i) + 0.5) * width - half.y;
            for end in [-1., 1.] {
                if lanes.blocks {
                    self.beam(STEEL, V::new(end * (l + 0.50), y, rim - 0.02), V::new(end * (l + 0.19), y, 0.78), 0.32, 0.18);
                    self.block(STEEL, [end * (l + 0.16), y, 0.77], [0.72, 0.62, 0.08]);
                }
            }
            if i == 0 || !lanes.ropes { continue; }
            let rope = y - width / 2.;
            let end = l - 0.19;
            let outer = (i == 1 || i + 1 == lanes.count) && lanes.outer_rgb != 0;
            let band = if lanes.band > 0. { lanes.band } else { 0.36 };
            let sections = (end / 0.36).round() as i32;
            // Slight drift between anchors. Both faces meeting at a
            // section share the same point, even at a change of colour.
            let along = |j: i32| f64::from(j) * end / f64::from(sections);
            let centre = |x: f64| {
                let phase = x * 1.7 + f64::from(i) * 4.1;
                let swell = (end - x.abs()).clamp(0., 1.);
                V::new(x, rope + swell * 0.023 * phase.sin(), 0.008 * swell * (phase * 2.3).cos())
            };
            for sign in [-1., 1.] {
                self.beam(STEEL, V::new(l * sign, rope, rim), centre(end * sign) + V::Z * 0.030, 0.016, 0.016);
            }
            for j in -sections..sections {
                let (a, b) = (along(j), along(j + 1));
                let x = (a + b) * 0.5;
                let rgb = if x.abs() > l - 5. { lanes.end_rgb } else if outer { lanes.outer_rgb }
                    else if (x / band).floor() as i32 % 2 == 0 { lanes.rope_rgb } else { 0xf1f1e4 };
                let profile = [(-0.053, -0.014), (-0.050, 0.033), (-0.023, 0.059), (0.023, 0.059), (0.050, 0.033), (0.053, -0.014)];
                let (a, b) = (centre(a), centre(b));
                for side in profile.windows(2) {
                    let at = |p, (y, z)| p + V::new(0., y, z);
                    self.face((Metal, rgb, Ribbed), [at(a, side[0]), at(b, side[0]), at(b, side[1]), at(a, side[1])]);
                }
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
    fn an_apron_keeps_mapped_trees_other_equipment_and_neighbouring_plants() {
        use map_core::{Evidence, Model, Prop};
        let apron = Polygon::rectangle([P::splat(-9.), P::splat(9.)]);
        let plant = |at, model, evidence| Prop {
            model, at, yaw: 0., height: 16., width: 2., crown: 0., foot: None, evidence,
        };
        let mut props = vec![
            plant(P::ZERO, Model::TreeConifer, Evidence::Measured),
            plant(P::X, Model::TreePalm, Evidence::Mapped),
            plant(P::Y, Model::Lamp, Evidence::Measured),
            plant(P::X * 10., Model::Shrub, Evidence::Inferred),
        ];
        clear_apron(&mut props, &apron);
        assert_eq!(props.iter().map(|p| p.model).collect::<Vec<_>>(), [Model::TreePalm, Model::Lamp, Model::Shrub]);
    }

    #[test]
    fn a_course_can_leave_clear_water_on_both_sides() {
        let pool = Polygon::rectangle([P::new(-25., -12.), P::new(25., 12.)]);
        let lanes = catalog::Lanes { count: 8, width: 2.5, ..Default::default() };
        let course = Course::fit(&pool.rings[0], lanes).unwrap();
        assert_eq!(course.half, P::new(25., 10.));
        assert!(course.uv(course.centre - course.along.perp() * 11.)[1] < 0);
        assert!(course.uv(course.centre + course.along.perp() * 11.)[1] > 8 * 512);
        assert!(Course::fit(&pool.rings[0], catalog::Lanes { count: 10, ..lanes }).is_none());
    }

    #[test]
    fn the_same_lanes_run_across_both_halves_of_a_tilted_pool() {
        let d = P::from_angle(0.59);
        let p = |x, y| P::new(33., -54.) + d * x + d.perp() * y;
        let ring = [p(-25., -10.), p(25., -10.), p(25., 10.), p(-25., 10.)];
        let course = Course::fit(&ring, catalog::Lanes { count: 8, ..Default::default() }).unwrap();
        assert_eq!(course.uv(ring[0]), [-8192, 0]);
        assert_eq!(course.uv(p(0., 1.25)), [0, 4 * 512 + 256]);
        assert_eq!(course.uv(ring[2]), [8192, 8 * 512]);
        assert!(Course::fit(&ring, catalog::Lanes { count: 4, ..Default::default() }).is_none());
    }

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
            let mut lamps = vec![];
            let mut render = |tile| {
                let bounds = frame.bounds(tile);
                let local = Local { tile, bounds, rim: bounds, base: 408., grain: [1.; 2] };
                let mut meshes = Meshes::new();
                pools.lamps(&local, &env, &mut lamps);
                pools.draw(&mut meshes, &local, &env);
                meshes.into_values().map(|out| {
                    let triangles = out.finish();
                    assert!(triangles.runs.iter().all(|r| r.part == local.part(centre)));
                    triangles.indices.len()
                }).sum::<usize>()
            };
            let detail: Vec<_> = frame.tile.descendants(16).map(&mut render).filter(|&n| n > 0).collect();
            assert_eq!(detail.len(), 1);
            let overview = render(frame.tile);
            assert!(overview > 0 && detail[0] >= overview);
            assert_eq!(lamps.len(), site.layout().lamp.len());
            assert!(lamps.iter().all(|l| l.at[..2].iter().all(|v| (0..=65536).contains(v)) && l.width == 700));
            if pool.lanes.is_some_and(|l| l.blocks) { assert!(detail[0] > overview); }
            env.water[0].0 = env.water[0].0.buffer(2.);
            assert_eq!(Pools::place(&inputs, &mut env).tint(0), 0);
        }
    }
}
