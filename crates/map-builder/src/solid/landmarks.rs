//! Authored structures are baked into ordinary map meshes. Resolve a site
//! once, before cutting tiles: several volumes can describe a single model.
use super::{frame, mesh, Local, Meshes, Surface};
use glam::DVec3 as V;
use map_core::{Building, Evidence, Frame, Id, Kind, Roof, Shape, P};
use map_format::{proto::{self, Material}, TileId, UNIT};
use Part::{Relation, Way};

mod canopies;
mod obj;

type Paint = (Material, u32, proto::Finish);

#[derive(Clone, Copy)]
enum Part {
    Way(u64),
    Relation(u64),
}

impl Part {
    fn id(self) -> Id {
        match self {
            Way(n) => Id::new(Kind::OsmWay, n),
            Relation(n) => Id::new(Kind::OsmRelation, n),
        }
    }
}

enum Source {
    Pavilion,
    Terminal,
    Obj(&'static str, &'static Credit),
}

struct Credit {
    id: &'static str,
    version: &'static str,
    credit: &'static str,
    url: &'static str,
    license: &'static str,
}

struct Site {
    name: &'static str,
    origin: [f64; 3],
    parts: &'static [Part],
    paved: bool,
    source: Source,
}

include!("../../../../assets/landmarks/catalog.rs");

struct Placed {
    site: &'static Site,
    centre: P,
    first: usize,
    geometry: Option<obj::Geometry>,
}

pub struct Landmarks(Vec<Placed>);

impl Landmarks {
    /// Credit only providers represented in the region.
    pub fn sources(units: &[TileId]) -> impl Iterator<Item = proto::Source> + '_ {
        CATALOG.iter().filter_map(|s| {
            let Source::Obj(_, c) = s.source else { return None };
            let [lat, lon, _] = s.origin;
            units.contains(&TileId::containing(lat.to_radians(), lon.to_radians(), UNIT)).then(|| proto::Source {
                id: c.id.into(), version: c.version.into(), credit: c.credit.into(), url: c.url.into(), license: c.license.into(),
            })
        })
    }

    pub fn names(&self) -> impl Iterator<Item = &'static str> + '_ {
        self.0.iter().map(|l| l.site.name)
    }

    pub fn place(frame: &Frame, buildings: &mut [Building]) -> Self {
        let mut placed = vec![];
        for site in CATALOG {
            let [lat, lon, _] = site.origin;
            let centre = frame.project(lat, lon);
            if centre.abs().max_element() > frame.side / 2. + map_core::MARGIN { continue; }
            let Some(first) = buildings.iter().position(|b| b.id == site.parts[0].id()) else { continue };
            // Don't suppress any part if the others disappeared, moved
            // or were remapped. Keep all ordinary volumes in that case.
            if !site.parts.iter().all(|p| buildings.iter().any(|b| b.id == p.id())) { continue; }
            let matches = |b: &Building| site.parts.iter().any(|p| p.id() == b.id);
            let geometry = if let Source::Obj(data, _) = site.source {
                let model = obj::Geometry::read(data).unwrap_or_else(|line| panic!("{}: invalid OBJ at line {line}", site.name));
                let bounds = map_core::geom::bounds(buildings.iter().filter(|b| matches(b)).flat_map(|b| &b.polygon.rings[0]));
                if !model.fits(bounds.map(|p| p - centre)) { continue; }
                Some(model)
            } else {
                if buildings.iter().filter(|b| matches(b)).count() != 1 { continue; }
                let b = &mut buildings[first];
                if b.usage != "roof" || b.polygon.rings.len() != 1 || b.polygon.centroid().distance(centre) > 5. { continue; }
                let area = b.polygon.area();
                // Measured canopy elevations and clearance above the passage
                // from swissSURFACE3D. Retain the mapped outline at both LODs.
                (b.height, b.min_height, b.wall_rgb, b.roof_rgb) = match site.source {
                    Source::Pavilion if (120. ..180.).contains(&area) && b.polygon.rings[0].len() >= 12 => (5., 4.22, 0xc5a67b, 0x565558),
                    Source::Terminal if (1100. ..1400.).contains(&area) => (7.2, 4.95, 0xbec9c6, 0xdddcd1),
                    _ => continue,
                };
                b.height_evidence = Evidence::Measured;
                b.roof = Roof::Flat;
                b.roof_height = 0.;
                b.levels = 0;
                None
            };
            placed.push(Placed { site, centre, first, geometry });
        }
        Self(placed)
    }

    pub fn replaces(&self, b: &Building) -> bool {
        self.0.iter().any(|l| l.site.parts.iter().any(|p| b.id == p.id()))
    }

    pub fn paving(&self, mut paved: Shape, buildings: &[Building]) -> Shape {
        for l in &self.0 {
            if l.site.paved {
                paved = paved.or(&buildings[l.first].polygon.clone().into());
            }
        }
        paved
    }

    pub fn draw(&self, meshes: &mut Meshes, local: &Local, surface: &Surface, buildings: &[Building]) {
        for l in &self.0 {
            if !local.owns(l.centre) { continue; }
            let part = local.part(l.centre);
            if let Some(obj) = &l.geometry {
                obj.draw(&mut Model { meshes, local, part, centre: l.centre, along: P::X, foot: l.site.origin[2] });
                continue;
            }
            let b = &buildings[l.first];
            let ring = &b.polygon.rings[0];
            let (centre, d, half) = frame(ring);
            let along = if d.x < 0. { -d } else { d };
            let foot = ring.iter().map(|&p| surface.at(p)).fold(f64::INFINITY, f64::min);
            let mut m = Model { meshes, local, centre, along, foot, part };
            match l.site.source {
                Source::Pavilion => m.pavilion(b),
                Source::Terminal => m.terminal(b, half),
                Source::Obj(..) => unreachable!(),
            }
        }
    }
}

struct Model<'a> {
    meshes: &'a mut Meshes,
    local: &'a Local,
    part: u32,
    centre: P,
    along: P,
    foot: f64,
}

impl Model<'_> {
    fn at(&self, p: V) -> [i32; 3] {
        self.local.at(self.centre + self.along * p.x + self.along.perp() * p.y, self.foot + p.z)
    }

    fn face<const N: usize>(&mut self, (material, rgb, finish): Paint, points: [V; N]) {
        let v = points.map(|p| map_format::mesh::Vertex { at: self.at(p), uv: [0; 2] });
        let out = mesh(self.meshes, material);
        out.part(self.part);
        out.edge();
        for i in 1..N - 1 { out.finished([v[0], v[i], v[i + 1]], rgb, finish); }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use super::super::tests::house;
    use map_core::{Ground, Polygon, Terrain};
    use std::collections::BTreeSet;

    fn footprints(site: &Site, centre: P) -> Vec<Building> {
        let polygon = match site.source {
            Source::Pavilion => Polygon::new(vec![(0..24).map(|i| centre + P::from_angle(f64::from(i) * std::f64::consts::TAU / 24.) * P::new(8.5, 5.5)).collect()]),
            Source::Terminal => Polygon::rectangle([centre - P::new(34., 9.), centre + P::new(34., 9.)]),
            Source::Obj(s, _) => Polygon::rectangle(obj::Geometry::read(s).unwrap().bounds().map(|p| centre + p)),
        };
        site.parts.iter().map(|p| Building { id: p.id(), polygon: polygon.clone(), usage: "roof".into(), ..house(Roof::Flat) }).collect()
    }

    #[test]
    fn every_model_has_one_owner_at_each_resolution() {
        let mut ids = BTreeSet::new();
        for site in CATALOG {
            let [lat, lon, _] = site.origin;
            let frame = Frame::new(TileId::containing(lat.to_radians(), lon.to_radians(), UNIT));
            let ground = Ground::new(&frame, &Terrain::default());
            let surface = Surface { ground: &ground, stride: 1 };
            let centre = frame.project(lat, lon);
            let mut buildings = footprints(site, centre);
            for b in &buildings { assert!(ids.insert(b.id), "duplicate at {}", site.name); }
            let placed = Landmarks::place(&frame, &mut buildings);
            assert_eq!(placed.names().collect::<Vec<_>>(), [site.name]);
            assert!(buildings.iter().all(|b| placed.replaces(b)));
            assert!(!placed.replaces(&house(Roof::Flat)));
            let render = |tile| {
                let bounds = frame.bounds(tile);
                let local = Local { tile, bounds, rim: bounds, base: 0., grain: [1.; 2] };
                let mut meshes = Meshes::new();
                placed.draw(&mut meshes, &local, &surface, &buildings);
                meshes.into_values().map(|out| {
                    let triangles = out.finish();
                    assert!(triangles.runs.iter().all(|r| r.part == local.part(centre)));
                    triangles.indices.len()
                }).sum::<usize>()
            };
            let overview = render(frame.tile);
            let detail: Vec<_> = frame.tile.descendants(16).map(render).filter(|&n| n > 0).collect();
            assert_eq!(detail.len(), 1);
            assert!(overview > 0 && detail[0] >= overview);
            if matches!(site.source, Source::Pavilion | Source::Terminal) {
                assert_eq!(buildings[0].height_evidence, Evidence::Measured);
                assert!(buildings[0].min_height > 4.);
            }
        }
    }

    #[test]
    fn a_partial_match_never_erases_the_original() {
        for site in CATALOG {
            let [lat, lon, _] = site.origin;
            let frame = Frame::new(TileId::containing(lat.to_radians(), lon.to_radians(), UNIT));
            let centre = frame.project(lat, lon);
            let mut wrong = footprints(site, centre + P::splat(50.));
            assert!(Landmarks::place(&frame, &mut wrong).0.is_empty());
            let mut missing = footprints(site, centre);
            missing.last_mut().unwrap().id = Id::new(Kind::Survey, site.parts[0].id().number());
            assert!(Landmarks::place(&frame, &mut missing).0.is_empty());
            if matches!(site.source, Source::Pavilion | Source::Terminal) {
                let mut shop = footprints(site, centre);
                shop[0].usage = "retail".into();
                assert!(Landmarks::place(&frame, &mut shop).0.is_empty());
            }
        }
    }

    #[test]
    fn adjoining_faces_with_one_tint_keep_their_own_finishes() {
        use proto::Finish::*;
        let mut text = String::from("v 0 0 0\nv 1 0 0\nv 1 0 1\n");
        for name in ["ashlar", "glass", "marble", "frosted", "wall"] {
            text.push_str(&format!("usemtl {name}_abcded\nf 1 2 3\n"));
        }
        let tile = TileId::containing(0., 0., UNIT);
        let bounds = Frame::new(tile).bounds(tile);
        let local = Local { tile, bounds, rim: bounds, base: 0., grain: [1.; 2] };
        let mut meshes = Meshes::new();
        obj::Geometry::read(&text).unwrap().draw(&mut Model {
            meshes: &mut meshes, local: &local, part: 0, centre: P::ZERO, along: P::X, foot: 0.,
        });
        let wall = meshes.remove(&(Material::Wall as i32)).unwrap().finish();
        assert_eq!(wall.runs.iter().map(|r| r.finish()).collect::<Vec<_>>(), [Ashlar, Glass, Marble, Frosted, Unspecified]);
        assert!(wall.runs.iter().all(|r| r.vertices == 3 && r.rgb == 0xabcded));
    }

    #[test]
    fn invalid_models_are_rejected_at_the_offending_line() {
        for text in ["v NaN 0 1", "v 0 1 500", "usemtl fabric_ffffff", "f 1 2 3", "unsupported"] {
            assert_eq!(obj::Geometry::read(text).err(), Some(1));
        }
        let model = "v 0 0 0\nv 1 0 0\nv 1 0 1\nusemtl metal_333333\n";
        for face in ["f 0 1 2", "f 1 2 4", "f 1 2 2", "f 1 2 3 4"] {
            assert_eq!(obj::Geometry::read(&format!("{model}{face}")).err(), Some(5));
        }
    }
}
