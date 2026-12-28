//! Authored structures are baked into ordinary map meshes. Resolve a site
//! once, before cutting tiles: several volumes can describe a single model.
use super::{frame, mesh, Local, Meshes, Surface};
use glam::DVec3 as V;
use map_core::{Building, Evidence, Frame, Id, Kind, Roof, Shape, P};
use map_format::{proto::{self, Material}, TileId, UNIT};
use catalog::{building::Anchor, poi::Feature, Site, LIBRARY};

mod catalog;
mod obj;
mod pools;
pub use catalog::digest;
pub use pools::Pools;

type Paint = (Material, u32, proto::Finish);

struct Placed {
    site: &'static Site,
    building: &'static catalog::Building,
    centre: P,
    first: usize,
    geometry: obj::Geometry,
}

impl Placed {
    fn foot(&self, surface: &Surface, buildings: &[Building]) -> f64 {
        match self.building.anchor.unwrap() {
            Anchor::Altitude(h) => h,
            Anchor::Canopy(_) | Anchor::GroundHeight(_) => buildings[self.first].polygon.rings[0].iter().map(|&p| surface.at(p)).fold(f64::INFINITY, f64::min),
        }
    }
}

pub struct Landmarks(Vec<Placed>);

fn buildings() -> impl Iterator<Item = (&'static Site, &'static catalog::Building)> {
    LIBRARY.sites.iter().filter_map(|site| match &site.poi.feature {
        Some(Feature::Building(b)) => Some((site, b)),
        _ => None,
    })
}

impl Landmarks {
    pub fn sources(units: &[TileId]) -> impl Iterator<Item = proto::Source> + '_ {
        LIBRARY.credits.iter().filter(|c| buildings().any(|(s, b)| b.credit == c.id
            && units.contains(&TileId::containing(s.poi.lat.to_radians(), s.poi.lon.to_radians(), UNIT))))
            .map(|c| proto::Source { id: c.id.clone(), version: c.version.clone(), credit: c.credit.clone(), url: c.url.clone(), license: c.license.clone() })
    }

    pub fn names(&self) -> impl Iterator<Item = &'static str> + '_ {
        self.0.iter().map(|l| l.site.poi.name.as_str())
    }

    pub fn place(frame: &Frame, volumes: &mut [Building]) -> Self {
        let mut placed = vec![];
        for (site, building) in buildings() {
            if !site.nearby(frame) { continue; }
            let centre = site.centre(frame);
            let Some(first) = volumes.iter().position(|b| b.id == site.parts[0]) else { continue };
            if !site.parts.iter().all(|p| volumes.iter().any(|b| b.id == *p)) { continue; }
            let geometry = obj::Geometry::read(site.data()).unwrap_or_else(|line| panic!("{}: invalid OBJ at line {line}", building.obj));
            let matches = |b: &Building| site.parts.contains(&b.id);
            let bounds = map_core::geom::bounds(volumes.iter().filter(|b| matches(b)).flat_map(|b| &b.polygon.rings[0]));
            if !geometry.fits(bounds.map(|p| p - centre)) { continue; }
            if let Some(Anchor::Canopy(c)) = building.anchor {
                if volumes.iter().filter(|b| matches(b)).count() != 1 { continue; }
                let b = &mut volumes[first];
                if b.usage != "roof" || b.polygon.rings.len() != 1 || b.polygon.centroid().distance(centre) > 5.
                    || !(c.min_area..c.max_area).contains(&b.polygon.area()) || b.polygon.rings[0].len() < c.min_vertices as usize { continue; }
                (b.height, b.min_height, b.wall_rgb, b.roof_rgb) = (c.height, c.clearance, c.wall_rgb, c.roof_rgb);
                b.height_evidence = Evidence::Measured;
                b.roof = Roof::Flat;
                b.roof_height = 0.;
                b.levels = 0;
            }
            if let Some(Anchor::GroundHeight(height)) = building.anchor {
                if volumes.iter().filter(|b| matches(b)).count() != 1 || volumes[first].min_height > 0. { continue; }
                let b = &mut volumes[first];
                b.height = height;
                b.height_evidence = Evidence::Procedural;
                b.roof = Roof::Flat;
                b.roof_height = 0.;
                b.levels = 0;
            }
            placed.push(Placed { site, building, centre, first, geometry });
        }
        Self(placed)
    }

    pub fn replaces(&self, b: &Building) -> bool {
        self.0.iter().any(|l| l.site.parts.contains(&b.id))
    }

    pub fn paving(&self, mut paved: Shape, buildings: &[Building]) -> Shape {
        for l in &self.0 {
            if l.building.paved {
                paved = paved.or(&buildings[l.first].polygon.clone().into());
            }
        }
        paved
    }

    // Unlike meshes, instances must live in the tile containing their foot.
    pub fn lamps(&self, local: &Local, surface: &Surface, buildings: &[Building]) -> Vec<map_format::mesh::Copy> {
        let mut copies = vec![];
        for l in &self.0 {
            if local.part(l.centre) != 0 || l.building.ceiling_lamp.is_empty() { continue; }
            let foot = l.foot(surface, buildings);
            for lamp in &l.building.ceiling_lamp {
                let at = l.centre + P::new(lamp.x, lamp.y);
                if !local.owns(at) { continue; }
                copies.push(map_format::mesh::Copy {
                    at: local.at(at, foot),
                    yaw: (lamp.degrees.to_radians() * 1000.).round() as i32,
                    height: (lamp.z * 1000.).round() as i32, width: 700, crown: 0,
                });
            }
        }
        copies
    }

    pub fn draw(&self, meshes: &mut Meshes, local: &Local, surface: &Surface, buildings: &[Building]) {
        for l in &self.0 {
            if !local.owns(l.centre) { continue; }
            let foot = l.foot(surface, buildings);
            let height = match l.building.anchor {
                Some(Anchor::GroundHeight(h)) => Some(h),
                _ => None,
            };
            l.geometry.draw(&mut Model { meshes, height, local, part: local.part(l.centre), centre: l.centre, along: P::X, foot });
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
    height: Option<f64>,
}

impl Model<'_> {
    fn shape(&mut self, shape: &catalog::Shape, x: f64) {
        for b in &shape.beam {
            if self.part != 0 && b.detail { continue; }
            let paint = (if b.metal { Material::Metal } else { Material::Concrete }, b.rgb, proto::Finish::Unspecified);
            let step = if b.step.is_empty() { V::ZERO } else { V::from_slice(&b.step) };
            for i in 0..b.copies.max(1) {
                let offset = V::X * x + step * f64::from(i);
                self.beam(paint, V::from_slice(&b.from) + offset, V::from_slice(&b.to) + offset, b.width, b.height);
            }
        }
    }

    /// Rectangular section, in any direction. The first two axes span
    /// the cross section, the third runs from end to end.
    fn beam(&mut self, finish: Paint, from: V, to: V, width: f64, height: f64) {
        let d = (to - from).normalize();
        let across = if d.z.abs() > 0.999 { V::X } else { V::Z.cross(d).normalize() };
        let u = across * (width / 2.);
        let v = d.cross(across) * (height / 2.);
        let side = [-u - v, u - v, u + v, -u + v];
        self.face(finish, side.map(|p| to + p));
        self.face(finish, [side[3], side[2], side[1], side[0]].map(|p| from + p));
        for i in 0..4 {
            let (a, b) = (side[i], side[(i + 1) % 4]);
            self.face(finish, [from + a, from + b, to + b, to + a]);
        }
    }

    fn block(&mut self, finish: Paint, middle: [f64; 3], [length, width, height]: [f64; 3]) {
        let p = V::from(middle);
        let r = V::X * (length / 2.);
        self.beam(finish, p - r, p + r, width, height);
    }

    fn at(&self, p: V) -> [i32; 3] {
        self.local.at(self.centre + self.along * p.x + self.along.perp() * p.y, self.foot + p.z)
    }

    fn face<const N: usize>(&mut self, (material, rgb, finish): Paint, points: [V; N]) {
        let v = points.map(|p| map_format::mesh::Vertex { at: self.at(p), uv: match (material, self.height) {
            (Material::Wall, Some(h)) => [(p.z * 100.).round() as i32, (h * 100.).round() as i32],
            _ => [0; 2],
        } });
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
        let [lo, hi] = obj::Geometry::read(site.data()).unwrap().bounds();
        let polygon = match &site.poi.feature {
            Some(Feature::Building(catalog::Building { anchor: Some(Anchor::Canopy(c)), .. })) => {
                // A synthetic footprint with the model's bounds and a valid area.
                let half = (hi - lo) / 2.;
                let n = c.min_vertices.max(4).next_multiple_of(4);
                let points = (0..n).map(|i| centre + P::from_angle(f64::from(i) * std::f64::consts::TAU / f64::from(n)) * half).collect();
                Polygon::new(vec![points])
            }
            _ => Polygon::rectangle([lo + centre, hi + centre]),
        };
        site.parts.iter().map(|p| Building { id: *p, polygon: polygon.clone(), usage: "roof".into(), ..house(Roof::Flat) }).collect()
    }

    #[test]
    fn every_model_has_one_owner_at_each_resolution() {
        let mut ids = BTreeSet::new();
        for (site, model) in buildings() {
            let (lat, lon) = (site.poi.lat, site.poi.lon);
            let frame = Frame::new(TileId::containing(lat.to_radians(), lon.to_radians(), UNIT));
            let ground = Ground::new(&frame, &Terrain::default());
            let surface = Surface { ground: &ground, stride: 1 };
            let centre = frame.project(lat, lon);
            let mut buildings = footprints(site, centre);
            for b in &buildings { assert!(ids.insert(b.id), "duplicate at {}", site.poi.name.as_str()); }
            let placed = Landmarks::place(&frame, &mut buildings);
            assert_eq!(placed.names().collect::<Vec<_>>(), [site.poi.name.as_str()]);
            assert!(buildings.iter().all(|b| placed.replaces(b)));
            assert!(!placed.replaces(&house(Roof::Flat)));
            let mut count = 0;
            let mut render = |tile| {
                let bounds = frame.bounds(tile);
                let local = Local { tile, bounds, rim: bounds, base: 0., grain: [1.; 2] };
                let mut meshes = Meshes::new();
                let lamps = placed.lamps(&local, &surface, &buildings);
                count += lamps.len();
                assert!(lamps.iter().all(|lamp| lamp.height >= 1800 && lamp.width > 0
                    && lamp.at[..2].iter().all(|&v| (0..=65536).contains(&v))));
                placed.draw(&mut meshes, &local, &surface, &buildings);
                meshes.into_values().map(|out| {
                    let triangles = out.finish();
                    assert!(triangles.runs.iter().all(|r| r.part == local.part(centre)));
                    triangles.indices.len()
                }).sum::<usize>()
            };
            let overview = render(frame.tile);
            let detail: Vec<_> = frame.tile.descendants(16).map(render).filter(|&n| n > 0).collect();
            assert_eq!(count, model.ceiling_lamp.len());
            assert_eq!(detail.len(), 1);
            assert!(overview > 0 && detail[0] >= overview);
            if matches!(model.anchor, Some(Anchor::Canopy(_))) {
                assert_eq!(buildings[0].height_evidence, Evidence::Measured);
                assert!(buildings[0].min_height > 4.);
            }
        }
    }

    #[test]
    fn a_partial_match_never_erases_the_original() {
        for (site, model) in buildings() {
            let (lat, lon) = (site.poi.lat, site.poi.lon);
            let frame = Frame::new(TileId::containing(lat.to_radians(), lon.to_radians(), UNIT));
            let centre = frame.project(lat, lon);
            let mut wrong = footprints(site, centre + P::splat(50.));
            assert!(Landmarks::place(&frame, &mut wrong).0.is_empty());
            let mut missing = footprints(site, centre);
            missing.last_mut().unwrap().id = Id::new(Kind::Survey, site.parts[0].number());
            assert!(Landmarks::place(&frame, &mut missing).0.is_empty());
            if matches!(model.anchor, Some(Anchor::Canopy(_))) {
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
        for name in ["ashlar", "glass", "marble", "frosted", "timber", "formwork", "lamp", "wall"] {
            text.push_str(&format!("usemtl {name}_abcded\nf 1 2 3\n"));
        }
        let tile = TileId::containing(0., 0., UNIT);
        let bounds = Frame::new(tile).bounds(tile);
        let local = Local { tile, bounds, rim: bounds, base: 0., grain: [1.; 2] };
        let mut meshes = Meshes::new();
        obj::Geometry::read(&text).unwrap().draw(&mut Model {
            meshes: &mut meshes, local: &local, part: 0, centre: P::ZERO, along: P::X, foot: 0., height: Some(3.),
        });
        let wall = meshes.remove(&(Material::Wall as i32)).unwrap().finish();
        assert_eq!(wall.runs.iter().map(|r| r.finish()).collect::<Vec<_>>(), [Ashlar, Glass, Marble, Frosted, Timber, BoardFormed, Luminaire, Unspecified]);
        assert_eq!(wall.vertices[2].uv, [100, 300]);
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
