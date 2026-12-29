//! Authored structures are baked into ordinary map meshes. Resolve a site
//! once, before cutting tiles: several volumes can describe a single model.
use super::{mesh, Local, Meshes, Surface};
use glam::DVec3 as V;
use map_core::{Building, Evidence, Frame, Id, Kind, Note, Roof, Shape, P};
use map_format::{proto::{self, Material}, TileId, UNIT};
use catalog::{building::Anchor, poi::Feature, Site, LIBRARY};

mod catalog;
mod obj;
mod ground;
mod pools;
pub use catalog::digest;
pub use ground::{Grounds, Pitches};
pub use pools::Pools;

/// Marks the notes on catalogue entries that were left out.
pub const STAGE: &str = "landmark";

/// Keeps what fits. An entry that doesn't leaves the ordinary map in place,
/// which looks like any other street, so say which one it was and why. Only
/// the unit with its anchor does: the neighbours may lack some of its parts.
fn keep<T>(frame: &Frame, site: &Site, fitted: Result<T, String>, notes: &mut Vec<Note>) -> Option<T> {
    fitted.map_err(|why| {
        let at = site.centre(frame);
        if frame.fraction(at).iter().all(|v| (0. ..1.).contains(v)) {
            notes.push(Note { at, stage: STAGE, text: format!("{} not placed: {why}", site.poi.name) });
        }
    }).ok()
}

type Copies = std::collections::BTreeMap<i32, Vec<map_format::mesh::Copy>>;
type Paint = (Material, u32, proto::Finish);

fn axes(ring: &[P]) -> (P, P, P) {
    let (centre, axis, half) = map_core::geom::oriented_box(ring);
    (centre, if axis.y < 0. { -axis } else { axis }, half)
}

struct Placed {
    site: &'static Site,
    building: &'static catalog::Building,
    centre: P,
    first: usize,
    geometry: obj::Geometry,
    walks: Vec<ground::Layer>,
    sidewalk: Shape,
}

impl Placed {
    fn fit(frame: &Frame, volumes: &mut [Building], site: &'static Site, building: &'static catalog::Building) -> Result<Self, String> {
        let centre = site.centre(frame);
        if let Some(lost) = site.parts.iter().find(|p| !volumes.iter().any(|b| b.id == **p)) {
            return Err(format!("no building stands at {}", lost.describe()));
        }
        let matches = |b: &Building| site.parts.contains(&b.id);
        let first = volumes.iter().position(|b| b.id == site.parts[0]).unwrap();
        let count = volumes.iter().filter(|b| matches(b)).count();
        let geometry = obj::Geometry::read(site.data()).unwrap_or_else(|line| panic!("{}: invalid OBJ at line {line}", building.obj));
        let bounds = map_core::geom::bounds(volumes.iter().filter(|b| matches(b)).flat_map(|b| &b.polygon.rings[0]));
        geometry.fits(bounds.map(|p| p - centre))?;
        // Both kinds below set the height of a single volume.
        let single = || if count == 1 { Ok(()) } else { Err(format!("{} is in {count} volumes, cut by a road or mapped in parts", site.parts[0].describe())) };
        if let Some(Anchor::Canopy(c)) = building.anchor {
            single()?;
            let b = &mut volumes[first];
            let (area, corners) = (b.polygon.area(), b.polygon.rings[0].len());
            if b.usage != "roof" { return Err(format!("a canopy needs building=roof, not {}", b.usage)); }
            if b.polygon.rings.len() != 1 { return Err("the canopy has a hole".into()); }
            if b.polygon.centroid().distance(centre) > 5. { return Err(format!("the canopy is {:.0} m away", b.polygon.centroid().distance(centre))); }
            if !(c.min_area..c.max_area).contains(&area) { return Err(format!("the canopy covers {area:.0} m², not {} to {}", c.min_area, c.max_area)); }
            if corners < c.min_vertices as usize { return Err(format!("the canopy has {corners} corners, fewer than {}", c.min_vertices)); }
            (b.height, b.min_height, b.wall_rgb, b.roof_rgb) = (c.height, c.clearance, c.wall_rgb, c.roof_rgb);
            b.height_evidence = Evidence::Measured;
            b.roof = Roof::Flat;
            b.roof_height = 0.;
            b.levels = 0;
        }
        if let Some(Anchor::GroundHeight(height)) = building.anchor {
            single()?;
            let b = &mut volumes[first];
            // A canopy stands on the ground too, but stays open below: as a
            // solid block the streets through it would cut it up.
            if b.min_height > 0. && b.usage != "roof" { return Err(format!("ground_height needs a building on the ground, but this one starts at {:.1} m", b.min_height)); }
            b.min_height = b.min_height.min(height - 0.2).max(0.);
            b.height = height;
            b.height_evidence = Evidence::Procedural;
            b.roof = Roof::Flat;
            b.roof_height = 0.;
            b.levels = 0;
        }
        let mut sidewalk = Shape::default();
        let mut walks = vec![];
        for walk in &site.layout().walk {
            let (path, _) = walk.path(centre);
            if let Some(rgb) = walk.rgb {
                walks.push(ground::Layer::plain(path, rgb));
            } else {
                sidewalk = sidewalk.or(&path);
            }
        }
        Ok(Self { site, building, centre, first, geometry, walks, sidewalk })
    }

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

// Use the renderer’s instanced foliage and its levels of detail. A trunk
// that was already picked up by the survey takes precedence.
fn plant(props: &mut Vec<map_core::Prop>, plants: &[catalog::Planting], centre: P, along: P, foot: f64) {
    use map_core::{Model, Prop};
    for group in plants {
        for pos in &group.at {
            let at = centre + along * pos.x + along.perp() * pos.y;
            if props.iter().any(|p| matches!(p.model, Model::TreeBroadleaf | Model::TreeConifer | Model::TreePalm)
                && p.at.distance_squared(at) < 1.) { continue; }
            let scale = pos.scale.unwrap_or(1.);
            props.push(Prop { model: group.model(), at, yaw: -along.to_angle() - pos.degrees.to_radians(),
                height: group.height * scale, width: group.width * scale, crown: 0., foot: Some(foot + pos.z), evidence: Evidence::Inferred });
        }
    }
}

// Unlike meshes, lamp instances must live in the tile containing their foot.
fn fixtures(local: &Local, lamps: &[catalog::CeilingLamp], centre: P, along: P, foot: f64, out: &mut Vec<map_format::mesh::Copy>) {
    if local.part(centre) != 0 { return; }
    for lamp in lamps {
        let at = centre + along * lamp.x + along.perp() * lamp.y;
        if !local.owns(at) { continue; }
        out.push(map_format::mesh::Copy {
            at: local.at(at, foot),
            yaw: ((lamp.degrees.to_radians() - along.to_angle()) * 1000.).round() as i32,
            height: (lamp.z * 1000.).round() as i32, width: 700, crown: 0,
        });
    }
}

impl Landmarks {
    /// A surface placement samples the receiving unit's mesh. Retain its
    /// parent for the usual footprint checks even on the far side of a seam.
    pub fn anchors(frame: &Frame) -> Vec<Id> {
        buildings().filter(|(site, _)| {
            if !site.nearby(frame) { return false; }
            let centre = site.centre(frame);
            site.groups().iter().filter(|g| g.surface != 0).flat_map(|g| &g.at)
                .any(|at| (centre + P::new(at.x, at.y)).abs().max_element() <= frame.side / 2.)
        }).flat_map(|(site, _)| site.parts.iter().copied()).collect()
    }

    pub fn sources(units: &[TileId]) -> impl Iterator<Item = proto::Source> + '_ {
        LIBRARY.credits.iter().filter(|c| buildings().any(|(s, b)| b.credit == c.id
            && units.contains(&TileId::containing(s.poi.lat.to_radians(), s.poi.lon.to_radians(), UNIT))))
            .map(|c| proto::Source { id: c.id.clone(), version: c.version.clone(), credit: c.credit.clone(), url: c.url.clone(), license: c.license.clone() })
    }

    pub fn plant(&self, surface: &Surface, environment: &mut map_core::Environment) {
        for l in &self.0 {
            if l.site.layout().planting.is_empty() { continue; }
            let foot = l.foot(surface, &environment.buildings);
            plant(&mut environment.props, &l.site.layout().planting, l.centre, P::X, foot);
        }
    }

    pub fn names(&self) -> impl Iterator<Item = &'static str> + '_ {
        self.0.iter().map(|l| l.site.poi.name.as_str())
    }

    pub fn place(frame: &Frame, volumes: &mut [Building], notes: &mut Vec<Note>) -> Self {
        Self(buildings().filter(|(site, _)| site.nearby(frame))
            .filter_map(|(site, building)| keep(frame, site, Placed::fit(frame, volumes, site, building), notes)).collect())
    }

    pub fn replaces(&self, b: &Building) -> bool {
        self.0.iter().any(|l| l.site.parts.contains(&b.id))
    }

    pub fn walks(&self, meshes: &mut Meshes, local: &Local, surface: &Surface, rest: &mut Shape) {
        for walk in self.0.iter().flat_map(|l| &l.walks) {
            walk.draw(meshes, local, surface, rest, Material::Paving);
        }
    }

    pub fn paving(&self, mut paved: Shape, buildings: &[Building]) -> Shape {
        for l in &self.0 {
            if !l.sidewalk.is_empty() { paved = paved.or(&l.sidewalk); }
            if l.building.paved {
                paved = paved.or(&buildings[l.first].polygon.clone().into());
            }
        }
        paved
    }

    pub fn lamps(&self, local: &Local, surface: &Surface, buildings: &[Building]) -> Vec<map_format::mesh::Copy> {
        let mut copies = vec![];
        for l in &self.0 {
            if l.site.layout().lamp.is_empty() { continue; }
            fixtures(local, &l.site.layout().lamp, l.centre, P::X, l.foot(surface, buildings), &mut copies);
        }
        copies
    }

    pub fn draw(&self, meshes: &mut Meshes, local: &Local, surface: &Surface, buildings: &[Building]) {
        for l in &self.0 {
            if !local.owns(l.centre) && !l.site.groups().iter().any(|g| g.surface != 0) { continue; }
            let foot = l.foot(surface, buildings);
            let height = match l.building.anchor {
                Some(Anchor::GroundHeight(h)) => Some(h),
                _ => None,
            };
            let mut model = Model { meshes, height, local, part: local.part(l.centre), centre: l.centre, along: P::X, foot };
            if local.owns(l.centre) { l.geometry.draw(&mut model); }
            model.furnish(l.site.pieces(), None, None);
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
    fn furnish(&mut self, pieces: &[catalog::Piece<'_>], area: Option<&map_core::Polygon>, mut copies: Option<&mut Copies>) {
        for catalog::Piece { group, asset } in pieces {
            let grounded = group.surface() != Material::Unspecified;
            if !grounded && !self.local.owns(self.centre) { continue; }
            for at in &group.at {
                let centre = self.centre + self.along * at.x + self.along.perp() * at.y;
                let (foot, part) = if grounded {
                    if !self.local.owns(centre) || area.is_some_and(|a| !a.contains(centre)) { continue; }
                    let Some(foot) = self.meshes.get(&group.surface).and_then(|m| m.height_at(self.local, centre)) else { continue };
                    (foot, self.local.part(centre))
                } else { (self.foot, self.part) };
                let along = self.along.rotate(P::from_angle(at.degrees.to_radians()));
                let scale = at.scale.unwrap_or(1.);
                match asset {
                    catalog::Asset::Mesh(model) => model.draw_scaled(&mut Model {
                        meshes: self.meshes, local: self.local, centre, along, height: None, foot: foot + at.z, part,
                    }, scale),
                    catalog::Asset::Fixture(f) => {
                        let out = copies.as_deref_mut().expect("fixture outside a surface layout");
                        out.entry(f.model).or_default().push(map_format::mesh::Copy {
                            at: self.local.at(centre, foot + at.z), yaw: (-along.to_angle() * 1000.).round() as i32,
                            height: (f.height * scale * 1000.).round() as i32,
                            width: (f.width * scale * 1000.).round() as i32, crown: 0,
                        });
                    }
                }
            }
        }
    }

    fn shape(&mut self, shape: &catalog::Shape, x: f64) {
        if self.part == 0 {
            for net in &shape.net {
                let mut along = 0.;
                for p in net.knot.windows(2) {
                    let next = along + (p[0].x - p[1].x).hypot(p[0].y - p[1].y);
                    let corner = |i: usize, d, z| (self.at(V::new(p[i].x + x, p[i].y, z)), P::new(d, z) / net.pitch);
                    let span = [corner(0, along, p[0].bottom), corner(1, next, p[1].bottom),
                        corner(1, next, p[1].top), corner(0, along, p[0].top)];
                    mesh(self.meshes, Material::Translucent).net(span, net.rgb);
                    along = next;
                }
            }
        }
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

    fn face<const N: usize>(&mut self, paint: Paint, points: [V; N]) {
        self.facet(paint, points, false, [[0; 2]; N]);
    }

    fn facet<const N: usize>(&mut self, (material, rgb, finish): Paint, points: [V; N], connected: bool, texture: [[i32; 2]; N]) {
        let v = std::array::from_fn::<_, N, _>(|i| {
            let p = points[i];
            let uv = match (material, self.height) {
                (Material::Metal, _) if matches!(finish, proto::Finish::Tread | proto::Finish::Ribbed) => [p.x, p.y].map(|a| (a * 256.).round() as i32),
                (Material::Wall, _) if finish == proto::Finish::Showcase => texture[i],
                (Material::Wall, _) if finish == proto::Finish::Riprap => [(p.z * 100.).round() as i32, 1],
                (Material::Wall, Some(h)) => [(p.z * 100.).round() as i32, (h * 100.).round() as i32],
                _ => [0; 2],
            };
            map_format::mesh::Vertex { at: self.at(p), uv }
        });
        let out = mesh(self.meshes, material);
        out.part(self.part);
        if !connected { out.edge(); }
        for i in 1..N - 1 { out.finished([v[0], v[i], v[i + 1]], rgb, finish); }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use super::super::tests::house;
    use map_core::{Ground, Polygon, Terrain};
    use std::collections::BTreeSet;

    #[test]
    fn a_floating_prop_belongs_to_its_water_tile_and_follows_the_waterline() {
        let tile = map_core::fixture::town().frame.tile;
        let area = Polygon::rectangle([P::splat(-6.), P::splat(6.)]);
        let surface = Material::Water as i32;
        let group = catalog::Instances {
            surface,
            // The second point is on dry land and the third is beyond the site.
            at: [(3., 0.), (3., 5.), (8., -4.)].map(|(x, y)| catalog::Placement { x, y, z: 0.25, ..Default::default() }).into(),
            ..Default::default()
        };
        let model = obj::Geometry::read("v 0 0 0\nv 1 0 0\nv 0 1 0\nusemtl wall_ffffff\nf 1 2 3").unwrap();
        let boat = catalog::Piece { group: &group, asset: catalog::Asset::Mesh(model) };
        for west in [-20., 0.] {
            let bounds = [P::new(west, -10.), P::new(west + 20., 10.)];
            let local = Local { tile, bounds, rim: bounds, base: 400., grain: [1.; 2] };
            let mut meshes = Meshes::new();
            // Let the water overlap the tile edge. The site origin lies in the western tile.
            let water = [P::new(-15., -8.), P::new(15., -8.), P::new(0., 4.)];
            mesh(&mut meshes, Material::Water).face(water.map(|p| local.at(p, 405.5)), 0);
            Model { meshes: &mut meshes, local: &local, part: 0, centre: -P::X, along: P::X, foot: 420., height: None }
                .furnish(std::slice::from_ref(&boat), Some(&area), None);
            let wall = meshes.remove(&(Material::Wall as i32)).unwrap_or_default().finish();
            assert_eq!(wall.indices.len(), if west < 0. { 0 } else { 3 });
            assert!(wall.vertices.iter().all(|v| v.at[2] == 5750));
        }
    }

    #[test]
    fn a_light_and_its_plinth_share_the_finished_pavement() {
        use catalog::{Asset, Fixture, Instances, Piece, Placement};
        let tile = map_core::fixture::town().frame.tile;
        let bounds = [P::splat(-10.), P::splat(10.)];
        let local = Local { tile, bounds, rim: bounds, base: 400., grain: [1.; 2] };
        let mut meshes = Meshes::new();
        let slab = [P::new(-6., -5.), P::new(6., -5.), P::new(0., 6.)];
        mesh(&mut meshes, Material::Paving).face(slab.map(|p| local.at(p, 402.25)), 0);
        let group = Instances {
            surface: Material::Paving as i32,
            // Only the first of the two positions has paving beneath it.
            at: [0., 8.].map(|x| Placement { x, degrees: 90., scale: Some(0.75), ..Default::default() }).into(),
            ..Default::default()
        };
        let lamp = Fixture { model: proto::Model::Lantern as i32, height: 4., width: 0.48 };
        let plinth = obj::Geometry::read("v 0 0 0\nv 1 0 0\nv 0 1 0\nusemtl wall_eeeeee\nf 1 2 3").unwrap();
        let pieces = [Piece { group: &group, asset: Asset::Fixture(&lamp) }, Piece { group: &group, asset: Asset::Mesh(plinth) }];
        let mut copies = Copies::new();
        Model { meshes: &mut meshes, local: &local, part: 0, centre: P::ZERO, along: P::X, foot: 410., height: None }
            .furnish(&pieces, None, Some(&mut copies));
        assert_eq!(copies[&lamp.model], [map_format::mesh::Copy {
            at: local.at(P::ZERO, 402.25), yaw: -1571, height: 3000, width: 360, crown: 0,
        }]);
        let top = meshes.remove(&(Material::Wall as i32)).unwrap().finish();
        assert_eq!(top.indices.len(), 3);
        assert!(top.vertices.iter().all(|v| v.at[2] == 2250));
    }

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
            // Each unit that samples a surface must be able to fit the
            // parent before it can draw the object, including remote parts.
            for at in site.groups().iter().filter(|g| g.surface != 0).flat_map(|g| &g.at) {
                let (lat, lon) = frame.unproject(centre + P::new(at.x, at.y));
                let owner = Frame::new(TileId::containing(lat.to_radians(), lon.to_radians(), UNIT));
                let anchors = Landmarks::anchors(&owner);
                assert!(site.parts.iter().all(|id| anchors.contains(id)), "missing anchor for {}", site.poi.name);
            }
            let mut buildings = footprints(site, centre);
            for b in &buildings { assert!(ids.insert(b.id), "duplicate at {}", site.poi.name.as_str()); }
            let placed = Landmarks::place(&frame, &mut buildings, &mut vec![]);
            assert_eq!(placed.names().collect::<Vec<_>>(), [site.poi.name.as_str()]);
            assert!(buildings.iter().all(|b| placed.replaces(b)));
            assert!(!placed.replaces(&house(Roof::Flat)));
            let paving = placed.paving(Shape::default(), &buildings);
            let coloured = site.layout().walk.iter().filter(|w| w.rgb.is_some()).count();
            assert_eq!(placed.0[0].walks.len(), coloured);
            for w in site.layout().walk.iter().filter(|w| w.rgb.is_none()) {
                let a = P::from_slice(&w.xy[..2]);
                let b = P::from_slice(&w.xy[2..]);
                assert!(paving.contains(centre + a.midpoint(b)));
            }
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
            assert_eq!(count, site.layout().lamp.len());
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
            // Each says which one is left out, and why.
            let refused = |mut volumes: Vec<Building>, why: &str| {
                let mut notes = vec![];
                assert!(Landmarks::place(&frame, &mut volumes, &mut notes).0.is_empty());
                let text = &notes.iter().find(|n| n.text.starts_with(&site.poi.name)).unwrap_or_else(|| panic!("nothing on {}", site.poi.name)).text;
                assert!(text.contains(why), "{text}");
            };
            refused(footprints(site, centre + P::splat(50.)), "the mapped outline in the");
            let mut missing = footprints(site, centre);
            missing.last_mut().unwrap().id = Id::new(Kind::Survey, site.parts[0].number());
            refused(missing, &format!("no building stands at {}", site.parts.last().unwrap().describe()));
            if matches!(model.anchor, Some(Anchor::Canopy(_))) {
                let mut shop = footprints(site, centre);
                shop[0].usage = "retail".into();
                refused(shop, "not retail");
            }
            if !matches!(model.anchor, Some(Anchor::Altitude(_))) {
                let mut cut = footprints(site, centre);
                cut.push(cut[0].clone());
                refused(cut, "in 2 volumes");
            }
        }
    }

    #[test]
    fn a_neighbouring_unit_leaves_the_report_to_the_owner() {
        let (site, _) = buildings().next().unwrap();
        let tile = TileId::containing(site.poi.lat.to_radians(), site.poi.lon.to_radians(), UNIT);
        for (x, reports) in [(tile.x, 1), (tile.x + 1, 0)] {
            let mut notes = vec![];
            assert!(keep::<()>(&Frame::new(TileId { x, ..tile }), site, Err("gone".into()), &mut notes).is_none());
            assert_eq!(notes.len(), reports);
        }
    }

    #[test]
    fn a_canopy_above_a_street_can_take_its_height_from_the_ground() {
        let (site, height) = buildings().find_map(|(s, b)| match b.anchor {
            Some(Anchor::GroundHeight(h)) if s.parts.len() == 1 => Some((s, h)),
            _ => None,
        }).unwrap();
        let frame = Frame::new(TileId::containing(site.poi.lat.to_radians(), site.poi.lon.to_radians(), UNIT));
        let volumes = |usage: &str, min_height| {
            let mut v = footprints(site, site.centre(&frame));
            (v[0].usage, v[0].min_height) = (usage.into(), min_height);
            v
        };
        for (clear, left) in [(1.5, 1.5), (height + 3., height - 0.2)] {
            let mut roof = volumes("roof", clear);
            assert_eq!(Landmarks::place(&frame, &mut roof, &mut vec![]).names().next(), Some(site.poi.name.as_str()));
            // The street below stays open on the semantic map.
            assert_eq!((roof[0].height, roof[0].min_height), (height, left));
        }
        let mut notes = vec![];
        assert!(!Landmarks::place(&frame, &mut volumes("office", 3.), &mut notes).names().any(|n| n == site.poi.name));
        assert!(notes.iter().any(|n| n.text.contains("starts at 3.0 m")));
    }

    #[test]
    fn planting_follows_the_site_frame_and_preserves_existing_trunks() {
        let mut props = vec![];
        let mut plants = [catalog::Planting {
            model: proto::Model::TreeBroadleaf as i32, height: 7., width: 4.,
            at: vec![catalog::Placement { x: 2., y: -3., z: 1., degrees: 0., scale: Some(1.5) }],
        }];
        plant(&mut props, &plants, P::ZERO, P::Y, 400.);
        plants[0].model = proto::Model::TreePalm as i32;
        plant(&mut props, &plants, P::new(0., 0.6), P::Y, 400.);
        assert_eq!(props.len(), 1);
        let p = &props[0];
        assert_eq!(p.model, proto::Model::TreeBroadleaf);
        assert_eq!((p.at, p.height, p.width, p.foot), (P::new(3., 2.), 10.5, 6., Some(401.)));
    }

    #[test]
    fn adjoining_faces_with_one_tint_keep_their_own_finishes() {
        use proto::Finish::*;
        let mut text = String::from("v 0 0 0\nv 1 0 0\nv 1 0 1\n");
        for name in ["ashlar", "glass", "marble", "frosted", "timber", "boards", "fabric", "formwork", "lamp", "backlit", "wall"] {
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
        assert_eq!(wall.runs.iter().map(|r| r.finish()).collect::<Vec<_>>(),
            [Ashlar, Glass, Marble, Frosted, Timber, VerticalTimber, Fabric, BoardFormed, Luminaire, Backlit, Unspecified]);
        assert_eq!(wall.vertices[2].uv, [100, 300]);
        assert!(wall.runs.iter().all(|r| r.vertices == 3 && r.rgb == 0xabcded));
    }

    #[test]
    fn only_smooth_patches_of_the_same_material_share_normals() {
        let text = "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 1 1 1\nusemtl stone_929292\ns 1\nf 1 2 3\nf 2 4 3\nusemtl stone_332211\nf 1 2 3\ns off\nf 2 4 3";
        let tile = TileId::containing(0., 0., UNIT);
        let bounds = Frame::new(tile).bounds(tile);
        let local = Local { tile, bounds, rim: bounds, base: 0., grain: [1.; 2] };
        let mut meshes = Meshes::new();
        obj::Geometry::read(text).unwrap().draw(&mut Model {
            meshes: &mut meshes, local: &local, part: 0, centre: P::ZERO, along: P::X, foot: 0., height: None,
        });
        let stone = meshes.remove(&(Material::Concrete as i32)).unwrap().finish();
        assert_eq!(stone.runs.iter().map(|r| r.vertices).collect::<Vec<_>>(), [4, 6]);
    }

    #[test]
    fn invalid_models_are_rejected_at_the_offending_line() {
        for text in ["v NaN 0 1", "v 0 1 500", "usemtl unknown_ffffff", "usemtl fabric_fff", "f 1 2 3", "unsupported"] {
            assert_eq!(obj::Geometry::read(text).err(), Some(1));
        }
        let model = "v 0 0 0\nv 1 0 0\nv 1 0 1\nusemtl metal_333333\n";
        for face in ["f 0 1 2", "f 1 2 4", "f 1 2 2", "f 1 2 3 4"] {
            assert_eq!(obj::Geometry::read(&format!("{model}{face}")).err(), Some(5));
        }
    }
}
