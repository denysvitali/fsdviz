//! Cut the paint, paths and surrounds of a site into the existing
//! terrain, so there are neither floating lines nor coplanar decals.
use super::{axes, catalog, keep, mesh, Feature, Local, Material, Meshes, Model, Site, Surface, LIBRARY};
use crate::drape::cells;
use crate::solid::{Around, Shopfront};
use map_core::{geom::overlaps, Geometry, Inputs, Note, Polygon, Shape, P};
use map_format::{mesh::Vertex, proto::Finish};

/// Local changes to pavement and furniture attached to an existing
/// mapped point, enclosure or street.
pub struct Grounds(Vec<Setting>);

enum Scope {
    Node(P),
    Area(Polygon),
    Promenade(&'static catalog::Promenade, Vec<(Shape, P)>),
}

impl catalog::Walk {
    pub(super) fn path(&self, centre: P) -> (Shape, P) {
        let line: Vec<_> = self.xy.chunks_exact(2).map(|xy| centre + P::from_slice(xy)).collect();
        let along = (line[1] - line[0]).normalize_or(P::X);
        (map_core::geom::stroke(&line, self.width, map_core::geom::Cap::Butt), along)
    }
}

impl catalog::Shopfront {
    fn join(&self, centre: P, paths: &mut [(Shape, P)], paved: &mut Shape, around: &mut Around) {
        let id = map_core::Id::new(map_core::Kind::OsmWay, self.way);
        let Some(b) = around.buildings.iter().find(|b| b.id == id && b.min_height <= 0. && b.levels > 0) else { return };
        let points = catalog::apron(&self.apron).into_iter().map(|p| p + centre).collect();
        let front = Shopfront { apron: Polygon::new(vec![points]), upper: self.upper(), wall_rgb: self.wall_rgb };
        let Some(face) = b.polygon.rings.first() else { return };
        if !face.iter().zip(face.iter().cycle().skip(1)).any(|(&a, &c)| front.faces(a, c)) { return; }
        let patch = Shape::from(front.apron.clone());
        let Some((walk, _)) = paths.iter_mut().find(|(s, _)| s.and(&patch).and(paved).area() >= 1.) else { return };
        *walk = walk.or(&patch);
        *paved = paved.or(&patch);
        around.frontages.insert(id, front);
    }
}

struct Setting {
    site: &'static catalog::Site,
    scope: Scope,
    centre: P,
    furniture: Vec<(map_core::Model, super::obj::Geometry)>,
}

impl Setting {
    fn fit(inputs: &Inputs, site: &'static Site) -> Result<Self, String> {
        let f = &inputs.features[site.find(inputs)?];
        if f.is("indoor", "yes") || matches!(f.tag("location"), Some("roof" | "indoor" | "underground")) { return Err("not outdoors on the ground".into()); }
        let centre = site.centre(&inputs.frame);
        let near = |away: f64, limit: f64| if away <= limit { Ok(()) } else { Err(format!("{} is {away:.0} m away", f.id.describe())) };
        let scope = match (&site.poi.feature, &f.geometry) {
            (Some(Feature::Grounds(g)), Geometry::Area(area)) => {
                let [a, b] = area.bounds();
                if (area.area() / g.area - 1.).abs() > 0.12 { return Err(format!("the grounds cover {:.0} m², not {}", area.area(), g.area)); }
                near(a.midpoint(b).distance(centre), 5.)?;
                Scope::Area(area.clone())
            }
            (Some(Feature::Point(_)), Geometry::Point(at)) => {
                near(at.distance(centre), 2.)?;
                Scope::Node(*at)
            }
            (Some(Feature::Promenade(p)), Geometry::Line(nodes)) if nodes.len() >= 2 && f.tag("highway").is_some() => {
                let line: Vec<_> = nodes.iter().map(|n| n.1).collect();
                if ["bridge", "tunnel"].iter().any(|k| f.tag(k).is_some_and(|value| value != "no")) { return Err("the street is a bridge or tunnel".into()); }
                near(map_core::geom::project(&line, centre).1, 8.)?;
                let walks = site.layout().walk.iter().map(|w| w.path(centre)).collect();
                Scope::Promenade(p, walks)
            }
            _ => return Err(format!("{} is another kind of object", f.id.describe())),
        };
        Ok(Self { site, scope, centre, furniture: site.furniture() })
    }
}

impl Grounds {
    pub fn place(inputs: &Inputs, notes: &mut Vec<Note>) -> Self {
        Self(LIBRARY.sites.iter().filter(|site| site.nearby(&inputs.frame)
            && matches!(site.poi.feature, Some(Feature::Point(_) | Feature::Grounds(_) | Feature::Promenade(_))))
            .filter_map(|site| keep(&inputs.frame, site, Setting::fit(inputs, site), notes)).collect())
    }

    pub fn names(&self) -> impl Iterator<Item = &'static str> + '_ {
        self.0.iter().map(|g| g.site.poi.name.as_str())
    }

    /// A private apron can continue a public walk to the windows. Require
    /// both a matching wall and a connection to the selected sidewalk.
    /// The normal road and kerb cuts still run across the joined shape.
    pub fn forecourts(&mut self, mut paved: Shape, around: &mut Around) -> Shape {
        for g in &mut self.0 {
            let Scope::Promenade(_, paths) = &mut g.scope else { continue };
            for shop in &g.site.layout().shopfront {
                shop.join(g.centre, paths, &mut paved, around);
            }
        }
        paved
    }

    /// Ownership follows each foot, including where a beach crosses a
    /// tile boundary. A path or pool cut into the site takes precedence.
    pub fn furnish(&self, meshes: &mut Meshes, local: &Local, copies: &mut super::Copies) {
        for g in &self.0 {
            if g.site.groups().is_empty() { continue; }
            let area = match &g.scope {
                Scope::Area(a) if overlaps(a.bounds(), local.bounds) => Some(a),
                Scope::Promenade(..) => None,
                _ => continue,
            };
            Model { meshes, local, centre: g.centre, along: P::X, part: 0, height: None, foot: 0. }
                .furnish(g.site.pieces(), area, Some(copies));
        }
    }

    /// Change only the finish of an existing raised walk. The street,
    /// kerb and planting beds have already claimed their share of the tile.
    pub fn pave(&self, meshes: &mut Meshes, local: &Local, step: f64, rest: &mut Shape, walks: &Shape, height: impl Fn(P) -> f64) {
        for g in &self.0 {
            let Scope::Promenade(treatment, paths) = &g.scope else { continue };
            for (area, along) in paths {
                if !overlaps(local.rim, area.bounds()) { continue; }
                let part = rest.and(walks).and(area);
                if part.is_empty() { continue; }
                *rest = rest.minus(&part);
                let out = mesh(meshes, Material::Paving);
                out.edge();
                cells(&part, local.rim, step, &mut |piece| {
                    out.finished_fan(true, piece, |p| {
                        let uv = [*along, along.perp()].map(|a| ((p - g.centre).dot(a) * 128.).round() as i32);
                        Vertex { at: local.at(p, height(p)), uv }
                    }, treatment.rgb, treatment.finish());
                });
                out.edge();
            }
        }
    }

    fn replacement(&self, model: map_core::Model, at: P) -> Option<&super::obj::Geometry> {
        self.0.iter().find_map(|g| {
            let (_, geometry) = g.furniture.iter().find(|(m, _)| *m == model)?;
            match &g.scope {
                Scope::Area(area) => area.contains(at),
                Scope::Node(p) => p.distance(at) < 0.01,
                Scope::Promenade(_, walks) => walks.iter().any(|(area, _)| area.contains(at)),
            }.then_some(geometry)
        })
    }

    pub fn draw(&self, meshes: &mut Meshes, local: &Local, p: &map_core::Prop, foot: f64) -> bool {
        let Some(obj) = self.replacement(p.model, p.at) else { return false };
        obj.draw(&mut Model { meshes, local, centre: p.at, along: P::from_angle(-p.yaw),
            part: local.part(p.at), foot, height: None });
        true
    }
}

pub struct Pitches(Vec<Group>);

struct Group {
    name: &'static str,
    axes: Vec<(P, P)>,
    shape: catalog::Shape,
    layers: Vec<Layer>,
}

pub(super) struct Layer {
    area: Shape,
    ground: u32,
    stripe: Option<Stripe>,
    grade: Option<Deck>,
}

// A pool is level to within millimetres. A terrain cell can be wider
// than the whole walk around it. Meet the lip just below the coping,
// return to the terrain at the edges adjoining other mapped surfaces.
struct Deck {
    shore: Vec<P>,
    top: f64,
    pavers: Option<(P, P)>,
}

impl Deck {
    fn edges(&self, area: &Shape, [lo, hi]: [P; 2]) -> Vec<[P; 2]> {
        let mut edges = vec![];
        for ring in area.0.iter().flat_map(|p| &p.rings) {
            for (&a, &b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
                let p = a.midpoint(b);
                // A tile cut is not the end of the paving.
                if (p - lo).min_element() < 0.002 || (hi - p).min_element() < 0.002 { continue; }
                if map_core::geom::project(&self.shore, p).1 > 0.01 { edges.push([a, b]); }
            }
        }
        edges
    }

    fn height(&self, p: P, terrain: f64, edges: &[[P; 2]]) -> f64 {
        let distance = |line: &[P]| map_core::geom::project(line, p).1;
        let away = distance(&self.shore);
        if away >= 4. { return terrain; }
        let edge = edges.iter().map(|e| distance(e)).fold(2., f64::min);
        let blend = ((4. - away) / 2.4).min(edge / 1.6).min(1.);
        terrain + blend * (self.top - terrain)
    }
}

// A band of the surrounding coat participates in the pixel filter. Store
// distance in 1/256 of a half-width, independent of tile resolution.
struct Stripe {
    centre: P,
    across: P,
    paint: u32,
}

impl Layer {
    pub(super) fn plain(area: Shape, ground: u32) -> Self {
        Self { area, ground, stripe: None, grade: None }
    }

    pub(super) fn deck(area: Shape, ground: u32, ring: &[P], rim: f64, finish: Finish) -> Self {
        let shore = ring.iter().chain(ring.first()).copied().collect();
        let pavers = (finish == Finish::Herringbone).then(|| {
            let (c, d, _) = axes(ring);
            (c, d)
        });
        Self { grade: Some(Deck { shore, top: rim - 0.012, pavers }), ..Self::plain(area, ground) }
    }

    pub(super) fn draw(&self, meshes: &mut Meshes, local: &Local, surface: &Surface, rest: &mut Shape, material: Material) {
        if !overlaps(self.area.bounds(), local.rim) { return; }
        let part = rest.and(&self.area);
        if part.is_empty() { return; }
        *rest = rest.minus(&part);
        let out = mesh(meshes, material);
        out.edge();
        let edges = self.grade.as_ref().map(|g| g.edges(&part, local.rim)).unwrap_or_default();
        let step = if self.grade.is_some() { surface.ground.step / 4. } else { surface.step() };
        let pavers = self.grade.as_ref().and_then(|g| g.pavers);
        let finish = if pavers.is_some() { Finish::Herringbone } else { Finish::Unspecified };
        cells(&part, local.rim, step, &mut |piece| {
            out.finished_fan(true, piece, |p| {
                let z = surface.at(p);
                let h = self.grade.as_ref().map_or(z, |g| g.height(p, z, &edges));
                let uv = pavers.map_or_else(|| self.uv(p), |(origin, along)| {
                    [along, along.perp()].map(|a| ((p - origin).dot(a) * 256.).round() as i32)
                });
                Vertex { at: local.at(p, h), uv }
            }, self.ground, finish);
        });
        out.edge();
    }

    fn uv(&self, p: P) -> [i32; 2] {
        self.stripe.as_ref().map_or([0; 2], |s| {
            [((p - s.centre).dot(s.across) * 256.).round() as i32, s.paint as i32]
        })
    }
}

fn layers(shape: &catalog::Shape, axes: &[(P, P)]) -> Vec<Layer> {
    let mut layers = vec![];
    for (i, coat) in shape.coating.iter().enumerate() {
        let mut edges = vec![];
        let mut plain = vec![];
        for r in &coat.rect {
            let (w, h) = (r.length / 2., r.width / 2.);
            let thin = w.min(h);
            let margin = 0.24;
            // Only expand over a known, uniform undercoat. Otherwise
            // preserve the exact silhouette, even for very fine detail.
            let base = shape.coating.get(i + 1).filter(|next| (0.005..=0.1).contains(&thin)
                && next.rect.iter().any(|b| (r.x - b.x).abs() + w + margin < b.length / 2.
                    && (r.y - b.y).abs() + h + margin < b.width / 2.));
            for &(centre, d) in axes {
                let p = centre + d * r.x + d.perp() * r.y;
                let rect = |x: P, y: P| Polygon::quad([p - x - y, p + x - y, p + x + y, p - x + y]);
                let Some(base) = base else { plain.push(rect(d * w, d.perp() * h)); continue; };
                let (a, b) = if w < h { (d, d.perp() * h) } else { (d.perp(), -d * w) };
                let band = |size| Layer {
                    area: rect(a * size, b).into(), ground: base.rgb, grade: None,
                    stripe: Some(Stripe { centre: p, across: a / thin, paint: coat.rgb }),
                };
                layers.push(band(thin));
                edges.push(band(thin + margin));
            }
        }
        if !plain.is_empty() { layers.push(Layer::plain(Shape::union(plain), coat.rgb)); }
        // All strokes precede the borders so a junction never has a gap.
        layers.extend(edges);
    }
    layers
}

fn fitted(pitch: &catalog::Pitch, ring: &[P]) -> Option<(P, P)> {
    let (centre, d, half) = axes(ring);
    let error = half * 2. - P::new(pitch.length, pitch.width);
    if error.abs().max_element() > 0.65 || map_core::geom::ring_area(ring).abs() < 0.98 * 4. * half.x * half.y { return None; }
    Some((centre, d))
}

impl Pitches {
    pub fn place(inputs: &Inputs, notes: &mut Vec<Note>) -> Self {
        let mut found = vec![];
        for site in LIBRARY.sites.iter().filter(|s| s.nearby(&inputs.frame)) {
            let Some(Feature::Pitch(pitch)) = &site.poi.feature else { continue };
            let axes: Vec<_> = site.parts.iter().filter_map(|id| {
                let i = inputs.features.binary_search_by_key(id, |f| f.id).ok()?;
                let f = &inputs.features[i];
                let Geometry::Area(p) = &f.geometry else { return None };
                if !f.is("leisure", "pitch") || !f.is("sport", &pitch.sport) || p.rings.len() != 1
                    || f.is("indoor", "yes") || matches!(f.tag("location"), Some("roof" | "indoor" | "underground")) { return None; }
                let (centre, d) = fitted(pitch, &p.rings[0])?;
                (centre.distance(site.centre(&inputs.frame)) <= 125.).then_some((centre, d))
            }).collect();
            let fitted = if axes.is_empty() { Err(format!("no {} pitch of its size at {}", pitch.sport, site.parts[0].describe())) } else { Ok(axes) };
            let Some(axes) = keep(&inputs.frame, site, fitted, notes) else { continue };
            let shape = site.shape(&pitch.shape);
            let layers = layers(&shape, &axes);
            found.push(Group { name: &site.poi.name, axes, shape, layers });
        }
        Self(found)
    }

    pub fn names(&self) -> impl Iterator<Item = &'static str> + '_ {
        self.0.iter().map(|g| g.name)
    }

    pub fn draw(&self, meshes: &mut Meshes, local: &Local, surface: &Surface, rest: &mut Shape) {
        for group in &self.0 {
            for layer in &group.layers { layer.draw(meshes, local, surface, rest, Material::Pitch); }
            for &(centre, along) in &group.axes {
                if !local.owns(centre) { continue; }
                let mut model = Model { meshes, local, centre, along, foot: surface.at(centre), part: local.part(centre), height: None };
                model.shape(&group.shape, 0.);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_core::{fixture, Evidence, Feature, Frame};
    use map_format::{TileId, UNIT};

    #[test]
    fn an_individual_replacement_follows_only_the_matching_mapped_point() {
        for site in &LIBRARY.sites {
            let Some(super::Feature::Point(point)) = &site.poi.feature else { continue };
            let mut inputs = fixture::town();
            inputs.frame = Frame::new(TileId::containing(site.poi.lat.to_radians(), site.poi.lon.to_radians(), UNIT));
            let c = site.centre(&inputs.frame);
            let at = c + P::X;
            inputs.features = vec![Feature { id: site.parts[0], source: 0, evidence: Evidence::Mapped, tags: Default::default(), geometry: Geometry::Point(at) }];
            let grounds = Grounds::place(&inputs, &mut vec![]);
            assert!(grounds.replacement(point.model(), at).is_some());
            assert!(grounds.replacement(point.model(), c).is_none());
            assert!(grounds.replacement(map_core::Model::Lamp, at).is_none());
            inputs.features[0].geometry = Geometry::Point(c + 7. * P::X);
            assert_eq!(Grounds::place(&inputs, &mut vec![]).names().count(), 0);
            inputs.features[0].geometry = Geometry::Point(c);
            inputs.features[0].id = map_core::Id::new(map_core::Kind::OsmWay, point.node);
            assert_eq!(Grounds::place(&inputs, &mut vec![]).names().count(), 0);
        }
    }

    #[test]
    fn furniture_is_local_to_a_recognised_site_and_model() {
        for site in &LIBRARY.sites {
            let Some(super::Feature::Grounds(g)) = &site.poi.feature else { continue };
            let mut inputs = fixture::town();
            inputs.frame = Frame::new(TileId::containing(site.poi.lat.to_radians(), site.poi.lon.to_radians(), UNIT));
            let c = site.centre(&inputs.frame);
            let d = g.area.sqrt() / 2.;
            let (x, y) = (P::X * d, P::Y * d);
            let area = |c: P| Geometry::Area(Polygon::quad([c - x - y, c + x - y, c + x + y, c - x + y]));
            inputs.features = vec![Feature { id: site.parts[0], geometry: area(c), source: 0,
                evidence: Evidence::Mapped, tags: Default::default() }];
            let grounds = Grounds::place(&inputs, &mut vec![]);
            let placed = &grounds.0[0];
            assert_eq!(placed.site.pieces().len(), site.groups().len());
            assert_eq!(placed.site.pieces().is_empty(), site.poi.plan.is_none());
            assert_eq!(placed.furniture.len(), g.furniture.len());
            for f in &g.furniture {
                assert!(grounds.replacement(f.model(), c).is_some());
                assert!(grounds.replacement(f.model(), c + x * 1.1).is_none());
            }
            assert!(grounds.replacement(map_core::Model::Lamp, c).is_none());
            inputs.features[0].geometry = area(c + 10. * P::X);
            assert_eq!(Grounds::place(&inputs, &mut vec![]).names().count(), 0);
        }
    }

    #[test]
    fn street_finishes_cut_only_existing_pavement_and_follow_its_height() {
        for site in &LIBRARY.sites {
            let Some(super::Feature::Promenade(street)) = &site.poi.feature else { continue };
            let mut inputs = fixture::town();
            inputs.frame = Frame::new(TileId::containing(site.poi.lat.to_radians(), site.poi.lon.to_radians(), UNIT));
            let c = site.centre(&inputs.frame);
            let line = |p| Geometry::Line(vec![(1, p - P::X), (2, p + P::X)]);
            inputs.features = vec![Feature { id: site.parts[0], source: 0, geometry: line(c),
                evidence: Evidence::Mapped, tags: [("highway".into(), "residential".into())].into() }];
            let grounds = Grounds::place(&inputs, &mut vec![]);
            assert_eq!(grounds.names().collect::<Vec<_>>(), [site.poi.name.as_str()]);
            let w = &site.layout().walk[0];
            let p = c + P::from_slice(&w.xy[..2]).midpoint(P::from_slice(&w.xy[2..]));
            for f in &street.furniture {
                assert!(grounds.replacement(f.model(), p).is_some());
                assert!(grounds.replacement(f.model(), p + 500. * P::Y).is_none());
            }
            let bounds = [p - P::splat(8.), p + P::splat(8.)];
            let local = Local { tile: inputs.frame.tile, bounds, rim: bounds, base: 300., grain: [1.; 2] };
            let mut meshes = Meshes::new();
            let extent = (w.width * 0.25).min(2.);
            let walks: Shape = Polygon::rectangle([p - P::splat(extent), p + P::splat(extent)]).into();
            let mut rest = local.shape();
            let height = |v: P| 301. + (v.x - p.x) * 0.05;
            grounds.pave(&mut meshes, &local, 1., &mut rest, &walks, height);
            assert!(!rest.contains(p));
            assert!(rest.contains(p + P::X * 3.));
            let top = meshes.remove(&(Material::Paving as i32)).unwrap();
            assert!((top.height_at(&local, p).unwrap() - 301.).abs() < 0.002);
            let mesh = top.finish();
            assert!(mesh.runs.iter().all(|r| r.finish() == street.finish() && r.rgb == street.rgb));
            assert!(mesh.vertices.iter().all(|v| v.uv.iter().all(|q| q.abs() <= 32767)));
            inputs.features[0].geometry = line(c + 12. * P::Y);
            assert_eq!(Grounds::place(&inputs, &mut vec![]).names().count(), 0);
            inputs.features[0].geometry = line(c);
            inputs.features[0].tags.insert("bridge".into(), "viaduct".into());
            assert_eq!(Grounds::place(&inputs, &mut vec![]).names().count(), 0);
            inputs.features[0].tags.clear();
            assert_eq!(Grounds::place(&inputs, &mut vec![]).names().count(), 0);
        }
    }

    #[test]
    fn a_shop_needs_both_the_right_building_and_a_connection_to_the_walk() {
        let mut town = fixture::town();
        town.features.clear();
        let mut house = crate::solid::tests::house(map_core::Roof::Flat);
        house.id = map_core::Id::new(map_core::Kind::OsmWay, 9);
        let buildings = [house];
        let empty = Shape::default();
        let mut around = Around::new(&town, &buildings, [&empty, &empty]);
        let mut paved = Shape::from(Polygon::rectangle([P::new(8., 3.), P::new(32., 7.)]));
        let mut paths = [(paved.clone(), P::X)];
        let mut shop = catalog::Shopfront {
            way: 8, upper: map_core::Front::Modern as i32, wall_rgb: 0xb3b2aa,
            apron: vec![10., 6., 30., 10.],
        };
        let door = P::new(20., 9.);
        shop.join(P::ZERO, &mut paths, &mut paved, &mut around);
        assert!(!paved.contains(door));
        shop.way = 9;
        // Against the shop but short of the street, then the other way round.
        for shift in [2., -2.] { shop.join(P::Y * shift, &mut paths, &mut paved, &mut around); }
        assert!(around.frontages.is_empty() && !paved.contains(door));
        shop.join(P::ZERO, &mut paths, &mut paved, &mut around);
        assert!(paved.contains(door) && paths[0].0.contains(door));

        // A façade colour override must keep the shop on the front wall,
        // with all the wall vertices in the run describing the building.
        let bounds = [P::ZERO, P::splat(40.)];
        let local = Local { tile: town.frame.tile, bounds, rim: bounds, base: 400., grain: [1.; 2] };
        // Street at 403–404 m, lowest corner at the back at 400 m.
        let mut ground = map_core::Ground::new(&town.frame, &map_core::Terrain::default());
        for i in 0..ground.heights.len() {
            let p = ground.node(i);
            ground.heights[i] = 400. + 0.3 * (20. - p.y) + 0.05 * (p.x - 10.);
        }
        let surface = Surface { ground: &ground, stride: 1 };
        let mut meshes = Meshes::new();
        crate::solid::building(&mut meshes, &local, &surface, &around, &buildings[0], 0);
        let facade = meshes.remove(&(Material::Facade as i32)).unwrap().finish();
        let [run] = facade.runs.as_slice() else { panic!("split façade") };
        assert_eq!(run.rgb, shop.wall_rgb);
        assert_eq!(run.front, shop.upper);
        assert_eq!(run.ground(), map_format::proto::GroundFloor::Shop);
        assert_eq!(run.walls, [1, 0, 0, 0]);
        assert_eq!(run.vertices, 16);
        // Both walls still span the same heights, but only the shop
        // measures the windows from the uphill pavement.
        let wall = |i: usize| (facade.vertices[i].at[2], facade.vertices[i].uv[1]);
        assert_eq!(wall(0), (-300, -330));
        assert_eq!(wall(2), (12000, 900));
        assert_eq!(wall(8), (-300, -30));
        assert_eq!(wall(10), (12000, 1200));
    }

    #[test]
    fn a_level_deck_joins_the_bank_but_continues_through_tile_cuts() {
        let pool = Polygon::rectangle([P::ZERO, P::new(25., 12.)]);
        let area = Shape::from(pool.clone()).buffer(3.);
        let deck = Layer::deck(area.clone(), 0, &pool.rings[0], 400.1, Finish::Unspecified).grade.unwrap();
        let paving = area.minus(&pool.into());
        let edges = deck.edges(&paving, [P::splat(-20.), P::splat(50.)]);
        assert!((deck.height(P::new(10., -0.5), 400.7, &edges) - 400.088).abs() < 1e-6);
        assert_eq!(deck.height(P::new(10., -3.), 400.7, &edges), 400.7);
        let bounds = [P::splat(-20.), P::new(10., 30.)];
        let cut = paving.and(&Polygon::rectangle(bounds).into());
        let trimmed = deck.edges(&cut, bounds);
        assert_eq!(deck.height(P::new(10., -0.5), 400.7, &trimmed), deck.height(P::new(10., -0.5), 400.7, &edges));
    }

    #[test]
    fn a_filter_margin_must_be_backed_by_the_next_coat() {
        let line = catalog::Rectangle { length: 4., width: 0.05, ..Default::default() };
        let mut paint = catalog::Shape { coating: vec![
            catalog::Coating { rgb: 0xf0e0d0, rect: vec![line] },
            catalog::Coating { rgb: 0xa06020, rect: vec![catalog::Rectangle { length: 9., width: 5., ..Default::default() }] },
        ], ..Default::default() };
        let axes = [(P::ZERO, P::X)];
        let draw = layers(&paint, &axes);
        assert_eq!(draw.len(), 3);
        assert_eq!(draw[0].uv(P::new(1., -0.025)), [-256, 0xf0e0d0]);
        assert_eq!(draw[1].uv(P::new(1., 0.05)), [512, 0xf0e0d0]);
        assert_eq!(draw[0].ground, draw[2].ground);
        paint.coating[1].rect[0].length = 3.;
        let draw = layers(&paint, &axes);
        assert_eq!(draw.len(), 2);
        assert!(draw[0].stripe.is_none());
        assert_eq!(draw[0].ground, 0xf0e0d0);
    }

    #[test]
    fn a_layout_needs_an_individual_pitch_of_the_right_sport_and_size() {
        for site in &LIBRARY.sites {
            let Some(super::Feature::Pitch(pitch)) = &site.poi.feature else { continue };
            let (lat, lon) = (site.poi.lat, site.poi.lon);
            let mut inputs = fixture::town();
            inputs.frame = Frame::new(TileId::containing(lat.to_radians(), lon.to_radians(), UNIT));
            let c = site.centre(&inputs.frame);
            let u = P::from_angle(0.51);
            let area = |scale: f64| {
                let x = u * (pitch.length / 2.);
                let y = u.perp() * (pitch.width / 2. * scale);
                Geometry::Area(Polygon::quad([c - x - y, c + x - y, c + x + y, c - x + y]))
            };
            inputs.features = vec![Feature { id: site.parts[0], geometry: area(1.), source: 0, evidence: Evidence::Mapped,
                tags: [("leisure".into(), "pitch".into()), ("sport".into(), pitch.sport.clone())].into() }];
            let pitches = Pitches::place(&inputs, &mut vec![]);
            assert_eq!(pitches.names().collect::<Vec<_>>(), [site.poi.name.as_str()]);
            let group = &pitches.0[0];
            assert!(group.axes[0].1.dot(u) > 0.999);
            assert!(group.layers.iter().all(|layer| layer.area.area() > 0.));
            inputs.features[0].geometry = area(2.);
            assert!(Pitches::place(&inputs, &mut vec![]).0.is_empty());
            inputs.features[0].geometry = area(1.);
            inputs.features[0].tags.remove("sport");
            assert!(Pitches::place(&inputs, &mut vec![]).0.is_empty());
        }
    }
}
