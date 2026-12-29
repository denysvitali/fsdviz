//! Cut the paint, paths and surrounds of a site into the existing
//! terrain, so there are neither floating lines nor coplanar decals.
use super::{axes, catalog, mesh, Feature, Local, Material, Meshes, Model, Surface, LIBRARY};
use crate::drape::cells;
use map_core::{geom::overlaps, Geometry, Inputs, Polygon, Shape, P};
use map_format::{mesh::Vertex, proto::Finish};

/// Furniture in a mapped garden or enclosure retains its position,
/// orientation, height above grade and semantic identity.
pub struct Grounds(Vec<Setting>);

enum Scope {
    Node(P),
    Area(Polygon),
}

struct Setting {
    name: &'static str,
    scope: Scope,
    centre: P,
    groups: &'static [catalog::Instances],
    props: Vec<super::obj::Geometry>,
    furniture: Vec<(map_core::Model, super::obj::Geometry)>,
}

impl Grounds {
    pub fn place(inputs: &Inputs) -> Self {
        Self(LIBRARY.sites.iter().filter_map(|site| {
            if !matches!(site.poi.feature, Some(Feature::Point(_) | Feature::Grounds(_))) || !site.nearby(&inputs.frame) { return None; }
            let i = inputs.features.binary_search_by_key(&site.parts[0], |f| f.id).ok()?;
            let f = &inputs.features[i];
            if f.is("indoor", "yes") || matches!(f.tag("location"), Some("roof" | "indoor" | "underground")) { return None; }
            let centre = site.centre(&inputs.frame);
            let (scope, types) = match (&site.poi.feature, &f.geometry) {
                (Some(Feature::Grounds(g)), Geometry::Area(area)) => {
                    let [a, b] = area.bounds();
                    if (area.area() / g.area - 1.).abs() > 0.12 || a.midpoint(b).distance(centre) > 5. { return None; }
                    (Scope::Area(area.clone()), g.furniture.iter().map(|f| f.model()).collect())
                }
                (Some(Feature::Point(point)), Geometry::Point(at)) if at.distance(centre) <= 2. => (Scope::Node(*at), vec![point.model()]),
                _ => return None,
            };
            let mut models = site.furniture().into_iter();
            let furniture = types.into_iter().zip(&mut models).collect();
            Some(Setting { name: &site.poi.name, scope, centre, groups: site.groups(), props: models.collect(), furniture })
        }).collect())
    }

    pub fn names(&self) -> impl Iterator<Item = &'static str> + '_ {
        self.0.iter().map(|g| g.name)
    }

    /// Ownership follows each foot, including where a beach crosses a
    /// tile boundary. A path or pool cut into the site takes precedence.
    pub fn furnish(&self, meshes: &mut Meshes, local: &Local) {
        for g in &self.0 {
            let Scope::Area(area) = &g.scope else { continue };
            if g.props.is_empty() || !overlaps(area.bounds(), local.bounds) { continue; }
            Model { meshes, local, centre: g.centre, along: P::X, part: 0, height: None, foot: 0. }
                .furnish(g.groups, &g.props, Some(area));
        }
    }

    fn replacement(&self, model: map_core::Model, at: P) -> Option<&super::obj::Geometry> {
        self.0.iter().find_map(|g| {
            let (_, geometry) = g.furniture.iter().find(|(m, _)| *m == model)?;
            match &g.scope {
                Scope::Area(area) => area.contains(at),
                Scope::Node(p) => p.distance(at) < 0.01,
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
    pub fn place(inputs: &Inputs) -> Self {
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
            if axes.is_empty() { continue; }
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
            let grounds = Grounds::place(&inputs);
            assert!(grounds.replacement(point.model(), at).is_some());
            assert!(grounds.replacement(point.model(), c).is_none());
            assert!(grounds.replacement(map_core::Model::Lamp, at).is_none());
            inputs.features[0].geometry = Geometry::Point(c + 7. * P::X);
            assert_eq!(Grounds::place(&inputs).names().count(), 0);
            inputs.features[0].geometry = Geometry::Point(c);
            inputs.features[0].id = map_core::Id::new(map_core::Kind::OsmWay, point.node);
            assert_eq!(Grounds::place(&inputs).names().count(), 0);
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
            let grounds = Grounds::place(&inputs);
            let placed = &grounds.0[0];
            assert_eq!(placed.props.len(), site.groups().len());
            assert_eq!(placed.props.is_empty(), site.poi.plan.is_none());
            assert_eq!(placed.furniture.len(), g.furniture.len());
            for f in &g.furniture {
                assert!(grounds.replacement(f.model(), c).is_some());
                assert!(grounds.replacement(f.model(), c + x * 1.1).is_none());
            }
            assert!(grounds.replacement(map_core::Model::Lamp, c).is_none());
            inputs.features[0].geometry = area(c + 10. * P::X);
            assert_eq!(Grounds::place(&inputs).names().count(), 0);
        }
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
            let pitches = Pitches::place(&inputs);
            assert_eq!(pitches.names().collect::<Vec<_>>(), [site.poi.name.as_str()]);
            let group = &pitches.0[0];
            assert!(group.axes[0].1.dot(u) > 0.999);
            assert!(group.layers.iter().all(|layer| layer.area.area() > 0.));
            inputs.features[0].geometry = area(2.);
            assert!(Pitches::place(&inputs).0.is_empty());
            inputs.features[0].geometry = area(1.);
            inputs.features[0].tags.remove("sport");
            assert!(Pitches::place(&inputs).0.is_empty());
        }
    }
}
