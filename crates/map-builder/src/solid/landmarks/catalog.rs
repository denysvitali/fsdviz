//! Only the small index is shared across regions. Read each referenced file
//! once on first use, including when computing the cache key for its unit.
use super::{Frame, Id, Kind, P};
use map_core::Inputs;
use prost::Message;
use prost_reflect::{DescriptorPool, DynamicMessage};
use sha2::{Digest, Sha256};
use std::collections::BTreeMap;
use std::path::{Component, Path, PathBuf};
use std::sync::{LazyLock, OnceLock};

include!(concat!(env!("OUT_DIR"), "/fsdviz.landmarks.rs"));

static ROOT: LazyLock<PathBuf> = LazyLock::new(|| {
    let root = PathBuf::from("assets/landmarks");
    if root.is_dir() { root } else { Path::new(env!("CARGO_MANIFEST_DIR")).join("../..").join(root) }
});

fn read(file: &str) -> String {
    assert!(!file.is_empty() && Path::new(file).components().all(|p| matches!(p, Component::Normal(_))), "invalid asset path {file}");
    let path = ROOT.join(file);
    std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
}

fn parse<T: Message + Default>(kind: &str, file: &str, text: &str) -> T {
    static SCHEMA: LazyLock<DescriptorPool> = LazyLock::new(|| {
        DescriptorPool::decode(include_bytes!(concat!(env!("OUT_DIR"), "/landmarks.bin")).as_slice()).unwrap()
    });
    let descriptor = SCHEMA.get_message_by_name(&format!("fsdviz.landmarks.{kind}")).unwrap();
    DynamicMessage::parse_text_format(descriptor, text).unwrap_or_else(|e| panic!("{file}: {e:?}")).transcode_to().unwrap()
}

pub struct Site {
    pub poi: Poi,
    pub parts: Vec<Id>,
    data: OnceLock<String>,
    layout: OnceLock<Layout>,
    files: OnceLock<BTreeMap<String, String>>,
    pieces: OnceLock<Vec<Piece<'static>>>,
}

// Pair each set of placements with its own model once, when a matching
// site first needs it. Repainting an OBJ never changes the shared file.
pub(super) struct Piece<'a> {
    pub group: &'a Instances,
    pub asset: Asset<'a>,
}

pub(super) enum Asset<'a> {
    Mesh(super::obj::Geometry),
    Fixture(&'a Fixture),
}

pub struct Library {
    pub sites: Vec<Site>,
    pub credits: Vec<Credit>,
}

pub(super) fn apron(xy: &[f64]) -> Vec<P> {
    if let &[x, y, u, v] = xy {
        [P::new(x, y), P::new(u, y), P::new(u, v), P::new(x, v)].into()
    } else {
        xy.chunks_exact(2).map(P::from_slice).collect()
    }
}

fn valid_apron(xy: &[f64]) -> bool {
    if xy.len() < 4 || !xy.len().is_multiple_of(2) || xy.iter().any(|n| !n.is_finite() || n.abs() > 125.) { return false; }
    let ring = apron(xy);
    map_core::geom::ring_area(&ring).abs() > 0.01 && ring.iter().zip(ring.iter().cycle().skip(1)).all(|(a, b)| a != b)
}

fn placements(at: &[Placement]) -> bool {
    !at.is_empty() && at.iter().all(|a| a.degrees.is_finite()
        && [a.x, a.y, a.z].iter().all(|v| v.abs() <= 125.) && a.scale.is_none_or(|v| (0.05..=5.).contains(&v)))
}

impl CeilingLamp {
    fn valid(&self, top: f64) -> bool {
        (1.8..=top).contains(&self.z) && self.x.abs() <= 125. && self.y.abs() <= 125. && self.degrees.is_finite()
    }
}

impl Layout {
    fn valid(&self, feature: &poi::Feature) -> bool {
        use map_core::Model;
        if self.props.is_empty() && self.planting.is_empty() && self.walk.is_empty() && self.lamp.is_empty() {
            return false;
        }
        if !self.shopfront.is_empty() {
            let mut ways = std::collections::BTreeSet::new();
            if !matches!(feature, poi::Feature::Promenade(_)) || !self.shopfront.iter().all(|s| {
                s.way != 0 && ways.insert(s.way) && valid_apron(&s.apron)
                    && (1..=0xffffff).contains(&s.wall_rgb) && s.upper() != map_core::Front::Unspecified
            }) { return false; }
        }
        let height = match feature {
            poi::Feature::Building(b) => match b.anchor {
                Some(building::Anchor::GroundHeight(h)) => h,
                Some(building::Anchor::Altitude(_)) => 250.,
                _ => 0.,
            },
            poi::Feature::Pool(_) if self.walk.is_empty() => 20.,
            poi::Feature::Promenade(_) if !self.walk.is_empty() && self.planting.is_empty()
                && self.walk.iter().all(|w| w.rgb.is_none()) && self.props.iter().all(|g| {
                    matches!(g.surface(), super::Material::Paving | super::Material::Grass)
                }) => 0.,
            poi::Feature::Grounds(_) if self.walk.is_empty() && self.planting.is_empty()
                && self.props.iter().all(|p| p.surface() != super::Material::Unspecified) => 0.,
            _ => return false,
        };
        self.props.iter().all(|g| {
            let mut seen = std::collections::BTreeSet::new();
            use super::Material;
            let valid = match &g.source {
                Some(instances::Source::Obj(file)) => !file.is_empty(),
                Some(instances::Source::Fixture(f)) => matches!(feature, poi::Feature::Promenade(_) | poi::Feature::Grounds(_))
                    && matches!(f.model(), Model::Lantern | Model::Shrub | Model::Bench | Model::WasteBasket)
                    && matches!(g.surface(), Material::Paving | Material::Grass | Material::Land | Material::Sand)
                    && g.paint.is_empty() && g.at.iter().all(|a| {
                        let scale = a.scale.unwrap_or(1.);
                        (0.15..=8.).contains(&(f.height * scale)) && (0.1..=6.).contains(&(f.width * scale))
                    }),
                None => false,
            };
            valid && placements(&g.at)
                && matches!(g.surface(), Material::Unspecified | Material::Land | Material::Sand | Material::Gravel
                    | Material::Grass | Material::Paving | Material::Asphalt | Material::Water)
                && g.paint.iter().all(|p| seen.insert(p.source) && (1..=0xffffff).contains(&p.source) && (1..=0xffffff).contains(&p.rgb))
        })
            && self.planting.iter().all(|g| matches!(g.model(), Model::TreeBroadleaf | Model::TreeConifer | Model::TreePalm | Model::Shrub)
                && placements(&g.at) && g.at.iter().all(|a| {
                    let scale = a.scale.unwrap_or(1.);
                    (0.15..=50.).contains(&(g.height * scale)) && (0.15..=35.).contains(&(g.width * scale))
                }))
            && self.walk.iter().all(|w| (0.05..=20.).contains(&w.width) && w.rgb.is_none_or(|rgb| (1..=0xffffff).contains(&rgb))
                && w.xy.len() >= 4 && w.xy.len() % 2 == 0 && w.xy.chunks_exact(2).all(|xy| {
                    // Leave room for the width and the unit margin, and keep both
                    // axes within the signed 16-bit texture coordinates.
                    if matches!(feature, poi::Feature::Promenade(_)) { P::from_slice(xy).length() <= 220. }
                    else { xy.iter().all(|v| v.abs() <= 125.) }
                })
                && w.xy.windows(4).step_by(2).all(|edge| edge[..2] != edge[2..]))
            && self.lamp.iter().all(|lamp| lamp.valid(height))
    }
}

fn replaceable(model: map_core::Model) -> bool {
    use map_core::Model;
    matches!(model, Model::Bench | Model::CafeTable | Model::CafeSet | Model::WasteBasket
        | Model::BicycleRack | Model::Bicycle | Model::DrinkingFountain | Model::Fountain | Model::TreeGrate)
}

impl Poi {
    fn replacements(&self) -> &[grounds::Furniture] {
        match &self.feature {
            Some(poi::Feature::Grounds(g)) => &g.furniture,
            Some(poi::Feature::Promenade(p)) => &p.furniture,
            _ => &[],
        }
    }
}

pub static LIBRARY: LazyLock<Library> = LazyLock::new(|| {
    let file = "catalog.textproto";
    let catalog: Catalog = parse("Catalog", file, &read(file));
    let mut ids = std::collections::BTreeSet::new();
    let sites = catalog.poi.into_iter().map(|poi| {
        let mut parts: Vec<_> = poi.relation.iter().map(|&n| Id::new(Kind::OsmRelation, n))
            .chain(poi.way.iter().map(|&n| Id::new(Kind::OsmWay, n))).collect();
        let valid = match &poi.feature {
            Some(poi::Feature::Building(b)) => !b.obj.is_empty() && b.anchor.is_some_and(|a| match a {
                building::Anchor::Altitude(h) => h.is_finite(),
                building::Anchor::GroundHeight(h) => (0.1..=250.).contains(&h),
                building::Anchor::Canopy(c) => c.height > c.clearance && c.clearance > 0. && c.min_area < c.max_area,
            })
                && (b.credit.is_empty() || catalog.credit.iter().any(|c| c.id == b.credit)),
            Some(poi::Feature::Pool(p)) => poi.way.len() == 1 && parts.len() == 1 && p.area > 0. && (0. ..=20.).contains(&p.deck) && p.deck_rgb <= 0xffffff
                && matches!(p.deck_material(), super::Material::Unspecified | super::Material::Paving | super::Material::Gravel)
                && p.rim_width.is_none_or(|v| (0.04..=1.5).contains(&v))
                && p.rim_height.is_none_or(|v| (0.02..=0.50).contains(&v))
                && (p.deck_finish == 0 || (p.deck_finish() == map_format::proto::Finish::Herringbone && p.deck_material() != super::Material::Gravel))
                && (p.apron.is_empty() || valid_apron(&p.apron)) && (!p.replace_apron_vegetation || !p.apron.is_empty())
                && (1..=0xffffff).contains(&p.rgb) && p.lanes.is_none_or(|l| (1..=20).contains(&l.count)
                    && (!l.ropes || ((1..=0xffffff).contains(&l.rope_rgb) && (1..=0xffffff).contains(&l.end_rgb)
                        && l.outer_rgb <= 0xffffff && (l.band == 0. || (0.2..=10.).contains(&l.band))))
                    && ((l.width == 0. && l.edge_inset.is_none()) || (1.8..=3.2).contains(&l.width))
                    && l.edge_inset.is_none_or(|d| (0. ..=5.).contains(&d))),
            Some(poi::Feature::Pitch(p)) => poi.plan.is_none() && !p.sport.is_empty() && !p.shape.is_empty()
                && (1. ..=200.).contains(&p.length) && (1. ..=p.length).contains(&p.width),
            Some(poi::Feature::Grounds(g)) => parts.len() == 1 && g.area.is_finite() && g.area > 0.
                && (poi.plan.is_some() || !g.furniture.is_empty()),
            Some(poi::Feature::Promenade(p)) => {
                use map_format::proto::Finish;
                poi.way.len() == 1 && parts.len() == 1 && poi.plan.is_some()
                    && (1..=0xffffff).contains(&p.rgb) && matches!(p.finish(), Finish::ExposedAggregate | Finish::Setts)
            }
            Some(poi::Feature::Point(p)) => {
                parts.push(Id::new(Kind::OsmNode, p.node));
                parts.len() == 1 && p.node > 0 && parts[0].number() == p.node && poi.plan.is_none()
                    && !p.obj.is_empty() && replaceable(p.model())
            }
            None => false,
        };
        let mut seen = std::collections::BTreeSet::new();
        assert!(poi.replacements().iter().all(|f| seen.insert(f.model) && !f.obj.is_empty() && replaceable(f.model())),
            "invalid furniture for {}", poi.name);
        assert!(valid && !poi.name.is_empty() && poi.lat.abs() < 86. && poi.lon.abs() <= 180.
            && !parts.is_empty() && parts.iter().all(|&id| ids.insert(id)), "invalid or duplicate POI {}", poi.name);
        if let Some(poi::Plan::Inline(layout)) = &poi.plan {
            assert!(layout.valid(poi.feature.as_ref().unwrap()), "invalid layout for {}", poi.name);
        }
        Site { poi, parts, data: OnceLock::new(), layout: OnceLock::new(), files: OnceLock::new(), pieces: OnceLock::new() }
    }).collect();
    Library { sites, credits: catalog.credit }
});

impl Site {
    pub fn centre(&self, frame: &Frame) -> P { frame.project(self.poi.lat, self.poi.lon) }

    pub fn nearby(&self, frame: &Frame) -> bool {
        self.centre(frame).abs().max_element() <= frame.side / 2. + map_core::MARGIN
    }

    /// Its first part among a unit's features.
    pub(super) fn find(&self, inputs: &Inputs) -> Result<usize, String> {
        inputs.features.binary_search_by_key(&self.parts[0], |f| f.id).map_err(|_| format!("{} is not on the map", self.parts[0].describe()))
    }

    pub fn data(&self) -> &str {
        self.data.get_or_init(|| match self.poi.feature.as_ref().unwrap() {
            poi::Feature::Building(b) => read(&b.obj),
            poi::Feature::Pool(p) if !p.shape.is_empty() => read(&p.shape),
            poi::Feature::Pitch(p) => read(&p.shape),
            _ => String::new(),
        })
    }

    pub fn layout(&self) -> &Layout {
        match &self.poi.plan {
            Some(poi::Plan::Inline(layout)) => layout,
            Some(poi::Plan::Layout(file)) => self.layout.get_or_init(|| {
                let layout: Layout = parse("Layout", file, &read(file));
                assert!(layout.valid(self.poi.feature.as_ref().unwrap()), "invalid placements in {file}");
                layout
            }),
            None => self.layout.get_or_init(Layout::default),
        }
    }

    pub fn groups(&self) -> &[Instances] { &self.layout().props }

    fn replacements(&self) -> impl Iterator<Item = (map_core::Model, &str)> {
        let point = match &self.poi.feature {
            Some(poi::Feature::Point(p)) => Some((p.model(), p.obj.as_str())),
            _ => None,
        };
        self.poi.replacements().iter().map(|p| (p.model(), p.obj.as_str())).chain(point)
    }

    fn files(&self) -> &BTreeMap<String, String> {
        self.files.get_or_init(|| {
            let paths = self.groups().iter().filter_map(|g| match &g.source {
                Some(instances::Source::Obj(path)) => Some(path.as_str()),
                _ => None,
            });
            let mut files = BTreeMap::new();
            for path in self.replacements().map(|(_, path)| path).chain(paths) {
                files.entry(path.to_owned()).or_insert_with(|| read(path));
            }
            files
        })
    }

    fn geometry(&self, path: &str) -> super::obj::Geometry {
        super::obj::Geometry::read(&self.files()[path]).unwrap_or_else(|line| panic!("{path}: invalid OBJ at line {line}"))
    }

    pub fn furniture(&self) -> Vec<(map_core::Model, super::obj::Geometry)> {
        self.replacements().map(|(model, path)| (model, self.geometry(path))).collect()
    }

    pub(super) fn pieces(&'static self) -> &'static [Piece<'static>] {
        self.pieces.get_or_init(|| self.groups().iter().map(|group| {
            let asset = match group.source.as_ref().expect("validated prop source") {
                instances::Source::Obj(path) => {
                    let mut mesh = self.geometry(path);
                    assert!(mesh.repaint(&group.paint), "absent paint colour in {path}");
                    Asset::Mesh(mesh)
                }
                instances::Source::Fixture(f) => Asset::Fixture(f),
            };
            Piece { group, asset }
        }).collect())
    }

    pub fn shape(&self, file: &str) -> Shape {
        let shape: Shape = parse("Shape", file, self.data());
        let pitch = matches!(self.poi.feature, Some(poi::Feature::Pitch(_)));
        assert!(if pitch { !shape.coating.is_empty() && shape.origin() == shape::Origin::Centre }
            else { shape.coating.is_empty() }, "wrong shape for {} in {file}", self.poi.name);
        for layer in &shape.coating {
            assert!((1..=0xffffff).contains(&layer.rgb) && !layer.rect.is_empty() && layer.rect.iter().all(|r| {
                r.length > 0. && r.width > 0. && r.x.abs() + r.length / 2. <= 125. && r.y.abs() + r.width / 2. <= 125.
            }), "invalid coating in {file}");
        }
        for net in &shape.net {
            let limit = 500. * net.pitch;
            assert!((0.015..=1.).contains(&net.pitch) && (1..=0xffffff).contains(&net.rgb)
                && net.knot.len() >= 2 && net.knot.iter().all(|k| [k.x, k.y, k.bottom, k.top].iter().all(|a| a.abs() <= 125.)
                    && k.top > k.bottom && k.top - k.bottom < limit)
                && net.knot.windows(2).all(|p| (p[0].x - p[1].x).hypot(p[0].y - p[1].y) < limit
                    && (p[1].top - p[0].bottom).abs().max((p[1].bottom - p[0].bottom).abs()) < limit),
                "invalid net in {file}");
        }
        let vector = |v: &[f64]| v.len() == 3 && v.iter().all(|x| x.abs() <= map_core::MARGIN);
        for b in &shape.beam {
            assert!(vector(&b.from) && vector(&b.to) && b.from != b.to
                && (0.001..=100.).contains(&b.width) && (0.001..=100.).contains(&b.height)
                && (1..=0xffffff).contains(&b.rgb) && b.copies <= 1024
                && (b.step.is_empty() && b.copies <= 1 || vector(&b.step) && b.step.iter().all(|x| x.abs() * f64::from(b.copies) <= 100.)),
                "invalid beam in {file}");
        }
        shape
    }
}

pub fn digest(frame: &Frame, key: &mut Sha256) {
    for site in LIBRARY.sites.iter().filter(|s| s.nearby(frame)) {
        key.update(site.poi.encode_length_delimited_to_vec());
        key.update(Sha256::digest(site.data()));
        if let Some(poi::Plan::Layout(_)) = site.poi.plan { key.update(site.layout().encode_length_delimited_to_vec()); }
        for data in site.files().values() { key.update(Sha256::digest(data)); }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use poi::Feature;

    #[test]
    fn check_layout_against_its_owner() {
        let house = Feature::Building(Building { anchor: Some(building::Anchor::GroundHeight(4.)), ..Building::default() });
        let pool = Feature::Pool(Pool::default());
        let grounds = Feature::Grounds(Grounds::default());
        let layout = |s| parse::<Layout>("Layout", "test", s);
        let garden = layout("walk { xy:[0,0, 3,2] width: 1.2 } lamp { z: 3 }");
        assert!(garden.valid(&house));
        assert!(!garden.valid(&pool));
        assert!(!layout("walk { xy:[0,0, 0,0] width: 1.2 }").valid(&house));
        let pole = layout("lamp { z: 8 }");
        assert!(!pole.valid(&house));
        assert!(pole.valid(&pool));
        assert!(!pole.valid(&grounds));
        let mut furniture = layout(r#"props { obj: "seat.obj" at {} }"#);
        assert!(!furniture.valid(&grounds));
        furniture.props[0].set_surface(map_format::proto::Material::Paving);
        assert!(furniture.valid(&grounds));
        let mut post = layout("props { fixture { model: LANTERN height: 4 width: 0.48 } at {} surface: PAVING }");
        assert!(post.valid(&grounds));
        assert!(!post.valid(&house));
        post.props[0].set_surface(map_format::proto::Material::Asphalt);
        assert!(!post.valid(&grounds));
        let street = Feature::Promenade(Promenade::default());
        assert!(!garden.valid(&street));
        assert!(!furniture.valid(&street));
        let walk = layout("walk { xy:[-160,0, 170,5] width: 5 }");
        assert!(walk.valid(&street));
        assert!(!walk.valid(&house));
        assert!(!layout("walk { xy:[0,0, 170,170] width: 5 }").valid(&street));
        assert!(!layout("walk { xy:[0,0, 2,1] width: 1 rgb: 21 }").valid(&street));
    }
}
