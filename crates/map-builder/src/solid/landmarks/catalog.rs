//! Only the small index is shared across regions. Read each referenced file
//! once on first use, including when computing the cache key for its unit.
use super::{Frame, Id, Kind, P};
use prost::Message;
use prost_reflect::{DescriptorPool, DynamicMessage};
use sha2::{Digest, Sha256};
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
    props: OnceLock<Vec<String>>,
}

pub struct Library {
    pub sites: Vec<Site>,
    pub credits: Vec<Credit>,
}

pub static LIBRARY: LazyLock<Library> = LazyLock::new(|| {
    let file = "catalog.textproto";
    let catalog: Catalog = parse("Catalog", file, &read(file));
    let mut ids = std::collections::BTreeSet::new();
    let sites = catalog.poi.into_iter().map(|poi| {
        let parts: Vec<_> = poi.relation.iter().map(|&n| Id::new(Kind::OsmRelation, n))
            .chain(poi.way.iter().map(|&n| Id::new(Kind::OsmWay, n))).collect();
        let valid = match &poi.feature {
            Some(poi::Feature::Building(b)) => !b.obj.is_empty() && b.anchor.is_some_and(|a| match a {
                building::Anchor::Altitude(h) => h.is_finite(),
                building::Anchor::GroundHeight(h) => (0.1..=250.).contains(&h),
                building::Anchor::Canopy(c) => c.height > c.clearance && c.clearance > 0. && c.min_area < c.max_area,
            })
                && b.ceiling_lamp.iter().all(|lamp| matches!(b.anchor, Some(building::Anchor::GroundHeight(h)) if lamp.z >= 1.8 && lamp.z <= h)
                    && lamp.x.abs() <= 125. && lamp.y.abs() <= 125. && lamp.degrees.is_finite())
                && (b.credit.is_empty() || catalog.credit.iter().any(|c| c.id == b.credit)),
            Some(poi::Feature::Pool(p)) => poi.way.len() == 1 && parts.len() == 1 && p.area > 0. && (0. ..=20.).contains(&p.deck)
                && (p.apron.is_empty() || matches!(&p.apron[..], [a,b,c,d] if a < c && b < d && p.apron.iter().all(|n| n.abs() < 100.)))
                && p.props.iter().all(|g| !g.obj.is_empty() && g.at.iter().all(|a| a.degrees.is_finite()
                    && [a.x, a.y, a.z].iter().all(|v| v.abs() <= 125.) && a.scale.is_none_or(|v| (0.05..=5.).contains(&v))))
                && (1..=0xffffff).contains(&p.rgb) && p.lanes.is_none_or(|l| (1..=20).contains(&l.count)
                    && l.edge_inset.is_none_or(|d| (0. ..=5.).contains(&d) && (1.8..=3.2).contains(&l.width))),
            None => false,
        };
        assert!(valid && !poi.name.is_empty() && poi.lat.abs() < 86. && poi.lon.abs() <= 180.
            && !parts.is_empty() && parts.iter().all(|&id| ids.insert(id)), "invalid or duplicate POI {}", poi.name);
        Site { poi, parts, data: OnceLock::new(), props: OnceLock::new() }
    }).collect();
    Library { sites, credits: catalog.credit }
});

impl Site {
    pub fn centre(&self, frame: &Frame) -> P { frame.project(self.poi.lat, self.poi.lon) }

    pub fn nearby(&self, frame: &Frame) -> bool {
        self.centre(frame).abs().max_element() <= frame.side / 2. + map_core::MARGIN
    }

    pub fn data(&self) -> &str {
        self.data.get_or_init(|| match self.poi.feature.as_ref().unwrap() {
            poi::Feature::Building(b) => read(&b.obj),
            poi::Feature::Pool(p) if !p.shape.is_empty() => read(&p.shape),
            _ => String::new(),
        })
    }

    pub fn props(&self, pool: &Pool) -> &[String] {
        self.props.get_or_init(|| pool.props.iter().map(|p| read(&p.obj)).collect())
    }

    pub fn shape(&self, pool: &Pool) -> Option<Shape> {
        if pool.shape.is_empty() { return None; }
        let shape: Shape = parse("Shape", &pool.shape, self.data());
        let vector = |v: &[f64]| v.len() == 3 && v.iter().all(|x| x.abs() <= map_core::MARGIN);
        for b in &shape.beam {
            assert!(vector(&b.from) && vector(&b.to) && b.from != b.to
                && (0.001..=100.).contains(&b.width) && (0.001..=100.).contains(&b.height)
                && (1..=0xffffff).contains(&b.rgb) && b.copies <= 1024
                && (b.step.is_empty() && b.copies <= 1 || vector(&b.step) && b.step.iter().all(|x| x.abs() * f64::from(b.copies) <= 100.)),
                "invalid beam in {}", pool.shape);
        }
        Some(shape)
    }
}

pub fn digest(frame: &Frame, key: &mut Sha256) {
    for site in LIBRARY.sites.iter().filter(|s| s.nearby(frame)) {
        key.update(site.poi.encode_length_delimited_to_vec());
        key.update(Sha256::digest(site.data()));
        if let Some(poi::Feature::Pool(pool)) = &site.poi.feature {
            for data in site.props(pool) { key.update(Sha256::digest(data)); }
        }
    }
}
