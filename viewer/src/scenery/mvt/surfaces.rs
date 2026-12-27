//! Optional regional ground polygons. The small row index ships with the
//! viewer so a drive outside coverage makes no requests to the site.
use super::ground::{Patch, Surface};
use super::{feature, layer};
use crate::scenery::{details::Details, TileId};
use std::collections::BTreeMap;
use std::sync::LazyLock;

const INDEX: &str = include_str!("../../../../public/surfaces/index.json");
type Rows = BTreeMap<u32, Vec<(u32, u32, &'static str)>>;

static ROWS: LazyLock<Rows> = LazyLock::new(|| {
    let mut rows = Rows::new();
    let packs: BTreeMap<&str, Vec<[u32; 3]>> = serde_json::from_str(INDEX).expect("surface index");
    for (pack, spans) in packs {
        for [y, first, last] in spans {
            rows.entry(y).or_default().push((first, last, pack));
        }
    }
    rows
});

pub fn pack(id: TileId) -> Option<&'static str> {
    if id.z != 14 { return None; }
    ROWS.get(&id.y)?.iter().find(|(a, b, _)| (*a..=*b).contains(&id.x)).map(|p| p.2)
}

pub fn decode(tile: &[u8], out: &mut Details) {
    for (name, surface) in [
        (b"hard" as &[u8], Surface::Hard),
        // Keep court markings in land cover, below the surveyed kerbs.
        (b"court_green", Surface::CourtGreen),
        (b"court_red", Surface::CourtRed),
        (b"court_white", Surface::CourtWhite),
        (b"road", Surface::Carriageway),
        (b"walk", Surface::Sidewalk),
        (b"island", Surface::TrafficIsland),
    ] {
        let Ok(Some(layer)) = layer(tile, name) else { continue };
        for f in layer.features {
            let Ok((3, _, geom)) = feature(f) else { continue };
            let _ = out.land.polygon(geom, layer.scale, 1 << 17, 1 << 14, Patch::new(0..0, surface));
        }
    }
}

/// A regional tile doubles as an offline land map. Decode this last with a
/// separate budget, so even a densely traced shoreline cannot displace paint,
/// tram tracks or the carriageway.
pub(super) fn cover(tile: &[u8], out: &mut Details) {
    let points = out.land.points.len() + (1 << 15);
    let rings = out.land.rings.len() + (1 << 12);
    for (name, surface) in [
        (b"water" as &[u8], Surface::Water),
        (b"park", Surface::Grass),
        (b"grass", Surface::Grass),
        (b"wood", Surface::Wood),
        (b"paving", Surface::Paving),
    ] {
        let Ok(Some(layer)) = layer(tile, name) else { continue };
        for f in layer.features {
            let Ok((3, _, geom)) = feature(f) else { continue };
            let _ = out.land.polygon(geom, layer.scale, points, rings, Patch::new(0..0, surface));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn catalog_matches_published_tiles() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../public/surfaces");
        let mut seen = std::collections::HashSet::new();
        for (&y, row) in ROWS.iter() {
            for &(first, last, version) in row {
                assert!(first <= last && version.len() == 16 && version.bytes().all(|b| b.is_ascii_hexdigit()));
                for x in first..=last {
                    let id = TileId::new(14, x, y).unwrap();
                    assert!(seen.insert(id));
                    assert_eq!(pack(id), Some(version));
                    let bytes = std::fs::read(root.join(format!("{version}/{x}-{y}.pbf"))).unwrap();
                    let mut details = Details::default();
                    decode(&bytes, &mut details);
                    assert!(!details.land.patches.is_empty());
                    assert!(details.land.points.iter().flatten().all(|c| (0.0..=1.0).contains(c)));
                }
            }
        }
        assert!(!seen.is_empty());
        assert_eq!(pack(TileId { z: 14, x: 0, y: 0 }), None);
    }
}
