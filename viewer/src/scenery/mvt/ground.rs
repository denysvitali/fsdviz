//! Ground polygons in the same OpenMapTiles data as the 3D buildings.
//! Keep a separate budget so land cover can never crowd out a street.
use super::{feature, layer, polygon_rings, Range, Value};

const POINTS: usize = 32_768;
const RINGS: usize = 4096;

// Broad cover first. A path through a park and a pond in a field win.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Surface {
    // Zones say how built up the land is, not what covers it.
    Residential, Campus, Commercial, Industrial,
    Field, Meadow, Wood, Scrub, Grass, Cemetery, Sand, Rock, Wetland, Rail,
    Asphalt, Paving, Pitch, Playground, Water,
}

impl Surface {
    /// How built up a zone is, 0 to 1.
    pub fn zone(self) -> Option<f32> {
        Some(match self {
            Self::Residential => 0.45,
            Self::Campus => 0.6,
            Self::Commercial => 0.9,
            Self::Industrial => 1.,
            _ => return None,
        })
    }
}

#[derive(Clone, Debug)]
pub struct Patch {
    pub rings: Range<usize>,
    pub surface: Surface,
}

#[derive(Clone, Debug, Default)]
pub struct Areas {
    pub points: Vec<[f32; 2]>,
    pub rings: Vec<Range<usize>>,
    pub patches: Vec<Patch>,
}

fn classify(layer: &[u8], class: &[u8], sub: &[u8], surface: &[u8]) -> Option<Surface> {
    use Surface::*;
    Some(match (layer, class, sub, surface) {
        (b"water", _, _, _) => Water,
        (_, b"bridge" | b"pier", _, _) => return None,
        (_, _, _, b"grass") => Grass,
        (_, _, _, b"asphalt") => Asphalt,
        (_, _, _, b"unpaved" | b"gravel" | b"dirt") => Sand,
        (_, b"parking" | b"bus_station", _, _) => Asphalt,
        (_, _, _, b"paved" | b"concrete" | b"paving_stones") => Paving,
        (b"transportation", b"path", b"pedestrian" | b"platform" | b"footway", _) => Paving,
        (b"landcover", b"grass", b"meadow" | b"grassland", _) => Meadow,
        (b"landcover", b"grass", b"scrub" | b"heath" | b"fell", _) => Scrub,
        (b"landcover", b"grass", _, _) => Grass,
        (b"landcover", b"wood", _, _) => Wood,
        (b"landcover", b"farmland", _, _) => Field,
        (b"landcover", b"sand", _, _) => Sand,
        (b"landcover", b"rock", _, _) => Rock,
        (b"landcover", b"wetland", _, _) => Wetland,
        (b"landuse", b"residential" | b"suburb" | b"quarter" | b"neighbourhood", _, _) => Residential,
        (b"landuse", b"school" | b"university" | b"college" | b"kindergarten" | b"hospital" | b"library", _, _) => Campus,
        (b"landuse", b"commercial" | b"retail", _, _) => Commercial,
        (b"landuse", b"industrial" | b"garages" | b"military" | b"quarry", _, _) => Industrial,
        (b"landuse", b"cemetery", _, _) => Cemetery,
        (b"landuse", b"pitch" | b"track" | b"stadium", _, _) => Pitch,
        (b"landuse", b"playground", _, _) => Playground,
        (b"landuse", b"railway", _, _) => Rail,
        _ => return None,
    })
}

pub fn decode(tile: &[u8]) -> Areas {
    let mut out = Areas::default();
    for name in [b"landcover".as_slice(), b"water", b"landuse", b"transportation"] {
        let Ok(Some(layer)) = layer(tile, name) else { continue };
        for f in &layer.features {
            let Ok((3, tags, geom)) = feature(f) else { continue };
            let (mut class, mut sub, mut surface) = (&[][..], &[][..], &[][..]);
            let mut raised = false;
            let result = layer.tags(tags, |key, value| match (key, value) {
                (b"class", Value::Text(t)) => class = t,
                (b"subclass", Value::Text(t)) => sub = t,
                (b"surface", Value::Text(t)) => surface = t,
                (b"brunnel", Value::Text(_)) => raised = true,
                (b"layer", Value::Number(n)) if n != 0. => raised = true,
                _ => {}
            });
            if raised || result.is_err() { continue; }
            let Some(surface) = classify(name, class, sub, surface) else { continue };
            let first = out.points.len();
            let start = out.rings.len();
            let rings = polygon_rings(&mut out.points, geom, layer.scale, POINTS, RINGS - start);
            let Ok(rings) = rings else {
                out.points.truncate(first);
                break;
            };
            if rings.is_empty() || out.points[first..].iter().flatten().any(|v| !(-0.5..=1.5).contains(v)) {
                out.points.truncate(first);
                continue;
            }
            out.rings.extend(rings.into_iter().map(|(range, _)| range));
            out.patches.push(Patch { rings: start..out.rings.len(), surface });
        }
    }
    out.patches.sort_by_key(|p| p.surface);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mapped_cover_is_specific_to_the_ground() {
        use Surface::*;
        let land = decode(include_bytes!("../testdata/14-8549-5810.pbf"));
        let types: Vec<_> = land.patches.iter().map(|p| p.surface).collect();
        assert_eq!(types, [Residential, Meadow, Meadow, Meadow, Wood, Rock, Rock, Rock, Pitch, Pitch, Playground, Water, Water]);
        assert_eq!(classify(b"landuse", b"school", b"", b""), Some(Campus));
        assert_eq!(classify(b"landuse", b"dam", b"", b""), None);
        assert_eq!(classify(b"landuse", b"parking", b"", b"asphalt"), Some(Asphalt));
        assert_eq!(classify(b"transportation", b"path", b"footway", b""), Some(Paving));
        assert_eq!(classify(b"transportation", b"bridge", b"", b"paved"), None);
    }
}
