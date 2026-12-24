//! Ground polygons in the same OpenMapTiles data as the 3D buildings.
//! Keep a separate budget so land cover can never crowd out a street.
use super::{feature, layer, lines, polygon_rings, Range, Value};
use glam::Vec2;

const POINTS: usize = 32_768;
const RINGS: usize = 4096;

// Broad cover first. A path through a park and a pond in a field win.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Surface {
    // Zones say how built up the land is, not what covers it.
    Residential, Campus, Commercial, Industrial,
    // Verges and embankments: what is mapped on railway land covers it, and
    // the ballast of its tracks covers everything.
    Railway,
    Field, Meadow, Wood, Scrub, Grass, Cemetery, Sand, Rock, Wetland,
    Asphalt, Paving, Pitch, Playground, Water, Ballast,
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
        (b"landuse", b"railway", _, _) => Railway,
        _ => return None,
    })
}

impl Areas {
    /// Widen a centreline into one ring. Limit the mitre at sharp bends so
    /// a hairpin never throws paving across the adjacent street.
    fn path(&mut self, mut line: Vec<[f32; 2]>, half: f32, surface: Surface) {
        line.dedup();
        let n = line.len();
        if n < 2 || self.rings.len() == RINGS || self.points.len() + 2 * n > POINTS { return; }
        let start = self.points.len();
        self.points.resize(start + 2 * n, [0.; 2]);
        let normal = |i| (Vec2::from(line[i + 1]) - Vec2::from(line[i])).normalize_or_zero().perp();
        let mut prev = normal(0);
        for (i, &point) in line.iter().enumerate() {
            let next = if i + 1 < n { normal(i) } else { prev };
            let dir = (prev + next).try_normalize().unwrap_or(next);
            let side = dir * (half / dir.dot(next).max(0.5));
            self.points[start + i] = (Vec2::from(point) + side).to_array();
            self.points[start + 2 * n - 1 - i] = (Vec2::from(point) - side).to_array();
            prev = next;
        }
        let ring = self.rings.len();
        self.rings.push(start..self.points.len());
        self.patches.push(Patch { rings: ring..ring + 1, surface });
    }

    /// Railway tracks at ground level: the ends of each piece and half the
    /// width of its ballast.
    pub fn tracks(&self) -> impl Iterator<Item = (Vec2, Vec2, f32)> + '_ {
        let ballast = self.patches.iter().filter(|p| p.surface == Surface::Ballast);
        ballast.flat_map(|p| &self.rings[p.rings.clone()]).flat_map(|ring| {
            // The two sides of the line, as `path` lays them out.
            let ring = &self.points[ring.clone()];
            let side = move |i: usize| (Vec2::from(ring[i]), Vec2::from(ring[ring.len() - 1 - i]));
            (1..ring.len() / 2).map(move |i| {
                let ((a, b), (c, d)) = (side(i - 1), side(i));
                (a.midpoint(b), c.midpoint(d), a.distance(b) * 0.5)
            })
        })
    }
}

/// Half the width of what is laid along a line, metres.
fn laid(class: &[u8], sub: &[u8], surface: &[u8]) -> Option<(f32, Surface)> {
    match (class, sub, surface) {
        (b"rail", b"rail" | b"narrow_gauge" | b"preserved", _) => Some((2.4, Surface::Ballast)),
        (b"path", b"footway", b"paved" | b"asphalt" | b"concrete" | b"paving_stones") => Some((1.15, Surface::Paving)),
        (b"path", b"cycleway" | b"pedestrian", b"paved" | b"asphalt" | b"concrete" | b"paving_stones") => Some((1.65, Surface::Paving)),
        _ => None,
    }
}

pub fn decode(tile: &[u8], width_m: f32) -> Areas {
    let mut out = Areas::default();
    for name in [b"landcover".as_slice(), b"water", b"landuse", b"transportation"] {
        let Ok(Some(layer)) = layer(tile, name) else { continue };
        let mut paths = Vec::new();
        for f in &layer.features {
            let Ok((kind, tags, geom)) = feature(f) else { continue };
            if kind != 3 && !(kind == 2 && name == b"transportation") { continue; }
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
            if kind == 2 {
                if let Some((half, surface)) = laid(class, sub, surface).filter(|_| paths.len() < RINGS) {
                    paths.push((geom, half / width_m.max(1.), surface));
                }
                continue;
            }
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
        // Spend only the space left over after decoding the mapped areas.
        // Tracks are few, footways can be many.
        let mut remaining = ((POINTS - out.points.len()) / 2).min(8192);
        paths.sort_by_key(|p| p.2 != Surface::Ballast);
        for (geom, half, surface) in paths {
            if remaining < 2 || out.rings.len() == RINGS { break; }
            let _ = lines(geom, layer.scale, &mut remaining, |line| {
                out.path(line, half, surface);
                Ok(())
            });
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
        let land = decode(include_bytes!("../testdata/14-8549-5810.pbf"), 1650.);
        let types: Vec<_> = land.patches.iter().map(|p| p.surface).collect();
        assert!(types.contains(&Paving));
        let rest: Vec<_> = types.into_iter().filter(|&t| t != Paving).collect();
        assert_eq!(rest, [Residential, Meadow, Meadow, Meadow, Wood, Rock, Rock, Rock, Pitch, Pitch, Playground, Water, Water]);
        assert_eq!(classify(b"landuse", b"school", b"", b""), Some(Campus));
        assert_eq!(classify(b"landuse", b"dam", b"", b""), None);
        assert_eq!(classify(b"landuse", b"parking", b"", b"asphalt"), Some(Asphalt));
        assert_eq!(classify(b"transportation", b"path", b"footway", b""), Some(Paving));
        assert_eq!(classify(b"transportation", b"bridge", b"", b"paved"), None);
    }

    #[test]
    fn paved_paths_follow_the_bend_without_spikes_or_extra_vertices() {
        let mut area = Areas::default();
        area.path(vec![[0., 0.], [10., 0.], [10., 0.], [10., 9.]], 1., Surface::Paving);
        assert_eq!(area.points.len(), 6);
        assert_eq!([area.points[0], area.points[5]], [[0., 1.], [0., -1.]]);
        assert!(Vec2::from(area.points[1]).distance(Vec2::new(9., 1.)) < 1e-5);
        area.path(vec![[0., 0.], [12., 0.], [0., 0.01]], 1., Surface::Paving);
        assert!(Vec2::from(area.points[7]).distance(Vec2::new(12., 0.)) <= 2.001);
        area.path(vec![[1., 1.]; 3], 1., Surface::Paving);
        assert_eq!(area.rings.len(), 2);
    }
}
