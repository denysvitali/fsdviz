//! Reports passed between build jobs in a single run. Keep only the
//! boundaries. No access to the country extracts at merge time.
use super::{seams, Crossing, Id, Result, Structure, TileId, Unit};
use prost::Message;
use std::{collections::{BTreeMap, BTreeSet}, fs, path::Path};

#[derive(Message)]
struct Part {
    #[prost(string, tag = "1")]
    name: String,
    #[prost(message, repeated, tag = "2")]
    tiles: Vec<Boundary>,
}

#[derive(Message)]
struct Boundary {
    #[prost(uint32, tag = "1")]
    x: u32,
    #[prost(uint32, tag = "2")]
    y: u32,
    #[prost(message, repeated, tag = "3")]
    edges: Vec<Edge>,
}

#[derive(Message)]
struct Edge {
    #[prost(uint32, tag = "1")]
    x: u32,
    #[prost(uint32, tag = "2")]
    y: u32,
    #[prost(uint64, tag = "3")]
    way: u64,
    #[prost(message, repeated, tag = "4")]
    crossings: Vec<Crossing>,
}

fn report(name: &str, units: &BTreeMap<TileId, Unit>) -> Part {
    let tiles = units.iter().map(|(tile, unit)| {
        let edges = unit.edges.iter().filter_map(|(&(other, id), crossings)| {
            // Within-part joins have already passed the same seam check.
            if units.contains_key(&other) { return None; }
            Some(Edge { x: other.x, y: other.y, way: id.0, crossings: crossings.clone() })
        }).collect();
        Boundary { x: tile.x, y: tile.y, edges }
    }).collect();
    Part { name: name.to_string(), tiles }
}

pub(super) fn save(name: &str, units: &BTreeMap<TileId, Unit>, path: &Path) -> Result<()> {
    fs::write(path, report(name, units).encode_to_vec())?;
    Ok(())
}

#[derive(Default)]
struct Corridor {
    total: usize,
    seen: BTreeSet<usize>,
    units: BTreeMap<TileId, Unit>,
}

fn review(parts: impl IntoIterator<Item = Result<Vec<u8>>>) -> Result<usize> {
    let mut corridors = BTreeMap::<String, Corridor>::new();
    for bytes in parts {
        let part = Part::decode(bytes?.as_slice())?;
        // Region::part appends .i-n to the ordinary region id. Different
        // corridors may intentionally overlap, even within one country.
        let (name, i, n) = match part.name.split_once('.') {
            Some((name, suffix)) => {
                let (i, n) = suffix.split_once('-').ok_or("invalid highway part number")?;
                (name, i.parse()?, n.parse()?)
            }
            None => (part.name.as_str(), 1, 1),
        };
        let group = corridors.entry(name.to_string()).or_default();
        if name.is_empty() || part.tiles.is_empty() || !(1..=n).contains(&i) || group.total != 0 && n != group.total || !group.seen.insert(i) {
            return Err(format!("invalid or duplicate highway report {}", part.name).into());
        }
        group.total = n;
        for boundary in part.tiles {
            let tile = TileId::new(map_format::UNIT, boundary.x, boundary.y).ok_or("invalid highway tile")?;
            let mut unit = Unit::default();
            for edge in boundary.edges {
                let next = TileId::new(map_format::UNIT, edge.x, edge.y).ok_or("invalid highway neighbour")?;
                if next.x.abs_diff(tile.x) + next.y.abs_diff(tile.y) != 1 || edge.crossings.is_empty()
                    || edge.crossings.iter().any(|p| !p.along.is_finite() || !p.height.is_finite() || !p.width.is_finite()
                        || Structure::try_from(p.structure).is_err())
                    || unit.edges.insert((next, Id(edge.way)), edge.crossings).is_some() {
                    return Err(format!("invalid highway edge at {name} {tile}").into());
                }
            }
            if group.units.insert(tile, unit).is_some() {
                return Err(format!("overlapping highway parts at {name} {tile}").into());
            }
        }
    }
    if corridors.is_empty() { return Err("no highway reports".into()); }
    let mut total = 0;
    for (name, group) in corridors {
        if group.total != group.seen.len() {
            return Err(format!("{name} has {} of {} highway reports", group.seen.len(), group.total).into());
        }
        let (count, errors) = seams(&group.units);
        if !errors.is_empty() { return Err(format!("{name}: {}", errors.join("\n")).into()); }
        println!("{name}: {count} highway crossings between {} parts", group.total);
        total += count;
    }
    Ok(total)
}

pub fn check(files: &[String]) -> Result<()> {
    review(files.iter().map(|file| Ok(fs::read(file)?)))?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn combine_independent_parts_and_reject_missing_or_mismatched_edges() {
        let a = map_core::fixture::town().frame.tile;
        let b = TileId { x: a.x + 1, ..a };
        let part = |name: &str, from: TileId, to: TileId, height: Option<f64>| {
            let mut unit = Unit::default();
            if let Some(height) = height {
                let p = Crossing { along: 0.4, height, width: 7.5, lanes: 2, forward: 2, structure: Structure::Bridge as i32 };
                unit.edges.insert((to, Id(17)), vec![p]);
            }
            Ok(report(name, &BTreeMap::from([(from, unit)])).encode_to_vec())
        };
        let first = || part("ch-town.1-2", a, b, Some(410.));
        let next = |height| part("ch-town.2-2", b, a, height);
        let also = part("ch-nearby", a, b, Some(460.));
        assert_eq!(review([next(Some(410.04)), also, first()]).unwrap(), 1);
        assert!(review([first(), next(Some(410.06))]).is_err());
        assert!(review([first(), next(None)]).is_err());
        assert!(review([first()]).is_err());
        assert!(review([first(), first()]).is_err());
        assert!(review([first(), part("ch-town.2-3", b, a, Some(410.))]).is_err());
        assert!(review([Ok(Vec::new())]).is_err());
    }
}
