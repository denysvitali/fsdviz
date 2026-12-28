//! Where pedestrians cross, by the map and each country's habits.
use crate::graph::Network;
use crate::tags;
use map_core::{geom, Country, Feature, Geometry, Id, Inputs, Kind, Road, Site};
use std::collections::BTreeMap;

struct Marks {
    zebra: bool,
    signals: bool,
    island: bool,
}

/// None for a node where nobody crosses on foot.
fn marks(f: &Feature, road: &Road, country: Country) -> Option<Marks> {
    let crossing = f.tag("crossing").unwrap_or("");
    let markings = f.tag("crossing:markings");
    let known = f.is("highway", "crossing") || f.is("footway", "crossing") || markings.is_some() || f.tag("crossing_ref").is_some();
    if !known || f.is("foot", "no") || crossing == "no" && markings.is_none_or(|m| m == "no") { return None; }
    let signals = crossing == "traffic_signals" || f.is("crossing:signals", "yes") || f.is("highway", "traffic_signals");
    let island = crossing == "island" || f.is("crossing:island", "yes") || f.is("traffic_calming", "island");
    // Germany paints zebras only without signals, and dashed lines with them.
    // Its neighbours paint bars either way.
    let habit = country != Country::DE;
    let zebra = match markings {
        Some(m) if m.starts_with("zebra") || m.starts_with("ladder") => true,
        Some("yes") => crossing != "traffic_signals" || habit,
        Some(_) => false,
        None => match crossing {
            _ if f.is("crossing_ref", "zebra") => true,
            "zebra" | "marked" => true,
            "uncontrolled" => true,
            "unmarked" | "informal" | "surface" | "pictograms" => false,
            "traffic_signals" => habit,
            _ => habit && !road.unpaved && !matches!(road.class.as_str(), "service" | "living_street"),
        },
    };
    Some(Marks { zebra, signals, island })
}

pub fn build(inputs: &Inputs, net: &Network) -> Vec<Site> {
    // Each node's most important road, away from the end if possible.
    let mut places: BTreeMap<u64, (usize, f64)> = BTreeMap::new();
    let mut order: Vec<usize> = (0..net.roads.len()).collect();
    order.sort_by_key(|&i| tags::rank(&net.roads[i].class));
    for i in order {
        for &(node, station) in &net.nodes[i] { places.entry(node).or_insert((i, station)); }
    }
    // The node itself speaks first, then the path across the road.
    let mut found: BTreeMap<u64, (Id, usize, f64, Marks)> = BTreeMap::new();
    let points = inputs.features.iter().filter(|f| f.id.0 >> 56 == Kind::OsmNode as u64).map(|f| (f, vec![f.id.number()]));
    let paths = inputs.features.iter().filter_map(|f| match &f.geometry {
        Geometry::Line(nodes) if f.is("footway", "crossing") => Some((f, nodes.iter().map(|n| n.0).collect())),
        _ => None,
    });
    let mut silent = std::collections::BTreeSet::new();
    for (f, nodes) in points.chain(paths) {
        for node in nodes {
            let Some(&(i, station)) = places.get(&node) else { continue };
            let road = &net.roads[i];
            let Some((p, _)) = geom::at(&road.line, station) else { continue };
            if found.contains_key(&node) || silent.contains(&node) { continue; }
            match marks(f, road, inputs.country_at(p)) {
                Some(marks) => { found.insert(node, (Id::new(Kind::OsmNode, node), i, station, marks)); }
                None if f.is("crossing", "no") || f.is("foot", "no") => { silent.insert(node); }
                None => {}
            }
        }
    }
    let mut sites: Vec<Site> = found.into_values().map(|(id, road, station, m)| {
        Site { id, road, station, zebra: m.zebra, signals: m.signals, island: m.island }
    }).collect();
    // Two nodes for one crossing, such as one for bicycles beside it.
    sites.sort_by(|a, b| (a.road, !a.zebra, a.id).cmp(&(b.road, !b.zebra, b.id)));
    let mut out: Vec<Site> = vec![];
    for site in sites {
        match out.iter_mut().rev().take_while(|s| s.road == site.road).find(|s| (s.station - site.station).abs() < 4. * net.frame.metre(net.roads[site.road].line[0])) {
            Some(twin) => {
                twin.signals |= site.signals;
                twin.island |= site.island;
            }
            None => out.push(site),
        }
    }
    out.sort_by_key(|s| s.id);
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_core::{Evidence, Tags, P};

    #[test]
    fn bars_follow_tags_then_habits() {
        let tags: Tags = [("highway".to_owned(), "primary".to_owned())].into();
        let road = tags::section(&tags, Country::CH).unwrap().road;
        let zebra = |text: &str, country| {
            let tags = text.split_whitespace().filter_map(|t| t.split_once('=')).map(|(k, v)| (k.into(), v.into())).collect();
            let f = Feature { id: Id::default(), source: 0, evidence: Evidence::Mapped, tags, geometry: Geometry::Point(P::ZERO) };
            marks(&f, &road, country).map(|m| m.zebra)
        };
        let signals = "highway=crossing crossing=traffic_signals";
        for country in [Country::CH, Country::IT, Country::AT, Country::SI, Country::FR] {
            assert_eq!(zebra(signals, country), Some(true));
            assert_eq!(zebra("highway=crossing", country), Some(true));
        }
        assert_eq!(zebra(signals, Country::DE), Some(false));
        assert_eq!(zebra("highway=crossing", Country::DE), Some(false));
        assert_eq!(zebra("highway=crossing crossing=uncontrolled", Country::DE), Some(true));
        assert_eq!(zebra("highway=crossing crossing=traffic_signals crossing:markings=zebra", Country::DE), Some(true));
        assert_eq!(zebra("highway=crossing crossing=unmarked", Country::CH), Some(false));
        assert_eq!(zebra("highway=crossing crossing:markings=no", Country::CH), Some(false));
        assert_eq!(zebra("highway=crossing crossing:markings=lines", Country::IT), Some(false));
        assert_eq!(zebra("highway=crossing crossing=no", Country::CH), None);
        assert_eq!(zebra("highway=crossing foot=no", Country::CH), None);
        assert_eq!(zebra("highway=stop", Country::CH), None);
    }
}
