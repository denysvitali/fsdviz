//! A hillside can put the two ends of a divided viaduct at very
//! different DEM heights. An underpass can also raise just one side.
//! Only couple opposite mainlines when they run together bank to bank.
use super::{geom, grades::Floors, Chain, Decks, Structure};
use map_core::MARGIN;

fn route<'a>(decks: &'a Decks, c: usize) -> Option<&'a str> {
    let span = &decks.chains[c];
    if *span.stations.last()? < MARGIN || decks.reference(c).is_none() { return None; }
    let (i, forward) = span.roads[0];
    let first = &decks.net.roads[i];
    if first.structure != Structure::Bridge || !matches!(first.class.as_str(), "motorway" | "trunk") { return None; }
    let feature = |id| decks.inputs.features.iter().find(|f| f.id == id);
    let route = feature(first.id)?.tag("ref").filter(|s| !s.is_empty())?;
    span.roads.iter().all(|&(r, dir)| {
        let road = &decks.net.roads[r];
        dir == forward && road.oneway && road.class == first.class && road.layer == first.layer
            && feature(road.id).is_some_and(|f| f.is("ref", route) && f.tag("ele").is_none())
    }).then_some(route)
}

fn sections(decks: &Decks, a: &Chain, b: &Chain) -> Option<Vec<(f64, f64)>> {
    let (x, y) = (*a.stations.last()?, *b.stations.last()?);
    let reversed = a.roads[0].1 == b.roads[0].1;
    let start = if reversed { *b.line.last()? } else { b.line[0] };
    if a.line[0].distance(start) > 18. || (x - y).abs() > 0.03 * x { return None; }
    let mut out = vec![];
    for (k, (&p, &s)) in a.line.iter().zip(&a.stations).enumerate() {
        let i = k.min(a.line.len() - 2);
        let u = (a.line[i + 1] - a.line[i]).normalize_or_zero();
        // Only project onto the corresponding part of a long, curving span.
        let target = if reversed { y - s } else { s };
        let radius = (x - y).abs() + 20.;
        let lo = b.stations.partition_point(|&t| t < target - radius).saturating_sub(1);
        let hi = b.stations.partition_point(|&t| t < target + radius).min(b.line.len() - 1);
        let (along, _) = geom::project(&b.line[lo..=hi], p);
        let (q, v) = geom::at(&b.line[lo..=hi], along)?;
        let t = (b.stations[lo] + along).min(y);
        let j = b.stations.partition_point(|&at| at < t).saturating_sub(1).min(b.line.len() - 2);
        let (left, right) = (&decks.net.roads[a.road_at(i)], &decks.net.roads[b.road_at(j)]);
        let half = (left.width + right.width) / 2.;
        let side = u.perp_dot(q - p) * if a.roads[0].1 { 1. } else { -1. };
        if left.layer != right.layer || left.class != right.class
            || u.dot(if reversed { -v } else { v }) < 0.98 || u.dot(q - p).abs() > 3.
            || !(half - 1. ..=half + 5.5).contains(&side) { return None; }
        out.push((s, t));
    }
    Some(out)
}

pub(super) fn align(decks: &Decks, pairs: &mut Floors) {
    let mut candidates = vec![];
    for (i, a) in decks.chains.iter().enumerate() {
        let Some(name) = route(decks, i) else { continue };
        for &(j, other) in &candidates {
            if name != other { continue; }
            let b = &decks.chains[j];
            let Some(left) = sections(decks, a, b) else { continue };
            let Some(right) = sections(decks, b, a) else { continue };
            for (s, t) in left.into_iter().chain(right.into_iter().map(|(t, s)| (s, t))) {
                // Allow ordinary crossfall across the median. Leave
                // room for each bank to meet its own ground approach.
                let fixed = |chain: &Chain, d: f64| {
                    d < 24. && decks.heads.contains(&chain.from)
                        || *chain.stations.last().unwrap() - d < 24. && decks.heads.contains(&chain.to)
                };
                if fixed(a, s) || fixed(b, t) { continue; }
                pairs.entry(i).or_default().entry(j).or_default().push((s, t, 0.2));
                pairs.entry(j).or_default().entry(i).or_default().push((t, s, 0.2));
            }
        }
        candidates.push((i, name));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_core::{Geometry, P};

    const SIDE: &str = "highway=motorway ref=A1 oneway=yes lanes=2 bridge=viaduct layer=1";

    #[test]
    fn opposite_spans_follow_the_higher_deck_across_way_splits() {
        let mut inputs = super::super::tests::roads(&[
            (SIDE, &[[-360, -5], [-76, -5]]),
            (SIDE, &[[-76, -5], [360, -5]]),
            (SIDE, &[[360, 5], [18, 5], [-360, 5]]),
        ]);
        for feature in &inputs.features {
            let Geometry::Line(nodes) = &feature.geometry else { unreachable!() };
            for &(node, p) in nodes {
                let rise = if p.y > 0. { 0. } else { (360. + p.x) / 90. };
                inputs.deck_heights.insert((Structure::Bridge, node), 410. + rise);
            }
        }
        let (roads, _) = crate::build(&inputs);
        assert_eq!(roads.decks.len(), 2);
        for x in -300..300 {
            let p = P::new(f64::from(x), 0.);
            let a = roads.decks[0].height(p);
            let b = roads.decks[1].height(p);
            assert!((a - b).abs() < 0.21, "opposite sides at {x}: {a} vs {b}");
            assert!(a.max(b) >= 410. + (360. + p.x) / 90. - 0.05);
        }
    }

    #[test]
    fn independent_flyovers_do_not_acquire_a_shared_grade() {
        for (tags, path) in [
            ("highway=motorway ref=A2 oneway=yes lanes=2 bridge=yes layer=1", [[300, 5], [0, 5], [-300, 5]]),
            ("highway=motorway ref=A1 oneway=yes lanes=2 bridge=yes layer=2", [[300, 5], [0, 5], [-300, 5]]),
            (SIDE, [[300, 5], [0, 16], [-300, 5]]),
            (SIDE, [[-300, 5], [0, 5], [300, 5]]),
            (SIDE, [[300, 5], [0, -5], [-300, 5]]),
        ] {
            let mut inputs = super::super::tests::roads(&[
                (SIDE, &[[-300, -5], [300, -5]]),
                (tags, &path),
            ]);
            for feature in &inputs.features {
                let Geometry::Line(nodes) = &feature.geometry else { unreachable!() };
                for &(node, _) in nodes { inputs.deck_heights.insert((Structure::Bridge, node), 410.); }
            }
            let net = crate::graph::build(&inputs);
            let decks = Decks::new(&net, &inputs);
            let mut pairs = Floors::new();
            align(&decks, &mut pairs);
            assert!(pairs.is_empty(), "{tags} {path:?}");
        }
    }
}
