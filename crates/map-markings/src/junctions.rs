//! Where roads meet, and so carry no lines.
use crate::{rules, track::Track};
use map_core::{Road, Shape, P};
use std::collections::BTreeMap;

/// How far from a node its junction may extend.
const REACH: f64 = 30.;

pub struct Junctions {
    /// Shared by two roads, with the roads.
    pub zones: Vec<([usize; 2], Shape)>,
    /// Per road, how far the junctions at its start and end reach into it. 0
    /// where it merely continues.
    pub cuts: Vec<[f64; 2]>,
    /// The roads at each node, and whether they start there.
    pub arms: BTreeMap<u64, Vec<(usize, bool)>>,
}

/// The first metres of a road, away from the node.
fn arm(track: &Track, start: bool) -> Option<Track> {
    let n = track.length();
    let far = n.min(REACH);
    let steps = (far / 2.).ceil().max(1.);
    let points: Vec<P> = (0..=steps as usize).map(|i| {
        let d = far * i as f64 / steps;
        track.at(if start { d } else { n - d }, 0.)
    }).collect();
    Track::new(&points)
}

impl Junctions {
    pub fn new(roads: &[Road], tracks: &[Option<Track>]) -> Self {
        let mut arms: BTreeMap<u64, Vec<(usize, bool)>> = BTreeMap::new();
        for (i, r) in roads.iter().enumerate() {
            arms.entry(r.from).or_default().push((i, true));
            arms.entry(r.to).or_default().push((i, false));
        }
        let mut out = Self { zones: vec![], cuts: vec![[0.; 2]; roads.len()], arms };
        for node in out.arms.values().filter(|n| n.len() > 2) {
            let ways: Vec<Option<Track>> = node.iter().map(|&(i, start)| tracks[i].as_ref().and_then(|t| arm(t, start))).collect();
            for (a, &(i, i_start)) in node.iter().enumerate() {
                for (b, &(j, j_start)) in node.iter().enumerate().skip(a + 1) {
                    let (Some(p), Some(q), true) = (&ways[a], &ways[b], i != j) else { continue };
                    let (r, s) = (&roads[i], &roads[j]);
                    let dot = p.along(4.).dot(q.along(4.));
                    let straight = dot < -0.9;
                    // One-way lanes diverging or merging at a split/merge node
                    // carry lane lines through instead of a crossing box.
                    let fork = r.oneway && s.oneway && dot > 0.48;
                    let merge = (r.oneway || s.oneway) && dot < if r.oneway && s.oneway && i_start != j_start { -0.68 } else if r.oneway != s.oneway { -0.75 } else { -1. };
                    if straight || fork || merge || r.roundabout && s.roundabout || rules::access(r) != rules::access(s) || r.layer != s.layer { continue; }
                    // From the node's far side, for the whole width of the other.
                    let strip = |t: &Track, own: &Road, other: &Road| Shape::from(t.ribbon(-other.width / 2., t.length(), own.width, &|_| 0.));
                    let zone = strip(p, r, s).and(&strip(q, s, r));
                    for (t, road, start) in [(p, i, i_start), (q, j, j_start)] {
                        let half = roads[road].width / 4.;
                        let inside = |d: f64| [-half, 0., half].iter().any(|&o| zone.contains(t.at(d, o)));
                        let cut = (0..=(t.length() * 4.) as usize).rev().map(|k| k as f64 / 4.).find(|&d| inside(d)).map_or(0., |d| d + 0.1);
                        let end = &mut out.cuts[road][usize::from(!start)];
                        *end = end.max(cut);
                    }
                    out.zones.push(([i, j], zone));
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tests::road;

    #[test]
    fn a_side_street_interrupts_both_and_a_bend_neither() {
        let mut roads = vec![road(&[[-50., 0.], [0., 0.]]), road(&[[0., 0.], [50., 0.]]), road(&[[0., 0.], [0., 40.]]), road(&[[50., 0.], [70., 30.]])];
        roads[2].width = 5.;
        let cuts = |roads: &[Road]| {
            let tracks: Vec<_> = roads.iter().map(|r| Track::new(&r.line)).collect();
            Junctions::new(roads, &tracks).cuts
        };
        for (is, should) in cuts(&roads).iter().flatten().zip([0., 2.5, 2.5, 0., 3.25, 0., 0., 0.]) { assert!((is - should).abs() < 0.2, "{is} {should}"); }
        roads[2].class = "service".into();
        assert_eq!(cuts(&roads), [[0.; 2]; 4]);
    }

    #[test]
    fn one_way_splits_and_merges_do_not_block_lane_lines() {
        let mut trunk = road(&[[0., 0.], [0., -60.]]);
        trunk.width = 16.;
        trunk.lanes = 5;
        let mut sb = road(&[[-12., 45.], [0., 0.]]);
        sb.oneway = true;
        let mut nb = road(&[[0., 0.], [2., 45.]]);
        nb.oneway = true;
        let mut right = road(&[[0., 0.], [18., 45.]]);
        right.oneway = true;
        right.width = 3.4;
        right.lanes = 1;
        // A crossing street meets `nb` at a right angle at its far end.
        let mut cross = road(&[[-30., 45.], [2., 45.]]);
        cross.oneway = true;
        let mut onward = road(&[[2., 45.], [30., 45.]]);
        onward.oneway = true;
        let roads = vec![trunk, sb, nb, right, cross, onward];
        let tracks: Vec<_> = roads.iter().map(|r| Track::new(&r.line)).collect();
        let j = Junctions::new(&roads, &tracks);
        // Split at (0, 0): no branch is cut or blocked.
        assert_eq!(j.cuts[0], [0., 0.]);
        assert_eq!(j.cuts[1][1], 0.);
        assert_eq!(j.cuts[2][0], 0.);
        assert_eq!(j.cuts[3][0], 0.);
        // Crossing at (2, 45): still blocked.
        assert!(j.cuts[2][1] > 2. && j.cuts[4][1] > 2., "{:?}", j.cuts);
    }
}
