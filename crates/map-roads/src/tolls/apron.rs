//! A way under a roof can carry the count of *through* lanes, with many
//! more physical payment channels alongside. Look for repeated painted
//! island noses on the open apron, then require independent longitudinal
//! paint in the aerial image. Keep the through lanes in the road graph.
use super::{bands, banks::Bank, compact, spacing};
use crate::graph::Network;
use map_core::toll_photo::Channels;
use map_core::{geom, Geometry, Id, Inputs, Photo, Polygon, Shape, TollEdges, TollFan, P};

/// By here the extra channels have returned to the mapped through road.
pub(super) const MERGE: f64 = 90.;

/// Twenty metres for the near guides and at least 24 m to merge.
pub(super) const SHORT: f64 = 44.;

/// Minimum unbranched length of a compact single-lane connection.
/// Includes 22 m to merge beyond the measured island paths.
pub(super) const COMPACT: f64 = TollFan::REACH + 22.;

/// A strip wider than a lane line and brighter than the asphalt on
/// either side. Look both ways since part of a plaza can be in shadow.
pub(super) fn noses(photo: &Photo, centre: P, along: P, reach: [f64; 2]) -> Vec<f64> {
    row(photo, centre, along, reach, &[-1., 1.])
}

pub(super) use map_core::toll_photo::islands as row;

#[derive(Debug, Clone, Copy)]
struct Grid {
    pitch: f64,
    shift: f64,
    // Number of extra channels left and right of the tagged through lanes.
    extra: [i32; 2],
}

impl Grid {
    fn channels(self, lanes: u32) -> u32 {
        lanes + (self.extra[0] + self.extra[1]) as u32
    }
}

/// Fit the common spacing to both sides. Allow some displacement between
/// image and centreline, but always align the final bank with traffic.
/// The outermost island alone is insufficient evidence for another lane.
fn fit(peaks: &[f64], reach: [f64; 2], lanes: u32) -> Option<Grid> {
    if peaks.len() < 6 { return None; }
    let mut best = None;
    let mut highest = 0.;
    for k in 78..=119 {
        let pitch = f64::from(k) * 0.05;
        let half = f64::from(lanes) * 0.5;
        if reach.iter().any(|&r| r < half * pitch) { continue; }
        for s in -13..=13 {
            let shift = f64::from(s) * 0.2;
            let quality = |index: f64| {
                let y = shift + index * pitch;
                let error = peaks.iter().map(|p| (y - p).abs() / 1.35).fold(1., f64::min);
                1. - error * error
            };
            let mut extra = [0; 2];
            if lanes <= 3 {
                for (i, sign) in [1., -1.].into_iter().enumerate() {
                    for steps in 1..=10 {
                        let at = half + f64::from(steps);
                        if at * pitch > reach[i] || quality(sign * at) < 0.12 { break; }
                        extra[i] = steps;
                    }
                }
                if extra.contains(&0) { continue; }
            }
            let layout = Grid { pitch, shift, extra };
            let channels = layout.channels(lanes);
            if !(6..=24).contains(&channels) { continue; }
            let start = half + f64::from(extra[0]);
            let mut sum = 0.;
            let mut n = 0;
            for i in 0..=channels {
                let q = quality(start - f64::from(i));
                if q > 0. { n += 1; }
                sum += q;
            }
            let score = sum - shift.abs() * 0.15;
            if n * 4 >= 3 * (channels + 1) && sum >= 0.57 * f64::from(channels + 1) && score > highest {
                best = Some(layout);
                highest = score;
            }
        }
    }
    best
}

/// At least three different boundaries also need a repeated classifier
/// response on the approach away from the wide portions of the noses.
pub(super) fn confirms_lanes(photo: &Photo, centre: P, along: P, pitch: f64, lanes: u32) -> bool {
    confirmed(photo, centre, along, Grid { pitch, shift: 0., extra: [0, 0] }, lanes)
}

fn confirmed(photo: &Photo, centre: P, along: P, grid: Grid, lanes: u32) -> bool {
    let n = grid.channels(lanes);
    let mid = grid.shift + f64::from(grid.extra[0] - grid.extra[1]) * grid.pitch * 0.5;
    let width = grid.pitch * f64::from(n);
    let mut seen = vec![0; n as usize - 1];
    for sign in [-1., 1.] {
        for i in (35..=59).step_by(2) {
            let point = centre + along * (sign * f64::from(i)) + along.perp() * mid;
            let lines = map_core::toll_photo::dividers(photo, point, along, width);
            for (k, count) in seen.iter_mut().enumerate() {
                let y = width / 2. - (k + 1) as f64 * grid.pitch;
                if lines.iter().any(|l| (l.left - y).abs() < 1.) { *count += 1; }
            }
        }
    }
    seen.iter().filter(|&&c| c >= 2).count() >= (n as usize / 3).max(3)
}

pub(super) enum Measurement {
    Width(f64),
    Bank(Bank),
    Fan(Box<TollFan>, Option<Bank>),
}

pub(super) fn detect(inputs: &Inputs, net: &Network, parts: &[(usize, f64)], id: Id, reach: [f64; 2]) -> Option<Measurement> {
    let (i, station) = parts[0];
    let road = &net.roads[i];
    let photo = inputs.photo.as_ref()?;
    if road.speed > 60 || reach[0] + reach[1] < 24. { return None; }
    let (centre, along) = geom::at(&road.line, station)?;
    let roof = inputs.features.iter().find_map(|w| match &w.geometry {
        Geometry::Area(a) if w.is("building", "roof") && a.contains(centre) => Some(a),
        _ => None,
    })?;
    // Follow the eave, independent of the bend on either approach.
    let ring = &roof.rings[0];
    let edge = ring.iter().zip(ring.iter().cycle().skip(1)).map(|(a, b)| b - a)
        .max_by(|a, b| a.length_squared().total_cmp(&b.length_squared()))?.try_normalize()?;
    let normal = edge.perp() * edge.perp().dot(along).signum();
    if normal.dot(along) < 0.98 { return None; }
    let peaks = noses(photo, centre, normal, reach);
    let marked = || {
        if !road.oneway { return None; }
        let Some(grid) = fit(&peaks, reach, road.lanes) else {
            if !(3..=5).contains(&road.lanes) { return None; }
            let near = ring.iter().map(|p| (centre - p).dot(normal)).fold(0., f64::max);
            if !(2. ..=22.).contains(&near) { return None; }
            let (shift, count, pitch) = compact::row(photo, centre - normal * near, normal, reach, road.lanes)?;
            let row = Channels { centre: centre + normal.perp() * shift, along: normal, count, pitch };
            let mut fan = spread(inputs, net, parts, id, row, Approach::Short)?;
            let bank = Bank::compact(inputs, net, (i, station, id), &fan)?;
            bands::extend(inputs, net, road, &mut fan);
            return Some(Measurement::Fan(Box::new(fan), Some(bank)));
        };
        if !confirmed(photo, centre, normal, grid, road.lanes) { return None; }
        let channels = grid.channels(road.lanes);
        let width = grid.pitch * f64::from(channels);
        if channels == road.lanes { return Some(Measurement::Width(width)); }

        // Additional payment channels are possible only at a single stop,
        // with an unbranched approach on each side. Never spread them across
        // individually mapped gates or an unrelated building.
        let mid = centre + along.perp() * (f64::from(grid.extra[0] - grid.extra[1]) * grid.pitch * 0.5);
        fan(inputs, net, parts, id, (mid, along), channels, grid.pitch).map(|fan| Measurement::Fan(Box::new(fan), None))
    };
    marked().or_else(|| {
        // On pale concrete the thin longitudinal stripes can disappear.
        // The repeated equipment on both sides still gives a spacing for
        // a known lane count. Never infer more lanes from texture alone.
        let row = spacing::measure(photo, centre, normal, reach, &peaks, road.lanes)?;
        let shift = row.centre.distance(centre);
        if shift > row.pitch * 0.55 && !confirms_lanes(photo, row.centre, normal, row.pitch, row.count) { return None; }
        if !road.oneway {
            if shift > 0.8 || road.forward == 0 || road.forward >= road.lanes { return None; }
            // A count on a two-way link alone doesn't place the divide.
            let way = inputs.features.iter().find(|f| f.id == road.id)?;
            let known = |key, count| way.tag(key).and_then(|s| s.trim().parse::<u32>().ok()) == Some(count);
            if !known("lanes:forward", road.forward) && !known("lanes:backward", road.lanes - road.forward) { return None; }
        }
        // A second independent stop on this stretch fixes its own
        // alignment. Do not move its lanes to suit the current roof.
        if inputs.features.iter().any(|f| {
            let Geometry::Point(p) = f.geometry else { return false };
            f.id != id && f.toll_stop() && parts.iter().any(|&(j, _)| geom::project(&net.roads[j].line, p).1 < 0.6)
        }) { return None; }
        let bank = Bank::measured(inputs, net, (i, station, id), row)?;
        Some(Measurement::Bank(bank))
    })
}

pub(super) fn fan(inputs: &Inputs, net: &Network, parts: &[(usize, f64)], id: Id, (mid, along): (P, P), channels: u32, pitch: f64) -> Option<TollFan> {
    spread(inputs, net, parts, id, Channels { centre: mid, along, count: channels, pitch }, Approach::Full)
}

/// At a short divided plaza there can be a junction just outside
/// either apron. Keep both junctions in place and reserve at least
/// 15 m beyond the 20 m of straight lanes for the final taper.
pub(super) const DIVIDED: f64 = 35.;

#[derive(Clone, Copy)]
pub(super) enum Approach {
    Short,
    Full,
    /// Both stops are being realigned together. A mapped point can
    /// fall on the wrong side of the photographed central island.
    Divided(Id),
}

pub(super) fn spread(inputs: &Inputs, net: &Network, parts: &[(usize, f64)], id: Id, row: Channels, approach: Approach) -> Option<TollFan> {
    let Channels { centre: mid, along, count: channels, pitch } = row;
    let (i, station) = parts[0];
    let road = &net.roads[i];
    let (centre, direction) = geom::at(&road.line, station)?;
    if along.dot(direction) < 0.98 { return None; }
    let width = pitch * f64::from(channels);
    let endpoint = |sign: f64| {
        let (p, dir, d) = parts.iter().filter_map(|&(j, gate)| {
            let line = &net.roads[j].line;
            let s = (gate + MERGE * sign).clamp(0., geom::length(line));
            let (p, dir) = geom::at(line, s)?;
            Some((p, dir, (s - gate) * sign))
        }).max_by(|a, b| a.2.total_cmp(&b.2))?;
        let minimum = match approach {
            Approach::Divided(_) => DIVIDED,
            Approach::Short => SHORT,
            Approach::Full if road.lanes == 1 => COMPACT,
            Approach::Full => 62.,
        };
        if d < minimum || along.dot(dir) < 0.92 || (p - centre).dot(along.perp()).abs() > 12. { return None; }
        let half = dir.perp() * (0.5 * road.width);
        Some([p + half, p - half])
    };
    let [a, b] = endpoint(-1.)?;
    let [c, d] = endpoint(1.)?;
    // Carry the asphalt through the guides up to the final merge.
    let partner = match approach { Approach::Divided(id) => Some(id), _ => None };
    let edges = if partner.is_some() { TollEdges::Median }
        else if road.lanes == 1 { TollEdges::Both } else { TollEdges::InteriorOnly };
    let approach = [[a, b], [c, d]].map(|ends| {
        let [near, far] = ends.map(|p| (p - mid).dot(along).abs());
        if matches!(approach, Approach::Short | Approach::Divided(_)) { (near.min(far) - 24.).clamp(20., TollFan::REACH) }
        else if edges == TollEdges::Both { (near.min(far) - 10.).clamp(TollFan::REACH, 54.) }
        else { TollFan::REACH }
    });
    let side = along.perp() * (width * 0.5 + if edges == TollEdges::Both { 0.9 } else { 0. });
    let [before, after] = approach.map(|d| along * d);
    let mut ring = vec![a, b, mid - before - side, mid + after - side, d, c];
    let median = |sign, reach, end| {
        partner?;
        super::paving::median(inputs.photo.as_ref()?, mid + side, along * sign, along.perp(), reach, end)
    };
    ring.extend(median(1., approach[1], c));
    ring.extend([mid + after + side, mid - before + side]);
    ring.extend(median(-1., approach[0], a));
    let apron = Polygon::new(vec![ring]);
    for f in &inputs.features {
        match &f.geometry {
            Geometry::Point(p) if f.id != id && Some(f.id) != partner && f.is("barrier", "toll_booth") && apron.contains(*p) => return None,
            Geometry::Area(a) if f.tag("building").is_some_and(|v| v != "roof" && v != "no")
                && geom::overlaps(a.bounds(), apron.bounds())
                && !Shape::from(a.clone()).and(&apron.clone().into()).is_empty() => return None,
            _ => {}
        }
    }
    Some(TollFan { booth: id, register: None, centre: mid, along, channels, pitch, edges, approach, merges: [None; 2], bars: vec![], noses: vec![], apron })
}
