//! Sometimes two OSM centrelines put opposing lanes on top of one
//! another. Use a complete row of islands across a shared canopy, checked
//! against independent lane paint. Preserve the mapped lane counts, widths
//! and junctions. Without this evidence use the original ways unchanged.
mod group;
mod noses;
use super::{apron, pieces, tapers};
use crate::graph::Network;
use map_core::{geom, Evidence, Geometry, Id, Inputs, Note, Polygon, Roads, Shape, Structure, TollFan, TollTaper, P};

pub(super) type Gate = (usize, f64, Id);

pub(super) struct Bank {
    id: Id,
    centre: P,
    width: f64,
    parts: Vec<Part>,
    registered: bool,
}

#[derive(Clone, Copy, PartialEq)]
enum Fit { Full, Compact, Registered, Measured, Shared, Divided }

struct Part {
    index: usize,
    line: Vec<P>,
    stations: Vec<f64>,
    widen: bool,
    taper: Option<TollTaper>,
}

/// Fit internal dividers. End islands and the central reservation may
/// be wider than ordinary islands and shouldn't bias the result.
fn centre(peaks: &[f64], pitch: f64) -> Option<f64> {
    let mid = peaks.iter().sum::<f64>() / peaks.len() as f64;
    let index = |i: usize| i as f64 - (peaks.len() - 1) as f64 / 2.;
    // Test regularity against the measured pitch. A few centimetres'
    // difference from a rounded OSM width adds up across a long bank.
    let slope = peaks.iter().enumerate().map(|(i, &p)| index(i) * (p - mid)).sum::<f64>()
        / (0..peaks.len()).map(|i| index(i).powi(2)).sum::<f64>();
    if (slope - pitch).abs() > 0.05 * pitch { return None; }
    peaks.iter().enumerate().all(|(i, &p)| (p - mid - index(i) * slope).abs() <= pitch * 0.23).then_some(mid)
}

fn fit(inputs: &Inputs, net: &Network, gates: &[Gate; 2], roof: &Polygon) -> Option<([Bank; 2], Vec<TollFan>)> {
    let photo = inputs.photo.as_ref()?;
    let [(i, s, _), (j, t, _)] = *gates;
    let (a, b) = (&net.roads[i], &net.roads[j]);
    if !a.oneway || !b.oneway || a.layer != b.layer || a.speed.max(b.speed) > 60 { return None; }
    let (p, dir) = geom::at(&a.line, s)?;
    let (q, other) = geom::at(&b.line, t)?;
    if dir.dot(other) > -0.98 || (q - p).dot(dir).abs() > 8. { return None; }
    if [a, b].iter().all(|r| r.lanes == 1 && r.width_evidence == Evidence::Inferred && r.speed <= 50) {
        let [first, second] = [a, b].map(|r| inputs.features.iter().find(|f| f.id == r.id));
        if !map_core::toll_photo::single_approaches([first?, second?]) { return None; }
        let pair = map_core::toll_photo::paired(photo, roof, [(p, dir), (q, other)])?;
        // Keep each through lane on an actual channel while the extra
        // pavement converges back to the original road at either end.
        let prepare = |k: usize, at: P| {
            let gate = gates[k];
            let road = &net.roads[gate.0];
            let row = pair.banks[k];
            let divided = pair.edges == map_core::TollEdges::Median;
            let approach = if divided { apron::Approach::Divided(gates[1 - k].2) } else { apron::Approach::Full };
            let fan = apron::spread(inputs, net, &pieces(net, gate.0, gate.1), gate.2, row, approach)?;
            if tapers::obstructed(inputs, &fan.apron, &road.line, road.width) { return None; }
            let centre = fan.paths().map(|[a, _]| a + row.along * fan.approach[0])
                .min_by(|a, b| a.distance(at).total_cmp(&b.distance(at)))?;
            let side = row.along.perp();
            let shift = (centre - at).dot(side);
            let (fit, limit) = if divided { (Fit::Divided, 0.75) } else { (Fit::Full, 0.55) };
            if shift.abs() > row.pitch * limit { return None; }
            Some((Bank::layout(inputs, net, gate, at + side * shift, row.along, road.width, fit)?, fan))
        };
        let (a, first) = prepare(0, p)?;
        let (b, second) = prepare(1, q)?;
        let mut fans = [first, second];
        if pair.edges == map_core::TollEdges::Median { noses::measure(photo, &mut fans); }
        return Some(([a, b], fans.into()));
    }
    let ring = roof.rings.first()?;
    let edge = ring.iter().zip(ring.iter().cycle().skip(1)).map(|(&a, &b)| b - a)
        .max_by(|a, b| a.length_squared().total_cmp(&b.length_squared()))?.try_normalize()?;
    let across = edge * edge.dot(dir.perp()).signum();
    let along = -across.perp();
    if dir.dot(along) < 0.98 || (q - p).dot(across) <= 0. { return None; }
    let slice = Shape::from(roof.clone()).clip(&[p - across * 120., p + across * 120.], true);
    let [span] = slice.as_slice() else { return None };
    let x = (span[0] - p).dot(across);
    let y = (*span.last()? - p).dot(across);
    let (left, right) = (x.max(y), -x.min(y));
    if left.min(right) <= 0. { return None; }
    if a.lanes >= 6 && (2..=3).contains(&b.lanes)
        && [a, b].iter().all(|r| r.width_evidence == Evidence::Inferred) {
        // At a bank tagged with just its through lanes, the centre
        // reservation may replace two ordinary island tips. Combining the
        // two sides of the roof can obscure the last channel beside it.
        let mut rows = [-1., 1.].into_iter().filter_map(|sign| {
            let peaks = apron::row(photo, p, along, [left, right], &[sign]);
            split(&peaks, a.lanes, [left, right])
        });
        let [wide, fan] = rows.next()?;
        if rows.any(|r| r[1].lanes != fan.lanes || (r[1].mid - fan.mid).abs() > 1.) { return None; }
        let first = p + across * wide.mid;
        let second = q + across * (fan.mid - (q - p).dot(across));
        if first.distance(p) > wide.pitch || !apron::confirms_lanes(photo, first, along, wide.pitch, wide.lanes)
            || !apron::confirms_lanes(photo, second, -along, fan.pitch, fan.lanes) { return None; }
        // Snap the through lanes to the nearest contiguous group of
        // observed channels. Keep at least one extra lane on each side.
        let spare = f64::from(fan.lanes - b.lanes) / 2.;
        let start = (spare + (q - second).dot(across) / fan.pitch).round();
        if start < 1. || start > 2. * spare - 1. { return None; }
        let through = second + across * ((start - spare) * fan.pitch);
        let apron = apron::fan(inputs, net, &pieces(net, j, t), gates[1].2, (second, -along), fan.lanes, fan.pitch)?;
        let a = Bank::new(inputs, net, gates[0], first, along, wide.pitch * f64::from(wide.lanes))?;
        let b = Bank::new(inputs, net, gates[1], through, -along, fan.pitch * f64::from(b.lanes))?;
        return Some(([a, b], vec![apron]));
    }
    if a.lanes.min(b.lanes) < 4 || (q - p).dot(dir.perp()) >= (a.width + b.width) / 2. { return None; }
    let lanes = a.lanes + b.lanes;
    let tagged = [a, b].into_iter().find(|r| r.width_evidence == Evidence::Mapped)?;
    let pitch = tagged.width / f64::from(tagged.lanes);
    if !(4. ..=6.).contains(&pitch) { return None; }
    let width = f64::from(lanes) * pitch;
    if !(0. ..=2.5 * pitch).contains(&(left + right - width)) { return None; }
    let peaks = apron::noses(photo, p, along, [left, right]);
    if peaks.len() != lanes as usize + 1 { return None; }
    let split = a.lanes as usize;
    let first = centre(&peaks[1..split], pitch)?;
    let second = centre(&peaks[split + 1..peaks.len() - 1], pitch)?;
    let gap = second - first - width / 2.;
    if !(1. ..=5.).contains(&gap) { return None; }
    // Place the reservation halfway between its nearest internal
    // dividers. Keep both banks together and reject a large discrepancy.
    let median = (peaks[split - 1] + peaks[split + 1]) / 2.;
    let shift = median - (first + (f64::from(a.lanes) * pitch + gap) / 2.);
    if shift.abs() > pitch * 0.2 || first + shift - pitch * f64::from(a.lanes) / 2. < -right
        || second + shift + pitch * f64::from(b.lanes) / 2. > left { return None; }
    let prepare = |gate: Gate, at: P, y: f64, sign: f64| {
        let r = &net.roads[gate.0];
        let measured = at + across * (y - (at - p).dot(across));
        let centre = measured + across * shift;
        if centre.distance(at) > 1.6 * pitch || !apron::confirms_lanes(photo, measured, sign * along, pitch, r.lanes) { return None; }
        Bank::new(inputs, net, gate, centre, sign * along, pitch * f64::from(r.lanes))
    };
    Some(([prepare(gates[0], p, first, 1.)?, prepare(gates[1], q, second, -1.)?], vec![]))
}

#[derive(Clone, Copy)]
struct Row {
    mid: f64,
    pitch: f64,
    lanes: u32,
}

/// Two uninterrupted rows of regularly spaced tips, with one gap twice
/// the normal spacing. Require the mapped count on the wider carriageway
/// and an outer island close to each end of the eave.
fn split(peaks: &[f64], lanes: u32, [left, right]: [f64; 2]) -> Option<[Row; 2]> {
    let mut rows = vec![];
    let mut start = 0;
    for i in 1..=peaks.len() {
        if i < peaks.len() && (4. ..=6.5).contains(&(peaks[i] - peaks[i - 1])) { continue; }
        if i - start >= 3 { rows.push(&peaks[start..i]); }
        start = i;
    }
    let [a, b] = rows.as_slice() else { return None };
    if a.len() != lanes as usize || !(6..=24).contains(&b.len()) { return None; }
    let gap = b[0] - a.last()?;
    let median = b[0] - gap / 2.;
    // Leave space for the central barrier and its shoulders.
    let row = |p: &[f64], x: f64, y: f64| {
        let lanes = p.len() as u32;
        let pitch = (y - x) / f64::from(lanes);
        if !(4. ..=6.).contains(&pitch) || p.windows(2).any(|w| (w[1] - w[0] - pitch).abs() > 0.18 * pitch) { return None; }
        Some(Row { mid: (x + y) / 2., pitch, lanes })
    };
    let first = row(a, a[0], median - 0.7)?;
    let second = row(b, median + 0.7, *b.last()?)?;
    if (gap - first.pitch - second.pitch).abs() > 1.5
        || right + a[0] > 1.5 * first.pitch || left - b.last()? > 1.5 * second.pitch { return None; }
    Some([first, second])
}

impl Bank {
    fn new(inputs: &Inputs, net: &Network, gate: Gate, centre: P, along: P, width: f64) -> Option<Self> {
        Self::layout(inputs, net, gate, centre, along, width, Fit::Full)
    }

    /// The closest contiguous group of channels carries the mapped
    /// through traffic. Never reserve a path through an island.
    pub(super) fn compact(inputs: &Inputs, net: &Network, gate: Gate, row: &TollFan) -> Option<Self> {
        let r = &net.roads[gate.0];
        let (at, _) = geom::at(&r.line, gate.1)?;
        let spare = f64::from(row.channels.checked_sub(r.lanes)?) / 2.;
        let across = row.along.perp();
        let start = (spare + (at - row.centre).dot(across) / row.pitch).round().clamp(0., 2. * spare);
        let through = row.centre + across * ((start - spare) * row.pitch);
        if through.distance(at) > row.pitch * 0.55 { return None; }
        let fit = if row.register.is_some() { Fit::Registered } else { Fit::Compact };
        Self::layout(inputs, net, gate, through, row.along, row.pitch * f64::from(r.lanes), fit)
    }

    pub(super) fn measured(inputs: &Inputs, net: &Network, gate: Gate, row: map_core::toll_photo::Channels) -> Option<Self> {
        let road = &net.roads[gate.0];
        let width = f64::from(row.count) * row.pitch;
        if road.width_evidence != Evidence::Inferred || width < road.width + 0.5 || width > crate::tags::width_limit(&road.class, road.lanes) { return None; }
        Self::layout(inputs, net, gate, row.centre, row.along, width, Fit::Measured)
    }

    fn layout(inputs: &Inputs, net: &Network, (i, at, id): Gate, centre: P, along: P, width: f64, fit: Fit) -> Option<Self> {
        let main = &net.roads[i];
        let shared = fit == Fit::Shared;
        let short = matches!(fit, Fit::Compact | Fit::Registered | Fit::Shared | Fit::Divided);
        let measured = shared || fit == Fit::Measured;
        let displaced = (measured || fit == Fit::Divided) && centre.distance(geom::at(&main.line, at)?.0) > 3.;
        let registered = fit == Fit::Registered;
        if width < main.width - 0.01 || main.width_evidence == Evidence::Mapped && (width - main.width).abs() > 0.01 { return None; }
        let mut indices: Vec<_> = pieces(net, i, at).into_iter().map(|(j, _)| j).collect();
        let n = indices.len();
        let station = |p: P| (p - centre).dot(along);
        let minimum = if displaced { 62. } else if fit == Fit::Divided { apron::DIVIDED } else if measured || short { apron::SHORT } else if main.lanes == 1 { apron::COMPACT } else { 80. };
        // Carry the transition through one adjacent lane reduction if
        // necessary. Stop before a fork or a different traffic direction.
        let mut reach = [0_f64; 2];
        for (end, sign) in reach.iter_mut().zip([-1., 1.]) {
            let far = |j: usize| {
                let r = &net.roads[j];
                if sign < 0. { (-station(r.line[0]), r.from) } else { (station(*r.line.last().unwrap()), r.to) }
            };
            let (mut d, node) = indices[..n].iter().map(|&j| far(j)).max_by(|a, b| a.0.total_cmp(&b.0))?;
            if d < minimum {
                let arms = net.arms.get(&node)?;
                if arms.len() != 2 || !main.oneway { return None; }
                let next = arms.iter().find(|a| !indices.contains(&a.road) && a.start == (sign > 0.))?;
                let r = &net.roads[next.road];
                if r.structure != Structure::Ground || r.roundabout || r.unpaved || !r.oneway || r.class != main.class || r.layer != main.layer || r.lanes > main.lanes { return None; }
                indices.push(next.road);
                d = far(next.road).0;
            }
            if d < minimum || d > 175. && !measured && (main.lanes > 3 && !registered || far(i).0 > 175.) { return None; }
            *end = d.min(if main.lanes > 3 && !registered { 160. } else { apron::MERGE });
        }
        let shift = |p: P| {
            let d = station(p);
            let limit = reach[usize::from(d > 0.)];
            if d.abs() >= limit { return p; }
            // A compact bank can be only 60 m from the split. Keep the
            // through road straight past the islands and leave room to turn.
            let straight = if measured {
                // A curved approach needs most of its length to leave
                // the normal to the eave and recover its original bend.
                (limit / 3.).clamp(18., 48.)
            } else if short { 18. } else if main.lanes == 1 { 28. } else { (limit - 52.).min(52.) };
            let t = ((d.abs() - straight) / (limit - straight)).max(0.);
            (centre + along * d).lerp(p, t * t * (3. - 2. * t))
        };
        let mut parts = vec![];
        for (k, index) in indices.into_iter().enumerate() {
            let road = &net.roads[index];
            let f = inputs.features.iter().find(|f| f.id == road.id)?;
            if f.is("lane_markings", "no") || road.left.sidewalk + road.right.sidewalk + road.left.cycle + road.right.cycle > 0. { return None; }
            let mut line = vec![shift(road.line[0])];
            for w in road.line.windows(2) {
                let outside = w.iter().all(|&p| station(p) <= -reach[0]) || w.iter().all(|&p| station(p) >= reach[1]);
                if outside { line.push(w[1]); continue; }
                let steps = (w[0].distance(w[1]) / 4.).ceil().max(1.) as usize;
                for j in 1..=steps {
                    let p = w[0].lerp(w[1], j as f64 / steps as f64);
                    let q = shift(p);
                    if q.distance(p) > 13. || (q - *line.last()?).normalize_or_zero().dot(along) < 0.9 { return None; }
                    line.push(q);
                }
            }
            // The fan already supplies the extra pavement. Only spread
            // its through lanes at the booth, never down a long approach.
            let widen = k < n && (shared || main.lanes > 3 || index == i) && road.width_evidence == Evidence::Inferred;
            let ends = [line[0], *line.last()?].map(|p| station(p).abs());
            let near = ends[0].min(ends[1]);
            let far = ends[0].max(ends[1]);
            let extra = (width - road.width) / 2.;
            // A long bank can be split exactly at the gate. In that case
            // both arms, including the one owning the node, must taper.
            let taper = if measured && widen && index == i && near >= 44. && (extra >= 4. || shared && extra > 0.) {
                // An unsplit road with room on both approaches. Return
                // the outside lanes to their own width before each fork.
                let gate = geom::project(&line, centre).0;
                TollTaper::both(geom::length(&line), gate, 22., extra)
            } else if shared && widen && near <= 0.6 && far > 36. && extra > 0. {
                // A link divider can start just beyond the booths.
                // Restore the approach width early enough to pass it,
                // or reject the whole layout if no transition fits.
                let start = 18.;
                let end = (far - 2.).min(apron::MERGE);
                let choices = (0..=15).map(|k| end - f64::from(k) * 4.);
                Some(choices.take_while(|&e| e - start >= (3. * extra).max(12.)).find_map(|e| {
                    let offsets = ends.map(|d| extra * (e - d) / (e - start));
                    let taper = TollTaper::new(offsets, Some(extra));
                    let paved = tapers::bank(&line, road.width, taper);
                    (!tapers::obstructed(inputs, &paved, &road.line, road.width)).then_some(taper)
                })?)
            } else if measured && widen && near <= 0.6 && far >= 98. && extra > 0. {
                // Keep very wide channels away from parallel roads
                // that turn back in toward the original centreline.
                let (start, end) = if extra > 6. {
                    (26., (far - 5.).min(26. + (extra * 4.).max(40.)))
                } else {
                    (66., (far - 5.).min(66. + (extra * 10.).max(44.)).min(160.))
                };
                let offsets = ends.map(|d| extra * (end - d) / (end - start));
                Some(TollTaper::new(offsets, Some(extra)))
            } else if short && widen && index != i && far > 30. && extra > 0. {
                // Restore the original approach width at the fork.
                let end = far.min(apron::MERGE);
                let offsets = ends.map(|d| extra * (end - d) / (end - 18.));
                Some(TollTaper::new(offsets, Some(extra)))
            } else if widen && index != i && near < 66. && far >= 120. && extra > 0. {
                let end = (far - 10.).min(66. + (extra * 10.).max(44.));
                let offsets = ends.map(|d| extra * (end - d) / (end - 66.));
                Some(TollTaper::new(offsets, Some(extra)))
            } else { None };
            if measured && widen && far > 175. && taper.is_none() { return None; }
            let pavement = match taper {
                Some(t) => Shape::from(tapers::bank(&line, road.width, t)),
                None => geom::stroke(&line, if widen { width } else { road.width }, geom::Cap::Butt),
            };
            if pavement.0.iter().any(|a| tapers::obstructed(inputs, a, &road.line, road.width)) { return None; }
            let stations = net.nodes[index].iter().map(|&(_, s)| {
                Some(geom::project(&line, shift(geom::at(&road.line, s)?.0)).0)
            }).collect::<Option<_>>()?;
            parts.push(Part { index, line, stations, widen, taper });
        }
        Some(Self { id, centre, width, parts, registered })
    }

    pub(super) fn apply(self, net: &mut Network, out: &mut Roads) {
        for part in self.parts {
            let road = &mut net.roads[part.index];
            for ((_, old), s) in net.nodes[part.index].iter_mut().zip(part.stations) { *old = s; }
            road.line = part.line;
            if let Some(taper) = part.taper {
                out.toll_tapers.insert(part.index, taper);
            } else if part.widen {
                road.width = self.width;
                road.width_evidence = Evidence::Detected;
            }
            net.refresh_arms(part.index);
        }
        out.toll_centres.insert(self.id, self.centre);
        out.notes.push(if self.registered {
            Note { stage: "toll-register", at: self.centre, text: format!("aligned {:.1} m of through lanes with registered passages", self.width) }
        } else {
            Note { stage: "toll-photo", at: self.centre, text: format!("aligned {:.1} m bank with measured islands", self.width) }
        });
    }
}

pub(super) fn align(inputs: &Inputs, net: &mut Network, out: &mut Roads, gates: &[Gate]) {
    if gates.len() < 2 { return; }
    for f in inputs.features.iter().filter(|f| f.is("building", "roof")) {
        let Geometry::Area(roof) = &f.geometry else { continue };
        let under: Vec<_> = gates.iter().copied().filter(|&(i, s, _)| {
            geom::at(&net.roads[i].line, s).is_some_and(|(p, _)| roof.contains(p))
        }).collect();
        if under.iter().any(|g| out.toll_centres.contains_key(&g.2)) { continue; }
        if let Ok(four) = <&[Gate; 4]>::try_from(under.as_slice()) {
            group::align(inputs, net, out, four, roof);
            continue;
        }
        let Ok(pair) = <[Gate; 2]>::try_from(under) else { continue };
        if let Some((banks, fans)) = super::register::fit(inputs, net, &pair, roof).or_else(|| fit(inputs, net, &pair, roof)) {
            for bank in banks { bank.apply(net, out); }
            out.toll_fans.extend(fans);
        }
    }
}
