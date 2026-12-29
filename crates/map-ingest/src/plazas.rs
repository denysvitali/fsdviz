//! Open-sided toll roofs on the motorway network. A toll road alone does
//! not imply physical gates. Classify the whole canopy, then place only the
//! banks supported by low-speed, multi-lane approaches beneath it.
use map_core::{geom, Evidence, Feature, Frame, Geometry, Id, Inputs, Polygon, Shape, Tags, P};

#[cfg(test)]
mod training;

fn highway(class: &str) -> bool {
    matches!(class, "motorway" | "motorway_link" | "trunk" | "trunk_link")
}

struct Bank<'a> {
    way: &'a Feature,
    at: P,
    along: P,
    lanes: u32,
    speed: u32,
}

impl Bank<'_> {
    fn small_exit(&self) -> bool {
        self.lanes == 2 && (1..=40).contains(&self.speed)
            && matches!(self.way.tag("highway"), Some("motorway_link" | "trunk_link"))
            && matches!(self.way.tag("oneway"), Some("yes" | "1" | "true" | "-1"))
    }

    fn plausible(&self) -> bool {
        let w = self.way;
        (2..=24).contains(&self.lanes) && self.speed <= 60
            && (w.is("toll", "yes") || w.tag("toll").is_none() && (self.small_exit()
                || self.lanes >= 3 && (self.speed > 0 || self.lanes >= 5 && w.is("highway", "motorway_link"))))
            && self.usable()
    }

    fn usable(&self) -> bool {
        let w = self.way;
        !matches!(w.tag("access"), Some("no" | "private"))
            && !w.is("location", "underground") && !w.is("indoor", "yes")
            // Require additional evidence for building passages. A
            // through motorway at a border can have the same kind of roof.
            && match w.tag("tunnel") {
                Some("building_passage") => self.lanes >= 4 || (1..=40).contains(&self.speed),
                None | Some("no") => true,
                _ => false,
            }
            && ["bridge", "cutting", "disused", "abandoned"].iter().all(|key| w.tag(key).is_none_or(|v| v == "no"))
    }
}

struct Site<'a> {
    roof: &'a Feature,
    outline: &'a Polygon,
    metre: f64,
    banks: Vec<Bank<'a>>,
    other_use: bool,
}

type Features = [f64; 14];

impl Site<'_> {
    /// Distance from the actual footprint, including the closing edge.
    fn near(&self, p: P, metres: f64) -> bool {
        let r = &self.outline.rings[0];
        let d = metres * self.metre;
        self.outline.contains(p) || geom::project(r, p).1 <= d || geom::project(&[r[r.len()-1], r[0]], p).1 <= d
    }

    /// Across and along traffic, in true metres.
    fn span(&self) -> P {
        let along = self.banks[0].along;
        let mut lo = P::splat(f64::INFINITY);
        let mut hi = -lo;
        for &p in &self.outline.rings[0] {
            let q = P::new(p.dot(along.perp()), p.dot(along));
            lo = lo.min(q);
            hi = hi.max(q);
        }
        (hi - lo) / self.metre
    }

    fn features(&self) -> Features {
        let span = self.span();
        let b = &self.banks;
        let flag = |yes: bool| f64::from(yes);
        [
            1.,
            flag(b.iter().any(|r| r.way.tag("highway").is_some_and(|s| s.ends_with("_link")))),
            flag(self.other_use),
            flag(b.iter().any(|r| (1..=60).contains(&r.speed))),
            flag(b.iter().any(|r| r.speed >= 80)),
            flag(b.iter().any(|r| r.way.is("covered", "yes"))),
            f64::from(b[0].lanes.min(6)) / 6.,
            (b.len().min(4) as f64 - 1.) / 3.,
            (span.x / span.y.max(1.)).ln().clamp(-2., 2.),
            (span.y / 20.).min(2.),
            // A short roof crossing aligned banks differs from a long
            // road covering or a building above a crossing of two roads.
            flag(b.len() > 1 && b.iter().all(|r| r.along.dot(b[0].along).abs() > 0.965)),
            1. - (span.y.max(1.) / 12.).ln().abs().min(1.),
            flag(b.iter().any(|r| r.way.is("bridge", "yes") || r.way.is("tunnel", "yes"))),
            flag(b.iter().any(|r| r.lanes >= 3)),
        ]
    }

    fn eligible(&self) -> bool {
        let span = self.span();
        // A disused row of gates can still have its roof across two
        // ordinary through lanes. Accept a small bank only on slow
        // one-way links with a roof sized for that bank. Allow for
        // six metres per lane and four metres at either eave.
        let compact = self.banks[0].lanes == 2 && self.banks.iter().all(|b| b.way.tag("highway").is_some_and(|h| h.ends_with("_link")))
            && span.x <= 8. + 6. * self.banks.iter().map(|b| f64::from(b.lanes)).sum::<f64>();
        self.canopy(span)
            && span.x >= 2.8 * f64::from(self.banks[0].lanes)
            && self.banks.iter().any(|b| (b.lanes >= 3 || compact && b.small_exit()) && b.plausible())
    }

    fn canopy(&self, span: P) -> bool {
        !self.other_use && (4. ..=35.).contains(&span.y) && span.x > span.y
            && !self.roof.is("disused", "yes") && !self.roof.is("abandoned", "yes")
            && !self.roof.is("amenity", "fuel")
    }

    /// A link beside a multi-lane stop may bypass the payment area.
    /// Extend a positive canopy classification to both links only
    /// when a complete row and sustained painted lines support each.
    fn shared(&self, photo: &map_core::Photo) -> bool {
        let [a, b, c, d] = self.banks.as_slice() else { return false };
        let link = |bank: &Bank| bank.way.tag("highway").is_some_and(|h| h.ends_with("_link"));
        if !self.eligible() || self.banks.iter().filter(|b| link(b)).count() != 2 { return false; }
        if self.banks.iter().any(|b| {
            let w = b.way;
            if !b.usable() || w.tag("toll").is_some_and(|v| v != "yes") || w.is("lane_markings", "no") { return true; }
            if !link(b) { return !b.plausible(); }
            b.lanes > 2 || !(1..=60).contains(&b.speed)
                || !matches!(w.tag("oneway"), Some("yes" | "1" | "true" | "-1"))
        }) { return false; }
        let ways = [a, b, c, d].map(|b| {
            let dir = if b.way.is("oneway", "-1") { -b.along } else { b.along };
            (b.at, dir, b.lanes.max(1))
        });
        map_core::toll_photo::shared(photo, self.outline, ways).is_some()
    }

    /// These links have no tag supporting a particular number of lanes.
    /// Use the site only to request imagery until both banks are measured.
    fn uncounted(&self) -> Option<[(P, P); 2]> {
        let [a, b] = self.banks.as_slice() else { return None };
        if !self.canopy(self.span()) || a.along.dot(b.along) > -0.98 { return None; }
        [a, b].iter().all(|r| {
            let w = r.way;
            matches!(w.tag("highway"), Some("motorway_link" | "trunk_link"))
                && matches!(w.tag("toll"), None | Some("yes")) && w.is("oneway", "yes") && (1..=50).contains(&r.speed)
                && !w.tags.keys().any(|k| k.split(':').any(|s| s == "lanes" || s == "width"))
                && !w.is("lane_markings", "no") && w.tag("est_width").is_none() && r.usable()
        }).then_some([(a.at, a.along), (b.at, b.along)])
    }

    /// One mapped stop can serve a whole plaza. Complete a pair only if
    /// the stop belongs to one of two distinct, opposing toll roads.
    fn opposite(&self, point: P, measured: bool) -> Option<&Bank<'_>> {
        let [a, b] = self.banks.as_slice() else { return None };
        if !self.near(point, 1.) || ![a, b].iter().all(|r| (measured || r.plausible() && r.way.is("toll", "yes"))
            && r.speed > 0 && r.way.is("oneway", "yes")) { return None; }
        let offset = (b.at - a.at) / self.metre;
        if a.along.dot(b.along) > -0.98 || offset.dot(a.along.perp()) < 8.
            || offset.dot(a.along).abs() > 8. { return None; }
        let matches = |r: &Bank| {
            let delta = (point - r.at) / self.metre;
            delta.length() <= 6. && delta.dot(r.along.perp()).abs() <= 1.
        };
        match (matches(a), matches(b)) {
            (true, false) => Some(b),
            (false, true) => Some(a),
            _ => None,
        }
    }
}

fn candidates<'a>(frame: &Frame, features: &'a [Feature]) -> Vec<Site<'a>> {
    let roofs = features.iter().filter_map(|f| match &f.geometry {
        Geometry::Area(a) if f.is("building", "roof") && a.area() > 1. => Some((f, a)),
        _ => None,
    }).collect::<Vec<_>>();
    if roofs.is_empty() { return vec![]; }
    let roads = features.iter().filter_map(|f| match &f.geometry {
        Geometry::Line(nodes) if f.tag("highway").is_some_and(highway) => {
            let line: Vec<_> = nodes.iter().map(|n| n.1).collect();
            Some((f, geom::bounds(&line), line))
        }
        _ => None,
    }).collect::<Vec<_>>();
    if roads.is_empty() { return vec![]; }
    let controls: Vec<_> = features.iter().filter_map(|f| match f.geometry {
        Geometry::Point(p) if f.is("barrier", "border_control") => Some((p, 80.)),
        Geometry::Point(p) if f.is("highway", "toll_gantry") => Some((p, 8.)),
        _ => None,
    }).collect();
    let mut out = vec![];
    for (roof, outline) in roofs {
        let bounds = outline.bounds();
        let centre = (bounds[0] + bounds[1]) * 0.5;
        let metre = frame.metre(centre);
        let mut banks: Vec<Bank> = vec![];
        let mut shape = None;
        for &(way, bbox, ref line) in &roads {
            if !geom::overlaps(bounds, bbox) { continue; }
            let shape = shape.get_or_insert_with(|| Shape::from(outline.clone()));
            for part in shape.clip(line, true) {
                let n = geom::length(&part);
                if n < 0.1 * metre { continue; }
                let Some((p, along)) = geom::at(&part, n / 2.) else { continue };
                // A way can end at the booth. Bisect the full chord through
                // the roof first, then snap the midpoint back to the road.
                let reach = along * bounds[0].distance(bounds[1]);
                let chord = shape.clip(&[p - reach, p + reach], true);
                let Some(c) = chord.iter().find(|c| geom::project(c, p).1 < 0.01) else { continue };
                let Some((mid, _)) = geom::at(c, geom::length(c) / 2.) else { continue };
                let (station, distance) = geom::project(line, mid);
                if distance > 2. * metre { continue; }
                let Some((at, along)) = geom::at(line, station) else { continue };
                if !outline.contains(at) { continue; }
                let count = |key| way.tag(key).and_then(|v| v.trim().parse().ok()).unwrap_or_default();
                banks.push(Bank { way, at, along, lanes: count("lanes"), speed: count("maxspeed") });
            }
        }
        if banks.is_empty() { continue; }
        banks.sort_by_key(|b| (std::cmp::Reverse(b.lanes), !b.plausible(), b.way.id));
        let mut site = Site { roof, outline, metre, banks: vec![], other_use: false };
        for bank in banks {
            if !site.banks.iter().any(|b| b.at.distance(bank.at) < 2.5 * metre) { site.banks.push(bank); }
        }
        site.other_use = controls.iter().any(|&(p, radius)| site.near(p, radius));
        out.push(site);
    }
    out
}

// L2-regularized logistic regression. See training::train_plazas.
const WEIGHTS: Features = [
    -1.306786, 1.503879, -1.133097, 0.637057, -1.134769, 0.279711, 1.024353,
    -0.449625, 0.042085, -1.711908, 1.298310, 2.336723, -1.597782, 1.137089,
];
const THRESHOLD: f64 = 0.8;

fn predict(weights: Features, x: Features) -> f64 {
    let score = weights.iter().zip(x).map(|(w, value)| w * value).sum::<f64>();
    1. / (1. + (-score).exp())
}

/// Reserve the same photo margin for likely missing stops as for mapped
/// ones. This runs before imagery is fetched, so it cannot rely on paint.
pub(super) fn photo_points(frame: &Frame, features: &[Feature]) -> Vec<P> {
    let mut points = vec![];
    for site in candidates(frame, features) {
        if predict(WEIGHTS, site.features()) < THRESHOLD { continue; }
        let uncounted = site.uncounted().is_some();
        if !uncounted && !site.eligible() { continue; }
        for bank in site.banks.iter().filter(|b| uncounted || b.plausible()) {
            if !features.iter().any(|f| f.is("barrier", "toll_booth")
                && matches!(f.geometry, Geometry::Point(p) if p.distance(bank.at) <= 6. * site.metre)) {
                points.push(bank.at);
            }
        }
    }
    points
}

/// Infer missing toll nodes before roads, paint and scenery are built.
/// Some ticket windows sit on a pedestrian path close to a road.
/// Inherit an explicit vehicle prohibition only from a way sharing
/// the node and never through a junction with a vehicle entrance.
fn pedestrian_gates(features: &mut [Feature]) {
    let restricted: Vec<_> = features.iter().enumerate().filter_map(|(i, gate)| {
        if !gate.toll_stop() || gate.id != Id::new(map_core::Kind::OsmNode, gate.id.number())
            || ["motor_vehicle", "vehicle", "motorcar", "bus", "hgv", "psv"].iter().any(|k| gate.tag(k).is_some()) { return None; }
        let mut path = false;
        for way in features.iter().filter(|w| w.tag("highway").is_some()) {
            let Geometry::Line(nodes) = &way.geometry else { continue };
            if !nodes.iter().any(|n| n.0 == gate.id.number()) { continue; }
            if !matches!(way.tag("highway"), Some("footway" | "pedestrian" | "cycleway" | "path" | "steps"))
                || !way.is("motor_vehicle", "no")
                || ["motorcar", "bus", "hgv", "psv"].iter().any(|mode| way.tag(mode).is_some()) { return None; }
            path = true;
        }
        path.then_some(i)
    }).collect();
    for i in restricted { features[i].tags.insert("motor_vehicle".into(), "no".into()); }
}

/// Keep each mapped booth. A different carriageway under the same roof
/// may legitimately be free.
pub fn recognize_plazas(inputs: &mut Inputs) {
    pedestrian_gates(&mut inputs.features);
    let mut extra = vec![];
    for site in candidates(&inputs.frame, &inputs.features) {
        if predict(WEIGHTS, site.features()) < THRESHOLD { continue; }
        let existing: Vec<_> = inputs.features.iter().filter_map(|f| match f.geometry {
            Geometry::Point(p) if f.is("barrier", "toll_booth") && site.near(p, 12.) => Some((p, f.evidence)),
            _ => None,
        }).collect();
        let missing: Vec<_> = if inputs.photo.as_ref().is_some_and(|photo| site.shared(photo)) {
            // Preserve mapped gates on any subset of the four roads.
            // An unmatched stop under the roof makes the fit ambiguous.
            // A service booth outside the roof can remain independent.
            let matches = |p: P, bank: &Bank| {
                let d = (p - bank.at) / site.metre;
                d.dot(bank.along.perp()).abs() < 1.5 && d.dot(bank.along).abs() < 12.
            };
            if existing.iter().any(|&(p, _)| site.near(p, 1.)
                && site.banks.iter().filter(|b| matches(p, b)).count() != 1) { continue; }
            site.banks.iter().filter(|b| !existing.iter().any(|&(p, _)| matches(p, b))).collect()
        } else {
            if existing.len() > 1 { continue; }
            let measured = site.uncounted().is_some_and(|ways| inputs.photo.as_ref()
                .is_some_and(|photo| map_core::toll_photo::paired(photo, site.outline, ways).is_some()));
            if !measured && !site.eligible() { continue; }
            match existing.as_slice() {
                [] => site.banks.iter().filter(|b| measured || b.plausible()).collect(),
                [(p, Evidence::Mapped)] => site.opposite(*p, measured).into_iter().collect(),
                _ => continue,
            }
        };
        for bank in missing {
            let (lat, lon) = inputs.frame.unproject(bank.at);
            extra.push(Feature {
                id: Id::derived("toll_booth", lat, lon),
                source: site.roof.source,
                evidence: Evidence::Inferred,
                geometry: Geometry::Point(bank.at),
                tags: Tags::from([("barrier".into(), "toll_booth".into())]),
            });
        }
    }
    if extra.is_empty() { return; }
    extra.sort_by_key(|f| f.id);
    extra.dedup_by_key(|f| f.id);
    inputs.features.extend(extra);
    inputs.features.sort_by_key(|f| f.id);
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_core::{fixture, Kind};

    fn feature(id: u64, text: &str, geometry: Geometry) -> Feature {
        let kind = if matches!(geometry, Geometry::Point(_)) { Kind::OsmNode } else { Kind::OsmWay };
        let tags = text.split_whitespace().filter_map(|s| s.split_once('=')).map(|(k,v)| (k.into(), v.into())).collect();
        Feature { id: Id::new(kind, id), geometry, source: 0, evidence: Evidence::Mapped, tags }
    }

    fn plaza(tags: &str) -> Inputs {
        let mut inputs = fixture::town();
        let bank = format!("highway=motorway_link lanes=6 maxspeed=40 oneway=yes {tags}");
        let point = |x| ((x + 100.) as u64, P::new(x, 0.));
        inputs.features = vec![
            feature(1, "building=roof", Geometry::Area(Polygon::rectangle([P::new(-5., -20.), P::new(5., 20.)]))),
            feature(2, &bank, Geometry::Line(vec![point(-80.), point(0.)])),
            feature(3, &bank, Geometry::Line(vec![point(0.), point(60.)])),
        ];
        inputs
    }

    #[test]
    fn training_accepts_an_offset_stop_only_on_the_road_beneath_the_roof() {
        for (x, node, expected) in [(-9., 42, true), (-14., 42, false), (-14., 7, true), (-19., 7, false)] {
            let mut inputs = plaza("toll=yes");
            let Geometry::Line(line) = &mut inputs.features[1].geometry else { unreachable!() };
            line.insert(1, (7, P::new(x, 0.)));
            let stop = feature(node, "barrier=toll_booth", Geometry::Point(P::new(x, if node == 7 { 0. } else { 8. })));
            let sites = candidates(&inputs.frame, &inputs.features);
            assert_eq!(sites.len(), 1);
            assert_eq!(training::labels_site(&sites[0], &stop), expected);
        }
    }

    #[test]
    fn a_ticket_window_on_a_footpath_is_not_a_motorway_gate() {
        let mut inputs = fixture::town();
        let point = feature(4, "barrier=toll_booth", Geometry::Point(P::ZERO));
        let path = feature(5, "highway=footway motor_vehicle=no", Geometry::Line(vec![(3, P::Y * 10.), (4, P::ZERO)]));
        for (id, keep) in [(8, false), (4, true)] {
            let road = feature(6, "highway=service", Geometry::Line(vec![(id, P::ZERO), (7, P::X * 10.)]));
            inputs.features = vec![point.clone(), path.clone(), road];
            recognize_plazas(&mut inputs);
            assert_eq!(inputs.features[0].toll_stop(), keep);
        }
        inputs.features = vec![point, path];
        inputs.features[0].tags.insert("motor_vehicle".into(), "yes".into());
        recognize_plazas(&mut inputs);
        assert!(inputs.features[0].toll_stop());
    }

    #[test]
    fn split_banks_get_one_stable_inferred_node_even_without_a_fee_tag() {
        let mut inputs = plaza("");
        recognize_plazas(&mut inputs);
        let first = inputs.features.clone();
        recognize_plazas(&mut inputs);
        assert_eq!(inputs.features, first);
        assert_eq!(first.len(), 4);
        assert!(first.windows(2).all(|p| p[0].id < p[1].id));
        let f = &first[3];
        assert_eq!(f.evidence, Evidence::Inferred);
        assert!(f.is("barrier", "toll_booth"));
        assert!(matches!(f.geometry, Geometry::Point(p) if p.length() < 0.01));
    }

    #[test]
    fn a_small_slow_exit_is_distinct_from_a_former_mainline_plaza() {
        for (tags, count) in [
            ("lanes=2", 1), ("lanes=2 toll=no", 0), ("lanes=2 oneway=no", 0),
            ("lanes=2 maxspeed=80", 0), ("lanes=2 highway=motorway toll=yes", 0),
        ] {
            let mut inputs = plaza(tags);
            inputs.features[0].geometry = Geometry::Area(Polygon::rectangle([P::new(-5., -8.), P::new(5., 8.)]));
            recognize_plazas(&mut inputs);
            assert_eq!(inputs.features.iter().filter(|f| f.is("barrier", "toll_booth")).count(), count, "{tags}");
        }
    }

    #[test]
    fn explicit_controls_and_removals_override_a_plausible_roof() {
        let mut passage = plaza("tunnel=building_passage");
        recognize_plazas(&mut passage);
        assert_eq!(passage.features.len(), 4);
        for text in ["toll=no", "bridge=yes", "tunnel=yes", "location=underground", "access=private",
            "disused=yes", "maxspeed=110", "lanes=2", "tunnel=building_passage lanes=3 maxspeed=60 toll=yes"] {
            let mut inputs = plaza(text);
            recognize_plazas(&mut inputs);
            assert_eq!(inputs.features.len(), 3, "{text}");
        }
        for text in ["highway=toll_gantry", "barrier=border_control", "barrier=toll_booth"] {
            let mut inputs = plaza("toll=yes");
            inputs.features.insert(0, feature(8, text, Geometry::Point(P::new(1., 0.))));
            recognize_plazas(&mut inputs);
            assert_eq!(inputs.features.len(), 4, "{text}");
        }
        let mut inputs = plaza("toll=yes");
        inputs.features.remove(0);
        recognize_plazas(&mut inputs);
        assert_eq!(inputs.features.len(), 2);
    }

    #[test]
    fn a_likely_uncounted_pair_requests_photos_but_alone_cannot_create_gates() {
        let mut inputs = plaza("toll=yes");
        inputs.features[0].geometry = Geometry::Area(Polygon::rectangle([P::new(-6., -18.), P::new(6., 35.)]));
        for f in &mut inputs.features { f.tags.remove("lanes"); }
        inputs.features.push(feature(9, "highway=motorway_link toll=yes maxspeed=40 oneway=yes",
            Geometry::Line(vec![(15, P::new(90., 20.)), (16, P::new(-90., 20.))])));
        let points = photo_points(&inputs.frame, &inputs.features);
        assert_eq!(points.len(), 2);
        assert!(points.iter().any(|p| p.length() < 0.01));
        assert!(points.iter().any(|p| p.distance(P::new(0., 20.)) < 0.01));
        inputs.photo = None;
        recognize_plazas(&mut inputs);
        assert_eq!(inputs.features.len(), 4);
        for f in &mut inputs.features { f.tags.remove("toll"); }
        assert_eq!(photo_points(&inputs.frame, &inputs.features).len(), 2);
        recognize_plazas(&mut inputs);
        assert_eq!(inputs.features.len(), 4);
        inputs.features[3].tags.insert("toll".into(), "no".into());
        assert!(photo_points(&inputs.frame, &inputs.features).is_empty());
    }

    #[test]
    fn one_mapped_bank_can_only_complete_a_pair_of_opposing_toll_roads() {
        for (tags, stop, count) in [
            ("", P::new(2., 0.), 2), ("toll=no", P::ZERO, 1), ("oneway=no", P::ZERO, 1),
            ("", P::new(0., 7.), 1), ("", P::new(10., 0.), 1), ("maxspeed=90", P::ZERO, 1),
        ] {
            let mut inputs = plaza("toll=yes");
            inputs.features.push(feature(4, &format!("highway=motorway_link lanes=3 toll=yes oneway=yes maxspeed=40 {tags}"),
                Geometry::Line(vec![(11, P::new(70., 15.)), (12, P::new(-70., 15.))])));
            let original = feature(5, "barrier=toll_booth", Geometry::Point(stop));
            inputs.features.push(original.clone());
            recognize_plazas(&mut inputs);
            let first = inputs.features.clone();
            recognize_plazas(&mut inputs);
            assert_eq!(first, inputs.features);
            assert!(first.contains(&original));
            assert_eq!(first.iter().filter(|f| f.is("barrier", "toll_booth")).count(), count, "{tags} {stop:?}");
            if count == 2 {
                assert!(first.iter().any(|f| f.evidence == Evidence::Inferred
                    && matches!(f.geometry, Geometry::Point(p) if p.distance(P::new(0.,15.)) < 0.01)));
            }
        }
    }

    #[test]
    fn adjacent_free_roads_do_not_inherit_payment_lanes() {
        let mut inputs = plaza("toll=yes");
        inputs.features.push(feature(4, "highway=motorway toll=no lanes=3 maxspeed=40",
            Geometry::Line(vec![(11, P::new(70., 15.)), (12, P::new(-70., 15.))])));
        recognize_plazas(&mut inputs);
        let gates: Vec<_> = inputs.features.iter().filter(|f| f.is("barrier", "toll_booth")).collect();
        assert_eq!(gates.len(), 1);
        assert!(matches!(gates[0].geometry, Geometry::Point(p) if p.y.abs() < 0.01));
    }
}
