//! What OpenStreetMap's tags and local rules say about a road's cross-section.
use map_core::{Country, Divider, Evidence, Road, Side, Structure, Tags};

/// Moving lanes, metres. None for ways that cars don't use.
fn lane_width(kind: &str, country: Country) -> Option<f64> {
    Some(match kind {
        "motorway" => if country == Country::FR { 3.5 } else { 3.75 },
        "trunk" => 3.4,
        "primary" => if country == Country::FR { 3.4 } else { 3.2 },
        "busway" => 3.2,
        "secondary" => 3.1,
        "tertiary" => 3.,
        "unclassified" | "road" => 2.8,
        "residential" => 2.65,
        "living_street" | "service" => 2.5,
        _ => return None,
    })
}

pub fn kind(class: &str) -> &str {
    class.strip_suffix("_link").unwrap_or(class)
}

/// A large toll bank can be wider than an ordinary way. Only accept the
/// extra width with enough lanes to account for it, including the islands.
pub fn width_limit(class: &str, lanes: u32) -> f64 {
    if class == "motorway" || class.ends_with("_link") {
        (6. * f64::from(lanes)).clamp(80., 120.)
    } else {
        80.
    }
}

/// More important roads first.
pub fn rank(class: &str) -> u8 {
    const ORDER: [&str; 10] = ["motorway", "trunk", "primary", "secondary", "tertiary", "busway", "unclassified", "road", "residential", "living_street"];
    let place = ORDER.iter().position(|&k| k == kind(class)).unwrap_or(ORDER.len());
    place as u8 * 2 + u8::from(class.ends_with("_link"))
}

pub fn set(tags: &Tags, key: &str) -> bool {
    tags.get(key).is_some_and(|v| v != "no")
}

pub fn drivable(tags: &Tags) -> bool {
    let known = tags.get("highway").is_some_and(|h| lane_width(kind(h), Country::CH).is_some());
    known && tags.get("area").is_none_or(|a| a != "yes") && !set(tags, "indoor")
}

/// Passages through a building and galleries stay on the ground.
pub fn structure(tags: &Tags) -> Structure {
    let through = matches!(tags.get("tunnel").map(String::as_str), Some("building_passage" | "avalanche_protector" | "covered"));
    // Below something and covered. A negative layer alone is often the open
    // road under a bridge.
    let below = tags.get("covered").is_some_and(|c| c == "yes") && tags.get("layer").and_then(|l| l.parse::<i32>().ok()).is_some_and(|l| l < 0);
    let open = set(tags, "cutting") && !set(tags, "tunnel");
    if (set(tags, "tunnel") && !through || tags.get("location").is_some_and(|l| l == "underground") || below) && !open {
        Structure::Tunnel
    } else if set(tags, "bridge") {
        Structure::Bridge
    } else {
        Structure::Ground
    }
}

pub fn unpaved(tags: &Tags) -> bool {
    match tags.get("surface") {
        Some(s) => matches!(s.split(':').next().unwrap_or(s), "unpaved" | "gravel" | "fine_gravel" | "compacted" | "dirt" | "earth"
            | "ground" | "grass" | "sand" | "mud" | "pebblestone" | "grass_paver" | "woodchips" | "rock"),
        None => tags.get("tracktype").is_some_and(|t| t != "grade1"),
    }
}

pub fn metres(value: &str, low: f64, high: f64) -> Option<f64> {
    let width: f64 = value.trim().trim_end_matches('m').trim().replace(',', ".").parse().ok()?;
    (low..=high).contains(&width).then_some(width)
}

// A partial list must never shrink the road to just the measured lanes.
fn lane_width_sum(list: &str, lanes: u32) -> Option<f64> {
    if list.split('|').count() != lanes as usize { return None; }
    list.split('|').map(|s| metres(s, 1.8, 6.)).sum()
}

fn speed(tags: &Tags, country: Country) -> u32 {
    let Some(text) = ["maxspeed", "maxspeed:forward", "maxspeed:backward", "zone:maxspeed", "maxspeed:type", "zone:traffic"].iter().find_map(|k| tags.get(*k)) else { return 0 };
    if let Some(mph) = text.strip_suffix("mph") {
        return mph.trim().parse::<f64>().map_or(0, |v| (v * 1.609).round() as u32).min(200);
    }
    let zone = text.rsplit(':').next().unwrap_or(text);
    zone.trim().parse().ok().filter(|&v| v <= 200).unwrap_or(match (zone, country) {
        ("urban", _) => 50,
        ("rural", Country::DE | Country::AT) => 100,
        ("rural", Country::IT | Country::SI) => 90,
        ("rural", _) => 80,
        ("motorway", Country::CH) => 120,
        ("motorway", _) => 130,
        ("living_street", Country::CH) => 20,
        ("walk", _) => 6,
        _ => 0,
    })
}

pub struct Section {
    /// Everything but its geometry.
    pub road: Road,
    /// Runs against the way.
    pub reverse: bool,
    /// The sidewalks are tagged, not assumed.
    pub walks_known: bool,
    /// So is how many lanes there are, or how wide it is.
    pub lanes_known: bool,
}

pub fn at_structure(tags: &Tags, country: Country, structure: Structure) -> Option<Section> {
    let class = tags.get("highway")?.clone();
    let kind = kind(&class).to_owned();
    let lane = lane_width(&kind, country)?;
    let link = class.ends_with("_link");
    let get = |key: &str| tags.get(key).map_or("", String::as_str);
    let roundabout = matches!(get("junction"), "roundabout" | "circular");
    // A single centreline can stand for more than twenty payment lanes.
    let motorway_or_toll_link = kind == "motorway" || link && set(tags, "toll");
    let max_lanes = if motorway_or_toll_link { 24 } else { 10 };
    let count = |key: &str| get(key).trim().parse::<u32>().ok().filter(|n| (1..=max_lanes).contains(n)).unwrap_or(0);
    let direction = match get("oneway").trim() {
        "" if roundabout => "yes",
        // Directional counts on an undivided approach outweigh the motorway default.
        "" if kind == "motorway" => {
            let back = count("lanes:backward");
            if back == 0 {
                "yes"
            } else if get("lanes:forward").trim() == "0" || count("lanes:forward") == 0 && back == count("lanes") {
                "-1"
            } else {
                "no"
            }
        }
        d => d,
    };
    let reverse = matches!(direction, "-1" | "reverse");
    let oneway = reverse || matches!(direction, "yes" | "true" | "1");
    let sides = if reverse { ["right", "left"] } else { ["left", "right"] };
    let [along, against] = if reverse { ["backward", "forward"] } else { ["forward", "backward"] };

    let side = |key: &str, name: &str| tags.get(&format!("{key}:{name}")).or_else(|| tags.get(&format!("{key}:both"))).map(String::as_str);
    let lane_list = |key: &str, heading: &str| {
        tags.get(&format!("{key}:lanes:{heading}")).or_else(|| tags.get(&format!("{key}:lanes")).filter(|_| oneway && heading == along))
    };
    let columns = |key: &str, heading: &str| -> Vec<String> {
        lane_list(key, heading).map(|v| v.split('|').map(|s| if s == "none" { String::new() } else { s.to_owned() }).collect()).unwrap_or_default()
    };

    let unpaved = unpaved(tags);
    let speed = speed(tags, country);

    // Out of town nobody tags the absence of a sidewalk.
    let slow = speed > 0 && speed <= 50;
    let urban = !link && !unpaved && structure != Structure::Tunnel && match kind.as_str() {
        "residential" => speed <= 50,
        "primary" | "secondary" | "tertiary" => slow || speed == 0 && get("lit") == "yes",
        "unclassified" => (slow || speed == 0) && (get("lit") == "yes" || slow && tags.contains_key("name")),
        _ => false,
    };
    let walks_known = tags.keys().any(|k| k == "sidewalk" || k.starts_with("sidewalk:"));
    let walks = [0, 1].map(|i| {
        let name = sides[i];
        let has = match side("sidewalk", name).or(tags.get("sidewalk").map(String::as_str)) {
            Some("separate" | "both" | "yes") => true,
            Some(v) => v == name,
            None => !walks_known && urban && !(roundabout && i == 0),
        };
        let mapped = tags.get(&format!("sidewalk:{name}:width")).or_else(|| tags.get("sidewalk:both:width")).or_else(|| tags.get("sidewalk:width"));
        let usual = if rank(&kind) < rank("unclassified") { 2. } else { 1.6 };
        if has { mapped.and_then(|w| metres(w, 0.5, 12.)).unwrap_or(usual) } else { 0. }
    });

    // Only parallel bays fit a two-metre strip.
    let mut parking = sides.map(|name| {
        let parallel = side("parking", name).map_or(side("parking:lane", name) == Some("parallel"), |kind| {
            let orientation = tags.get(&format!("parking:{name}:orientation")).or_else(|| tags.get("parking:both:orientation")).map(String::as_str);
            matches!(kind, "lane" | "street") && matches!(orientation, None | Some("parallel")) || kind == "yes" && orientation == Some("parallel")
        });
        if parallel { 2. } else { 0. }
    });

    let painted = |key: &str, i: usize| {
        let generic = tags.get(key).map(String::as_str).filter(|v| !oneway || i == usize::from(*v != "opposite_lane"));
        side(key, sides[i]).or(generic).unwrap_or("")
    };
    let cycleway = [0, 1].map(|i| painted("cycleway", i));
    let cycle = [0, 1].map(|i| {
        let width = ["both", ""].iter().fold(tags.get(&format!("cycleway:{}:width", sides[i])), |found, s| {
            found.or_else(|| tags.get(&if s.is_empty() { "cycleway:width".into() } else { format!("cycleway:{s}:width") }))
        });
        if matches!(cycleway[i], "lane" | "opposite_lane") { width.and_then(|w| metres(w, 0.5, 4.)).unwrap_or(1.4) } else { 0. }
    });
    let shared_bus = cycleway.map(|v| v == "share_busway");
    let reserved = get("psv") == "designated" || get("bus") == "designated";
    let mut bus = [0, 1].map(|i| matches!(painted("busway", i), "lane" | "opposite_lane") || shared_bus[i] || reserved && (!oneway || i == 1));
    let mut inner_bus = [false; 2];
    for (heading, i) in [(along, 1), (against, 0)] {
        if oneway && i == 0 { continue; }
        let only = |v: &String| v == "designated" || v == "only";
        let mut mapped = false;
        for vehicle in ["bus", "psv"] {
            let values = columns(vehicle, heading);
            mapped |= !values.is_empty();
            bus[i] |= values.last().is_some_and(only);
            if !oneway && values.len() > 1 { inner_bus[i] |= only(&values[0]); }
            if oneway && values.len() > 1 { bus[0] |= only(&values[0]); }
        }
        if !mapped {
            // The entire direction may be reserved, even without per-lane tags.
            let restricted = ["vehicle", "motor_vehicle"].iter().any(|k| get(&format!("{k}:{heading}")) == "no");
            for vehicle in ["bus", "psv"] {
                bus[i] |= restricted && get(&format!("{vehicle}:{heading}")) == "designated";
                bus[i] |= count(&format!("lanes:{vehicle}:{heading}")) > 0 || count(&format!("lanes:{vehicle}")) >= if oneway { 1 } else { 2 };
            }
        }
    }

    let turns = columns("turn", along);
    let turns_back = if oneway { vec![] } else { columns("turn", against) };
    let mut lanes = count("lanes");
    let directional = |heading: &str, turns: &[String]| {
        if oneway && lanes > 0 { return lanes; }
        let n = count(&format!("lanes:{heading}"));
        if n > 0 { return n; }
        if !turns.is_empty() { return turns.len().min(max_lanes as usize) as u32; }
        if !motorway_or_toll_link { return 0; }
        // Empty columns still occupy lanes. Semicolons separate destinations within one lane.
        ["width", "destination", "destination:ref", "change", "toll"].into_iter().find_map(|key| {
            let list = lane_list(key, heading)?;
            let n = list.split('|').count() as u32;
            ((2..=max_lanes).contains(&n) || key == "width" && lane_width_sum(list, 1).is_some()).then_some(n)
        }).unwrap_or(0)
    };
    let mut forward = directional(along, &turns);
    let backward = if oneway { 0 } else { directional(against, &turns_back) };
    let shared = count("lanes:both_ways");
    let total = if lanes > 0 { lanes } else { (forward + backward + shared).min(max_lanes) };
    let max_width = if motorway_or_toll_link { width_limit(&class, total) } else { 45. };
    let tagged = ["width:carriageway", "width"].iter().find_map(|k| metres(get(k), 1.8, max_width));
    let strips: f64 = parking.iter().chain(&cycle).sum();
    let tagged = tagged.or_else(|| {
        if !motorway_or_toll_link || shared > 0 || forward + backward > max_lanes { return None; }
        let sum = |heading: &str, n| lane_width_sum(lane_list("width", heading)?, n);
        if lanes > 0 && forward + backward != lanes { return None; }
        let w = sum(along, forward)? + if oneway { 0. } else { sum(against, backward)? };
        (w + strips <= max_width).then_some(w + strips)
    });
    let lanes_known = lanes > 0 || forward + backward > 0 || tagged.is_some();
    let mut width = tagged.or_else(|| metres(get("est_width"), 1.8, max_width));
    if lanes == 0 {
        lanes = if oneway { forward } else { forward + backward + shared };
        if lanes == 0 {
            let narrow = matches!(kind.as_str(), "service" | "living_street") || width.is_some_and(|w| w < 4.6);
            lanes = if oneway || narrow { 1 } else { 2 };
        } else if !oneway && (forward == 0 || backward == 0) {
            lanes += 1;
        }
    }
    lanes = lanes.min(max_lanes);
    if forward == 0 && 0 < backward && backward + shared < lanes { forward = lanes - backward - shared; }
    // Older French tags leave a pair of bus corridors out of the lane count.
    let corridors = country == Country::FR && !oneway && lanes == 2 && forward == 0 && backward == 0 && !reserved
        && shared_bus == [true; 2] && get("busway") == "lane" && width.is_none_or(|w| w >= 10.)
        && !tags.keys().any(|k| ["lanes:", "bus:lanes", "psv:lanes"].iter().any(|p| k.starts_with(p)));
    if corridors {
        (lanes, forward) = (4, 2);
        width = width.or(Some(12.));
    }
    let width = match width {
        // Don't park across the lane of a narrow street. Keep the tagged width.
        Some(w) => {
            if w - strips < 2.3 { parking = [0.; 2]; }
            w
        }
        None => strips + match (lanes, get("service")) {
            (1, _) if roundabout => 5.5,
            (1, "driveway" | "alley" | "drive-through") => 3.,
            (1, "parking_aisle") => 5.,
            (1, _) if link && matches!(kind.as_str(), "motorway" | "trunk") => 4.,
            (1, _) => if oneway { 3.4 } else { 4.1 },
            // Half a metre of shoulder on each side, by the norm and in photos.
            _ if country == Country::IT && matches!(kind.as_str(), "primary" | "secondary" | "tertiary") => f64::from(lanes) * lane + 1.,
            _ => f64::from(lanes) * lane,
        },
    };
    let cycle = if width - parking[0] - parking[1] - cycle[0] - cycle[1] < 2. { [0.; 2] } else { cycle };

    // Room for two cars is no evidence of a centre line.
    let marked = rank(&kind) <= rank("tertiary") || lanes > 2;
    let markings = get("lane_markings");
    let divider = if lanes < 2 || unpaved || corridors || markings == "no" || markings != "yes" && (!marked || width < 5.2) {
        Divider::None
    } else if !oneway && marked && get("overtaking") == "no" {
        Divider::Solid
    } else {
        Divider::Dashed
    };
    let forward = if oneway { lanes } else if 0 < forward && forward < lanes { forward } else { (lanes / 2).max(1) };
    let layer = get("layer").parse().unwrap_or(match structure { Structure::Bridge => 1, Structure::Tunnel => -1, _ => 0 });
    let [left, right] = [0, 1].map(|i| Side { sidewalk: walks[i], parking: parking[i], cycle: cycle[i], bus: bus[i], inner_bus: inner_bus[i] });
    let road = Road {
        id: Default::default(), from: 0, to: 0, line: vec![], heights: vec![],
        name: ["name", "ref"].iter().find_map(|k| tags.get(*k)).cloned().unwrap_or_default(),
        class, width, width_evidence: if tagged.is_some() { Evidence::Mapped } else { Evidence::Inferred },
        lanes, forward, oneway, roundabout, layer, structure, speed, unpaved, divider, left, right, turns, turns_back,
    };
    Some(Section { road, reverse, walks_known, lanes_known })
}

pub fn section(tags: &Tags, country: Country) -> Option<Section> {
    at_structure(tags, country, structure(tags))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tags(text: &str) -> Tags {
        text.split_whitespace().filter_map(|t| t.split_once('=')).map(|(k, v)| (k.into(), v.into())).collect()
    }

    fn read(text: &str, country: Country) -> Road {
        section(&tags(text), country).unwrap().road
    }

    #[test]
    fn explicit_tags_precede_defaults() {
        let r = read("highway=secondary lanes=3 lanes:forward=1 width=9,5 sidewalk=right maxspeed=50 overtaking=no layer=2 bridge=yes", Country::CH);
        assert_eq!((r.lanes, r.forward, r.width, r.speed, r.layer), (3, 1, 9.5, 50, 2));
        assert_eq!((r.left.sidewalk, r.right.sidewalk > 1., r.divider), (0., true, Divider::Solid));
        assert_eq!((r.width_evidence, r.structure), (Evidence::Mapped, Structure::Bridge));
        let r = read("highway=residential", Country::CH);
        assert_eq!((r.lanes, r.forward, r.width, r.divider, r.width_evidence), (2, 1, 5.3, Divider::None, Evidence::Inferred));
        assert!(read("highway=primary maxspeed=80", Country::CH).left.sidewalk == 0.);
        assert_eq!(read("highway=tertiary width=4.4", Country::IT).lanes, 1);
        assert_eq!([Country::IT, Country::CH].map(|c| read("highway=tertiary lanes=2", c).width), [7., 6.]);
        assert_eq!(read("highway=primary maxspeed=DE:rural", Country::DE).speed, 100);
        assert!(section(&tags("highway=footway"), Country::CH).is_none());
    }

    #[test]
    fn toll_approaches_can_exceed_ten_lanes() {
        let r = read("highway=motorway_link toll=yes lanes=12 width=48", Country::IT);
        assert_eq!((r.lanes, r.forward, r.width, r.width_evidence), (12, 12, 48., Evidence::Mapped));
        let r = read("highway=motorway toll=yes lanes=22 width=110", Country::IT);
        assert_eq!((r.lanes, r.forward, r.width, r.width_evidence), (22, 22, 110., Evidence::Mapped));
        for text in ["highway=motorway lanes=3 width=110", "highway=residential lanes=22 width=110"] {
            assert_eq!(read(text, Country::IT).width_evidence, Evidence::Inferred);
        }
        let r = read("highway=motorway_link toll=yes lanes=900 width=900", Country::IT);
        assert_eq!((r.lanes, r.width), (1, 4.));
        let r = read("highway=trunk_link toll=yes oneway=yes toll:lanes=yes|yes|no", Country::IT);
        assert_eq!((r.lanes, r.forward), (3, 3));
    }

    #[test]
    fn directional_lanes_override_only_the_implied_oneway() {
        let way = "highway=motorway_link toll=yes lanes:forward=2 lanes:backward=1 width:lanes:forward=3,5|3 width:lanes:backward=4";
        let r = read(way, Country::SI);
        assert_eq!((r.oneway, r.lanes, r.forward, r.width, r.width_evidence), (false, 3, 2, 10.5, Evidence::Mapped));
        let r = section(&tags(&format!("{way} oneway=-1")), Country::SI).unwrap();
        assert!(r.reverse && r.road.oneway);
        assert_eq!((r.road.lanes, r.road.width), (1, 4.));
        let r = section(&tags("highway=motorway_link lanes=2 lanes:backward=2 width:lanes:backward=3|3.5"), Country::SI).unwrap();
        assert!(r.reverse && r.road.oneway);
        assert_eq!((r.road.forward, r.road.width), (2, 6.5));
    }

    #[test]
    fn motorway_lane_lists_fill_gaps_without_overriding_totals() {
        let r = read("highway=motorway destination:lanes=A;B||C", Country::AT);
        assert_eq!((r.lanes, r.forward, r.width), (3, 3, 11.25));
        let r = read("highway=motorway width:lanes=3.5|3.25m est_width=8", Country::AT);
        assert_eq!((r.lanes, r.width, r.width_evidence), (2, 6.75, Evidence::Mapped));
        let r = read("highway=motorway lanes=3 width:lanes=3|3 change:lanes=no|yes", Country::AT);
        assert_eq!((r.lanes, r.width, r.width_evidence), (3, 11.25, Evidence::Inferred));
        let r = read("highway=motorway lanes=3 width:lanes=3||3", Country::AT);
        assert_eq!((r.width, r.width_evidence), (11.25, Evidence::Inferred));
        let r = read("highway=motorway lanes=3 width:lanes=3|3|3 width=12", Country::AT);
        assert_eq!((r.lanes, r.width), (3, 12.));
    }

    #[test]
    fn a_reversed_way_swaps_its_sides() {
        let r = section(&tags("highway=primary oneway=-1 lanes=2 sidewalk=left cycleway:right=lane turn:lanes:backward=left|through"), Country::CH).unwrap();
        assert!(r.reverse && r.road.oneway);
        assert_eq!(r.road.forward, 2);
        assert!(r.road.left.sidewalk == 0. && r.road.right.sidewalk > 0. && r.road.left.cycle > 0. && r.road.right.cycle == 0.);
        assert_eq!(r.road.turns, ["left", "through"]);
    }

    #[test]
    fn strips_beside_the_lanes() {
        let r = read("highway=residential oneway=yes parking:right=lane cycleway=lane", Country::CH);
        assert_eq!((r.left.parking, r.right.parking, r.left.cycle, r.right.cycle), (0., 2., 0., 1.4));
        let [left, right] = r.carriageway();
        assert!((left - right - 3.4).abs() < 1e-9);
        assert_eq!(read("highway=residential width=4 parking:both=lane", Country::CH).left.parking, 0.);
        assert_eq!(read("highway=residential parking:left=lane parking:left:orientation=diagonal", Country::CH).left.parking, 0.);
        let r = read("highway=primary oneway=yes lanes=3 bus:lanes=no|no|designated", Country::IT);
        assert_eq!((r.left.bus, r.right.bus), (false, true));
        let r = read("highway=secondary lanes=3 lanes:forward=2 motor_vehicle:backward=no bus:backward=designated", Country::CH);
        assert!(r.left.bus && !r.right.bus);
        let r = read("highway=secondary lanes=3 lanes:forward=2 bus:lanes:forward=designated|yes", Country::CH);
        assert!(r.right.inner_bus && !r.right.bus && !r.left.bus);
        let bus = "highway=primary lanes=2 busway=lane cycleway:both=share_busway";
        assert_eq!((read(bus, Country::FR).lanes, read(bus, Country::DE).lanes), (4, 2));
    }

    #[test]
    fn a_passage_is_not_a_tunnel() {
        assert_eq!(structure(&tags("tunnel=building_passage")), Structure::Ground);
        assert_eq!(structure(&tags("tunnel=yes")), Structure::Tunnel);
        assert_eq!(structure(&tags("bridge=viaduct")), Structure::Bridge);
    }
}
