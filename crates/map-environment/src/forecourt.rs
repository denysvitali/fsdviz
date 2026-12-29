//! A forecourt's individual dispensers, where mapped. A station may cover
//! many parking spaces. Neither its centre nor its capacity locates a row.
mod model;
mod room;

use crate::index::Points;
use crate::tags::{direction, hidden, length, one_of, yes};
use crate::{Crowd, Site};
use map_core::{geom, Barrier, Evidence, Feature, Geometry, Material, Platform, Polygon, P};

// The unit keeps a 20 m rim for neighbours. Leave room for the largest
// dispenser that can straddle the tile edge.
const NEAR: f64 = 18.;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Kind {
    Pump,
    Charger,
    /// Some mappers use the site tag on each charger.
    Station,
}

fn kind(f: &Feature) -> Option<Kind> {
    match (f.tag("man_made"), f.tag("amenity")) {
        (Some("fuel_pump" | "fuel_column"), _) => Some(Kind::Pump),
        (Some("charge_point"), _) => Some(Kind::Charger),
        (None, Some("charging_station")) => Some(Kind::Station),
        _ => None,
    }
}

struct Device<'a> {
    f: &'a Feature,
    kind: Kind,
    at: P,
    /// Frame metres, right and forward. Height is in true metres.
    size: P,
    height: f64,
    /// The normal to the long edge of an outline, either sign.
    normal: Option<P>,
    /// Into a single row of spaces mapped around this charger.
    spaces: Option<P>,
    cable: bool,
}

/// A single near-rectangular outline, in its own axes.
fn rectangle(a: &Polygon) -> Option<(P, P, P)> {
    let [ring] = a.rings.as_slice() else { return None };
    if !(4..=24).contains(&ring.len()) { return None; }
    let along = (0..ring.len()).map(|i| ring[(i + 1) % ring.len()] - ring[i])
        .max_by(|a, b| a.length_squared().total_cmp(&b.length_squared()))?.try_normalize()?;
    let coords: Vec<_> = ring.iter().map(|p| P::new((*p - ring[0]).dot(along), (*p - ring[0]).dot(along.perp()))).collect();
    let [lo, hi] = geom::bounds(&coords);
    let (mid, size) = ((lo + hi) / 2., hi - lo);
    let at = ring[0] + along * mid.x + along.perp() * mid.y;
    if !a.contains(at) || a.area() < 0.92 * size.x * size.y { return None; }
    Some(if size.x >= size.y { (at, along, size) } else { (at, along.perp(), P::new(size.y, size.x)) })
}

fn socket(f: &Feature, key: &str) -> bool {
    f.tag(key).is_some_and(|v| v == "yes" || v.parse::<u32>().is_ok_and(|n| n > 0))
}

fn dc_socket(key: &str) -> bool {
    matches!(key, "socket:type2_combo" | "socket:type1_combo" | "socket:chademo" | "socket:tesla_supercharger")
        || key.ends_with("_ccs")
}

fn sockets(f: &Feature) -> impl Iterator<Item = &str> {
    f.tags.keys().map(String::as_str).filter(|k| k.starts_with("socket:") && k.matches(':').count() == 1 && socket(f, k))
}

fn car_socket(f: &Feature) -> bool {
    sockets(f).any(|k| dc_socket(k) || matches!(k, "socket:type2" | "socket:type1" | "socket:type2_cable"))
}

fn unavailable(f: &Feature) -> bool {
    hidden(f) || one_of(f, "location", &["roof", "rooftop", "wall"]) || yes(f, "bridge")
        || ["level", "layer"].iter().any(|k| f.tag(k).is_some_and(|s| s.trim().parse::<f64>() != Ok(0.)))
        || ["construction", "proposed", "disused", "abandoned", "demolished", "removed"].iter().any(|k| yes(f, k))
        || ["support", "mounting"].iter().any(|k| one_of(f, k, &["wall", "wall_mounted", "ceiling", "street_lamp"]))
        || f.is("capacity", "0") || one_of(f, "charging_station", &["pedelec", "bicycle"])
        || f.is("motor_vehicle", "no") || f.is("motorcar", "no") && !yes(f, "hgv") && !yes(f, "bus")
        || (yes(f, "bicycle") || f.is("amenity", "bicycle_parking")) && !yes(f, "motorcar") && !car_socket(f)
}

fn same_operator(a: &Feature, b: &Feature) -> Option<bool> {
    ["operator:wikidata", "operator"].iter().find_map(|k| Some(a.tag(k)? == b.tag(k)?))
}

fn station<'a>(site: &Site<'a>, stations: &Points, at: P, m: f64) -> Option<&'a Feature> {
    let mut near = stations.within(at, NEAR * m).map(|(_, i)| &site.inputs.features[i as usize])
        .filter(|s| !matches!(&s.geometry, Geometry::Area(a) if !a.contains(at)));
    let s = near.next()?;
    (near.next().is_none() && !unavailable(s)).then_some(s)
}

/// Sometimes only the station lists sockets. Use its cabinet type on
/// untyped posts if a single nearby site of the same operator lists
/// exclusively DC connectors. Never copy counts or overwrite a post's tags.
fn dc_site(f: &Feature, s: &Feature) -> bool {
    if f.tags.keys().any(|k| k.starts_with("socket:")) || same_operator(f, s) != Some(true) { return false; }
    let mut types = sockets(s).peekable();
    types.peek().is_some() && types.all(dc_socket)
}

impl<'a> Device<'a> {
    fn read(site: &Site, f: &'a Feature, kind: Kind, stations: &Points, posts: &Points) -> Option<Self> {
        if unavailable(f) { return None; }
        if kind == Kind::Station && !car_socket(f) && !(f.is("capacity", "1") && yes(f, "motorcar")) { return None; }
        let (at, normal, outline) = match &f.geometry {
            Geometry::Point(p) => (*p, None, None),
            Geometry::Area(a) if kind != Kind::Station => {
                let (p, along, size) = rectangle(a)?;
                (p, Some(along.perp()), Some(size))
            }
            _ => return None,
        };
        if !site.owns_near(at) { return None; }
        let m = site.inputs.frame.metre(at);
        let station = if kind == Kind::Charger { station(site, stations, at, m) } else { None };
        let spaces = station.and_then(|s| match &s.geometry {
            Geometry::Area(a) if same_operator(f, s) != Some(false) => room::parking_row(a, at, m, Some(posts)),
            _ => None,
        });
        let dc = sockets(f).any(dc_socket) || station.is_some_and(|s| dc_site(f, s));
        let cable = dc || socket(f, "socket:type2_cable");
        let (width, depth, height) = match kind {
            Kind::Pump => (1.16, 0.52, 2.1),
            _ if dc => (0.78, 0.45, 1.98),
            _ => (0.44, 0.31, 1.49),
        };
        let size = outline.unwrap_or_else(|| P::new(length(f, "width").unwrap_or(width), length(f, "length").unwrap_or(depth)) * m);
        let height = length(f, "height").unwrap_or(height);
        if !(0.27..=1.8).contains(&(size.x / m)) || !(0.2..=0.95).contains(&(size.y / m)) || !(0.8..=2.8).contains(&height) { return None; }
        Some(Self { f, kind, at, size, normal, spaces, height, cable })
    }

    fn radius(&self) -> f64 {
        self.size.length() / 2.
    }

    /// A device beats the site POI. Among devices prefer surveyed
    /// geometry, then an outline and finally the stable source ID.
    fn priority(&self) -> (bool, i32, bool, map_core::Id) {
        (self.kind == Kind::Station, self.f.evidence as i32, self.normal.is_none(), self.f.id)
    }

    fn front(&self, site: &Site, room: &room::Room, offsets: &[P], m: f64) -> Option<P> {
        let p = self.at;
        let pump = self.kind == Kind::Pump;
        // Two pumps in tandem can be closer to the cross aisle at one
        // end. Find their service lane beside the pair. Never join across
        // a drive-through lane.
        let middle = offsets.first().filter(|v| pump && v.length() < 6.5 * m)
            .map(|v| p + *v / 2.).filter(|q| !site.asphalt.contains(*q)).unwrap_or(p);
        let drive = site.lines.nearest_of(middle, NEAR * m, |i| matches!(site.road(i).class.as_str(), "service" | "living_street" | "residential"))
            .and_then(|(q, ..)| (q - middle).try_normalize());
        let bay = if pump { None } else { room.bay(site, p, m).or(self.spaces) };
        let bank = row(offsets, m);
        if self.kind == Kind::Station {
            let many = sockets(self.f).any(|k| self.f.tags[k].parse::<u32>().is_ok_and(|n| n > 2));
            if bank.is_none() && (many || !one_of(self.f, "capacity", &["1", "2"])) { return None; }
            if bay.is_none() && drive.is_none() && site.land.at(p) != Some(Material::Asphalt) { return None; }
        }

        let tag = self.f.tag("direction").and_then(direction).map(|a| P::new(a.sin(), a.cos()));
        let toward = tag.or(bay).or(drive).unwrap_or(P::Y);
        // An outline fixes the axis. A tag can still select its front.
        let axis = self.normal.or(tag).or(bay).or(if pump { drive.or(bank) } else { bank.or(drive) }).unwrap_or(P::Y);
        Some(if axis.dot(toward) < 0. { -axis } else { axis })
    }
}

/// Three evenly spaced posts in a line. Also recognise either end of
/// the row. The longest baseline gives the most stable direction.
fn row(points: &[P], m: f64) -> Option<P> {
    for &a in points {
        if !(1.7..=6.5).contains(&(a.length() / m)) { continue; }
        for &b in points {
            if (a + b).length().min((2. * a - b).length()) < 0.4 * m {
                return (if a.dot(b) < 0. { a - b } else { b }).perp().try_normalize();
            }
        }
    }
    None
}

pub fn build(site: &Site, crowd: &Crowd, barriers: &[Barrier], out: &mut Vec<Platform>) {
    let mut stations = Points::default();
    let mut posts = Points::default();
    let mut mapped = vec![];
    for (i, f) in site.inputs.features.iter().enumerate() {
        if !matches!(f.evidence, Evidence::Mapped | Evidence::Surveyed | Evidence::Measured) { continue; }
        let Some(kind) = kind(f) else { continue };
        if kind != Kind::Pump {
            let at = match &f.geometry {
                Geometry::Point(p) => *p,
                Geometry::Area(a) => a.centroid(),
                _ => continue,
            };
            let index = if kind == Kind::Station { &mut stations } else { &mut posts };
            index.push(at, i as u32);
        }
        mapped.push((f, kind));
    }
    let devices: Vec<_> = mapped.into_iter().filter_map(|(f, k)| Device::read(site, f, k, &stations, &posts)).collect();
    if devices.is_empty() { return; }
    let mut index = Points::default();
    for (i, d) in devices.iter().enumerate() { index.push(d.at, i as u32); }
    let room = room::Room::new(site, barriers, out);
    for d in &devices {
        let p = d.at;
        let m = site.inputs.frame.metre(p);
        if p.abs().max_element() > site.half + d.radius() { continue; }
        // Even a wall-mounted or otherwise unbuildable post is evidence
        // against placing another cabinet at its station's marker.
        if d.kind == Kind::Station && posts.within(p, NEAR * m)
            .any(|(_, i)| same_operator(d.f, &site.inputs.features[i as usize]) != Some(false)) { continue; }
        // Decide against the original neighbours, including ones across
        // the unit edge. A chain of near duplicates cannot reach farther.
        let near = || index.within(p, NEAR * m).map(|(_, i)| &devices[i as usize]);
        if near().any(|q| q.priority() < d.priority() && p.distance(q.at) < d.radius() + q.radius() + 0.15 * m) { continue; }

        // Break ties in millimetres so projection roundoff cannot choose
        // a different neighbour on the other side of a unit boundary.
        let mut nearby: Vec<_> = near().filter(|q| q.kind == d.kind && q.at.distance(p) >= 1.7 * m).collect();
        nearby.sort_by_key(|q| ((q.at.distance(p) * 1000. / m).round() as u32, q.f.id));
        let offsets: Vec<_> = nearby.iter().take(12).map(|q| q.at - p).collect();
        let Some(front) = d.front(site, &room, &offsets, m) else { continue };
        if let Some(base) = room.base(site, crowd, d, front, m) { model::draw(out, d, front, base); }
    }
}

#[cfg(test)]
mod tests;
