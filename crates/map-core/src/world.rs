//! The generated world of one unit, before it is cut into tiles.
use crate::frame::P;
use crate::geom::{Polygon, Shape};
use map_format::proto::{Evidence, Front, Marking, Material, Model, Roof, Structure};

/// Stable across builds: the kind of object in the top byte, its number at
/// the source below.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Id(pub u64);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Kind {
    OsmNode = 1,
    OsmWay = 2,
    OsmRelation = 3,
    /// A record of a survey or inventory.
    Survey = 4,
    /// Made by the compiler. Hash its position, not a counter.
    Derived = 5,
}

impl Id {
    pub fn new(kind: Kind, number: u64) -> Self {
        Self((kind as u64) << 56 | number & ((1 << 56) - 1))
    }

    /// For something without an id of its own: the same place and purpose
    /// give the same id in every unit.
    pub fn derived(purpose: &str, latitude: f64, longitude: f64) -> Self {
        // FNV-1a over the purpose and centimetres.
        let place = [latitude, longitude].map(|d| (d * 1e7).round() as i64);
        let bytes = purpose.bytes().chain(place.iter().flat_map(|v| v.to_le_bytes()));
        Self::new(Kind::Derived, bytes.fold(0xcbf2_9ce4_8422_2325, |h, b| (h ^ u64::from(b)).wrapping_mul(0x100_0000_01b3)))
    }

    pub fn number(self) -> u64 {
        self.0 & ((1 << 56) - 1)
    }

    /// For people: "osm way 123".
    pub fn describe(self) -> String {
        let kind = match self.0 >> 56 {
            1 => "osm node",
            2 => "osm way",
            3 => "osm relation",
            4 => "survey",
            _ => "derived",
        };
        // Above bit 40 a relation's further outer rings are counted.
        let number = if self.0 >> 56 == 3 { self.number() & ((1 << 40) - 1) } else { self.number() };
        format!("{kind} {number}")
    }
}

/// One side of a road, seen along its line.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Side {
    /// Widths in metres, 0 without one.
    pub sidewalk: f64,
    pub parking: f64,
    pub cycle: f64,
    /// The outermost lane is reserved for buses.
    pub bus: bool,
    /// On a two-way street, a bus lane by the centre line with another
    /// lane for the same direction between it and the kerb.
    pub inner_bus: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Divider {
    #[default]
    None,
    Dashed,
    Solid,
}

/// Between two junctions. A one-way road runs along its line.
#[derive(Clone, Debug, PartialEq)]
pub struct Road {
    /// The way it is part of. Roads cut from one way share it.
    pub id: Id,
    /// Graph nodes. Roads with a node in common are connected.
    pub from: u64,
    pub to: u64,
    pub line: Vec<P>,
    /// The surface at each point of the line, metres above sea level.
    pub heights: Vec<f64>,
    /// The OSM highway value, with _link.
    pub class: String,
    pub name: String,
    /// Kerb to kerb, with parking and cycle lanes, centred on the line.
    pub width: f64,
    pub width_evidence: Evidence,
    pub lanes: u32,
    /// Of `lanes`, those along the line. All of a one-way road's.
    pub forward: u32,
    pub oneway: bool,
    pub roundabout: bool,
    pub layer: i32,
    pub structure: Structure,
    /// km/h, 0 when unknown.
    pub speed: u32,
    pub unpaved: bool,
    pub divider: Divider,
    pub left: Side,
    pub right: Side,
    /// Per lane from the left, as tagged ("through;right"). Empty if unknown.
    pub turns: Vec<String>,
    /// The same for the opposite direction, seen by it.
    pub turns_back: Vec<String>,
}

impl Road {
    /// Width occupied by this road's lanes at a toll gate. A measured
    /// bank may span both sides of a way boundary. A plain merge taper
    /// adds pavement outside the lanes and does not change their pitch.
    pub fn toll_width(&self, station: f64, taper: Option<&TollTaper>) -> f64 {
        let Some(t) = taper.filter(|t| t.bank.is_some()) else { return self.width };
        self.width + 2. * t.extra(station / crate::geom::length(&self.line).max(0.01))
    }

    /// Offsets of the part for moving traffic, to the left. Left edge first.
    pub fn carriageway(&self) -> [f64; 2] {
        [self.width / 2. - self.left.parking - self.left.cycle, self.right.parking + self.right.cycle - self.width / 2.]
    }
}

/// Where people cross, before anyone has looked for paint.
#[derive(Clone, Debug, PartialEq)]
pub struct Site {
    pub id: Id,
    /// Index into [`Roads::roads`], and metres along its line.
    pub road: usize,
    pub station: f64,
    /// Tagged or known by local rules to have bars.
    pub zebra: bool,
    pub signals: bool,
    pub island: bool,
}

/// A road on a bridge or in a tunnel, apart from the ground.
#[derive(Clone, Debug, PartialEq)]
pub struct Deck {
    pub structure: Structure,
    pub layer: i32,
    /// The centre line with the running surface's height at each point.
    pub line: Vec<P>,
    pub heights: Vec<f64>,
    /// Outer edge of the structure, and what is paved for vehicles on it.
    pub outline: Shape,
    pub asphalt: Shape,
    /// Which of [`Roads::roads`] it carries.
    pub roads: Vec<usize>,
    /// Of a tunnel.
    pub bore: Bore,
}

/// The room in a tunnel. The road stage digs as deep as this needs and the
/// builder closes it: a tunnel always has a roof.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Bore {
    /// Clear height where there is room for it, and at least.
    pub inside: f64,
    pub low: f64,
}

impl Bore {
    /// What covers it, metres.
    pub const COVER: f64 = 0.6;
    /// A raised walkway on both sides of a street in a tunnel, at least.
    pub const WALK: f64 = 0.9;
    /// Trucks fit, with room for signs and lamps where it can be.
    pub const STREET: Self = Self { inside: 5.2, low: 4.3 };
    /// Of garages and yards.
    pub const SERVICE: Self = Self { inside: 3., low: 2.4 };

    /// Below the ground.
    pub fn depth(&self) -> f64 {
        self.inside + Self::COVER
    }

    /// From the road to the ceiling, where the ground is so far above it. It
    /// comes down rather than show above the ground, but not below `low`.
    pub fn height(&self, ground: f64) -> f64 {
        (ground - Self::COVER).clamp(self.low, self.inside)
    }

    /// Whether the ground goes on above it.
    pub fn buried(&self, ground: f64) -> bool {
        ground > self.low + Self::COVER - 1e-6
    }
}

impl Deck {
    /// The ceiling of a tunnel at a place where the ground has this height.
    pub fn ceiling(&self, p: P, ground: f64) -> f64 {
        let road = self.height(p);
        road + self.bore.height(ground - road)
    }

    /// Whether the ground goes on above a tunnel. Else its roof shows.
    pub fn buried(&self, p: P, ground: f64) -> bool {
        self.bore.buried(ground - self.height(p))
    }

    /// The surface beside the nearest point of the line.
    pub fn height(&self, p: P) -> f64 {
        crate::geom::value(&self.line, &self.heights, p)
    }
}

/// Cross-section of the through road at the outer end of a plaza taper.
#[derive(Clone, Copy, Debug)]
pub struct TollMerge {
    pub centre: P,
    /// From the centre line to the left edge in the direction of traffic.
    pub side: P,
    pub lanes: u32,
}

/// Raised islands on the edges of a measured bank, in addition to
/// the islands separating its lanes. The median is on the left.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TollEdges {
    InteriorOnly,
    Median,
    Both,
}

/// The white taper at one end of a physical payment island.
#[derive(Clone, Copy, Debug)]
pub struct TollNose {
    /// Between channels 1 and 2 for divider 1, counting from the left.
    pub divider: u32,
    /// Signed metres along traffic from the gate to the base and tip.
    pub start: f64,
    pub end: f64,
    pub half_width: f64,
    pub confidence: f64,
}

/// A measured payment plaza with additional channels beside the mapped
/// through lanes. These channels describe the site, not traffic permissions.
#[derive(Clone, Debug)]
pub struct TollFan {
    pub booth: Id,
    /// The operator record when the passage counts were published
    /// separately from the number of lanes on the road.
    pub register: Option<Id>,
    pub centre: P,
    /// Unit vector with the traffic.
    pub along: P,
    pub channels: u32,
    /// Centre-to-centre, including the island.
    pub pitch: f64,
    pub edges: TollEdges,
    /// Full-width pavement before and after the gate.
    pub approach: [f64; 2],
    /// Where the approach and departure rejoin the ordinary lane layout.
    pub merges: [Option<TollMerge>; 2],
    /// Transverse bars used to measure the taper and their visible fractions.
    pub bars: Vec<(Polygon, f64)>,
    /// Confirmed across both banks, before clipping paint to the apron.
    pub noses: Vec<TollNose>,
    pub apron: Polygon,
}

impl TollFan {
    /// Usual straight length on either side. Short aprons taper before a nearby fork.
    pub const REACH: f64 = 38.;
    /// Estimated width reserved for each island at a surveyed plaza.
    pub const ISLAND: f64 = 1.36;

    pub fn paths(&self) -> impl Iterator<Item = [P; 2]> + '_ {
        let [before, after] = self.approach.map(|d| self.along * d);
        (0..self.channels).map(move |i| {
            let offset = (0.5 * f64::from(self.channels) - f64::from(i) - 0.5) * self.pitch;
            let p = self.centre + self.along.perp() * offset;
            [p - before, p + after]
        })
    }
}

/// Extra pavement on each side of an approach. A lane reduction widens
/// just the verge. With the same lanes, all the dividers fan out until
/// they reach the measured bank width.
#[derive(Clone, Copy, Debug)]
pub struct TollTaper {
    offsets: [f64; 2],
    opposite: Option<[f64; 2]>,
    pub bank: Option<f64>,
}

impl TollTaper {
    pub fn new(offsets: [f64; 2], bank: Option<f64>) -> Self {
        Self { offsets, opposite: None, bank }
    }

    /// A single way can contain both approaches. Keep the full width
    /// between the two taper starts, including at the stop itself.
    pub fn both(length: f64, station: f64, flat: f64, extra: f64) -> Option<Self> {
        if station <= flat || length - station <= flat || extra <= 0. { return None; }
        let before = extra * length / (station - flat);
        let after = extra * length / (length - station - flat);
        Some(Self { offsets: [0., before], opposite: Some([after, 0.]), bank: Some(extra) })
    }

    pub fn extra(&self, fraction: f64) -> f64 {
        let at = |[a, b]: [f64; 2]| a + (b - a) * fraction;
        let value = at(self.offsets);
        self.opposite.map_or(value, |other| value.min(at(other))).clamp(0., self.bank.unwrap_or(f64::INFINITY))
    }
}

/// The road stage's result. The surfaces are at ground level, merged over all
/// roads and disjoint from one another. Decks are extra.
#[derive(Clone, Debug, Default)]
pub struct Roads {
    pub roads: Vec<Road>,
    pub toll_fans: Vec<TollFan>,
    /// Lighter sections of the same running surface, measured on both
    /// approaches to a toll canopy. Clip to the finished pavement.
    pub toll_slabs: Shape,
    /// Corrected positions of gates attached to offset banks. The original
    /// OSM positions and identifiers remain available on the input features.
    pub toll_centres: std::collections::BTreeMap<Id, P>,
    /// By road index.
    pub toll_tapers: std::collections::BTreeMap<usize, TollTaper>,
    pub sites: Vec<Site>,
    pub decks: Vec<Deck>,
    /// Pairs of road indices on the same floor of a two-way tunnel.
    /// The directed roads may have different nodes along the entire bore.
    pub shared_bores: Vec<[usize; 2]>,
    pub asphalt: Shape,
    /// Raised by a kerb: sidewalks and squares beside the road.
    pub sidewalk: Shape,
    /// Raised, within the road: refuges, medians, the middle of roundabouts.
    pub island: Shape,
    pub notes: Vec<Note>,
}

impl Roads {
    pub fn toll_point(&self, id: Id, mapped: P) -> P {
        self.toll_centres.get(&id).copied().unwrap_or(mapped)
    }
}

/// One painted polygon. On the ground, or on a deck.
#[derive(Clone, Debug, PartialEq)]
pub struct Paint {
    /// One of the Paint materials.
    pub material: Material,
    /// Optional pigment, 0xRRGGBB. Zero for the material's own colour.
    pub rgb: u32,
    pub kind: Marking,
    pub polygon: Polygon,
    pub evidence: Evidence,
    /// Of a measurement, 0 to 1.
    pub confidence: f64,
    /// Index into [`Roads::decks`].
    pub deck: Option<usize>,
}

/// What became of a [`Site`]. Same order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Crossing {
    /// The middle of the paint. The site's own place without any.
    pub at: P,
    /// Unit vector along the road.
    pub along: P,
    pub zebra: bool,
    pub yellow: bool,
    pub stripes: u32,
    pub evidence: Evidence,
    pub confidence: f64,
}

#[derive(Clone, Debug, Default)]
pub struct Markings {
    pub paint: Vec<Paint>,
    pub crossings: Vec<Crossing>,
    pub notes: Vec<Note>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Building {
    pub id: Id,
    pub polygon: Polygon,
    /// From the ground at the building's lowest corner to its highest point,
    /// roof included. Metres.
    pub height: f64,
    /// To its underside, for passages and overhangs.
    pub min_height: f64,
    pub levels: u32,
    pub roof: Roof,
    pub roof_height: f64,
    /// 0xRRGGBB.
    pub wall_rgb: u32,
    pub roof_rgb: u32,
    pub front: Front,
    pub usage: String,
    pub height_evidence: Evidence,
    pub levels_evidence: Evidence,
    /// The OSM value of what is on the ground floor. Empty if unknown.
    pub ground_use: String,
    /// The first and last year it may be from. 0 if unknown.
    pub built: [u32; 2],
}

/// A copy of one of the renderer's models.
#[derive(Clone, Debug, PartialEq)]
pub struct Prop {
    pub model: Model,
    pub at: P,
    /// Radians clockwise from north.
    pub yaw: f64,
    pub height: f64,
    pub width: f64,
    pub evidence: Evidence,
    /// Its foot, metres above sea level. On the ground if none.
    pub foot: Option<f64>,
    /// Up to the leaves of an umbrella-shaped tree, else 0.
    pub crown: f64,
}

/// A wall, fence or the coping of a quay.
#[derive(Clone, Debug, PartialEq)]
pub struct Barrier {
    pub id: Id,
    pub material: Material,
    pub line: Vec<P>,
    pub height: f64,
    pub thickness: f64,
    /// Its top at each point of the line, metres above sea level. Follows the
    /// ground at `height` if empty.
    pub tops: Vec<f64>,
}

/// Something level to stand on: a pier, a pontoon, a step.
#[derive(Clone, Debug, PartialEq)]
pub struct Platform {
    pub id: Id,
    pub material: Material,
    /// 0xRRGGBB. 0 for the material's own.
    pub rgb: u32,
    pub polygon: Polygon,
    /// Metres above sea level.
    pub top: f64,
    pub bottom: f64,
    /// How far down the piles go that carry it.
    pub piles: Option<f64>,
}

/// The surface above which a wire's height is measured.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WireBase {
    Ground,
    /// Index into [`Roads::decks`].
    Road(usize),
    /// A separate, level railway span, metres above sea level.
    Span(f64),
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum WireKind {
    /// Vehicles touch it.
    Contact,
    Cable,
    /// A rigid support from a pole.
    Arm,
}

/// Overhead, straight between its points.
#[derive(Clone, Debug, PartialEq)]
pub struct Wire {
    pub line: Vec<P>,
    /// At each point, above the street or the bridge there.
    pub heights: Vec<f64>,
    pub kind: WireKind,
    pub base: WireBase,
    pub evidence: Evidence,
}

#[derive(Clone, Debug, Default)]
pub struct Environment {
    pub buildings: Vec<Building>,
    pub props: Vec<Prop>,
    pub barriers: Vec<Barrier>,
    pub platforms: Vec<Platform>,
    pub wires: Vec<Wire>,
    /// Ground cover, later ones over earlier. Roads, sidewalks and islands go
    /// over all of it. Water is level: see `water`.
    pub land: Vec<(Material, Shape)>,
    /// Each body with the height of its surface, metres above sea level.
    pub water: Vec<(Shape, f64)>,
    pub notes: Vec<Note>,
}

/// A decision worth looking at in the inspector.
#[derive(Clone, Debug, PartialEq)]
pub struct Note {
    pub at: P,
    pub stage: &'static str,
    pub text: String,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ids_say_where_they_come_from() {
        assert_eq!(Id::new(Kind::OsmWay, 42).describe(), "osm way 42");
        assert_eq!(Id::derived("tree", 46.1, 8.9), Id::derived("tree", 46.1, 8.9));
        assert_ne!(Id::derived("tree", 46.1, 8.9), Id::derived("lamp", 46.1, 8.9));
    }

    #[test]
    fn decks_slope_between_their_ends() {
        let deck = Deck {
            structure: Structure::Bridge, layer: 1, line: vec![P::ZERO, P::new(10., 0.), P::new(20., 0.)], heights: vec![0., 5., 5.],
            outline: Shape::default(), asphalt: Shape::default(), roads: vec![], bore: Bore::STREET,
        };
        // Under 9, 5.5, 4 and 0 metres of ground.
        let bore = Bore::STREET;
        assert_eq!([9., 5.5, 4., 0.].map(|g| bore.height(g)), [5.2, 4.9, 4.3, 4.3]);
        assert_eq!([9., 5.5, 4., 0.].map(|g| bore.buried(g)), [true, true, false, false]);
        assert_eq!([-3., 5., 15., 40.].map(|x| deck.height(P::new(x, 3.))), [0., 2.5, 5., 5.]);
    }
}
