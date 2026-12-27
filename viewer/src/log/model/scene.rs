//! What the packets of the scene decode to, one compact record each.
use super::blob::Blob;
use super::column::{Column, Lists, Stream};

#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq, Eq)]
pub enum Indicator {
    Left = 1,
    Right = 2,
    Both = 3,
}

impl Indicator {
    pub fn as_str(self) -> &'static str {
        match self {
            Indicator::Left => "left",
            Indicator::Right => "right",
            Indicator::Both => "both",
        }
    }
}

/// Type 1 motion. Acceleration describes the observed motion, not pedals.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, Default, PartialEq)]
pub struct Motion {
    /// Steering wheel degrees, positive right.
    pub steering: f32,
    /// m/s², positive forward.
    pub longitudinal: f32,
    /// m/s², positive left.
    pub lateral: f32,
    /// rad/s, positive left.
    pub yaw_rate: f32,
    pub indicator: Option<Indicator>,
}

/// Type 9 control state is independent of GPS availability.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NavState {
    pub behavior: u8,
    pub status: u8,
    pub lane_change: u8,
    pub reason: u8,
    pub counter: u32,
}

/// Object state and normalized closest-in-path tint from the same type 2 packet.
/// Resolve the vector index before any track filtering, joining or smoothing.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ObjectAlert {
    pub state: u8,
    pub headway: u8,
    pub lead: bool,
    pub lamp_flags: u8,
}

/// Type 2 dynamic object in the car frame (x forward, y left, metres).
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct Track {
    pub x: f32,
    pub y: f32,
    pub yaw: f32,
    pub width: f32,
    pub height: f32,
    pub length: f32,
    /// Forward/left displacement rates; `vx` is NaN when absent (see `rates`).
    pub vx: f32,
    pub vy: f32,
    /// Track.4.5, clockwise relative to the car in rad/s. Zero if unavailable.
    pub yaw_rate: f32,
    pub id: u16,
    pub alert: ObjectAlert,
    /// Object class (`ape::OBJECTS`).
    pub kind: u8,
    pub indicator: Option<Indicator>,
}

impl Track {
    pub fn rates(&self) -> Option<(f32, f32)> {
        (!self.vx.is_nan()).then_some((self.vx, self.vy))
    }
}

/// Type 2 static object (field 1): lights, signs, arrows.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct Landmark {
    pub dimensions: [f32; 3],
    pub x: f32,
    pub y: f32,
    pub height: f32,
    pub yaw: f32,
    /// Field 6, e.g. a speed sign's limit.
    pub value: u32,
    /// Field 4: cones, posts, bins and the like keep it while they are in
    /// view, whatever their class. 0 is none.
    pub id: u16,
    pub kind: u8,
}

/// Type 3 class 1 object (field 11 position).
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct Object {
    pub x: f32,
    pub y: f32,
    pub height: f32,
}

/// Type 3 class 3 traffic light.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct Signal {
    pub x: f32,
    pub y: f32,
    pub height: f32,
    pub state: u8,
    /// Furniture.10 code 2 on this head.
    pub right_arrow: bool,
}

#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct LanePoint {
    pub x: f32,
    pub dx: f32,
    pub y: f32,
    pub dy: f32,
}

/// Type 4 lane: three polylines (fields 3, 4, 5) in [`Lanes::points`].
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct Lane {
    pub ego: bool,
    pub styles: [u8; 2],
    pub start: u32,
    pub len: [u8; 3],
}

impl Lane {
    /// Whether an edge of this style is paint and solid. A 5 divides the
    /// directions: the car traces a solid line there, and lanes on both
    /// sides report it. None is a kerb or not known.
    pub fn paint(style: u8) -> Option<bool> {
        match style { 4 | 5 => Some(true), 6 => Some(false), _ => None }
    }
}

#[derive(bincode::Encode, bincode::Decode, Clone, Debug, Default)]
pub struct Lanes {
    pub packets: Lists<Lane>,
    /// Type 8.3 direction and intervention. Repeated active samples refresh expiry.
    pub support: Stream<[u8; 2]>,
    pub points: Column<LanePoint>,
}

impl Lanes {
    pub(crate) fn set_support(&mut self, time: f64, value: [u8; 2]) {
        if value[1] != 0 || self.support.last().is_some_and(|(_, v)| v[1] != 0) {
            self.support.push(time, value);
        }
    }

    /// The three polylines of a lane.
    pub fn lines(&self, lane: &Lane) -> [&[LanePoint]; 3] {
        let all = self.points.slice(lane.start as usize, lane.len.iter().map(|&n| n as usize).sum());
        let (a, rest) = all.split_at(lane.len[0] as usize);
        let (b, c) = rest.split_at(lane.len[1] as usize);
        [a, b, c]
    }
}

/// Type 23 detection point in cm (car frame).
#[repr(C)]
#[derive(bytemuck::Pod, bytemuck::Zeroable, bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq, Eq)]
pub struct BevPoint {
    pub x: i16,
    pub y: i16,
    pub direction: i16,
    /// Raw fourth word. Higher values predict a more persistent trace.
    pub score: u16,
}

#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq, Eq)]
pub struct PointGroup {
    pub kind: u8,
    /// White/yellow like BevAgg Lines; 0 when absent.
    pub color: u8,
    pub start: u32,
    pub len: u32,
}

#[derive(bincode::Encode, bincode::Decode, Clone, Debug, Default)]
pub struct BevPoints {
    pub frame: u16,
    pub packets: Lists<PointGroup>,
    pub points: Column<BevPoint>,
}

impl BevPoints {
    pub fn points(&self, g: &PointGroup) -> &[BevPoint] {
        self.points.slice(g.start as usize, g.len as usize)
    }
}

pub const FORECAST_STRIDE: usize = 7;
pub const FORECAST_POINTS: usize = 40;

/// Type 23 trajectory, spaced in distance. Per point: forward cm, left cm,
/// path cm, speed cm/s, ms, heading mrad, acceleration cm/s².
#[repr(C)]
#[derive(bytemuck::Pod, bytemuck::Zeroable, bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct Forecast {
    /// Seconds covered (0 for a stationary packet).
    /// -1 when the path has no timing vector.
    pub duration: f32,
    pub data: [i16; FORECAST_STRIDE * FORECAST_POINTS],
}

/// Type 21 birdseye scan: LZ4 rasters (384 × 255), decoded on demand.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct Scan {
    pub frame: u16,
    pub value: Blob,
    pub area: Option<Blob>,
    pub feature: Option<Blob>,
}

#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, Default, PartialEq)]
pub struct Transform {
    pub x: f64,
    pub y: f64,
    pub angle: f64,
}

pub fn compose(a: Transform, b: Transform) -> Transform {
    let (s, c) = a.angle.sin_cos();
    Transform { x: a.x + c * b.x - s * b.y, y: a.y + s * b.x + c * b.y, angle: a.angle + b.angle }
}

/// A parking JPEG tile (type 29), left in the file.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct Tile {
    pub jpeg: Blob,
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub layers: u8,
    /// Dense tiles use 7.5 cm cells, the surface 3.75 cm.
    pub dense: bool,
}

impl Tile {
    pub fn step(&self) -> f32 {
        if self.dense {
            0.075
        } else {
            0.0375
        }
    }
}

pub const DENSE_TILES: usize = 17;

/// One keyframe's parking scene: surface plus up to 17 dense parts.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct Parking {
    pub id: u32,
    pub pose: Transform,
    pub surface: Tile,
    pub dense: [Option<Tile>; DENSE_TILES],
}

/// Type 24 parking bay.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct Bay {
    pub x: f32,
    pub y: f32,
    pub dx: f32,
    pub dy: f32,
    pub length: f32,
    pub width: f32,
}

/// Planar type 20 layers report whole centimetres. Keep them that way
/// until a diagnostic layer actually draws a packet.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq, Eq)]
pub struct PlanarPoint {
    pub x_cm: i16,
    pub y_cm: i16,
    pub color: u32,
}

impl From<PlanarPoint> for ObsPoint {
    fn from(p: PlanarPoint) -> Self {
        Self { x: (f64::from(p.x_cm) / 100.) as f32, y: (f64::from(p.y_cm) / 100.) as f32, z: 0., color: p.color }
    }
}

/// Type 20 observation point (metres) with its 0xRRGGBB colour.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq)]
pub struct ObsPoint {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub color: u32,
}

/// Type 27 packed volume; the runs alternate skip and occupied lengths.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, PartialEq, Eq)]
pub struct VolumeHead {
    /// Rows, columns, layers (384, 255, 12).
    pub grid: [u16; 3],
    pub extent_cm: [u16; 3],
    pub origin_cm: [i16; 3],
    pub occupied: u32,
}

/// Radians.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, Default, PartialEq)]
pub struct LatLon {
    pub lat: f64,
    pub lon: f64,
}
