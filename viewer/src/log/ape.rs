//! UISV enums and names, and the inspector-only payload readers. Names follow the MessageData union in 2026.44.3.2.
use super::details::{js, Put, Sink, Value};
use super::model::{Landmark, VolumeHead, FORECAST_POINTS, FORECAST_STRIDE};
use super::table::{FieldSet, Table};

pub const MESSAGES: [&str; 64] = [
    "NONE",
    "VehicleState",
    "Objects",
    "Furniture",
    "VisionLanes",
    "MapSplines",
    "MapData",
    "Debug",
    "LaneSupportStatus",
    "DriveOnNavStatus",
    "Perspective",
    "DebugDrawLines",
    "DebugText",
    "OccupancyGrid",
    "SmartSummon",
    "AutopilotHealth",
    "Sentry",
    "DrivableSpace",
    "BoundingBoxLines",
    "FrameUpdates",
    "DebugLayer",
    "BirdseyeLayer",
    "UIState",
    "BEVPoints",
    "ParkingStatus",
    "DriveMetrics",
    "ClearToGo",
    "BEV3D",
    "MultipartMessage",
    "SceneLayerPart",
    "MileageMetrics",
    "InterventionMetrics",
    "SpeedLimits",
    "LaneGraphGeometry",
    "SelfieCameraOccupancy",
    "ImageQualityIssues",
    "DriverlessApSignals",
    "ClosuresStatus",
    "DrivingProfileOverride",
    "TeleopApSignals",
    "RearCrossTrafficAlert",
    "AutopilotUiControls",
    "FsdDestinationBehaviors",
    "RouteBehaviorOverride",
    "SkinnedMeshes",
    "AudioInferenceOutput",
    "FauxTOI",
    "RideStatus",
    "WirelessCharging",
    "RodeoMaintenanceSignalsOverride",
    "FaultInjectionData",
    "AutopilotSettingOverrides",
    "DrivingProfileRequest",
    "FsdPanelUi",
    "ApSpeechControl",
    "RemoteAccessState",
    "AutopilotSupportedDrivingProfiles",
    "AutopilotDrivingProfilesData",
    "SelectableStreamInfo",
    "Heartbeat",
    "OccupancyStatus",
    "AutopilotRodeoControls",
    "RainSensingSignals",
    "ContextualMaxSpeedActivation",
];

/// Not from the APE: the recorder wraps the replies of the car's map
/// service as this type (docs/format.md).
pub const MAP_REPLY: u8 = 200;

/// The message type's name, if known.
pub fn message_name(id: u8) -> Option<&'static str> {
    if id == MAP_REPLY {
        return Some("MapReply");
    }
    MESSAGES.get(id as usize).copied()
}

/// Track classes (type 2 field 0).
pub const OBJECTS: [&str; 32] = [
    "UNKNOWN",
    "PASSENGER_CAR",
    "LIGHT_TRUCK",
    "TRUCK_2AXLE",
    "TRUCK_MULTIAXLE",
    "MOTORCYCLE",
    "BICYCLE",
    "PEDESTRIAN",
    "MINIVAN",
    "BUS",
    "AMBULANCE",
    "POLICE",
    "SCHOOL_BUS",
    "FIRE_TRUCK",
    "CONSTRUCTION",
    "TESLA_MODELS",
    "TESLA_MODEL3",
    "TESLA_MODELX",
    "TESLA_MODELY",
    "ANIMAL",
    "CUBOID",
    "GOLF_CART",
    "TRAILER",
    "TRAIN",
    "GARBAGE_TRUCK",
    "STREET_SWEEPER",
    "TRAM",
    "THREE_WHEELER",
    "SCOOTER",
    "SKATEBOARD",
    "WHEELCHAIR",
    "STROLLER",
];

/// Type 21 layers.
pub const BIRDSEYE: [&str; 10] = [
    "DenseEdges",
    "DenseLines",
    "DenseEdgeTypes",
    "DenseLineTypes",
    "DenseInverseDrivableSpaces",
    "DenseQuantizedLineHeading",
    "DenseStaticEdgeRegion",
    "DenseAggregatedBev3D",
    "DenseQuantizedEdgeHeading",
    "DenseCrosswalk",
];

pub const GEARS: [&str; 5] = ["Unknown", "Park", "Neutral", "Drive", "Reverse"];
/// `GEARS` index of Park.
pub const PARK: u8 = 1;
pub const DRIVE: u8 = 3;
/// `GEARS` index of Reverse.
pub const REVERSE: u8 = 4;

const DIRECTIONS: [&str; 5] = ["left", "straight", "right", "U-turn", "any"];
const COLORS: [&str; 5] = ["Other", "Red", "Green", "Amber", "White"];

/// StaticObjectType entries observed in Objects field 1. The same lights may
/// also come from Furniture in another order and pose.
impl Landmark {
    /// A light's direction (types 3–27).
    pub fn direction(&self) -> Option<&'static str> {
        (3..=27).contains(&self.kind).then(|| DIRECTIONS[(self.kind as usize - 3) / 5])
    }
    /// Light colour 0–3 (other, red, green, amber); 0 for non-lights.
    pub fn state(&self) -> u8 {
        let color = (self.kind as i32 - 3).rem_euclid(5) as u8;
        if self.direction().is_some() && color <= 3 {
            color
        } else {
            0
        }
    }
    pub fn label(&self) -> String {
        let arrow = match self.kind {
            46 => Some("left"),
            47 => Some("right"),
            49 => Some("straight"),
            51 => Some("straight + right"),
            _ => None,
        };
        match (self.direction(), self.kind) {
            (Some(d), _) => format!("{} light · {d}", COLORS[(self.kind as usize - 3) % 5]),
            (None, 2) => "Unknown light".into(),
            (None, 68) => format!("Speed sign · {}", self.value),
            _ => match arrow {
                Some(a) => format!("Arrow · {a}"),
                None => match super::fields::label("Static", 0, self.kind.into()) {
                    Some(name) => name[..1].to_string() + &name[1..].to_lowercase().replace('_', " "),
                    None => format!("Class {}", self.kind),
                },
            },
        }
    }
}

/// Reads type 2 field 1. `None` when a present entry is malformed.
pub(crate) fn landmarks(t: &Table, mut each: impl FnMut(Landmark) -> Option<()>) -> Option<()> {
    for c in t.try_children(1)? {
        let Some(p) = c.field(2).filter(|&p| p + 24 <= c.d.len()) else { continue };
        let value = c.u32(6);
        let dimensions = c.field(3)
            .filter(|&q| q + 12 <= c.p + c.inline_size().unwrap_or_default())
            .map(|q| [q, q + 4, q + 8].map(|i| c.f32_at(i).unwrap_or_default()))
            .unwrap_or_default();
        each(Landmark {
            dimensions,
            kind: c.u8(0),
            value,
            id: u16::try_from(c.u32(4)).unwrap_or(0),
            x: c.f32_at(p)?,
            y: c.f32_at(p + 4)?,
            height: c.f32_at(p + 8)?,
            yaw: c.f32_at(p + 20)?,
        })?;
    }
    Some(())
}

/// BEVPoints fields 4 and 14: two parallel 40-point arrays spaced in
/// distance. `Ok(None)` when absent or empty, `Err` for another layout.
pub(crate) fn forecast(t: &Table) -> Result<Option<(f32, [i16; FORECAST_STRIDE * FORECAST_POINTS])>, ()> {
    if !t.has(4) && !t.has(14) {
        return Ok(None);
    }
    let path = t.vector(4, 10, 40).ok_or(())?;
    let motion = t.vector(14, 6, 40).ok_or(())?;
    if path.1 == 0 && motion.1 == 0 {
        return Ok(None);
    }
    if path.1 != FORECAST_POINTS || (motion.1 != 0 && motion.1 != path.1) {
        return Err(());
    }
    let s = FORECAST_STRIDE;
    let mut data = [0i16; FORECAST_STRIDE * FORECAST_POINTS];
    for i in 0..path.1 {
        let p = i * s;
        for j in 0..4 {
            data[p + j] = t.i16_at(path.0 + 10 * i + 2 * j).ok_or(())?;
        }
        if motion.1 == 0 {
            // An explicitly empty motion vector means geometry only.
            data[p + 4] = -1;
        } else {
            for j in 0..3 {
                data[p + 4 + j] = t.i16_at(motion.0 + 6 * i + 2 * j).ok_or(())?;
            }
        }
        let (distance, ms, angle) = (data[p + 2], data[p + 4], data[p + 5]);
        if (motion.1 != 0 && (distance < 0 || !(0..=3000).contains(&ms)))
            || !(0..=6284).contains(&angle)
            || (p > 0 && (distance < data[p - s + 2] || ms < data[p - s + 4]))
        {
            return Err(());
        }
    }
    // The first point is at the car; its time includes the elapsed horizon.
    let duration = if motion.1 == 0 { -1.0 } else { (data[data.len() - 3] as f32 - data[4] as f32) / 1000.0 };
    Ok(Some((duration, data)))
}

fn words<'a>(t: &Table<'a>, j: usize, limit: usize) -> Option<impl Iterator<Item = u16> + 'a> {
    let (start, count) = t.vector(j, 2, limit)?;
    let d = t.d;
    Some((0..count).map(move |i| u16::from_le_bytes([d[start + 2 * i], d[start + 2 * i + 1]])))
}

/// The packed BEV3D volume (type 27): alternating u16 skip and occupied
/// lengths. Calls `run` per word once the layout checks out.
pub(crate) fn volume<S: Sink>(t: &Table, s: &mut S, mut run: impl FnMut(u16) -> Option<()>) -> Option<VolumeHead> {
    let v = t.child(0)?;
    if !(0..12).all(|j| v.has(j)) {
        return None;
    }
    let mut dims = [0u16; 7];
    for (d, i) in dims.iter_mut().zip([0, 1, 2, 3, 4, 5, 10]) {
        *d = v.u16_at(v.field(i)?)?;
    }
    let origin = v.field(6)?;
    let (_, n) = v.vector(8, 2, 65536)?;
    if dims[0] != 384 || dims[1] != 255 || dims[2] != 12 || n % 2 == 1 {
        return None;
    }
    let (mut end, mut occupied) = (0u64, 0u64);
    let mut runs = words(&v, 8, 65536)?;
    while let (Some(skip), Some(on)) = (runs.next(), runs.next()) {
        end += skip as u64 + on as u64;
        occupied += on as u64;
    }
    if end > 384 * 255 * 12 {
        return None;
    }
    let pose = t.field(1);
    let offset = match pose {
        Some(p) => Some([t.f32_at(p + 4)?, t.f32_at(p + 8)?, t.f32_at(p + 12)?]),
        None => None,
    };
    let frame = match pose {
        Some(p) => Some(t.u16_at(p)?),
        None => None,
    };
    let origin_cm = [v.i16_at(origin)?, v.i16_at(origin + 2)?, v.i16_at(origin + 4)?];
    let rgba = v.u32_be_at(v.field(7)?)?;
    let channel9 = v.bytes(9, 65536)?;
    v.vector(11, 2, 65536)?;
    if let (Some(f), Some(o)) = (frame, offset) {
        s.num("Frame", f);
        s.nums("Offset", &o.map(f64::from));
    }
    s.num("Occupied cells", occupied as f64);
    s.nums("Grid", &[dims[0], dims[1], dims[2]].map(f64::from));
    s.nums("Extent (cm)", &[dims[3], dims[4], dims[5]].map(f64::from));
    s.nums("Origin (cm)", &origin_cm.map(f64::from));
    s.num("Field 10", dims[6]);
    s.text_with("RGBA", || format!("{rgba:x}"));
    s.value("Runs", || Value::U16(words(&v, 8, 65536).unwrap().collect()));
    s.value("Channel 9", || Value::U8(channel9.to_vec()));
    s.value("Channel 11", || Value::U16(words(&v, 11, 65536).unwrap().collect()));
    for w in words(&v, 8, 65536)? {
        run(w)?;
    }
    Some(VolumeHead {
        grid: [dims[0], dims[1], dims[2]],
        extent_cm: [dims[3], dims[4], dims[5]],
        origin_cm,
        occupied: occupied as u32,
    })
}

fn flags<S: Sink>(t: &Table, ids: &[usize], s: &mut S) {
    for &i in ids {
        s.value_with(|| format!("Code {i}"), || Value::Num(t.u8(i) as f64));
    }
}

fn f32s<const N: usize>(t: &Table, ids: &[usize; N]) -> Option<[f64; N]> {
    let mut values = [0.; N];
    for (v, &i) in values.iter_mut().zip(ids) {
        *v = t.f32(i)?.into();
    }
    Some(values)
}

/// Type 8. The two sensor channels do not determine the intervention.
pub(crate) fn lane_support<S: Sink>(t: &Table, s: &mut S) -> Option<[u8; 2]> {
    flags(t, &[0, 4, 5, 8], s);
    for i in [1, 2] {
        if !t.has(i) {
            continue;
        }
        let side = t.child(i)?;
        let interval = match side.field(3) {
            Some(p) => side.u64_at(p)? as i64 as f64,
            None => 0.0,
        };
        let label = if i == 1 { "Channel 1 · state / values / interval" } else { "Channel 2 · state / values / interval" };
        s.nums(label, &[side.u8(0) as f64, side.f32(1)? as f64, side.f32(2)? as f64, interval]);
    }
    let third = t.child(3)?;
    third.field_set()?;
    let (side, action) = (third.u8(0), third.u8(2));
    s.nums("Lane support · side / value / intervention", &[side as f64, third.f32(1)? as f64, action as f64]);
    Some([side, action])
}

/// Inspector readers for types without a scene stream (TypeScript
/// `auxiliary`). `fields` is non-empty. `None`: unsupported layout.
pub(crate) fn auxiliary<S: Sink>(id: u8, t: &Table, fields: &FieldSet, s: &mut S) -> Option<()> {
    match id {
        6 => {
            t.empty_vector(11)?;
            let (start, count) = t.vector(12, 16, 512)?;
            let mut candidates = Vec::with_capacity(if S::ON { count } else { 0 });
            for i in 0..count {
                let p = start + i * 16;
                let (a, b, w) = (t.u64_at(p)?, t.u32_at(p + 8)?, t.f32_at(p + 12)?);
                if S::ON {
                    candidates.push(format!("{a} / {b} / {}", js::to_precision(w as f64, 5)));
                }
            }
            flags(t, &[0, 1, 5, 13, 14], s);
            if t.has(9) {
                if t.u32(9) == f32::MAX.to_bits() {
                    s.text("Field 9", "Unset");
                } else {
                    s.num("Field 9", t.f32(9)?);
                }
            }
            s.num("Field 10", t.u32(10));
            s.text_with("Map candidates · ID / code / weight", || {
                if candidates.is_empty() {
                    "None".into()
                } else {
                    candidates.join("\n")
                }
            });
            s.num("Field 15", t.u32(15));
        }
        19 => {
            let (start, count) = t.vector(0, 16, 256)?;
            let mut data = Vec::with_capacity(if S::ON { count * 4 } else { 0 });
            for i in 0..count {
                let p = start + i * 16;
                let row = [t.u16_at(p)? as f32, t.f32_at(p + 4)?, t.f32_at(p + 8)?, t.f32_at(p + 12)?];
                if S::ON {
                    data.extend_from_slice(&row);
                }
            }
            s.value("Frame offsets · ID / X / Y / angle", || Value::F32(data));
        }
        30 => {
            if !fields.any(&[0, 1, 2, 3, 4, 9, 10, 11, 12, 13, 14, 15, 16, 27]) {
                return None;
            }
            let a = f32s(t, &[0, 1, 2, 3, 4])?;
            let b = f32s(t, &[9, 10, 11])?;
            let f12 = match t.field(12) {
                Some(p) => Some([t.u32_at(p)? as f64, t.u32_at(p + 4)? as f64, t.u32_at(p + 8)? as f64]),
                None => None,
            };
            let c = f32s(t, &[13, 14, 15, 16])?;
            let f27 = t.bytes(27, 256)?;
            s.nums("Distance counters · 0–4", &a);
            s.nums("Distance counters · 9–11", &b);
            s.nums("Field 12", f12.as_ref().map_or(&[][..], |v| v.as_slice()));
            s.nums("Distance counters · 13–16", &c);
            s.value("Field 27", || Value::U8(f27.to_vec()));
        }
        31 => {
            if !fields.any(&[0, 1, 2]) {
                return None;
            }
            s.num("Interventions", t.u32(0));
            s.num("Counter 1", t.u32(1));
            s.num("Counter 2", t.u32(2));
        }
        34 => {
            let mut scores: [Vec<f32>; 4] = Default::default();
            for (j, out) in scores.iter_mut().enumerate() {
                let classes = if j == 3 { 4 } else { 3 };
                let (start, count) = t.vector(j, 4, 7 * classes)?;
                if count != 7 * classes {
                    return None;
                }
                for i in 0..count {
                    let v = t.f32_at(start + i * 4)?;
                    if !(0.0..=1.0).contains(&v) {
                        return None;
                    }
                    if S::ON {
                        out.push(v);
                    }
                }
            }
            flags(t, &[4, 5, 6], s);
            for (j, v) in scores.into_iter().enumerate() {
                let classes = if j == 3 { 4 } else { 3 };
                s.value_with(|| format!("Scores {j} · 7 × {classes}"), || Value::F32(v));
            }
        }
        35 => {
            if !t.has(0) {
                return None;
            }
            t.empty_vector(0)?;
            s.num("Image quality issues", 0);
        }
        41 => {
            if !fields.any(&[0, 1, 9, 12, 15, 26]) {
                return None;
            }
            for j in [9, 12, 26] {
                t.empty_vector(j)?;
            }
            let f15 = match t.field(15) {
                Some(p) => Some([t.f32_raw_at(p)? as f64, t.f32_raw_at(p + 4)? as f64, t.f32_raw_at(p + 8)? as f64]),
                None => None,
            };
            flags(t, &[0, 1], s);
            s.nums("Field 15", f15.as_ref().map_or(&[][..], |v| v.as_slice()));
        }
        47 => {
            if !fields.only(&[25, 27, 28]) {
                return None;
            }
            t.empty_vector(25)?;
            t.empty_vector(28)?;
            flags(t, &[27], s);
        }
        25 | 58 if fields.only(&[0]) && fields.has(0) => flags(t, &[0], s),
        53 => {
            if !t.has(0) {
                return None;
            }
            flags(t, &[0], s);
        }
        57 => {
            let (a, b) = (t.bytes(0, 64)?, t.bytes(1, 64)?);
            s.value("Profile list 0", || Value::U8(a.to_vec()));
            s.value("Profile list 1", || Value::U8(b.to_vec()));
            s.num("Profile code", t.u8(3));
        }
        59 => {
            if !t.has(0) {
                return None;
            }
            s.num("Sequence", t.u32(0));
        }
        _ => return None,
    }
    Some(())
}
