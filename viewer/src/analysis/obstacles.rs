//! Road obstacles from Objects field 1 (StaticObjectType, `uisv-enums.json`
//! `Static.0`): cones, barriers, debris, barrier arms, crash cushion
//! markers, gates, bins, posts and speed bumps. The log gives a ground
//! point per object (height ≈ road level; cones, bins and posts carry no
//! heading on 2026.44.x drives, speed bumps do); the shapes drawn for them
//! are illustrative.

use crate::log::model::Landmark;

/// Which illustrative shape a StaticObjectType class gets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Obstacle {
    /// CONE (34).
    Cone,
    /// BARRIER (36).
    Barrier,
    /// DEBRIS (37).
    Debris,
    /// ARM (38): a barrier boom.
    Arm,
    /// CRUSH_MARKER (39): a crash cushion's chevron marker.
    CrushMarker,
    /// GATE (40).
    Gate,
    /// TRASH_BIN (41).
    Bin,
    /// WATER_BIN (42): a barrel that cushions a crash.
    Drum,
    /// POLE (45): bollards and roadside delineator posts.
    Pole,
    /// SPEED_BUMP (80): a hump across the lane.
    Bump,
}

impl Obstacle {
    pub const ALL: [Obstacle; 10] = [
        Obstacle::Cone,
        Obstacle::Barrier,
        Obstacle::Debris,
        Obstacle::Arm,
        Obstacle::CrushMarker,
        Obstacle::Gate,
        Obstacle::Bin,
        Obstacle::Drum,
        Obstacle::Pole,
        Obstacle::Bump,
    ];

    pub fn from_class(kind: u8) -> Option<Self> {
        Some(match kind {
            34 => Obstacle::Cone,
            36 => Obstacle::Barrier,
            37 => Obstacle::Debris,
            38 => Obstacle::Arm,
            39 => Obstacle::CrushMarker,
            40 => Obstacle::Gate,
            41 => Obstacle::Bin,
            42 => Obstacle::Drum,
            45 => Obstacle::Pole,
            80 => Obstacle::Bump,
            _ => return None,
        })
    }
}

/// One obstacle to draw, car frame forward/left metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Placed {
    pub kind: Obstacle,
    pub x: f64,
    pub y: f64,
    /// Heading about Y like the signs (0 when the log has none).
    pub yaw: f64,
    pub dimensions: [f32; 3],
}

impl Placed {
    /// Scene position of the base (on the road plane).
    pub fn position(&self) -> [f64; 3] {
        [-self.y, 0.0, -self.x]
    }
}

/// Most obstacles drawn per packet (a drive peaked at 6 cones and 17 posts).
pub const MAX_OBSTACLES: usize = 256;
/// Farther reports are dropped (cones were seen out to ~110 m, one post
/// at 470 m was an outlier).
pub const MAX_RANGE: f64 = 150.0;

/// The obstacles in one Objects packet. Reports must be finite, within
/// [`MAX_RANGE`] and near road level (|height| ≤ 3 m).
pub fn road_obstacles(items: &[Landmark]) -> Vec<Placed> {
    items
        .iter()
        .filter_map(|it| {
            let kind = Obstacle::from_class(it.kind)?;
            let (x, y, h, yaw) = (it.x as f64, it.y as f64, it.height as f64, it.yaw as f64);
            let fine = [x, y, h, yaw].iter().all(|v| v.is_finite());
            (fine && h.abs() <= 3.0 && x.hypot(y) <= MAX_RANGE).then_some(Placed { kind, x, y, yaw, dimensions: it.dimensions })
        })
        .take(MAX_OBSTACLES)
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn item(kind: u8, x: f32, y: f32, height: f32) -> Landmark {
        Landmark { dimensions: [0.; 3], x, y, height, yaw: 0.0, value: 0, id: 0, kind }
    }

    #[test]
    fn keeps_obstacle_classes_near_the_road() {
        let items = [
            item(34, 43.75, 3.66, -0.31),
            item(45, 20.0, -6.0, 0.4),
            item(42, 8.0, 4.0, -0.1),
            item(68, 20.0, -4.0, 2.2),
            item(49, 8.0, 0.0, 0.0),
            item(45, 470.0, 3.0, 0.0),
            item(34, 10.0, 0.0, 9.0),
            item(37, f32::NAN, 0.0, 0.0),
        ];
        let got = road_obstacles(&items);
        assert_eq!(got.iter().map(|p| p.kind).collect::<Vec<_>>(), [Obstacle::Cone, Obstacle::Pole, Obstacle::Drum]);
        let p = got[0].position();
        assert!((p[0] + 3.66).abs() < 1e-5 && p[1] == 0.0 && (p[2] + 43.75).abs() < 1e-5);
    }

    #[test]
    fn caps_a_packet() {
        let items = vec![item(34, 5.0, 0.0, 0.0); MAX_OBSTACLES + 10];
        assert_eq!(road_obstacles(&items).len(), MAX_OBSTACLES);
    }
}
