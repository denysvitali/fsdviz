//! Signs and road markings from Objects field 1 (StaticObjectType,
//! `uisv-enums.json` `Static.0`). Positions, classes, headings and speed
//! values come from the log; every face design, paint shape, post and
//! dimension is illustrative. Coordinates are Three's in the car frame
//! (x right, y up, z back). Traffic lights (2–27) belong to the signal
//! layer and road obstacles to `analysis::obstacles`.
use crate::log::model::Landmark;

/// Speed sign class (value = the limit).
pub const SPEED_SIGN: u8 = 68;
/// Bars across the road for people on foot.
pub const CROSSWALK: u8 = 29;
/// A painted bicycle.
pub const BICYCLE: u8 = 63;
/// Painted arrow plane, metres (width across, length along the lane).
pub const ARROW_SIZE: [f64; 2] = [1.8, 4.35];
/// Sign face radius (the steel back disc is 0.39 m, 5.5 cm thick).
pub const SIGN_RADIUS: f64 = 0.38;
/// Face centre height for a sign whose report sits at road level.
pub const DEFAULT_SIGN_HEIGHT: f64 = 2.0;
/// Most symbols drawn per packet.
pub const MAX_SYMBOLS: usize = 96;

/// Paint on the road: UNKNOWN (0, flat and heading-aligned in every
/// drive), crosswalk, keep clear, two-way left turn lane, stop line and
/// every ROAD_MARKING_* class (46–67).
pub fn is_marking(kind: u8) -> bool {
    matches!(kind, 0 | 29..=32 | 43 | 46..=67)
}

/// Arrow markings (46–60): left, right, forward and U-turn combinations.
pub fn is_arrow(kind: u8) -> bool {
    (46..=60).contains(&kind)
}

/// Outline of a speed sign face.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FaceShape {
    Disc,
    Square,
    Diamond,
}

/// The fs_sign design (instance tint.x): 0 red ring, 1 limit ends,
/// 2 road works, 3 blue minimum, 4 digital, 5 white square, 6 yellow
/// square, 7 blue square, 8 yellow diamond.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Face {
    pub shape: FaceShape,
    pub style: u8,
}

/// The face for a speed sign class (68, 70–79, 81–87).
pub fn speed_face(kind: u8) -> Option<Face> {
    use FaceShape::*;
    let (shape, style) = match kind {
        68 | 72 | 76 | 78 | 79 | 81 => (Disc, 0),
        71 => (Disc, 1),
        82 => (Disc, 2),
        83 => (Disc, 3),
        77 => (Disc, 4),
        85 => (Square, 5),
        70 | 73 | 74 | 75 | 86 => (Square, 6),
        84 => (Square, 7),
        87 => (Diamond, 8),
        _ => return None,
    };
    Some(Face { shape, style })
}

/// Signs drawn as procedural plates: stop, yield, pedestrian crossing,
/// generic sign, inactive stop, roundabout and the zone start/end signs
/// (88–101).
pub fn is_plate(kind: u8) -> bool {
    matches!(kind, 1 | 28 | 33 | 35 | 44 | 69 | 88..=101)
}

/// One sign or marking to draw.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Symbol {
    pub kind: u8,
    pub value: u32,
    /// Car frame, forward/left metres.
    pub x: f64,
    pub y: f64,
    pub height: f64,
    pub yaw: f64,
}

/// Placement of a sign's parts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SignParts {
    pub face: [f64; 3],
    /// Back plate, 3 cm behind the face.
    pub back: [f64; 3],
    /// Unit-height pole centre (scaled to `height`), 7 cm behind the back.
    pub pole: [f64; 3],
    pub height: f64,
}

impl Symbol {
    /// Painted on the road (not on a post).
    pub fn marking(&self) -> bool {
        is_marking(self.kind)
    }
    pub fn speed(&self) -> bool {
        speed_face(self.kind).is_some()
    }
    /// The digits a speed face shows: 1–200, else none (limit ends signs
    /// can report 4294967294).
    pub fn digits(&self) -> u32 {
        if (1..=200).contains(&self.value) { self.value } else { 0 }
    }
    /// The face (sign) or paint plane (3.5 cm above the road) centre;
    /// rotate it by `yaw` about Y.
    pub fn position(&self) -> [f64; 3] {
        [-self.y, if self.marking() { 0.035 } else { self.height }, -self.x]
    }
    /// The back plate and pole of a sign on a post.
    pub fn sign_parts(&self) -> Option<SignParts> {
        if self.marking() {
            return None;
        }
        let face = self.position();
        let (s, c) = self.yaw.sin_cos();
        let back = [face[0] - 0.03 * s, face[1], face[2] - 0.03 * c];
        let pole = [back[0] - 0.07 * s, self.height / 2.0, back[2] - 0.07 * c];
        Some(SignParts { face, back, pole, height: self.height })
    }
}

/// Signs and markings to draw from one Objects packet. The same marking
/// can be reported twice, a few metres apart along the lane: overlapping
/// copies with the same class and axis are combined (the raw stream stays
/// unchanged for inspection). Speed signs need a height of 0.6–10 m and
/// class 68 a limit of 1–200; plates reported at road level stand at
/// [`DEFAULT_SIGN_HEIGHT`].
pub fn road_symbols(items: &[Landmark]) -> Vec<Symbol> {
    let mut symbols: Vec<Symbol> = vec![];
    for item in items {
        if symbols.len() >= MAX_SYMBOLS {
            break;
        }
        let mut it = Symbol {
            kind: item.kind,
            value: item.value,
            x: item.x as f64,
            y: item.y as f64,
            height: item.height as f64,
            yaw: item.yaw as f64,
        };
        if ![it.x, it.y, it.height, it.yaw].iter().all(|v| v.is_finite()) {
            continue;
        }
        let tall = (0.6..=10.0).contains(&it.height);
        if it.speed() {
            if tall && (it.kind != SPEED_SIGN || it.digits() > 0) {
                symbols.push(it);
            }
            continue;
        }
        if is_plate(it.kind) {
            if !tall {
                it.height = DEFAULT_SIGN_HEIGHT;
            }
            symbols.push(it);
            continue;
        }
        if !it.marking() {
            continue;
        }
        let (s, c) = it.yaw.sin_cos();
        let same = symbols.iter().position(|o| {
            if o.kind != it.kind || (o.yaw - it.yaw).cos() < 0.98 {
                return false;
            }
            let (x, y) = (it.x - o.x, it.y - o.y);
            (c * x + s * y).abs() < 3.1 && (c * y - s * x).abs() < 0.65
        });
        match same {
            None => symbols.push(it),
            Some(i) => {
                let o = &mut symbols[i];
                o.x = (o.x + it.x) / 2.0;
                o.y = (o.y + it.y) / 2.0;
            }
        }
    }
    symbols
}

#[cfg(test)]
mod tests {
    use super::*;

    fn item(kind: u8, value: u32, x: f32, y: f32, height: f32, yaw: f32) -> Landmark {
        Landmark { dimensions: [0.; 3], x, y, height, yaw, value, id: 0, kind }
    }

    #[test]
    fn merges_overlapping_copies_of_the_same_arrow() {
        let s = road_symbols(&[
            item(46, 0, 10.0, 0.0, 0.0, 0.0),
            item(46, 0, 12.0, 0.2, 0.0, 0.01),
            // Another lane, another symbol, the opposite direction: kept.
            item(46, 0, 11.0, 3.0, 0.0, 0.0),
            item(47, 0, 10.0, 0.0, 0.0, 0.0),
            item(46, 0, 10.0, 0.0, 0.0, 3.0),
            // A traffic light belongs to the signal layer: dropped.
            item(5, 0, 10.0, 0.0, 0.0, 0.0),
        ]);
        assert_eq!(s.len(), 4);
        assert!((s[0].x - 11.0).abs() < 1e-6 && (s[0].y - 0.1).abs() < 1e-6);
    }

    #[test]
    fn keeps_plausible_speed_signs_on_a_pole() {
        let s = road_symbols(&[
            item(68, 50, 20.0, -4.0, 2.2, 0.0),
            item(68, 0, 20.0, -4.0, 2.2, 0.0),
            item(68, 80, 20.0, -4.0, 0.3, 0.0),
            item(68, 250, 20.0, -4.0, 2.2, 0.0),
        ]);
        assert_eq!(s.len(), 1);
        assert_eq!(s[0].digits(), 50);
        let p = s[0].sign_parts().unwrap();
        assert!((p.face[0] - 4.0).abs() < 1e-6 && (p.face[1] - 2.2).abs() < 1e-6 && (p.face[2] + 20.0).abs() < 1e-6);
        assert!((p.back[2] + 20.03).abs() < 1e-9 && (p.pole[2] + 20.1).abs() < 1e-9);
        assert!((p.pole[1] - 1.1).abs() < 1e-6);
        let arrow = road_symbols(&[item(49, 0, 8.0, 1.0, 0.0, 0.0)])[0];
        assert_eq!((arrow.position()[1], arrow.sign_parts()), (0.035, None));
    }

    #[test]
    fn classifies_every_static_object_class_once() {
        for kind in 0..=101u8 {
            let light = (2..=27).contains(&kind);
            let obstacle = crate::analysis::obstacles::Obstacle::from_class(kind).is_some();
            let n = [light, obstacle, is_marking(kind), speed_face(kind).is_some(), is_plate(kind)].iter().filter(|&&b| b).count();
            assert_eq!(n, 1, "class {kind}");
        }
    }

    #[test]
    fn keeps_limit_ends_without_digits_and_lifts_road_level_plates() {
        let s = road_symbols(&[
            item(71, 4294967294, 20.0, -4.0, 2.5, 0.0),
            item(71, 60, 20.0, -4.0, 2.5, 0.0),
            item(1, 0, 15.0, -3.0, -0.7, 0.2),
            item(35, 0, 15.0, -3.0, -0.2, 0.0),
            item(1, 0, 15.0, -3.0, 2.5, 0.0),
        ]);
        assert_eq!(s.iter().map(|s| s.digits()).collect::<Vec<_>>(), [0, 60, 0, 0, 0]);
        assert_eq!(s.iter().map(|s| s.height).collect::<Vec<_>>(), [2.5, 2.5, DEFAULT_SIGN_HEIGHT, DEFAULT_SIGN_HEIGHT, 2.5]);
    }
}
