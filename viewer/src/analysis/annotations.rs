//! Track annotation geometry:
//! bounding boxes, heading arrows and labels with their crowding stagger.
//! The renderer projects the 3D points (Three's car frame: x right, y up,
//! z back) and strokes them on the overlay in screen pixels.
use crate::log::model::Track;

/// Box stroke colours: selected, other (CSS hex with alpha).
pub const BOX_COLORS: [&str; 2] = ["#0a55ff", "#115fccc9"];
pub const ARROW_COLOR: &str = "#ffce70";
/// Label row height and the furthest a label may climb from its anchor, px.
pub const LABEL_ROW: f64 = 24.0;
pub const LABEL_CLIMB: f64 = 96.0;

/// A point on the track's body: `side` metres right, `forward` metres ahead
/// of its centre, `h` up.
pub fn track_point(o: &Track, side: f64, forward: f64, h: f64) -> [f64; 3] {
    // UISV yaw increases clockwise; Three's rotation is its negation.
    let a = -(o.yaw as f64);
    let (s, c) = a.sin_cos();
    [-(o.y as f64) + side * c - forward * s, h, -(o.x as f64) - side * s - forward * c]
}

/// Bottom ring, top ring, vertical edges.
pub type TrackBox = ([[f64; 3]; 5], [[f64; 3]; 5], [[[f64; 3]; 2]; 4]);

/// The box outline: bottom ring (5 points, closed), top ring, then the four
/// vertical edges as point pairs.
pub fn track_box(o: &Track) -> TrackBox {
    let (w, l, h) = (o.width as f64 / 2.0, o.length as f64 / 2.0, o.height as f64);
    let corners = [[w, l], [w, -l], [-w, -l], [-w, l], [w, l]];
    let ring = |y: f64| corners.map(|[x, z]| track_point(o, x, z, y));
    let edges = [0, 1, 2, 3].map(|i| {
        let [x, z] = corners[i + 1];
        [track_point(o, x, z, 0.0), track_point(o, x, z, h)]
    });
    (ring(0.0), ring(h), edges)
}

/// The heading arrow ahead of the nose, 18 cm up: the shaft (2 points) and
/// the head polyline (3 points). Stroke 2.5 px.
pub fn heading_arrow(o: &Track) -> ([[f64; 3]; 2], [[f64; 3]; 3]) {
    let l = o.length as f64 / 2.0;
    let p = |x: f64, z: f64| track_point(o, x, l + z, 0.18);
    ([p(0.0, 0.0), p(0.0, 1.85)], [p(-0.55, 1.2), p(0.0, 1.85), p(0.55, 1.2)])
}

/// Where the label attaches, 40 cm above the roof.
pub fn label_anchor(o: &Track) -> [f64; 3] {
    track_point(o, 0.0, 0.0, o.height as f64 + 0.4)
}

/// `#id · range m` and/or `≈speed km/h`, joined; `None` when empty.
pub fn label_text(o: &Track, id_and_range: bool, speed: Option<f64>) -> Option<String> {
    let parts: Vec<String> = [
        id_and_range.then(|| format!("#{}  ·  {:.1} m", o.id, (o.x as f64).hypot(o.y as f64))),
        speed.map(|s| format!("≈{} km/h", (s + 0.5).floor())),
    ]
    .into_iter()
    .flatten()
    .collect();
    (!parts.is_empty()).then(|| parts.join("  ·  "))
}

/// Staggers crowded labels upward, keeping each attached to its track.
#[derive(Default)]
pub struct Labels {
    placed: Vec<(f64, f64, f64)>,
}

impl Labels {
    /// Starts a new frame.
    pub fn clear(&mut self) {
        self.placed.clear();
    }

    /// Places a label `width` px wide (text + 16) anchored at screen
    /// `(x, y)`. Returns its baseline y (the pill spans y−21..y; draw a
    /// leader line to the anchor when it moved), or `None` when it is off
    /// screen or would climb too far.
    pub fn place(&mut self, x: f64, y: f64, width: f64, screen: [f64; 2]) -> Option<f64> {
        if x < 0.0 || x > screen[0] || y < 0.0 || y > screen[1] {
            return None;
        }
        let mut p = y;
        while self.placed.iter().any(|&(qx, qy, qw)| (x - qx).abs() < (width + qw) / 2.0 + 3.0 && (p - qy).abs() < LABEL_ROW) {
            p -= LABEL_ROW;
        }
        if p < LABEL_ROW || y - p > LABEL_CLIMB {
            return None;
        }
        self.placed.push((x, p, width));
        Some(p)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn track(x: f32, y: f32, yaw: f32) -> Track {
        Track { x, y, yaw, width: 2.0, height: 1.5, length: 4.0, vx: f32::NAN, vy: f32::NAN, yaw_rate: 0., id: 7, kind: 1, alert: Default::default(), indicator: None }
    }

    #[test]
    fn boxes_and_arrows_follow_position_and_clockwise_yaw() {
        let o = track(10.0, 2.0, 0.0);
        let (bottom, top, edges) = track_box(&o);
        assert_eq!(bottom[0], [-1.0, 0.0, -12.0]);
        assert_eq!(top[2], [-3.0, 1.5, -8.0]);
        assert_eq!(edges[0][1][1], 1.5);
        let (shaft, _) = heading_arrow(&o);
        assert_eq!(shaft[1], [-2.0, 0.18, -13.85]);
        // Yawed 90° clockwise (to the right): the nose points along +x.
        let r = track(10.0, 2.0, std::f32::consts::FRAC_PI_2);
        let (shaft, _) = heading_arrow(&r);
        assert!((shaft[1][0] - (-2.0 + 3.85)).abs() < 1e-6 && (shaft[1][2] + 10.0).abs() < 1e-6);
    }

    #[test]
    fn labels_join_parts_and_stagger_without_drifting_away() {
        let o = track(3.0, 4.0, 0.0);
        assert_eq!(label_text(&o, true, Some(41.6)).unwrap(), "#7  ·  5.0 m  ·  ≈42 km/h");
        assert_eq!(label_text(&o, false, None), None);
        let mut labels = Labels::default();
        let screen = [800.0, 600.0];
        assert_eq!(labels.place(100.0, 300.0, 80.0, screen), Some(300.0));
        assert_eq!(labels.place(120.0, 300.0, 80.0, screen), Some(276.0));
        assert_eq!(labels.place(300.0, 300.0, 80.0, screen), Some(300.0));
        for _ in 0..3 {
            labels.place(110.0, 300.0, 80.0, screen);
        }
        assert_eq!(labels.place(110.0, 300.0, 80.0, screen), None);
        assert_eq!(labels.place(-5.0, 300.0, 80.0, screen), None);
    }
}
