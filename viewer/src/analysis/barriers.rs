//! Barriers from Bev3D edges. The car's view and Replay's map draw the
//! [`faces`] of the [`memory`]. The plain replay infers short guardrail
//! sections from one packet: sustained runs of returns 46–105 cm high beside
//! the car. The folded steel profile, posts, bolts and reflectors are
//! illustrative. Coordinates are Three's in the packet's car frame (x right,
//! y up, z back); place them with `relative(pose_at(packet time), playhead
//! pose)`.
use crate::log::model::ObsPoint;
use crate::log::Track;
pub mod evidence;
pub mod memory;
pub mod outline;
mod parking;
mod profile;

/// Dense edge scans can be nearly two seconds apart on slow turns.
/// Keep a shorter lifetime for sparse packets and explicit clears.
pub fn edge_lifetime(points: usize) -> f64 {
    if points >= 64 { 2.2 } else { 1.5 }
}
/// Closest roadside fitted, metres from the car's centre. A wider gate
/// chops the right-hand parapet of a narrow road into stray stubs.
const NEAR: f64 = 2.0;
/// Returns this close around a tracked box are off it, metres.
const HULL: f32 = 0.3;
/// The colour of returns off road users, also those that were never tracked.
const USER: u32 = 0xff4d4d;

/// Drops the returns off road users, so a queue alongside can't pass for a
/// wall. `tracks` are as of the edges packet, in its car frame.
pub fn off_tracks(points: &[ObsPoint], tracks: &[Track]) -> Vec<ObsPoint> {
    let on = |p: &ObsPoint, t: &Track| {
        let (sin, cos) = t.yaw.sin_cos();
        let (x, y) = (p.x - t.x, p.y - t.y);
        // An implausibly large box mustn't take real walls with it.
        t.length <= 25.0 && t.width <= 10.0 && (x * cos - y * sin).abs() <= t.length / 2.0 + HULL && (x * sin + y * cos).abs() <= t.width / 2.0 + HULL
    };
    points.iter().copied().filter(|p| p.color != USER && !tracks.iter().any(|t| on(p, t))).collect()
}

/// A run sample: lateral `x`, longitudinal `z` and mean height `h`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EdgePoint {
    pub x: f64,
    pub z: f64,
    pub h: f64,
    /// Share of returns reaching the scan ceiling along a fitted face.
    /// An isolated height sample gives no such evidence.
    pub tall: f64,
}

impl EdgePoint {
    pub fn new(x: f64, z: f64, h: f64) -> Self {
        Self { x, z, h, tall: 0. }
    }

    pub fn lerp(self, to: Self, t: f64) -> Self {
        let mix = |a, b| a + (b - a) * t;
        Self { x: mix(self.x, to.x), z: mix(self.z, to.z), h: mix(self.h, to.h), tall: mix(self.tall, to.tall) }
    }
}

/// Sustained raised edges on either side of the car (runs of ≥ 7 bins).
/// The median of each 2 m longitudinal bin rejects outliers and the
/// scattered returns around vehicles. A run breaks before bridging a side
/// road or an exit (over 4 m) or a lateral jump over 0.85 m.
pub fn raised_edges(points: &[ObsPoint]) -> Vec<Vec<EdgePoint>> {
    let mut runs = vec![];
    let get = |i: usize| (points[i].x as f64, points[i].y as f64, points[i].z as f64);
    for side in [-1.0, 1.0] {
        let mut bins: Vec<Vec<usize>> = vec![vec![]; 52];
        for i in 0..points.len() {
            let (f, l, h) = get(i);
            let x = -l * side;
            let bin = (f / 2.0).floor() + 9.0;
            if x > NEAR && x < 18.0 && (0.46..=1.05).contains(&h) && bin >= 0.0 && bin < bins.len() as f64 {
                bins[bin as usize].push(i);
            }
        }
        let mut run: Vec<EdgePoint> = vec![];
        for (j, bin) in bins.iter_mut().enumerate() {
            if bin.len() < 3 {
                continue;
            }
            bin.sort_by(|&a, &b| get(a).1.total_cmp(&get(b).1));
            let x = -get(bin[bin.len() >> 1]).1;
            let z = 17.0 - 2.0 * j as f64;
            let (mut h, mut n) = (0.0, 0);
            for &i in bin.iter() {
                let (_, l, height) = get(i);
                if (-l - x).abs() < 0.65 {
                    h += height;
                    n += 1;
                }
            }
            if n < 3 {
                continue;
            }
            if run.last().is_some_and(|p| p.z - z > 4.0 || (p.x - x).abs() > 0.85) {
                if run.len() >= 7 {
                    runs.push(std::mem::take(&mut run));
                }
                run.clear();
            }
            run.push(EdgePoint::new(x, z, h / n as f64));
        }
        if run.len() >= 7 {
            runs.push(run);
        }
    }
    runs
}

/// One instanced unit box: centre, scale `(w, h, l)`, Euler rotation
/// (`pitch`, `yaw`, `roll`) in YXZ order and an sRGB colour.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoxPart {
    pub position: [f64; 3],
    pub scale: [f64; 3],
    pub yaw: f64,
    pub pitch: f64,
    pub roll: f64,
    pub color: u32,
}

/// Instance capacity (barriers.ts's InstancedMesh sizes).
pub const fn capacity(fast: bool) -> usize {
    if fast {
        520
    } else {
        1020
    }
}

/// The guardrail boxes for one edges packet: posts, the folded W-section
/// (fast: one beam with two light bands), bolts and every fourth post's
/// amber reflector. At most [`capacity`] parts.
pub fn barrier_parts(points: &[ObsPoint], fast: bool) -> Vec<BoxPart> {
    rail_parts(raised_edges(points), fast)
}

fn smooth(run: &[EdgePoint]) -> Vec<EdgePoint> {
    run.iter().enumerate().map(|(i, &p)| {
        let a = run[i.saturating_sub(1)];
        let b = run.get(i + 1).copied().unwrap_or(p);
        EdgePoint::new((a.x + 2. * p.x + b.x) / 4., p.z, (a.h + 2. * p.h + b.h) / 4.)
    }).collect()
}

pub const WALL: u32 = 0xbeb7ab;
pub const CAP: u32 = 0xcac5bc;

/// One remembered face, a point a metre, with the land along each step's
/// `perp()`.
#[derive(Clone, Debug)]
pub struct Run {
    pub face: outline::Face,
    pub line: Vec<EdgePoint>,
}

/// The remembered faces, with the `low` kerbs where nothing else draws them.
pub fn faces<'a>(lines: impl Iterator<Item = &'a Vec<outline::Lip>>, low: bool) -> Vec<Run> {
    let (lo, hi) = if low { (0.04, 0.1) } else { (0.25, 0.45) };
    let mut runs = vec![];
    for line in lines {
        let points: Vec<_> = line.iter().step_by(2).chain(line.last().filter(|_| line.len().is_multiple_of(2))).map(|p| {
            let h = f64::from(p.height);
            (p.face, EdgePoint { x: p.at.x.into(), z: p.at.y.into(), h: h * super::terrain::smoothstep(h, lo, hi), tall: p.tall.into() })
        }).collect();
        for stands in points.chunk_by(|a, b| a.1.h > 0. && b.1.h > 0.).filter(|c| c.len() > 1) {
            let mut from = 0;
            for run in stands.chunk_by(|a, b| a.0 == b.0) {
                // One ends where the next begins, at its own height.
                let mut line: Vec<_> = run.iter().map(|p| p.1).collect();
                from += run.len();
                let end = line[line.len() - 1];
                line.extend(stands.get(from).map(|next| EdgePoint { x: next.1.x, z: next.1.z, ..end }));
                if line.len() > 1 { runs.push(Run { face: run[0].0, line }); }
            }
        }
    }
    runs
}

/// A face and its cap per section of a wall. The returns identify neither
/// a material nor what is above them, so it is plain.
pub fn wall_parts(runs: &[Vec<EdgePoint>], fast: bool) -> Vec<BoxPart> {
    let mut parts = vec![];
    for w in runs.iter().flat_map(|r| r.windows(2)) {
        let (a, b) = (w[0], w[1]);
        let len = (a.x - b.x).hypot(a.z - b.z);
        let y = (a.h + b.h) / 2.;
        if len < 0.05 || y < 0.03 { continue; }
        if parts.len() + 3 > capacity(fast) { break; }
        let yaw = (a.x - b.x).atan2(a.z - b.z);
        let pitch = (b.h - a.h).atan2(len);
        let (x, z) = ((a.x + b.x) / 2., (a.z + b.z) / 2.);
        let l = len.hypot(b.h - a.h) + 0.06;
        let width = 0.16 + 0.09 * super::terrain::smoothstep(y, 0.2, 0.5);
        let mut part = |position, scale, pitch, color| parts.push(BoxPart { position, scale, yaw, pitch, roll: 0., color });
        // It stands upright from below grade to the lower end. Only what is
        // above that slopes, turned around the lip or the top would shift.
        let low = a.h.min(b.h);
        part([x, (low - 0.08) / 2., z], [width, low + 0.08, len + 0.06], 0., WALL);
        let h = (b.h - a.h).abs();
        if h > 0.02 {
            let dz = 0.5 * h * pitch.sin();
            part([x - dz * yaw.sin(), y - h * 0.5 * pitch.cos(), z - dz * yaw.cos()], [width, h, l], pitch, WALL);
        }
        part([x, y, z], [width + 0.035, 0.045, l], pitch, CAP);
    }
    parts
}

pub fn rail_parts(runs: Vec<Vec<EdgePoint>>, fast: bool) -> Vec<BoxPart> {
    let mut parts = vec![];
    let cap = capacity(fast);
    let mut part = |p: [f64; 3], w: f64, h: f64, l: f64, yaw: f64, pitch: f64, color: u32, roll: f64| {
        if parts.len() < cap {
            parts.push(BoxPart { position: p, scale: [w, h, l], yaw, pitch, roll, color });
        }
    };
    for run in runs {
        let smooth = smooth(&run);
        for i in 1..smooth.len() {
            let (a, b) = (smooth[i - 1], smooth[i]);
            let yaw = (a.x - b.x).atan2(a.z - b.z);
            let len = (a.x - b.x).hypot(a.z - b.z);
            let pitch = (b.h - a.h).atan2(len);
            let (x, y, z) = ((a.x + b.x) / 2.0, (a.h + b.h) / 2.0, (a.z + b.z) / 2.0);
            let side = super::markings::js_sign(x);
            let (dx, dz) = (yaw.cos() * side, -yaw.sin() * side);
            part([a.x + dx * 0.108, a.h / 2.0, a.z + dz * 0.108], 0.12, a.h, 0.092, yaw, 0.0, 0x909598, 0.0);
            if fast {
                part([x, y, z], 0.09, 0.27, len + 0.04, yaw, pitch, 0xacb0b4, 0.0);
                for sign in [-1.0, 1.0] {
                    part([x, y + sign * 0.1, z], 0.17, 0.074, len + 0.05, yaw, pitch, 0xffffff, 0.0);
                }
            } else {
                // Fold one continuous W-section toward the road. Keep all
                // faces, folded lips and mounting hardware in the same draw.
                for sign in [-1.0, 1.0] {
                    for band in [0.0, 1.0] {
                        let roll = side * sign * if band != 0.0 { -0.79 } else { 0.79 };
                        part([x, y + sign * (0.034 + band * 0.068), z], 0.009, 0.101, len + 0.02, yaw, pitch, 0xf3f4f6, roll);
                    }
                    part([x + 0.035 * dx, y + sign * 0.146, z + 0.035 * dz], 0.011, 0.026, len + 0.02, yaw, pitch, 0xc9cdd0, 0.0);
                }
                part([a.x + 0.02 * dx, a.h, a.z + 0.02 * dz], 0.023, 0.039, 0.039, yaw, 0.0, 0x64686c, 0.0);
            }
            if i % 4 == 1 {
                part([a.x, a.h + 0.18, a.z], 0.1, 0.08, 0.044, yaw, 0.0, 0xff9835, 0.0);
            }
        }
    }
    parts
}

#[cfg(test)]
mod tests {
    use super::*;

    fn obs(f: f32, l: f32, h: f32) -> ObsPoint {
        ObsPoint { x: f, y: l, z: h, color: 0 }
    }

    #[test]
    fn returns_off_tracked_vehicles_are_not_walls() {
        // A 10 m truck 3 m to the left, turned 30° toward the car's right.
        let yaw = 30f32.to_radians();
        let truck = Track {
            x: 6.0, y: 3.0, yaw, width: 2.5, height: 3.0, length: 10.0, vx: 0.0, vy: 0.0, yaw_rate: 0.,
            id: 1, alert: Default::default(), kind: 3, indicator: None,
        };
        let along = |d: f32, side: f32| obs(6.0 + d * yaw.cos() + side * yaw.sin(), 3.0 - d * yaw.sin() + side * yaw.cos(), 0.8);
        let on = [along(0.0, 0.0), along(5.0, 1.25), along(-5.2, -1.4)];
        let off = [along(5.6, 0.0), along(0.0, 1.8), along(0.0, -1.8)];
        let kept = off_tracks(&[on, off].concat(), &[truck]);
        assert_eq!(kept.iter().map(|p| (p.x, p.y)).collect::<Vec<_>>(), off.map(|p| (p.x, p.y)));
        // The car says what else is a road user, such as one it doesn't track.
        assert!(off_tracks(&off.map(|p| ObsPoint { color: USER, ..p }), &[]).is_empty());
    }

    #[test]
    fn a_close_parapet_stays_whole() {
        // Returns wandering 2.2–2.8 m right of the car over 40 m.
        let pts: Vec<_> = (0..80).flat_map(|f| (0..3).map(move |k| obs(f as f32 * 0.5, -2.2 - (f / 16) as f32 * 0.1 - k as f32 * 0.1, 0.75))).collect();
        let runs = raised_edges(&pts);
        assert_eq!(runs.iter().map(Vec::len).collect::<Vec<_>>(), [20]);
    }

    #[test]
    fn fits_a_sustained_rail_and_breaks_at_gaps() {
        let mut pts = vec![];
        // A rail 4 m right of the car (left = −4) from 0 to 20 m ahead, a
        // 6 m gap, then a short stub that stays out.
        for f in (0..40).chain(52..60) {
            for k in 0..3 {
                pts.push(obs(f as f32 * 0.5, -4.0 - k as f32 * 0.05, 0.75));
            }
        }
        // Isolated returns, too low or too high: ignored.
        pts.push(obs(5.0, 6.0, 0.8));
        pts.push(obs(5.0, -4.0, 0.2));
        pts.push(obs(5.0, -4.0, 1.4));
        let runs = raised_edges(&pts);
        assert_eq!(runs.len(), 1);
        assert_eq!(runs[0].len(), 10);
        for p in &runs[0] {
            assert!((p.x - 4.05).abs() < 1e-6 && (p.h - 0.75).abs() < 1e-6);
        }
        let parts = barrier_parts(&pts, true);
        // Per section: post + beam + 2 bands, plus reflectors on sections 1, 5, 9.
        assert_eq!(parts.len(), 9 * 4 + 3);
        assert!(barrier_parts(&pts, false).len() > parts.len());
        assert!(barrier_parts(&[], false).is_empty());
    }
}
