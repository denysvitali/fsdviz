//! Barriers from Bev3D edges. The car's view and Replay's map draw the
//! [`walls`] of the [`memory`]. The plain replay infers short guardrail
//! sections from one packet: sustained runs of returns 46–105 cm high beside
//! the car. The folded steel profile, posts, bolts and reflectors are
//! illustrative. Coordinates are Three's in the packet's car frame (x right,
//! y up, z back); place them with `relative(pose_at(packet time), playhead
//! pose)`.
use crate::log::model::ObsPoint;
use crate::log::Track;
pub mod memory;
pub mod outline;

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

/// Drops the returns off tracked road users, so a queue alongside can't
/// pass for a wall. `tracks` are as of the edges packet, in its car frame.
pub fn off_tracks(points: &[ObsPoint], tracks: &[Track]) -> Vec<ObsPoint> {
    let on = |p: &ObsPoint, t: &Track| {
        let (sin, cos) = t.yaw.sin_cos();
        let (x, y) = (p.x - t.x, p.y - t.y);
        // An implausibly large box mustn't take real walls with it.
        t.length <= 25.0 && t.width <= 10.0 && (x * cos - y * sin).abs() <= t.length / 2.0 + HULL && (x * sin + y * cos).abs() <= t.width / 2.0 + HULL
    };
    points.iter().copied().filter(|p| !tracks.iter().any(|t| on(p, t))).collect()
}

/// A run sample: lateral `x`, longitudinal `z` and mean height `h`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EdgePoint {
    pub x: f64,
    pub z: f64,
    pub h: f64,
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
            run.push(EdgePoint { x, z, h: h / n as f64 });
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
    /// How much a wall looks like stone, 0..1.
    pub stone: f64,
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
        EdgePoint { x: (a.x + 2. * p.x + b.x) / 4., z: p.z, h: (a.h + 2. * p.h + b.h) / 4. }
    }).collect()
}

pub const WALL: u32 = 0xbeb7ab;
pub const CAP: u32 = 0xcac5bc;

/// The remembered faces, a point a metre, with the `low` kerbs where nothing
/// else draws them. A face grows out of its kerb rather than appear at a
/// threshold.
pub fn walls<'a>(lines: impl Iterator<Item = &'a Vec<outline::Lip>>, low: bool) -> Vec<Vec<EdgePoint>> {
    let (lo, hi) = if low { (0.04, 0.1) } else { (0.25, 0.45) };
    let mut runs = vec![];
    for line in lines {
        let points: Vec<_> = line.iter().step_by(2).chain(line.last().filter(|_| line.len().is_multiple_of(2))).map(|p| {
            let h = f64::from(p.height);
            EdgePoint { x: p.at.x.into(), z: p.at.y.into(), h: h * super::terrain::smoothstep(h, lo, hi) }
        }).collect();
        runs.extend(points.chunk_by(|a, b| a.h > 0. || b.h > 0.).filter(|c| c.len() > 1).map(|c| c.to_vec()));
    }
    runs
}

/// Whether there is road on both sides of a wall between `a` and `b`.
fn between_roads(a: EdgePoint, b: EdgePoint, road: &impl Fn(f64, f64) -> bool) -> bool {
    let (x, z) = ((a.x + b.x) / 2., (a.z + b.z) / 2.);
    let len = (b.x - a.x).hypot(b.z - a.z).max(1e-6);
    let (nx, nz) = ((b.z - a.z) / len, (a.x - b.x) / len);
    [-1., 1.].iter().all(|side| [1.5, 3., 4.5, 6.].iter().any(|d| road(x + nx * d * side, z + nz * d * side)))
}

/// A face and its cap per section of [`walls`]. The returns don't identify a
/// material, nor what is above them. What holds up a `road` or parts two is
/// concrete. Other tall walls mostly hold back a slope: stone, also where
/// they run out. Low ones are plain.
pub fn wall_parts(runs: Vec<Vec<EdgePoint>>, fast: bool, road: impl Fn(f64, f64) -> bool) -> Vec<BoxPart> {
    let mut parts = vec![];
    let runs: Vec<_> = runs.into_iter().map(|run| {
        let parting: Vec<_> = (1..run.len()).map(|i| between_roads(run[i - 1], run[i], &road)).collect();
        (run, parting)
    }).collect();
    for (run, parting, i) in runs.iter().flat_map(|(r, p)| (1..r.len()).map(move |i| (r, p, i))) {
        let (a, b) = (run[i - 1], run[i]);
        // Points are a metre apart. A kerb stays one beside a wall.
        let around = &run[i.saturating_sub(6)..(i + 6).min(run.len())];
        let tall = if a.h.max(b.h) < 0.25 { 0. } else { around.iter().fold(0., |h, p| p.h.max(h)) };
        let near = &parting[(i - 1).saturating_sub(10)..(i + 10).min(parting.len())];
        let share = near.iter().filter(|p| **p).count() as f64 / near.len() as f64;
        let stone = super::terrain::smoothstep(tall, 0.9, 1.2) * (1. - super::terrain::smoothstep(share, 0.15, 0.4));
        let len = (a.x - b.x).hypot(a.z - b.z);
        let y = (a.h + b.h) / 2.;
        if len < 0.05 || y < 0.03 { continue; }
        if parts.len() + 2 > capacity(fast) { break; }
        let yaw = (a.x - b.x).atan2(a.z - b.z);
        let pitch = (b.h - a.h).atan2(len);
        let (x, z) = ((a.x + b.x) / 2., (a.z + b.z) / 2.);
        let l = len.hypot(b.h - a.h) + 0.06;
        // Run the face down past grade even at the taller end.
        let h = a.h.max(b.h) + 0.08;
        let width = 0.16 + 0.09 * super::terrain::smoothstep(y, 0.2, 0.5);
        // Pitch around the lip. Rotating around the middle would push the
        // top sideways and leave daylight under the cap.
        let dz = 0.5 * h * pitch.sin();
        let mut part = |position, w, h, color| parts.push(BoxPart { position, scale: [w, h, l], yaw, pitch, roll: 0., color, stone });
        part([x - dz * yaw.sin(), y - h * 0.5 * pitch.cos(), z - dz * yaw.cos()], width, h, WALL);
        part([x, y, z], width + 0.035, 0.045, CAP);
    }
    parts
}

pub fn rail_parts(runs: Vec<Vec<EdgePoint>>, fast: bool) -> Vec<BoxPart> {
    let mut parts = vec![];
    let cap = capacity(fast);
    let mut part = |p: [f64; 3], w: f64, h: f64, l: f64, yaw: f64, pitch: f64, color: u32, roll: f64| {
        if parts.len() < cap {
            parts.push(BoxPart { position: p, scale: [w, h, l], yaw, pitch, roll, color, stone: 0. });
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
            x: 6.0, y: 3.0, yaw, width: 2.5, height: 3.0, length: 10.0, vx: 0.0, vy: 0.0,
            id: 1, alert: Default::default(), kind: 3, indicator: None,
        };
        let along = |d: f32, side: f32| obs(6.0 + d * yaw.cos() + side * yaw.sin(), 3.0 - d * yaw.sin() + side * yaw.cos(), 0.8);
        let on = [along(0.0, 0.0), along(5.0, 1.25), along(-5.2, -1.4)];
        let off = [along(5.6, 0.0), along(0.0, 1.8), along(0.0, -1.8)];
        let kept = off_tracks(&[on, off].concat(), &[truck]);
        assert_eq!(kept.iter().map(|p| (p.x, p.y)).collect::<Vec<_>>(), off.map(|p| (p.x, p.y)));
    }

    #[test]
    fn a_wall_between_two_roads_is_not_stone() {
        let wall = |road: fn(f64, f64) -> bool| {
            let run = (0..30).map(|z| EdgePoint { x: 0., z: z.into(), h: 2. }).collect();
            wall_parts(vec![run], false, road).iter().map(|p| p.stone).collect::<Vec<_>>()
        };
        assert!(wall(|x, _| x < -1.).iter().all(|s| *s == 1.));
        assert!(wall(|x, _| x.abs() > 2.).iter().all(|s| *s == 0.));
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
