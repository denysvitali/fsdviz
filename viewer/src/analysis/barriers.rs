//! Inferred barriers from Bev3D edges. Short guardrail sections follow
//! sustained runs of returns 46–105 cm high beside the car; the folded steel
//! profile, posts, bolts and reflectors are illustrative. Coordinates are
//! Three's in the edges packet's car frame (x right, y up, z back); place
//! them with `relative(pose_at(packet time), playhead pose)`.
use crate::log::model::ObsPoint;
use crate::log::Track;
mod contour;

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
    edge_runs(points, false)
}

// The edges stream can contain more than one surface behind a wall.
// Take the closest dense face, with support along at least a metre of
// the bin. A pole or the end of a perpendicular wall cannot qualify.
fn tall_face<'a>(mut bin: &'a [usize], points: &[ObsPoint]) -> Option<&'a [usize]> {
    while bin.len() >= 4 {
        let first = points[bin[0]];
        let n = bin.partition_point(|&i| (points[i].y - first.y).abs() < 0.65);
        let (face, rest) = bin.split_at(n);
        let (mut lo, mut hi) = (first.x, first.x);
        for &i in face {
            lo = lo.min(points[i].x);
            hi = hi.max(points[i].x);
        }
        if n >= 4 && hi - lo >= 1. { return Some(face); }
        bin = rest;
    }
    None
}

fn edge_runs(points: &[ObsPoint], tall: bool) -> Vec<Vec<EdgePoint>> {
    let mut runs = vec![];
    let get = |i: usize| (points[i].x as f64, points[i].y as f64, points[i].z as f64);
    for side in [-1.0, 1.0] {
        let mut bins: Vec<Vec<usize>> = vec![vec![]; 52];
        for i in 0..points.len() {
            let (f, l, h) = get(i);
            let x = -l * side;
            let bin = (f / 2.0).floor() + 9.0;
            let candidate = if tall {
                // Higher returns from buildings, fences or vegetation.
                // Stay local and exclude rises above the road on ramps.
                (-14. ..34.).contains(&f) && (1.25..7.).contains(&x) && h > 1.05 && h <= 1.9
            } else {
                x > NEAR && x < 18.0 && (0.46..=1.05).contains(&h)
            };
            if candidate && bin >= 0.0 && bin < bins.len() as f64 {
                bins[bin as usize].push(i);
            }
        }
        let mut run: Vec<EdgePoint> = vec![];
        for (j, bin) in bins.iter_mut().enumerate() {
            if bin.len() < 3 {
                continue;
            }
            let bin: &[usize] = if tall {
                bin.sort_by(|&a, &b| get(a).1.abs().total_cmp(&get(b).1.abs()));
                let Some(face) = tall_face(bin, points) else { continue };
                face
            } else {
                bin.sort_by(|&a, &b| get(a).1.total_cmp(&get(b).1));
                bin
            };
            let x = -get(bin[bin.len() >> 1]).1;
            let z = 17.0 - 2.0 * j as f64;
            let (mut h, mut n) = (0.0, 0);
            for &i in bin {
                let (_, l, height) = get(i);
                if (-l - x).abs() < 0.65 {
                    h += height;
                    n += 1;
                }
            }
            if n < 3 {
                continue;
            }
            // Never bridge a missing bin with a tall face.
            let step = if tall { 2. } else { 4. };
            if run.last().is_some_and(|p| p.z - z > step || (p.x - x).abs() > 0.85) {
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

pub fn rail_parts(runs: Vec<Vec<EdgePoint>>, fast: bool) -> Vec<BoxPart> {
    parts(runs, fast, false, false)
}

/// Live only shows bands at sustained measured returns. The edges
/// stream doesn't identify a barrier type, posts or reflectors.
pub fn observed_edges(points: &[ObsPoint]) -> Vec<Vec<EdgePoint>> {
    let mut runs = raised_edges(points);
    let tall = edge_runs(points, true);
    // A single wall may also return a lower ledge. Avoid a second lip
    // in the same place. Keep separate guardrails in front of the wall.
    runs.retain(|run| !tall.iter().any(|wall| {
        run.iter().filter(|p| wall.iter().any(|q| q.z == p.z && (q.x - p.x).abs() < 0.6)).count() * 2 >= run.len()
    }));
    runs.extend(tall);
    runs
}

/// In a slow street the perimeter can turn through more than a right
/// angle. An empty result asks the caller for the sparse longitudinal fit.
pub fn street_edges(points: &[ObsPoint]) -> Vec<Vec<EdgePoint>> {
    let mut runs = contour::contours(points);

    // A low lip stays a kerb. Smooth the upper profile of a wall over
    // several returns so individual holes don't give it a serrated top.
    for run in &mut runs {
        let heights: Vec<_> = run.iter().map(|p| p.h).collect();
        for (i, p) in run.iter_mut().enumerate() {
            let local = &heights[i.saturating_sub(2)..(i + 3).min(heights.len())];
            let mean = local.iter().sum::<f64>() / local.len() as f64;
            p.h = if mean < 0.38 { mean.clamp(0.11, 0.17) } else { mean };
        }
        // Mixed kerb and grass returns can lift two neighbouring samples
        // without forming a wall. Keep a face only on a sustained rise.
        let mut i = 0;
        while i < run.len() {
            if run[i].h < 0.38 { i += 1; continue; }
            let start = i;
            while i < run.len() && run[i].h >= 0.38 { i += 1; }
            let face = &mut run[start..i];
            let length: f64 = face.windows(2).map(|w| (w[1].x - w[0].x).hypot(w[1].z - w[0].z)).sum();
            let peak = face.iter().map(|p| p.h).fold(0., f64::max);
            if length < 4.2 || peak < 0.58 || length < 6. && peak < 0.8 {
                for p in face { p.h = 0.16; }
            }
        }
        *run = smooth(run, true);
    }
    runs
}

fn smooth(run: &[EdgePoint], observed: bool) -> Vec<EdgePoint> {
    run.iter().enumerate().map(|(i, &p)| {
        if observed && (i == 0 || i + 1 == run.len()) { return p; }
        let a = run[i.saturating_sub(1)];
        let b = run.get(i + 1).copied().unwrap_or(p);
        let z = if observed { (a.z + 2. * p.z + b.z) / 4. } else { p.z };
        EdgePoint { x: (a.x + 2. * p.x + b.x) / 4., z, h: (a.h + 2. * p.h + b.h) / 4. }
    }).collect()
}

pub const WALL: u32 = 0xbeb7ab;
pub const CAP: u32 = 0xcac5bc;

pub fn observed_bands(runs: Vec<Vec<EdgePoint>>, ground: bool) -> Vec<BoxPart> {
    parts(runs, true, true, ground)
}

fn parts(runs: Vec<Vec<EdgePoint>>, fast: bool, observed: bool, ground: bool) -> Vec<BoxPart> {
    let mut parts = vec![];
    let cap = capacity(fast);
    let mut part = |p: [f64; 3], w: f64, h: f64, l: f64, yaw: f64, pitch: f64, color: u32, roll: f64| {
        if parts.len() < cap {
            parts.push(BoxPart { position: p, scale: [w, h, l], yaw, pitch, roll, color });
        }
    };
    for run in runs {
        // Dense runs are already smoothed for the ground texture.
        let smooth = if ground { run } else { smooth(&run, observed) };
        for i in 1..smooth.len() {
            let (a, b) = (smooth[i - 1], smooth[i]);
            let yaw = (a.x - b.x).atan2(a.z - b.z);
            let len = (a.x - b.x).hypot(a.z - b.z);
            let pitch = (b.h - a.h).atan2(len);
            let (x, y, z) = ((a.x + b.x) / 2.0, (a.h + b.h) / 2.0, (a.z + b.z) / 2.0);
            if observed {
                // Where the ground follows the scan, draw the low lip on
                // the ground itself. A second vertical strip would read
                // as a freestanding wall even for a 10 cm kerb.
                if len < 0.05 || ground && y < 0.38 { continue; }
                let l = len.hypot(b.h - a.h) + 0.06;
                // The observed height marks the lip. Run the shaded face
                // down past grade even at the taller end of the segment.
                let h = a.h.max(b.h) + 0.08;
                let width = if y < 0.38 { 0.16 } else { 0.25 };
                // Pitch around the lip. Rotating around the middle would
                // push the top sideways and leave daylight under the cap.
                let dz = 0.5 * h * pitch.sin();
                part([x - dz * yaw.sin(), y - h * 0.5 * pitch.cos(), z - dz * yaw.cos()], width, h, l, yaw, pitch, WALL, 0.);
                part([x, y, z], width + 0.035, 0.045, l, yaw, pitch, CAP, 0.);
                continue;
            }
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

    fn observed_parts(points: &[ObsPoint]) -> Vec<BoxPart> {
        observed_bands(observed_edges(points), false)
    }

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
    fn a_close_parapet_stays_whole() {
        // Returns wandering 2.2–2.8 m right of the car over 40 m.
        let pts: Vec<_> = (0..80).flat_map(|f| (0..3).map(move |k| obs(f as f32 * 0.5, -2.2 - (f / 16) as f32 * 0.1 - k as f32 * 0.1, 0.75))).collect();
        let runs = raised_edges(&pts);
        assert_eq!(runs.iter().map(Vec::len).collect::<Vec<_>>(), [20]);
    }

    #[test]
    fn live_shows_the_nearest_tall_face_without_making_a_guardrail() {
        let mut pts = vec![];
        for i in 0..48 {
            let f = i as f32 / 3.;
            pts.push(obs(f, -1.8, 1.5));
            pts.push(obs(f, -3.4, 1.4));
            pts.push(obs(f, -3.7, 1.4));
            pts.push(obs(f, 2.5, 1.35));
            pts.push(obs(f, 2.6, 0.8)); // lower ledge on the same wall
        }
        assert_eq!(raised_edges(&pts).len(), 1);
        let bands = observed_parts(&pts);
        assert_eq!(bands.len(), 2 * 7 * 2);
        for pair in bands.chunks_exact(2) {
            let [x, h, _] = pair[1].position;
            assert!((x - 1.8).abs() < 0.01 && (h - 1.5).abs() < 0.01 || (x + 2.5).abs() < 0.01 && (h - 1.35).abs() < 0.01);
        }
    }

    #[test]
    fn tall_faces_break_at_driveways_and_skip_sparse_or_isolated_returns() {
        let mut pts = vec![];
        for j in 0..13 {
            for k in 0..6 {
                let f = 2. * j as f32;
                if j != 6 { pts.push(obs(f + k as f32 * 0.33, 2., 1.4)); }
                pts.push(obs(f + k as f32 * 0.04, -3., 1.5)); // posts
                pts.push(obs(f + k as f32 * 0.33, -4., 2.2)); // ramp
            }
        }
        assert!(observed_parts(&pts).is_empty());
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
        let bands = observed_parts(&pts);
        assert_eq!(bands.len(), 2 * 9);
        for pair in bands.chunks_exact(2) {
            let (face, lip) = (&pair[0], &pair[1]);
            assert!((lip.position[0] - 4.05).abs() < 1e-6 && (lip.position[1] - 0.75).abs() < 0.01);
            assert!(face.position[1] - face.scale[1] * 0.5 < 0.);
            assert!((face.position[1] + face.scale[1] * 0.5 - lip.position[1]).abs() < 1e-6);
        }
        assert!(observed_parts(&pts[..18]).is_empty());
    }
}
