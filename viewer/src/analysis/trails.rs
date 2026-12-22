//! Recent paths of the visible tracks.
use super::route::{route_index, Pose};
use crate::log::model::{Lists, Track};

/// A past position in the latest frame (+x right, -z forward), with its
/// age in seconds before the playhead.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrailPoint {
    pub x: f64,
    pub z: f64,
    pub age: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Trail {
    pub id: u16,
    /// Newest first.
    pub points: Vec<TrailPoint>,
}

struct Active {
    id: u16,
    kind: u8,
    trail: usize,
    last: TrailPoint,
}

/// Matches the last visible frame, then walks backwards once for all
/// tracks (up to 3 s, 256 packets). Every update is checked for ID reuse,
/// but only ~12 samples/s are kept for drawing. `selected` limits it to
/// one track.
pub fn trails<P: Pose>(tracks: &Lists<Track>, route: &[P], time: f64, selected: Option<u16>) -> Vec<Trail> {
    let mut result: Vec<Trail> = vec![];
    let Some(lo) = tracks.index_at(time).map(|i| i + 1) else { return result };
    let latest_time = tracks.time(lo - 1);
    if time - latest_time >= 0.5 {
        return result;
    }
    let Some(origin_index) = route_index(route, latest_time) else { return result };
    let origin = &route[origin_index];
    if time - origin.time() >= 0.5 || !origin.heading().is_finite() {
        return result;
    }
    let (sin, cos) = origin.heading().sin_cos();
    let mut active: Vec<Active> = vec![];
    for t in tracks.items(lo - 1) {
        if selected.is_some_and(|s| s != t.id) {
            continue;
        }
        let last = TrailPoint { x: -t.y as f64, z: -t.x as f64, age: time - latest_time };
        result.push(Trail { id: t.id, points: vec![last] });
        let state = Active { id: t.id, kind: t.kind, trail: result.len() - 1, last };
        // A repeated ID keeps the last one, like a Map.
        match active.iter_mut().find(|a| a.id == t.id) {
            Some(a) => *a = state,
            None => active.push(state),
        }
    }
    let mut fix_index = origin_index;
    // Bounds cover three seconds at the observed ~55 Hz, even with bursty logs.
    let mut i = lo as i64 - 2;
    while i >= (lo as i64 - 256).max(0) && !active.is_empty() {
        let k = i as usize;
        i -= 1;
        let stamp = tracks.time(k);
        let age = time - stamp;
        if age > 3.0 || tracks.time(k + 1) - stamp >= 0.5 {
            break;
        }
        while route[fix_index].time() > stamp {
            if fix_index == 0 || route[fix_index].gap() || origin_index - fix_index >= 512 {
                return result;
            }
            fix_index -= 1;
        }
        let fix = &route[fix_index];
        if stamp - fix.time() >= 0.5 || !fix.heading().is_finite() {
            break;
        }
        // Project past ego position and its forward/left axes into the
        // latest frame, compensating for ego turns.
        let (east, north) = (fix.east() - origin.east(), fix.north() - origin.north());
        let (right, forward) = (east * sin - north * cos, east * cos + north * sin);
        let (s, c) = (fix.heading() - origin.heading()).sin_cos();
        let frame = tracks.items(k);
        active.retain_mut(|state| {
            // The last track with this ID, like a Map.
            let Some(t) = frame.iter().rev().find(|t| t.id == state.id) else { return false };
            if t.kind != state.kind {
                return false;
            }
            let (tx, ty) = (t.x as f64, t.y as f64);
            let (x, z) = (right - s * tx - c * ty, -forward - c * tx + s * ty);
            let dt = age - state.last.age;
            // Allow position noise but split discontinuous jumps between frames.
            if (x - state.last.x).hypot(z - state.last.z) > 2.0 + 70.0 * dt {
                return false;
            }
            state.last = TrailPoint { x, z, age };
            let points = &mut result[state.trail].points;
            if age - points[points.len() - 1].age >= 0.08 {
                points.push(state.last);
            }
            true
        });
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::pose::{test_pose, PoseSample};
    use crate::analysis::velocity::test_track;

    fn fix(time: f64, east: f64, north: f64, heading: f64, gap: bool) -> PoseSample {
        PoseSample { meters: 0.0, ..test_pose(time, east, north, heading, gap) }
    }

    fn lists(packets: &[(f64, Vec<Track>)]) -> Lists<Track> {
        let mut s = Lists::default();
        for (t, v) in packets {
            for &x in v {
                s.stage(x).unwrap();
            }
            s.commit(*t, ());
        }
        s
    }

    fn track(id: u16, x: f32, y: f32, kind: u8) -> Track {
        test_track(id, kind, x, y, 0.0)
    }

    #[test]
    fn projects_a_parked_object_through_ego_translation_and_a_quarter_turn() {
        let route = [fix(0.0, 0.0, 0.0, 0.0, false), fix(0.25, 1.0, 0.0, 0.0, false), fix(0.5, 2.0, 0.0, std::f64::consts::FRAC_PI_2, false)];
        let tracks = lists(&[
            (0.0, vec![track(0, 5.0, 3.0, 1)]),
            (0.25, vec![track(0, 4.0, 3.0, 1)]),
            (0.5, vec![track(0, 3.0, -3.0, 1), track(2, 12.0, 0.0, 1)]),
        ]);
        let result = trails(&tracks, &route, 0.5, Some(0));
        assert_eq!(result.len(), 1);
        assert_eq!(result[0].points.iter().map(|p| p.age).collect::<Vec<_>>(), vec![0.0, 0.25, 0.5]);
        for p in &result[0].points {
            assert!((p.x - 3.0).abs() < 1e-6 && (p.z + 3.0).abs() < 1e-6);
        }
        assert_eq!(trails(&tracks, &route, 0.5, None).iter().map(|t| t.id).collect::<Vec<_>>(), vec![0, 2]);
        assert_eq!(trails(&tracks, &route, 0.49, None)[0].points[0].z, -4.0);
    }

    #[test]
    fn never_resumes_a_broken_id_after_missing_observations_class_changes_or_jumps() {
        let mut route: Vec<_> = [0.0, 0.1, 0.2, 0.3].map(|t| fix(t, 0.0, 0.0, 0.0, false)).to_vec();
        let mut packets: Vec<_> = route.iter().map(|p| (p.time, vec![track(1, 0.0, 0.0, 1)])).collect();
        for value in [vec![], vec![track(1, 100.0, 0.0, 1)], vec![track(1, 0.0, 0.0, 7)]] {
            packets[1].1 = value;
            assert_eq!(trails(&lists(&packets), &route, 0.3, None)[0].points.len(), 2);
        }
        packets[1].1 = vec![track(1, 0.0, 0.0, 1)];
        route[2].gap = true;
        let tracks = lists(&packets);
        assert_eq!(trails(&tracks, &route, 0.3, None)[0].points.len(), 2);
        assert!(trails(&tracks, &route, 1.0, None).is_empty());
        assert!(trails::<PoseSample>(&tracks, &[], 0.3, None).is_empty());
    }

    #[test]
    fn bounds_history_and_preserves_the_direction_of_a_moving_track() {
        let route: Vec<_> = (0..251).map(|i| fix(i as f64 / 50.0, 0.0, 0.0, 0.0, false)).collect();
        let packets: Vec<_> = route.iter().map(|p| (p.time, vec![track(3, (p.time * 4.0) as f32, 0.0, 1)])).collect();
        let path = &trails(&lists(&packets), &route, 5.0, None)[0];
        assert!(path.points.len() <= 38);
        assert_eq!(path.points[0].z, -20.0);
        let last = path.points.last().unwrap();
        assert!(last.age <= 3.0 && last.age > 2.8);
        assert!((last.z + 8.0).abs() < 0.5);
    }
}
