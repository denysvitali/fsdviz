//! Some toll approaches have rows of transverse bars across several
//! channels. Both the spacing within a group and its repetition across
//! the apron distinguish the paint from a queue of white vehicles.
use crate::{Canvas, Evidence, Ink, Marking, Material, Track};
use map_core::{Photo, Road};

#[derive(Clone, Copy, Debug)]
struct Group {
    lane: i32,
    distance: f64,
    spacing: f64,
    score: f64,
}

fn groups(profile: &[f32], lane: i32, near: f64) -> Vec<Group> {
    let mut found = vec![];
    let sample = |p: f64| {
        let i = p.floor() as usize;
        profile[i] + (profile[i + 1] - profile[i]) * (p - i as f64) as f32
    };
    let mean = |s: &[f32]| s.iter().sum::<f32>() / s.len() as f32;
    for i in 32..profile.len().saturating_sub(32) {
        if (i as f64) < 10. * near { continue; }
        let patch = mean(&profile[i-12..=i+12]);
        let before = mean(&profile[i-30..=i-21]);
        let after = mean(&profile[i+21..=i+30]);
        if !patch.is_finite() || !before.is_finite() || !after.is_finite()
            || patch < 148. || patch - before.max(after) < 12. { continue; }

        // Five ridges at 0.5 to 0.8 m spacing. Each ridge must rise
        // above the adjoining gaps. Don't reward a single sharp edge.
        for step in 10..=16 {
            let pitch = f64::from(step) * 0.5;
            let mut score = 0.;
            for bar in -2..=2 {
                let p = i as f64 + f64::from(bar) * pitch;
                let contrast = sample(p) - sample(p - pitch / 2.).max(sample(p + pitch / 2.));
                score += f64::from(contrast.clamp(-1., 3.));
            }
            if !score.is_finite() || score < 6.5 { continue; }
            found.push(Group { lane, distance: i as f64 / 10., spacing: pitch / 10., score });
        }
    }
    found.sort_by(|a, b| b.score.total_cmp(&a.score));
    let mut distinct: Vec<Group> = vec![];
    for g in found {
        if !distinct.iter().any(|p| (g.distance - p.distance).abs() < 4.) { distinct.push(g); }
    }
    distinct
}

pub(super) fn paint(photo: &Photo, canvas: &mut Canvas, track: &Track, road: &Road, gate: f64, [near, far]: [f64; 2]) {
    let pitch = road.width / f64::from(road.lanes);
    if !road.oneway || road.lanes < 4 || pitch < 4. || far < 38. { return; }
    // A group may straddle the first lane reduction. Probe past
    // the split as well and require the paint to fit on the asphalt.
    let far = (far + 8.).min(super::REACH);
    let centre = |i: i32| road.width / 2. - (f64::from(i) + 0.5) * pitch;
    let along = track.along(gate);
    let at = track.at(gate, 0.);
    let mut marks = vec![];
    for lane in 0..road.lanes as i32 {
        let mid = at + along.perp() * centre(lane);
        // Across the middle half of each lane, away from the dividers.
        let profile: Vec<_> = (0..=(far * 10.) as usize).map(|d| {
            let p = mid - along * (d as f64 / 10.);
            let mut sum = 0.;
            for k in -4..=4 {
                let q = p + along.perp() * (f64::from(k) * pitch * 0.06);
                let Some([r, g, b]) = photo.at(q) else { return f32::NAN };
                sum += r.min(g).min(b);
            }
            sum / 9.
        }).collect();
        marks.extend(groups(&profile, lane, near.max(22.)));
    }
    // At least three adjacent lanes with two separate groups. A single
    // row could be a crossing or a line of waiting vehicles.
    for a in &marks {
        let matched = |g: &Group, lane| marks.iter().any(|b| b.lane == lane
            && (b.spacing - g.spacing).abs() <= 0.11 && (b.distance - g.distance).abs() < 0.85);
        let repeat = marks.iter().any(|b| {
            if b.lane != a.lane || (b.spacing - a.spacing).abs() > 0.11
                || !(10. ..=32.).contains(&(b.distance - a.distance).abs()) { return false; }
            (a.lane - 2..=a.lane).any(|start| (start..start + 3).all(|i| matched(a, i) && matched(b, i)))
        });
        if !repeat { continue; }
        let ink = Ink { kind: Marking::Hatch, material: Material::PaintWhite, deck: None,
            evidence: Evidence::Detected, confidence: a.score / 15. };
        for k in -2..=2 {
            let p = at - along * (a.distance + f64::from(k) * a.spacing) + along.perp() * centre(a.lane);
            let side = along.perp() * (pitch * 0.35).min(1.8);
            let d = along * 0.16;
            let strip = map_core::Polygon::new(vec![vec![p - d - side, p + d - side, p + d + side, p - d + side]]);
            canvas.put(ink, strip, 0.95);
        }
    }
}
