//! Lane arrows immediately upstream of a measured stop line.
use super::{metres, Patch, STEP};

#[derive(Debug, Clone, Copy)]
pub struct Arrow {
    pub along: f64,
    pub left: f64,
    pub slope: f64,
    pub turns: &'static str,
    pub confidence: f64,
}

/// Rows run toward the signal. The bar limits the search laterally, even
/// where the lane count changes or the last few metres are a separate way.
pub fn find(patch: &Patch, width: f64, yellow: bool) -> Vec<Arrow> {
    let light = patch.map(|[r, g, b]| if yellow { (r.min(g) - b).max(0.) * 1.8 } else { r.min(g).min(b) });
    let base = light.smooth_across(19);
    let mut ink = light.clone();
    for ((v, &bg), rgb) in ink.v.iter_mut().zip(&base.v).zip(&patch.rgb) {
        *v = if rgb[0].min(rgb[1]) < 75. { 0. } else { ((*v - bg - 6.) / 28.).clamp(0., 1.) };
    }
    let mut hits = vec![];
    for c in 0..patch.cols {
        let left = metres(c, patch.cols);
        if left.abs() > width / 2. - 0.45 { continue; }
        for r in 10..patch.rows.saturating_sub(43) {
            if ink.at(r, c) < 0.55 { continue; }
            for slope in [-0.20, -0.16, -0.12, -0.08, -0.04, 0., 0.04, 0.08, 0.12, 0.16, 0.20] {
                let at = |x: f64, y: f64| ink.between(r as f64 + x, c as f64 + slope * x + y);
                // Real arrows sit alone on bare asphalt, never on a continuous line or kerb.
                let line_behind = (-2..=2).any(|dy| at(-5., f64::from(dy)) > 0.45)
                    && (-3..=3).any(|dy| at(-10., f64::from(dy)) > 0.45);
                if at(-4., 0.) > 0.35 || at(-8., 0.) > 0.35 || line_behind { continue; }
                // A thin stem with bare asphalt on either side. A dash
                // alone won't pass the separate arrowhead test below.
                let stem = |x| at(x, 0.) - at(x, -4.).max(at(x, 4.));
                if stem(6.) < 0.35 || stem(14.) < 0.35 { continue; }
                let shaft = (0..=8).map(|k| stem(f64::from(k * 2))).sum::<f32>() / 9.;
                if shaft < 0.64 { continue; }
                for length in [42., 48., 54., 60., 66.] {
                    if r + length as usize >= patch.rows { break; }
                    let sample = |x: f64, y| at(length * x, y);
                    let body = [0.38, 0.46, 0.54, 0.62].map(|x| sample(x, 0.)).into_iter().sum::<f32>() / 4.;
                    let wing = |side: f64| {
                        let mut sum = 0.;
                        for i in 0..4 {
                            let x = 0.68 + f64::from(i) * 0.07;
                            let y = side * (1. - x) * 12.;
                            sum += sample(x, y) - sample(x, y + side * 4.);
                        }
                        sum / 4.
                    };
                    let head = wing(-1.).min(wing(1.));
                    let clear_tip = r + length as usize + 5 >= patch.rows || at(length + 5., 0.) < 0.35;
                    let through = body > 0.62 && head > 0.46 && sample(0.92, 0.) > 0.35 && clear_tip;
                    // A branch leaves the stem, then flares at the tip.
                    let branch = |side: f64, start: f64| {
                        let mut best = 0f32;
                        // A slowly drifting dash can line up with a diagonal,
                        // but never widens across the head.
                        let broad = (0..=8).any(|i| {
                            let x = start + 0.08 + 0.025 * f64::from(i);
                            (0..=8).any(|k| {
                                let y = side * f64::from(k);
                                sample(x, y).min(sample(x, y + side * 4.)) > 0.5
                            })
                        });
                        if !broad { return 0.; }
                        for (reach, run) in [(5., 0.31), (8., 0.31), (11., 0.31), (13., 0.45)] {
                            let mut sum = 0.;
                            for k in 1..=5 {
                                let t = f64::from(k) / 5.;
                                let x = start + t * run;
                                let y = side * t * reach;
                                sum += sample(x, y) - sample(x, y + side * 5.);
                            }
                            let flare = sample(start + run * 0.34, side * reach * 0.87).max(sample(start + run * 0.84, side * reach * 0.4));
                            best = best.max(sum / 5. * flare);
                        }
                        best
                    };
                    let turn = |side| if through { [0.14, 0.20, 0.26, 0.32, 0.38].into_iter().map(|x| branch(side, x)).fold(0f32, f32::max) }
                        else if body > 0.54 && sample(0.92, 0.) < 0.35 { branch(side, 0.63).max(branch(side, 0.68)) } else { 0. };
                    let (l, right) = (turn(1.), turn(-1.));
                    let turns = match (through, l > 0.69, right > 0.69) {
                        (true, true, false) => "through;left",
                        (true, false, true) => "through;right",
                        (true, _, _) => "through",
                        (false, true, false) => "left",
                        (false, false, true) => "right",
                        _ => continue,
                    };
                    let score = shaft + body + if through { head + 0.4 + 0.35 * l.max(right) } else { l.max(right) };
                    hits.push(Arrow { along: metres(r, patch.rows) + length * STEP / 2., left: left + slope * length * STEP / 2.,
                        slope, turns, confidence: (f64::from(score) / 3.4).min(1.) });
                }
            }
        }
    }
    hits.sort_by(|a, b| b.confidence.total_cmp(&a.confidence));
    let mut out: Vec<Arrow> = vec![];
    for h in hits {
        if out.iter().all(|a| (a.left - h.left).abs() > 1.9) { out.push(h); }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn colour_direction_and_plain_dashes() {
        let patch = Patch::sample([7., 6.], |x, y| {
            let y = y - 0.04 * x;
            let shaft = |off: f64| (-3.0..1.).contains(&x) && off.abs() < 0.11;
            let tip = |off: f64| (1.0..3.).contains(&x) && (off.abs() - (3. - x) * 0.2).abs() < 0.12;
            Some(if shaft(y + 1.6) || tip(y + 1.6) { [225., 190., 80.] }
                else if shaft(y - 1.6) || tip(y - 1.6) { [220.; 3] } else { [130.; 3] })
        });
        for yellow in [false, true] {
            let arrows = find(&patch, 6., yellow);
            assert_eq!(arrows.len(), 1, "{arrows:?}");
            let a = arrows[0];
            assert_eq!(a.turns, "through");
            assert!((a.left - if yellow { -1.6 } else { 1.6 }).abs() < 0.2 && a.along.abs() < 0.65, "{a:?}");
        }
        let dash = Patch::sample([7., 4.], |x, y| Some([if x.abs() < 3. && y.abs() < 0.11 { 225. } else { 115. }; 3]));
        let hits = find(&dash, 3., false); assert!(hits.is_empty(), "{hits:?}");
    }

    #[test]
    fn continuous_lines_are_not_arrows_and_curved_approaches_are_found() {
        // A continuous solid lane divider meeting a branching white stop bar must not fire.
        let line = Patch::sample([8., 4.], |x, y| {
            let divider = y.abs() < 0.09;
            let bar = (x - 1.5).abs() < 0.35 && (0. ..1.5).contains(&y);
            Some([if divider || bar { 225. } else { 115. }; 3])
        });
        let hits = find(&line, 3.5, false);
        assert!(hits.is_empty(), "continuous line fired: {hits:?}");

        // A through arrow on a gently curving approach (~10 deg / slope 0.16) is detected.
        let curved = Patch::sample([8., 4.], |x, y| {
            let y = y - 0.16 * x;
            let shaft = (-2.6..0.8).contains(&x) && y.abs() < 0.11;
            let tip = (0.8..2.6).contains(&x) && (y.abs() - (2.6 - x) * 0.22).abs() < 0.12;
            Some([if shaft || tip { 225. } else { 115. }; 3])
        });
        let hits = find(&curved, 3.5, false);
        assert_eq!(hits.len(), 1, "{hits:?}");
        assert_eq!(hits[0].turns, "through");
    }
}
