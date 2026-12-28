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
    // Compare against the brighter of the left and right flanks (0.5–0.9 m out)
    // so step edges beside dark cars, shadows, barriers or white bus roofs drop to 0.
    let flank = light.smooth_across(5);
    let mut ink = light.clone();
    for r in 0..patch.rows {
        for c in 0..patch.cols {
            let i = r * patch.cols + c;
            let rgb = patch.rgb[i];
            let bg = flank.at(r, c.saturating_sub(7)).max(flank.at(r, (c + 7).min(patch.cols - 1)));
            ink.v[i] = if rgb[0].min(rgb[1]) < 75. { 0. } else { ((light.v[i] - bg - 6.) / 28.).clamp(0., 1.) };
        }
    }
    let mut hits = vec![];
    for c in 0..patch.cols {
        let left = metres(c, patch.cols);
        if left.abs() > width / 2. - 0.45 { continue; }
        for r in 10..patch.rows.saturating_sub(43) {
            if ink.at(r, c) < 0.55 { continue; }
            for slope in [-0.20, -0.16, -0.12, -0.08, -0.04, 0., 0.04, 0.08, 0.12, 0.16, 0.20] {
                let at = |x: f64, y: f64| ink.between(r as f64 + x, c as f64 + slope * x + y);
                // Reject a thin continuous line (lane divider or kerb) behind the tail,
                // while still allowing a wide car bumper parked behind a real arrow.
                let thin_at_y = |x: f64, y0: f64, span: i32| (-span..=span).any(|dy| {
                    let y = y0 + f64::from(dy);
                    at(x, y) - at(x, y - 4.).max(at(x, y + 4.)) > 0.35
                });
                let thin_at = |x: f64, span: i32| thin_at_y(x, 0., span);
                if thin_at(-5., 2) { continue; }
                // A real painted arrow sits on asphalt, not on a kerb or barrier flanked by pitch-black shadow.
                let on_shadow = [0., 8., 16.].into_iter().any(|x| {
                    let rr = (r as f64 + x).round() as usize;
                    let cc = (c as f64 + slope * x).round().clamp(0., (patch.cols - 1) as f64) as usize;
                    flank.at(rr, cc.saturating_sub(5)).min(flank.at(rr, (cc + 5).min(patch.cols - 1))) < 55.
                });
                if !yellow && on_shadow { continue; }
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
                    // Arrowheads have a fixed physical size (~1.8 m), even when a car or
                    // tent clips the back of the shaft.
                    let head_len = (length * 0.34).clamp(17., 21.);
                    let wing = |side: f64| {
                        let mut sum = 0.;
                        for i in 0..4 {
                            let back = head_len * (1. - f64::from(i) * 0.22);
                            let y = side * (back / head_len) * 3.0;
                            sum += at(length - back, y) - at(length - back, y + side * 4.);
                        }
                        sum / 4.
                    };
                    let base_wing = |side: f64| {
                        (at(length - head_len * 0.88, side * 2.6) - at(length - head_len * 0.88, side * 6.5))
                            .max(at(length - head_len * 0.72, side * 2.2) - at(length - head_len * 0.72, side * 6.0))
                    };
                    let head = wing(-1.).min(wing(1.));
                    // A continuous barrier, railing or gore line keeps going past the head.
                    if r + length as usize + 5 < patch.rows && thin_at(length + 5., 2) { continue; }
                    let through = body > 0.62 && head > 0.46 && base_wing(-1.) > 0.3 && base_wing(1.) > 0.3
                        && at(length - 2.5, 0.) > 0.35;
                    // A branch leaves the stem, then flares at the tip.
                    let branch = |side: f64, start: f64, combined: bool| {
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
                        let shapes: &[(f64, f64)] = if combined {
                            &[(8., 0.31), (11., 0.31), (13., 0.45)]
                        } else {
                            &[(5., 0.31), (8., 0.31), (11., 0.31), (13., 0.45)]
                        };
                        for &(reach, run) in shapes {
                            // A parallel lane line running continuously beside the arrow is no branch.
                            let tip_x = (start + run) * length;
                            if combined && thin_at_y(tip_x - 18., side * reach, 2) && thin_at_y(tip_x + 10., side * reach, 2) {
                                continue;
                            }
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
                    let turn = |side| if through { [0.14, 0.20, 0.26, 0.32, 0.38].into_iter().map(|x| branch(side, x, true)).fold(0f32, f32::max) }
                        else if body > 0.54 && stem(length * 0.42) > 0.35 && sample(0.96, 0.) < 0.35 {
                            [0.58, 0.63, 0.68].into_iter().map(|x| branch(side, x, false)).fold(0f32, f32::max)
                        } else { 0. };
                    let (mut l, mut right) = (turn(1.), turn(-1.));
                    // A shadow across a bus arrow can cut the branch off
                    // the visible shaft. Look back only if the stem resumes
                    // and a second, flared head joins it across the gap.
                    let mut tail = 0.;
                    if yellow && through && length < 50. && r >= 24 && l.max(right) <= 0.69
                        && stem(-21.) > 0.35 && stem(-23.) > 0.35 {
                        let behind = |side| [15., 17., 19.].into_iter()
                            .map(|back| branch(side, -back / length, true)).fold(0f32, f32::max);
                        (l, right) = (behind(1.), behind(-1.));
                        if (l > 0.69) != (right > 0.69) { tail = 60. - length; }
                    }
                    let turns = match (through, l > 0.69, right > 0.69) {
                        (true, true, false) => "through;left",
                        (true, false, true) => "through;right",
                        (true, _, _) => "through",
                        (false, true, false) => "left",
                        (false, false, true) => "right",
                        _ => continue,
                    };
                    let score = shaft + body + if through { head + 0.4 + 0.35 * l.max(right) } else { l.max(right) };
                    let centre = (length - tail) * STEP / 2.;
                    hits.push(Arrow { along: metres(r, patch.rows) + centre, left: left + slope * centre,
                        slope, turns, confidence: (f64::from(score) / 3.4).min(1.) });
                }
            }
        }
    }
    hits.sort_by(|a, b| b.confidence.total_cmp(&a.confidence));
    let mut out: Vec<Arrow> = vec![];
    for h in hits {
        if out.iter().all(|a| (a.left - h.left).abs() > 1.9 || (a.along - h.along).abs() > 6.5) { out.push(h); }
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

        // Plain grey asphalt beside a dark car/shadow must never trigger as an arrow.
        let car_edge = Patch::sample([8., 4.], |x, y| {
            let dark = x.abs() < 2.5 && (-1.8..0.).contains(&y);
            Some([if dark { 40. } else { 135. }; 3])
        });
        assert!(find(&car_edge, 3.5, false).is_empty());

        // Two rows of through arrows in the same lane (and a wide car bumper behind one) are both found.
        let two_rows = Patch::sample([10., 4.], |x, y| {
            let arrow = |cx: f64| {
                let lx = x - cx;
                let shaft = (-2.6..0.8).contains(&lx) && y.abs() < 0.11;
                let tip = (0.8..2.6).contains(&lx) && (y.abs() - (2.6 - lx) * 0.22).abs() < 0.12;
                shaft || tip
            };
            let bumper = (-7.6..-7.1).contains(&x) && y.abs() < 0.8;
            Some([if arrow(-4.5) || arrow(4.5) || bumper { 225. } else { 115. }; 3])
        });
        let hits = find(&two_rows, 3.5, false);
        assert_eq!(hits.len(), 2, "{hits:?}");
        assert!(hits.iter().all(|a| a.turns == "through"), "{hits:?}");

        // A Swiss left-turn arrow with its bent head and inner barb classifies as "left", not "through".
        let left_turn = Patch::sample([8., 4.], |x, y| {
            let stem = (-2.8..0.4).contains(&x) && y.abs() < 0.11;
            let bend = (0.4..2.4).contains(&x) && (y - (x - 0.4) * 0.45).abs() < 0.14;
            let outer_barb = (0.4..1.4).contains(&x) && (y - 0.55).abs() < 0.15;
            let inner_barb = (1.6..2.0).contains(&x) && (-0.25..0.8).contains(&y);
            Some([if stem || bend || outer_barb || inner_barb { 225. } else { 115. }; 3])
        });
        let hits = find(&left_turn, 3.5, false);
        assert_eq!(hits.len(), 1, "{hits:?}");
        assert_eq!(hits[0].turns, "left", "{hits:?}");

        // A parallel lane line beside a straight arrow must not hallucinate a turn branch,
        // and a tail-clipped straight arrow (4.2 m visible) still classifies as "through".
        let beside_line = Patch::sample([8., 5.], |x, y| {
            let line = (y - 1.3).abs() < 0.09;
            let shaft = (-2.0..0.4).contains(&x) && y.abs() < 0.11;
            let tip = (0.4..2.2).contains(&x) && (y.abs() - (2.2 - x) * 0.22).abs() < 0.12;
            Some([if line || shaft || tip { 225. } else { 115. }; 3])
        });
        let hits = find(&beside_line, 4.5, false);
        assert_eq!(hits.len(), 1, "{hits:?}");
        assert_eq!(hits[0].turns, "through", "{hits:?}");

        // A narrow (~0.6 m head) straight yellow bus arrow on a gentle curve still classifies as "through".
        let narrow_bus = Patch::sample([8., 5.], |x, y| {
            let line = (y - 1.5).abs() < 0.12;
            let yy = y - 0.04 * x;
            let shaft = (-2.8..1.0).contains(&x) && yy.abs() < 0.14;
            let tip = (1.0..2.9).contains(&x) && yy.abs() < (2.9 - x) * 0.18;
            Some(if line || shaft || tip { [225., 190., 70.] } else { [120.; 3] })
        });
        let hits = find(&narrow_bus, 4.5, true);
        assert_eq!(hits.len(), 1, "{hits:?}");
        assert_eq!(hits[0].turns, "through", "{hits:?}");
    }

    #[test]
    fn interrupted_bus_arrow_keeps_its_turn() {
        for side in [-1., 0., 1.] {
            let patch = Patch::sample([7., 4.], |x, y| {
                let shaft = ((-3.6..-2.7).contains(&x) || (-1.25..1.2).contains(&x)) && y.abs() < 0.11;
                let tip = (1.2..3.).contains(&x) && (y.abs() - (3. - x) * 0.22).abs() < 0.12;
                let u = (x + 2.9) / 1.3;
                let branch = side != 0. && (0. ..1.05).contains(&u)
                    && ((y * side - 1.1 * u).abs() < 0.15 || u > 0.25 && (y * side - 1.).abs() < 0.13);
                Some(if shaft || tip || branch { [230., 195., 70.] } else { [115.; 3] })
            });
            let hits = find(&patch, 3.5, true);
            let expected = if side < 0. { "through;right" } else if side > 0. { "through;left" } else { "through" };
            assert_eq!(hits.len(), 1, "{hits:?}");
            assert_eq!(hits[0].turns, expected);
        }
    }
}
