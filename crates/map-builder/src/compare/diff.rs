//! Independent of the compiler's paint detector. Work at 10 cm per pixel.
use super::raster::{ASPHALT, OTHER, WHITE, YELLOW};

#[derive(Debug)]
pub(super) struct Finding {
    pub kind: &'static str,
    pub paint: u8,
    pub bounds: [usize; 4],
    pub pixels: usize,
}

// A ridge has darker pavement on both sides. Look across several widths
// and angles so the same test covers dividers, arrows and crossing bars.
// Strong evidence is needed to request new paint. Faded paint can still
// support a stripe already in the render.
fn evidence(photo: &[[u8; 3]], i: usize, n: usize) -> (u8, bool) {
    let [r, g, b] = photo[i].map(i16::from);
    let light = (r + g) / 2;
    if light < 95 || (r - g).abs() > 48 || b > light + 35 {
        return (0, false);
    }
    let paint = if light - b > 16 && g - b > 10 { YELLOW } else { WHITE };
    let mut contrast = 0;
    for (x, y) in [(3, 0), (2, 2), (5, 0), (4, 2), (4, 4), (2, 4), (8, 0), (7, 3), (6, 6), (3, 7)] {
        for offset in [y * n + x, x * n - y] {
            let flank = |j: usize| {
                let [a, b, c] = photo[j].map(i16::from);
                if [a, b, c] == [0; 3] {
                    return 255;
                }
                (a + b) / 2
            };
            contrast = contrast.max(light - flank(i - offset).max(flank(i + offset)));
        }
    }
    let strong = light >= 164 && contrast >= 37 && (paint != YELLOW || light - b > 22);
    if strong || contrast >= 14 || light > 185 {
        (paint, strong)
    } else {
        (0, false)
    }
}

fn nearby(i: usize, n: usize, mut test: impl FnMut(usize) -> bool) -> bool {
    // Allow 30 cm of georegistration and sampling error.
    (0usize..=6).any(|y| (0usize..=6).any(|x| x.abs_diff(3).pow(2) + y.abs_diff(3).pow(2) <= 9 && test(i + y * n + x - 3 * n - 3)))
}

// A broad, bright vehicle roof can have the same colour as an arrow.
// Ignore its edges too. A half-metre zebra bar cannot fill this square.
fn occluded(photo: &[[u8; 3]], n: usize) -> Vec<bool> {
    let mut ignored = vec![false; n * n];
    for y in 9..n - 9 {
        for x in 9..n - 9 {
            let bright = |i: usize| photo[i].iter().all(|&c| c > 184);
            if !bright(y * n + x) {
                continue;
            }
            let count = (y - 5..=y + 5).flat_map(|v| v * n + x - 5..=v * n + x + 5).filter(|&i| bright(i)).count();
            if count < 105 {
                continue;
            }
            for v in y - 9..=y + 9 {
                ignored[v * n + x - 9..=v * n + x + 9].fill(true);
            }
        }
    }
    ignored
}

pub(super) fn compare(photo: &[[u8; 3]], render: &[u8], n: usize) -> (Vec<Finding>, Vec<[u8; 3]>) {
    let ignored = occluded(photo, n);
    let mut support = vec![(0, false); n * n];
    let mut overlay = photo.to_vec();
    let mut missing = vec![0; n * n];
    let mut extra = vec![0; n * n];
    for y in 8..n - 8 {
        let start = y * n + 8;
        for (x, slot) in support[start..(y + 1) * n - 8].iter_mut().enumerate() {
            *slot = evidence(photo, start + x, n);
        }
    }
    for y in 11..n - 11 {
        for i in y * n + 11..(y + 1) * n - 11 {
            let mark = render[i];
            if !matches!(mark, ASPHALT | WHITE | YELLOW) || ignored[i] || photo[i].iter().all(|&c| c < 70) {
                continue;
            }
            let (paint, strong) = support[i];
            if strong
                && !nearby(i, n, |j| render[j] == paint || render[j] == OTHER)
                && !nearby(i, n, |j| !matches!(render[j], ASPHALT | WHITE | YELLOW | OTHER))
            {
                missing[i] = paint;
            }
            if mark != ASPHALT {
                overlay[i] = [0, 215, 201];
                if !nearby(i, n, |j| support[j].0 == mark || photo[j] == [0; 3]) {
                    extra[i] = mark;
                }
            }
        }
    }
    let mut findings = vec![];
    for (kind, mut mask, colour) in [("missing", missing, [255, 0, 145]), ("unsupported", extra, [255, 105, 0])] {
        // Join fragments up to 40 cm apart. A single glint or speck of
        // worn paint should not fail an otherwise good intersection.
        for i in 0..mask.len() {
            let paint = mask[i];
            if paint == 0 {
                continue;
            }
            let mut group = vec![i];
            mask[i] = 0;
            let (mut left, mut top, mut right, mut bottom) = (n, n, 0, 0);
            let mut k = 0;
            while k < group.len() {
                let j = group[k];
                k += 1;
                let (x, y) = (j % n, j / n);
                left = left.min(x);
                right = right.max(x);
                top = top.min(y);
                bottom = bottom.max(y);
                for row in y - 4..=y + 4 {
                    let start = row * n + x - 4;
                    for (dx, p) in mask[start..start + 9].iter_mut().enumerate() {
                        if *p == paint {
                            group.push(start + dx);
                            *p = 0;
                        }
                    }
                }
            }
            // Bicycle stencils fit inside a metre. Require extent on both
            // axes so short, thin fragments of a stripe still pass.
            let (w, h) = (right - left, bottom - top);
            let symbol = paint == YELLOW && group.len() >= 16 && w.min(h) >= 6 && w.max(h) < 12;
            if !symbol && (group.len() < 30 || w.max(h) < 12) {
                continue;
            }
            findings.push(Finding { kind, paint, bounds: [left, top, right, bottom], pixels: group.len() });
            for j in group {
                overlay[j] = colour;
            }
        }
    }
    findings.sort_by_key(|f| std::cmp::Reverse(f.pixels));
    (findings, overlay)
}

#[cfg(test)]
mod tests {
    use super::*;

    const N: usize = 100;
    const ROAD: [u8; 3] = [83, 88, 91];

    fn stripe(image: &mut [[u8; 3]], road: &mut [u8], shift: usize, colour: u8) {
        for y in 20..80 {
            for x in 46..49 {
                image[y * N + x] = [211; 3];
                road[y * N + x + shift] = colour;
            }
        }
    }

    #[test]
    fn small_registration_error_is_ok_but_a_shifted_or_wrong_colour_line_fails() {
        for (shift, colour, ok) in [(0, WHITE, true), (2, WHITE, true), (9, WHITE, false), (0, YELLOW, false)] {
            let mut photo = vec![ROAD; N * N];
            let mut render = vec![ASPHALT; N * N];
            stripe(&mut photo, &mut render, shift, colour);
            let (findings, _) = compare(&photo, &render, N);
            assert_eq!(findings.is_empty(), ok, "{shift} {colour} {findings:?}");
            if !ok {
                assert!(findings.iter().any(|f| f.kind == "missing"));
                assert!(findings.iter().any(|f| f.kind == "unsupported"));
            }
        }
    }

    #[test]
    fn loss_of_a_branch_or_segment_triggers_even_when_the_rest_matches() {
        let mut photo = vec![ROAD; N * N];
        let mut render = vec![ASPHALT; N * N];
        stripe(&mut photo, &mut render, 0, WHITE);
        for y in 35..65 {
            render[y * N + 46..y * N + 49].fill(ASPHALT);
        }
        let (findings, _) = compare(&photo, &render, N);
        assert_eq!(findings.len(), 1);
        assert_eq!(findings[0].kind, "missing");
        assert_eq!(findings[0].paint, WHITE);
    }

    #[test]
    fn detects_a_missing_yellow_arrow_next_to_a_white_one() {
        let mut photo = vec![ROAD; N * N];
        let mut render = vec![ASPHALT; N * N];
        stripe(&mut photo, &mut render, 0, WHITE);
        for y in 25..75 {
            photo[y * N + 65..y * N + 68].fill([216, 202, 119]);
        }
        for y in 0..12 {
            let half = y / 2;
            let mid = (25 + y) * N + 66;
            photo[mid - half..=mid + half].fill([216, 202, 119]);
        }
        let (findings, _) = compare(&photo, &render, N);
        assert_eq!(findings.len(), 1);
        assert_eq!(findings[0].kind, "missing");
        assert_eq!(findings[0].paint, YELLOW);
    }

    #[test]
    fn compact_yellow_symbols_trigger_but_short_stripe_fragments_do_not() {
        for (width, height, expected) in [(9, 7, 1), (9, 2, 0)] {
            let mut photo = vec![ROAD; N * N];
            let mut render = vec![ASPHALT; N * N];
            for y in 40..40 + height {
                for x in 40..40 + width {
                    if y == 40 || y == 39 + height || x == 40 || x == 39 + width {
                        photo[y * N + x] = [216, 202, 119];
                        render[y * N + x] = YELLOW;
                    }
                }
            }
            assert_eq!(compare(&photo, &vec![ASPHALT; N * N], N).0.len(), expected);
            assert_eq!(compare(&vec![ROAD; N * N], &render, N).0.len(), expected);
            assert!(compare(&photo, &render, N).0.is_empty());
        }
    }

    #[test]
    fn extra_paint_on_bare_pavement_is_reported() {
        let mut render = vec![ASPHALT; N * N];
        for y in 20..80 {
            render[y * N + 45..y * N + 48].fill(WHITE);
        }
        let (findings, _) = compare(&vec![ROAD; N * N], &render, N);
        assert_eq!(findings.len(), 1);
        assert_eq!(findings[0].kind, "unsupported");
    }

    #[test]
    fn a_white_vehicle_does_not_stand_in_for_a_crossing() {
        let mut photo = vec![ROAD; N * N];
        for y in 30..70 {
            photo[y * N + 41..y * N + 59].fill([215; 3]);
        }
        assert!(compare(&photo, &vec![ASPHALT; N * N], N).0.is_empty());
    }

    #[test]
    fn ignores_glints_and_paint_outside_the_road() {
        let mut photo = vec![ROAD; N * N];
        let mut render = vec![ASPHALT; N * N];
        stripe(&mut photo, &mut render, 0, WHITE);
        render.fill(0);
        for y in 12..88 {
            render[y * N + 60..y * N + 84].fill(ASPHALT);
        }
        photo[50 * N + 70] = [255; 3];
        assert!(compare(&photo, &render, N).0.is_empty());
    }
}
