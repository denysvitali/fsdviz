//! Some payment islands end in a series of white Vs between converging
//! stripes. Distinguish them from a solid triangle or transverse bars.
use super::{Canvas, Evidence, Ink, Marking, Material, Nose, Photo, Polygon, Road, Track};

#[derive(Clone, Copy)]
struct Peak {
    d: f64,
    shift: f64,
    contrast: f32,
}

/// Sample both arms, their open centre and the dark gap on either
/// side. The point of the V faces upstream on both sides of the roof.
fn response(light: impl Fn(f64, f64) -> Option<f32>) -> Option<f32> {
    let apex = light(0., 0.)?;
    if apex < 180. { return None; }
    let contrast = apex - light(-1.1, 0.)?.max(light(1.1, 0.)?);
    if contrast < 35. { return None; }
    let opening = light(0.5, 0.)?;
    let mut sum = contrast;
    for y in [-0.625, 0.625] {
        let arm = light(0.5, y)?;
        if arm < 170. || arm - opening < 10. { return None; }
        let c = arm - light(-0.6, y)?.max(light(1.55, y)?);
        if c < 22. { return None; }
        sum += c;
    }
    Some(sum)
}

fn sequence(mut peaks: Vec<Peak>) -> Vec<Peak> {
    peaks.sort_by(|a, b| b.contrast.total_cmp(&a.contrast));
    let mut spaced: Vec<Peak> = vec![];
    for p in peaks {
        if spaced.iter().all(|q| (p.d - q.d).abs() > 1.5) { spaced.push(p); }
    }
    spaced.sort_by(|a, b| a.d.total_cmp(&b.d));
    spaced.chunk_by(|a, b| (1.8..=3.3).contains(&(b.d - a.d)) && (b.shift - a.shift).abs() < 0.55)
        .filter(|s| s.len() >= 3).max_by_key(|s| s.len()).unwrap_or_default().to_vec()
}

pub(super) fn paint(photo: &Photo, canvas: &mut Canvas, track: &Track, road: &Road, [gate, sign]: [f64; 2], [start, end]: [f64; 2]) -> Vec<Option<Nose>> {
    let mut out = vec![None; road.lanes as usize - 1];
    let pitch = road.width / f64::from(road.lanes);
    if pitch < 4.8 { return out; }
    let centre = |k: usize| road.width / 2. - (k + 1) as f64 * pitch;
    let point = |d, y| track.at(gate + sign * d, y);
    let rows: Vec<_> = (0..out.len()).map(|k| {
        let mut peaks = vec![];
        for i in (start * 5.).ceil() as i32..((end - 1.6) * 5.) as i32 {
            let d = f64::from(i) / 5.;
            let peak = (-10..=10).filter_map(|j| {
                let shift = f64::from(j) * 0.125;
                let contrast = response(|x, y| {
                    let [r, g, b] = photo.at(point(d + sign * x, centre(k) + shift + y))?;
                    Some(r.min(g).min(b))
                })?;
                Some(Peak { d, shift, contrast })
            }).max_by(|a, b| a.contrast.total_cmp(&b.contrast));
            peaks.extend(peak);
        }
        sequence(peaks)
    }).collect();
    for (k, row) in rows.iter().enumerate() {
        let (Some(first), Some(last)) = (row.first(), row.last()) else { continue };
        let same = |p: &&Peak| (p.d - first.d).abs() < 3. && (p.shift - first.shift).abs() < 1.;
        if rows[k.saturating_sub(4)..(k + 5).min(rows.len())].iter().filter_map(|r| r.first()).filter(same).count() < 3 { continue; }
        let left = centre(k);
        let half = ((pitch - 3.) * 0.5).min(1.28);
        let base = first.d - 2.;
        let narrow = |d: f64| (half - (d - base) * 0.028).max(0.69);
        let ink = Ink { material: Material::PaintWhite, kind: Marking::Hatch, evidence: Evidence::Detected, deck: None, confidence: 0.85 };
        let markings = row.iter().map(|p| {
            // Preserve the gate centre even if the image has a small
            // offset. Keep the paint out of a three-metre passage.
            let width = narrow(p.d) - 0.08;
            let at = |x, y| point(p.d + sign * x, left + y);
            let rise = width * 0.8;
            Polygon::new(vec![vec![
                at(-0.31, 0.), at(rise - 0.31, width), at(rise + 0.31, width),
                at(0.31, 0.), at(rise + 0.31, -width), at(rise - 0.31, -width),
            ]])
        }).collect();
        if !canvas.legend(ink, map_core::Shape(markings)) { continue; }
        let tip = (last.d + 1.5).min(end);
        for side in [-1., 1.] {
            let (a, b) = (gate + sign * base, gate + sign * tip);
            let edge = track.ribbon(a.min(b), a.max(b), 0.18, &|s| left + side * (narrow((s - gate).abs()) - 0.09));
            canvas.put(Ink { kind: Marking::Lane, evidence: Evidence::Inferred, confidence: 0., ..ink }, edge, 0.);
        }
        out[k] = Some(Nose { start: base, end: tip, half, shift: first.shift, support: ink.confidence });
    }
    out
}
