//! Estimate spacing when a known row of gates is offset from its road,
//! or a bright concrete apron hides the thin guides. Lane counts stay
//! fixed. Look for repeated tips and a band of equipment behind each tip.
use map_core::{toll_photo::Channels, Photo, P};

/// Average contrast across each 1.4 m island, measured independently
/// on either side of the roof. A painted line on smooth asphalt has
/// much less internal contrast than the row of cabinets and kerbs.
fn contrast(photo: &Photo, centre: P, along: P, reach: [f64; 2]) -> Vec<[f64; 2]> {
    let lo = -(reach[1] * 5.).ceil() as i32;
    let hi = (reach[0] * 5.).ceil() as i32;
    let mut energy = vec![[0.; 2]; (hi - lo + 9) as usize];
    let rows = 48;
    for (side, sign) in [-1., 1.].into_iter().enumerate() {
        for i in 0..rows {
            let row = centre + along * (sign * (8. + 0.5 * f64::from(i)));
            let mut last = [None::<f64>; 2];
            for (j, e) in energy.iter_mut().enumerate() {
                let p = row + along.perp() * (0.2 * f64::from(j as i32 + lo - 4));
                let value = photo.at(p).map(|[r, g, b]| f64::from(r + g + b) / 3.);
                if let (Some(a), Some(b)) = (last[j % 2], value) {
                    e[side] += (b - a).abs().min(80.);
                }
                last[j % 2] = value;
            }
        }
    }
    energy[1..].windows(7).map(|w| [0, 1].map(|j| w.iter().map(|v| v[j]).sum::<f64>() / (7. * f64::from(rows)))).collect()
}

pub(super) fn measure(photo: &Photo, centre: P, along: P, reach: [f64; 2], peaks: &[f64], count: u32) -> Option<Channels> {
    if !(5..=24).contains(&count) || peaks.len() * 3 < 2 * (count as usize - 1) { return None; }
    let values = contrast(photo, centre, along, reach);
    let at = |x: f64| {
        let s = (x * 5. + (reach[1] * 5.).ceil()).clamp(0., (values.len() - 1) as f64);
        let a = values[s.floor() as usize];
        let b = values[s.ceil() as usize];
        [0, 1].map(|j| a[j] + (b[j] - a[j]) * s.fract())
    };
    let mut best = None;
    let mut score = 0.;
    let half = 0.5 * f64::from(count);
    for k in 85..=120 {
        let pitch = f64::from(k) * 0.05;
        let radius = half * pitch;
        for j in -48..=48 {
            let shift = f64::from(j) * 0.2;
            if shift.abs() > pitch * 1.6 || radius + shift > reach[0] || radius - shift > reach[1] { continue; }
            let mut response = [0.; 2];
            let mut tips = 0.;
            let mut supported = 0;
            let mut consistent = 0;
            for i in 0..=count {
                let y = shift + (f64::from(i) - half) * pitch;
                let error = peaks.iter().map(|p| (p - y).abs()).fold(1.2, f64::min);
                tips += 1. - (error / 1.2).powi(2);
                if i == 0 || i == count { continue; }
                if error < 1. { supported += 1; }
                let [a, b, c] = [-0.5, 0., 0.5].map(|d| at(y + d * pitch));
                let gain = [0, 1].map(|side| b[side] - (a[side] + c[side]) * 0.5);
                for side in [0, 1] { response[side] += gain[side].clamp(-24., 24.); }
                if gain[0] + gain[1] >= 10. { consistent += 1; }
            }
            let boundaries = count - 1;
            let [front, back] = response.map(|v| v / f64::from(boundaries));
            // Short islands can end before the usual paint search
            // window. Then require every boundary, strong contrast on
            // both sides of the roof, and at least two visible tips.
            let full = count >= 6 && consistent == boundaries && front.min(back) >= 10. && supported >= 2;
            let tips_and_kerbs = supported * 3 >= 2 * boundaries && consistent * 4 >= 3 * boundaries
                && front.min(back) >= 3. && front + back >= 16.;
            if !full && !tips_and_kerbs { continue; }
            let quality = tips / f64::from(count + 1) + (front + back) / 120. - shift.abs() * 0.004;
            if quality > score {
                score = quality;
                best = Some(Channels { centre: centre + along.perp() * shift, along, count, pitch });
            }
        }
    }
    best
}
