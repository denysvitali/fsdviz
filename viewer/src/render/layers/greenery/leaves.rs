//! A cluster of leaves for the crown cards, drawn once on the CPU.
//! Red is coverage, green the brightness of each leaf. Smaller levels
//! keep the coverage at the 0.5 cut, so distant crowns don't thin out.
use glam::Vec2;

pub const SIZE: usize = 128;
const LEAVES: u32 = 170;

fn random(i: u32) -> f32 {
    let h = i.wrapping_mul(0x9e37_79b1);
    let h = (h ^ (h >> 15)).wrapping_mul(0x85eb_ca6b);
    ((h ^ (h >> 13)) & 0xffff) as f32 / 65535.
}

/// Every level from [`SIZE`] to 1, RGBA bytes.
pub fn levels() -> Vec<Vec<u8>> {
    let mut level = vec![[0_f32; 2]; SIZE * SIZE];
    let half = SIZE as f32 * 0.5;
    for i in 0..LEAVES {
        let r = |k| random(i * 5 + k);
        let angle = r(0) * std::f32::consts::TAU;
        let centre = Vec2::from_angle(angle) * r(1).sqrt() * 0.8;
        let along = Vec2::from_angle(angle + (r(2) - 0.5) * 2.4);
        let (length, width) = (0.13 + 0.06 * r(3), 0.055 + 0.03 * r(4));
        let shade = 0.35 + 0.65 * r(3) * (0.6 + 0.4 * r(2));
        let bound = |c: f32, d: f32| (((c + d * length) * half + half).max(0.) as usize).min(SIZE - 1);
        for y in bound(centre.y, -1.)..=bound(centre.y, 1.) {
            for x in bound(centre.x, -1.)..=bound(centre.x, 1.) {
                let p = (Vec2::new(x as f32, y as f32) + 0.5 - half) / half - centre;
                let (u, v) = (p.dot(along) / length, p.dot(along.perp()) / width);
                // Pointed at both ends, a lighter half on one side of the rib.
                let edge = (1. - u * u).max(0.) - v.abs();
                let cover = (edge * width * half + 0.5).clamp(0., 1.);
                let texel = &mut level[y * SIZE + x];
                let light = shade * if v > 0. { 1. } else { 0.82 };
                *texel = [texel[0].max(cover), texel[1] + (light - texel[1]) * cover];
            }
        }
    }
    let covered = |level: &[[f32; 2]], gain: f32| level.iter().filter(|t| t[0] * gain > 0.5).count() as f32 / level.len() as f32;
    let target = covered(&level, 1.);
    let mut out = vec![];
    let mut size = SIZE;
    loop {
        let (mut low, mut high) = (0.25, 4.);
        for _ in 0..10 {
            let gain = (low + high) * 0.5;
            if covered(&level, gain) < target { low = gain } else { high = gain }
        }
        let gain = if size == SIZE { 1. } else { high };
        out.push(level.iter().flat_map(|t| [t[0] * gain, t[1], 0., 1.].map(|v| (v.min(1.) * 255.).round() as u8)).collect());
        if size == 1 { return out; }
        size /= 2;
        level = (0..size * size).map(|i| {
            let k = (i / size * size * 2 + i % size) * 2;
            let four = [k, k + 1, k + size * 2, k + size * 2 + 1].map(|k| level[k]);
            let alpha: f32 = four.iter().map(|t| t[0]).sum();
            let shade = if alpha > 0. { four.iter().map(|t| t[0] * t[1]).sum::<f32>() / alpha } else { 0.6 };
            [alpha * 0.25, shade]
        }).collect();
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn smaller_levels_keep_their_coverage() {
        let levels = super::levels();
        assert_eq!(levels.len(), 8);
        let share = |l: &Vec<u8>| l.chunks(4).filter(|t| t[0] > 127).count() as f32 / (l.len() / 4) as f32;
        let full = share(&levels[0]);
        assert!((0.4..0.8).contains(&full), "{full}");
        assert!(levels[..5].iter().all(|l| (share(l) - full).abs() < 0.08));
    }
}
