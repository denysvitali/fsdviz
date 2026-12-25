//! Clusters of leaves for the crown cards, drawn once on the CPU: red is the
//! coverage and green the brightness of a round one for the car's own pane,
//! blue and alpha the same of a bundle of sprays, ragged at the edge.
//! Smaller levels keep the coverage at the 0.5 cut, so distant crowns don't
//! thin out.
use glam::Vec2;

pub const SIZE: usize = 128;
const LEAVES: u32 = 170;
const SPRAYS: u32 = 17;
const SPRAY_LEAVES: u32 = 1100;

/// Coverage and brightness.
type Texel = [f32; 2];

fn random(i: u32) -> f32 {
    let h = i.wrapping_mul(0x9e37_79b1);
    let h = (h ^ (h >> 15)).wrapping_mul(0x85eb_ca6b);
    ((h ^ (h >> 13)) & 0xffff) as f32 / 65535.
}

struct Leaf {
    centre: Vec2,
    along: Vec2,
    /// Half of each, as a share of half the card.
    length: f32,
    width: f32,
    shade: f32,
}

fn round() -> impl Iterator<Item = Leaf> {
    (0..LEAVES).map(|i| {
        let r = |k| random(i * 5 + k);
        let angle = r(0) * std::f32::consts::TAU;
        Leaf {
            centre: Vec2::from_angle(angle) * r(1).sqrt() * 0.8,
            along: Vec2::from_angle(angle + (r(2) - 0.5) * 2.4),
            length: 0.13 + 0.06 * r(3),
            width: 0.055 + 0.03 * r(4),
            shade: 0.35 + 0.65 * r(3) * (0.6 + 0.4 * r(2)),
        }
    })
}

/// Twigs that fan out to different lengths, with gaps between them. Later
/// leaves lie on top and catch more light.
fn sprays() -> impl Iterator<Item = Leaf> {
    (0..SPRAY_LEAVES).map(|i| {
        let r = |k| random(7919 + i * 5 + k);
        let twig = i % SPRAYS;
        let heading = twig as f32 * 2.4 + random(twig + 77);
        let reach = 0.60 + 0.30 * random(twig + 177);
        let out = r(0).sqrt();
        let side = if (i / SPRAYS).is_multiple_of(2) { 1. } else { -1. };
        let twist = Vec2::from_angle(heading + 0.5 * (out - 0.5) * (random(twig + 277) - 0.5));
        let top = i as f32 / SPRAY_LEAVES as f32;
        Leaf {
            centre: twist * reach * out + twist.perp() * (side * r(1) * 0.24 * (1.25 - out)),
            along: Vec2::from_angle(heading + side * (0.35 + 0.9 * r(2))),
            length: 0.048 + 0.026 * r(3),
            width: 0.022 + 0.014 * r(4),
            shade: (0.16 + 0.60 * top + 0.24 * out) * (0.72 + 0.28 * r(4)),
        }
    })
}

fn draw(leaves: impl Iterator<Item = Leaf>) -> Vec<Texel> {
    let mut texels = vec![[0.; 2]; SIZE * SIZE];
    let half = SIZE as f32 * 0.5;
    for Leaf { centre, along, length, width, shade } in leaves {
        let bound = |c: f32, d: f32| (((c + d * length) * half + half).max(0.) as usize).min(SIZE - 1);
        for y in bound(centre.y, -1.)..=bound(centre.y, 1.) {
            for x in bound(centre.x, -1.)..=bound(centre.x, 1.) {
                let p = (Vec2::new(x as f32, y as f32) + 0.5 - half) / half - centre;
                let (u, v) = (p.dot(along) / length, p.dot(along.perp()) / width);
                // Pointed at both ends, a lighter half on one side of the rib.
                let edge = (1. - u * u).max(0.) - v.abs();
                let cover = (edge * width * half + 0.5).clamp(0., 1.);
                let texel: &mut Texel = &mut texels[y * SIZE + x];
                let light = shade * if v > 0. { 1. } else { 0.82 };
                *texel = [texel[0].max(cover), texel[1] + (light - texel[1]) * cover];
            }
        }
    }
    texels
}

/// Every level from [`SIZE`] to 1, RGBA bytes.
pub fn levels() -> Vec<Vec<u8>> {
    let [round, sprays] = [shrink(draw(round())), shrink(draw(sprays()))];
    round.iter().zip(&sprays).map(|(a, b)| a.iter().zip(b).flat_map(|(a, b)| [a[0], a[1], b[0], b[1]]).collect()).collect()
}

/// A cluster at every size, in bytes.
fn shrink(mut level: Vec<Texel>) -> Vec<Vec<[u8; 2]>> {
    let covered = |level: &[Texel], gain: f32| level.iter().filter(|t| t[0] * gain > 0.5).count() as f32 / level.len() as f32;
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
        out.push(level.iter().map(|t| [t[0] * gain, t[1]].map(|v| (v.min(1.) * 255.).round() as u8)).collect());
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
    fn the_quad_in_the_shader_holds_every_opaque_texel() {
        let shader = include_str!("../../shaders/canopy.wgsl");
        let quad = shader.split("const SPRAY = array<vec2f, 4>(").nth(1).unwrap().split(");").next().unwrap();
        let numbers: Vec<f32> = quad.split(|c: char| !(c.is_ascii_digit() || c == '.' || c == '-')).filter_map(|n| n.parse().ok()).collect();
        // `vec2f` leaves a 2 before each pair.
        let corners: Vec<[f32; 2]> = numbers.chunks_exact(3).map(|n| [n[1], n[2]]).collect();
        assert_eq!(corners.len(), 4);
        // Down to 16 texels a side. Smaller cards are a few pixels.
        for level in super::levels().iter().take(4) {
            let side = (level.len() / 4).isqrt();
            let margin = if side == super::SIZE { 0.015 } else { -1.5 / side as f32 };
            for i in (0..side * side).filter(|i| level[4 * i + 2] > 127) {
                let [x, y] = [i % side, i / side].map(|v| (v as f32 + 0.5) * 2. / side as f32 - 1.);
                for k in 0..4 {
                    let ([ax, ay], [bx, by]) = (corners[k], corners[(k + 1) % 4]);
                    let inside = ((bx - ax) * (y - ay) - (by - ay) * (x - ax)) / (bx - ax).hypot(by - ay);
                    assert!(inside > margin, "{side}: {x} {y} is {inside} from edge {k}");
                }
            }
        }
    }

    #[test]
    fn smaller_levels_keep_their_coverage() {
        let levels = super::levels();
        assert_eq!(levels.len(), 8);
        for channel in [0, 2] {
            let share = |l: &Vec<u8>| l.chunks(4).filter(|t| t[channel] > 127).count() as f32 / (l.len() / 4) as f32;
            let full = share(&levels[0]);
            assert!((0.3..0.8).contains(&full), "{full}");
            assert!(levels[..5].iter().all(|l| (share(l) - full).abs() < 0.08));
        }
    }
}
