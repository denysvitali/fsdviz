//! Signal head layout: which lens
//! is lit, directional arrows from Objects and Furniture, and the illustrative supports
//! (posts for low heads, arms and hangers for overhead ones). Only the head
//! positions and states come from UISV. Coordinates are Three's in the
//! playhead car frame (x right, y up, z back).
use super::signal_map::MountedLight;
use crate::log::model::Landmark;

/// Lens colours, top to bottom: red, amber, green (sRGB hex).
pub const LAMP_COLORS: [u32; 3] = [0xff1030, 0xffad00, 0x00f778];
/// A tram's or bus's signal, in the middle.
pub const WHITE_LAMP: u32 = 0xe9efff;
/// Lens centres above the housing centre, top to bottom.
pub const LAMP_SPACING: f64 = 0.38;
/// Heads at or above this height hang from an arm.
pub const OVERHEAD: f64 = 4.5;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Lens {
    Round,
    /// Rotation about the lens axis, in radians.
    Arrow(f64),
    UTurn,
}

/// The lit lens of a head.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lamp {
    /// 0 top (red), 1 middle (amber), 2 bottom (green).
    pub slot: u8,
    /// Lens centre in the head's frame: `(0, y, 0.169)`.
    pub y: f64,
    pub color: u32,
    pub lens: Lens,
}

/// The short tube between a head and its support, in the head's frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Bracket {
    /// Low head: a unit tube rotated π/2 about x at (0, 0, −0.18), scaled
    /// (1, 0.24, 1), toward the post behind it.
    Rear,
    /// Overhead head: a vertical tube scaled (0.82, drop, 0.82) centred at
    /// (0, 0.56 + drop/2, 0), from the housing top up to the arm.
    Hanger { drop: f64 },
}

/// One head and its supports.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Head {
    /// Housing centre `(-y, height, -x)`.
    pub position: [f64; 3],
    /// Rotation about Y.
    pub yaw: f64,
    pub lamp: Option<Lamp>,
    pub bracket: Option<Bracket>,
    /// A unit-height mast scaled (1.4, height, 1.4) at `center` (low heads).
    pub post: Option<([f64; 3], f64)>,
    /// A unit tube from `start` to `end` (overhead heads with an anchor).
    pub arm: Option<([f64; 3], [f64; 3])>,
}

// The offset to the pole is in the signal's own frame, not the car's.
fn support(o: &MountedLight, height: f64) -> [f64; 3] {
    [-o.y - 0.28 * o.yaw.sin(), height, -o.x - 0.28 * o.yaw.cos()]
}

#[derive(Default, Clone, Copy)]
struct Mount {
    /// Next attachment towards the mast, and the mast itself.
    link: Option<(usize, usize)>,
    top: f64,
}

/// Grow a crossbar outwards from each observed low head. Joining neighbours
/// avoids a fan of overlapping arms and also reaches the far lane of a wide
/// junction. Never plant a pole below an unsupported light in the roadway.
fn mounts(lights: &[MountedLight]) -> Vec<Mount> {
    let mut mounts = vec![Mount::default(); lights.len()];
    // Shortest available link from the supported set to each free head.
    let mut edges = vec![None::<(f64, usize, usize)>; lights.len()];
    let extend = |from: usize, root: usize, edges: &mut [Option<(f64, usize, usize)>]| {
        let post = lights[root];
        let other = lights[from];
        let (s, c) = post.yaw.sin_cos();
        // Depth is noisier than bearing, especially on approach. Limit
        // both total span and depth from the original pole at every hop.
        let depth = (post.x.hypot(post.y) * 0.12).clamp(3.8, 5.4);
        for (i, light) in lights.iter().enumerate() {
            if light.height < OVERHEAD || (light.yaw - post.yaw).cos() < 0.94 {
                continue;
            }
            let (x, y) = (light.x - post.x, light.y - post.y);
            let across = (y * c - x * s).abs();
            let skew = if from == root { 0. } else { (across * 0.3).min(1.8) };
            if (x * c + y * s).abs() > depth + skew || across > 16.0 {
                continue;
            }
            let (dx, dy) = (light.x - other.x, light.y - other.y);
            let along = dx * c + dy * s;
            let lane = (dy * c - dx * s).abs();
            if from != root && (along.abs() > (1.8 + 0.6 * lane).min(4.5) || (light.height - other.height).abs() > 1.2) {
                continue;
            }
            let d2 = dx * dx + dy * dy;
            let cost = d2 + 1.5 * along * along;
            if d2 < 81.0 && edges[i].is_none_or(|(best, ..)| cost < best) {
                edges[i] = Some((cost, from, root));
            }
        }
    };
    for (i, light) in lights.iter().enumerate() {
        if light.height < OVERHEAD {
            mounts[i].top = light.height;
            extend(i, i, &mut edges);
        }
    }
    while let Some((i, (_, from, root))) = edges.iter().enumerate()
        .filter_map(|(i, &edge)| edge.filter(|_| mounts[i].link.is_none()).map(|e| (i, e)))
        .min_by(|(_, a), (_, b)| a.0.total_cmp(&b.0))
    {
        mounts[i].link = Some((from, root));
        mounts[root].top = mounts[root].top.max(lights[i].height + 0.86);
        extend(i, root, &mut edges);
    }
    mounts
}

/// Prefer a matching Objects light of the same colour within 1.75 m.
/// Each matches once. Only Furniture code 2 has independent evidence
/// for a direction, and only use it on conventional coloured lamps.
pub fn directions(lights: &[MountedLight], fixed: &[Landmark]) -> Vec<Option<&'static str>> {
    let mut result = vec![None; lights.len()];
    let mut used = vec![false; fixed.len()];
    let mut matches = vec![];
    for (i, light) in lights.iter().enumerate() {
        if light.state == 0 {
            continue;
        }
        for (j, o) in fixed.iter().enumerate() {
            if o.state() != light.state || o.direction().is_none() {
                continue;
            }
            let d = (light.x - o.x as f64).hypot(light.y - o.y as f64).hypot(light.height - o.height as f64);
            if d < 1.75 {
                matches.push((i, j, d));
            }
        }
    }
    matches.sort_by(|a, b| a.2.total_cmp(&b.2));
    for (i, j, _) in matches {
        if used[j] || result[i].is_some() {
            continue;
        }
        result[i] = fixed[j].direction();
        used[j] = true;
    }
    for (dir, light) in result.iter_mut().zip(lights) {
        if dir.is_none() && light.right_arrow && matches!(light.state, 1..=3) {
            *dir = Some("right");
        }
    }
    result
}

/// Layout of every head (signalRig `update`). Overhead heads hang below
/// the arm: with several heads per support, horizontal arms at lens height
/// could hide another lamp.
pub fn heads(lights: &[MountedLight], fixed: &[Landmark]) -> Vec<Head> {
    let matched = directions(lights, fixed);
    let mut row = lights.to_vec();
    // Resolve close, co-facing housings sideways in the mast's own
    // frame. Move both halves, so a pair keeps its measured centre.
    // Match the arrows first and build the supports at the new positions.
    for _ in 0..8 {
        let mut changed = false;
        for i in 1..row.len() {
            let (before, tail) = row.split_at_mut(i);
            let b = &mut tail[0];
            for a in before {
                if (a.height - b.height).abs() >= 1.25 || (a.yaw - b.yaw).cos() < 0.94 { continue; }
                let (s, c) = a.yaw.sin_cos();
                let (dx, dy) = (b.x - a.x, b.y - a.y);
                let across = dy * c - dx * s;
                if (dx * c + dy * s).abs() >= 0.85 || across.abs() >= 0.77 { continue; }
                let order = if across.abs() < 0.01 { (b.height - a.height).signum() } else { across.signum() };
                let half = (0.78 * order - across) / 2.;
                a.x += half * s;
                a.y -= half * c;
                b.x -= half * s;
                b.y += half * c;
                changed = true;
            }
        }
        if !changed { break; }
    }
    let lights = row.as_slice();
    let mounts = mounts(lights);
    lights
        .iter()
        .enumerate()
        .map(|(i, light)| {
            let lit = match light.state {
                4 => Some((1, WHITE_LAMP)),
                state => [1u8, 3, 2].iter().position(|&s| s == state).map(|slot| (slot, LAMP_COLORS[slot])),
            };
            let direction = matched[i];
            let lens = match direction {
                Some("left") => Lens::Arrow(std::f64::consts::FRAC_PI_2),
                Some("right") => Lens::Arrow(-std::f64::consts::FRAC_PI_2),
                Some("straight") => Lens::Arrow(0.0),
                Some("U-turn") => Lens::UTurn,
                _ => Lens::Round,
            };
            let lamp = lit.map(|(s, color)| Lamp { slot: s as u8, y: (1.0 - s as f64) * LAMP_SPACING, color, lens });
            let mut head = Head {
                position: [-light.y, light.height, -light.x],
                yaw: light.yaw,
                lamp,
                bracket: None,
                post: None,
                arm: None,
            };
            if light.height < OVERHEAD {
                let h = mounts[i].top;
                head.bracket = Some(Bracket::Rear);
                head.post = Some((support(light, h / 2.0), h.max(0.01)));
            } else if let Some((from, root)) = mounts[i].link {
                let h = mounts[root].top;
                let next = &lights[from];
                let end = if from == root { support(next, h) } else { [-next.y, h, -next.x] };
                head.bracket = Some(Bracket::Hanger { drop: h - light.height - 0.56 });
                head.arm = Some(([-light.y, h, -light.x], end));
            }
            head
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rot_y(p: [f64; 3], a: f64) -> [f64; 3] {
        let (s, c) = a.sin_cos();
        [p[0] * c + p[2] * s, p[1], -p[0] * s + p[2] * c]
    }
    fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
        [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
    }

    #[test]
    fn stacked_lights_keep_both_colours_and_move_with_their_posts() {
        let low = MountedLight { x: 14., y: -3., height: 2.4, yaw: 0., state: 2, right_arrow: false };
        let high = MountedLight { height: 3., state: 1, ..low };
        let pair = heads(&[low, high], &[]);
        assert_eq!(pair, heads(&[high, low], &[]).into_iter().rev().collect::<Vec<_>>());
        assert!((pair[0].position[0] - pair[1].position[0]).abs() > 0.7);
        for (i, head) in pair.iter().enumerate() {
            assert_eq!(head.position[0], head.post.unwrap().0[0]);
            assert_eq!(head.lamp.unwrap().slot, if i == 0 { 2 } else { 0 });
        }
    }

    #[test]
    fn a_wide_row_shares_one_arm_and_keeps_the_measured_head_positions() {
        let light = |x, y, height| MountedLight { x, y, height, yaw: 0., state: 1, right_arrow: false };
        let row = [
            light(25., -5.2, 5.3), light(26.6, 0.8, 5.6), light(24.6, -1.9, 5.2),
            light(26.2, 3.7, 5.6), light(27.1, 6.2, 3.5),
        ];
        let placed = heads(&row, &[]);
        assert_eq!(placed[0].arm.unwrap().1, placed[2].arm.unwrap().0);
        let (center, top) = placed[4].post.unwrap();
        assert_eq!(placed[3].arm.unwrap().1, [center[0], top, center[2]]);
        for (head, l) in placed.iter().zip(row) {
            assert_eq!(head.position, [-l.y, l.height, -l.x]);
            if let Some(Bracket::Hanger { drop }) = head.bracket {
                assert!((l.height + 0.56 + drop - top).abs() < 1e-8);
            }
        }
        let mut reversed = row;
        reversed.reverse();
        assert_eq!(placed, heads(&reversed, &[]).into_iter().rev().collect::<Vec<_>>());
        assert!(heads(&row[..4], &[]).iter().all(|h| h.arm.is_none() && h.post.is_none()));
    }

    #[test]
    fn does_not_carry_an_arm_to_another_junction_or_facing() {
        let base = MountedLight { x: 32., y: 5., height: 3.3, yaw: 0., state: 2, right_arrow: false };
        let first = MountedLight { height: 5.5, y: 2., ..base };
        let lights = [
            base, first, MountedLight { x: 39., ..first }, MountedLight { y: -1., yaw: 1.3, ..first },
            MountedLight { y: -3., ..first }, MountedLight { y: -9., ..first }, MountedLight { y: -13., ..first },
        ];
        let placed = heads(&lights, &[]);
        for (i, head) in placed.iter().enumerate() {
            assert_eq!(head.arm.is_some(), matches!(i, 1 | 4 | 5));
        }
    }

    #[test]
    fn keeps_lenses_pole_base_and_arm_ends_fixed_when_the_car_turns() {
        // The same two heads seen before and after a left turn, mapped to world.
        let positions = |heading: f64| -> Vec<[f64; 3]> {
            let (s, c) = heading.sin_cos();
            let lights: Vec<MountedLight> = [5.0, 0.0]
                .iter()
                .enumerate()
                .map(|(i, &y)| MountedLight {
                    x: 10.0 * c + y * s,
                    y: y * c - 10.0 * s,
                    height: if i == 1 { 6.0 } else { 3.0 },
                    yaw: -heading,
                    state: 1,
                    right_arrow: false,
                })
                .collect();
            let mut out = vec![];
            for h in heads(&lights, &[]) {
                out.push(add(h.position, rot_y([0.0, 0.0, 0.15], h.yaw)));
                if let Some((center, height)) = h.post {
                    out.push(add(center, [0.0, -height / 2.0, 0.0]));
                    out.push(add(center, [0.0, height / 2.0, 0.0]));
                }
                if let Some((a, b)) = h.arm {
                    out.push(a);
                    out.push(b);
                }
            }
            out.into_iter().map(|p| rot_y(p, heading)).collect()
        };
        let before = positions(0.0);
        let after = positions(std::f64::consts::FRAC_PI_2);
        assert_eq!(before.len(), 6);
        // Both ends of the arm clear the top of the 6 m signal.
        assert!(before[4][1] > 6.64 && before[5][1] > 6.64);
        for (p, q) in before.iter().zip(&after) {
            assert!((0..3).all(|k| (p[k] - q[k]).abs() < 1e-8), "{p:?} {q:?}");
        }
    }

    fn fixed(kind: u8, x: f32, y: f32) -> Landmark {
        Landmark { dimensions: [0.; 3], x, y, height: 3.0, yaw: 0.0, value: 0, id: 0, kind }
    }
    // Green right: type 3 + 5·2 (right) + 2 (green).
    const GREEN_RIGHT: u8 = 15;

    #[test]
    fn matches_directional_indications_once_to_nearby_heads_of_the_same_colour() {
        let light = MountedLight { x: 9.0, y: 2.0, height: 3.0, state: 2, yaw: 0.0, right_arrow: false };
        let neighbor = MountedLight { x: 10.0, ..light };
        let matched = directions(&[neighbor, light], &[fixed(GREEN_RIGHT, 9.0, 2.0)]);
        assert_eq!(matched, [None, Some("right")]);
        // Red right, and a green right 3 m away: no match.
        let none = directions(&[light], &[fixed(GREEN_RIGHT - 1, 9.0, 2.0), fixed(GREEN_RIGHT, 9.0, 5.0)]);
        assert_eq!(none, [None]);
    }

    #[test]
    fn furniture_only_fills_a_missing_direction_on_a_coloured_head() {
        let light = MountedLight { x: 9., y: 2., height: 3., state: 2, yaw: 0., right_arrow: true };
        assert_eq!(directions(&[light], &[]), [Some("right")]);
        assert_eq!(directions(&[light], &[fixed(5, 9., 2.)]), [Some("left")]);
        assert_eq!(directions(&[MountedLight { state: 5, ..light }], &[]), [None]);
    }

    #[test]
    fn lights_one_lens_or_arrow_per_state() {
        let light = MountedLight { x: 10.0, y: 3.0, height: 3.0, state: 1, yaw: 0.0, right_arrow: false };
        for (state, y, color) in [(1, 0.38, 0xff1030), (3, 0.0, 0xffad00), (2, -0.38, 0x00f778)] {
            let lamp = heads(&[MountedLight { state, ..light }], &[])[0].lamp.unwrap();
            assert_eq!((lamp.y, lamp.color, lamp.lens), (y, color, Lens::Round));
        }
        // Red left/straight/right: 3 + 5·k + 1.
        for (kind, rotation) in [(4, std::f64::consts::FRAC_PI_2), (9, 0.0), (14, -std::f64::consts::FRAC_PI_2)] {
            let lamp = heads(&[light], &[fixed(kind, 10.0, 3.0)])[0].lamp.unwrap();
            assert_eq!(lamp.lens, Lens::Arrow(rotation));
        }
        assert_eq!(heads(&[MountedLight { state: 0, ..light }], &[])[0].lamp, None);
        let green = MountedLight { state: 2, ..light };
        assert_eq!(heads(&[green], &[fixed(20, 10., 3.)])[0].lamp.unwrap().lens, Lens::UTurn);
        assert_eq!(heads(&[green], &[fixed(19, 10., 3.)])[0].lamp.unwrap().lens, Lens::Round);
        assert!(heads(&[], &[]).is_empty());
    }
}
