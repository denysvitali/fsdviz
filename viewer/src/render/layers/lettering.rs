//! Rounded stroke lettering on a 50 × 82 grid (y down), shared by the
//! speed sign glyph atlas, sign plates and road paint, so native and web
//! faces match without a font dependency on the MCU. Strokes become flat
//! polygons in a [`Mesh`]'s XY plane facing +Z.
use super::traffic_mesh::{Ink, Mesh};
use glam::{Mat4, Vec2};

/// Digits 0–9, one polyline each.
#[rustfmt::skip]
pub const NUMERALS: [&[[u8; 2]]; 10] = [
    &[[25,0],[36,2],[44,8],[48,17],[49,31],[49,51],[48,65],[44,74],[36,80],[25,82],[14,80],[6,74],[2,65],[1,51],[1,31],[2,17],[6,8],[14,2],[25,0]],
    &[[10,17],[30,0],[30,82]],
    &[[2,18],[6,9],[14,2],[25,0],[36,2],[44,8],[48,16],[48,24],[44,34],[36,44],[1,82],[49,82]],
    &[[4,11],[12,3],[24,0],[35,2],[43,8],[46,15],[46,22],[42,31],[34,37],[21,39],[34,40],[43,45],[48,53],[49,62],[46,71],[40,78],[30,82],[19,82],[9,79],[1,70]],
    &[[48,59],[0,59],[35,0],[35,82]],
    &[[45,0],[6,0],[3,37],[13,31],[24,29],[35,31],[44,37],[48,47],[48,64],[43,74],[35,80],[23,82],[12,79],[3,71]],
    &[[43,7],[36,2],[26,0],[15,3],[7,11],[2,24],[1,38],[1,56],[3,68],[9,77],[18,81],[28,82],[38,79],[46,71],[49,60],[48,49],[42,39],[33,34],[21,33],[11,36],[2,45]],
    &[[1,0],[49,0],[31,32],[20,55],[14,82]],
    &[[25,38],[13,35],[6,29],[3,20],[5,11],[12,3],[25,0],[38,3],[45,11],[47,20],[44,29],[37,35],[25,38],[12,42],[4,49],[1,60],[4,71],[12,79],[25,82],[38,79],[46,71],[49,60],[46,49],[38,42],[25,38]],
    &[[7,75],[14,80],[24,82],[35,79],[43,71],[48,58],[49,44],[49,26],[47,14],[41,5],[32,1],[22,0],[12,3],[4,11],[1,22],[2,33],[8,43],[17,48],[29,49],[39,46],[48,37]],
];

#[rustfmt::skip]
pub const P: &[[u8; 2]] = &[[2,82],[2,0],[28,0],[39,3],[46,10],[49,21],[46,32],[39,39],[28,42],[2,42]];
/// F, P and S: the frame counter's "FPS" (atlas cells 10–12).
#[rustfmt::skip]
pub const F: &[[u8; 2]] = &[[48,0],[2,0],[2,38],[40,38],[2,38],[2,82]];
#[rustfmt::skip]
pub const S: &[[u8; 2]] = &[[47,10],[39,3],[27,0],[15,1],[5,8],[2,17],[4,27],[12,34],[39,46],[47,54],[49,63],[46,73],[38,80],[25,82],[11,79],[1,71]];

/// The strokes of a capital letter, digit or unit letter (c, m, s); None
/// for anything else. Lower case sits on the 30–82 x-height.
#[rustfmt::skip]
pub fn glyph(c: char) -> Option<&'static [&'static [[u8; 2]]]> {
    Some(match c {
        '0'..='9' => std::slice::from_ref(&NUMERALS[c as usize - '0' as usize]),
        'O' => std::slice::from_ref(&NUMERALS[0]),
        'A' => &[&[[1,82],[25,0],[49,82]], &[[9,56],[41,56]]],
        'C' => &[&[[47,14],[40,5],[28,0],[20,0],[9,5],[3,15],[1,30],[1,52],[3,67],[9,77],[20,82],[28,82],[40,77],[47,68]]],
        'D' => &[&[[2,0],[2,82],[22,82],[37,78],[45,68],[49,52],[49,30],[45,14],[37,4],[22,0],[2,0]]],
        'E' => &[&[[48,0],[2,0],[2,82],[48,82]], &[[2,40],[40,40]]],
        'F' => &[F],
        'G' => &[&[[47,14],[40,5],[28,0],[20,0],[9,5],[3,15],[1,30],[1,52],[3,67],[9,77],[20,82],[28,82],[40,77],[48,66],[48,46],[28,46]]],
        'H' => &[&[[2,0],[2,82]], &[[48,0],[48,82]], &[[2,41],[48,41]]],
        'I' => &[&[[25,0],[25,82]]],
        'K' => &[&[[2,0],[2,82]], &[[48,0],[2,52]], &[[17,37],[48,82]]],
        'L' => &[&[[2,0],[2,82],[46,82]]],
        'M' => &[&[[2,82],[2,0],[25,52],[48,0],[48,82]]],
        'N' => &[&[[2,82],[2,0],[48,82],[48,0]]],
        'P' => &[P],
        'R' => &[P, &[[26,42],[48,82]]],
        'S' => &[S],
        'T' => &[&[[0,0],[50,0]], &[[25,0],[25,82]]],
        'U' => &[&[[2,0],[2,58],[6,72],[14,80],[25,82],[36,80],[44,72],[48,58],[48,0]]],
        'V' => &[&[[1,0],[25,82],[49,0]]],
        'X' => &[&[[2,0],[48,82]], &[[48,0],[2,82]]],
        'c' => &[&[[44,39],[37,32],[27,30],[16,32],[7,39],[3,49],[2,56],[3,63],[7,73],[16,80],[27,82],[37,80],[44,73]]],
        'm' => &[&[[3,82],[3,31]], &[[3,45],[8,35],[15,31],[21,31],[25,35],[26,43],[26,82]], &[[26,43],[28,35],[33,31],[40,31],[45,35],[47,45],[47,82]]],
        's' => &[&[[43,38],[36,32],[26,30],[15,31],[7,36],[5,42],[9,49],[17,52],[34,57],[43,62],[46,69],[42,76],[35,81],[25,82],[13,80],[5,74]]],
        _ => return None,
    })
}

/// A straight stroke from `a` to `b`, `width` wide, without end caps.
pub fn stroke(m: &mut Mesh, at: Mat4, a: Vec2, b: Vec2, width: f32, ink: Ink) {
    let d = (b - a).normalize_or(Vec2::X).perp() * (width / 2.0);
    m.polygon(at, &[a - d, b - d, b + d, a + d], ink);
}

/// A polyline with round joints and caps.
pub fn polyline(m: &mut Mesh, at: Mat4, points: &[Vec2], width: f32, ink: Ink) {
    for w in points.windows(2) {
        stroke(m, at, w[0], w[1], width, ink);
    }
    for p in points {
        m.disc(at * Mat4::from_translation(p.extend(0.0)), width / 2.0, 8, ink);
    }
}

/// `text` centred on the origin, capitals `size` = (width, height) each,
/// `gap` between them; a space advances one glyph. Unknown characters
/// are skipped.
pub fn text(m: &mut Mesh, at: Mat4, text: &str, size: Vec2, gap: f32, width: f32, ink: Ink) {
    let n = text.chars().count() as f32;
    let span = n * size.x + (n - 1.0).max(0.0) * gap;
    for (i, c) in text.chars().enumerate() {
        let Some(strokes) = glyph(c) else { continue };
        let left = -span / 2.0 + i as f32 * (size.x + gap);
        // Map the grid to metres first so strokes keep `width` both ways.
        let to = |[x, y]: [u8; 2]| Vec2::new(left + f32::from(x) * size.x / 50.0, size.y / 2.0 - f32::from(y) * size.y / 82.0);
        for line in strokes {
            let points: Vec<Vec2> = line.iter().copied().map(to).collect();
            polyline(m, at, &points, width, ink);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::render::layers::traffic_mesh::hex;

    #[test]
    fn letters_cover_the_painted_words() {
        for c in "STOP KEEP CLEAR RXR FPS ESRI VANTOR EARTHSTAR GEOGRAPHICS 0123456789".chars().filter(|c| *c != ' ') {
            assert!(glyph(c).is_some(), "{c}");
        }
        let mut m = Mesh::new();
        text(&mut m, Mat4::IDENTITY, "STOP", Vec2::new(0.6, 2.4), 0.15, 0.12, hex(0xffffff));
        let size = m.stand();
        assert!((size.x - (4.0 * 0.6 + 3.0 * 0.15 + 0.12)).abs() < 0.05, "{size}");
        assert!((size.y - 2.52).abs() < 0.05, "{size}");
    }
}
