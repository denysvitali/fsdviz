//! Signs and road markings from Objects (`analysis::signs`): positions,
//! classes, headings and speed values come from the log; posts, faces
//! and paint are illustrative. Speed faces share one instanced model per
//! outline (disc, square, diamond), drawn by fs_sign with the design in
//! the instance tint and the digits from the frame counter's glyph atlas.
//! Plates (`plates.rs`) and paint (`markings.rs`) are one instanced
//! procedural model per class.
#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
use super::lettering::{F, NUMERALS, P, S};
use super::traffic_mesh::{hex, Mesh};
use crate::analysis::signs::{road_symbols, speed_face, FaceShape, Symbol, ARROW_SIZE};
use crate::render::uniforms::Instance;
use crate::log::model::Landmark;
use glam::{Mat4, Vec2, Vec3};
use std::f32::consts::{FRAC_PI_4, PI};

/// The steel pole (unit height) of a sign: a tapered one, stout enough to
/// hold a pixel from afar, or a `tube`.
pub fn pole(tube: bool) -> Mesh {
    let mut m = Mesh::new();
    m.cylinder(Mat4::IDENTITY, if tube { [SLIM; 2] } else { [0.052, 0.06] }, 1.0, 12, hex(0x91989f), true);
    m
}

/// What holds a sign, seen from the frame of its back: two rails and their
/// clamps, and the end of the pole, which [`pole`] leaves at the middle.
pub fn bracket() -> Mesh {
    let mut m = Mesh::new();
    // The pole's axis (`Symbol::sign_parts`).
    let axis = -0.07;
    for y in [-0.12, 0.12] {
        m.rounded_box(Vec3::new(0.0, y, -0.010), Vec3::new(0.34, 0.03, 0.048), hex(0x9aa1a7), 0.0);
        m.rounded_box(Vec3::new(0.0, y, axis), Vec3::new(0.084, 0.036, 0.084), hex(0x7d848a), 0.008);
    }
    m.cylinder(Mat4::from_translation(Vec3::new(0.0, 0.08, axis)), [SLIM; 2], 0.18, 12, hex(0x91989f), true);
    m
}

/// Radius of a tubular sign post, metres.
const SLIM: f32 = 0.03;

/// The steel back of a speed face, centred on its plate (square and diamond
/// are four-sided prisms): 5.5 cm thick, or the `sheet` it is, right behind
/// the face.
pub fn back(shape: FaceShape, sheet: bool) -> Mesh {
    let mut m = Mesh::new();
    let (z, thick) = if sheet { (0.0215, 0.012) } else { (0.0, 0.055) };
    let upright = Mat4::from_translation(Vec3::Z * z) * Mat4::from_rotation_x(PI / 2.0);
    let (at, radius, sides) = match shape {
        FaceShape::Disc => (upright, 0.39, 48),
        FaceShape::Square => (upright * Mat4::from_rotation_y(FRAC_PI_4), 0.37 * std::f32::consts::SQRT_2, 4),
        FaceShape::Diamond => (upright, 0.5, 4),
    };
    m.cylinder(at, [radius; 2], thick, sides, hex(0x91989f), true);
    m
}

/// The outline of a speed face in metres: UVs map ±[`SIGN_RADIUS`] to
/// 0–1, so fs_sign sees the same units on every outline.
pub fn face_outline(shape: FaceShape) -> Vec<Vec2> {
    match shape {
        FaceShape::Disc => (0..48).map(|i| Vec2::from_angle(std::f32::consts::TAU * i as f32 / 48.0) * 0.38).collect(),
        FaceShape::Square => [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]].map(|[x, y]| Vec2::new(x, y) * 0.35).to_vec(),
        FaceShape::Diamond => [[0.0, -1.0], [1.0, 0.0], [0.0, 1.0], [-1.0, 0.0]].map(|[x, y]| Vec2::new(x, y) * 0.48).to_vec(),
    }
}

/// Instances per part for a set of symbols.
#[derive(Default)]
pub struct SignParts {
    pub poles: Vec<Instance>,
    pub backs: Vec<(FaceShape, Instance)>,
    /// One behind every sign.
    pub brackets: Vec<Instance>,
    /// Speed faces: outline, and the fs_sign design and digits in it.
    pub faces: Vec<(FaceShape, Instance)>,
    /// Plates and markings by class.
    pub plates: Vec<(u8, Instance)>,
    pub markings: Vec<(u8, Instance)>,
}

fn v(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0] as f32, p[1] as f32, p[2] as f32)
}

impl SignParts {
    /// The reported centres of two opposing lane markings can coincide.
    /// Defer to visible paint and skip overlapping illustrative shapes
    /// in Realism. Keep separated markings and raw observations intact.
    pub fn collect(&mut self, items: &[(Landmark, f32)], signals_only: bool, mut painted: impl FnMut(&Symbol) -> bool) {
        let symbols = road_symbols(&items.iter().map(|i| i.0).collect::<Vec<_>>());
        // Two reports of one marking became one symbol between them.
        let shows = |s: &Symbol| {
            let off = |i: &Landmark| (f64::from(i.x) - s.x).hypot(f64::from(i.y) - s.y);
            items.iter().filter(|(i, _)| i.kind == s.kind).min_by(|a, b| off(&a.0).total_cmp(&off(&b.0))).map_or(1., |i| i.1)
        };
        for a in &symbols {
            if !signals_only && a.marking() {
                let conflict = symbols.iter().any(|b| {
                    if !b.marking() || (a.yaw - b.yaw).cos() > -0.94 {
                        return false;
                    }
                    // Average the two axes so both candidates use the
                    // same threshold even when their headings differ.
                    let (s, c) = ((a.yaw + b.yaw + std::f64::consts::PI) * 0.5).sin_cos();
                    let (x, y) = (a.x - b.x, a.y - b.y);
                    (c * x + s * y).abs() < ARROW_SIZE[1] * 0.7 && (c * y - s * x).abs() < ARROW_SIZE[0] * 0.5
                });
                if conflict || painted(a) { continue; }
            }
            self.add(a, shows(a));
        }
    }

    pub fn add(&mut self, s: &Symbol, shows: f32) {
        let part = |m: Mat4| Instance::new(m).faded(shows);
        let yaw = Mat4::from_rotation_y(s.yaw as f32);
        let at = Mat4::from_translation(v(s.position())) * yaw;
        if s.marking() {
            self.markings.push((s.kind, part(at)));
            return;
        }
        let Some(p) = s.sign_parts() else { return };
        self.poles.push(part(Mat4::from_translation(v(p.pole)) * yaw * Mat4::from_scale(Vec3::new(1.0, p.height as f32, 1.0))));
        let back = part(Mat4::from_translation(v(p.back)) * yaw);
        self.brackets.push(back);
        match speed_face(s.kind) {
            Some(face) => {
                let mut sign = part(at);
                sign.lamps = sign_digits(s.digits());
                sign.tint[0] = f32::from(face.style);
                self.faces.push((face.shape, sign));
                self.backs.push((face.shape, back));
            }
            None => self.plates.push((s.kind, part(at))),
        }
    }
}

/// Distance to a stroke in the 50 × 82 grid. Use the very same shapes
/// on the speed signs and on the small on-screen frame counter.
#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
fn stroke(p: Vec2, a: Vec2, b: Vec2) -> f32 {
    let v = p - a;
    let d = b - a;
    (v - d * (v.dot(d) / d.length_squared()).clamp(0., 1.)).length()
}

/// One 16 × 24 distance field per glyph. The margin is wider than
/// the stroke so linear filtering can't pick up a neighbouring digit.
#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
pub(in crate::render) fn glyph_atlas() -> Vec<u8> {
    let letters: [&[[u8; 2]]; 3] = [F, P, S];
    let mut pixels = Vec::with_capacity(13 * 16 * 24);
    let point = |[x, y]: [u8; 2]| Vec2::new(f32::from(x), f32::from(y));
    for y in 0..24 {
        for path in NUMERALS.iter().chain(&letters) {
            for x in 0..16 {
                let p = Vec2::new(x as f32 - 7.5, y as f32 - 11.5) * 5. + Vec2::new(25., 41.);
                let dist = path.windows(2).map(|s| stroke(p, point(s[0]), point(s[1]))).fold(16., f32::min);
                pixels.push((dist * 16.) as u8);
            }
        }
    }
    pixels
}

/// Three left-aligned digits and their count for fs_sign; 0 = none.
/// `Symbol::digits` has already limited the value to 0–200.
#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
fn sign_digits(limit: u32) -> [u8; 4] {
    let n = limit as u8;
    match n {
        0 => [0; 4],
        1..=9 => [n, 0, 0, 1],
        10..=99 => [n / 10, n % 10, 0, 2],
        _ => [n / 100, (n / 10) % 10, n % 10, 3],
    }
}

#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub use gpu::Signs;

#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod gpu {
    use super::*;
    use crate::analysis::landmark_hold::Held;
    use crate::analysis::markings::Paint;
    use crate::analysis::road_paint::at_time;
    use crate::analysis::signs::{is_marking, is_plate, BICYCLE, CROSSWALK, DEFAULT_SIGN_HEIGHT, SIGN_RADIUS};
    use crate::render::frame::{Frame, SceneLayer, Toggle};
    use crate::render::glb::Part;
    use crate::render::layers::markings::{marking, marking_classes, INK};
    use crate::render::layers::parking::ParkingPaint;
    use crate::render::layers::plates::{plate, plate_classes};
    use crate::render::layers::traffic_mesh::{matte, set_instances};
    use crate::render::light::linear;
    use crate::render::material::{Lamp, MaterialParams};
    use crate::render::model::{GpuModel, Uploader};
    use crate::render::quality::BROWSER_DETAIL;
    use crate::render::renderer::{ModelId, Renderer};
    use crate::render::sight;

    const SHAPES: [FaceShape; 3] = [FaceShape::Disc, FaceShape::Square, FaceShape::Diamond];

    /// A flat fan; UVs run from the top left to the bottom right.
    fn face(up: &Uploader, shape: FaceShape) -> GpuModel {
        let r = SIGN_RADIUS as f32;
        let outline = face_outline(shape);
        let mut positions = vec![[0.0, 0.0, 0.0]];
        positions.extend(outline.iter().chain(outline.first()).map(|p| [p.x, p.y, 0.0]));
        let uvs: Vec<[f32; 2]> = positions.iter().map(|p| [(p[0] / r + 1.0) / 2.0, (1.0 - p[1] / r) / 2.0]).collect();
        let n = outline.len() as u32;
        let indices: Vec<u32> = (1..=n).flat_map(|i| [0, i, i + 1]).collect();
        let part = Part::from_arrays(&positions, &vec![[0.0, 0.0, 1.0]; positions.len()], &uvs, &indices);
        let params = MaterialParams {
            base_texture: Some(0),
            lamp: Lamp { surface: Lamp::SIGN, ..Lamp::default() },
            ..matte(0.82)
        };
        GpuModel::from_parts(up, &[(part, params)], Some(&up.res.glyphs))
    }

    struct Models {
        pole: ModelId,
        /// The browser's signs only.
        bracket: Option<ModelId>,
        faces: Vec<(FaceShape, ModelId)>,
        backs: Vec<(FaceShape, ModelId)>,
        plates: Vec<(u8, ModelId)>,
        markings: Vec<(u8, ModelId)>,
    }

    /// The sign and road marking layer.
    pub struct Signs {
        parking: std::rc::Rc<std::cell::RefCell<ParkingPaint>>,
        models: Option<Models>,
        held: Held,
    }

    impl Signs {
        pub fn new(parking: std::rc::Rc<std::cell::RefCell<ParkingPaint>>) -> Self {
            Self { parking, models: None, held: Held::new(|k| is_marking(k) || is_plate(k) || speed_face(k).is_some()) }
        }
    }

    /// How solid a replay draws a sign with its pole. Paint hides nothing.
    fn clearance(i: &Landmark, eye: Vec3, body_z: f32) -> f32 {
        if is_marking(i.kind) { return 1.; }
        let foot = Vec3::new(-i.y, 0., -i.x);
        let top = i.height.max(DEFAULT_SIGN_HEIGHT as f32) + SIGN_RADIUS as f32;
        sight::rod(eye, body_z, [foot, foot + Vec3::Y * top], 0.3)
    }

    /// Paint as bright as the lines (paint.wgsl), which glow a little in the
    /// car. Makes up for the contact shade models get near the ground.
    fn glow(color: u32) -> [f32; 4] {
        (linear(color) * if BROWSER_DETAIL { 1.7 } else { 2.1 }).extend(1.).to_array()
    }

    /// Sets every model in `ids` to the instances with its key.
    fn by_key<K: PartialEq + Copy>(r: &mut Renderer, ids: &[(K, ModelId)], parts: &[(K, Instance)]) {
        for &(key, id) in ids {
            let mine: Vec<Instance> = parts.iter().filter(|p| p.0 == key).map(|p| p.1).collect();
            set_instances(r, id, &mine);
        }
    }

    impl SceneLayer for Signs {
        fn name(&self) -> &'static str {
            "signs"
        }

        fn update(&mut self, r: &mut Renderer, f: &Frame) {
            let models = self.models.get_or_insert_with(|| {
                let up = r.uploader();
                let steel = MaterialParams { metallic: 0.56, roughness: 0.48, env: 1.0, ..Default::default() };
                let paint = matte(0.82);
                let road = MaterialParams { base: glow(INK), ..paint.clone() };
                let mut add = |m: Mesh, p: &MaterialParams| r.add_model(m.upload(&up, p.clone(), p.clone()));
                let pole = add(pole(BROWSER_DETAIL), &steel);
                let bracket = BROWSER_DETAIL.then(|| add(bracket(), &steel));
                let backs = SHAPES.map(|s| (s, add(back(s, BROWSER_DETAIL), &steel))).to_vec();
                let plates = plate_classes().map(|k| (k, add(plate(k), &paint))).collect();
                let markings = marking_classes().map(|k| (k, add(marking(k), &road))).collect();
                let faces = SHAPES.map(|s| (s, r.add_model(face(&up, s)))).to_vec();
                Models { pole, bracket, faces, backs, plates, markings }
            });
            let mut parts = SignParts::default();
            if f.layers.has(Toggle::Signs) {
                // Realism keeps signs and paint on the ground after their
                // last report; Signals only shows the latest packet.
                let signals_only = f.layers.has(Toggle::SignalsOnly);
                let now = f.pose.as_ref().filter(|_| !signals_only);
                self.held.hindsight = !f.live_edge;
                let mut items = self.held.at(&f.log.landmarks, f.poses, f.time, now);
                let eye = r.camera.eye();
                for (item, shows) in &mut items {
                    *shows = if f.live_edge { 1. } else if signals_only { *shows } else { *shows * clearance(item, eye, f.body_z) };
                }
                let mut paint = self.parking.borrow_mut();
                paint.arrows.clear();
                parts.collect(&items, signals_only, |s| paint.shows(s));
            } else {
                self.parking.borrow_mut().arrows.clear();
            }
            set_instances(r, models.pole, &parts.poles);
            if let Some(id) = models.bracket { set_instances(r, id, &parts.brackets); }
            by_key(r, &models.backs, &parts.backs);
            by_key(r, &models.plates, &parts.plates);
            by_key(r, &models.faces, &parts.faces);
            // The map's ground would cover them. A photo has its own.
            let lift = if r.display_mode.uses_map() { 0.025 } else { 0. };
            let rules = at_time(&f.log.route, f.time);
            for (kind, paint) in &mut parts.markings {
                paint.model[3][1] += lift;
                let [red, green, blue, _] = glow(match *kind {
                    BICYCLE if rules.yellow_cycle_lanes => Paint::Yellow.hex(),
                    CROSSWALK if rules.yellow_crossings => Paint::CrossingYellow.hex(),
                    _ => INK,
                });
                paint.tint = [red, green, blue, if paint.fading() { paint.tint[3] } else { 1. }];
            }
            by_key(r, &models.markings, &parts.markings);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::signs::SPEED_SIGN;

    #[test]
    fn atlas_keeps_ink_inside_each_cell() {
        let pixels = glyph_atlas();
        assert_eq!(pixels.len(), 13 * 16 * 24);
        for i in 0..13 {
            let mut ink = 0;
            for row in pixels.chunks_exact(13 * 16) {
                let glyph = &row[i * 16..][..16];
                assert!(glyph[0] > 160 && glyph[15] > 160);
                ink += glyph.iter().filter(|&&d| d < 100).count();
            }
            assert!(ink > 28);
        }
    }

    #[test]
    fn sign_instances_preserve_the_whole_reported_range() {
        assert_eq!(sign_digits(0)[3], 0);
        for n in 1..=200 {
            let digits = sign_digits(n);
            let shown = &digits[..digits[3] as usize];
            assert!(shown.iter().all(|&d| d <= 9));
            assert_ne!(shown[0], 0);
            assert_eq!(shown.iter().fold(0, |v, &d| v * 10 + u32::from(d)), n);
        }
    }

    #[test]
    fn opposing_lanes_do_not_create_double_heads() {
        let arrow = |x, y, yaw: f32| Landmark { dimensions: [0.; 3], x, y, yaw: yaw.to_radians(), height: 0., kind: 49, value: 0, id: 0 };
        let items = [
            arrow(-5.8, -0.3, -178.), arrow(-4.7, -0.6, -1.),
            arrow(10.5, 1.5, 177.), arrow(10.2, -1.8, -1.),
            Landmark { kind: SPEED_SIGN, value: 30, height: 2., ..arrow(-4.6, -0.2, 0.) },
        ].map(|item| (item, 1.));
        for signals_only in [false, true] {
            let mut parts = SignParts::default();
            parts.collect(&items, signals_only, |_| false);
            assert_eq!(parts.markings.len(), if signals_only { 4 } else { 2 });
            assert_eq!(parts.faces.len(), 1);
            let mut mask = SignParts::default();
            mask.collect(&items, signals_only, |_| true);
            assert_eq!(mask.markings.len(), if signals_only { 4 } else { 0 });
            assert_eq!(mask.faces.len(), 1);
        }
    }

    #[test]
    fn places_speed_faces_plates_and_markings() {
        let mut parts = SignParts::default();
        parts.add(&Symbol { kind: SPEED_SIGN, value: 50, x: 20.0, y: -4.0, height: 2.2, yaw: 0.0 }, 0.5);
        parts.add(&Symbol { kind: 87, value: 35, x: 20.0, y: -4.0, height: 2.2, yaw: 0.0 }, 1.);
        parts.add(&Symbol { kind: 1, value: 0, x: 12.0, y: -3.0, height: 2.0, yaw: 0.0 }, 1.);
        parts.add(&Symbol { kind: 49, value: 0, x: 8.0, y: 0.0, height: 0.0, yaw: 0.0 }, 1.);
        assert_eq!((parts.faces.len(), parts.backs.len(), parts.poles.len(), parts.brackets.len(), parts.plates.len(), parts.markings.len()), (2, 2, 3, 3, 1, 1));
        assert_eq!((parts.faces[1].0, parts.faces[1].1.tint[0], parts.faces[1].1.lamps), (FaceShape::Diamond, 8., sign_digits(35)));
        assert!((parts.faces[0].1.position() - Vec3::new(4.0, 2.2, -20.0)).length() < 1e-5);
        // All of a sign fades together.
        assert!([parts.faces[0].1, parts.backs[0].1, parts.poles[0]].iter().all(|i| i.tint[3] == 0.5) && !parts.poles[1].fading());
    }

    #[test]
    fn faces_fit_their_backs() {
        for shape in [FaceShape::Disc, FaceShape::Square, FaceShape::Diamond] {
            for sheet in [false, true] {
                let half = back(shape, sheet).stand() / 2.0;
                for p in face_outline(shape) {
                    assert!(p.x.abs() <= half.x + 1e-3 && p.y.abs() <= half.y + 1e-3, "{shape:?} {p} {half}");
                }
            }
        }
    }

    #[test]
    fn brackets_hide_behind_every_sign() {
        let half = bracket().stand() / 2.0;
        for shape in [FaceShape::Disc, FaceShape::Square, FaceShape::Diamond] {
            let widest = face_outline(shape).iter().fold(Vec2::ZERO, |m, p| m.max(p.abs()));
            assert!(half.x < widest.x && half.y < widest.y, "{shape:?} {half}");
        }
        let mut parts = SignParts::default();
        parts.add(&Symbol { kind: 1, value: 0, x: 12.0, y: -3.0, height: 2.0, yaw: 0.7 }, 1.);
        let at = |i: &Instance, p| Mat4::from_cols_array_2d(&i.model).transform_point3(p);
        let axis = at(&parts.brackets[0], Vec3::new(0.0, 0.0, -0.07));
        let pole = at(&parts.poles[0], Vec3::Y * 0.5);
        assert!((axis - pole).length() < 1e-5, "{axis} {pole}");
    }
}
