//! The GLB shares lamp materials across both sides. Select the active
//! emitters in car coordinates, independent of camera and track yaw.
use crate::render::glb::ModelData;
use crate::render::material::{Lamp, Role};
use crate::analysis::traffic_body::lamp_lit;
use crate::log::{Indicator, Track};
use crate::render::camera::CameraRig;
use glam::{Mat4, Vec3};
#[cfg(any(target_arch = "wasm32", feature = "native", test))]
use glam::Vec2;

/// The log reports the selected direction, not the flasher phase. A
/// paused frame always shows the selected lamps, including on a seek.
pub fn blink_on(time: f64, playing: bool) -> bool {
    !playing || (time / 0.36).floor() as i64 % 2 == 0
}

/// The panel and the car consume the same active sides for a replay frame.
pub fn active_lamps(signal: Option<(Indicator, f64)>, playing: bool) -> Option<Indicator> {
    signal.and_then(|(side, elapsed)| blink_on(elapsed, playing).then_some(side))
}

pub fn sides(direction: Option<Indicator>) -> [bool; 2] {
    [Indicator::Left, Indicator::Right].map(|side| lamp_lit(direction, side))
}

/// The lamp layout whose rear guides a model has lenses at, for a visitor's
/// own model. None leaves its lamps unlit.
pub fn detect(data: &ModelData) -> Option<(bool, bool)> {
    [(false, false), (true, false), (false, true), (true, true)].into_iter().find(|&(model_y, refresh)| {
        let (_, _, rear_y, rear_x, ..) = layout(model_y, refresh);
        [-1., 1.].into_iter().all(|side| rear_x.into_iter().all(|end| {
            data.parts.iter()
                .filter(|p| matches!(data.materials[p.material].role, Role::Light) && !data.materials[p.material].name.contains("Plastic"))
                .flat_map(|p| p.positions.chunks_exact(12))
                .any(|v| {
                    let [x, y, z] = bytemuck::pod_read_unaligned::<[f32; 3]>(v);
                    z > 2. && (x * side - end).abs() < 0.018 && (y - rear_y).abs() < 0.015
                })
        }))
    })
}

/// Measurements on the four firmware cars. The generic car's lamps sit
/// where the first layout has them. The original 3/Y have a
/// separate 95 mm guide on the fixed rear quarter, outboard of the
/// boot seam. Highland and Juniper have a longer guide in the liftgate.
type Layout = (u32, f32, f32, [f32; 2], [f32; 2], [[f32; 2]; 2]);
fn layout(model_y: bool, refresh: bool) -> Layout {
    match (model_y, refresh) {
        (false, false) => (0, 0.634, 0.890, [0.601, 0.696], [-1.074, 0.744], [[0.571, 0.677], [0.675, 0.692]]),
        (true, false) => (1, 0.724, 1.016, [0.621, 0.716], [-1.090, 0.836], [[0.605, 0.767], [0.709, 0.782]]),
        (false, true) => (2, 0.646, 0.926, [0.414, 0.690], [-1.074, 0.742], [[0.610, 0.678], [0.719, 0.692]]),
        (true, true) => (3, 0.717, 1.071, [0.446, 0.710], [-1.100, 0.821], [[0.714, 0.591], [0.807, 0.591]]),
    }
}

pub fn configure(data: &mut ModelData, (model_y, refresh): (bool, bool)) {
    let (design, front_y, rear_y, rear_x, repeater_zy, projectors) = layout(model_y, refresh);
    for m in &mut data.materials {
        let surface = match (m.role, m.name.as_str()) {
            (Role::Light, name) if !name.contains("Plastic") => Lamp::REFLECTOR,
            (Role::Glass, name) if name.contains("Light") => Lamp::GLASS,
            // The 3's stop lamp sits under the rear glass and lights it.
            (Role::Glass, name) if !model_y && name.contains("Skybox") => Lamp::WINDOW,
            // The Y embeds the side repeater in the camera housing. The
            // 3 has a separate lens on top of the same piece of trim.
            (Role::Trim, "Exterior" | "Trim") => Lamp::HOUSING,
            // Juniper's rear light shines down onto the recessed cover.
            (Role::Trim, "Cover") if design == 3 => Lamp::DIFFUSER,
            // Juniper's bumper strips carry the fog/reverse units.
            (_, "Reflector") if design == 3 => Lamp::REFLECTOR,
            _ => continue,
        };
        m.lamp = Lamp { surface, design, front_y, rear_y, rear_x, repeater_zy, projectors };
    }
}

/// A pair of short amber chevrons with a quiet dark keyline. Bake the
/// distance field once so even a non-MSAA canvas gets antialiased edges.
#[cfg(any(target_arch = "wasm32", feature = "native", test))]
const EDGE: usize = 64;
#[cfg(any(target_arch = "wasm32", feature = "native", test))]
fn chevrons() -> Vec<u8> {
    let mut texels = Vec::with_capacity(EDGE * EDGE * 4);
    for y in 0..EDGE {
        for x in 0..EDGE {
            let coord = |i: usize| (i as f32 + 0.5) / EDGE as f32 - 0.5;
            let p = Vec2::new(coord(x), coord(y).abs());
            let arm = Vec2::new(-0.205, 0.245);
            let distance = |tip| {
                let q = p - Vec2::new(tip, 0.);
                (q - arm * (q.dot(arm) / arm.length_squared()).clamp(0., 1.)).length()
            };
            let d = distance(0.27).min(distance(-0.052));
            let fill = ((0.087 - d) * 64.).clamp(0., 1.);
            let outline = ((0.137 - d) * 36.).clamp(0., 1.);
            let alpha = fill + (1. - fill) * (outline * 0.83 + 0.16 * (-60. * d * d).exp());
            let value = (64. + 191. * fill) as u8;
            texels.extend_from_slice(&[value, value, value, (alpha * 255.) as u8]);
        }
    }
    texels
}

#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub fn arrow(up: &crate::render::model::Uploader) -> crate::render::model::GpuModel {
    use crate::render::{glb::Part, material::{Alpha, MaterialParams}, model::GpuModel};
    let texture = super::traffic_mesh::mipped_texture(up, EDGE as u32, &chevrons(), wgpu::TextureFormat::Rgba8UnormSrgb);
    let quad = Part::from_arrays(
        &[[-0.5, -0.5, 0.], [0.5, -0.5, 0.], [-0.5, 0.5, 0.], [0.5, 0.5, 0.]],
        &[[0., 0., 1.]; 4], &[[0., 0.], [1., 0.], [0., 1.], [1., 1.]], &[0, 1, 2, 1, 3, 2],
    );
    let ink = MaterialParams { paint: true, base_texture: Some(0), alpha: Alpha::Blend, order: 25, ..super::traffic_mesh::unlit(true) };
    GpuModel::from_parts(up, &[(quad, ink)], Some(&texture))
}

/// Project the vehicle's own right axis into the camera plane. A left
/// signal on an oncoming car appears on the viewer's right. Scale in CSS
/// pixels, capped in metres so distant vehicles never get giant arrows.
pub fn arrow_pose(camera: &CameraRig, height: f32, track: &Track, side: f32) -> Option<Mat4> {
    let view = camera.view_matrix();
    let roof = Vec3::new(-track.y, track.height + 0.12, -track.x);
    let p = view.transform_point3(roof);
    if height < 1. || p.z >= -0.2 {
        return None;
    }
    let (sin, cos) = track.yaw.sin_cos();
    let axis = view.transform_vector3(Vec3::new(cos, 0., sin));
    let projected = (axis - p * (axis.z / p.z)).truncate();
    let direction = projected.try_normalize()? * side;
    let right = view.row(0).truncate();
    let up = view.row(1).truncate();
    let toward = view.row(2).truncate();
    let x = right * direction.x + up * direction.y;
    let y = toward.cross(x);
    let metres_per_pixel = -2. * p.z * (0.5 * camera.lens().fov_y()).tan() / height;
    let size = (24. * metres_per_pixel).clamp(0.18, 1.25);
    let offset = (0.32 * track.width * projected.length()).max(0.63 * size);
    // Lift both arrows together when looking across the car, so the
    // downward-pointing one stays clear of the roof.
    let center = roof + up * (0.70 * size + offset * direction.y.abs()) + x * offset;
    Some(Mat4::from_cols((x * size).extend(0.), (y * size).extend(0.), (toward * size).extend(0.), center.extend(1.)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn guides_land_on_both_sides_of_the_generic_car() {
        guides("car", &crate::render::glb::models::generic("car"), false, false);
    }

    #[test]
    #[ignore = "needs FSDVIZ_FIRMWARE_MODELS"]
    fn guides_land_on_both_sides_of_each_firmware_model() {
        for (name, model_y, refresh) in [
            ("model3", false, false), ("model3h", false, true), ("modely", true, false), ("modelyj", true, true),
        ] {
            let bytes = crate::render::glb::models::firmware(name);
            guides(name, &bytes, model_y, refresh);
            let data = crate::render::glb::parse(&bytes, true).unwrap();
            assert_eq!(detect(&data), Some((model_y, refresh)), "{name}");
        }
    }

    fn guides(name: &str, bytes: &[u8], model_y: bool, refresh: bool) {
        {
            let mut data = crate::render::glb::parse(bytes, true).unwrap();
            configure(&mut data, (model_y, refresh));
            // The generic car has bare lamps: no covers, no lit rear glass.
            let covers = name != "car";
            for surface in [Lamp::REFLECTOR, Lamp::GLASS, Lamp::HOUSING].into_iter().filter(|&s| covers || s != Lamp::GLASS) {
                assert!(data.parts.iter().any(|p| data.materials[p.material].lamp.surface == surface), "{name}");
            }
            assert!(data.materials.iter().filter(|m| m.paint).all(|m| m.lamp == Lamp::default()));
            let guide = data.materials.iter().find(|m| m.lamp.surface == Lamp::REFLECTOR).unwrap().lamp;
            if !refresh {
                // The matching silver line on the boot ends before the indicator.
                let seam = if model_y { 0.610 } else { 0.592 };
                assert!(guide.rear_x[0] > seam);
                assert!((guide.rear_x[1] - guide.rear_x[0] - 0.095).abs() < 0.001);
            }
            for side in [-1., 1.] {
                let near = |surface, test: &dyn Fn(f32, f32, f32) -> bool| {
                    data.parts.iter().filter(|p| data.materials[p.material].lamp.surface == surface)
                        .flat_map(|p| p.positions.chunks_exact(12))
                        .any(|v| {
                            let [x, y, z] = bytemuck::pod_read_unaligned::<[f32; 3]>(v);
                            test(x * side, y, z)
                        })
                };
                assert!(near(Lamp::REFLECTOR, &|x, y, z| {
                    (0.15..0.23).contains(&x) && y > 1.11 && z > 1.4
                }), "{name} high stop lamp {side}");
                // The 3's stop lamp glows on the rear glass just above it (scene.wgsl).
                assert_eq!(near(Lamp::WINDOW, &|x, y, z| {
                    x < 0.19 && (y - 1.148).abs() < 0.02 && z > 1.7
                }), covers && !model_y, "{name} rear glass {side}");
                for end in guide.rear_x {
                    assert!(near(Lamp::REFLECTOR, &|x, y, z| {
                        z > 2. && (x - end).abs() < 0.018 && (y - guide.rear_y).abs() < 0.015
                    }), "{name} rear {side} at {end}");
                }
                let optic = if model_y && refresh { Lamp::GLASS } else { Lamp::REFLECTOR };
                for [cx, cy] in guide.projectors {
                    assert!(near(optic, &|x, y, z| {
                        z < -1.8 && (x - cx).hypot(y - cy) < 0.025
                    }), "{name} low beam {side} at {cx}, {cy}");
                }
                if model_y && refresh {
                    assert!(near(Lamp::DIFFUSER, &|x, y, z| {
                        (0.0..0.25).contains(&x) && (0.98..1.05).contains(&y) && z > 2.2
                    }), "{name} rear diffuser {side}");
                }
                let [z0, y0] = guide.repeater_zy;
                assert!(near(Lamp::HOUSING, &|x, y, z| {
                    x > 0.86 && (z - z0).abs() < 0.034 && (y - y0).abs() < 0.01
                }), "{name} repeater {side}");
            }
        }
    }

    #[test]
    fn traffic_arrows_follow_the_vehicle_in_both_directions() {
        use crate::render::camera::View;
        let camera = CameraRig::new(View::Wide, 1.6);
        let mut track = Track {
            id: 1, kind: 1, x: 18., y: 0., yaw: 0., width: 2., height: 1.6, length: 4.5,
            vx: 0., vy: 0., alert: Default::default(), indicator: Some(Indicator::Left),
        };
        let pixels = chevrons();
        let alpha = |x, y| pixels[4 * (x + y * EDGE) + 3];
        assert_eq!(alpha(0, EDGE / 2), 0);
        assert_eq!(alpha(EDGE * 3 / 4, EDGE / 2), 255);
        assert!(pixels.chunks_exact(4).any(|p| (1..255).contains(&p[3])));
        let left = arrow_pose(&camera, 600., &track, -1.).unwrap();
        let right = arrow_pose(&camera, 600., &track, 1.).unwrap();
        assert!(left.x_axis.x < 0. && left.w_axis.x < 0.);
        assert!(right.x_axis.x > 0. && right.w_axis.x > 0.);
        track.yaw = std::f32::consts::PI;
        assert!(arrow_pose(&camera, 600., &track, -1.).unwrap().x_axis.x > 0.);
        track.x = -30.;
        assert!(arrow_pose(&camera, 600., &track, 1.).is_none());
    }

    #[test]
    fn pause_reveals_both_sides_and_off_clears_them() {
        for side in [Indicator::Left, Indicator::Right, Indicator::Both] {
            assert_eq!(active_lamps(Some((side, 0.0)), true), Some(side));
            assert_eq!(active_lamps(Some((side, 0.54)), true), None);
            assert_eq!(active_lamps(Some((side, 0.54)), false), Some(side));
            assert_eq!(active_lamps(Some((side, 0.78)), true), Some(side));
        }
        assert_eq!(active_lamps(None, false), None);
        assert_eq!(sides(Some(Indicator::Both)), [true, true]);
        assert_eq!(sides(Some(Indicator::Left)), [true, false]);
        assert_eq!(sides(Some(Indicator::Right)), [false, true]);
        assert_eq!(sides(None), [false, false]);
    }
}
