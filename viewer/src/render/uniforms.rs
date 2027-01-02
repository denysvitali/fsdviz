//! GPU-visible structs shared with scene.wgsl and model.wgsl. Pure (bytemuck),
//! so their layout is tested natively.
use crate::render::camera::CameraRig;
use crate::render::daylight::Daylight;
use crate::render::light::{linear, Lighting};
use crate::render::quality::Budget;
use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Vec3};
use std::f32::consts::PI;

/// `Frame` in scene.wgsl (group 0, binding 0).
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Pod, Zeroable)]
pub struct FrameUniform {
    pub view_proj: [[f32; 4]; 4],
    pub inv_view_proj: [[f32; 4]; 4],
    pub shadow: [[f32; 4]; 4],
    /// eye xyz, shadow viewport fraction (1 full, 0.5 compact, 0 off)
    pub camera: [f32; 4],
    /// unit vector toward the sun, tone mapping on (1) / off (0)
    pub to_sun: [f32; 4],
    /// sun colour × intensity, 1 / shadow map size
    pub sun: [f32; 4],
    /// hemisphere fill, sky side (irradiance / π), environment scale
    pub sky: [f32; 4],
    /// hemisphere fill, ground side (irradiance / π), indoor factor
    pub ground: [f32; 4],
    /// Distance haze colour, sRGB encoding (0 hardware, 1 exact, 2 software live).
    pub fog: [f32; 4],
    /// sky gradient at the horizon (+ valley) and zenith (0 replay, -1 live day, 1 live night, 2 Park)
    pub horizon: [f32; 4],
    pub zenith: [f32; 4],
    /// Pose east, north and heading, strength of the cloud shadows.
    pub clouds: [f32; 4],
    /// Real scenery: haze opening 0..1 (render/haze.rs), 3D map, hybrid imagery, darkness 0..1.
    pub scenery: [f32; 4],
    /// Recorded light (render/daylight.rs): toward the drawn sun, on (1).
    pub solar: [f32; 4],
    /// Toward the moon, illuminated share of its disk.
    pub moon: [f32; 4],
    /// Light scattered around the sun, headlight power.
    pub glow: [f32; 4],
    /// Ego front and rear Z, running and brake lights.
    pub beam: [f32; 4],
    /// cos/sin of the heading, replay seconds, ground draped (aerial).
    pub compass: [f32; 4],
    /// Unlit palettes relative to midday (1 without recorded light).
    pub tint: [f32; 4],
    /// Street light (layers/lamps.rs): scene x, z, 1 to field u and v,
    /// with the lamps' power and the field's span in metres.
    pub street: [[f32; 4]; 2],
    /// Toward the built-up area (scene x, z) and its size 0..1.
    pub city: [f32; 4],
    /// Raised ground (layers/hillside.rs): scene x, z, 1 to field u and v,
    /// with its strength and how far it eased over from the field before.
    pub hills: [[f32; 4]; 2],
    /// Ground sunk below our own bridges (layers/bridges/hollow.rs): the
    /// same, with its strength and how far the second field counts.
    pub hollow: [[f32; 4]; 2],
    /// The slope of our road (`Grade` in lift.rs): the same, with the heights
    /// at the car and of the lowest and highest place in metres.
    pub grade: [[f32; 4]; 3],
    /// The map's shadows (render/world.rs): from the scene, bent to its slope,
    /// to a near and a far square, then their texels in metres and by how much
    /// the map brightens the picture. All zero without a map.
    pub world: [[f32; 4]; 9],
    /// Cloud cover, wet streets, snow on the ground (0..1), haze per metre
    /// (analysis/weather.rs).
    pub weather: [f32; 4],
    /// Rain, snow (0..1), metres a second we drive into it, seconds.
    pub fall: [f32; 4],
}

/// The recording car as a light source.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Headlamps {
    pub front: f32,
    pub rear: f32,
    /// `ui::lights` bits 0–5 plus `Instance::REVERSE` (0x40) and `Instance::BRAKE` (0x80).
    pub mask: u8,
}

fn v4(v: Vec3, w: f32) -> [f32; 4] {
    [v.x, v.y, v.z, w]
}

impl FrameUniform {
    #[cfg(test)]
    pub fn live(camera: &CameraRig, night: bool, budget: &Budget, encode_srgb: bool) -> Self {
        Self::display(camera, &Lighting::live(night), night, budget, encode_srgb)
    }

    /// The live look under `light`.
    pub fn display(camera: &CameraRig, light: &Lighting, night: bool, budget: &Budget, encode_srgb: bool) -> Self {
        let mut frame = Self::new(camera, light, budget, encode_srgb);
        frame.zenith[3] = if night { 1. } else { -1. };
        frame
    }

    /// `encode_srgb`: the target stores raw values (see Gpu::encode_srgb).
    pub fn new(camera: &CameraRig, light: &Lighting, budget: &Budget, encode_srgb: bool) -> FrameUniform {
        let view_proj = camera.view_projection();
        let shadows = budget.shadow_map > 0;
        FrameUniform {
            view_proj: view_proj.to_cols_array_2d(),
            inv_view_proj: view_proj.inverse().to_cols_array_2d(),
            shadow: if shadows { light.shadow_matrix() } else { Mat4::IDENTITY }.to_cols_array_2d(),
            camera: v4(camera.eye(), if shadows { 1.0 } else { 0.0 }),
            to_sun: v4(light.to_sun(), if budget.tone_map { 1.0 } else { 0.0 }),
            sun: v4(light.sun_color * light.sun_intensity, 1.0 / budget.shadow_map.max(1) as f32),
            sky: v4(light.sky * light.fill_intensity / PI, light.environment),
            ground: v4(light.ground * light.fill_intensity / PI, light.indoor),
            fog: v4(light.haze, if encode_srgb { 1.0 } else { 0.0 }),
            horizon: v4(light.horizon, light.valley),
            zenith: v4(light.zenith, 0.0),
            // Shadows are Full only, and so are the clouds that mask them.
            clouds: if shadows { light.clouds } else { [0.0; 4] },
            scenery: [0.0; 4],
            solar: [0.0; 4],
            moon: [0.0; 4],
            glow: [0.0; 4],
            beam: [0.0; 4],
            compass: [0.0; 4],
            tint: [1.0; 4],
            street: [[0.0; 4]; 2],
            city: [0.0; 4],
            hills: [[0.0; 4]; 2],
            hollow: [[0.0; 4]; 2],
            grade: [[0.0; 4]; 3],
            world: [[0.0; 4]; 9],
            weather: [0.0; 4],
            fall: [0.0; 4],
        }
    }

    /// `new` under the light of a real time of day. `live` keeps the car
    /// camera's materials.
    pub fn recorded(camera: &CameraRig, day: &Daylight, lamps: Headlamps, time: f64, live: bool, budget: &Budget, encode_srgb: bool) -> Self {
        let on = |b: bool| f32::from(u8::from(b));
        let (sin, cos) = day.heading.sin_cos();
        let mut frame = Self::new(camera, &day.lighting, budget, encode_srgb);
        frame.zenith[3] = if live { -1. } else { 0. };
        frame.scenery[3] = day.night;
        frame.solar = v4(day.sun, 1.);
        frame.moon = v4(day.moon, day.phase);
        let any = lamps.mask != 0;
        let braking = lamps.mask & Instance::BRAKE != 0;
        frame.glow = v4(day.glow, day.lamps * on(any));
        frame.beam = [lamps.front, lamps.rear, f32::from(lamps.mask & !Instance::BRAKE), on(braking)];
        // An f32 clock would step visibly after a few hours.
        frame.compass = [cos, sin, (time % 4096.) as f32, 0.];
        frame.tint = v4(day.tint, 1.);
        frame
    }

    /// The light goes from the sky's to that of a tunnel's lamps.
    pub fn enclose(&mut self, share: f32) {
        if share <= 0. { return; }
        let toward = |v: &mut [f32; 4], to: [f32; 3]| for (v, to) in v.iter_mut().zip(to) { *v += (to - *v) * share; };
        toward(&mut self.sun, [0.; 3]);
        toward(&mut self.glow, [0.; 3]);
        toward(&mut self.sky, [0.52, 0.49, 0.43]);
        toward(&mut self.ground, [0.34, 0.32, 0.28]);
        toward(&mut self.fog, [0.045, 0.042, 0.037]);
        toward(&mut self.horizon, [0.10, 0.095, 0.085]);
        toward(&mut self.zenith, [0.20, 0.19, 0.17]);
        self.sky[3] *= 1. - 0.8 * share;
        self.clouds[3] *= 1. - share;
        for v in self.weather[1..].iter_mut().chain(&mut self.fall[..2]) { *v *= 1. - share; }
        self.city[3] = share;
    }

    /// Use the existing indoor haze on the open scan floor. A garage has
    /// no sun shadows, and its lamps work the same at noon and midnight.
    pub fn parking_light(&mut self) {
        self.enclose(1.);
        self.fog[..3].copy_from_slice(&[0.057, 0.063, 0.074]);
        self.zenith[..3].copy_from_slice(&[0.12, 0.13, 0.15]);
        self.camera[3] = 0.;
        self.ground[3] = 1.;
        self.tint[..3].fill(1.);
    }

    /// Without what changes on every frame of a drive but hardly shows on
    /// the car, so the cached body image survives, on the slope below it.
    pub fn for_body(mut self, grade: [[f32; 4]; 3]) -> Self {
        if self.clouds[3] == 0. { self.clouds = [0.; 4]; }
        self.solar = [0., 0., 0., self.solar[3]];
        self.moon = [0.; 4];
        self.beam[3] = 0.;
        self.compass = [0.; 4];
        self.street = [[0.; 4]; 2];
        self.city = [0.; 4];
        self.hills = [[0.; 4]; 2];
        self.hollow = [[0.; 4]; 2];
        self.grade = grade;
        self.world = [[0.; 4]; 9];
        self.weather = [0.; 4];
        self.fall = [0.; 4];
        self
    }
}

/// What a road user's colour is on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Palette {
    Vehicle,
    Clothing,
    Animal,
}

impl Palette {
    pub const fn colors(self) -> &'static [u32] {
        match self {
            // As on the road: mostly white, black, grey and silver.
            Palette::Vehicle => &[
                0xd4d8dc, 0x17191c, 0x6b6f75, 0xb4b8bc, 0x2e3135, 0x9daab2,
                0x8b8f94, 0x1c2b45, 0x202226, 0xe2e1dd, 0x5a1418, 0x9da1a5,
            ],
            Palette::Clothing => &[0x2a3242, 0x3c3f42, 0x5b5a4a, 0x8a7a66, 0x6a3b36, 0x9a9b98, 0x4d5b6b, 0xc9c2b4, 0x232426],
            Palette::Animal => &[0x6b4a30, 0x2a221c, 0xb08d62, 0xd2c3a8, 0x7d7469],
        }
    }
}

/// `Instance` in model.wgsl (group 2): model matrix columns and a paint
/// colour (alpha 0 = keep the material's own).
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Pod, Zeroable)]
pub struct Instance {
    pub model: [[f32; 4]; 4],
    /// Linear paint, zero alpha to use the material. A fraction is an
    /// opacity: live roadside strips change scans with it, and a replay
    /// fades models in and out ([`Instance::faded`]).
    pub tint: [f32; 4],
    /// Unorm8x4. Vehicles use left, right, running and rear lights.
    /// The ego car sets [`Instance::BRAKE`] and [`Instance::REVERSE`] bits.
    /// The first channel selects the directional lens on signals and
    /// enables blending with estimated lines on the surface paint tile.
    /// Speed signs carry up to three digits and their count.
    pub lamps: [u8; 4],
    /// The other joints of this copy ([`Instance::of_joints`]).
    pub joints_after: u32,
    /// Half the width and length of a vehicle's shade on the road, whose
    /// quad and texture all share. Zero for a quad with a size of its own.
    pub reach: [f32; 2],
}

impl Instance {
    pub const SIZE: u64 = std::mem::size_of::<Instance>() as u64;

    pub fn new(model: Mat4) -> Instance {
        Instance { model: model.to_cols_array_2d(), tint: [0.0; 4], lamps: [0; 4], joints_after: 0, reach: [0.; 2] }
    }

    /// One of a model that moves in `count` joints. A copy of it has an
    /// instance for each, in order.
    pub fn of_joints(self, count: usize) -> Instance {
        Instance { joints_after: count as u32 - 1, ..self }
    }

    /// Rear lamp bits in `lamps[3]`. BRAKE alone reads above 0.5 in the
    /// shaders, REVERSE alone below it.
    pub const BRAKE: u8 = 0x80;
    pub const REVERSE: u8 = 0x40;

    pub fn with_lamps(mut self, [left, right]: [bool; 2], lights: bool, braking: bool) -> Self {
        let on = |b: bool| if b { 255 } else { 0 };
        self.lamps = [on(left), on(right), on(lights), if braking { Self::BRAKE } else { 0 }];
        self
    }

    pub fn with_reverse(mut self, reversing: bool) -> Self {
        self.lamps[3] = (self.lamps[3] & !Self::REVERSE) | if reversing { Self::REVERSE } else { 0 };
        self
    }

    /// Sets the ego car's exterior light circuit bits (`ui::lights`, bits 0–5)
    /// in `lamps[3]`, leaving `BRAKE` and `REVERSE` untouched.
    pub fn with_lights(mut self, lights: u8) -> Self {
        let mask = crate::ui::lights::MASK;
        self.lamps[3] = (self.lamps[3] & !mask) | (lights & mask);
        self
    }

    /// A tracked object (x forward, y left, yaw clockwise as in UISV) drawn
    /// with a model whose bounds are `min..max`, scaled to the box like
    /// scene.ts: centred on X/Z, standing on the ground.
    pub fn track(x: f32, y: f32, yaw: f32, size: Vec3, min: Vec3, max: Vec3) -> Instance {
        let extent = (max - min).max(Vec3::splat(1e-3));
        let centre = Vec3::new((min.x + max.x) * 0.5, min.y, (min.z + max.z) * 0.5);
        let model = Mat4::from_translation(Vec3::new(-y, 0.012, -x))
            * Mat4::from_rotation_y(-yaw)
            * Mat4::from_scale(size / extent)
            * Mat4::from_translation(-centre);
        Instance::new(model)
    }

    /// An illustrative colour that a track keeps by its ID.
    pub fn with_track_finish(self, palette: Palette, id: u16) -> Instance {
        let colors = palette.colors();
        self.with_tint(colors[usize::from(id) % colors.len()])
    }

    pub fn with_tint(mut self, hex: u32) -> Instance {
        self.tint = v4(linear(hex), 1.0);
        self
    }

    /// The copy at this opacity. Opaque materials blend it as one
    /// silhouette, and its shadow fades at the same rate.
    pub fn faded(mut self, opacity: f32) -> Instance {
        if opacity < 1. { self.tint[3] = opacity.max(1e-3); }
        self
    }

    pub fn fading(&self) -> bool {
        self.tint[3] > 0. && self.tint[3] < 1.
    }

    /// Where the model's origin lands (for sorting transparent draws).
    pub fn position(&self) -> Vec3 {
        Vec3::from_slice(&self.model[3][..3])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::render::camera::View;
    use crate::render::quality::Quality;

    #[test]
    fn layouts_match_the_shader_inputs() {
        assert_eq!(std::mem::size_of::<FrameUniform>(), 3 * 64 + 37 * 16);
        assert_eq!(std::mem::offset_of!(FrameUniform, scenery), 3 * 64 + 9 * 16);
        assert_eq!(std::mem::offset_of!(FrameUniform, tint), 3 * 64 + 15 * 16);
        assert_eq!(Instance::SIZE, 96);
        assert_eq!(std::mem::offset_of!(Instance, lamps), 80);
        let car = Instance::new(Mat4::IDENTITY);
        assert_eq!(car.with_lamps([true, false], true, false).lamps, [255, 0, 255, 0]);
        assert_eq!(car.with_lamps([false, true], false, true).lamps, [0, 255, 0, 0x80]);
        assert_eq!(car.with_lamps([false; 2], false, true).with_reverse(true).lamps, [0, 0, 0, 0xc0]);
        assert_eq!(car.with_lamps([false; 2], false, true).with_reverse(true).with_reverse(false).lamps[3], 0x80);
        assert_eq!(car.with_lamps([false; 2], false, true).with_lights(0x3f).with_reverse(true).lamps[3], 0xff);
        assert_eq!(car.with_lamps([false; 2], false, false).with_lights(0x30).lamps[3], 0x30);
    }

    #[test]
    fn frame_toggles_follow_quality() {
        let rig = CameraRig::new(View::Wide, 1.6);
        let light = Lighting::daylight(0.0, false);
        let fast = FrameUniform::new(&rig, &light, &Quality::Fast.budget(), true);
        let full = FrameUniform::new(&rig, &light, &Quality::Full.budget(), false);
        assert_eq!((fast.fog[3], full.fog[3]), (1.0, 0.0));
        assert_eq!((fast.camera[3], fast.to_sun[3]), (0.0, 0.0));
        assert_eq!((full.camera[3], full.to_sun[3]), (1.0, 1.0));
        assert_eq!(full.sun[3], 1.0 / 2048.0);
        // The renderer opens the haze only where real scenery is drawn.
        assert_eq!((fast.scenery, full.scenery), ([0.0; 4], [0.0; 4]));
    }

    #[test]
    fn parking_light_preserves_the_camera_and_lamps_but_suppresses_sun_shadows() {
        let rig = CameraRig::new(View::Follow, 1.);
        let mut frame = FrameUniform::live(&rig, false, &Quality::Full.budget(), false);
        frame.glow[3] = 0.8;
        let before = frame;
        frame.parking_light();
        assert_eq!(frame.view_proj, before.view_proj);
        assert_eq!(frame.glow[3], 0.8);
        assert_eq!(frame.sun[..3], [0.; 3]);
        assert_eq!((frame.camera[3], frame.ground[3]), (0., 1.));
    }

    #[test]
    fn recorded_light_only_adds_to_the_display_frame() {
        let camera = CameraRig::new(View::Follow, 1.);
        let budget = Quality::Full.budget();
        let display = FrameUniform::live(&camera, false, &budget, true);
        assert_eq!((display.solar, display.glow, display.tint), ([0.; 4], [0.; 4], [1.; 4]));
        let sky = crate::analysis::celestial::sky(1_797_811_200_000., 0.82, 0.15);
        let day = Daylight::new(&sky, 1.);
        let mask = crate::ui::lights::DEFAULT | Instance::BRAKE;
        let lamps = Headlamps { front: -2.4, rear: 2.3, mask };
        let night = FrameUniform::recorded(&camera, &day, lamps, 5000., true, &budget, true);
        assert_eq!((night.view_proj, night.fog[3], night.zenith[3]), (display.view_proj, 1., -1.));
        assert_eq!((night.scenery[3], night.solar[3], night.glow[3]), (1., 1., 1.));
        assert_eq!(night.beam, [-2.4, 2.3, f32::from(crate::ui::lights::DEFAULT), 1.]);
        assert_eq!(night.compass[2], 904.);
        // The drive's clock and compass never invalidate the body cache.
        let next = Daylight { heading: 1.01, sun: Vec3::X, ..day };
        let mut next = FrameUniform::recorded(&camera, &next, lamps, 5000.1, true, &budget, true);
        next.clouds = [12., -3., 1.01, 0.];
        assert_ne!(night, next);
        let level = [[0.; 4]; 3];
        assert_eq!(night.for_body(level), next.for_body(level));
        let dark = Headlamps { mask: 0, ..lamps };
        assert_eq!(FrameUniform::recorded(&camera, &day, dark, 0., true, &budget, true).glow[3], 0.);
    }

    #[test]
    fn night_does_not_change_the_camera_or_colour_encoding() {
        let camera = CameraRig::new(View::Follow, 1.);
        let day = FrameUniform::live(&camera, false, &Quality::Full.budget(), true);
        let night = FrameUniform::live(&camera, true, &Quality::Full.budget(), true);
        assert_eq!((day.zenith[3], night.zenith[3]), (-1., 1.));
        assert_eq!(day.shadow, night.shadow);
        assert_eq!(day.shadow, Lighting::live(false).shadow_matrix().to_cols_array_2d());
        assert!(night.sun[0] < day.sun[0] && night.fog[0] < day.fog[0]);
        assert_eq!(night.fog[3], day.fog[3]);
        assert_eq!(night.view_proj, day.view_proj);
    }

    #[test]
    fn track_instances_fit_the_box() {
        // A model 2 m wide, 1.5 m tall, 4 m long, offset from the origin.
        let (min, max) = (Vec3::new(-0.5, 0.2, 1.0), Vec3::new(1.5, 1.7, 5.0));
        let size = Vec3::new(1.9, 1.5, 4.8);
        let i = Instance::track(20.0, 3.5, 0.0, size, min, max);
        let m = Mat4::from_cols_array_2d(&i.model);
        let lo = m.transform_point3(min);
        let hi = m.transform_point3(max);
        assert!(((hi - lo).abs() - size).length() < 1e-4, "{:?}", hi - lo);
        assert!((lo.y.min(hi.y) - 0.012).abs() < 1e-5);
        // Track 20 m ahead, 3.5 m left → centred on scene (-3.5, -20).
        let c = (lo + hi) * 0.5;
        assert!((c.x + 3.5).abs() < 1e-4 && (c.z + 20.0).abs() < 1e-4);
        // A quarter turn clockwise points the nose (-Z) to the right (+X).
        let turned = Mat4::from_cols_array_2d(&Instance::track(0.0, 0.0, std::f32::consts::FRAC_PI_2, size, min, max).model);
        let nose = turned.transform_vector3(Vec3::NEG_Z);
        assert!(nose.x > 0.0 && nose.z.abs() < 1e-4);
    }
}
