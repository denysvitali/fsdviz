//! How high our road climbs, and where the ground doesn't lie as high as it, in
//! three small textures of the frame's bind group. Every vertex shader asks for
//! the climb on the way to the screen (scene.wgsl `project`, [`Grade`]), and
//! can ask for the rest (`lift_at`). Road and hills have their heights before
//! and after the last change, from layers/hillside_gpu.rs. The third is the
//! depth of the land below our own bridges (bridges/hollow.rs).
use crate::analysis::geo::GeoFrame;
use crate::render::camera::Frustum;
use crate::render::layers::bridges::{hollow::{self, Hollow}, Overpasses};
use crate::render::layers::hillside::{roads::{FINE, SPACING}, Hillside, SIZE};
use crate::render::gpu::{layout_entry, linear, texture_2d, SAMPLER, TEXTURE};
use glam::{Mat4, Vec2, Vec3};
use std::rc::Rc;

/// Heights along an edge of the field of our road's slope.
pub const FIELD: usize = FINE;

pub struct Lift {
    texture: wgpu::Texture,
    pub(super) view: wgpu::TextureView,
    pub(super) sampler: wgpu::Sampler,
    /// `FrameUniform::hills`: all zero is flat.
    pub placement: [[f32; 4]; 2],
    bed: wgpu::Texture,
    pub(super) bed_view: wgpu::TextureView,
    /// `FrameUniform::hollow`, as above: its strength and `Overpasses::turned`.
    pub hollow: [[f32; 4]; 2],
    /// What `bed` shows.
    sunk: Option<Rc<Hollow>>,
    pub grade: Grade,
}

/// The slope of our road around the car. The scene itself is flat along it: this
/// only bends what is drawn. What finds out on the CPU where something shows on
/// the screen has to ask too.
pub struct Grade {
    texture: wgpu::Texture,
    view: wgpu::TextureView,
    /// Before and after the last change, as the texture has them.
    fields: [Rc<Vec<f32>>; 2],
    /// The lowest and the highest of each.
    reach: [f32; 2],
    /// What was written from the map (render/world.rs).
    draped: Option<(u64, u64)>,
    /// `FrameUniform::grade`: all zero is level.
    pub rows: [[f32; 4]; 3],
}

impl Grade {
    /// Metres of the field across, from the middle of a texel to the next.
    const SPAN: f32 = FINE as f32 * SPACING;

    pub fn write(&mut self, queue: &wgpu::Queue, hills: &Hillside) {
        self.draped = None;
        self.upload(queue, hills.climb.clone());
    }

    fn upload(&mut self, queue: &wgpu::Queue, fields: [Rc<Vec<f32>>; 2]) {
        self.fields = fields;
        let at = |field: &[f32], i: usize| half(field.get(i).copied().unwrap_or(0.));
        let texels: Vec<[u16; 2]> = (0..FINE * FINE).map(|i| [at(&self.fields[0], i), at(&self.fields[1], i)]).collect();
        crate::render::texture::write_pixels(queue, &self.texture, bytemuck::cast_slice(&texels));
        self.reach = self.fields.iter().flat_map(|f| f.iter()).fold([0.; 2], |[lo, hi], &v| [v.min(lo), v.max(hi)]);
    }

    /// Where the fields lie now, how far over to the second and how much of
    /// them counts.
    pub fn place(&mut self, hills: &Hillside, geo: &GeoFrame, strength: f32) {
        self.rows = [[0.; 4]; 3];
        if strength <= 0. || self.fields.iter().all(|f| f.is_empty()) { return; }
        let inv = geo.enu_to_scene(hills.anchor).inverse();
        for (i, w) in [(0, strength), (1, hills.eased)] {
            self.rows[i] = [inv.x_axis[i] / Self::SPAN, inv.z_axis[i] / Self::SPAN, inv.w_axis[i] / Self::SPAN + 0.5, w];
        }
        let car = self.above(Vec2::ZERO);
        let [low, high] = self.reach.map(|v| (v - car) * strength);
        self.rows[2] = [car, low, high, 0.];
    }

    /// The heights of the map instead of a guess: `of` names them.
    pub fn drape(&mut self, queue: &wgpu::Queue, of: (u64, u64), heights: &[f32]) {
        if self.draped == Some(of) { return; }
        let field = Rc::new(heights.to_vec());
        self.upload(queue, [field.clone(), field]);
        self.draped = Some(of);
    }

    /// Whether the map's heights went where the hills had theirs.
    pub fn draped(&self) -> bool {
        self.draped.is_some()
    }

    /// Lays the map's heights, `span` metres about the origin of `inverse`,
    /// which takes the scene there.
    pub fn lie(&mut self, inverse: Mat4, span: f32) {
        self.rows = [[0.; 4]; 3];
        for (i, w) in [(0, 1.), (1, 0.)] {
            self.rows[i] = [inverse.x_axis[i] / span, inverse.z_axis[i] / span, inverse.w_axis[i] / span + 0.5, w];
        }
        let car = self.above(Vec2::ZERO);
        let [low, high] = self.reach.map(|v| v - car);
        self.rows[2] = [car, low, high, 0.];
    }

    /// The height of the field at the car.
    pub fn under(&self) -> f32 {
        self.rows[2][0]
    }

    pub fn level(&mut self) {
        self.rows = [[0.; 4]; 3];
    }

    pub fn shows(&self) -> bool {
        self.rows[0][3] > 0.
    }

    fn above(&self, p: Vec2) -> f32 {
        let [u, v] = [0, 1].map(|i| ((self.rows[i][0] * p.x + self.rows[i][1] * p.y + self.rows[i][2]) * FINE as f32 - 0.5).clamp(0., (FINE - 1) as f32 - 1e-3));
        let at = |k: usize| Self::sample(&self.fields[k], Vec2::new(u, v));
        // Most of the time only one of them shows.
        match self.rows[1][3] {
            0. => at(0),
            1. => at(1),
            turned => { let before = at(0); before + (at(1) - before) * turned }
        }
    }

    /// Between the values of a field, by column and row.
    pub fn sample(field: &[f32], at: Vec2) -> f32 {
        if field.is_empty() { return 0.; }
        let [x, y] = at.to_array().map(|v| v.clamp(0., (FINE - 1) as f32 - 1e-3));
        let (i, fx, fy) = (y as usize * FINE + x as usize, x.fract(), y.fract());
        let row = |i: usize| field[i] + (field[i + 1] - field[i]) * fx;
        row(i) + (row(i + FINE) - row(i)) * fy
    }

    /// Metres our road lies higher at a scene (x, z) than at the car: `grade_at`
    /// in scene.wgsl.
    pub fn at(&self, p: Vec2) -> f32 {
        if self.shows() { (self.above(p) - self.rows[2][0]) * self.rows[0][3] } else { 0. }
    }

    /// Where a place in the scene is drawn.
    pub fn bend(&self, p: Vec3) -> Vec3 {
        p + Vec3::Y * self.at(Vec2::new(p.x, p.z))
    }

    /// Whether a ball in the scene can show once it is bent. Most that don't
    /// are off the screen at any height the road has.
    pub fn sees(&self, screen: &Frustum, centre: Vec3, radius: f32) -> bool {
        let [low, high] = self.reach();
        let any = centre + Vec3::Y * ((low + high) / 2.);
        screen.visible(any, radius + (high - low) / 2.) && (!self.shows() || screen.visible(self.bend(centre), radius))
    }

    /// The lowest and the highest anything is drawn above its place.
    pub fn reach(&self) -> [f32; 2] {
        [self.rows[2][1], self.rows[2][2]]
    }

    /// The rows for the cached image of the car, on the slope below it. In small
    /// steps, so that it lasts.
    pub fn tilt(&self) -> [[f32; 4]; 3] {
        let step = |v: f32| (v * 256.).round() / 256.;
        let [left, right] = [-self.at(-Vec2::X * 2.), self.at(Vec2::X * 2.)].map(|v| v / 2.);
        // The wheels of one side may stand beside a wall, never on it, and no
        // road leans more.
        let side = if (left - right).abs() < 0.1 { (left + right) / 2. } else if left.abs() < right.abs() { left } else { right };
        [[0.; 4], [0.; 4], [0., step(side.clamp(-0.12, 0.12)), step((self.at(Vec2::Y * 2.) - self.at(-Vec2::Y * 2.)) / 4.), 0.]]
    }

    /// The same as a matrix.
    pub fn tilted([_, _, [_, x, z, _]]: [[f32; 4]; 3]) -> Mat4 {
        let mut tilt = Mat4::IDENTITY;
        (tilt.x_axis.y, tilt.z_axis.y) = (x, z);
        tilt
    }
}

/// Half floats filter everywhere, full ones don't. Metres, a few hundred at most.
pub(super) fn half(v: f32) -> u16 {
    if v.is_nan() { return 0; }
    let (sign, bits) = (v.is_sign_negative(), v.abs().to_bits());
    // Below the smallest normal half nothing shows.
    match ((bits >> 13) as i32 - (112 << 10)).max(0) as u16 {
        0 => 0,
        h => h | u16::from(sign) << 15,
    }
}

impl Lift {
    pub fn new(device: &wgpu::Device) -> Self {
        let usage = wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST;
        let field = |label, side: usize| device.create_texture(&texture_2d(label, [side as u32; 2], wgpu::TextureFormat::Rg16Float, usage));
        let texture = field("raised ground", SIZE);
        let bed = field("sunken ground", hollow::SIZE);
        let climb = field("slope of our road", FINE);
        Self {
            grade: Grade { view: climb.create_view(&Default::default()), texture: climb, fields: Default::default(), reach: [0.; 2], draped: None, rows: [[0.; 4]; 3] },
            bed_view: bed.create_view(&Default::default()),
            bed,
            hollow: [[0.; 4]; 2],
            sunk: None,
            view: texture.create_view(&Default::default()),
            sampler: device.create_sampler(&linear("raised ground")),
            texture,
            placement: [[0.; 4]; 2],
        }
    }

    /// Both fields, `SIZE`² metres each. Empty is flat.
    pub fn write(&self, queue: &wgpu::Queue, before: &[f32], after: &[f32]) {
        let at = |field: &[f32], i: usize| half(field.get(i).copied().unwrap_or(0.));
        let texels: Vec<[u16; 2]> = (0..SIZE * SIZE).map(|i| [at(before, i), at(after, i)]).collect();
        crate::render::texture::write_pixels(queue, &self.texture, bytemuck::cast_slice(&texels));
    }

    /// Sinks the ground below our own bridges, as far as the map shows.
    pub fn sink(&mut self, queue: &wgpu::Queue, over: &Overpasses, geo: &GeoFrame, strength: f32) {
        self.hollow = [[0.; 4]; 2];
        let Some(hollow) = over.works.hollow.as_ref().filter(|_| strength > 0.) else { return };
        if !self.sunk.as_ref().is_some_and(|s| Rc::ptr_eq(s, hollow)) {
            let [before, after] = hollow.depths();
            let texels: Vec<[u16; 2]> = before.iter().zip(after).map(|d| [half(*d.0), half(*d.1)]).collect();
            crate::render::texture::write_pixels(queue, &self.bed, bytemuck::cast_slice(&texels));
            self.sunk = Some(hollow.clone());
        }
        let inv = geo.enu_to_scene(over.anchor).inverse();
        self.hollow = [(0, strength), (1, over.turned)].map(|(i, w)| [inv.x_axis[i] / hollow::SPAN, inv.z_axis[i] / hollow::SPAN, (inv.w_axis[i] - hollow.middle()[i]) / hollow::SPAN + 0.5, w]);
    }

    /// The land sunk below our bridges, while it shows.
    pub fn bed(&self) -> Option<&Rc<Hollow>> {
        self.sunk.as_ref().filter(|_| self.hollow[0][3] > 0.)
    }

    /// The land sunk below our bridges and a scene (x, z) in its metres.
    fn below(&self, p: Vec2) -> Option<(&Hollow, Vec2)> {
        let [u, v] = self.hollow;
        let hollow = self.sunk.as_ref().filter(|_| u[3] > 0.)?;
        Some((hollow, Vec2::from([u, v].map(|m| (m[0] * p.x + m[1] * p.y + m[2] - 0.5) * hollow::SPAN)) + hollow.middle()))
    }

    /// How far below our road the ground lies at a scene (x, z).
    pub fn depth(&self, p: Vec2) -> f32 {
        self.below(p).map_or(0., |(hollow, at)| hollow.at(at, self.hollow[1][3]) * self.hollow[0][3])
    }

    /// Whether one of our bridges carries what is there, or within a reach.
    pub fn bridged(&self, p: Vec2, reach: f32) -> bool {
        self.below(p).is_some_and(|(hollow, at)| hollow.carries(at, reach, self.hollow[1][3]))
    }

    /// The same, now or elsewhere on our way.
    pub fn spanned(&self, p: Vec2, reach: f32) -> bool {
        self.below(p).is_some_and(|(hollow, at)| hollow.carries(at, reach, 1.))
    }

    /// Whether the ground is sunk anywhere in a quad of the scene.
    pub fn sinks(&self, corners: &[[f32; 2]; 4]) -> bool {
        let Some((hollow, _)) = self.below(Vec2::ZERO) else { return false };
        let at = corners.map(|p| self.below(p.into()).map_or(Vec2::ZERO, |b| b.1));
        hollow.sinks(at.into_iter().reduce(Vec2::min).unwrap(), at.into_iter().reduce(Vec2::max).unwrap())
    }

    pub(super) fn entries(&self) -> [wgpu::BindGroupEntry<'_>; 4] {
        [
            wgpu::BindGroupEntry { binding: 7, resource: wgpu::BindingResource::TextureView(&self.view) },
            wgpu::BindGroupEntry { binding: 8, resource: wgpu::BindingResource::Sampler(&self.sampler) },
            wgpu::BindGroupEntry { binding: 9, resource: wgpu::BindingResource::TextureView(&self.bed_view) },
            wgpu::BindGroupEntry { binding: 12, resource: wgpu::BindingResource::TextureView(&self.grade.view) },
        ]
    }

    /// For the frame and the shadow pass. The flat ground ends where it sinks,
    /// pixel by pixel.
    pub(super) fn layout() -> [wgpu::BindGroupLayoutEntry; 4] {
        [
            layout_entry(7, wgpu::ShaderStages::VERTEX, TEXTURE),
            layout_entry(8, wgpu::ShaderStages::VERTEX_FRAGMENT, SAMPLER),
            layout_entry(9, wgpu::ShaderStages::VERTEX_FRAGMENT, TEXTURE),
            layout_entry(12, wgpu::ShaderStages::VERTEX_FRAGMENT, TEXTURE),
        ]
    }
}

#[test]
fn halves_keep_centimetres() {
    let back = |h: u16| if h == 0 { 0. } else { f32::from_bits(u32::from(h & 0x8000) << 16 | (u32::from(h & 0x7fff) + (112 << 10)) << 13) };
    for v in [0., 0.05, 0.4, 1., 3.3, 6.52, 19.99, -0.05, -3.3, -19.99] {
        assert!((back(half(v)) - v).abs() < 0.02, "{v}");
    }
    // The sign bit of minus zero would read as two metres.
    assert_eq!([1., -1., -0., f32::NAN].map(half), [0x3c00, 0xbc00, 0, 0]);
}
