//! Street light after dark: what the lamps and shop windows around a place
//! throw on ground, walls and trees, baked into one small picture that every
//! shader looks up once (`street_lamps` in common.wgsl).
use crate::view::Pose;
use glam::{Mat4, Vec2, Vec3, Vec3Swizzles, Vec4};
use wgpu::*;

/// Texels of the picture, and the metres it spans.
const SIZE: usize = 256;
const SPAN: f32 = 384.;
const STEP: f32 = SPAN / SIZE as f32;
/// It is baked anew this far from its middle.
const LEASH: f32 = 28.;
/// Lights this far from the middle may still matter.
pub const REACH: f32 = SPAN / 2. + 24.;
/// Metres up and down that its heights reach, as in common.wgsl.
const HIGH: f32 = 64.;
/// Lights kept, nearest first, and the texels one frame may work on: well
/// under a millisecond on a phone.
const LIMIT: usize = 900;
const AT_ONCE: usize = 40_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// On a mast at the kerb or a wire: its optics spread along the street.
    Street,
    /// On a wall, which keeps its back dark.
    Wall,
    /// All around.
    Lantern,
    /// Below the ceiling of a tunnel.
    Tunnel,
    /// A few metres of shop window.
    Shop,
}

/// Something that shines, about a place.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Light {
    /// Its lens, and how high that is above the ground.
    pub at: Vec3,
    pub high: f32,
    /// Away from the wall or toward the street, x east and z south.
    pub toward: Vec2,
    pub kind: Kind,
}

impl Light {
    fn moved(self, by: &Mat4) -> Self {
        Self { at: by.transform_point3(self.at), toward: by.transform_vector3(Vec3::new(self.toward.x, 0., self.toward.y)).xz(), ..self }
    }

    /// Adds light, light × height and light × direction to each texel. Returns
    /// how many it looked at.
    fn bake(&self, sum: &mut [[f32; 4]]) -> usize {
        let h = self.high.clamp(1.5, 12.);
        let (power, reach, [side, kerb]) = match self.kind {
            Kind::Street => (0.50 + h * 0.035, (h * 3.2).min(24.), [1.2, 0.5]),
            Kind::Wall => (0.55, (h * 3.2).min(18.), [0.9, 0.7]),
            Kind::Lantern => (0.55, (h * 3.4).min(16.), [0.85, 0.85]),
            // Tighter pools overlap at motorway spacing without reaching as
            // far into a neighbouring bore.
            Kind::Tunnel => (0.45, 12., [1., 0.8]),
            Kind::Shop => (0.17, 6.5, [1., 0.6]),
        };
        let foot = self.at.xz();
        let extent = reach / f32::min(side, kerb).sqrt();
        let cell = |v: f32| ((v / STEP + SIZE as f32 * 0.5).max(0.) as usize).min(SIZE);
        let (xs, ys) = (cell(foot.x - extent)..cell(foot.x + extent + STEP), cell(foot.y - extent)..cell(foot.y + extent + STEP));
        for y in ys.clone() {
            for x in xs.clone() {
                let p = (Vec2::new(x as f32, y as f32) + 0.5 - SIZE as f32 * 0.5) * STEP;
                let d = foot - p;
                let (across, along) = (d.dot(self.toward), d.perp_dot(self.toward));
                let q = across * across * side + along * along * kerb;
                let edge = 1. - q / (reach * reach);
                if edge <= 0. { continue; }
                // Inverse square: the optics make up for the slant.
                let mut light = power * edge * edge / (1. + q / (h * h));
                if matches!(self.kind, Kind::Wall | Kind::Shop) { light *= (1.4 - across / STEP).clamp(0., 1.); }
                let slope = d / (d.length_squared() + h * h * 0.35).sqrt();
                let s = &mut sum[y * SIZE + x];
                for (s, v) in s.iter_mut().zip([light, light * self.at.y, light * slope.x, light * slope.y]) { *s += v; }
            }
        }
        xs.len() * ys.len()
    }
}

fn texels(sum: &[[f32; 4]]) -> Vec<[u8; 4]> {
    let byte = |v: f32| (v.clamp(0., 1.) * 255. + 0.5) as u8;
    sum.iter().map(|&[light, high, x, z]| {
        if light <= 1e-5 { return [0, 128, 128, 128]; }
        [byte(light), byte(high / light / (2. * HIGH) + 0.5), byte(x / light * 0.5 + 0.5), byte(z / light * 0.5 + 0.5)]
    }).collect()
}

/// One being baked.
struct Coming {
    at: Pose,
    all: Vec<Light>,
    done: usize,
    sum: Vec<[f32; 4]>,
}

pub struct Lamps {
    texture: Texture,
    pub view: TextureView,
    /// The middle of the picture, and what shines in it.
    shown: Option<(Pose, Vec<Light>)>,
    coming: Option<Coming>,
    /// Tiles came or went.
    pub stale: bool,
}

impl Lamps {
    pub fn new(device: &Device) -> Self {
        let texture = device.create_texture(&TextureDescriptor {
            label: Some("lamplight"), size: Extent3d { width: SIZE as u32, height: SIZE as u32, depth_or_array_layers: 1 }, mip_level_count: 1, sample_count: 1,
            dimension: TextureDimension::D2, format: TextureFormat::Rgba8Unorm, usage: TextureUsages::TEXTURE_BINDING | TextureUsages::COPY_DST, view_formats: &[], texture_binding_view_dimension: None,
        });
        Self { view: texture.create_view(&Default::default()), texture, shown: None, coming: None, stale: true }
    }

    /// Keeps the picture about `place`. `collect` names what shines within
    /// [`REACH`] of a pose, metres about it.
    pub fn follow(&mut self, queue: &Queue, place: &Pose, collect: impl FnOnce(&Pose) -> Vec<Light>) {
        let away = |p: &Pose| p.relative(place.origin).length();
        self.coming.take_if(|c| away(&c.at) > 2. * LEASH);
        // Another place: its light is there at once, or none.
        self.shown.take_if(|s| away(&s.0) > 4. * LEASH);
        if self.coming.is_none() && (self.stale || self.shown.as_ref().is_none_or(|s| away(&s.0) > LEASH)) {
            // A new tile doesn't move the picture.
            let at = self.shown.as_ref().map(|s| s.0).filter(|p| away(p) <= LEASH).unwrap_or(*place);
            let mut all = collect(&at);
            all.sort_unstable_by(|a, b| a.at.xz().length_squared().total_cmp(&b.at.xz().length_squared()));
            all.truncate(LIMIT);
            self.stale = false;
            if self.shown.as_ref().is_some_and(|s| s.0 == at && s.1 == all) { return; }
            self.coming = Some(Coming { at, all, done: 0, sum: vec![[0.; 4]; SIZE * SIZE] });
        }
        let Some(c) = &mut self.coming else { return };
        let mut left = if self.shown.is_none() { usize::MAX } else { AT_ONCE };
        while left > 0 && c.done < c.all.len() {
            left = left.saturating_sub(c.all[c.done].bake(&mut c.sum));
            c.done += 1;
        }
        if c.done < c.all.len() { return; }
        let c = self.coming.take().expect("just baked");
        queue.write_texture(
            self.texture.as_image_copy(), bytemuck::cast_slice(&texels(&c.sum)),
            TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(SIZE as u32 * 4), rows_per_image: None }, self.texture.size(),
        );
        self.shown = Some((c.at, c.all));
    }

    /// Whether the next picture would show the same. Tiles that came since
    /// bring one anyway.
    pub fn settled(&self) -> bool {
        self.coming.is_none()
    }

    /// How built up a place is, 0 in the open country to 1, by its lamps above
    /// the ground.
    /// Smooth along any way.
    pub fn town(&self, place: &Pose) -> f32 {
        let Some((at, all)) = &self.shown else { return 0. };
        let here = at.relative(place.origin).xz();
        let near: f32 = all.iter().filter(|l| !matches!(l.kind, Kind::Shop | Kind::Tunnel)).map(|l| (1. - l.at.xz().distance_squared(here) / (130. * 130.)).max(0.).powi(2)).sum();
        1. - (-near / 7.).exp()
    }

    /// From places relative to `to` to the picture (u, v), then the height
    /// there of its middle. None without light.
    pub fn placement(&self, to: &Pose) -> Option<[Vec4; 3]> {
        let (at, _) = self.shown.as_ref()?;
        let m = to.to(at);
        let row = |i: usize| m.row(i) / SPAN + Vec4::W * 0.5;
        Some([row(0), row(2), m.row(1)])
    }

    /// The lamps that glow, relative to `to`.
    pub fn lit(&self, to: &Pose) -> impl Iterator<Item = Light> + '_ {
        let to = self.shown.as_ref().map(|s| s.0.to(to));
        self.shown.iter().flat_map(|s| &s.1).filter(|l| l.kind != Kind::Shop).filter_map(move |l| Some(l.moved(&to?)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn field(lights: &[Light]) -> impl Fn(f32, f32) -> [u8; 4] {
        let mut sum = vec![[0.; 4]; SIZE * SIZE];
        for l in lights { assert!(l.bake(&mut sum) <= 2200); }
        let all = texels(&sum);
        move |x, z| all[(z / STEP + 128.) as usize * SIZE + (x / STEP + 128.) as usize]
    }

    #[test]
    fn pools_lie_below_the_lamp_and_point_back_to_it() {
        let lamp = Light { at: Vec3::new(1., 7., 0.), high: 7., toward: Vec2::X, kind: Kind::Street };
        let at = field(&[lamp]);
        assert!(at(1., 0.)[0] > 170 && at(8., 0.)[0] < at(1., 0.)[0] && at(40., 0.)[0] == 0);
        assert!(at(8., 0.)[2] < 90 && at(-7., 0.)[2] > 165);
        // Farther along the kerb than across it.
        assert!(at(1., 14.)[0] > at(15., 0.)[0]);
        assert_eq!(at(1., 3.)[1], ((7. / 128. + 0.5) * 255f32).round() as u8);
        // Nothing behind the wall, and no panic at the edge.
        let at = field(&[Light { kind: Kind::Wall, ..lamp }, Light { at: Vec3::new(191., 0., -191.), ..lamp }]);
        assert!(at(-4., 0.)[0] == 0 && at(5., 0.)[0] > 60);
    }

    #[test]
    fn two_motorway_bores_light_the_lanes_in_one_update() {
        // Diagonal so even the farthest lamps lie inside the picture.
        let toward = Vec2::from_angle(std::f32::consts::FRAC_PI_4);
        let at = |s: f32, side: f32| toward * s + toward.perp() * side;
        let mut sum = vec![[0.; 4]; SIZE * SIZE];
        let mut work = 0;
        let end = REACH as i32 - 4;
        for side in [-8., 8.] {
            for s in (-end..=end).step_by(8) {
                let p = at(s as f32, side);
                work += Light { at: Vec3::new(p.x, 4.9, p.y), high: 4.9, toward, kind: Kind::Tunnel }.bake(&mut sum);
            }
        }
        assert!(work <= AT_ONCE, "{work} texels");
        assert!(sum.iter().all(|t| t[0] < 0.7));
        for s in -150..=150 {
            for side in [6., 10.] {
                let p = at(s as f32, side) / STEP + SIZE as f32 * 0.5;
                assert!(sum[p.y as usize * SIZE + p.x as usize][0] > 0.25, "dark gap at {s} m");
            }
        }
    }

    #[test]
    fn a_lamp_stays_where_it_is_as_the_picture_moves() {
        let mut desc = InstanceDescriptor::new_without_display_handle();
        desc.backends = Backends::NOOP;
        desc.backend_options.noop.enable = true;
        let adapter = pollster::block_on(wgpu::Instance::new(desc).request_adapter(&Default::default())).unwrap();
        let (device, queue) = pollster::block_on(adapter.request_device(&Default::default())).unwrap();
        let mut lamps = Lamps::new(&device);
        let home = Pose::new(0.8, 0.15, 400.);
        let post = home.world(glam::DVec3::new(20., 6., -30.));
        let collect = |p: &Pose| vec![Light { at: p.relative(post), high: 6., toward: Vec2::Y, kind: Kind::Lantern }];
        assert!(lamps.placement(&home).is_none() && lamps.town(&home) == 0.);
        for east in [0., 20., 60.] {
            let car = Pose { origin: home.world(glam::DVec3::new(east, 0., 0.)), ..home };
            lamps.follow(&queue, &car, collect);
            assert!(lamps.settled());
            let seen = lamps.lit(&car).next().unwrap().at;
            assert!(seen.distance(Vec3::new(20. - east as f32, 6., -30.)) < 1e-2, "{seen}");
            let [u, v, h] = lamps.placement(&car).unwrap().map(|r| r.dot(seen.extend(1.)));
            let middle = lamps.shown.as_ref().unwrap().1[0].at;
            assert!((u - middle.x / SPAN - 0.5).abs() < 1e-4 && (v - middle.z / SPAN - 0.5).abs() < 1e-4 && (h - middle.y).abs() < 1e-2);
            assert!(lamps.town(&car) > 0.05);
        }
    }
}
