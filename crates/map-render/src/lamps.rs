//! Street light after dark and tunnel light all day. The two levels occupy
//! separate halves of one texture. Otherwise, at an underpass the height
//! and direction of the lamps above ground leak through the ceiling.
use crate::view::Pose;
use glam::{Mat4, Vec2, Vec3, Vec3Swizzles, Vec4};
use wgpu::*;

/// Texels of the picture, and the metres it spans.
const SIZE: usize = 256;
const SPAN: f32 = 384.;
const STEP: f32 = SPAN / SIZE as f32;
/// The top half of mip 1 covers twice the width with a quarter as
/// many samples. The viewer only needs the full-resolution fields.
const WIDE: usize = SIZE / 2;
const OUTER: f32 = SPAN + 24.;
const BLOCK: f32 = 2. * SPAN / WIDE as f32;
/// It is baked anew this far from its middle.
const LEASH: f32 = 28.;
/// Lights this far from the middle may still matter.
pub const REACH: f32 = SPAN / 2. + 24.;
/// Metres up and down that its heights reach, as in common.wgsl.
const HIGH: f32 = 64.;
/// Lights kept, nearest first, and the texels one frame may work on: well
/// under a millisecond on a phone.
pub const LIMIT: usize = 900;
/// More distant lenses need only a point and a depth test. Their light
/// never enters the small fields sampled by surfaces and by replay cars.
pub const LENSES: usize = 3200;
pub const VISIBLE: f32 = 900. + LEASH;
const AT_ONCE: usize = 40_000;

#[derive(Clone, Copy, PartialEq)]
pub enum Reach {
    Tunnels,
    Street,
    Horizon,
}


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
    fn bake(&self, sum: &mut [[f32; 4]], size: usize, step: f32) -> usize {
        let h = self.high.clamp(1.5, 20.);
        let (power, reach, [side, kerb]) = match self.kind {
            // High masts throw a wide beam forward across open ground.
            Kind::Street if h > 12. => (1.04, (h * 2.).min(27.), [0.67, 1.]),
            Kind::Street => (0.50 + h * 0.035, (h * 3.2).min(24.), [1.2, 0.5]),
            Kind::Wall => (0.55, (h * 3.2).min(18.), [0.9, 0.7]),
            Kind::Lantern => (0.55, (h * 3.4).min(16.), [0.85, 0.85]),
            // Tighter pools overlap at motorway spacing without reaching as
            // far into a neighbouring bore.
            Kind::Tunnel => (0.45, 12., [1., 0.8]),
            Kind::Shop => (0.17, 6.5, [1., 0.6]),
        };
        // Both viewers use height to reject light from another floor.
        // Keep the foot in range even under a very high mast. Direction
        // and falloff still use the physical height of the lens.
        let level = self.at.y - (h - 11.).max(0.);
        let foot = self.at.xz();
        let extent = reach / f32::min(side, kerb).sqrt();
        let cell = |v: f32| ((v / step + size as f32 * 0.5).max(0.) as usize).min(size);
        let (xs, ys) = (cell(foot.x - extent)..cell(foot.x + extent + step), cell(foot.y - extent)..cell(foot.y + extent + step));
        for y in ys.clone() {
            for x in xs.clone() {
                let p = (Vec2::new(x as f32, y as f32) + 0.5 - size as f32 * 0.5) * step;
                let d = foot - p;
                let (across, along) = (d.dot(self.toward), d.perp_dot(self.toward));
                let q = across * across * side + along * along * kerb;
                let edge = 1. - q / (reach * reach);
                if edge <= 0. { continue; }
                // Inverse square: the optics make up for the slant.
                let mut light = power * edge * edge / (1. + q / (h * h));
                if self.kind == Kind::Street && h > 12. { light *= (1. - across / (h * 0.8)).clamp(0., 1.); }
                if matches!(self.kind, Kind::Wall | Kind::Shop) { light *= (1.4 - across / step).clamp(0., 1.); }
                let slope = d / (d.length_squared() + h * h * 0.35).sqrt();
                let s = &mut sum[y * size + x];
                for (s, v) in s.iter_mut().zip([light, light * level, light * slope.x, light * slope.y]) { *s += v; }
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

/// Sorted about the same origin as the picture. Only the closest lamps
/// illuminate the detailed pavement, cars and tunnel walls.
fn nearby(lamps: &[Light]) -> usize {
    lamps[..lamps.len().min(LIMIT)].partition_point(|l| l.at.xz().length_squared() < REACH * REACH)
}

/// One being baked.
struct Coming {
    at: Pose,
    all: Vec<Light>,
    done: usize,
    fields: [Vec<[f32; 4]>; 3],
}

pub struct Lamps {
    texture: Texture,
    pub view: TextureView,
    /// The middle of the picture, and what shines in it.
    shown: Option<(Pose, Vec<Light>)>,
    coming: Option<Coming>,
    /// Which fields have light. Skip allocation, upload and sampling otherwise.
    fields: [bool; 3],
    reach: Reach,
    /// Tiles came or went.
    pub stale: bool,
}

impl Lamps {
    pub fn new(device: &Device) -> Self {
        let texture = device.create_texture(&TextureDescriptor {
            label: Some("lamplight"), size: Extent3d { width: SIZE as u32, height: (SIZE * 2) as u32, depth_or_array_layers: 1 }, mip_level_count: 2, sample_count: 1,
            dimension: TextureDimension::D2, format: TextureFormat::Rgba8Unorm, usage: TextureUsages::TEXTURE_BINDING | TextureUsages::COPY_DST, view_formats: &[], texture_binding_view_dimension: None,
        });
        Self { view: texture.create_view(&Default::default()), texture, shown: None, coming: None, fields: [false; 3], reach: Reach::Tunnels, stale: true }
    }

    pub fn bytes(&self) -> u64 { ((SIZE * SIZE + WIDE * WIDE) * 2 * 4) as u64 }

    /// Keeps the picture about `place`. `collect` returns lenses in metres
    /// relative to that picture, out to [`VISIBLE`] after dark.
    /// Returns true when the new lights have reached the GPU.
    pub fn follow(&mut self, queue: &Queue, place: &Pose, reach: Reach, collect: impl FnOnce(&Pose) -> Vec<Light>) -> bool {
        let changed = self.reach != reach;
        if changed {
            self.reach = reach;
            self.stale = true;
            self.coming = None;
        }
        let away = |p: &Pose| p.relative(place.origin).length();
        self.coming.take_if(|c| away(&c.at) > 2. * LEASH);
        // Another place: its light is there at once, or none.
        self.shown.take_if(|s| away(&s.0) > 4. * LEASH);
        if self.coming.is_none() && (self.stale || self.shown.as_ref().is_none_or(|s| away(&s.0) > LEASH)) {
            // A new tile doesn't move the picture.
            let at = self.shown.as_ref().map(|s| s.0).filter(|p| away(p) <= LEASH).unwrap_or(*place);
            let mut all = collect(&at);
            all.sort_unstable_by(|a, b| a.at.xz().length_squared().total_cmp(&b.at.xz().length_squared()));
            all.truncate(LENSES);
            self.stale = false;
            if !changed && self.shown.as_ref().is_some_and(|s| s.0 == at && s.1 == all) { return false; }
            self.coming = Some(Coming { at, all, done: 0, fields: Default::default() });
        }
        let Some(c) = &mut self.coming else { return false };
        let mut left = if self.shown.is_none() { usize::MAX } else { AT_ONCE };
        let near = nearby(&c.all);
        let count = if reach == Reach::Horizon {
            c.all[..c.all.len().min(LIMIT)].partition_point(|l| l.at.xz().length_squared() < OUTER * OUTER)
        } else { near };
        while left > 0 && c.done < count {
            let lamp = &c.all[c.done];
            if c.done < near {
                let sum = &mut c.fields[usize::from(lamp.kind == Kind::Tunnel)];
                if sum.is_empty() { sum.resize(SIZE * SIZE, [0.; 4]); }
                left = left.saturating_sub(lamp.bake(sum, SIZE, STEP));
            }
            // Overlap the fields where the shader crosses between them.
            if reach == Reach::Horizon && lamp.kind != Kind::Tunnel && lamp.at.xz().length_squared() > 54. * 54. {
                let sum = &mut c.fields[2];
                if sum.is_empty() { sum.resize(WIDE * WIDE, [0.; 4]); }
                left = left.saturating_sub(lamp.bake(sum, WIDE, BLOCK));
            }
            c.done += 1;
        }
        if c.done < count { return false; }
        let c = self.coming.take().expect("just baked");
        for (i, sum) in c.fields.iter().enumerate() {
            self.fields[i] = !sum.is_empty();
            if sum.is_empty() { continue; }
            let mut dst = self.texture.as_image_copy();
            let size = if i == 2 { WIDE } else { SIZE } as u32;
            dst.mip_level = u32::from(i == 2);
            dst.origin.y = u32::from(i == 1) * size;
            queue.write_texture(
                dst, bytemuck::cast_slice(&texels(sum)),
                TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(size * 4), rows_per_image: None },
                Extent3d { width: size, height: size, depth_or_array_layers: 1 },
            );
        }
        self.shown = Some((c.at, c.all));
        true
    }

    /// A tile can arrive while the previous lights are still being baked.
    pub fn settled(&self) -> bool {
        self.coming.is_none() && !self.stale
    }

    /// Street and tunnel power, in texture order.
    pub fn power(&self, street: f32) -> [f32; 2] {
        let [town, bore, _] = self.fields;
        [if town { street } else { 0. }, if bore { 1. } else { 0. }]
    }

    pub fn wide(&self) -> bool { self.fields[2] }

    /// The replay vehicles travel on one of the two levels. A light on a
    /// different floor must not select this one even if it is directly above.
    pub fn in_bore(&self, place: &Pose) -> bool {
        if !self.fields[1] { return false; }
        let Some((at, all)) = &self.shown else { return false };
        let here = at.relative(place.origin);
        all[..nearby(all)].iter().any(|l| l.kind == Kind::Tunnel && (l.at.y - l.high - here.y).abs() < 2.5 && l.at.xz().distance_squared(here.xz()) < 12. * 12.)
    }

    /// How built up a place is, 0 in the open country to 1, by its lamps above
    /// the ground.
    /// Smooth along any way.
    pub fn town(&self, place: &Pose) -> f32 {
        let Some((at, all)) = &self.shown else { return 0. };
        let here = at.relative(place.origin).xz();
        let near: f32 = all[..nearby(all)].iter().filter(|l| !matches!(l.kind, Kind::Shop | Kind::Tunnel)).map(|l| (1. - l.at.xz().distance_squared(here) / (130. * 130.)).max(0.).powi(2)).sum();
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

    /// Light sources in the field, followed separately by the points
    /// visible beyond it. Shops glow through the windows themselves.
    fn sources(&self, to: &Pose, far: bool) -> impl Iterator<Item = Light> + '_ {
        let to = *to;
        self.shown.iter().flat_map(move |(at, all)| {
            let matrix = at.to(&to);
            let (local, distant) = all.split_at(nearby(all));
            let lamps = if far { distant } else { local };
            lamps.iter().filter(|l| l.kind != Kind::Shop).map(move |l| l.moved(&matrix))
        })
    }

    pub fn lit(&self, to: &Pose) -> impl Iterator<Item = Light> + '_ {
        self.sources(to, false)
    }

    pub fn distant(&self, to: &Pose) -> impl Iterator<Item = Light> + '_ {
        self.sources(to, true).filter(|l| l.kind != Kind::Tunnel)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn field(lights: &[Light]) -> impl Fn(f32, f32) -> [u8; 4] {
        let mut sum = vec![[0.; 4]; SIZE * SIZE];
        for l in lights { assert!(l.bake(&mut sum, SIZE, STEP) <= 2200); }
        let all = texels(&sum);
        move |x, z| all[(z / STEP + 128.) as usize * SIZE + (x / STEP + 128.) as usize]
    }

    #[test]
    fn distant_lenses_do_not_expand_the_physical_light_field() {
        let lights = [0., 50., REACH - 0.5, REACH, VISIBLE - 1.].map(|x| {
            Light { at: Vec3::new(x, 9., 0.), high: 9., toward: Vec2::X, kind: Kind::Street }
        });
        assert_eq!(nearby(&lights), 3);
        assert_eq!(nearby(&[lights[0]; LIMIT + 10]), LIMIT);
        assert_eq!(nearby(&lights[3..]), 0);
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
    fn a_high_mast_reaches_farther_in_front_and_keeps_the_ground_in_range() {
        let lamp = Light { at: Vec3::Y * 16., high: 16., toward: Vec2::X, kind: Kind::Street };
        let at = field(&[lamp]);
        let [front, stored, ..] = at(15., 0.);
        assert!(front > 50 && at(-15., 0.)[0] == 0);
        assert!((10.5..11.5).contains(&(128. * (f32::from(stored) / 255. - 0.5))));
        assert_eq!(lamp.at.y, 16.);
    }

    #[test]
    fn the_distant_field_lights_the_same_point_at_a_quarter_resolution() {
        let post = Light { at: Vec3::new(-189., 4., 45.), high: 4., toward: Vec2::X, kind: Kind::Lantern };
        let mut sum = vec![[0.; 4]; WIDE * WIDE];
        let work = post.bake(&mut sum, WIDE, BLOCK);
        let wide = texels(&sum);
        let centre = 71 * WIDE + 32;
        assert!(work <= 64 && wide[centre][0] >= 138);
        assert!((1..wide[centre][0]).contains(&wide[centre + 1][0]));
        assert_eq!(wide[centre + 3][0], 0);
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
                work += Light { at: Vec3::new(p.x, 4.9, p.y), high: 4.9, toward, kind: Kind::Tunnel }.bake(&mut sum, SIZE, STEP);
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
            lamps.follow(&queue, &car, Reach::Street, collect);
            assert!(lamps.settled());
            let seen = lamps.lit(&car).next().unwrap().at;
            assert!(seen.distance(Vec3::new(20. - east as f32, 6., -30.)) < 1e-2, "{seen}");
            let [u, v, h] = lamps.placement(&car).unwrap().map(|r| r.dot(seen.extend(1.)));
            let middle = lamps.shown.as_ref().unwrap().1[0].at;
            assert!((u - middle.x / SPAN - 0.5).abs() < 1e-4 && (v - middle.z / SPAN - 0.5).abs() < 1e-4 && (h - middle.y).abs() < 1e-2);
            assert!(lamps.town(&car) > 0.05);
        }
        let far = Light { at: Vec3::new(304., 4., 0.), high: 4., toward: Vec2::X, kind: Kind::Lantern };
        let both = |p: &Pose| vec![collect(p)[0], far];
        lamps.follow(&queue, &home, Reach::Horizon, both);
        assert!(lamps.wide());
        assert_eq!(lamps.lit(&home).count(), 1);
        assert_eq!(lamps.distant(&home).count(), 1);
        lamps.follow(&queue, &home, Reach::Street, both);
        assert!(!lamps.wide());
        let ceiling = Light { at: Vec3::Y * 4.9, high: 4.9, toward: Vec2::Y, kind: Kind::Tunnel };
        lamps.stale = true;
        lamps.follow(&queue, &home, Reach::Street, |_| vec![ceiling, Light { at: Vec3::Y * 14., high: 7., kind: Kind::Street, ..ceiling }]);
        assert_eq!(lamps.power(0.6), [0.6, 1.]);
        assert!(lamps.in_bore(&home));
        assert!(!lamps.in_bore(&Pose::new(0.8, 0.15, 407.)));
        lamps.follow(&queue, &home, Reach::Tunnels, |_| vec![ceiling]);
        assert!(lamps.settled());
        assert_eq!(lamps.power(0.6), [0., 1.]);
        lamps.stale = true;
        lamps.follow(&queue, &home, Reach::Tunnels, |_| vec![]);
        assert_eq!(lamps.power(0.6), [0., 0.]);
        assert!(!lamps.in_bore(&home));
    }
}
