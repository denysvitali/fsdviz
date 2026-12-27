//! Hedges, walls and noise barriers as extruded profiles, fences and guard rails as
//! upright strips whose posts and rails are drawn in the shader.
use crate::render::shader::Wgsl;
use super::super::env_gpu::{floats, Kit, Pipe};
use crate::analysis::geo::GeoFrame;
use crate::scenery::details::{Fence, Nearby};
use crate::scenery::region::Item;
use glam::{Vec2, Vec3, Vec3Swizzles};

const LIMIT: usize = 1024;
/// Lower ones are not drawn, metres.
const LEAST: f32 = 0.05;
/// Along the profile: five faces of a quad, and a fan at either end.
const FACES: u32 = 5;
/// a.xz, b.xz; height, half width, kind, line station or base height, opacity.
pub type Strip = [f32; 9];
const ATTRS: [wgpu::VertexAttribute; 3] = wgpu::vertex_attr_array![0 => Float32x4, 1 => Float32x4, 2 => Float32];

/// The solid ones, then the see-through ones.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Strips([Vec<Strip>; 2]);

impl Strips {
    /// Use the nearby cut, already in tile-local metres. The transparent
    /// rail pipeline can also draw thin, camera-facing spans. Spend only
    /// the space left after road barriers and ground-level furniture.
    pub fn overhead(&mut self, geo: &GeoFrame, nearby: &Nearby, opacity: f32, live: bool) {
        let list = &mut self.0[1];
        let (reach, count) = if live { (65., 128) } else { (108., 384) };
        let max = LIMIT.min(list.len() + count);
        for (tile, details) in &nearby.tiles {
            let Some(region) = &details.regional else { continue };
            if region.wires.is_empty() { continue; }
            let model = geo.enu_to_scene(tile.center());
            for wire in &region.wires {
                if list.len() >= max { return; }
                let [a, b] = wire.ends.map(|[x, y]| model.transform_point3(Vec3::new(x, y, 0.)).xz());
                let ab = b - a;
                let distance = (a + ab * (-a.dot(ab) / ab.length_squared().max(0.0001)).clamp(0., 1.)).length();
                if distance >= reach { continue; }
                let shown = opacity * super::grove::growth(0., distance, reach);
                if shown <= 0.005 { continue; }
                let radius = if wire.contact { 0.016 } else { 0.011 };
                list.push([a.x, a.y, b.x, b.y, wire.heights[0], radius, 15., wire.heights[1], shown]);
            }
        }
    }

    pub fn clear(&mut self) {
        self.0.iter_mut().for_each(Vec::clear);
    }

    pub fn is_empty(&self) -> bool {
        self.0.iter().all(Vec::is_empty)
    }

    pub fn plant(&mut self, bank: &super::super::barriers::verge::Bank) {
        self.measured(Fence::Hedge, [bank.a, bank.b], bank.height, bank.along, 1.);
    }

    /// One the car saw, with its height.
    pub fn measured(&mut self, kind: Fence, [a, b]: [Vec2; 2], height: f32, along: f32, shown: f32) {
        let half = if kind == Fence::Hedge { 0.53 } else { 0. };
        let list = &mut self.0[usize::from(half == 0.)];
        if height > LEAST && shown > 0.005 && list.len() < LIMIT {
            list.push([a.x, a.y, b.x, b.y, height, half, f32::from(kind as u8), along, shown]);
        }
    }

    pub fn extend(&mut self, other: &Strips) {
        for (list, more) in self.0.iter_mut().zip(&other.0) {
            list.extend(&more[..more.len().min(LIMIT - list.len())]);
        }
    }

    /// Reuse the extruded profiles and transparent rail pass. These kinds
    /// follow the six Fence variants in hedges.wgsl. A fixture gets room for
    /// all four parts or none, after everything measured by the car.
    pub fn furniture(&mut self, a: Vec2, b: Vec2, item: Item, shown: f32) {
        const POST: f32 = 6.;
        const SEAT: f32 = 7.;
        const BACK: f32 = 8.;
        const LEG: f32 = 9.;
        const RAILING: f32 = 10.;
        const MAST: f32 = 11.;
        const ARM: f32 = 12.;
        const LANTERN: f32 = 13.;
        const RACK: f32 = 14.;
        let list = &mut self.0[usize::from(matches!(item, Item::Railing | Item::Rack))];
        let count = match item {
            Item::Rack => 5,
            Item::Bench | Item::Lamp => 4,
            _ => 1,
        };
        if shown <= 0.005 || list.len() + count > LIMIT { return; }
        let mut part = |p: Vec2, q: Vec2, base, height, width, kind| {
            list.push([p.x, p.y, q.x, q.y, height, width, kind, base, shown]);
        };
        match item {
            Item::Bollard => part(a, b, 0., 0.82, 0.04, POST),
            Item::Mast(cm) => part(a, b, 0., f32::from(cm) * 0.01, 0.085, MAST),
            Item::Railing => part(a, b, 0., 1.08, 0., RAILING),
            Item::Rack => {
                // One transparent profile per hoop in the rail pass.
                let Some(axis) = (b - a).try_normalize() else { return };
                let half = axis.perp() * 0.42;
                for j in 0..5 {
                    let at = a.lerp(b, j as f32 / 4.);
                    part(at - half, at + half, 0., 0.91, 0., RACK);
                }
            }
            Item::Lamp => {
                // Same 8 m mast and 3 m reach as street/furniture.ts.
                // Static geometry only. No light, glow or signal state.
                let foot = (a + b) * 0.5;
                let Some(arm) = (b - a).try_normalize() else { return };
                part(a, b, 0., 0.9, 0.09, LEG);
                part(foot - arm * 0.063, foot + arm * 0.063, 0.89, 7.11, 0.063, MAST);
                part(foot, foot + arm * 2.95, 7.8975, 0.065, 0.0385, ARM);
                part(foot + arm * 2.46, foot + arm * 3.46, 7.79, 0.16, 0.145, LANTERN);
            }
            Item::Bench => {
                let back = -(b - a).normalize_or_zero().perp();
                part(a, b, 0.45, 0.06, 0.26, SEAT);
                part(a + 0.24 * back, b + 0.24 * back, 0.51, 0.43, 0.026, BACK);
                for t in [0.11, 0.89] {
                    let p = a.lerp(b, t);
                    part(p - 0.19 * back, p + 0.19 * back, 0., 0.45, 0.036, LEG);
                }
            }
        }
    }

    /// A wall that holds back higher ground.
    pub fn retaining(&mut self, [a, b]: [Vec2; 2], height: f32, shown: f32) {
        let list = &mut self.0[0];
        // A steep grade is evidence for a cut, not its construction
        // or height. Draw just the toe of the slope.
        let height = (height + 0.1).min(0.75);
        if height > LEAST && shown > 0.005 && list.len() < LIMIT { list.push([a.x, a.y, b.x, b.y, height, 0.17, f32::from(Fence::Wall as u8), 0., shown]); }
    }

    pub fn push(&mut self, a: Vec2, b: Vec2, kind: Fence, along: f32, grown: f32) {
        let (height, half) = match kind {
            Fence::Hedge => (1.45, 0.42),
            // Unmeasured: low enough for a plain garden wall (scene.wgsl).
            Fence::Wall => (0.9, 0.13),
            Fence::Fence => (1.2, 0.),
            Fence::GuardRail => (0.78, 0.),
            Fence::Median => (0.95, 0.),
            // Hardly ever mapped with a height. Two to six metres are common.
            Fence::Screen => (3.5, 0.08),
        };
        let list = &mut self.0[usize::from(half == 0.)];
        if grown > 0.005 && list.len() < LIMIT {
            list.push([a.x, a.y, b.x, b.y, height, half, f32::from(kind as u8), along, grown]);
        }
    }
}

pub struct Hedges {
    solid: wgpu::RenderPipeline,
    shadow: wgpu::RenderPipeline,
    rails: wgpu::RenderPipeline,
    group: wgpu::BindGroup,
    instances: [wgpu::Buffer; 2],
    indices: (wgpu::Buffer, u32),
    counts: [u32; 2],
}

fn template() -> Vec<u32> {
    let mut out: Vec<u32> = (0..FACES).flat_map(|f| [0, 1, 3, 0, 3, 2].map(|k| f * 4 + k)).collect();
    for end in 0..2 {
        out.extend((1..FACES).flat_map(|k| [0, k, k + 1].map(|p| FACES * 4 + end * (FACES + 1) + p)));
    }
    out
}

impl Hedges {
    pub fn new(kit: &Kit) -> Self {
        let module = kit.module(Wgsl::Hedges);
        let layout = kit.layout("hedges", &[]);
        let buffers = [Some(floats(9, wgpu::VertexStepMode::Instance, &ATTRS))];
        let pipe = |vs, fs, depth_write, blend| Pipe {
            label: "hedges", module: &module, vs, fs, buffers: &buffers, layout: &layout, depth_write, blend, cull: None,
        };
        let indices = template();
        Self {
            solid: kit.pipeline(&pipe("vs_hedge", "fs_hedge", true, Some(wgpu::BlendState::ALPHA_BLENDING))),
            shadow: kit.shadow_pipeline(&pipe("vs_hedge_shadow", "fs_fading_shadow", true, None)),
            rails: kit.pipeline(&pipe("vs_rail", "fs_rail", false, Some(wgpu::BlendState::ALPHA_BLENDING))),
            group: kit.group("hedges", &layout, &[]),
            instances: [(); 2].map(|()| kit.vertices("hedges", &vec![[0_f32; 9]; LIMIT])),
            indices: (kit.indices("hedges", &indices), indices.len() as u32),
            counts: [0; 2],
        }
    }

    pub fn update(&mut self, kit: &Kit, strips: &Strips) {
        for ((list, buffer), count) in strips.0.iter().zip(&self.instances).zip(&mut self.counts) {
            *count = list.len() as u32;
            if !list.is_empty() {
                crate::render::gpu::write_buffer(&kit.queue, buffer, 0, bytemuck::cast_slice(list));
            }
        }
    }

    #[cfg(feature = "native")]
    pub fn warm(&self, kit: &Kit, pass: &mut wgpu::RenderPass<'_>) {
        for pipeline in [&self.solid, &self.rails] {
            super::super::paint::warm_flat::<Strip>(kit, pass, pipeline, &self.group);
        }
    }

    #[cfg(feature = "native")]
    pub fn warm_shadow(&self, kit: &Kit, pass: &mut wgpu::RenderPass<'_>) {
        super::super::paint::warm_flat::<Strip>(kit, pass, &self.shadow, &self.group);
    }

    pub fn draw(&self, pass: &mut wgpu::RenderPass<'_>, shadow: bool) {
        if self.counts[0] == 0 { return; }
        pass.set_pipeline(if shadow { &self.shadow } else { &self.solid });
        pass.set_bind_group(1, &self.group, &[]);
        pass.set_vertex_buffer(0, self.instances[0].slice(..));
        pass.set_index_buffer(self.indices.0.slice(..), wgpu::IndexFormat::Uint32);
        pass.draw_indexed(0..self.indices.1, 0, 0..self.counts[0]);
    }

    pub fn rails(&self, pass: &mut wgpu::RenderPass<'_>) {
        if self.counts[1] == 0 { return; }
        pass.set_pipeline(&self.rails);
        pass.set_bind_group(1, &self.group, &[]);
        pass.set_vertex_buffer(0, self.instances[1].slice(..));
        pass.draw(0..6, 0..self.counts[1]);
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn spans_crossing_the_view_keep_their_heights_and_respect_the_live_budget() {
        use super::{Nearby, Strips, LIMIT};
        use crate::analysis::{geo::Registration, pose::{pose_at, Poses}, route::{add_fix, geographic}};
        use crate::scenery::{details::Details, region::{Region, Wire}, TileId};
        let tile = TileId::containing(47_f64.to_radians(), 0.15, 14);
        let mut route = vec![];
        for i in -300..=0 {
            let (lat, lon) = geographic(tile.center(), f64::from(i), 0.);
            add_fix(&mut route, 30. + f64::from(i) / 10., lat, lon, 0.);
        }
        let geo = Registration::default().at(&route, Poses::Gps(&route), pose_at(&route, 30.).as_ref(), 30.).unwrap();
        let near = Wire { ends: [[-40., 10.], [40., 10.]], heights: [5.2, 5.6], contact: true };
        let far = Wire { ends: [[-5., 84.], [5., 84.]], contact: false, ..near };
        let details = Details { regional: Some(Region { wires: [far, near].repeat(150), ..Default::default() }), ..Default::default() };
        let mut map = Nearby::default();
        map.tiles.push((tile, details.into()));
        let mut strips = Strips::default();
        strips.overhead(&geo, &map, 0.85, true);
        assert_eq!(strips.0[1].len(), 128);
        assert!(strips.0[1].iter().all(|s| s[4..] == [5.2, 0.016, 15., 5.6, 0.85]));
        strips.clear();
        strips.overhead(&geo, &map, 1., false);
        assert_eq!(strips.0[1].len(), 300);
        assert_eq!(strips.0[1][0][5], 0.011);
        strips.0[1].resize(LIMIT - 1, [0.; 9]);
        strips.overhead(&geo, &map, 1., false);
        assert_eq!(strips.0[1].len(), LIMIT);
    }

    #[test]
    fn wire_support_uses_the_surveyed_height_without_a_light() {
        use super::{Item, Strips, Vec2};
        let mut strips = Strips::default();
        let half = Vec2::X * 0.085;
        strips.furniture(-half, half, Item::Mast(775), 0.75);
        assert_eq!(strips.0[0].len(), 1);
        assert!(strips.0[1].is_empty());
        assert_eq!(strips.0[0][0][4..], [7.75, 0.085, 11., 0., 0.75]);
    }

    #[test]
    fn five_bicycle_stands_are_perpendicular_to_the_row() {
        use super::{Item, Strips, Vec2, LIMIT};
        let mut strips = Strips::default();
        let a = -1.24 * Vec2::Y;
        strips.furniture(a, -a, Item::Rack, 0.8);
        assert!(strips.0[0].is_empty());
        assert_eq!(strips.0[1].len(), 5);
        for (n, part) in strips.0[1].iter().enumerate() {
            assert!((part[1] + 1.24 - n as f32 * 0.62).abs() < 0.001);
            assert_eq!(part[1], part[3]);
            assert!((part[0] - part[2] - 0.84).abs() < 0.001);
        }
        strips.0[1].resize(LIMIT - 4, [0.; 9]);
        strips.furniture(a, -a, Item::Rack, 1.);
        assert_eq!(strips.0[1].len(), LIMIT - 4);
    }

    #[test]
    fn an_unlit_lamp_keeps_its_foot_on_the_kerb_and_arm_over_the_road() {
        use super::{Item, Strips, Vec2, LIMIT};
        let mut strips = Strips::default();
        let at = Vec2::new(-4., -30.);
        let ends = [at - Vec2::X * 0.09, at + Vec2::X * 0.09];
        strips.furniture(ends[0], ends[1], Item::Lamp, 0.8);
        let parts = &strips.0[0];
        assert_eq!(parts.len(), 4);
        assert!(parts.iter().all(|p| p[8] == 0.8));
        assert!((parts[1][4] + parts[1][7] - 8.).abs() < 0.001);
        assert_eq!(&parts[2][..2], &at.to_array());
        assert!((parts[3][0] + 1.54).abs() < 0.001 && (parts[3][2] + 0.54).abs() < 0.001);
        strips.0[0].resize(LIMIT - 3, [0.; 9]);
        strips.furniture(ends[0], ends[1], Item::Lamp, 1.);
        assert_eq!(strips.0[0].len(), LIMIT - 3);
    }

    #[test]
    fn a_bench_follows_the_recorded_axis_and_never_displaces_an_observation() {
        use super::{Item, Strips, Vec2, LIMIT};
        let mut strips = Strips::default();
        strips.furniture(-Vec2::Y, Vec2::Y, Item::Bench, 0.75);
        strips.furniture(-Vec2::X, Vec2::X, Item::Railing, 0.5);
        assert_eq!((strips.0[0].len(), strips.0[1].len()), (4, 1));
        assert_eq!(strips.0[0][1][..4], [0.24, -1., 0.24, 1.]);
        assert_eq!(strips.0[1][0][8], 0.5);
        strips.0[0].resize(LIMIT - 2, [0.; 9]);
        let before = strips.clone();
        strips.furniture(Vec2::X, Vec2::Y, Item::Bench, 1.);
        assert_eq!(strips, before, "no partial bench when the existing batch is full");
    }

    #[test]
    fn visibility_changes_coverage_without_rebuilding_the_profile() {
        use super::{Strips, Fence, Vec2};
        for shown in [0.1, 0.5, 1.] {
            let mut strips = Strips::default();
            strips.push(Vec2::ZERO, Vec2::X, Fence::Hedge, 0., shown);
            strips.retaining([Vec2::ZERO, Vec2::X], 3., shown);
            strips.measured(Fence::Fence, [Vec2::ZERO, Vec2::Y], 1.2, 1., shown);
            assert_eq!([strips.0[0][0][4], strips.0[0][1][4], strips.0[1][0][4]], [1.45, 0.75, 1.2]);
            assert!(strips.0.iter().flatten().all(|s| s[8] == shown));
        }
    }

    #[test]
    fn template_stays_within_the_shaders_vertices() {
        let t = super::template();
        assert_eq!(t.len(), 54);
        assert!(t.iter().all(|&i| i < 32));
    }
}
