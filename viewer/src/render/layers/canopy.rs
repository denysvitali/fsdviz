//! Crowns made of leaf cards that face the camera: one instanced template
//! for every species and distance. Fewer, larger cards stand in as a tree
//! gets smaller on the screen, so detail never switches visibly.
use crate::render::shader::Wgsl;
use super::env_gpu::{floats, Binding, Kit, Pipe};
use super::greenery::leaves;
use crate::render::{gpu::texture_2d, texture::write_level};
use glam::Vec2;
use std::ops::Range;

/// Instances with up to this many cards, near to far (canopy.wgsl).
const LEVELS: [(u32, usize); 3] = [(44, 320), (18, 640), (9, 1200)];
/// The shaded inside of the crown, the trunk and its branches.
const BODY: u32 = 3;
/// The quad of the branches (canopy.wgsl).
const BOUGHS: u32 = 63;
/// x, z, height, radius; species, seed, cards, growth.
pub type Tree = [f32; 8];
/// Street mode's sprays (src/map/street/trees.ts).
#[cfg(feature = "native")]
pub const SPRAYS: &[u8] = include_bytes!("../../../../assets/landscape/crowns.webp");
const ATTRS: [wgpu::VertexAttribute; 2] = wgpu::vertex_attr_array![0 => Float32x4, 1 => Float32x4];

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Trees([Vec<Tree>; 3]);

impl Trees {
    pub fn clear(&mut self) {
        self.0.iter_mut().for_each(Vec::clear);
    }

    pub fn is_empty(&self) -> bool {
        self.0.iter().all(Vec::is_empty)
    }

    /// A full level passes trees on to the next coarser one.
    pub fn push(&mut self, mut tree: Tree) {
        for (list, (cards, limit)) in self.0.iter_mut().zip(LEVELS) {
            if tree[6] > next(cards) {
                tree[6] = tree[6].min(cards as f32);
                if list.len() < limit { return list.push(tree); }
                tree[6] = next(cards);
            }
        }
    }
}

impl Trees {
    /// Nearest to the camera first: they hide the wood behind them before it
    /// is shaded, card upon card.
    pub fn sort(&mut self, eye: Vec2) {
        let far = |t: &Tree| Vec2::new(t[0], t[1]).distance_squared(eye);
        self.0.iter_mut().for_each(|list| list.sort_unstable_by(|a, b| far(a).total_cmp(&far(b))));
    }
}

/// The most cards in the level after the one with `cards`.
fn next(cards: u32) -> f32 {
    LEVELS.iter().map(|l| l.0).find(|&c| c < cards).unwrap_or(0) as f32
}

/// Each batch only needs the cards of its fullest crown. The last card grows
/// continuously from zero, so a fraction still needs a quad.
fn index_range(trees: &[Tree]) -> Range<u32> {
    let cards = trees.iter().map(|tree| tree[6]).fold(0., f32::max).ceil() as u32;
    let start = (0..cards).map(|n| BODY + n).sum::<u32>() * 6;
    start..start + (BODY + cards) * 6
}

/// The quads of a crown for every number of cards, one after the other. The
/// inside goes first, as it hides the cards behind it. The trunk and the
/// branches, mostly air, go last: the leaves hide most of them.
fn quads() -> Vec<u32> {
    (0..=LEVELS[0].0)
        .flat_map(|cards| std::iter::once(1).chain(2..2 + cards).chain([0, BOUGHS]))
        .flat_map(|q| [0, 1, 2, 0, 2, 3].map(|k| q * 4 + k))
        .collect()
}

pub struct Canopy {
    pipeline: wgpu::RenderPipeline,
    shadow: wgpu::RenderPipeline,
    contact: wgpu::RenderPipeline,
    group: wgpu::BindGroup,
    /// The photo of the sprays on its way, and what it joins. The AP pane has
    /// it from the start.
    #[cfg(target_arch = "wasm32")]
    photo: Option<super::env_sky::Slot>,
    #[cfg(target_arch = "wasm32")]
    layout: wgpu::BindGroupLayout,
    #[cfg(target_arch = "wasm32")]
    leaves: wgpu::TextureView,
    instances: [wgpu::Buffer; 3],
    indices: wgpu::Buffer,
    counts: [(Range<u32>, u32); 3],
}

impl Canopy {
    pub fn new(kit: &Kit) -> Self {
        let module = kit.module(Wgsl::Canopy);
        let layout = kit.layout("canopy", &[(8, Binding::Texture), (9, Binding::Sampler), (10, Binding::Texture)]);
        let leaves = leaf_texture(kit, leaves::SIZE, wgpu::TextureFormat::Rgba8Unorm, &leaves::levels());
        #[cfg(feature = "native")]
        let sprays = crate::render::texture::decode_rgba(SPRAYS, "image/webp", leaves::PHOTO as u32)
            .map_or_else(|_| kit.solid([255; 4]), |photo| spray_texture(kit, &photo));
        #[cfg(target_arch = "wasm32")]
        let sprays = kit.solid([255; 4]);
        let group = group(kit, &layout, &leaves, &sprays);
        let buffers = [Some(floats(8, wgpu::VertexStepMode::Instance, &ATTRS))];
        let pipe = |vs, fs, blend: Option<wgpu::BlendState>| Pipe {
            label: "canopy", module: &module, vs, fs, buffers: &buffers, layout: &layout, depth_write: blend.is_none(), blend, cull: None,
        };
        Self {
            pipeline: kit.soft_pipeline(&pipe("vs_canopy", if kit.target.samples > 1 { "fs_canopy" } else { "fs_canopy_dots" }, None)),
            shadow: kit.shadow_pipeline(&pipe("vs_canopy_shadow", "fs_canopy_shadow", None)),
            contact: kit.pipeline(&pipe("vs_contact", "fs_contact", Some(wgpu::BlendState::ALPHA_BLENDING))),
            group,
            #[cfg(target_arch = "wasm32")]
            layout,
            #[cfg(target_arch = "wasm32")]
            leaves,
            // The website's recorded light never shows them.
            #[cfg(target_arch = "wasm32")]
            photo: (!kit.target.recorded).then(|| load_sprays(kit)),
            instances: LEVELS.map(|(_, limit)| kit.vertices("canopy", &vec![[0_f32; 8]; limit])),
            indices: kit.indices("canopy", &quads()),
            counts: Default::default(),
        }
    }

    /// Whether the photo of the sprays arrived just now.
    #[cfg(target_arch = "wasm32")]
    pub fn load(&mut self, kit: &Kit) -> bool {
        let Some(sprays) = self.photo.as_ref().and_then(|slot| slot.borrow_mut().take()) else { return false };
        self.photo = None;
        let Ok(sprays) = sprays else { return false };
        self.group = group(kit, &self.layout, &self.leaves, &sprays);
        true
    }

    pub fn update(&mut self, kit: &Kit, trees: &Trees) {
        for ((list, buffer), count) in trees.0.iter().zip(&self.instances).zip(&mut self.counts) {
            *count = (index_range(list), list.len() as u32);
            if !list.is_empty() {
                crate::render::gpu::write_buffer(&kit.queue, buffer, 0, bytemuck::cast_slice(list));
            }
        }
    }

    #[cfg(feature = "native")]
    pub fn warm(&self, kit: &Kit, pass: &mut wgpu::RenderPass<'_>) {
        for pipeline in [&self.pipeline, &self.contact] {
            super::paint::warm_flat::<Tree>(kit, pass, pipeline, &self.group);
        }
    }

    #[cfg(feature = "native")]
    pub fn warm_shadow(&self, kit: &Kit, pass: &mut wgpu::RenderPass<'_>) {
        super::paint::warm_flat::<Tree>(kit, pass, &self.shadow, &self.group);
    }

    pub fn visible(&self) -> bool {
        self.counts.iter().any(|(_, n)| *n > 0)
    }

    fn levels(&self, pass: &mut wgpu::RenderPass<'_>, levels: usize, draw: impl Fn(&mut wgpu::RenderPass<'_>, Range<u32>, u32)) {
        pass.set_bind_group(1, &self.group, &[]);
        for (buffer, (indices, count)) in self.instances.iter().zip(&self.counts).take(levels) {
            if *count > 0 {
                pass.set_vertex_buffer(0, buffer.slice(..));
                draw(pass, indices.clone(), *count);
            }
        }
    }

    pub fn draw(&self, pass: &mut wgpu::RenderPass<'_>, shadow: bool) {
        pass.set_pipeline(if shadow { &self.shadow } else { &self.pipeline });
        pass.set_index_buffer(self.indices.slice(..), wgpu::IndexFormat::Uint32);
        // The far trees are outside the shadow map.
        self.levels(pass, if shadow { 2 } else { 3 }, |pass, indices, count| pass.draw_indexed(indices, 0, 0..count));
    }

    /// Soft shade on the ground beneath each crown.
    pub fn ground(&self, pass: &mut wgpu::RenderPass<'_>) {
        pass.set_pipeline(&self.contact);
        self.levels(pass, 2, |pass, _, count| pass.draw(0..6, 0..count));
    }
}

fn group(kit: &Kit, layout: &wgpu::BindGroupLayout, leaves: &wgpu::TextureView, sprays: &wgpu::TextureView) -> wgpu::BindGroup {
    kit.group("canopy", layout, &[
        (8, wgpu::BindingResource::TextureView(leaves)),
        (9, wgpu::BindingResource::Sampler(&kit.sampler(false))),
        (10, wgpu::BindingResource::TextureView(sprays)),
    ])
}

fn leaf_texture(kit: &Kit, size: usize, format: wgpu::TextureFormat, levels: &[Vec<u8>]) -> wgpu::TextureView {
    let usage = wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST;
    let texture = kit.device.create_texture(&wgpu::TextureDescriptor {
        mip_level_count: levels.len() as u32, ..texture_2d("leaves", [size as u32; 2], format, usage)
    });
    for (level, pixels) in levels.iter().enumerate() {
        write_level(&kit.queue, &texture, level as u32, pixels);
    }
    texture.create_view(&Default::default())
}

fn spray_texture(kit: &Kit, rgba: &[u8]) -> wgpu::TextureView {
    leaf_texture(kit, leaves::PHOTO, wgpu::TextureFormat::Rgba8UnormSrgb, &leaves::photo_levels(rgba))
}

#[cfg(target_arch = "wasm32")]
fn load_sprays(kit: &Kit) -> super::env_sky::Slot {
    let slot = super::env_sky::Slot::default();
    let (kit, out) = (kit.clone(), slot.clone());
    let request = crate::render::assets::photo(crate::render::assets::Photo::Crowns);
    crate::render::spawn_local(async move {
        let edge = leaves::PHOTO as u32;
        let photo = super::road_maps::pixels(request.bytes().await, Some((edge, edge))).await;
        *out.borrow_mut() = Some(photo.map(|(rgba, ..)| spray_texture(&kit, &rgba)));
    });
    slot
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn batch_keeps_the_last_partly_grown_card() {
        let tree = |cards| [0., 0., 8., 3., 0., 0., cards, 1.];
        let quads = quads();
        for (trees, cards) in [(vec![tree(14.), tree(11.)], 14), (vec![tree(14.), tree(14.01), tree(11.)], 15), (vec![tree(44.)], 44)] {
            let drawn = &quads[index_range(&trees).start as usize..index_range(&trees).end as usize];
            let mut order: Vec<u32> = drawn.iter().step_by(6).map(|i| i / 4).collect();
            assert_eq!((order[0], order.len() as u32), (1, BODY + cards));
            assert_eq!(order[cards as usize + 1], 0);
            order.sort_unstable();
            assert_eq!(order[..cards as usize + 2], (0..cards + 2).collect::<Vec<_>>());
        }
    }

    #[test]
    fn full_levels_overflow_to_coarser_ones() {
        let mut trees = Trees::default();
        for _ in 0..3000 {
            trees.push([0., 0., 8., 3., 0., 0., 40., 1.]);
        }
        trees.0.iter().zip(LEVELS).for_each(|(list, (cards, limit))| {
            assert_eq!(list.len(), limit);
            assert!(list.iter().all(|t| t[6] <= cards as f32));
        });
        trees.clear();
        for z in [30., 5., 60., 20.] { trees.push([0., z, 8., 3., 0., 0., 40., 1.]); }
        trees.sort(Vec2::new(0., 24.));
        assert_eq!(trees.0[0].iter().map(|t| t[1]).collect::<Vec<_>>(), [20., 30., 5., 60.]);
        trees.clear();
        trees.push([0., 0., 8., 3., 0., 0., 12., 1.]);
        assert!(!trees.is_empty() && trees.0[1].len() == 1);
    }
}
