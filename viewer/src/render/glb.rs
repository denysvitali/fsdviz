//! GLB → GPU-ready model data. Vertex streams are borrowed straight from
//! the GLB's binary chunk when they already have the renderer's layout
//! (f32×3 positions, KHR_mesh_quantization snorm8 normals, f32×2 UVs,
//! u16/u32 indices), so an embedded model uploads without CPU copies.
//! Node transforms are baked into the vertices, so every part of a model
//! shares the instance transform. Images stay encoded: the browser decodes
//! them (render/texture.rs). Pure, tested natively.
use crate::render::material::{Alpha, MaterialParams, Role};
use glam::{Mat3, Mat4, Vec3};
use gltf::accessor::{DataType, Dimensions};
use std::borrow::Cow;

/// One drawable primitive in the renderer's vertex layout.
#[derive(Debug)]
pub struct Part<'a> {
    /// f32×3 per vertex.
    pub positions: Cow<'a, [u8]>,
    /// snorm8×4 per vertex (xyz, padding).
    pub normals: Cow<'a, [u8]>,
    /// f32×2 per vertex, None without UVs.
    pub uvs: Option<Cow<'a, [u8]>>,
    pub indices: Cow<'a, [u8]>,
    /// Fewer u16 triangles on the same vertices, for distant traffic and shadows.
    pub far: Option<Cow<'a, [u8]>>,
    pub index_u32: bool,
    pub index_count: u32,
    pub vertex_count: u32,
    pub material: usize,
}

impl Part<'static> {
    /// A procedural mesh (ground, later road layers) in the same layout.
    pub fn from_arrays(positions: &[[f32; 3]], normals: &[[f32; 3]], uvs: &[[f32; 2]], indices: &[u32]) -> Part<'static> {
        let vertex_count = positions.len() as u32;
        let wide = positions.len() > usize::from(u16::MAX);
        Part {
            positions: Cow::Owned(bytemuck::cast_slice(positions).to_vec()),
            normals: Cow::Owned(normals.iter().flat_map(|&n| snorm8(Vec3::from(n))).collect()),
            uvs: (uvs.len() == positions.len()).then(|| Cow::Owned(bytemuck::cast_slice(uvs).to_vec())),
            indices: Cow::Owned(if wide {
                bytemuck::cast_slice(indices).to_vec()
            } else {
                indices.iter().flat_map(|&i| (i as u16).to_le_bytes()).collect()
            }),
            far: None,
            index_u32: wide,
            index_count: indices.len() as u32,
            vertex_count,
            material: 0,
        }
    }
}

impl Part<'_> {
    pub fn bounds(&self) -> (Vec3, Vec3) {
        bounds(&self.positions)
    }
}

/// An encoded image from the GLB.
#[derive(Debug)]
pub struct Image<'a> {
    pub bytes: &'a [u8],
    /// "image/png" or "image/jpeg" (what the converter writes).
    pub mime: &'static str,
    /// Used as base colour (sRGB) rather than data (ORM, linear).
    pub srgb: bool,
}

#[derive(Debug)]
pub struct ModelData<'a> {
    pub parts: Vec<Part<'a>>,
    pub materials: Vec<MaterialParams>,
    pub images: Vec<Image<'a>>,
    /// Bounds of everything but the contact-shadow quad.
    pub min: Vec3,
    pub max: Vec3,
}

impl<'a> ModelData<'a> {
    pub fn size(&self) -> Vec3 {
        self.max - self.min
    }

    pub fn triangles(&self) -> u32 {
        self.parts.iter().map(|p| p.index_count / 3).sum()
    }

    /// Match the dashboard's 500 × 110 mm rear plate. The centres and
    /// slopes are measured on the four converted bodies, in metres.
    pub fn rear_plate(&mut self, png: &'a [u8], model_y: bool, refresh: bool) {
        let (y, z, slope) = match (model_y, refresh) {
            (false, _) => (0.746, 2.258, 0.269),
            (true, false) => (0.863, 2.288, 0.269),
            (true, true) => (0.690, 2.340, 0.320),
        };
        let normal = Vec3::new(0., slope, 1.).normalize();
        let centre = Vec3::new(0., y, z) + normal * 0.008;
        let right = Vec3::X * 0.25;
        let up = normal.cross(Vec3::X) * 0.055;
        let corners = [-right + up, -right - up, right - up, right + up].map(|v| (centre + v).to_array());
        let mut part = Part::from_arrays(
            &corners, &[normal.to_array(); 4], &[[0., 0.], [0., 1.], [1., 1.], [1., 0.]], &[0, 1, 2, 0, 2, 3],
        );
        part.material = self.materials.len();
        self.parts.push(part);
        self.materials.push(MaterialParams {
            unlit: true, alpha: Alpha::Blend, casts_shadow: false, base_texture: Some(self.images.len()), ..Default::default()
        });
        self.images.push(Image { bytes: png, mime: "image/png", srgb: true });
    }
}

/// Parses a GLB. `ego` applies the recording car's finish
/// (MaterialParams::restyle).
pub fn parse(bytes: &[u8], ego: bool) -> Result<ModelData<'_>, String> {
    parse_with_rig(bytes, ego, None)
}

pub fn parse_with_rig<'a>(bytes: &'a [u8], ego: bool, rig: Option<&mut super::wheels::Rig>) -> Result<ModelData<'a>, String> {
    parse_placed(bytes, ego, rig, Mat4::IDENTITY)
}

/// A visitor's own GLB. One with this renderer's wheel mounts is used as it
/// is. Any other is fitted: glTF cars face +Z (or lie along X), ours face -Z,
/// centred on the ground, and one in other units is scaled to a car's length.
/// `flip` turns a fitted model that still ends up backwards.
pub fn parse_custom(bytes: &[u8], flip: bool) -> Result<(ModelData<'_>, super::wheels::Rig), String> {
    let mut rig = super::wheels::Rig::default();
    let data = parse_with_rig(bytes, true, Some(&mut rig))?;
    if rig.mounted() {
        return Ok((data, rig));
    }
    let yaw = if data.size().x > data.size().z { 90f32 } else { 180. } + if flip { 180. } else { 0. };
    let turn = Mat4::from_rotation_y(yaw.to_radians());
    let corners = [data.min, data.max].map(|v| turn.transform_point3(v));
    let (min, max) = (corners[0].min(corners[1]), corners[0].max(corners[1]));
    let length = max.z - min.z;
    if !length.is_finite() || length < 1e-6 {
        return Err("The model is flat".into());
    }
    let scale = if (3.0..6.5).contains(&length) { 1. } else { 4.7 / length };
    let shift = Vec3::new(-(min.x + max.x) / 2., -min.y, -(min.z + max.z) / 2.);
    let root = Mat4::from_scale(Vec3::splat(scale)) * Mat4::from_translation(shift) * turn;
    let mut rig = super::wheels::Rig::default();
    let data = parse_placed(bytes, false, Some(&mut rig), root)?;
    rig.assume_axles(data.min, data.max);
    Ok((data, rig))
}

fn parse_placed<'a>(bytes: &'a [u8], ego: bool, mut rig: Option<&mut super::wheels::Rig>, root_transform: Mat4) -> Result<ModelData<'a>, String> {
    let glb = gltf::Glb::from_slice(bytes).map_err(|e| e.to_string())?;
    let blob: &[u8] = match glb.bin {
        Some(Cow::Borrowed(b)) => b,
        Some(Cow::Owned(_)) => return Err("unexpected owned GLB chunk".into()),
        None => &[],
    };
    let mut root: gltf::json::Root = gltf::json::deserialize::from_slice(&glb.json).map_err(|e| e.to_string())?;
    // We decode quantized attributes ourselves (KHR_mesh_quantization).
    root.extensions_required.retain(|e| e != "KHR_mesh_quantization");
    if let Some(ext) = root.extensions_required.first() {
        return Err(format!("unsupported glTF extension {ext}"));
    }
    let doc = gltf::Document::from_json(root).map_err(|e| e.to_string())?;

    let view_bytes = |view: &gltf::buffer::View| -> Result<&[u8], String> {
        if view.buffer().index() != 0 || !matches!(view.buffer().source(), gltf::buffer::Source::Bin) {
            return Err("external buffers unsupported".into());
        }
        blob.get(view.offset()..view.offset() + view.length()).ok_or_else(|| "buffer view out of range".into())
    };

    let mut images: Vec<Image> = Vec::new();
    for image in doc.images() {
        let gltf::image::Source::View { view, mime_type } = image.source() else {
            return Err("external images unsupported".into());
        };
        let mime = match mime_type {
            "image/png" => "image/png",
            "image/jpeg" => "image/jpeg",
            "image/webp" => "image/webp",
            other => return Err(format!("unsupported image type {other}")),
        };
        images.push(Image { bytes: view_bytes(&view)?, mime, srgb: false });
    }
    let mut materials = Vec::new();
    for m in doc.materials() {
        let pbr = m.pbr_metallic_roughness();
        let name = m.name().unwrap_or_default().to_string();
        let role = Role::from_extras(extras_role(m.extras()).as_deref(), &name);
        let image_of = |t: gltf::Texture| t.source().index();
        let base_texture = pbr.base_color_texture().map(|t| image_of(t.texture()));
        let occlusion = m.occlusion_texture();
        let mr = pbr.metallic_roughness_texture();
        let orm_texture = occlusion.as_ref().map(|t| image_of(t.texture())).or(mr.as_ref().map(|t| image_of(t.texture())));
        if let Some(i) = base_texture {
            images[i].srgb = true;
        }
        let params = MaterialParams {
            name,
            role,
            base: pbr.base_color_factor(),
            metallic: pbr.metallic_factor(),
            roughness: pbr.roughness_factor(),
            occlusion: occlusion.as_ref().map_or(0.0, |o| o.strength()),
            orm_pbr: mr.is_some(),
            unlit: m.unlit(),
            alpha: if m.alpha_mode() == gltf::material::AlphaMode::Blend { Alpha::Blend } else { Alpha::Opaque },
            double_sided: m.double_sided(),
            base_texture,
            orm_texture,
            ..Default::default()
        };
        materials.push(params.restyle(ego));
    }
    // Primitives without a material use glTF's default.
    let default_material = materials.len();
    materials.push(MaterialParams { roughness: 1.0, ..Default::default() });

    let mut parts = Vec::new();
    let (mut min, mut max) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
    let scene = doc.default_scene().or_else(|| doc.scenes().next()).ok_or("GLB has no scene")?;
    let mut stack: Vec<_> = scene.nodes().map(|n| (n, root_transform, 0)).collect();
    while let Some((node, parent, joint)) = stack.pop() {
        let world = parent * Mat4::from_cols_array_2d(&node.transform().matrix());
        let joint = rig.as_deref_mut().map_or(0, |r| {
            r.panel(&node, parent, world).unwrap_or_else(|| r.mount(node.name().unwrap_or_default(), world, joint))
        });
        stack.extend(node.children().map(|c| (c, world, joint)));
        let Some(mesh) = node.mesh() else { continue };
        for prim in mesh.primitives() {
            if prim.mode() != gltf::mesh::Mode::Triangles {
                continue;
            }
            let material = prim.material().index().unwrap_or(default_material);
            let mut part = primitive(&prim, world, material, &view_bytes)?;
            // The generated shells have a second triangle list. External
            // and older models can always use the regular mesh.
            if materials[material].role == Role::Shell && world.determinant() > 0. {
                part.far = (|| {
                    #[derive(serde::Deserialize)]
                    struct Extra {
                        #[serde(rename = "farIndices")]
                        far: usize,
                    }
                    let extra: Extra = serde_json::from_str(prim.extras().as_ref()?.get()).ok()?;
                    let accessor = doc.accessors().nth(extra.far)?;
                    let bytes = stream(&accessor, &view_bytes).ok()?.borrow_as(DataType::U16, 1, false, 2)?;
                    let valid = !bytes.is_empty() && bytes.len().is_multiple_of(6) && bytes.len() / 2 < part.index_count as usize
                        && bytes.as_chunks::<2>().0.iter().all(|&i| u32::from(u16::from_le_bytes(i)) < part.vertex_count);
                    valid.then_some(Cow::Borrowed(bytes))
                })();
            }
            let (lo, hi) = bounds(&part.positions);
            if let Some(r) = rig.as_deref_mut() {
                r.part(joint, lo, hi);
            }
            if materials[material].role != Role::Ground {
                min = min.min(lo);
                max = max.max(hi);
            }
            parts.push(part);
        }
    }
    if parts.is_empty() {
        return Err("GLB has no triangles".into());
    }
    if min.x > max.x {
        (min, max) = (Vec3::ZERO, Vec3::ZERO);
    }
    Ok(ModelData { parts, materials, images, min, max })
}

/// `{"role":"paint",…}` → "paint", without pulling in a JSON value type.
fn extras_role(extras: &gltf::json::Extras) -> Option<String> {
    let raw = extras.as_ref()?.get();
    let rest = &raw[raw.find("\"role\"")? + 6..];
    let rest = rest.trim_start().strip_prefix(':')?.trim_start().strip_prefix('"')?;
    Some(rest[..rest.find('"')?].to_string())
}

struct Stream<'a> {
    bytes: &'a [u8],
    stride: usize,
    count: usize,
    data_type: DataType,
    dims: usize,
    normalized: bool,
}

impl<'a> Stream<'a> {
    fn component(&self, i: usize, c: usize) -> f32 {
        let size = self.data_type.size();
        let at = i * self.stride + c * size;
        let b = &self.bytes[at..at + size];
        let n = self.normalized;
        match self.data_type {
            DataType::F32 => f32::from_le_bytes([b[0], b[1], b[2], b[3]]),
            DataType::I8 if n => (f32::from(b[0] as i8) / 127.0).max(-1.0),
            DataType::I8 => f32::from(b[0] as i8),
            DataType::U8 if n => f32::from(b[0]) / 255.0,
            DataType::U8 => f32::from(b[0]),
            DataType::I16 if n => (f32::from(i16::from_le_bytes([b[0], b[1]])) / 32767.0).max(-1.0),
            DataType::I16 => f32::from(i16::from_le_bytes([b[0], b[1]])),
            DataType::U16 if n => f32::from(u16::from_le_bytes([b[0], b[1]])) / 65535.0,
            DataType::U16 => f32::from(u16::from_le_bytes([b[0], b[1]])),
            DataType::U32 => u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f32,
        }
    }

    fn vec<const N: usize>(&self, i: usize) -> [f32; N] {
        std::array::from_fn(|c| if c < self.dims { self.component(i, c) } else { 0.0 })
    }

    /// The stream as-is when it is tightly laid out as `data_type` × `dims`
    /// with `stride` bytes per element.
    fn borrow_as(&self, data_type: DataType, dims: usize, normalized: bool, stride: usize) -> Option<&'a [u8]> {
        (self.data_type == data_type
            && self.dims == dims
            && self.normalized == normalized
            && self.stride == stride
            && self.bytes.len() >= self.count * stride)
            .then(|| &self.bytes[..self.count * stride])
    }
}

fn stream<'a>(
    accessor: &gltf::Accessor,
    view_bytes: &impl Fn(&gltf::buffer::View) -> Result<&'a [u8], String>,
) -> Result<Stream<'a>, String> {
    if accessor.sparse().is_some() {
        return Err("sparse accessors unsupported".into());
    }
    let view = accessor.view().ok_or("accessor without buffer view")?;
    let dims = match accessor.dimensions() {
        Dimensions::Scalar => 1,
        Dimensions::Vec2 => 2,
        Dimensions::Vec3 => 3,
        Dimensions::Vec4 => 4,
        _ => return Err("matrix accessors unsupported".into()),
    };
    let element = accessor.data_type().size() * dims;
    let stride = view.stride().unwrap_or(element);
    let bytes = view_bytes(&view)?.get(accessor.offset()..).ok_or("accessor out of range")?;
    let count = accessor.count();
    if count > 0 && bytes.len() < (count - 1) * stride + element {
        return Err("accessor out of range".into());
    }
    Ok(Stream { bytes, stride, count, data_type: accessor.data_type(), dims, normalized: accessor.normalized() })
}

fn primitive<'a>(
    prim: &gltf::Primitive,
    world: Mat4,
    material: usize,
    view_bytes: &impl Fn(&gltf::buffer::View) -> Result<&'a [u8], String>,
) -> Result<Part<'a>, String> {
    let get = |semantic: gltf::Semantic| prim.get(&semantic).map(|a| stream(&a, view_bytes)).transpose();
    let pos = get(gltf::Semantic::Positions)?.ok_or("primitive without positions")?;
    let count = pos.count;
    let identity = world == Mat4::IDENTITY;
    let positions = match pos.borrow_as(DataType::F32, 3, false, 12).filter(|_| identity) {
        Some(b) => Cow::Borrowed(b),
        None => Cow::Owned(
            (0..count)
                .flat_map(|i| world.transform_point3(Vec3::from(pos.vec::<3>(i))).to_array())
                .flat_map(f32::to_le_bytes)
                .collect(),
        ),
    };
    let normal_matrix = Mat3::from_mat4(world).inverse().transpose();
    let normals = match get(gltf::Semantic::Normals)? {
        Some(n) if n.count == count => match n.borrow_as(DataType::I8, 3, true, 4).filter(|_| identity) {
            Some(b) => Cow::Borrowed(b),
            None => Cow::Owned(
                (0..count)
                    .flat_map(|i| snorm8(normal_matrix * Vec3::from(n.vec::<3>(i))))
                    .collect(),
            ),
        },
        // Flat-up normals for unlit quads and odd exports.
        _ => Cow::Owned([0u8, 127, 0, 0].repeat(count)),
    };
    let uvs = match get(gltf::Semantic::TexCoords(0))? {
        Some(t) if t.count == count => Some(match t.borrow_as(DataType::F32, 2, false, 8) {
            Some(b) => Cow::Borrowed(b),
            None => Cow::Owned((0..count).flat_map(|i| t.vec::<2>(i)).flat_map(f32::to_le_bytes).collect()),
        }),
        _ => None,
    };
    let (mut indices, index_u32, index_count) = match prim.indices() {
        Some(a) => {
            let s = stream(&a, view_bytes)?;
            let n = s.count;
            if let Some(b) = s.borrow_as(DataType::U16, 1, false, 2) {
                (Cow::Borrowed(b), false, n)
            } else if let Some(b) = s.borrow_as(DataType::U32, 1, false, 4) {
                (Cow::Borrowed(b), true, n)
            } else {
                let wide = count > usize::from(u16::MAX);
                let idx = (0..n).map(|i| s.component(i, 0) as u32);
                let bytes = if wide {
                    idx.flat_map(u32::to_le_bytes).collect()
                } else {
                    idx.flat_map(|v| (v as u16).to_le_bytes()).collect()
                };
                (Cow::Owned(bytes), wide, n)
            }
        }
        None => (Cow::Owned((0..count as u32).flat_map(u32::to_le_bytes).collect()), true, count),
    };
    // Baking a reflected mount (notably Model Y right doors) reverses
    // triangle winding. Restore the front face for lighting and culling.
    if world.determinant() < 0.0 {
        reverse_winding(indices.to_mut(), index_u32);
    }
    let max_index = if index_u32 { u32::MAX } else { u32::from(u16::MAX) };
    if count == 0 || count as u64 > u64::from(max_index) + 1 {
        return Err("primitive vertex count out of range".into());
    }
    Ok(Part {
        positions,
        normals,
        uvs,
        indices,
        far: None,
        index_u32,
        index_count: index_count as u32,
        vertex_count: count as u32,
        material,
    })
}

fn reverse_winding(indices: &mut [u8], wide: bool) {
    let stride = if wide { 4 } else { 2 };
    for triangle in indices.chunks_exact_mut(3 * stride) {
        triangle[stride..].rotate_left(stride);
    }
}

fn snorm8(n: Vec3) -> [u8; 4] {
    let n = n.normalize_or(Vec3::Y);
    let q = |v: f32| ((v * 127.0).round() as i8) as u8;
    [q(n.x), q(n.y), q(n.z), 0]
}

fn bounds(positions: &[u8]) -> (Vec3, Vec3) {
    let mut min = Vec3::splat(f32::MAX);
    let mut max = Vec3::splat(f32::MIN);
    for p in positions.chunks_exact(12) {
        let v = Vec3::from(std::array::from_fn::<f32, 3, _>(|c| {
            f32::from_le_bytes([p[c * 4], p[c * 4 + 1], p[c * 4 + 2], p[c * 4 + 3]])
        }));
        min = min.min(v);
        max = max.max(v);
    }
    (min, max)
}

/// Test models: the generic ones, and on request the car's own. Those stay
/// outside the repository: `FSDVIZ_FIRMWARE_MODELS=<dir with model3.glb,
/// model3h.glb, modely.glb and modelyj.glb> cargo test firmware -- --ignored`.
#[cfg(test)]
pub mod models {
    pub const CAR: &str = "car";
    pub const TRAFFIC: [&str; 12] = ["sedan", "suv", "pickup", "van", "truck", "minivan", "bus", "police", "ambulance", "schoolbus", "fire", "garbage"];
    /// Built from scratch, without a distant copy.
    pub const MACHINES: [&str; 2] = ["construction", "sweeper"];

    pub fn generic(name: &str) -> Vec<u8> {
        read(concat!(env!("CARGO_MANIFEST_DIR"), "/../assets/models"), name)
    }

    pub fn firmware(name: &str) -> Vec<u8> {
        read(&std::env::var("FSDVIZ_FIRMWARE_MODELS").expect("FSDVIZ_FIRMWARE_MODELS"), name)
    }

    fn read(dir: &str, name: &str) -> Vec<u8> {
        let path = format!("{dir}/{name}.glb");
        std::fs::read(&path).unwrap_or_else(|e| panic!("{path}: {e}"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use super::models::{firmware, generic, CAR, MACHINES, TRAFFIC};

    #[test]
    fn traffic_models_borrow_their_streams() {
        for name in TRAFFIC.into_iter().chain(MACHINES).chain(["pedestrian"]) {
            let bytes = generic(name);
            let m = parse(&bytes, false).unwrap();
            assert!(!m.parts.is_empty(), "{name}");
            // All but the wheels, which their axles place.
            let borrowed = |b: &Cow<[u8]>| matches!(b, Cow::Borrowed(_));
            let largest = m.parts.iter().max_by_key(|p| p.vertex_count).unwrap();
            assert!(borrowed(&largest.positions) && borrowed(&largest.normals), "{name} copied");
            for p in &m.parts {
                assert_eq!(p.positions.len(), p.vertex_count as usize * 12);
                assert_eq!(p.normals.len(), p.vertex_count as usize * 4);
                let isize = if p.index_u32 { 4 } else { 2 };
                assert_eq!(p.indices.len(), p.index_count as usize * isize);
                assert!(p.material < m.materials.len());
            }
            let size = m.size();
            assert!(size.min_element() > 0.2 && size.max_element() < 20.0, "{name} size {size:?}");
            // Vehicles are longer (Z) than wide (X).
            if name != "pedestrian" {
                assert!(size.z > size.x, "{name} size {size:?}");
            }
            assert!(m.images.iter().all(|i| i.mime == "image/webp"));
        }
    }

    #[test]
    fn generic_car_is_a_car() {
        let bytes = generic(CAR);
        is_a_car(CAR, &bytes);
        // It casts its shadow with far fewer triangles.
        let m = parse(&bytes, true).unwrap();
        let shells = || m.parts.iter().filter(|p| m.materials[p.material].role == Role::Shell);
        let cast: u32 = shells().map(|p| p.far.as_ref().map_or(p.index_count, |far| far.len() as u32 / 2)).sum();
        assert!(3 * cast < shells().map(|p| p.index_count).sum(), "{cast}");
    }

    #[test]
    #[ignore = "needs FSDVIZ_FIRMWARE_MODELS"]
    fn firmware_models_are_cars() {
        for name in ["model3", "modely", "model3h", "modelyj"] {
            let bytes = firmware(name);
            is_a_car(name, &bytes);
            let m = parse(&bytes, true).unwrap();
            assert!(m.materials.iter().any(|mat| mat.alpha == Alpha::Blend), "{name}: no glass");
        }
    }

    fn is_a_car(name: &str, bytes: &[u8]) {
        {
            let m = parse(bytes, true).unwrap();
            let size = m.size();
            // A car is ~4.7 m long, ~1.9-2.1 m wide (mirrors), ~1.45-1.65 m tall.
            assert!((4.4..5.1).contains(&size.z), "{name} length {size:?}");
            assert!((1.7..2.4).contains(&size.x), "{name} width {size:?}");
            assert!((1.3..1.8).contains(&size.y), "{name} height {size:?}");
            assert!(m.images.iter().any(|i| i.srgb) && m.images.iter().any(|i| !i.srgb));
            assert!(m.min.y > -0.1 && m.min.y < 0.1, "{name} not on the ground: {:?}", m.min);
            assert!(m.materials.iter().any(|mat| mat.paint), "{name}: no paint");
            assert!(m.triangles() > 10_000, "{name}");
        }
    }

    #[test]
    fn panels_follow_their_hinges() {
        hinges(CAR, &generic(CAR));
    }

    #[test]
    #[ignore = "needs FSDVIZ_FIRMWARE_MODELS"]
    fn firmware_panels_follow_their_hinges() {
        for name in ["model3", "model3h", "modely", "modelyj"] {
            hinges(name, &firmware(name));
        }
    }

    fn hinges(name: &str, bytes: &[u8]) {
        {
            let mut rig = crate::render::wheels::Rig::default();
            let data = parse_with_rig(bytes, true, Some(&mut rig)).unwrap();
            let mut joints = rig.transforms([0.; 4], 0.);
            rig.articulate(&mut joints, 127, 0.);
            for (i, m) in joints.iter().enumerate().skip(8) {
                assert!(rig.parts.contains(&i) && m.is_finite() && *m != Mat4::IDENTITY, "{name} joint {i}");
            }
            for (door, side) in [(8, -1.), (9, 1.), (10, -1.), (11, 1.)] {
                let part = rig.parts.iter().position(|&j| j == door).unwrap();
                let (lo, hi) = data.parts[part].bounds();
                let middle = (lo + hi) * 0.5;
                let moved = joints[door].transform_point3(middle).x - middle.x;
                assert!(moved * side > 0.2, "{name} door {door} swings out, not {moved}");
            }
            let open = joints[13];
            rig.articulate(&mut joints, 128 << 8, 400.);
            assert_ne!(joints[13], open);
            assert_ne!(joints[13], Mat4::IDENTITY);
            let mut closed = rig.transforms([0.; 4], 0.);
            rig.articulate(&mut closed, 0, 800.);
            assert!(closed[8..].iter().all(|m| *m == Mat4::IDENTITY));
        }
    }

    #[test]
    fn a_visitors_model_is_fitted_to_the_road() {
        // Ours, exported by someone else: in centimetres, off centre, facing
        // glTF's +Z and without names for the wheels.
        let ours = generic(CAR);
        let (data, rig) = parse_custom(&ours, true).unwrap();
        assert!(rig.mounted(), "used as it is, whatever `flip` says");
        assert_eq!((data.min, data.max), { let m = parse(&ours, true).unwrap(); (m.min, m.max) });
        // Its lamps come with its texture.
        assert_eq!(crate::render::layers::indicators::detect(&data), None);
        assert!(data.materials.iter().any(|m| m.lamp.surface == crate::render::material::Lamp::SHELL));

        let node = |body: &str| {
            // One box, 100 units wide, 60 high and 200 long, its nose (+Z) lower.
            let v: [[f32; 3]; 8] = [
                [0., 0., 0.], [100., 0., 0.], [100., 60., 0.], [0., 60., 0.],
                [0., 0., 200.], [100., 0., 200.], [100., 20., 200.], [0., 20., 200.],
            ];
            let index: [u16; 36] = [0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 3, 7, 6, 3, 6, 2, 0, 4, 7, 0, 7, 3, 1, 2, 6, 1, 6, 5];
            let mut bin = bytemuck::cast_slice::<_, u8>(&v).to_vec();
            bin.extend_from_slice(bytemuck::cast_slice(&index));
            let mut json = format!(
                r#"{{"asset":{{"version":"2.0"}},"scenes":[{{"nodes":[0]}}],"nodes":[{{"mesh":0{body}}}],"meshes":[{{"primitives":[{{"attributes":{{"POSITION":0}},"indices":1}}]}}],"buffers":[{{"byteLength":168}}],"bufferViews":[{{"buffer":0,"byteLength":96}},{{"buffer":0,"byteOffset":96,"byteLength":72}}],"accessors":[{{"bufferView":0,"componentType":5126,"count":8,"type":"VEC3","min":[0,0,0],"max":[100,60,200]}},{{"bufferView":1,"componentType":5123,"count":36,"type":"SCALAR"}}]}}"#
            );
            while json.len() % 4 != 0 { json.push(' '); }
            let mut out = b"glTF".to_vec();
            for n in [2, 28 + json.len() + bin.len(), json.len()] { out.extend((n as u32).to_le_bytes()); }
            out.extend(b"JSON");
            out.extend(json.bytes());
            out.extend((bin.len() as u32).to_le_bytes());
            out.extend(b"BIN\0");
            out.extend(bin);
            out
        };
        let nose = |m: &ModelData| {
            // The roof slopes to the nose: the highest corners are at the tail.
            let p = &m.parts[0].positions;
            let top = p.chunks_exact(12).map(bytemuck::pod_read_unaligned::<[f32; 3]>).max_by(|a, b| a[1].total_cmp(&b[1])).unwrap();
            -top[2].signum()
        };
        // Along Z, and turned to lie along X.
        for body in ["", r#","rotation":[0,0.70710678,0,0.70710678]"#] {
            let bytes = node(body);
            let (m, rig) = parse_custom(&bytes, false).unwrap();
            assert!((m.size().z - 4.7).abs() < 1e-3 && (m.size().x - 2.35).abs() < 1e-3, "{:?}", m.size());
            assert!(m.min.y.abs() < 1e-4 && (m.min.x + m.max.x).abs() < 1e-3 && (m.min.z + m.max.z).abs() < 1e-3);
            assert_eq!(nose(&m), -1., "the nose faces -Z");
            assert!((-1.6..-1.2).contains(&rig.body_z()));
            assert!(rig.contacts(&rig.transforms([1.; 4], 90.)).is_none());
            assert_eq!(crate::render::layers::indicators::detect(&m), None);
            let (back, _) = parse_custom(&bytes, true).unwrap();
            assert_eq!(nose(&back), 1.);
        }
    }

    #[test]
    #[ignore = "needs FSDVIZ_FIRMWARE_MODELS"]
    fn firmware_plate_is_centred_on_the_rear_of_each_body() {
        for (name, model_y, refresh) in [
            ("model3", false, false), ("model3h", false, true), ("modely", true, false), ("modelyj", true, true),
        ] {
            let bytes = firmware(name);
            let mut m = parse(&bytes, true).unwrap();
            m.rear_plate(b"preview", model_y, refresh);
            let part = m.parts.last().unwrap();
            let (min, max) = part.bounds();
            assert_eq!((min.x, max.x), (-0.25, 0.25));
            assert!(min.z > m.max.z - 0.15 && max.z < m.max.z, "{name}");
            assert!((0.100..=0.110).contains(&(max.y - min.y)));
            let material = &m.materials[part.material];
            assert_eq!(m.images[material.base_texture.unwrap()].bytes, b"preview");
        }
    }

    #[test]
    fn mirrored_mounts_reverse_whole_indices_per_triangle() {
        let mut narrow = [1u16, 300, 400, 2, 3, 4];
        reverse_winding(bytemuck::cast_slice_mut(&mut narrow), false);
        assert_eq!(narrow, [1, 400, 300, 2, 4, 3]);
        let mut wide = [1u32, 80000, 20000];
        reverse_winding(bytemuck::cast_slice_mut(&mut wide), true);
        assert_eq!(wide, [1, 20000, 80000]);
    }

    #[test]
    fn extras_role_reads_raw_json() {
        let raw = gltf::json::extras::RawValue::from_string(r#"{"x":1, "role" : "glass"}"#.into()).unwrap();
        assert_eq!(extras_role(&Some(raw)).as_deref(), Some("glass"));
        assert_eq!(extras_role(&None), None);
    }

    #[test]
    fn procedural_parts() {
        let quad = Part::from_arrays(
            &[[-1.0, 0.0, -1.0], [1.0, 0.0, -1.0], [1.0, 0.0, 1.0], [-1.0, 0.0, 1.0]],
            &[[0.0, 1.0, 0.0]; 4],
            &[],
            &[0, 2, 1, 0, 3, 2],
        );
        assert_eq!((quad.vertex_count, quad.index_count, quad.index_u32), (4, 6, false));
        assert_eq!(quad.indices.len(), 12);
        assert_eq!(&quad.normals[..4], &[0, 127, 0, 0]);
        assert!(quad.uvs.is_none());
        assert_eq!(quad.bounds(), (Vec3::new(-1.0, 0.0, -1.0), Vec3::new(1.0, 0.0, 1.0)));
    }

    #[test]
    fn rejects_garbage() {
        assert!(parse(b"not a glb", false).is_err());
        let mut bytes = generic("pedestrian");
        bytes.truncate(bytes.len() / 2);
        assert!(parse(&bytes, false).is_err());
    }
}
