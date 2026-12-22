// Aerial tiles composited into the roof photo (render/layers/orthophoto.rs):
// one instance per tile, its clip rectangle (north up) and uv rectangle.
// Standalone: no scene.wgsl, the aerial tile's photo in group 0.

@group(0) @binding(0) var photo: texture_2d<f32>;
@group(0) @binding(1) var photo_sampler: sampler;

struct RoofPhotoOut {
    @builtin(position) clip: vec4f,
    @location(0) uv: vec2f,
}

@vertex
fn vs_roof_photo(@builtin(vertex_index) i: u32, @location(0) rect: vec4f, @location(1) uv: vec4f) -> RoofPhotoOut {
    var corners = array<vec2f, 6>(vec2f(0.0, 0.0), vec2f(0.0, 1.0), vec2f(1.0, 0.0), vec2f(1.0, 0.0), vec2f(0.0, 1.0), vec2f(1.0, 1.0));
    let t = corners[i];
    var out: RoofPhotoOut;
    out.clip = vec4f(mix(rect.xy, rect.zw, t), 0.0, 1.0);
    out.uv = mix(uv.xy, uv.zw, t);
    return out;
}

@fragment
fn fs_roof_photo(in: RoofPhotoOut) -> @location(0) vec4f {
    return vec4f(textureSample(photo, photo_sampler, in.uv).rgb, 1.0);
}
