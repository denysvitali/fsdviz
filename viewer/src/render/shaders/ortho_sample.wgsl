// The aerial photo around the car (render/layers/orthophoto.rs), placed
// by the registration: roofs show it (the near level where it covers,
// about the ground's resolution), walls take the far level's average.
struct Placement {
    m: vec4f,      // scene (dx, dz) → (du, dv)
    origin: vec4f, // scene (x, z) of uv 0, -, -
}

struct Ortho {
    near: Placement,
    far: Placement,
    look: vec4f,   // roof opacity, wall tint, wall mip level (far), -
}

@group(1) @binding(10) var<uniform> ortho: Ortho;
@group(1) @binding(11) var ortho_near: texture_2d<f32>;
@group(1) @binding(12) var ortho_far: texture_2d<f32>;
@group(1) @binding(13) var ortho_sampler: sampler;

fn ortho_uv(l: Placement, p: vec2f) -> vec2f {
    let d = p - l.origin.xy;
    return vec2f(dot(l.m.xy, d), dot(l.m.zw, d));
}

fn inside(uv: vec2f) -> f32 {
    return f32(all(uv >= vec2f(0.0)) && all(uv <= vec2f(1.0)));
}

// The photo's colour as a roof albedo: aerial.wgsl's tone (a little
// greyer, flatter and darker than the raw photo).
fn photo_albedo(texel: vec3f) -> vec3f {
    let grey = dot(texel, vec3f(0.2126, 0.7152, 0.0722));
    return mix(mix(vec3f(grey), texel, 0.8), vec3f(0.18), 0.12) * 0.85;
}
