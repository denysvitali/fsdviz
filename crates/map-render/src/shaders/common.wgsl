// Shared by every pipeline (pipelines.rs prepends it). Places are relative to
// the eye: x east, y up, z south.
struct Frame {
    clip: mat4x4f,
    unclip: mat4x4f,
    // To the atlas of shadows, by cascade. Depth is 0 at the sun.
    shadow: array<mat4x4f, 2>,
    // To metres that stay put on the ground.
    ground: mat4x4f,
    // Toward the sun. w: how dark shadows are, 0 without any.
    sun: vec4f,
    // Where cards look in a shadow pass, else 0. w: 1 when set.
    facing: vec4f,
    // Shadow texels in metres by cascade, one over the atlas's width, and
    // where the last cascade starts to fade.
    texel: vec4f,
    // Metres from the eye down to the land beyond the tiles, 1 to encode
    // sRGB here, radians a pixel covers, debug mode.
    look: vec4f,
}

@group(0) @binding(0) var<uniform> frame: Frame;
@group(0) @binding(1) var noise_map: texture_2d<f32>;
@group(0) @binding(2) var leaf_map: texture_2d<f32>;
@group(0) @binding(3) var tiled: sampler;
@group(1) @binding(0) var shadow_map: texture_depth_2d;
@group(1) @binding(1) var shadow_sampler: sampler_comparison;

const PI: f32 = 3.14159265;
const SUN: vec3f = vec3f(2.55, 2.36, 2.04);
const SKY_FILL: vec3f = vec3f(0.62, 0.74, 0.95);
const GROUND_FILL: vec3f = vec3f(0.36, 0.33, 0.28);
const ZENITH: vec3f = vec3f(0.075, 0.215, 0.52);
const HORIZON: vec3f = vec3f(0.47, 0.64, 0.83);
const HAZE: vec3f = vec3f(0.43, 0.575, 0.745);
const EARTH: f32 = 6371000.0;

// Value noise in four channels, 0..1. Whole numbers of `p` are its texels.
// `foot` is the pixel's size in the units of `p`.
fn noise4(p: vec2f, foot: f32) -> vec4f {
    let i = floor(p);
    let f = p - i;
    let at = i + f * f * (3.0 - 2.0 * f);
    return textureSampleLevel(noise_map, tiled, (at + 0.5) / 256.0, log2(max(foot, 1.0)) + 0.4 * step(1.0, foot));
}

fn noise(p: vec2f, foot: f32) -> f32 {
    return noise4(p, foot).x;
}

// -0.5..0.5, gone where it is finer than a pixel. `size` in metres.
fn patches(p: vec2f, size: f32, foot: f32) -> f32 {
    let f = foot / size;
    if (f > 1.6) { return 0.0; }
    return (noise(p / size, f) - 0.5) * (1.0 - smoothstep(0.7, 1.6, f));
}

fn hash(p: vec2f) -> f32 {
    let i = vec2u(vec2i(floor(p)));
    var h = i.x * 0x9e3779b1u ^ i.y * 0x85ebca77u;
    h = (h ^ (h >> 15u)) * 0xc2b2ae3du;
    return f32((h ^ (h >> 13u)) & 0xffffffu) / 16777215.0;
}

fn hash3(a: f32, b: f32, c: f32) -> f32 {
    return hash(vec2f(a + 57.0 * c, b + 131.0 * c));
}

fn linear(c: vec3f) -> vec3f {
    return select(pow((c + 0.055) / 1.055, vec3f(2.4)), c / 12.92, c <= vec3f(0.04045));
}

fn unpack_rgb(v: u32) -> vec3f {
    return linear(vec3f(f32((v >> 16u) & 255u), f32((v >> 8u) & 255u), f32(v & 255u)) / 255.0);
}

fn luma(c: vec3f) -> f32 {
    return dot(c, vec3f(0.2126, 0.7152, 0.0722));
}

// 1 between lo and hi.
fn within(x: f32, lo: f32, hi: f32, aa: f32) -> f32 {
    return smoothstep(lo - aa, lo + aa, x) * (1.0 - smoothstep(hi - aa, hi + aa, x));
}

fn boxed(p: vec2f, lo: vec2f, hi: vec2f, aa: vec2f) -> f32 {
    return within(p.x, lo.x, hi.x, aa.x) * within(p.y, lo.y, hi.y, aa.y);
}

// ------------------------------------------------------------------- light

fn sky(d: vec3f) -> vec3f {
    let up = max(d.y, 0.0);
    let toward = 0.5 + 0.5 * dot(d, frame.sun.xyz);
    let t2 = toward * toward;
    let t8 = t2 * t2 * t2 * t2;
    var c = mix(ZENITH, HORIZON, exp2(-up * 4.4));
    c = mix(c, HORIZON * vec3f(1.14, 1.10, 1.06), exp2(-up * 16.0) * 0.8);
    return c + vec3f(1.0, 0.86, 0.66) * (0.05 * t2 + 0.13 * t8 * t8 + 0.20 * pow(toward, 160.0));
}

fn haze_colour(d: vec3f) -> vec3f {
    let toward = 0.5 + 0.5 * dot(d, frame.sun.xyz);
    return HAZE + vec3f(0.17, 0.12, 0.05) * toward * toward * toward;
}

// The share of the air's colour over `d` metres.
fn haze(d: f32) -> f32 {
    return 1.0 - exp(-pow(d * 0.000115, 1.25));
}

fn shadow_at(c: u32, rel: vec3f, n: vec3f) -> vec4f {
    let p = rel + n * (frame.texel[c] * 1.6);
    return frame.shadow[c] * vec4f(p, 1.0);
}

fn inside(q: vec3f, c: u32) -> bool {
    let x = q.x * 2.0 - f32(c);
    return x > 0.004 && x < 0.996 && q.y > 0.004 && q.y < 0.996 && q.z < 1.0;
}

fn penumbra(q: vec3f) -> f32 {
    let s = frame.texel.z;
    let e = vec2f(s, 2.0 * s) * 0.75;
    return 0.25 * (textureSampleCompareLevel(shadow_map, shadow_sampler, q.xy + e * vec2f(-0.4, -1.0), q.z)
        + textureSampleCompareLevel(shadow_map, shadow_sampler, q.xy + e * vec2f(1.0, -0.4), q.z)
        + textureSampleCompareLevel(shadow_map, shadow_sampler, q.xy + e * vec2f(0.4, 1.0), q.z)
        + textureSampleCompareLevel(shadow_map, shadow_sampler, q.xy + e * vec2f(-1.0, 0.4), q.z));
}

// How much sun arrives, 0..1.
fn sunlit(rel: vec3f, n: vec3f) -> f32 {
    if (frame.sun.w <= 0.0) { return 1.0; }
    var light = 1.0;
    let near = shadow_at(0u, rel, n).xyz;
    if (inside(near, 0u)) {
        light = penumbra(near);
    } else {
        let far = shadow_at(1u, rel, n).xyz;
        if (!inside(far, 1u)) { return 1.0; }
        light = mix(penumbra(far), 1.0, smoothstep(frame.texel.w, frame.texel.w * 1.12, length(rel)));
    }
    return mix(1.0, light, frame.sun.w);
}

fn ambient(n: vec3f) -> vec3f {
    return mix(GROUND_FILL, SKY_FILL, n.y * 0.5 + 0.5) * 0.92;
}

fn lit(albedo: vec3f, n: vec3f, rel: vec3f, open: f32) -> vec3f {
    let facing = dot(n, frame.sun.xyz);
    var sun = 0.0;
    if (facing > 0.0) { sun = facing * sunlit(rel, n); }
    return albedo * (SUN * sun + ambient(n) * open);
}

// ------------------------------------------------------------------ output

// Keeps colours and rolls only the brightest off (Khronos PBR Neutral).
fn tone(c: vec3f) -> vec3f {
    let low = min(c.r, min(c.g, c.b));
    let x = c - select(0.04, low - 6.25 * low * low, low < 0.08) * 0.5;
    let peak = max(x.r, max(x.g, x.b));
    if (peak < 0.72) { return x; }
    let top = 1.0 - 0.0784 / (peak + 0.28 - 0.72);
    return mix(x * (top / peak), vec3f(top), 1.0 - 1.0 / (0.15 * (peak - top) + 1.0));
}

fn encoded(c: vec3f) -> vec4f {
    let t = clamp(tone(c * 0.92), vec3f(0.0), vec3f(1.0));
    if (frame.look.y < 0.5) { return vec4f(t, 1.0); }
    return vec4f(select(1.055 * pow(t, vec3f(1.0 / 2.4)) - 0.055, t * 12.92, t <= vec3f(0.0031308)), 1.0);
}

fn finished(c: vec3f, rel: vec3f) -> vec4f {
    let d = length(rel);
    return encoded(mix(c, haze_colour(rel / d), haze(d)));
}
