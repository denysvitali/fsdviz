// Slopes are wanted where a surface has them, whatever the ones beside it do.
diagnostic(off, derivative_uniformity);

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
    // To the map of what hides the sky, drawn from straight above. Depth is 0
    // at the top.
    cover: mat4x4f,
    // Its depth in metres, 0 without one, its radius, and the exposure.
    canopy: vec4f,
    // The host's light (light.rs): of the sun and how many lamps are lit, of
    // the sky and one over the reach of sight, from below, and what walls
    // send into the shade.
    sunlight: vec4f,
    skylight: vec4f,
    groundlight: vec4f,
    bounce: vec4f,
    haze: vec4f,
    // Tints the sky's photo.
    dome: vec4f,
}

@group(0) @binding(0) var<uniform> frame: Frame;
@group(0) @binding(1) var tiled: sampler;
@group(0) @binding(2) var noise_map: texture_2d<f32>;
@group(0) @binding(3) var leaf_map: texture_2d<f32>;
@group(0) @binding(4) var bark_map: texture_2d<f32>;
@group(0) @binding(5) var grain_map: texture_2d<f32>;
@group(0) @binding(6) var room_map: texture_2d<f32>;
@group(0) @binding(7) var turf_map: texture_2d<f32>;
@group(0) @binding(8) var sky_map: texture_2d<f32>;
@group(1) @binding(0) var shadow_map: texture_depth_2d;
@group(1) @binding(1) var shadow_sampler: sampler_comparison;
@group(1) @binding(2) var cover_map: texture_depth_2d;

const PI: f32 = 3.14159265;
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
    var h = (i.x * 0x9e3779b1u) ^ (i.y * 0x85ebca77u);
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

// The photographed sky, turned so that its sun is ours. `blur` counts halvings
// of the picture. Its hills lie below what is looked up.
fn sky(d: vec3f, blur: f32) -> vec3f {
    let up = asin(clamp(sqrt(d.y * d.y + 0.034), 0.0, 1.0)) / (0.5 * PI);
    let turn = atan2(d.z, d.x) - atan2(frame.sun.z, frame.sun.x);
    let edge = 0.6 * exp2(blur) / 512.0;
    return textureSampleLevel(sky_map, tiled, vec2f(0.6 + turn / (2.0 * PI), clamp(1.0 - up, edge, 1.0 - edge)), blur).rgb * frame.dome.rgb;
}

fn haze_colour(d: vec3f) -> vec3f {
    let toward = 0.5 + 0.5 * dot(d, frame.sun.xyz);
    return frame.haze.rgb + vec3f(0.11, 0.09, 0.05) * frame.sunlight.rgb * toward * toward * toward;
}

// The share of the air's colour over `d` metres.
fn haze(d: f32) -> f32 {
    return 1.0 - exp(-pow(d * frame.skylight.w, 1.25));
}

fn shadow_at(c: u32, rel: vec3f, n: vec3f) -> vec4f {
    let p = rel + n * (frame.texel[c] * 1.6);
    return frame.shadow[c] * vec4f(p, 1.0);
}

fn inside(q: vec3f, c: u32) -> bool {
    let x = q.x * 2.0 - f32(c);
    return x > 0.004 && x < 0.996 && q.y > 0.004 && q.y < 0.996 && q.z < 1.0;
}

fn penumbra(q: vec3f, wide: f32) -> f32 {
    let s = frame.texel.z;
    let e = vec2f(s, 2.0 * s) * wide;
    var light = 0.0;
    for (var i = 0u; i < 8u; i++) { light += textureSampleCompareLevel(shadow_map, shadow_sampler, q.xy + e * DISC[i], q.z); }
    return light / 8.0;
}

const DISC = array<vec2f, 8>(
    vec2f(0.10, -0.95), vec2f(0.88, -0.42), vec2f(-0.75, -0.52), vec2f(0.28, -0.24),
    vec2f(-0.34, 0.16), vec2f(0.72, 0.55), vec2f(-0.92, 0.42), vec2f(-0.02, 0.92),
);

// How much sun arrives, 0..1.
fn sunlit(rel: vec3f, n: vec3f) -> f32 {
    if (frame.sun.w <= 0.0) { return 1.0; }
    var light = 1.0;
    let near = shadow_at(0u, rel, n).xyz;
    if (inside(near, 0u)) {
        light = penumbra(near, 2.4);
    } else {
        let far = shadow_at(1u, rel, n).xyz;
        if (!inside(far, 1u)) { return 1.0; }
        light = mix(penumbra(far, 1.3), 1.0, smoothstep(frame.texel.w, frame.texel.w * 1.12, length(rel)));
    }
    return mix(1.0, light, frame.sun.w);
}

fn ambient(n: vec3f) -> vec3f {
    return mix(frame.groundlight.rgb, frame.skylight.rgb, n.y * 0.5 + 0.5);
}

const SPIRAL = array<vec2f, 8>(
    vec2f(0.5, 0.1), vec2f(-0.45, 0.75), vec2f(-0.55, -1.1), vec2f(1.35, -0.9),
    vec2f(1.5, 1.7), vec2f(-2.6, 0.9), vec2f(-1.2, -3.1), vec2f(3.7, 0.6),
);

// The light of the sky, less what walls and crowns hide of it, and what they
// send back instead.
fn skylight(rel: vec3f, n: vec3f, open: f32) -> vec3f {
    let o = openness(rel, n);
    return (ambient(n) * o.x + frame.bounce.rgb * (1.0 - o.x)) * o.y * open;
}

// The share of the sky seen from here past walls and crowns, 1 for all, and
// how much a corner close by darkens.
fn openness(rel: vec3f, n: vec3f) -> vec2f {
    let depth = frame.canopy.x;
    if (depth <= 0.0) { return vec2f(1.0); }
    let at = (frame.cover * vec4f(rel + n * 0.3, 1.0)).xyz;
    let rim = max(abs(at.x - 0.5), abs(at.y - 0.5)) * 2.0;
    if (rim > 0.96) { return vec2f(1.0); }
    var seen = 0.0;
    var near = 0.0;
    for (var i = 0u; i < 8u; i++) {
        let step = SPIRAL[i];
        // What is farther away must be higher to hide as much.
        let off = (step + n.xz * length(step)) * vec2f(0.5, 0.5) / frame.canopy.y;
        let free = textureSampleCompareLevel(cover_map, shadow_sampler, at.xy + off, at.z - (0.35 + 0.7 * length(step)) / depth);
        seen += free;
        if (i < 4u) { near += free; }
    }
    return mix(vec2f(1.0), vec2f(seen / 8.0, 0.72 + 0.28 * near / 4.0), (1.0 - smoothstep(0.8, 0.96, rim)) * frame.sun.w);
}

fn lit(albedo: vec3f, n: vec3f, rel: vec3f, open: f32) -> vec3f {
    let facing = dot(n, frame.sun.xyz);
    var sun = 0.0;
    if (facing > 0.0) { sun = facing * sunlit(rel, n); }
    return albedo * (frame.sunlight.rgb * sun + skylight(rel, n, open));
}

// ------------------------------------------------------------------ output

// Keeps colours and rolls only the brightest off (Khronos PBR Neutral).
fn tone(c: vec3f) -> vec3f {
    let low = min(c.r, min(c.g, c.b));
    let x = c - select(0.04, low - 6.25 * low * low, low < 0.08);
    let peak = max(x.r, max(x.g, x.b));
    if (peak < 0.76) { return x; }
    let top = 1.0 - 0.0576 / (peak + 0.24 - 0.76);
    return mix(x * (top / peak), vec3f(top), 1.0 - 1.0 / (0.15 * (peak - top) + 1.0));
}

fn written(c: vec3f) -> vec4f {
    let t = clamp(c, vec3f(0.0), vec3f(1.0));
    if (frame.look.y < 0.5) { return vec4f(t, 1.0); }
    return vec4f(select(1.055 * pow(t, vec3f(1.0 / 2.4)) - 0.055, t * 12.92, t <= vec3f(0.0031308)), 1.0);
}

fn encoded(c: vec3f) -> vec4f {
    return written(tone(c * frame.canopy.z));
}

fn finished(c: vec3f, rel: vec3f) -> vec4f {
    let d = length(rel);
    return encoded(mix(c, haze_colour(rel / d), haze(d)));
}
