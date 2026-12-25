// Bloom, vignette and dither (render/renderer/post.rs). Colours are
// display-encoded throughout: the scene has been tone mapped.

@group(0) @binding(0) var<uniform> grade: vec4f; // strength, threshold, vignette, -
@group(0) @binding(1) var source: texture_2d<f32>;
@group(0) @binding(2) var bloom: texture_2d<f32>;
@group(0) @binding(3) var linear: sampler;

struct Screen {
    @builtin(position) clip: vec4f,
    @location(0) uv: vec2f,
}

@vertex
fn vs_post(@builtin(vertex_index) i: u32) -> Screen {
    let uv = vec2f(f32((i << 1u) & 2u), f32(i & 2u));
    return Screen(vec4f(uv * 2. - 1., 0., 1.), vec2f(uv.x, 1. - uv.y));
}

fn tap(uv: vec2f) -> vec3f {
    return textureSampleLevel(source, linear, uv, 0.).rgb;
}

// What outshines the scene, by its strongest channel: a blue path or a
// red lamp glows like a white one.
fn bright(c: vec3f) -> vec3f {
    let peak = max(c.r, max(c.g, c.b));
    return c * smoothstep(grade.y - 0.12, grade.y + 0.22, peak);
}

// Four bilinear taps average the 4 × 4 pixels under one of the target.
@fragment
fn fs_bright(in: Screen) -> @location(0) vec4f {
    let t = 1. / vec2f(textureDimensions(source));
    let c = bright(tap(in.uv + t * vec2f(-1., -1.))) + bright(tap(in.uv + t * vec2f(1., -1.)))
        + bright(tap(in.uv + t * vec2f(-1., 1.))) + bright(tap(in.uv + t));
    return vec4f(c * 0.25, 1.);
}

// Five taps, the centre weighted: small lamps don't flicker in motion.
@fragment
fn fs_down(in: Screen) -> @location(0) vec4f {
    let t = 1. / vec2f(textureDimensions(source));
    let c = tap(in.uv) * 4. + tap(in.uv - t) + tap(in.uv + t)
        + tap(in.uv + vec2f(t.x, -t.y)) + tap(in.uv - vec2f(t.x, -t.y));
    return vec4f(c * 0.125, 1.);
}

@fragment
fn fs_up(in: Screen) -> @location(0) vec4f {
    let t = 1. / vec2f(textureDimensions(source));
    let h = 0.5 * t;
    let c = tap(in.uv + vec2f(-t.x, 0.)) + tap(in.uv + vec2f(t.x, 0.)) + tap(in.uv + vec2f(0., t.y)) + tap(in.uv - vec2f(0., t.y))
        + 2. * (tap(in.uv + h) + tap(in.uv - h) + tap(in.uv + vec2f(h.x, -h.y)) + tap(in.uv + vec2f(-h.x, h.y)));
    return vec4f(c / 12., 1.);
}

@fragment
fn fs_finish(in: Screen) -> @location(0) vec4f {
    let c = tap(in.uv);
    let light = textureSampleLevel(bloom, linear, in.uv, 0.).rgb * grade.x;
    let lit = 1. - (1. - c) * (1. - light);
    let p = in.uv - 0.5;
    let shade = 1. - grade.z * smoothstep(0.16, 0.62, dot(p, p) * 1.25);
    let noise = fract(52.9829189 * fract(dot(in.clip.xy, vec2f(0.06711056, 0.00583715)))) - 0.5;
    return vec4f(lit * shade + noise / 255., 1.);
}
