// Bloom, local contrast, grade, vignette and grain (render/renderer/post.rs).
// Colours are display-encoded throughout: the scene has been tone mapped.
// The blur chain carries the bloom in rgb and the scene's brightness in
// alpha, so local contrast costs no texture read of its own.

@group(0) @binding(0) var<uniform> grade: vec4f; // strength, threshold, vignette, night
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

fn tap(uv: vec2f) -> vec4f {
    return textureSampleLevel(source, linear, uv, 0.);
}

fn luma(c: vec3f) -> f32 {
    return dot(c, vec3f(0.2126, 0.7152, 0.0722));
}

// What outshines the scene, by its strongest channel: a red lamp glows like
// a white one. The blue path is no lamp.
fn bright(uv: vec2f) -> vec4f {
    let c = tap(uv).rgb;
    let peak = max(max(c.r, c.g), 0.8 * c.b);
    return vec4f(c * smoothstep(grade.y - 0.12, grade.y + 0.2, peak), luma(c));
}

// Four bilinear taps average the 4 × 4 pixels under one of the target.
@fragment
fn fs_bright(in: Screen) -> @location(0) vec4f {
    let t = 1. / vec2f(textureDimensions(source));
    return 0.25 * (bright(in.uv - t) + bright(in.uv + t * vec2f(1., -1.)) + bright(in.uv + t * vec2f(-1., 1.)) + bright(in.uv + t));
}

// Five taps, the centre weighted: small lamps don't flicker in motion.
@fragment
fn fs_down(in: Screen) -> @location(0) vec4f {
    let t = 1. / vec2f(textureDimensions(source));
    let c = tap(in.uv) * 4. + tap(in.uv - t) + tap(in.uv + t)
        + tap(in.uv + vec2f(t.x, -t.y)) + tap(in.uv - vec2f(t.x, -t.y));
    return c * 0.125;
}

@fragment
fn fs_up(in: Screen) -> @location(0) vec4f {
    let t = 1. / vec2f(textureDimensions(source));
    let h = 0.5 * t;
    let c = tap(in.uv + vec2f(-t.x, 0.)) + tap(in.uv + vec2f(t.x, 0.)) + tap(in.uv + vec2f(0., t.y)) + tap(in.uv - vec2f(0., t.y))
        + 2. * (tap(in.uv + h) + tap(in.uv - h) + tap(in.uv + vec2f(h.x, -h.y)) + tap(in.uv + vec2f(-h.x, h.y)));
    return c / 12.;
}

@fragment
fn fs_finish(in: Screen) -> @location(0) vec4f {
    let c = tap(in.uv).rgb;
    let around = textureSampleLevel(bloom, linear, in.uv, 0.);
    var lit = 1. - (1. - c) * (1. - around.rgb * grade.x);
    let y = luma(c);
    // Set off from the surroundings, limited so no edge gets a halo.
    lit *= 1. + 0.16 * clamp(y - around.a, -0.18, 0.18) / (y + 0.12);
    // Film and sensors lose colour in the dark.
    let grey = luma(lit);
    lit = mix(vec3f(grey), lit, mix(1., 0.72, (0.3 + 0.7 * grade.w) * (1. - smoothstep(0.05, 0.40, grey))));
    let p = in.uv - 0.5;
    let shade = 1. - grade.z * smoothstep(0.16, 0.62, dot(p, p) * 1.25);
    // The scene came in 8 bits: only noise beyond half a step hides its bands.
    let noise = fract(52.9829189 * fract(dot(in.clip.xy, vec2f(0.06711056, 0.00583715)))) - 0.5;
    return vec4f(lit * shade + noise * (1.25 / 255.), 1.);
}
