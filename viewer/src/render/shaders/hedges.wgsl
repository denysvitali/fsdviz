// Hedges, walls, fences and guard rails (render/layers/greenery/hedges.rs).
const HEDGE = 0.0;
const GUARD_RAIL = 3.0;

struct Strip {
    @builtin(position) clip: vec4f,
    @location(0) world: vec3f,
    @location(1) normal: vec3f,
    @location(4) leaf_uv: vec2f,
    // Metres along the line, share of the height.
    @location(2) at: vec2f,
    @location(3) @interpolate(flat) look: vec2f, // kind, height
}

// Half the profile, across and up. A hedge has clipped shoulders.
fn profile(k: u32, hedge: bool) -> vec2f {
    let j = min(k, 5u - k);
    var p = vec2f(1.0, 0.0);
    if (j == 1u) {
        p = select(vec2f(1.0, 1.0), vec2f(1.04, 0.80), hedge);
    } else if (j == 2u) {
        p = select(vec2f(1.0, 1.0), vec2f(0.62, 1.0), hedge);
    }
    return vec2f(select(p.x, -p.x, k < 3u), p.y);
}

fn strip_vertex(i: u32, ends: vec4f, size: vec4f) -> Strip {
    let hedge = size.z == HEDGE;
    let cap = i >= 20u;
    let end = select((i >> 1u) & 1u, (i - 20u) / 6u, cap);
    let point = select((i >> 2u) + (i & 1u), (i - 20u) % 6u, cap);
    let run = ends.zw - ends.xy;
    let span = max(length(run), 0.01);
    let along = run / span;
    let side = vec2f(-along.y, along.x);
    let p = profile(point, hedge);
    // Overlap at the corners of the line.
    let past = select(-size.y, size.y, end == 1u) * 0.8;
    let ground = select(ends.xy, ends.zw, end == 1u) + along * past + side * (p.x * size.y);

    var out: Strip;
    out.world = vec3f(ground.x, p.y * size.x, ground.y);
    let face = i >> 2u;
    var across = vec2f(p.x, (p.y - 0.45) * 1.5);
    if (!hedge) {
        across = select(vec2f(select(-1.0, 1.0, face > 2u), 0.0), vec2f(0.0, 1.0), face >= 1u && face <= 3u);
    }
    out.normal = normalize(vec3f(side.x * across.x, across.y, side.y * across.x));
    if (cap) {
        out.normal = vec3f(along.x, 0.0, along.y) * select(-1.0, 1.0, end == 1u);
    }
    out.at = vec2f(size.w + select(0.0, span, end == 1u), p.y);
    out.leaf_uv = vec2f(out.at.x + past, p.x * size.y + sign(p.x) * (1. - p.y) * size.x);
    out.look = vec2f(size.z, size.x);
    out.clip = frame.view_proj * vec4f(out.world, 1.0);
    return out;
}

@vertex
fn vs_hedge(@builtin(vertex_index) i: u32, @location(0) ends: vec4f, @location(1) size: vec4f) -> Strip {
    return strip_vertex(i, ends, size);
}

@vertex
fn vs_hedge_shadow(@builtin(vertex_index) i: u32, @location(0) ends: vec4f, @location(1) size: vec4f) -> @builtin(position) vec4f {
    return frame.shadow * vec4f(strip_vertex(i, ends, size).world, 1.0);
}

@fragment
fn fs_hedge(in: Strip) -> @location(0) vec4f {
    let n = normalize(in.normal);
    // Clumps on the line's own coordinates, faded before they alias. The
    // derivatives come first, in uniform control flow (WGSL requires it).
    let p = in.leaf_uv;
    let fine = 1.0 - smoothstep(0.04, 0.16, max(fwidth(p.x), fwidth(p.y)));
    if (in.look.x != HEDGE) {
        // Rendered garden wall with a paler coping.
        let coping = smoothstep(0.86, 0.90, in.at.y);
        let wall = mix(vec3f(0.40, 0.39, 0.37), vec3f(0.54, 0.53, 0.50), coping) * (0.75 + 0.25 * smoothstep(0.0, 0.3, in.at.y));
        return env_out(env_lit(wall, n, in.world), in.world);
    }
    let clumps = grain(p * 2.5) - 0.5;
    let leaves = (cloud_noise(p * 19.0) - 0.5) * fine;
    let tips = smoothstep(0.04, 0.36, leaves + 0.55 * clumps);
    let moss = vec3f(0.061, 0.118, 0.018);
    let green = mix(moss, vec3f(0.194, 0.253, 0.042), saturate(0.24 + clumps + 0.6 * tips));
    let shade = mix(0.38, 1.06, in.at.y) * (1.0 + 1.0 * clumps + 0.88 * leaves);
    let soft = normalize(n + vec3f(0.0, 0.35, 0.0) + vec3f(clumps, 0.0, leaves) * 0.85);
    return env_out(env_lit(green * shade, soft, in.world) * (1.0 + 0.9 * frame.scenery.w), in.world);
}

@vertex
fn vs_rail(@builtin(vertex_index) i: u32, @location(0) ends: vec4f, @location(1) size: vec4f) -> Strip {
    let end = i == 1u || i == 2u || i == 4u;
    let top = i == 2u || i >= 4u;
    let ground = select(ends.xy, ends.zw, end);
    let run = ends.zw - ends.xy;
    var out: Strip;
    out.world = vec3f(ground.x, select(0.0, size.x, top), ground.y);
    let normal = normalize(vec3f(-run.y, 0.0, run.x));
    out.normal = normal * sign(dot(frame.camera.xyz - out.world, normal) + 1e-5);
    out.at = vec2f(size.w + select(0.0, length(run), end), select(0.0, 1.0, top));
    out.leaf_uv = out.at;
    out.look = vec2f(size.z, size.x);
    out.clip = frame.view_proj * vec4f(out.world, 1.0);
    return out;
}

// Coverage of bars `width` wide every `period`, averaged once the pixel
// (`px`) holds several.
fn bars(x: f32, period: f32, width: f32, px: f32) -> f32 {
    let gap = abs(fract(x / period) - 0.5) * period;
    let sharp = saturate((width * 0.5 - gap) / px + 0.5);
    return mix(sharp, width / period, smoothstep(0.3, 0.8, px / period));
}

fn band(y: f32, low: f32, high: f32, px: f32) -> f32 {
    return saturate((y - low) / px + 0.5) * saturate((high - y) / px + 0.5);
}

@fragment
fn fs_rail(in: Strip) -> @location(0) vec4f {
    let y = in.at.y * in.look.y;
    let px = max(vec2f(fwidth(in.at.x), fwidth(y)), vec2f(0.002));
    let n = normalize(in.normal);
    var alpha = 0.0;
    var colour = vec3f(0.30, 0.31, 0.32);
    var bent = n;
    if (in.look.x == GUARD_RAIL) {
        // Two waves of galvanised steel on posts.
        let beam = band(y, 0.44, 0.76, px.y);
        let post = bars(in.at.x, 2.0, 0.12, px.x) * band(y, 0.0, 0.5, px.y);
        alpha = max(beam, post);
        colour = mix(vec3f(0.30, 0.31, 0.33), vec3f(0.55, 0.57, 0.60), beam);
        bent = normalize(n + vec3f(0.0, 0.9 * beam * cos((y - 0.44) * 39.0), 0.0));
    } else {
        let post = bars(in.at.x, 2.4, 0.07, px.x);
        let picket = bars(in.at.x, 0.15, 0.028, px.x) * band(y, 0.10, 1.12, px.y);
        let rail = max(band(y, 0.20, 0.25, px.y), band(y, 1.03, 1.08, px.y));
        alpha = max(max(post, rail), picket);
    }
    return vec4f(env_out(env_lit(colour, bent, in.world), in.world).rgb, alpha);
}
