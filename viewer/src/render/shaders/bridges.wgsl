// Local coordinates run along and across the deck in metres.
struct Span {
    @builtin(position) clip: vec4f,
    @location(0) world: vec3f,
    @location(1) normal: vec3f,
    @location(2) local: vec2f,
    @location(3) @interpolate(flat) params: vec4f,
    @location(4) under: vec4f,
}

@vertex
fn vs_bridge(@location(0) position: vec3f, @location(1) normal: vec3f,
    @location(2) local: vec2f, @location(3) params: vec4f, @location(4) under: vec4f) -> Span {
    var span = params;
    if (params.w < 3.5) {
        span.z *= cutaway(under, params);
    }
    return Span(frame.view_proj * vec4f(position, 1.0), position, normal, local, span, under);
}

@vertex
fn vs_bridge_shadow(@location(0) position: vec3f, @location(3) params: vec4f) -> @builtin(position) vec4f {
    // Only the solid structure casts shadows. On the 3D map a low sun would
    // sweep a hard edge far along the road: the soft shade below is enough.
    let solid = params.w < 3.0 && params.z > 0.5 && frame.scenery.y < 0.5;
    return select(vec4f(2.0, 2.0, 2.0, 1.0), frame.shadow * vec4f(position, 1.0), solid);
}

// Fades the whole span while it stands between the chase camera and the
// car, or right beside that line. A hole would leave loose slabs around it.
fn cutaway(under: vec4f, params: vec4f) -> f32 {
    let centre = under.xy;
    let normal = vec2f(-under.w, under.z);
    let top = params.y;
    let eye = frame.camera.xyz;
    var gap = 1e3;
    for (var k = 0u; k <= 8u; k++) {
        let p = mix(vec3f(0.0, 0.9, 0.0), eye, f32(k) / 8.0);
        let across = max(abs(dot(p.xz - centre, normal)) - params.x, 0.0) / 3.0;
        let above = max(abs(p.y - top + 0.3) - 1.0, 0.0);
        gap = min(gap, max(across, above));
    }
    return smoothstep(0.4, 3.4, gap);
}

// The aerial photo contains the deck, hiding both carriageways beneath.
// Outside the recorded lanes continue the verges and road from either
// side of the span. The far mosaic crosses tile boundaries and softens cars.
fn beneath(in: Span, opacity: f32) -> vec4f {
    let w = in.params.x;
    let d = in.local.y;
    let map = frame.scenery.y > 0.5;
    let shade = select(1.0 - smoothstep(w - 0.8, w + 3.8, abs(d)), 1.0 - smoothstep(w - 3.0, w + 6.8, abs(d)), map);
    let strength = select(select(0.54, 0.35, frame.camera.w > 0.0), 0.5, map);
    let contact = vec4f(0.022, 0.032, 0.046, 1.0) * (strength * shade);
    let outside = smoothstep(0.1, 2.8, abs(in.under.z) - in.under.w);
    let cover = outside * (1.0 - smoothstep(w + 0.3, w + 3.9, abs(d)));
    if (map || cover * ortho.look.x < 0.001) { return contact * opacity; }
    let centre = in.world.xz - d * in.under.xy;
    let delta = in.under.xy * (w + 6.0);
    let a = ortho_uv(ortho.far, centre - delta);
    let b = ortho_uv(ortho.far, centre + delta);
    let before = textureSampleLevel(ortho_far, ortho_sampler, a, 0.5) * inside(a);
    let after = textureSampleLevel(ortho_far, ortho_sampler, b, 0.5) * inside(b);
    let photo = mix(before, after, smoothstep(-w - 4.0, w + 4.0, d));
    let base = photo_albedo(photo.rgb / max(photo.a, 0.001));
    let lit = env_lit(base, vec3f(0.0, 1.0, 0.0), in.world) * (1.0 - 0.45 * shade);
    let ground = finish(mix(lit, air(in.world), haze(in.world)));
    return mix(contact, vec4f(ground, 1.0), cover * ortho.look.x * photo.a) * opacity;
}

@fragment
fn fs_bridge(in: Span) -> @location(0) vec4f {
    let aa = max(fwidth(in.local), vec2f(0.01));
    let width = in.params.x;
    let side = abs(in.local.y);
    let finish_id = u32(in.params.w);
    var opacity = in.params.z * (1.0 - smoothstep(120.0, 175.0, length(in.world.xz)));
    // Soft contact shade across the ground, including the flat photographed span.
    if (finish_id == 4u) {
        let ground = beneath(in, opacity);
        if (ground.a < 0.003) { discard; }
        return ground;
    }
    if (opacity < 0.01) { discard; }
    let noise = grain(in.local + vec2f(0.0, in.world.y)) - 0.5;
    var base = vec3f(0.40, 0.39, 0.365) * (1.0 + 0.16 * noise);
    if (finish_id == 1u) {
        base = deck_top(in.local, width, aa, noise);
    } else if (finish_id == 2u) {
        // One or more tracks across a shared bed of ballast.
        let count = max(1.0, round(2.0 * width / 4.4));
        let spacing = 2.0 * width / count;
        let d = abs(fract((in.local.y + width) / spacing) - 0.5) * spacing;
        let tie = bar(abs(fract(in.local.x / 0.62) - 0.5) * 0.62, 0.11, aa.x) * bar(d, 1.27, aa.y);
        let steel = bar(abs(d - 0.72), 0.04, aa.y);
        base = mix(vec3f(0.14, 0.12, 0.105) * (1.0 + 0.46 * noise), vec3f(0.25), tie);
        base = mix(base, vec3f(0.43, 0.45, 0.46), steel);
    } else if (finish_id == 3u) {
        opacity *= railing(in, aa);
        if (opacity < 0.02) { discard; }
        base = vec3f(0.30, 0.32, 0.34);
    } else {
        let joint = abs(fract(in.local.x / 4.0) - 0.5) * 4.0;
        let seam = 1.0 - smoothstep(0.015, 0.035 + aa.x, joint);
        base *= 1.0 - 0.28 * seam * min(1.0, 0.05 / aa.x);
        if (abs(in.normal.y) < 0.5) {
            // Rain streaks run down from the coping.
            let streak = cloud_noise(vec2f(in.local.x * 1.7 + in.local.y, in.world.y * 0.25));
            base *= 1.0 - 0.22 * streak * (1.0 - smoothstep(0.2, 0.9, aa.x));
        }
        if (in.normal.y < -0.8) {
            // Occlusion where the girders meet the underside of the slab.
            let girder = abs(side - 0.64 * width);
            base *= mix(0.46, 0.84, smoothstep(0.28, 1.2, girder));
        }
        // The slab's overhang shades the girders and the abutments.
        let below = in.params.y - 0.82 - in.world.y;
        base *= mix(1.0, mix(0.5, 0.88, smoothstep(0.0, 3.0, below)), smoothstep(-0.03, 0.03, below));
        base *= mix(0.6, 1.0, smoothstep(0.0, 1.8, in.world.y));
    }
    let lit = adapted(env_lit(base, in.normal, in.world), 0.6);
    return vec4f(finish(mix(lit, air(in.world), haze(in.world))) * opacity, opacity);
}

// Asphalt with edge lines between two raised concrete strips.
fn deck_top(local: vec2f, width: f32, aa: vec2f, noise: f32) -> vec3f {
    let side = abs(local.y);
    let wide = width > 4.0;
    let strip = width - select(0.35, 1.05, wide);
    let edge = abs(side - (strip - 0.45));
    let dash = select(0.0, 1.0, wide && fract(local.x / 9.0) < 0.4);
    let divider = select(side, abs(side - width * 0.5), width > 7.0);
    let paint = 1.0 - smoothstep(0.045, 0.10 + aa.y * 0.5, min(edge, divider + 10.0 * (1.0 - dash)));
    let wear = patches_on(local, 7.0, aa) * 0.16 + noise * 0.2;
    var top = mix(vec3f(0.105, 0.112, 0.122) * (1.0 + wear), vec3f(0.72), paint * min(1.0, 0.15 / aa.y));
    let raised = smoothstep(strip - aa.y, strip + aa.y, side);
    let lip = 1.0 - smoothstep(0.0, 0.14 + aa.y, abs(side - strip - 0.07));
    top = mix(top, vec3f(0.34, 0.332, 0.312) * (1.0 + 0.2 * noise), raised);
    return mix(top, vec3f(0.50, 0.49, 0.465), lip * raised * min(1.0, 0.14 / aa.y));
}

fn patches_on(p: vec2f, size: f32, aa: vec2f) -> f32 {
    return (cloud_noise(p / size) - 0.5) * (1.0 - smoothstep(0.25, 0.9, max(aa.x, aa.y) / size));
}

// How much of a pixel the steel fills: a handrail, a foot rail, posts and
// thin balusters. Far away they average into a veil.
fn railing(in: Span, aa: vec2f) -> f32 {
    if (abs(in.normal.y) > 0.5) { return 1.0; }
    let post = bar(abs(fract(in.local.x / 2.4) - 0.5) * 2.4, 0.045, aa.x);
    let baluster = bar(abs(fract(in.local.x / 0.15) - 0.5) * 0.15, 0.011, aa.x);
    let fine = mix(baluster, 0.15, smoothstep(0.03, 0.08, aa.x));
    // local.y runs from 1 at the top to 0 at the parapet or back.
    let v = in.local.y;
    let hand = bar(min(v, 1.0 - v), 0.075, aa.y);
    return max(max(post, hand), fine);
}

fn bar(d: f32, half: f32, aa: f32) -> f32 {
    return (1.0 - smoothstep(half - aa * 0.5, half + aa * 0.5, d)) * min(1.0, 2.0 * half / aa);
}
