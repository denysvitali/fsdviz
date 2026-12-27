// Hedges, walls, noise barriers, fences and guard rails (render/layers/greenery/hedges.rs).
const HEDGE = 0.0;
const GUARD_RAIL = 3.0;
const SCREEN = 4.0;
const MEDIAN = 5.0;
const POST = 6.0;
const SEAT = 7.0;
const BACK = 8.0;
const RAILING = 10.0;
const MAST = 11.0;
const ARM = 12.0;
const LANTERN = 13.0;
const RACK = 14.0;
const WIRE = 15.0;

struct Strip {
    @builtin(position) clip: vec4f,
    @location(0) world: vec3f,
    @location(1) normal: vec3f,
    // Metres along the line, share of the height.
    @location(2) at: vec2f,
    @location(3) @interpolate(flat) look: vec3f, // kind, height, visibility
}

// Half the profile, across and up. A hedge is clipped square, with the
// shoulders just taken off, or well rounded on the web.
fn profile(k: u32, hedge: bool) -> vec2f {
    let j = min(k, 5u - k);
    var p = vec2f(1.0, 0.0);
    if (j == 1u) {
        p = select(vec2f(1.0, 1.0), select(vec2f(1.03, 0.90), vec2f(1.0, 0.76), REPLAY), hedge);
    } else if (j == 2u) {
        p = select(vec2f(1.0, 1.0), select(vec2f(0.84, 1.0), vec2f(0.60, 1.0), REPLAY), hedge);
    }
    return vec2f(select(p.x, -p.x, k < 3u), p.y);
}

fn strip_vertex(i: u32, ends: vec4f, size: vec4f, shown: f32) -> Strip {
    let hedge = size.z == HEDGE;
    let cap = i >= 20u;
    let end = select((i >> 1u) & 1u, (i - 20u) / 6u, cap);
    let point = select((i >> 2u) + (i & 1u), (i - 20u) % 6u, cap);
    let run = ends.zw - ends.xy;
    let span = max(length(run), 0.01);
    let along = run / span;
    let side = vec2f(-along.y, along.x);
    var p = profile(point, hedge);
    // The two elevated profiles have a visible underside. Close the
    // rectangle using the spare shoulder vertices of the hedge template.
    if (size.z >= ARM && point >= 4u) {
        p = vec2f(select(-1.0, 1.0, point == 4u), 0.0);
    }
    // Overlap at the corners of the line.
    let past = select(-size.y, size.y, end == 1u) * select(0.8, 0.0, size.z >= POST);
    let ground = select(ends.xy, ends.zw, end == 1u) + along * past + side * (p.x * size.y);

    var out: Strip;
    var height = size.x;
    if (REPLAY && hedge) {
        // No clipping is level. By place and gently, so pieces of a line meet.
        height *= 0.94 + 0.12 * cloud_noise(ground_enu(ground - side * (p.x * size.y)) * 0.14);
    }
    // A lamp is level above its foot even where the street drops away.
    var foot = ground;
    if (size.z == MAST) { foot = (ends.xy + ends.zw) * 0.5; }
    if (size.z == ARM) { foot = ends.xy; }
    if (size.z == LANTERN) { foot = ends.xy - along * 2.46; }
    out.world = vec3f(ground.x, lift_at(foot) + p.y * height, ground.y);
    if (size.z >= POST) { out.world.y += size.w; }
    let face = i >> 2u;
    // Flat faces, rounded at the shoulders only.
    let flat = (face == 1u && point == 2u) || face == 2u || (face == 3u && point == 3u);
    var across = select(vec2f(sign(p.x), 0.38 * p.y), vec2f(0.45 * sign(p.x), 1.0), flat);
    if (!hedge) {
        across = select(vec2f(select(-1.0, 1.0, face > 2u), 0.0), vec2f(0.0, 1.0), face >= 1u && face <= 3u);
    }
    if (size.z >= ARM && face == 3u) { across = vec2f(1.0, 0.0); }
    if (size.z >= ARM && face == 4u) { across = vec2f(0.0, -1.0); }
    out.normal = normalize(vec3f(side.x * across.x, across.y, side.y * across.x));
    if (cap) {
        out.normal = vec3f(along.x, 0.0, along.y) * select(-1.0, 1.0, end == 1u);
    }
    out.at = vec2f(size.w + select(0.0, span, end == 1u), p.y);
    if (size.z == SEAT) { out.at.x = (1.0 + p.x) * size.y; }
    out.look = vec3f(size.z, size.x, shown);
    out.clip = project(out.world);
    return out;
}

@vertex
fn vs_hedge(@builtin(vertex_index) i: u32, @location(0) ends: vec4f, @location(1) size: vec4f, @location(2) shown: f32) -> Strip {
    return strip_vertex(i, ends, size, shown);
}

@vertex
fn vs_hedge_shadow(@builtin(vertex_index) i: u32, @location(0) ends: vec4f, @location(1) size: vec4f, @location(2) shown: f32) -> Caster {
    return caster(strip_vertex(i, ends, size, shown).world, shown);
}

// Ribbed panels between steel posts, with a coping.
fn panels(in: Strip, pixel: f32) -> vec3f {
    let y = in.at.y * in.look.y;
    let post = bars(in.at.x, 4.0, 0.18, pixel);
    let joint = bars(y, 0.5, 0.03, pixel);
    let rib = bars(y, 0.125, 0.05, pixel);
    let panel = vec3f(0.30, 0.33, 0.31) * (1.0 - 0.45 * joint - 0.18 * rib);
    let steel = max(post, step(in.look.y - 0.08, y));
    return mix(panel, vec3f(0.17, 0.18, 0.18), steel) * mix(0.6, 1.0, smoothstep(0.0, 0.5, y));
}

// Shoots that stand out of a clipped face over a dark inside.
fn foliage(in: Strip, n: vec3f, pixel: f32) -> vec3f {
    let ground = ground_enu(in.world.xz);
    let y = in.world.y;
    let clumps = solid_noise(vec3f(ground, y) * 3.1) - 0.5;
    // Each is gone before it is finer than a pixel.
    let seen = 1.0 - smoothstep(vec2f(0.04, 0.016), vec2f(0.13, 0.05), vec2f(pixel));
    var shoots = 0.0;
    var leaves = 0.0;
    if (seen.x > 0.0) {
        shoots = (solid_noise(vec3f(ground, y * 0.8) * 10.0) - 0.5) * seen.x;
    }
    if (seen.y > 0.0) {
        leaves = (solid_noise(vec3f(ground, y) * 37.0) - 0.5) * seen.y;
    }
    // Ragged where the outline turns away from the eye.
    let facing = dot(n, normalize(frame.camera.xyz - in.world));
    if (facing > 0.0 && facing < 0.06 + 0.55 * (shoots + leaves)) {
        discard;
    }
    let proud = saturate(0.55 + 0.25 * clumps + 0.75 * shoots + 0.70 * leaves);
    var green = mix(vec3f(0.044, 0.080, 0.038), vec3f(0.066, 0.104, 0.045), saturate(0.5 + 0.9 * clumps));
    // New growth on top, bare at the foot, black inside.
    green *= mix(vec3f(1.0), vec3f(1.18, 1.14, 0.95), max(n.y, 0.0));
    green *= mix(0.12, 1.45, proud * proud) * mix(0.40, 1.0, smoothstep(0.0, 0.55, in.at.y));
    green *= select(0.3, 1.0, facing > 0.0);
    let along = vec3f(n.z, 0.0, -n.x);
    let bent = normalize(n + along * (1.0 * shoots + 1.1 * leaves + 0.25 * clumps) + vec3f(0.0, 0.18 + 0.7 * leaves - 0.6 * shoots, 0.0));
    return env_lit(green, bent, in.world) * (1.0 + 0.9 * frame.scenery.w);
}

fn solid_strip(in: Strip) -> vec4f {
    let n = normalize(in.normal);
    // The derivatives come first, in uniform control flow (WGSL requires it).
    let pixel = max(length(dpdx(in.world)), length(dpdy(in.world)));
    if (in.look.x >= POST) {
        let y = in.at.y * in.look.y;
        var base = vec3f(0.052, 0.057, 0.060);
        let px = max(0.002, pixel);
        if (in.look.x == POST) {
            // Matte paint and a pale collar, no warning lights.
            base = mix(base, vec3f(0.68, 0.66, 0.60), band(y, 0.72, 0.76, px) * min(1.0, 0.04 / px));
        } else if (in.look.x == MAST || in.look.x == ARM) {
            base = vec3f(0.29, 0.32, 0.33);
        } else if (in.look.x == LANTERN) {
            // Pale diffuser, lit only by the environment. No emission.
            let glass = max(step(0.5, -n.y), 1.0 - smoothstep(0.04 - px, 0.04 + px, y));
            base = mix(base, vec3f(0.76, 0.71, 0.61), glass);
        } else if (in.look.x == SEAT || in.look.x == BACK) {
            let across = select(y, in.at.x, in.look.x == SEAT);
            let pitch = select(0.086, 0.104, in.look.x == SEAT);
            let joint = bars(across + 0.5 * pitch, pitch, 0.012, px);
            base = vec3f(0.295, 0.041, 0.028) * (1.0 - 0.70 * joint);
        }
        return env_out(env_lit(base, n, in.world), in.world);
    }
    if (in.look.x == SCREEN) {
        return env_out(env_lit(panels(in, pixel), n, in.world), in.world);
    }
    if (in.look.x != HEDGE) {
        return env_out(wall(in.world, n, in.look.y, in.look.y, n.y > 0.6, pixel), in.world);
    }
    if (REPLAY) {
        return env_out(foliage(in, n, pixel), in.world);
    }
    // Clumps, shoots and leaves, fixed to the ground, each gone before it
    // is finer than a pixel.
    let ground = ground_enu(in.world.xz);
    let y = in.world.y;
    let clumps = cloud_noise(ground * 2.7 + y * vec2f(1.9, 1.3)) - 0.5;
    let shoots = (solid_noise(vec3f(ground, y * 0.7) * 11.0) - 0.5) * (1.0 - smoothstep(0.05, 0.16, pixel));
    let leaves = (solid_noise(vec3f(ground, y) * 34.0) - 0.5) * (1.0 - smoothstep(0.018, 0.06, pixel));
    // Ragged where the outline turns away from the eye.
    let facing = dot(n, normalize(frame.camera.xyz - in.world));
    if (facing > 0.0 && facing < 0.10 + 0.40 * (shoots + leaves)) {
        discard;
    }
    let depth = saturate(0.52 + 0.50 * clumps + 0.72 * shoots + 0.80 * leaves);
    var green = mix(vec3f(0.018, 0.032, 0.016), vec3f(0.098, 0.160, 0.062), depth * depth * (1.5 - 0.5 * depth));
    green = mix(green, green * vec3f(1.25, 1.08, 0.85), saturate(clumps + 0.3) * 0.5);
    // Bare and dark at the foot, new growth on top, black inside.
    green *= select(0.3, 1.0, facing > 0.0);
    green *= mix(0.42, 1.0, smoothstep(0.0, 0.55, in.at.y)) * (1.0 + 0.22 * max(n.y, 0.0));
    let along = vec3f(n.z, 0.0, -n.x);
    let soft = normalize(n + along * (1.1 * shoots + 0.9 * leaves) + vec3f(0.0, 0.22 + 0.8 * leaves - 0.6 * shoots, 0.0));
    return env_out(env_lit(green, soft, in.world) * (1.0 + 0.9 * frame.scenery.w), in.world);
}

@fragment
fn fs_hedge(in: Strip) -> @location(0) vec4f {
    return vec4f(solid_strip(in).rgb, in.look.z);
}

@vertex
fn vs_rail(@builtin(vertex_index) i: u32, @location(0) ends: vec4f, @location(1) size: vec4f, @location(2) shown: f32) -> Strip {
    let end = i == 1u || i == 2u || i == 4u;
    let top = i == 2u || i >= 4u;
    let ground = select(ends.xy, ends.zw, end);
    let run = ends.zw - ends.xy;
    var out: Strip;
    if (size.z == WIRE) {
        // The survey records heights at both ends. A camera-facing
        // ribbon remains visible from above even for a level wire.
        let a = vec3f(ends.x, lift_at(ends.xy) + size.x, ends.y);
        let b = vec3f(ends.z, lift_at(ends.zw) + size.w, ends.w);
        let p = select(a, b, end);
        let eye = frame.camera.xyz - p;
        let side = cross(b - a, eye);
        let pad = size.y + clamp(length(eye) * 0.0022, 0.008, 0.32);
        let across = select(-pad, pad, top);
        out.world = p + across * side * inverseSqrt(max(1e-8, dot(side, side)));
        out.normal = vec3f(0.0, 1.0, 0.0);
        out.at = vec2f(size.y, across);
        out.look = vec3f(WIRE, 1.0, shown);
        out.clip = project(out.world);
        return out;
    }
    out.world = vec3f(ground.x, lift_at(ground) + select(0.0, size.x, top), ground.y);
    let normal = normalize(vec3f(-run.y, 0.0, run.x));
    out.normal = normal * sign(dot(frame.camera.xyz - out.world, normal) + 1e-5);
    out.at = vec2f(size.w + select(0.0, length(run), end), select(0.0, 1.0, top));
    out.look = vec3f(size.z, size.x, shown);
    out.clip = project(out.world);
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
    if (in.look.x == WIRE) {
        // Integrate over the pixel footprint. Fade at the camera and
        // above the ego car so no cable obscures nearby observations.
        let radius = in.at.x;
        let lo = max(y - 0.5 * px.y, -radius);
        let hi = min(y + 0.5 * px.y, radius);
        let coverage = saturate((hi - lo) / px.y);
        let clear = smoothstep(4.0, 11.0, length(in.world.xz)) * smoothstep(1.0, 5.0, distance(in.world, frame.camera.xyz));
        let tone = env_out(env_lit(vec3f(0.042, 0.040, 0.035), n, in.world), in.world);
        return vec4f(tone.rgb, 0.82 * coverage * in.look.z * clear);
    }
    var alpha = 0.0;
    var colour = vec3f(0.30, 0.31, 0.32);
    var bent = n;
    if (in.look.x == RACK) {
        // A bent steel tube, open at the pavement. The strip is 84 cm
        // across the row, with both legs reaching the local ground.
        let corner = vec2f(abs(in.at.x - 0.42) - 0.23, y - 0.72);
        let tube = length(max(corner, vec2f(0.0))) + min(max(corner.x, corner.y), 0.0) - 0.15;
        alpha = band(tube, -0.017, 0.017, max(px.x, px.y));
        colour = vec3f(0.29, 0.32, 0.33);
    } else if (in.look.x == RAILING) {
        // Waterfront and pavement railings. Open between the iron bars.
        let post = bars(in.at.x, 2.1, 0.074, px.x);
        let picket = bars(in.at.x, 0.25, 0.020, px.x) * band(y, 0.16, 0.88, px.y);
        let top = max(band(y, 1.01, 1.07, px.y), band(y, 0.86, 0.91, px.y));
        let rail = max(top, band(y, 0.14, 0.19, px.y));
        alpha = max(max(post, rail), picket);
        colour = vec3f(0.047, 0.058, 0.063);
        bent = normalize(n + vec3f(0.0, rail * 0.65, 0.0));
    } else if (in.look.x == GUARD_RAIL || in.look.x == MEDIAN) {
        // Two waves of galvanised steel on posts.
        let foot = in.look.y - 0.34;
        let beam = band(y, foot, foot + 0.32, px.y);
        let post = bars(in.at.x, 2.0, 0.12, px.x) * band(y, 0.0, foot + 0.06, px.y);
        alpha = max(beam, post);
        colour = mix(vec3f(0.30, 0.31, 0.33), vec3f(0.55, 0.57, 0.60), beam);
        if (REPLAY) {
            // Dull zinc, dirtier in the valley between the waves.
            colour = mix(vec3f(0.14, 0.145, 0.15), vec3f(0.19, 0.195, 0.20), beam) * (1.0 - 0.35 * beam * cos((y - foot) * 39.0));
        }
        bent = normalize(n + vec3f(0.0, 0.9 * beam * cos((y - foot) * 39.0), 0.0));
        if (in.look.x == MEDIAN) {
            // On a low kerb of concrete.
            let kerb = band(y, 0.0, 0.32, px.y);
            colour = mix(colour, vec3f(0.33, 0.325, 0.31) * mix(0.7, 1.0, smoothstep(0.0, 0.2, y)), kerb);
            alpha = max(alpha, kerb);
        }
    } else {
        let top = in.look.y - 0.08;
        let post = bars(in.at.x, 2.0, 0.07, px.x);
        let picket = bars(in.at.x, 2.0 / 13.0, 0.028, px.x) * band(y, 0.10, top, px.y);
        let rail = max(band(y, 0.20, 0.25, px.y), band(y, top - 0.09, top - 0.04, px.y));
        // A mesh between them, or it would be lost in the shade.
        let mesh = 0.22 * band(y, 0.10, top, px.y);
        colour = vec3f(0.40, 0.41, 0.42);
        alpha = max(max(post, rail), max(picket, mesh));
        if (REPLAY) {
            // Painted iron, with less of a veil between the bars.
            colour = vec3f(0.085, 0.092, 0.092);
            alpha = max(max(post, rail), max(picket, 0.5 * mesh));
            bent = normalize(n + vec3f(0.0, 0.9 * rail, 0.0));
        }
    }
    if (REPLAY) {
        // Metal shows the sky and a soft streak of sun, weathered zinc little of
        // either: from above, bright waves would read as painted lines.
        let polish = select(1.0, 0.35, in.look.x == GUARD_RAIL || in.look.x == MEDIAN);
        let eye = normalize(frame.camera.xyz - in.world);
        let shine = (schlick(dot(bent, eye)) * 0.5 + 0.12) * polish;
        let half_way = normalize(eye + frame.to_sun.xyz + vec3f(0.0, 1e-4, 0.0));
        let glint = pow(saturate(dot(bent, half_way)), 24.0) * 0.5 * polish;
        let metal = env_lit(colour, bent, in.world) + shine * sky_reflection(reflect(-eye, bent), 0.6) * frame.sky.w
            + glint * shine * frame.sun.rgb / PI;
        return vec4f(env_out(metal, in.world).rgb, alpha * in.look.z);
    }
    return vec4f(env_out(env_lit(colour, bent, in.world), in.world).rgb, alpha * in.look.z);
}
