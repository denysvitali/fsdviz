// Street lamp masts and halos (render/layers/lamps_gpu.rs). Instances
// stand in east/north metres about an anchor, their light on other
// surfaces comes from scene.wgsl `street_lamps`.

struct Lamps {
    place: mat4x4f,
    look: vec4f, // presence, light, -, -
    lanes: vec4f, // scene -> observed lanes, or zero
}

@group(1) @binding(8) var<uniform> lamps: Lamps;
@group(1) @binding(9) var seen_lanes: texture_2d<f32>;
@group(1) @binding(10) var lane_sampler: sampler;

// 0 where the car has seen a lane: the map can be a metre or two off.
// Placement as in aerial.wgsl `observed_edge`.
fn standing(foot: vec2f) -> f32 {
    let t = lamps.lanes;
    let size = vec2f(255., 384.);
    let pixel = vec2f(foot.x * t.x + foot.y * t.y + t.z, foot.y * t.x - foot.x * t.y + t.w) * 3. + vec2f(127., 329.5);
    let border = min(pixel, size - 1. - pixel);
    if (dot(t.xy, t.xy) < 0.5 || min(border.x, border.y) < 0.) {
        return 1.;
    }
    return 1. - smoothstep(0.44, 0.52, textureSampleLevel(seen_lanes, lane_sampler, (pixel + 0.5) / size, 0.).r);
}

struct Mast {
    @builtin(position) clip: vec4f,
    @location(0) world: vec3f,
    @location(1) normal: vec3f,
    @location(2) glow: vec3f,
}

// `at` is position and direction to the street, `look` height, arm, amber
// share and power (lamps.rs `Lamp`). It rises with its mast.
fn lantern(at: vec4f, look: vec4f) -> vec3f {
    let reach = select(0., look.y + 0.22, look.y > 0.);
    return (lamps.place * vec4f(at.xy + at.zw * reach, (look.x + select(0.17, 0.10, look.y > 0.)) * lamps.look.x, 1.)).xyz
        + vec3f(0., lift_at((lamps.place * vec4f(at.xy, 0., 1.)).xz), 0.);
}

struct Corner {
    at: vec3f,
    normal: vec3f,
}

// One of the 36 vertices of a cube, -1..1.
fn cube(i: u32) -> Corner {
    let face = i / 6u;
    let k = array<u32, 6>(0u, 1u, 2u, 2u, 1u, 3u)[i % 6u];
    let s = select(-1., 1., face >= 3u);
    let a = f32(k & 1u) * 2. - 1.;
    let b = f32(k >> 1u) * 2. - 1.;
    switch face % 3u {
        case 0u: { return Corner(vec3f(s, a, b), vec3f(s, 0., 0.)); }
        case 1u: { return Corner(vec3f(a, s, b), vec3f(0., s, 0.)); }
        default: { return Corner(vec3f(a, b, s), vec3f(0., 0., s)); }
    }
}

// One of the 36 vertices of a six-sided tube along x, 0..1, of radius 1. Its
// normals make it look round.
fn tube(i: u32) -> Corner {
    let k = array<u32, 6>(0u, 1u, 2u, 2u, 1u, 3u)[i % 6u];
    let a = f32(i / 6u + (k & 1u)) * (PI / 3.);
    let around = vec3f(0., cos(a), sin(a));
    return Corner(vec3f(f32(k >> 1u), around.yz), around);
}

// How thick to draw a post: one that comes between the camera and the car
// thins to nothing on its way there.
fn clear_of_car(foot: vec3f, height: f32) -> f32 {
    let eye = frame.camera.xyz;
    let ray = vec3f(0., 1., -1.35) - eye;
    let t = saturate(dot(foot.xz - eye.xz, ray.xz) / max(0.01, dot(ray.xz, ray.xz)));
    let p = eye + t * ray;
    return smoothstep(0., 0.8, max(distance(foot.xz, p.xz) - 0.25 - t * 1.1, p.y - height - 0.6));
}

// Local axes: toward the street, up, along it.
fn mast(i: u32, at: vec4f, look: vec4f) -> Mast {
    let part = i / 36u;
    let arm = look.y > 0.;
    let foot = (lamps.place * vec4f(at.xy, 0., 1.)).xyz;
    // At least most of a pixel wide, so a distant mast doesn't sparkle.
    let thin = length(foot - frame.camera.xyz) * 0.0007;
    let stout = clear_of_car(foot, look.x);
    var c = tube(i % 36u);
    var p: vec3f;
    if (part == 0u) {
        // A tapered steel pole.
        let w = max(mix(0.075, 0.042, c.at.x), thin) * stout;
        p = vec3f(c.at.y * w, c.at.x * look.x, c.at.z * w);
        c.normal = c.normal.yxz;
    } else if (part == 1u) {
        let w = max(0.028, thin) * stout;
        p = vec3f(c.at.x * look.y, look.x + 0.12 * c.at.x + c.at.y * w - 0.03, c.at.z * w) * vec3f(1., 1., f32(arm));
    } else {
        c = cube(i % 36u);
        if (arm) {
            // A flat LED head, slimmer toward its tip.
            let tip = 1. - 0.25 * c.at.x;
            p = vec3f(look.y + 0.22, look.x + 0.13, 0.) + c.at * max(vec3f(0.30, 0.032 * tip, 0.12 * tip), vec3f(thin)) * stout;
        } else {
            // A lantern that widens to its roof.
            let w = 0.14 + 0.04 * c.at.y;
            p = vec3f(0., look.x + 0.17, 0.) + c.at * max(vec3f(w, 0.19, w), vec3f(thin)) * stout;
        }
    }
    // Sink out of sight before the map's edge.
    p.y *= standing(foot.xz) * step(0.01, look.w) * lamps.look.x * (1. - smoothstep(215., 245., length(foot.xz)));
    let along = vec2f(-at.w, at.z);
    var out: Mast;
    out.world = (lamps.place * vec4f(at.xy + at.zw * p.x + along * p.z, p.y, 1.)).xyz + vec3f(0., lift_at(foot.xz), 0.);
    out.clip = frame.view_proj * vec4f(out.world, 1.);
    out.normal = (lamps.place * vec4f(at.zw * c.normal.x + along * c.normal.z, c.normal.y, 0.)).xyz;
    let lens = select(f32(abs(c.normal.y) < 0.5), f32(c.normal.y < -0.5), arm);
    out.glow = street_colour(look.z) * (6. * lens * f32(part == 2u) * lamps.look.y);
    return out;
}

@vertex
fn vs_mast(@builtin(vertex_index) i: u32, @location(0) at: vec4f, @location(1) look: vec4f) -> Mast {
    return mast(i, at, look);
}

@vertex
fn vs_mast_shadow(@builtin(vertex_index) i: u32, @location(0) at: vec4f, @location(1) look: vec4f) -> @builtin(position) vec4f {
    return frame.shadow * vec4f(mast(i, at, look).world, 1.);
}

@fragment
fn fs_mast(in: Mast) -> @location(0) vec4f {
    return env_out(env_lit(vec3f(0.17, 0.18, 0.19), normalize(in.normal), in.world) + in.glow, in.world);
}

struct Halo {
    @builtin(position) clip: vec4f,
    @location(0) uv: vec2f,
    @location(1) @interpolate(flat) light: vec3f,
    @location(2) @interpolate(flat) core: f32,
}

@vertex
fn vs_halo(@builtin(vertex_index) i: u32, @location(0) at: vec4f, @location(1) look: vec4f) -> Halo {
    let corner = array<u32, 6>(0u, 1u, 2u, 2u, 1u, 3u)[i];
    let uv = vec2f(f32(corner & 1u), f32(corner >> 1u)) * 2. - 1.;
    let centre = lantern(at, look);
    let ray = centre - frame.camera.xyz;
    let away = max(length(ray), 0.5);
    let toward = -ray / away;
    let right = normalize(cross(vec3f(0., 1., 0.), toward) + vec3f(1e-5, 0., 0.));
    // Glare spans an angle, not metres.
    let size = max(0.9, away * 0.024);
    let lens = max(0.16, away * 0.002);
    let p = centre + toward * 0.4 + (right * uv.x + cross(toward, right) * uv.y) * size;
    // An LED head shines down only, a lantern's roof hides half. A distant
    // lens covers a pixel, dimmer instead.
    let above = select(0.5, 0., look.y > 0.);
    let seen = mix(1., above, smoothstep(0.1, 0.6, toward.y)) * 0.16 / lens;
    let foot = (lamps.place * vec4f(at.xy, 0., 1.)).xyz;
    let far = standing(foot.xz) * clear_of_car(foot, look.x) * step(0.01, look.w) * (1. - smoothstep(190., 235., length(centre.xz)));
    return Halo(frame.view_proj * vec4f(p, 1.), uv, street_colour(look.z) * (seen * far * lamps.look.y * (1. - 0.85 * haze(centre))), lens / size);
}

@fragment
fn fs_halo(in: Halo) -> @location(0) vec4f {
    return vec4f(lamp_glare(in.light, length(in.uv), in.core), 0.);
}
