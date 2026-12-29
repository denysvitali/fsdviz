// Pre-filter the two cached views used for indirect light. Neither step
// touches the output of the host's render pass.
@group(2) @binding(0) var close_map: texture_2d<f32>;
@group(2) @binding(1) var daylight_map: texture_2d<f32>;

@vertex
fn vs_filter(@builtin(vertex_index) i: u32) -> @builtin(position) vec4f {
    let p = vec2f(f32((i << 1u) & 2u), f32(i & 2u)) * 2.0 - 1.0;
    return vec4f(p, 0.0, 1.0);
}

// Diffuse light from an eight by eight patch, averaged in linear light.
@fragment
fn fs_bounce(@builtin(position) at: vec4f) -> @location(0) vec4f {
    let size = vec2f(textureDimensions(daylight_map));
    var sum = vec4f(0.0);
    for (var i = 0u; i < 16u; i++) {
        let d = vec2f(f32(i % 4u), f32(i / 4u)) * 2.0 - 3.0;
        sum += textureSampleLevel(daylight_map, clamped, (at.xy * 8.0 + d) / size, 0.0);
    }
    return sum / 16.0;
}

// View space, in metres. Right, down, ahead. The centre of a texel is
// half a pixel in from its top left.
fn position_at(p: vec2i, size: vec2f) -> vec3f {
    let z = textureLoad(close_map, clamp(p, vec2i(0), vec2i(size) - 1), 0).r;
    let ray = vec3f(((vec2f(p) + 0.5) / size - 0.5) / frame.disk.xy, 1.0);
    return ray * (frame.disk.z / max(1.0 - z, 1e-5));
}

// Follow the plane across the smaller depth change so a ledge does not
// tilt the wall behind it.
fn tangent(p: vec2i, axis: vec2i, size: vec2f, here: vec3f) -> vec3f {
    let a = here - position_at(p - axis, size);
    let b = position_at(p + axis, size) - here;
    return select(a, b, abs(a.z) > abs(b.z));
}

// A few centimetres of bias can separate the foot of a post from
// its shadow. Follow a short ray toward the sun in the same depth
// image. Reject coplanar taps and unrelated foreground silhouettes.
fn sun_blocked(here: vec3f, n: vec3f, size: vec2f, jitter: f32) -> f32 {
    if (here.z >= 19.0) { return 0.0; }
    let q = frame.contact * vec4f(frame.sun.xyz, 0.0);
    let sun = vec3f(q.xy * vec2f(0.5, -0.5) / frame.disk.xy, q.w);
    let face = dot(sun, n);
    if (face <= 0.0) { return 0.0; }
    let bias = 0.005 + 0.0014 * here.z;
    var shadow = 0.0;
    for (var i = 0u; i < 7u; i++) {
        let distance = 0.015 + (f32(i) + jitter) * 0.044;
        let ray = here + sun * distance;
        if (ray.z <= frame.disk.z) { break; }
        let uv = ray.xy * frame.disk.xy / ray.z + 0.5;
        if (any(abs(uv - 0.5) >= vec2f(0.5))) { break; }
        let tap = position_at(vec2i(uv * size), size);
        let gap = ray.z - tap.z;
        let raised = min(gap, dot(tap - here, n));
        let hit = smoothstep(bias, 2.4 * bias, raised) * (1.0 - smoothstep(0.08, 0.21, gap));
        shadow = max(shadow, hit * (1.0 - smoothstep(0.13, 0.32, distance)));
    }
    return shadow * smoothstep(0.01, 0.33, face) * (1.0 - smoothstep(9.0, 19.0, here.z));
}

// How much the solid angle above a surface is occluded by its neighbours
// within a metre. A spiral rotated per pixel avoids bands under thin sills.
@fragment
fn fs_contact(@builtin(position) at: vec4f) -> @location(0) vec4f {
    let size = vec2f(textureDimensions(close_map));
    let p = vec2i(at.xy);
    let here = position_at(p, size);
    if (here.z > 62.0) { return vec4f(0.0); }
    let dx = tangent(p, vec2i(1, 0), size, here);
    let dy = tangent(p, vec2i(0, 1), size, here);
    let plane = cross(dy, dx);
    let n = plane / max(length(plane), 1e-10);
    let jitter = grainy(at.xy);
    let a = 2.0 * PI * jitter;
    var dir = vec2f(cos(a), sin(a));
    let span = size * frame.disk.xy / here.z;
    var blocked = 0.0;
    for (var i = 0u; i < 16u; i++) {
        let t = (f32(i) + 0.5) / 16.0;
        let step = dir * (1.3 + span * (0.022 + 0.61 * t * t));
        let tap = clamp(p + vec2i(round(step)), vec2i(0), vec2i(size) - 1);
        let v = position_at(tap, size) - here;
        let d2 = dot(v, v);
        let angle = max(dot(n, v) - 0.006, 0.0) * inverseSqrt(d2 + 0.0001);
        blocked += angle * saturate(1.0 - d2);
        dir = mat2x2f(-0.73737, 0.67549, -0.67549, -0.73737) * dir;
    }
    // The two bytes of depth also interpolate linearly when sampled.
    let d = here.z * 4.0;
    return vec4f(min(0.76, blocked * 0.13), floor(d) / 255.0, fract(d), sun_blocked(here, n, size, jitter));
}
