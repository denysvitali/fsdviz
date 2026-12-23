// Paint of mapped roads (render/layers/street_paint.rs), appended to
// scene.wgsl + env_common.wgsl. One instance per straight stroke. Every
// edge is filtered over the pixel's own footprint, so thin lines and far
// dashes fade instead of flickering.

struct Streets {
    axes: vec4f,  // scene x, z of the tile's east and north axes
    look: vec4f,  // scene x, z of its centre, opacity, metres per pixel at 1 m
    lanes: vec4f, // scene to the seen lanes, or zero
    memory: vec4f, // of `remembered`
    scanned: vec4f,
}

@group(1) @binding(8) var<uniform> streets: Streets;
@group(1) @binding(9) var seen: texture_2d<f32>;
@group(1) @binding(10) var seen_sampler: sampler;
@group(1) @binding(11) var scanned_map: texture_2d<f32>;

// Just over the map's ground (aerial.wgsl AERIAL_Y).
const PAINT_Y: f32 = 0.045;
const FAR: vec2f = vec2f(105.0, 165.0);

struct Stroke {
    @builtin(position) clip: vec4f,
    @location(0) world: vec3f,
    @location(1) at: vec2f, // across, along
    @location(2) @interpolate(flat) shape: vec4f, // half width, taper, start, end
    @location(3) @interpolate(flat) dash: vec3f, // paint, period, yellow
    @location(4) tile: vec2f, // ground metres
}

@vertex
fn vs_street(
    @builtin(vertex_index) i: u32,
    @location(0) ends: vec4f,
    @location(1) sides: vec4f,
    @location(2) line: vec4f, // along at both ends, half width, taper
    @location(3) dash: vec4f, // paint, period, start, end
    @location(4) ink: vec2f,
) -> Stroke {
    var corners = array<u32, 6>(0u, 1u, 2u, 2u, 1u, 3u);
    let k = corners[i];
    let far = k >= 2u;
    let sign = select(-1.0, 1.0, (k & 1u) == 1u);
    var p = select(ends.xy, ends.zw, far);
    var along = select(line.x, line.y, far);
    let origin = streets.look.xy;
    let here = streets.axes.xy * p.x + streets.axes.zw * p.y + origin;
    // Room for the filter outside the stroke, along it only at its ends.
    let depth = (frame.view_proj * vec4f(here.x, PAINT_Y, here.y, 1.0)).w;
    let pad = clamp(depth * streets.look.w * 2.0, 0.01, 1.2);
    let tangent = normalize(ends.zw - ends.xy);
    let last = select(along <= dash.z + 0.001, along >= dash.w - 0.001, far);
    let extend = select(0.0, select(-pad, pad, far), last);
    p += tangent * extend + select(sides.xy, sides.zw, far) * sign * (line.z + pad);
    along += extend;
    let ground = streets.axes.xy * p.x + streets.axes.zw * p.y + origin;
    let world = vec3f(ground.x, PAINT_Y, ground.y);
    var out: Stroke;
    out.clip = frame.view_proj * vec4f(world, 1.0);
    if (length(here) > FAR.y + 14.0) {
        out.clip = vec4f(0.0, 0.0, -1.0, 1.0);
    }
    out.world = world;
    out.at = vec2f(sign * (line.z + pad), along);
    out.shape = vec4f(line.z, line.w, dash.z, dash.w);
    out.dash = vec3f(dash.xy, ink.x);
    out.tile = p;
    return out;
}

// Share of the interval of length `w` about `x` that lies in lo..hi.
fn share(x: f32, w: f32, lo: f32, hi: f32) -> f32 {
    return clamp((min(x + 0.5 * w, hi) - max(x - 0.5 * w, lo)) / w, 0.0, 1.0);
}

// Metres of paint before `s` in a line that starts with a dash.
fn painted(s: f32, on: f32, period: f32) -> f32 {
    let n = floor(s / period);
    return n * on + min(s - n * period, on);
}

// Metres past the lanes the car has seen (aerial.wgsl observed_edge).
fn past_seen(world: vec2f) -> f32 {
    let t = streets.lanes;
    let size = vec2f(255.0, 384.0);
    let pixel = vec2f(world.x * t.x + world.y * t.y + t.z, world.y * t.x - world.x * t.y + t.w) * 3.0 + vec2f(127.0, 329.5);
    let border = min(pixel, size - 1.0 - pixel);
    let fade = smoothstep(0.0, 19.0, min(border.x, border.y));
    let paint = textureSampleLevel(seen, seen_sampler, (pixel + 0.5) / size, 0.0);
    let d = 4.0 - 8.0 * fade * max(paint.r, paint.b);
    return select(d, 4.0, dot(t.xy, t.xy) < 0.5);
}

@fragment
fn fs_street(in: Stroke) -> @location(0) vec4f {
    let dx = dpdx(in.at);
    let dy = dpdy(in.at);
    let foot = max(vec2f(length(vec2f(dx.x, dy.x)), length(vec2f(dx.y, dy.y))), vec2f(0.004));
    let length_ = in.shape.w - in.shape.z;
    let half = in.shape.x * (1.0 - in.shape.y * clamp((in.at.y - in.shape.z) / max(length_, 0.01), 0.0, 1.0));
    var cover = share(in.at.x, foot.x, -half, half);
    if (in.dash.y > 0.0) {
        let lo = clamp(in.at.y - 0.5 * foot.y, in.shape.z, in.shape.w);
        let hi = clamp(in.at.y + 0.5 * foot.y, in.shape.z, in.shape.w);
        cover *= (painted(hi, in.dash.x, in.dash.y) - painted(lo, in.dash.x, in.dash.y)) / foot.y;
    } else {
        cover *= share(in.at.y, foot.y, in.shape.z, in.shape.w);
    }
    // Recorded paint is the evidence on every lane the car saw.
    let r = length(in.world.xz);
    cover *= 1.0 - remembered(scanned_map, seen_sampler, streets.memory, streets.scanned, in.world.xz);
    cover *= smoothstep(0.6, 2.6, past_seen(in.world.xz)) * streets.look.z * (1.0 - smoothstep(FAR.x, FAR.y, r));
    if (cover < 0.004) {
        discard;
    }
    // Tyres wear it thin in patches, finer than a pixel further out.
    let close = 1.0 - smoothstep(0.05, 0.2, max(foot.x, foot.y));
    let worn = mix(0.5, grain(in.tile * 5.0), close) * 0.5 + grain(in.tile * 0.45) * 0.5;
    cover *= mix(0.62, 0.94, smoothstep(0.3, 0.62, worn));
    let ink = mix(vec3f(0.62, 0.63, 0.62), vec3f(0.68, 0.40, 0.025), in.dash.z);
    var lit = env_lit(ink, vec3f(0.0, 1.0, 0.0), in.world);
    // Glass beads return the beam.
    lit += ink * headlights(in.world, vec3f(0.0, 1.0, 0.0)) * 0.6;
    let c = finish(mix(lit, air(in.world), haze(in.world)));
    return vec4f(c * cover, cover);
}
