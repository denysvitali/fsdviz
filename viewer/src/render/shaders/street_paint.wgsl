// Paint of mapped roads and the rails of mapped tracks
// (render/layers/street_paint.rs), appended to scene.wgsl + env_common.wgsl. One instance per straight stroke. Every
// edge is filtered over the pixel's own footprint, so thin lines and far
// dashes fade instead of flickering.

struct Streets {
    axes: vec4f,  // scene x, z of the tile's east and north axes
    look: vec4f,  // scene x, z of its centre, opacity, metres per pixel at 1 m
    lanes: vec4f, // scene to the seen lanes, or zero
    memory: vec4f, // of `remembered`
    scanned: vec4f,
    region: vec4f, // where regional polygons replace generated markings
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
    @location(3) @interpolate(flat) dash: vec4f, // paint, period, ink, sweep length
    @location(4) tile: vec2f, // ground metres
}

// Whether the ground is steeper along or across a stroke than any road or
// railway: there the hill breaks off beside our own.
fn tilted(ends: vec4f, sides: vec4f) -> bool {
    let turn = mat2x2f(streets.axes.xy, streets.axes.zw);
    let a = turn * ends.xy + streets.look.xy;
    let b = turn * ends.zw + streets.look.xy;
    let side = turn * sides.xy * 2.2;
    let middle = 0.5 * (a + b);
    let up = vec4f(hill_at(a), hill_at(b), hill_at(middle + side), hill_at(middle - side));
    return abs(up.x - up.y) > 0.16 * length(b - a) + 0.3 || abs(up.z - up.w) > 0.9;
}

@vertex
fn vs_street(
    @builtin(vertex_index) k: u32,
    @location(0) ends: vec4f,
    @location(1) sides: vec4f,
    @location(2) line: vec4f, // along at both ends, half width, taper or half between rails
    @location(3) dash: vec4f, // paint, period, start, end
    @location(4) ink: vec2f, // ink, positive sweep length for regional polygons
) -> Stroke {
    let far = k >= 2u;
    let sign = select(-1.0, 1.0, (k & 1u) == 1u);
    var p = select(ends.xy, ends.zw, far);
    var along = select(line.x, line.y, far);
    let origin = streets.look.xy;
    let here = streets.axes.xy * p.x + streets.axes.zw * p.y + origin;
    // Room for the filter outside the stroke, along it only at its ends.
    let depth = project(vec3f(here.x, PAINT_Y, here.y)).w;
    let pad = clamp(depth * streets.look.w * 2.0, 0.01, 1.2);
    // A trapezoid's midpoints may not be perpendicular to its ends.
    let side = select(sides.xy, sides.zw, far);
    let tangent = select(normalize(ends.zw - ends.xy), vec2f(side.y, -side.x), ink.y > 0.0);
    let width = select(line.z, select(dash.x, dash.y, far), ink.y > 0.0);
    let epsilon = select(0.001, 0.0, ink.y > 0.0);
    let last = select(along <= dash.z + epsilon, along >= dash.w - epsilon, far);
    let extend = select(0.0, select(-pad, pad, far), last);
    p += tangent * extend + side * sign * (width + pad);
    along += extend;
    let ground = streets.axes.xy * p.x + streets.axes.zw * p.y + origin;
    let lift = lift_at(ground);
    let world = vec3f(ground.x, PAINT_Y + lift, ground.y);
    var out: Stroke;
    // On a slope it is straighter than the ground: nearer on the same line of
    // sight, nothing gets in between.
    out.clip = project_below(world, PAINT_ABOVE - select(0.0, 0.012 * frame.camera.y, lift != 0.0));
    // Run::select in street_paint.rs rejects groups beyond this reach.
    if (length(here) > FAR.y + 14.0 || (frame.hills[0].w > 0.0 && tilted(ends, sides))) {
        out.clip = vec4f(0.0, 0.0, -1.0, 1.0);
    }
    out.world = world;
    out.at = vec2f(sign * (width + pad), along);
    out.shape = vec4f(line.z, line.w, dash.z, dash.w);
    out.dash = vec4f(dash.xy, ink);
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
    let at = vec2f(world.x * t.x + world.y * t.y + t.z, world.y * t.x - world.x * t.y + t.w);
    // A recording's whole road is a square that wraps around.
    if (textureDimensions(seen).x == textureDimensions(seen).y) {
        let laid = textureSampleLevel(seen, seen_sampler, at / 768.0, 0.0);
        return 4.0 - 5.8 * laid.b;
    }
    let size = vec2f(255.0, 384.0);
    let pixel = at * 3.0 + vec2f(127.0, 329.5);
    let border = min(pixel, size - 1.0 - pixel);
    let fade = smoothstep(0.0, 19.0, min(border.x, border.y));
    let paint = textureSampleLevel(seen, seen_sampler, (pixel + 0.5) / size, 0.0);
    let d = 4.0 - 8.0 * fade * max(paint.r, paint.b);
    return select(d, 4.0, dot(t.xy, t.xy) < 0.5);
}

struct Ink {
    colour: vec3f,
    cover: f32,
    steel: f32, // share of it that is polished
}

fn over(below: Ink, colour: vec3f, share: f32) -> Ink {
    let cover = below.cover * (1.0 - share) + share;
    return Ink(mix(below.colour * below.cover, colour, share) / max(cover, 0.001), cover, below.steel * (1.0 - share));
}

// Sleepers and rails in one ribbon, so that far away they blend into one
// tone and not into each other's gaps. In a street there are only the
// rails, in their grooves.
fn railway(in: Stroke, foot: vec2f) -> Ink {
    let gauge = in.shape.y;
    var ink = Ink(vec3f(0.0), 0.0, 0.0);
    let flush = in.dash.z > 2.5;
    if (!flush) {
        let period = 0.6;
        let even = 0.25 / period;
        let each = (painted(in.at.y + 0.5 * foot.y + 60.0, 0.25, period) - painted(in.at.y - 0.5 * foot.y + 60.0, 0.25, period)) / foot.y;
        // Finer than two pixels they would only shimmer.
        let beam = mix(each, even, smoothstep(0.18, 0.4, foot.y));
        let close = 1.0 - smoothstep(0.15, 0.5, foot.y);
        let old = 1.0 + close * (0.4 * cloud_hash(vec2f(floor(in.at.y / period), 7.0)) - 0.2 + 0.5 * (grain(in.tile * 9.0) - 0.5));
        ink = over(ink, vec3f(0.27, 0.258, 0.235) * old, beam * share(in.at.x, foot.x, -in.shape.x, in.shape.x));
    }
    let side = array<f32, 2>(-gauge, gauge);
    for (var k = 0; k < 2; k++) {
        let x = side[k];
        ink = over(ink, vec3f(0.050, 0.040, 0.034), 0.9 * share(in.at.x, foot.x, x - 0.11, x + 0.11));
        let head = share(in.at.x, foot.x, x - 0.036, x + 0.036);
        ink = over(ink, vec3f(0.38, 0.37, 0.36), head);
        ink.steel += head;
    }
    return ink;
}

@fragment
fn fs_street(in: Stroke) -> @location(0) vec4f {
    let dx = dpdx(in.at);
    let dy = dpdy(in.at);
    let foot = max(vec2f(length(vec2f(dx.x, dy.x)), length(vec2f(dx.y, dy.y))), vec2f(0.004));
    let r = length(in.world.xz);
    let near = streets.look.z * (1.0 - smoothstep(FAR.x, FAR.y, r));
    if (in.dash.z > 1.5) {
        let track = railway(in, foot);
        // The photo of Hybrid has rails of its own.
        let cover = track.cover * near * (1.0 - select(frame.scenery.z, 0.0, in.dash.z > 2.5));
        if (cover < 0.004) {
            discard;
        }
        let up = vec3f(0.0, 1.0, 0.0);
        let away = normalize(in.world - frame.camera.xyz);
        let sky = sky_reflection(reflect(away, up), 0.4) * 0.35 * track.steel / max(track.cover, 0.001);
        let lit = bare_lit(track.colour, up, in.world) + sky;
        return vec4f(finish(mix(lit, air(in.world), haze(in.world))) * cover, cover);
    }
    let regional = in.dash.w > 0.0;
    if (!regional && all(in.tile >= streets.region.xy) && all(in.tile < streets.region.zw)) {
        discard;
    }
    let length_ = in.shape.w - in.shape.z;
    var half = in.shape.x * (1.0 - in.shape.y * clamp((in.at.y - in.shape.z) / max(length_, 0.01), 0.0, 1.0));
    if (regional) {
        // A measured trapezoid has widths in place of a dash pattern.
        half = mix(in.dash.x, in.dash.y, clamp(in.at.y / in.dash.w, 0.0, 1.0));
    }
    var cover = share(in.at.x, foot.x, -half, half);
    if (!regional && in.dash.y > 0.0) {
        let lo = clamp(in.at.y - 0.5 * foot.y, in.shape.z, in.shape.w);
        let hi = clamp(in.at.y + 0.5 * foot.y, in.shape.z, in.shape.w);
        cover *= (painted(hi, in.dash.x, in.dash.y) - painted(lo, in.dash.x, in.dash.y)) / foot.y;
    } else {
        cover *= share(in.at.y, foot.y, in.shape.z, in.shape.w);
    }
    // Most of a thin stroke's quad is room for the filter.
    if (cover * near < 0.004) {
        discard;
    }
    // Recorded paint is the evidence on every lane the car saw.
    cover *= 1.0 - remembered(scanned_map, seen_sampler, streets.memory, streets.scanned, in.world.xz);
    cover *= smoothstep(0.6, 2.6, past_seen(in.world.xz)) * near;
    if (cover < 0.004) {
        discard;
    }
    // Tyres and asphalt aggregate weather it thin in patches, finer than a pixel further out.
    let close = 1.0 - smoothstep(0.04, 0.18, max(foot.x, foot.y));
    let fine = mix(0.5, grain(in.tile * 14.0), 1.0 - smoothstep(0.02, 0.08, max(foot.x, foot.y)));
    let worn = mix(0.5, grain(in.tile * 5.0), close) * 0.45 + grain(in.tile * 0.45) * 0.35 + fine * 0.20;
    cover *= mix(0.60, 0.94, smoothstep(0.28, 0.64, worn));
    // The recorded paint's albedo and light (paint.wgsl), or a line would
    // change colour where one takes over from the other.
    let line = mix(vec3f(0.49, 0.48, 0.445), vec3f(0.56, 0.33, 0.036), max(0.0, in.dash.z));
    let ink = select(line, vec3f(0.31, 0.052, 0.042), in.dash.z < -0.5) * (0.90 + 0.2 * worn);
    var lit = ink * adapted(bare_lit(vec3f(1.0), vec3f(0.0, 1.0, 0.0), in.world), 0.75);
    // Glass beads return the beam.
    lit += ink * headlights(in.world, vec3f(0.0, 1.0, 0.0)) * 0.6;
    let c = finish(mix(lit, air(in.world), haze(in.world)));
    return vec4f(c * cover, cover);
}
