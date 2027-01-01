// Park assist overlays (render/layers/clearance.rs), appended to
// scene.wgsl + env_common.wgsl. Scene styles sit in the scene frame; CHIP
// and STROKE are pinned to a scene point and offset in CSS pixels, drawn
// over everything. Each quad carries its own coordinates in `shape` and a
// style; the fragment stage draws glows, gradients and anti-aliased edges.
// Premultiplied output: alpha below the colour weight adds light (glow).

struct Park {
    // replay seconds (drives the STOP pulse, so paused frames hold still),
    // presence (fades everything out between 8 and 12 km/h),
    // 2 / CSS viewport width and height
    clock: vec4f,
}

@group(1) @binding(8) var<uniform> park: Park;

struct ParkOut {
    @builtin(position) clip: vec4f,
    @location(0) color: vec4f,
    @location(1) shape: vec4f,
}

const LINE: f32 = 0.;
const FENCE: f32 = 1.;
const DASH: f32 = 2.;
const GAP: f32 = 4.;
const CHIP: f32 = 5.;
const DOT: f32 = 6.;
const CASING: f32 = 7.;
const STROKE: f32 = 8.;
// Chips have their full size from this many CSS pixels per metre.
const CHIP_FULL: f32 = 32.;

@vertex
fn vs_park(@location(0) position: vec3f, @location(1) color: vec4f, @location(2) shape: vec4f, @location(3) screen: vec2f) -> ParkOut {
    var out: ParkOut;
    var clip = project(position);
    let style = round(shape.z);
    if (style == CHIP || style == STROKE) {
        // CSS pixels per metre at the anchor. Zoomed out, the chip shrinks
        // with the car instead of covering it.
        let row = vec3f(frame.view_proj[0].y, frame.view_proj[1].y, frame.view_proj[2].y);
        let scale = min(length(row) / (max(clip.w, 0.01) * park.clock.w * CHIP_FULL), 1.);
        // Behind the camera: off screen. Else in front of everything.
        clip = select(vec4f(clip.xy + screen * scale * park.clock.zw * clip.w, 0., clip.w), vec4f(2., 2., 2., 1.), clip.w <= 0.);
    }
    out.clip = clip;
    out.color = color;
    out.shape = shape;
    return out;
}

// 1 inside `edge`, 0 outside, over one pixel (`aa`, the screen-space
// rate of `d`). Derivatives come from fs_park: styles branch per quad.
fn inside(d: f32, edge: f32, aa: f32) -> f32 {
    return clamp((edge - d) / max(aa, 1e-4) + 0.5, 0., 1.);
}

fn pulse(on: bool) -> f32 {
    return select(1., 0.72 + 0.28 * sin(park.clock.x * 7.5), on);
}

fn round_box(p: vec2f, half: vec2f, r: f32) -> f32 {
    let q = abs(p) - half + vec2f(r);
    return length(max(q, vec2f(0.))) + min(max(q.x, q.y), 0.) - r;
}

// (colour, coverage), not premultiplied.
fn shade(c: vec3f, a: f32, s: vec4f, aa: vec2f) -> vec4f {
    // Interpolation can turn 5 into 4.9999995: compare whole numbers.
    let style = round(s.z);
    if (style == LINE) {
        // u across (−1…1), w the core's share of the half width.
        let d = abs(s.x);
        let core = inside(d, s.w, aa.x);
        let glow = exp(-6. * max(d - s.w, 0.) / max(1. - s.w, 1e-3)) * (1. - d);
        return vec4f(mix(c, vec3f(1.), 0.25 * core), max(core, 0.4 * glow) * a);
    }
    if (style == CASING) {
        let d = abs(s.x);
        return vec4f(c, (1. - d * d) * (1. - d) * a);
    }
    if (style == FENCE) {
        // v up the fence (0…1): a foot, translucent centre and fine upper edge.
        // Multisampling can ask for it just past an edge.
        let v = saturate(s.y);
        let body = 0.09 + 0.42 * (1. - v) * (1. - v);
        let foot = 1. - smoothstep(0., 0.06, v);
        let rim = smoothstep(0.92 - min(0.14, aa.y), 1., v);
        return vec4f(c, min(1., body + 0.5 * foot + 0.48 * rim) * a);
    }
    if (style == DASH) {
        // u across, v along in metres: 18 cm dashes every 30 cm.
        let core = inside(abs(s.x), s.w, aa.x);
        let on = inside(abs(fract(s.y / 0.3) - 0.5) * 0.3, 0.09, aa.y);
        return vec4f(c, core * on * a);
    }
    if (style == GAP) {
        // u from the body (0) to the zone's nearest return (1), v along
        // in metres, |w| the zone's length: deepening towards the return,
        // parted from the next zone.
        let len = abs(s.w);
        let ends = smoothstep(0.03, 0.08, min(s.y, len - s.y));
        let wash = 0.05 + 0.55 * pow(saturate(s.x), 1.4) + 0.5 * inside(abs(s.x - 0.975), 0.025, aa.x);
        return vec4f(c, min(wash, 1.) * inside(s.x, 1., aa.x) * ends * a * pulse(s.w < 0.));
    }
    if (style == CHIP) {
        // u, v in half heights from the centre; |w| the half width. A
        // rounded box over a soft drop shadow: dark and ringed in `c`,
        // or filled with it (w < 0, pulsing).
        let px = max(aa.x, aa.y);
        let half = vec2f(abs(s.w), 1.);
        let r = min(1., 11. * px);
        let d = round_box(s.xy, half, r);
        let body = inside(d, 0., px);
        let shadow = 0.38 * (1. - smoothstep(-3. * px, 10. * px, round_box(s.xy + vec2f(0., 2.5 * px), half, r)));
        var fill = mix(rgb(0x0b111cu), rgb(0x1b2536u), 0.5 + 0.5 * s.y);
        var rim = inside(abs(d + 1.25 * px), 0.75 * px, px);
        if (s.w < 0.) {
            fill = c * mix(0.78, 1.08, 0.5 + 0.5 * s.y) * pulse(true);
            rim = 0.35 * inside(abs(d + 1. * px), 0.5 * px, px);
        }
        let ink = mix(fill, select(c, vec3f(1.), s.w < 0.), rim);
        let cover = body * 0.93;
        let alpha = cover + shadow * (1. - cover);
        return vec4f(ink * cover / max(alpha, 1e-4), alpha);
    }
    if (style == STROKE) {
        // u across in radii, v along in radii from the start; w the length.
        let d = length(vec2f(s.x, s.y - clamp(s.y, 0., s.w)));
        return vec4f(c, inside(d, 1., max(aa.x, aa.y)) * a);
    }
    // DOT: u, v across (−1…1): a ring with a bright centre.
    let d = length(s.xy);
    let w = max(aa.x, aa.y);
    let core = inside(d, 0.2, w);
    let ring = inside(abs(d - 0.62), 0.1, w);
    let glow = exp(-5. * abs(d - 0.62)) * (1. - d);
    return vec4f(mix(c, vec3f(1.), 0.5 * core), max(max(core, ring), 0.5 * glow) * a * pulse(s.w < 0.));
}

@fragment
fn fs_park(in: ParkOut) -> @location(0) vec4f {
    let s = shade(in.color.rgb, in.color.a, in.shape, fwidth(in.shape.xy));
    let alpha = clamp(s.a, 0., 1.) * park.clock.y;
    // Chips are interface: encoded, not tone mapped.
    let style = round(in.shape.z);
    var rgb = finish(s.rgb);
    if (style == CHIP || style == STROKE) {
        rgb = select(min(s.rgb, vec3f(1.)), srgb(clamp(s.rgb, vec3f(0.), vec3f(1.))), frame.fog.w > 0.5);
    }
    return vec4f(rgb * alpha, alpha);
}
