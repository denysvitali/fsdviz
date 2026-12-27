// Copies of the models in models.rs.
struct ModelIn {
    @location(0) metres: vec3f,
    @location(1) share: vec4f,
    @location(2) normal: vec4f,
    @location(3) rgb: vec4f,
    @location(4) style: vec4u,
    // The copy: its foot, yaw and height, width and seed.
    @location(5) foot: vec3f,
    @location(6) size: vec2u,
}

struct ModelOut {
    @builtin(position) clip: vec4f,
    @location(0) rel: vec3f,
    @location(1) normal: vec3f,
    @location(2) uv: vec2f,
    @location(3) rgb: vec3f,
    @location(4) open: f32,
    @location(5) @interpolate(flat) part: vec2f,
    // Where to ask for shade.
    @location(6) spot: vec3f,
}

const BARK = 1u;
const FOLIAGE = 2u;
const METAL = 3u;
const LENS = 4u;
const SIGN = 5u;
const WOOD = 6u;
const LEAVES = 8u;
const FROND = 9u;
const GLASS = 10u;

@vertex
fn vs_model(in: ModelIn) -> ModelOut {
    let yaw = f32(in.size.x & 0xffffu) / 65536.0 * 2.0 * PI;
    let height = f32(in.size.x >> 16u) * 0.001;
    let width = f32(in.size.y & 0xffffu) * 0.001;
    let seed = f32(in.size.y >> 16u) / 65536.0;
    let part = in.style.x;
    let living = part == FOLIAGE || part == LEAVES;
    var share = in.share.xyz;
    if (living) {
        // No two crowns are alike: lean and swell them a little.
        let up = share.y * 6.0 + seed * 40.0;
        share += vec3f(sin(up), 0.35 * sin(share.x * 7.0 + seed * 90.0), cos(up * 1.3)) * 0.035;
    }
    let p = in.metres + share * vec3f(width, height, width);
    let c = cos(yaw);
    let s = sin(yaw);
    var out: ModelOut;
    out.rel = in.foot + vec3f(p.x * c - p.z * s, p.y, p.x * s + p.z * c);
    let n = in.normal.xyz;
    out.normal = vec3f(n.x * c - n.z * s, n.y, n.x * s + n.z * c);
    out.uv = vec2f(in.style.yz) / 255.0;
    out.open = f32(in.style.w) / 255.0;
    out.rgb = linear(in.rgb.rgb);
    if (living || part == FROND) {
        // Hues drift from blue-green to olive between neighbours, some are
        // darker.
        let warm = fract(seed * 7.31);
        out.rgb *= mix(vec3f(0.80, 0.94, 1.02), vec3f(1.22, 1.05, 0.78), warm) * (0.78 + 0.40 * fract(seed * 31.7));
    }
    out.spot = out.rel;
    if (part == LEAVES) {
        // Asked at one place per card, clear of its neighbours: flat cards
        // would shade each other along straight lines.
        out.spot += frame.sun.xyz * 0.16 * width;
        // One direction for the whole crown: parallel cards don't cut each
        // other in straight lines.
        let toward = select(-normalize(in.foot + vec3f(0.0, 0.6 * height, 0.0)), frame.facing.xyz, frame.facing.w > 0.5);
        let right = normalize(vec3f(toward.z, 0.0, -toward.x) + vec3f(1e-4, 0.0, 0.0));
        let up = cross(toward, right);
        let turn = in.normal.w * PI + seed * 6.0;
        let q = (out.uv * 2.0 - 1.0) * in.share.w * width;
        let r = vec2f(q.x * cos(turn) - q.y * sin(turn), q.x * sin(turn) + q.y * cos(turn));
        out.rel += right * r.x + up * r.y;
        // Each spray is a cushion, not a plate.
        let bulge = (right * r.x + up * r.y) / max(in.share.w * width, 0.01);
        out.normal = normalize(out.normal + bulge * 0.85 + toward * 0.25);
    }
    out.part = vec2f(f32(part), seed);
    out.clip = frame.clip * vec4f(out.rel, 1.0);
    return out;
}

// Black walker in a white triangle on blue, as in Switzerland and most of
// Europe. `p` from -1 to 1, up.
fn crossing_sign(p: vec2f, aa: f32) -> vec3f {
    let blue = vec3f(0.010, 0.095, 0.42);
    let white = vec3f(0.85);
    // The triangle.
    let q = p - vec2f(0.0, -0.02);
    let edge = max(-q.y - 0.62, abs(q.x) * 0.88 + q.y * 0.47 - 0.36);
    var c = mix(blue, white, 1.0 - smoothstep(-aa, aa, edge));
    // Head, body, two legs, two arms.
    var d = length(p - vec2f(0.05, 0.27)) - 0.085;
    d = min(d, limb(p, vec2f(0.03, 0.13), vec2f(-0.01, -0.13), 0.065));
    d = min(d, limb(p, vec2f(-0.01, -0.14), vec2f(0.16, -0.32), 0.04));
    d = min(d, limb(p, vec2f(0.16, -0.32), vec2f(0.17, -0.52), 0.035));
    d = min(d, limb(p, vec2f(-0.01, -0.14), vec2f(-0.08, -0.34), 0.04));
    d = min(d, limb(p, vec2f(-0.08, -0.34), vec2f(-0.23, -0.52), 0.035));
    d = min(d, limb(p, vec2f(0.03, 0.12), vec2f(0.20, -0.05), 0.03));
    d = min(d, limb(p, vec2f(0.02, 0.12), vec2f(-0.15, -0.05), 0.03));
    c = mix(c, vec3f(0.015), 1.0 - smoothstep(-aa, aa, d));
    // A white rim.
    let rim = max(abs(p.x), abs(p.y));
    return mix(c, white, within(rim, 0.93, 0.975, aa));
}

fn limb(p: vec2f, a: vec2f, b: vec2f, r: f32) -> f32 {
    let d = b - a;
    return length(p - a - d * clamp(dot(p - a, d) / dot(d, d), 0.0, 1.0)) - r;
}

@fragment
fn fs_model(in: ModelOut) -> @location(0) vec4f {
    let part = u32(in.part.x + 0.5);
    var n = normalize(in.normal);
    var albedo = in.rgb;
    var gloss = 0.0;
    var open = in.open;
    let aa = max(fwidth(in.uv.x), fwidth(in.uv.y));
    let site = (frame.ground * vec4f(in.rel, 1.0)).xyz;
    let foot = length(fwidth(in.rel));
    switch part {
        case BARK: {
            albedo *= 0.85 + 0.9 * (noise(vec2f(in.uv.x * 22.0, site.y * 2.6), foot * 9.0) - 0.5) + 0.15;
        }
        case FOLIAGE: {
            // Clumps of leaves catching light, for crowns too far for cards.
            let q = vec2f(site.x + site.z * 0.6, site.y * 1.2 + site.z * 0.7);
            let clumps = patches(q, 0.9, foot) + 0.7 * patches(q, 0.33, foot);
            n = normalize(n + vec3f(patches(q + 5.0, 0.8, foot), 0.3 * clumps, patches(q + 9.0, 0.8, foot)) * 1.3);
            albedo *= 1.0 + 0.95 * clumps;
            return finished(leaf_light(albedo, n, in.rel, in.spot, open), in.rel);
        }
        case METAL: { gloss = 0.16; }
        case LENS: { return finished(albedo * (0.55 + 0.5 * (1.0 - length(in.uv - 0.5))), in.rel); }
        case SIGN: { albedo = crossing_sign(in.uv * 2.0 - 1.0, aa * 2.0); gloss = 0.05; }
        case WOOD: { albedo *= 0.88 + 0.5 * (noise(vec2f((site.x + site.z) * 3.0, site.y * 40.0), foot * 20.0) - 0.5); }
        default: {}
    }
    if (dot(n, in.rel) > 0.0) { n = -n; }
    var c = lit(albedo, n, in.rel, open);
    if (gloss > 0.0) {
        let mirror = reflect(normalize(in.rel), n);
        c += sky(vec3f(mirror.x, abs(mirror.y), mirror.z)) * gloss;
    }
    return finished(c, in.rel);
}

// Leaves scatter light round the crown and let some through.
fn leaf_light(albedo: vec3f, n: vec3f, rel: vec3f, spot: vec3f, open: f32) -> vec3f {
    let facing = dot(n, frame.sun.xyz);
    let through = pow(max(dot(normalize(rel), frame.sun.xyz), 0.0), 3.0) * 0.45;
    let wrap = max((facing + 0.35) / 1.35, 0.0);
    var sun = 0.0;
    if (wrap + through > 0.0) { sun = mix(0.22, 1.0, sunlit(spot, frame.sun.xyz)); }
    return albedo * (SUN * wrap * sun * (0.45 + 0.55 * open) + SUN * vec3f(1.05, 1.05, 0.5) * through * sun * open + ambient(n) * open * 1.05);
}

fn holed(in: ModelOut) -> vec4f {
    let part = u32(in.part.x + 0.5);
    let rate = max(length(dpdx(in.uv)), length(dpdy(in.uv)));
    if (part == LEAVES) {
        let leaf = textureSampleLevel(leaf_map, tiled, in.uv, log2(max(rate * 256.0, 1.0)) - 0.3);
        let albedo = in.rgb * (0.30 + 1.45 * leaf.r) * mix(vec3f(0.93, 1.0, 1.05), vec3f(1.12, 1.03, 0.82), leaf.g);
        let n = normalize(normalize(in.normal) + vec3f(leaf.g - 0.5, 0.0, leaf.r - 0.5) * 0.6);
        return vec4f(leaf_light(albedo, n, in.rel, in.spot, in.open * (0.72 + 0.28 * leaf.b)), leaf.a);
    }
    if (part == FROND) {
        // Leaflets either side of a rib.
        let across = abs(in.uv.x * 2.0 - 1.0);
        let q = in.uv.y * 24.0 + across * 2.4;
        let gap = abs(fract(q) - 0.5) * 2.0;
        let soft = fwidth(q) * 2.0;
        let cut = mix(0.62, 1.0 - smoothstep(0.66 - soft, 0.72 + soft, gap * (0.35 + 0.75 * across)), 1.0 - smoothstep(0.5, 1.6, soft));
        let shade = 0.80 + 0.35 * (1.0 - gap) - 0.12 * across;
        return vec4f(leaf_light(in.rgb * shade, normalize(in.normal), in.rel, in.spot, in.open), max(cut, 1.0 - smoothstep(0.05, 0.09, across)));
    }
    let n = normalize(select(in.normal, -in.normal, dot(in.normal, in.rel) > 0.0));
    let view = normalize(in.rel);
    let mirror = reflect(view, n);
    let glance = 1.0 - abs(dot(view, n));
    return vec4f(in.rgb * 0.5 + sky(vec3f(mirror.x, abs(mirror.y), mirror.z)) * 0.5, 0.22 + 0.5 * glance * glance);
}

// Coverage from alpha, or a hard edge without multisampling.
@fragment
fn fs_cover(in: ModelOut) -> @location(0) vec4f {
    let c = holed(in);
    if (c.a < 0.06) { discard; }
    var a = c.a;
    if (in.part.x < 9.5) { a = clamp((c.a - 0.45) / max(fwidth(c.a), 0.15) + 0.5, 0.0, 1.0); }
    return vec4f(finished(c.rgb, in.rel).rgb, a);
}

@fragment
fn fs_cut(in: ModelOut) -> @location(0) vec4f {
    let c = holed(in);
    if (c.a < 0.45) { discard; }
    return finished(c.rgb, in.rel);
}

@fragment
fn fs_model_shadow(in: ModelOut) {
    if (in.part.x > 9.5) { discard; }
    if (in.part.x < 8.5 && textureSampleLevel(leaf_map, tiled, in.uv, 2.0).a < 0.45) { discard; }
}
