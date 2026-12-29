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
    @location(7) cell: vec2f,
}

const BARK = 1u;
const METAL = 3u;
const LENS = 4u;
const SIGN = 5u;
const WOOD = 6u;
// Eight cells of the picture.
const LEAVES = 8u;
const GLASS = 16u;

@vertex
fn vs_model(in: ModelIn) -> ModelOut {
    let yaw = f32(in.size.x & 0xffffu) / 65536.0 * 2.0 * PI;
    let height = f32(in.size.x >> 16u) * 0.001;
    let width = f32(in.size.y & 0xffffu) * 0.001;
    let seed = f32(in.size.y >> 16u) / 65536.0;
    let part = in.style.x;
    let leaves = part >= LEAVES && part < GLASS;
    var share = in.share.xyz;
    // No two crowns are alike: swell them a little.
    if (leaves) { share += vec3f(sin(share.y * 6.0 + seed * 40.0), 0.3 * sin(share.x * 7.0 + seed * 90.0), cos(share.y * 7.8 + seed * 52.0)) * 0.025; }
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
    out.spot = out.rel;
    if (part == BARK) {
        out.uv = vec2f(in.style.yz) / vec2f(60.0, 16.0);
        out.rgb *= 0.85 + 0.3 * fract(seed * 5.7);
    }
    if (leaves) {
        // Some trees are darker, some yellower.
        out.rgb *= mix(vec3f(0.80, 0.95, 1.06), vec3f(1.15, 1.05, 0.84), fract(seed * 7.31)) * (0.80 + 0.45 * fract(seed * 31.7));
        // One direction for the whole crown: parallel cards don't cut each
        // other in straight lines.
        let shaded = frame.facing.w > 0.5;
        let toward = select(-normalize(in.foot + vec3f(0.0, 0.6 * height, 0.0)), frame.facing.xyz, shaded);
        let right = normalize(vec3f(toward.z, 0.0, -toward.x) + vec3f(1e-4, 0.0, 0.0));
        let up = cross(toward, right);
        let cell = part - LEAVES;
        var along = vec2f(-sin(in.normal.w * PI), cos(in.normal.w * PI));
        var long = 1.0;
        if (cell == 7u) {
            // A palm's leaf points away from the trunk and shortens as it
            // turns to us.
            let stalk = vec2f(dot(out.normal, right), dot(out.normal, up));
            long = max(length(stalk), 0.45);
            along = normalize(stalk + vec2f(1e-4, 1e-4));
        } else if (cell == 6u) {
            // Boughs lie level.
            long = 0.62;
        }
        let corner = vec2f(in.style.yz) / 255.0 - 0.5;
        let across = vec2f(along.y, -along.x);
        let size = in.share.w * width;
        // Smaller ones let spots of sun through.
        let r = (across * corner.x + along * corner.y * long) * size * select(1.0, 0.76, shaded);
        out.rel += right * r.x + up * r.y;
        // Asked well in front of the crown: its own leaves would cover it
        // with noise.
        out.spot = out.rel + frame.sun.xyz * (0.10 * width + 0.6 * size);
        // Each spray is a cushion, not a plate.
        out.normal = out.normal + (right * r.x + up * r.y) / max(size, 0.01) * 1.3 + toward * 0.25;
        out.cell = (vec2f(f32(cell % 4u), f32(cell / 4u)) + vec2f(corner.x, -corner.y) * 0.99 + 0.5) * vec2f(0.25, 0.5);
    }
    // Long suspended lamps hang in tunnels and stay lit in daylight.
    // The negative offset locates the lens in the same mesh as a wire lamp.
    let ceiling = in.share.w < 0.0 && width > 1.0;
    out.part = vec2f(f32(part), select(frame.sunlight.w, 1.0, ceiling));
    // A lit lens is never smaller than about a pixel.
    if (part == LENS) {
        let pixel = length(out.rel) * frame.look.z;
        if (ceiling) {
            // Seen almost edge on. Thicken the diffuser downwards, keeping
            // all its faces joined and the housing against the ceiling.
            out.rel.y -= step(in.metres.y, in.share.w) * clamp(pixel * 0.8, 0.035, 0.20);
        } else {
            out.rel += out.normal * (pixel * 0.6 * frame.sunlight.w);
        }
    }
    out.clip = frame.clip * vec4f(out.rel, 1.0);
    // A free road rules out a post, but the car passes under ceiling lights.
    if (!ceiling && frame.seen[0].w > 0.0 && seen_at(in.foot).y > 0.5) { out.clip = vec4f(0.0, 0.0, 2.0, 1.0); }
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

fn solid(in: ModelOut) -> vec3f {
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
            albedo *= textureSampleGrad(bark_map, tiled, in.uv, dpdx(in.uv), dpdy(in.uv)).r / 0.22;
        }
        case METAL: { gloss = 0.16; }
        case LENS: {
            // Lamps are near white. What signals show the map doesn't know.
            let on = in.part.y * step(0.4, albedo.b);
            return albedo * ((0.55 + 0.5 * (1.0 - length(in.uv - 0.5))) * mix(1.0, 0.25, frame.dome.w) + vec3f(5.0, 4.5, 3.9) * on);
        }
        case SIGN: { albedo = crossing_sign(in.uv * 2.0 - 1.0, aa * 2.0); gloss = 0.05; }
        case WOOD: { albedo *= 0.88 + 0.5 * (noise(vec2f((site.x + site.z) * 3.0, site.y * 40.0), foot * 20.0) - 0.5); }
        default: {}
    }
    if (dot(n, in.rel) > 0.0) { n = -n; }
    var c = lit(albedo, n, in.rel, open);
    if (part == SIGN) { c += albedo * returned(in.rel); }
    if (gloss > 0.0) {
        let mirror = reflect(normalize(in.rel), n);
        let seen = sky(vec3f(mirror.x, abs(mirror.y), mirror.z), 4.0);
        c += mix(seen, vec3f(luma(seen)), 0.6) * gloss;
    }
    return c;
}

@fragment
fn fs_model(in: ModelOut) -> @location(0) vec4f {
    dithered(in.clip);
    if (in_the_way(in.rel, in.clip.xy)) { discard; }
    return finished(solid(in), in.rel);
}

fn holed(in: ModelOut) -> vec4f {
    if (in.part.x < 7.5) { return vec4f(solid(in), 1.0); }
    if (in.part.x < 15.5) {
        let texel = in.cell * vec2f(1024.0, 512.0);
        let mip = 0.5 * log2(max(max(dot(dpdx(texel), dpdx(texel)), dot(dpdy(texel), dpdy(texel))), 1.0));
        let leaf = textureSampleLevel(leaf_map, tiled, in.cell, max(mip - 0.4, 0.0));
        // The picture averages 22 % grey, so that the tree's colour tints it.
        let albedo = mix(leaf.rgb, vec3f(0.22), 0.12) / 0.22 * in.rgb;
        let n = normalize(in.normal);
        let facing = dot(n, frame.sun.xyz);
        // Thin leaves glow when the sun stands behind them.
        let behind = max(dot(normalize(in.rel), frame.sun.xyz), 0.0);
        var light = clamp(facing * 0.62 + 0.38, 0.0, 1.0);
        let through = (1.0 - light) * (0.12 + 0.75 * behind * behind * behind);
        // Light seeps through the leaves above.
        let sun = mix(0.40, 1.0, sunlit(in.spot, frame.sun.xyz));
        // Averaging thins out small leaves in the distance.
        return vec4f(albedo * in.open * (frame.sunlight.rgb * sun * (1.35 * light + vec3f(1.25, 1.2, 0.45) * through) + ambient(n) * 1.2) + lamplit(albedo * in.open, lamplight(in.rel, n)), leaf.a * (1.0 + mip * 0.28));
    }
    let n = normalize(select(in.normal, -in.normal, dot(in.normal, in.rel) > 0.0));
    let view = normalize(in.rel);
    let mirror = reflect(view, n);
    let glance = 1.0 - abs(dot(view, n));
    return vec4f(in.rgb * 0.4 + sky(vec3f(mirror.x, abs(mirror.y), mirror.z), 2.0) * 0.5, 0.22 + 0.5 * glance * glance);
}

fn opens(in: ModelOut) -> f32 {
    if (in.part.x < 7.5 || in.part.x > 15.5) { return 0.0; }
    return parted(in.rel);
}

// Coverage from alpha, or a hard edge without multisampling.
@fragment
fn fs_cover(in: ModelOut) -> @location(0) vec4f {
    dithered(in.clip);
    let c = holed(in);
    let gone = max(yields(in.rel), opens(in));
    if (gone > 0.99 || c.a < select(0.06, 0.42, in.part.x < 15.5)) { discard; }
    var a = c.a;
    if (in.part.x > 7.5 && in.part.x < 15.5) { a = clamp((c.a - 0.42) / max(fwidth(c.a), 0.05), 0.0, 1.0); }
    // Four samples a pixel, and grain between their steps.
    if (gone > 0.0) { a = clamp(a * (1.0 - gone) + (grainy(in.clip.xy) - 0.5) * 0.25, 0.0, 1.0); }
    return vec4f(finished(c.rgb, in.rel).rgb, a);
}

@fragment
fn fs_cut(in: ModelOut) -> @location(0) vec4f {
    dithered(in.clip);
    let c = holed(in);
    if (c.a < 0.42 || max(yields(in.rel), opens(in)) > grainy(in.clip.xy)) { discard; }
    return finished(c.rgb, in.rel);
}

@fragment
fn fs_model_shadow(in: ModelOut) {
    if (in.part.x < 7.5) { return; }
    if (in.part.x > 15.5 || textureSampleLevel(leaf_map, tiled, in.cell, 1.0).a < 0.42) { discard; }
}
