@group(0) @binding(3) var leaf_map: texture_2d<f32>;
@group(0) @binding(4) var bark_map: texture_2d<f32>;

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
    // Material and light reaching a leaf, or emitted by a lamp.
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
    let height = f32(in.size.x >> 16u) * 0.001;
    let width = f32(in.size.y & 0xffffu) * 0.001;
    let seed = f32(in.size.y >> 16u) / 65536.0;
    let part = in.style.x;
    let leaves = part >= LEAVES && part < GLASS;
    let tree = leaves || part == BARK;
    let yaw = f32(in.size.x & select(0xffffu, 0xff00u, tree)) / 65536.0 * 2.0 * PI;
    var share = in.share.xyz;
    // No two crowns are alike: swell them a little.
    if (leaves && in.share.w > 0.0) { share += vec3f(sin(share.y * 6.0 + seed * 40.0), 0.3 * sin(share.x * 7.0 + seed * 90.0), cos(share.y * 7.8 + seed * 52.0)) * 0.025; }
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
    var daylight = 1.0;
    if (tree) {
        // Angular heights of the four neighbouring sectors of forest.
        // The crowns up a slope can shade the trees below them, even on
        // the opposite side of a lake where the shadow atlas ends.
        let h = vec4f((vec4u(in.size.x) >> vec4u(0, 2, 4, 6)) & vec4u(3u)) / 3.0;
        let toward = max(vec4f(frame.sun.xz, -frame.sun.xz), vec4f(0.0));
        let horizon = dot(toward * toward, h) / max(0.01, dot(toward, toward));
        let depth = 1.0 - smoothstep(0.45, 1.08, share.y);
        let stand = dot(h, vec4f(0.25));
        out.open *= 1.0 - stand * (0.07 + 0.30 * depth);
        let cover = smoothstep(-0.19, 0.29, horizon - frame.sun.y + 0.39 * (depth - 0.5));
        let far = smoothstep(90.0, 250.0, length(in.foot));
        daylight = 1.0 - 0.84 * cover * smoothstep(0.03, 0.35, horizon) * (0.18 + 0.82 * far);
    }
    if (part == BARK) {
        out.uv = vec2f(in.style.yz) / vec2f(60.0, 16.0);
        // The root flare sees less sky and picks up splashes from
        // the ground. Scale the damp patch in metres on every tree.
        let root = smoothstep(0.0, 0.54, p.y);
        let tint = mix(vec3f(0.36, 0.41, 0.33), vec3f(1.0), root);
        out.rgb *= tint * (0.85 + 0.3 * fract(seed * 5.7)) * (0.45 + 0.55 * daylight);
    }
    if (leaves) {
        // Some trees are darker, some yellower.
        out.rgb *= mix(vec3f(0.76, 0.90, 1.24), vec3f(1.11, 1.0, 0.86), fract(seed * 7.31)) * (0.87 + 0.28 * fract(seed * 31.7));
        let cell = part - LEAVES;
        let corner = vec2f(in.style.yz) / 255.0 - 0.5;
        if (in.share.w == 0.0) {
            // Individual folded leaves keep their orientation in all passes.
            out.spot = out.rel + frame.sun.xyz * (width * 0.035);
        } else {
            // One direction for the whole crown: parallel cards don't cut each
            // other in straight lines.
            let shaded = frame.facing.w > 0.5;
            let toward = select(-normalize(in.foot + vec3f(0.0, 0.6 * height, 0.0)), frame.facing.xyz, shaded);
            let right = normalize(vec3f(toward.z, 0.0, -toward.x) + vec3f(1e-4, 0.0, 0.0));
            let up = cross(toward, right);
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
            let across = vec2f(along.y, -along.x);
            let size = in.share.w * width;
            // Smaller ones let spots of sun through.
            let r = (across * corner.x + along * corner.y * long) * size * select(1.0, 0.76, shaded);
            out.rel += right * r.x + up * r.y;
            // Asked well in front of the crown: its own leaves would cover it
            // with noise.
            out.spot = out.rel + frame.sun.xyz * (0.055 * width + 0.42 * size);
            // Each spray is a cushion, not a plate.
            out.normal = out.normal + (right * r.x + up * r.y) / max(size, 0.01) * 1.3 + toward * 0.25;
        }
        out.cell = (vec2f(f32(cell % 4u), f32(cell / 4u)) + vec2f(corner.x, -corner.y) * 0.99 + 0.5) * vec2f(0.25, 0.5);
    }
    // Long suspended lamps hang in tunnels and stay lit in daylight.
    // The negative offset locates the lens in the same mesh as a wire lamp.
    let ceiling = in.share.w < 0.0 && width > 1.0;
    out.part = vec2f(f32(part), select(select(frame.sunlight.w, 1.0, ceiling), daylight, leaves));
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
    var roughness = 0.0;
    var open = in.open;
    let aa = max(fwidth(in.uv.x), fwidth(in.uv.y));
    let site = (frame.ground * vec4f(in.rel, 1.0)).xyz;
    let foot = length(fwidth(in.rel));
    switch part {
        case BARK: {
            albedo *= textureSampleGrad(bark_map, tiled, in.uv, dpdx(in.uv), dpdy(in.uv)).r / 0.22;
        }
        case METAL: { roughness = 0.42; }
        case LENS: {
            // Street and ceiling lights emit. A signal without an observed state
            // shows three dark, tinted lenses, with daylight on the glass.
            if (albedo.b >= 0.4) {
                return albedo * (ambient(n) + vec3f(5.0, 4.5, 3.9) * in.part.y);
            }
            let rim = smoothstep(0.27, 0.50, length(in.uv - 0.5));
            let sheen = 1.0 - smoothstep(0.06, 0.27, distance(in.uv, vec2f(0.37, 0.68)));
            return ((0.24 - 0.19 * rim) * albedo + 0.025 + 0.16 * sheen) * frame.skylight.rgb;
        }
        case SIGN: { albedo = crossing_sign(in.uv * 2.0 - 1.0, aa * 2.0); roughness = 0.52; }
        case WOOD: { albedo *= 0.88 + 0.5 * (noise(vec2f((site.x + site.z) * 3.0, site.y * 40.0), foot * 20.0) - 0.5); }
        default: {}
    }
    if (dot(n, in.rel) > 0.0) { n = -n; }
    let metal = select(0.0, bare_metal(albedo), part == METAL);
    var c = material_light(albedo, n, n, in.rel, open, roughness, metal);
    // A crown hides the sky from the overhead camera but also scatters
    // light onto the bark. Transmitted daylight is richest in green.
    if (part == BARK) { c += albedo * frame.skylight.rgb * vec3f(0.31, 0.32, 0.21) * (1.0 - frame.dome.w); }
    if (part == SIGN) { c += albedo * returned(in.rel); }
    return c;
}

@fragment
fn fs_model(in: ModelOut) -> @location(0) vec4f {
    dithered(in.clip);
    if (in_the_way(in.rel, in.clip.xy)) { discard; }
    return finished(solid(in), in.rel);
}

// On the edge of a broadleaf spray the bright, outward-facing
// leaves hide the next spray. Leave gaps between them. The same
// coverage casts the shadow and breaks up the reflection.
fn leaf_alpha(in: ModelOut, leaf: vec4f) -> f32 {
    if (in.part.x >= 11.5) { return leaf.a; }
    let xy = in.uv * 2.0 - 1.0;
    let rim = smoothstep(0.02, 0.66, dot(xy, xy));
    let cluster = smoothstep(0.025, 0.33, leaf.g);
    return leaf.a * mix(1.0, cluster, 0.17 + 0.83 * rim) * (1.0 - smoothstep(0.94, 1.0, max(abs(xy.x), abs(xy.y))));
}

fn holed(in: ModelOut) -> vec4f {
    if (in.part.x < 7.5) { return vec4f(solid(in), 1.0); }
    if (in.part.x < 15.5) {
        let texel = in.cell * vec2f(1024.0, 512.0);
        let mip = 0.5 * log2(max(max(dot(dpdx(texel), dpdx(texel)), dot(dpdy(texel), dpdy(texel))), 1.0));
        let leaf = textureSampleLevel(leaf_map, tiled, in.cell, mip);
        // The picture averages 22 % grey, so that the tree's colour tints it.
        let albedo = mix(leaf.rgb, vec3f(0.22), 0.25) / 0.22 * in.rgb;
        let n = normalize(in.normal);
        let facing = dot(n, frame.sun.xyz);
        // Thin leaves glow when the sun stands behind them.
        let behind = max(dot(normalize(in.rel), frame.sun.xyz), 0.0);
        // Small leaves turn away from the mean normal of the spray.
        // Even on the far side a few turn back towards the sun.
        let angle = clamp(leaf.g - 0.22, -0.2, 0.2);
        let light = saturate(0.63 * facing + 0.29 + 0.83 * angle);
        // Light lost going through each layer makes the centre of a crown
        // dark even when the leaves around its rim are translucent.
        let outer = in.open * (0.25 + 0.75 * in.open);
        let through = (1.0 - light) * (0.08 + 1.2 * pow(behind, 4.0)) * outer;
        // The leaves on a branch sample different parts of a shadow.
        // The mottling shrinks with the detail in the filtered leaf texture.
        let spread = vec3f(leaf.g - leaf.r, leaf.g - 0.22, leaf.b - leaf.g);
        let sun = mix(0.12, in.part.y, sunlit(in.spot + 0.58 * spread, frame.sun.xyz));
        let beam = frame.sunlight.rgb * sun * (light + vec3f(1.34, 1.07, 0.34) * through);
        // Wax on the upper leaves reflects the sky. The sheltered
        // leaves under the crown are lit through the ones above.
        let high = saturate(0.5 + 0.5 * n.y);
        let wax = mix(0.012, 0.048, high * high) * (1.0 - frame.dome.w);
        let canopy = frame.skylight.rgb * (wax * outer * sun);
        let shade = ambient(n) * mix(0.94, 1.2, frame.dome.w);
        let c = albedo * outer * (beam + shade) + canopy + lamplit(albedo * in.open, lamplight(in.rel, n));
        // Each mip already holds the fraction of the texel covered
        // by leaves. Keep it as the spray shrinks into the distance.
        return vec4f(c, leaf_alpha(in, leaf));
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
    if (gone > 0.99 || c.a < 0.06) { discard; }
    var a = c.a;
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
    if (in.part.x > 15.5 || leaf_alpha(in, textureSampleLevel(leaf_map, tiled, in.cell, 1.0)) < 0.42) { discard; }
}

@fragment
fn fs_reflected_model(in: ModelOut) -> @location(0) vec4f {
    if (in.part.x >= 7.5 && (in.part.x > 15.5 || leaf_alpha(in, textureSampleLevel(leaf_map, tiled, in.cell, 2.0)) < 0.42)) { discard; }
    let lens = in.part.x == f32(LENS) && in.rgb.b >= 0.4;
    let glow = select(vec3f(0.0), in.rgb * vec3f(5.0, 4.5, 3.9) * in.part.y, lens);
    return reflected_colour(in.rel, normalize(in.normal), in.rgb * in.open, glow);
}
