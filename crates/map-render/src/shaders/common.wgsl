// Slopes are wanted where a surface has them, whatever the ones beside it do.
diagnostic(off, derivative_uniformity);

// Shared by every pipeline (pipelines.rs prepends it). Places are relative to
// the eye: x east, y up, z south.
struct Frame {
    clip: mat4x4f,
    unclip: mat4x4f,
    // To the atlas of shadows, by cascade. Depth is 0 at the sun.
    shadow: array<mat4x4f, 2>,
    // To metres that stay put on the ground.
    ground: mat4x4f,
    // Toward the sun. w: how dark shadows are, 0 without any.
    sun: vec4f,
    // Where cards look in a shadow pass, else 0. w: 1 when set.
    facing: vec4f,
    // Shadow texels in metres by cascade, one over the atlas's width, and
    // where the last cascade starts to fade.
    texel: vec4f,
    // Metres from the eye down to the land beyond the tiles, 1 to encode
    // sRGB here, radians a pixel covers, debug mode.
    look: vec4f,
    // To the map of what hides the sky, drawn from straight above. Depth is 0
    // at the top.
    cover: mat4x4f,
    // Its depth in metres, 0 without one, its radius, and the exposure.
    canopy: vec4f,
    // The host's light (light.rs): of the sun and how many lamps are lit, of
    // the sky and one over the reach of sight, from below, and what walls
    // send into the shade.
    sunlight: vec4f,
    skylight: vec4f,
    groundlight: vec4f,
    bounce: vec4f,
    haze: vec4f,
    // Tints the sky's photo. w: how much of the tone curve is a night's.
    dome: vec4f,
    // From here to the picture of street light (lamps.rs): u, v, and metres
    // above its middle. Then where it counts (x, z), and the lamps' power.
    lamps: array<vec4f, 3>,
    pool: vec4f,
    // Of a host (host.rs): to its scene, to its map of shadows from there, its
    // car's front, rear, headlamps and brakes, its picture of what its car saw,
    // where nothing may stand in the way, where it is going, and a texel of its shadows, how far
    // the ground lies lower, 1 with a host or 2 with its sky, the depth of the
    // sky.
    scene: mat4x4f,
    throws: mat4x4f,
    beam: vec4f,
    seen: array<vec4f, 2>,
    sight: vec4f,
    // How far what is above the car opens, from which height, and how far around.
    cut: vec4f,
    path: vec4f,
    host: vec4f,
}

@group(0) @binding(0) var<uniform> frame: Frame;
@group(0) @binding(1) var tiled: sampler;
@group(0) @binding(2) var noise_map: texture_2d<f32>;
@group(0) @binding(3) var leaf_map: texture_2d<f32>;
@group(0) @binding(4) var bark_map: texture_2d<f32>;
@group(0) @binding(5) var grain_map: texture_2d<f32>;
@group(0) @binding(6) var room_map: texture_2d<f32>;
@group(0) @binding(7) var turf_map: texture_2d<f32>;
@group(0) @binding(8) var sky_map: texture_2d<f32>;
@group(0) @binding(9) var clamped: sampler;
@group(0) @binding(10) var lamp_map: texture_2d<f32>;
@group(0) @binding(11) var seen_map: texture_2d<f32>;
@group(1) @binding(0) var shadow_map: texture_depth_2d;
@group(1) @binding(1) var shadow_sampler: sampler_comparison;
@group(1) @binding(2) var cover_map: texture_depth_2d;
@group(1) @binding(3) var thrown_map: texture_depth_2d;

const PI: f32 = 3.14159265;
const EARTH: f32 = 6371000.0;

// ------------------------------------------------------------------- places

// The same pixel, as deep as if it lay `by` times as far from the eye. The
// eye is the origin, so this stays linear between corners.
fn deeper(rel: vec3f, by: f32) -> vec4f {
    let at = frame.clip * vec4f(rel, 1.0);
    return vec4f(at.xy, (frame.clip * vec4f(rel * by, 1.0)).z / by, at.w);
}

// What the host's car knows better about a place: red for paint, green for
// things that stand there.
fn seen_at(rel: vec3f) -> vec2f {
    if (frame.seen[0].w <= 0.0) { return vec2f(0.0); }
    let p = vec3f((frame.scene * vec4f(rel, 1.0)).xz, 1.0);
    let uv = vec2f(dot(p, frame.seen[0].xyz), dot(p, frame.seen[1].xyz));
    if (any(uv < vec2f(0.0)) || any(uv > vec2f(1.0))) { return vec2f(0.0); }
    return textureSampleLevel(seen_map, clamped, uv, 0.0).rg;
}

// How far this gives way to the sight of the host's car, 0 to 1: what stands
// between, and all of what is above it while it is below something.
fn yields(rel: vec3f) -> f32 {
    return opened(rel, frame.sight.w);
}

// The same within `wide` metres of the line.
fn opened(rel: vec3f, wide: f32) -> f32 {
    if (frame.sight.w <= 0.0) { return 0.0; }
    var share = 0.0;
    let t = dot(rel, frame.sight.xyz) / dot(frame.sight.xyz, frame.sight.xyz);
    if (t < 0.93) {
        let off = length(rel - frame.sight.xyz * max(t, 0.0));
        share = 1.0 - smoothstep(0.55, 1.0, off / wide);
    }
    if (frame.cut.x > 0.0) {
        let at = (frame.scene * vec4f(rel, 1.0)).xyz;
        let away = length(at.xz);
        // Along the road: beside it there is nothing below to see.
        let over = 1.0 - smoothstep(4.5, 6.0, abs(at.x) - 0.06 * away);
        share = max(share, over * frame.cut.x * smoothstep(0.0, 0.5, at.y - frame.cut.y - 0.12 * away) * (1.0 - smoothstep(0.8, 1.0, away / frame.cut.z)));
    }
    return share;
}

// How far leaves open to show the road that the host's car is about to take:
// those between it and the eye, well above it. It leaves the car straight on
// and bends towards `path`.
fn parted(rel: vec3f) -> f32 {
    if (frame.path.w <= 0.0) { return 0.0; }
    let to = frame.path.xyz;
    let far = length(to.xz);
    let slope = to.y * to.xz / (far * far);
    let eye = frame.scene[3].xyz;
    let at = (frame.scene * vec4f(rel, 1.0)).xyz;
    // Above the road, as that climbs.
    let up = at.y - dot(slope, at.xz);
    let above = eye.y - dot(slope, eye.xz);
    if (up < 2.5 || above <= up + 0.01) { return 0.0; }
    let p = mix(eye.xz, at.xz, above / (above - up));
    let s = -p.y / max(-to.z, 0.5 * far);
    let off = abs(p.x - to.x * s * s);
    return frame.path.w * (1.0 - smoothstep(3.0, 5.0, off)) * smoothstep(-0.1, 0.05, s) * (1.0 - smoothstep(0.9, 1.1, s)) * smoothstep(2.5, 3.5, up);
}

// Even grain without a pattern (interleaved gradient noise).
fn grainy(pixel: vec2f) -> f32 {
    return fract(52.9829189 * fract(dot(floor(pixel), vec2f(0.06711056, 0.00583715))));
}

// The same for what can't blend: it leaves pixel by pixel.
fn in_the_way(rel: vec3f, pixel: vec2f) -> bool {
    return yields(rel) > grainy(pixel);
}

// Whether something solid stands where the host's car drove.
fn driven_through(rel: vec3f) -> bool {
    if (frame.seen[0].w <= 0.0 || dot(rel, rel) > 8100.0) { return false; }
    let up = (frame.scene * vec4f(rel, 1.0)).y;
    return abs(up) < 2.6 && seen_at(rel).y > 0.5;
}

// Value noise in four channels, 0..1. Whole numbers of `p` are its texels.
// `foot` is the pixel's size in the units of `p`.
fn noise4(p: vec2f, foot: f32) -> vec4f {
    let i = floor(p);
    let f = p - i;
    let at = i + f * f * (3.0 - 2.0 * f);
    return textureSampleLevel(noise_map, tiled, (at + 0.5) / 256.0, log2(max(foot, 1.0)) + 0.4 * step(1.0, foot));
}

fn noise(p: vec2f, foot: f32) -> f32 {
    return noise4(p, foot).x;
}

// -0.5..0.5, gone where it is finer than a pixel. `size` in metres.
fn patches(p: vec2f, size: f32, foot: f32) -> f32 {
    let f = foot / size;
    if (f > 1.6) { return 0.0; }
    return (noise(p / size, f) - 0.5) * (1.0 - smoothstep(0.7, 1.6, f));
}

fn hash(p: vec2f) -> f32 {
    let i = vec2u(vec2i(floor(p)));
    var h = (i.x * 0x9e3779b1u) ^ (i.y * 0x85ebca77u);
    h = (h ^ (h >> 15u)) * 0xc2b2ae3du;
    return f32((h ^ (h >> 13u)) & 0xffffffu) / 16777215.0;
}

fn hash3(a: f32, b: f32, c: f32) -> f32 {
    return hash(vec2f(a + 57.0 * c, b + 131.0 * c));
}

fn linear(c: vec3f) -> vec3f {
    return select(pow((c + 0.055) / 1.055, vec3f(2.4)), c / 12.92, c <= vec3f(0.04045));
}

fn unpack_rgb(v: u32) -> vec3f {
    return linear(vec3f(f32((v >> 16u) & 255u), f32((v >> 8u) & 255u), f32(v & 255u)) / 255.0);
}

fn luma(c: vec3f) -> f32 {
    return dot(c, vec3f(0.2126, 0.7152, 0.0722));
}

// 1 between lo and hi.
fn within(x: f32, lo: f32, hi: f32, aa: f32) -> f32 {
    return smoothstep(lo - aa, lo + aa, x) * (1.0 - smoothstep(hi - aa, hi + aa, x));
}

fn boxed(p: vec2f, lo: vec2f, hi: vec2f, aa: vec2f) -> f32 {
    return within(p.x, lo.x, hi.x, aa.x) * within(p.y, lo.y, hi.y, aa.y);
}

// ------------------------------------------------------------------- light

// The photographed sky, turned so that its sun is ours. `blur` counts halvings
// of the picture. Its hills lie below what is looked up.
fn sky(d: vec3f, blur: f32) -> vec3f {
    let up = asin(clamp(sqrt(d.y * d.y + 0.034), 0.0, 1.0)) / (0.5 * PI);
    let turn = atan2(d.z, d.x) - atan2(frame.sun.z, frame.sun.x);
    let edge = 0.6 * exp2(blur) / 512.0;
    return textureSampleLevel(sky_map, tiled, vec2f(0.6 + turn / (2.0 * PI), clamp(1.0 - up, edge, 1.0 - edge)), blur).rgb * frame.dome.rgb;
}

fn haze_colour(d: vec3f) -> vec3f {
    let toward = 0.5 + 0.5 * dot(d, frame.sun.xyz);
    return frame.haze.rgb + vec3f(0.11, 0.09, 0.05) * frame.sunlight.rgb * toward * toward * toward;
}

// The share of the air's colour over `d` metres.
fn haze(d: f32) -> f32 {
    return 1.0 - exp(-pow(d * frame.skylight.w, 1.25));
}

fn shadow_at(c: u32, rel: vec3f, n: vec3f) -> vec4f {
    let p = rel + n * (frame.texel[c] * 1.6);
    return frame.shadow[c] * vec4f(p, 1.0);
}

fn inside(q: vec3f, c: u32) -> bool {
    let x = q.x * 2.0 - f32(c);
    return x > 0.004 && x < 0.996 && q.y > 0.004 && q.y < 0.996 && q.z < 1.0;
}

fn penumbra(q: vec3f, wide: f32) -> f32 {
    let s = frame.texel.z;
    let e = vec2f(s, 2.0 * s) * wide;
    var light = 0.0;
    for (var i = 0u; i < 8u; i++) { light += textureSampleCompareLevel(shadow_map, shadow_sampler, q.xy + e * DISC[i], q.z); }
    return light / 8.0;
}

const DISC = array<vec2f, 8>(
    vec2f(0.10, -0.95), vec2f(0.88, -0.42), vec2f(-0.75, -0.52), vec2f(0.28, -0.24),
    vec2f(-0.34, 0.16), vec2f(0.72, 0.55), vec2f(-0.92, 0.42), vec2f(-0.02, 0.92),
);

// How much sun arrives, 0..1.
fn sunlit(rel: vec3f, n: vec3f) -> f32 {
    if (frame.sun.w <= 0.0) { return 1.0; }
    var light = 1.0;
    let near = shadow_at(0u, rel, n).xyz;
    if (inside(near, 0u)) {
        light = penumbra(near, 2.4);
    } else {
        let far = shadow_at(1u, rel, n).xyz;
        if (!inside(far, 1u)) { return 1.0; }
        light = mix(penumbra(far, 1.3), 1.0, smoothstep(frame.texel.w, frame.texel.w * 1.12, length(rel)));
    }
    return mix(1.0, light, frame.sun.w) * shaded_by_host(rel, n);
}

// The shade of what the host draws.
fn shaded_by_host(rel: vec3f, n: vec3f) -> f32 {
    let texel = frame.host.x;
    if (texel <= 0.0) { return 1.0; }
    let q = (frame.throws * vec4f(rel + n * 0.05, 1.0)).xyz;
    let rim = max(abs(q.x - 0.5), abs(q.y - 0.5)) * 2.0;
    if (rim > 0.98 || q.z > 1.0) { return 1.0; }
    var light = 0.0;
    for (var i = 0u; i < 4u; i++) { light += textureSampleCompareLevel(thrown_map, shadow_sampler, q.xy + texel * 1.2 * DISC[i * 2u], q.z - 0.001); }
    return mix(light / 4.0, 1.0, smoothstep(0.8, 0.98, rim));
}

fn ambient(n: vec3f) -> vec3f {
    return mix(frame.groundlight.rgb, frame.skylight.rgb, n.y * 0.5 + 0.5);
}

const SPIRAL = array<vec2f, 8>(
    vec2f(0.5, 0.1), vec2f(-0.45, 0.75), vec2f(-0.55, -1.1), vec2f(1.35, -0.9),
    vec2f(1.5, 1.7), vec2f(-2.6, 0.9), vec2f(-1.2, -3.1), vec2f(3.7, 0.6),
);

// The light of the sky, less what walls and crowns hide of it, and what they
// send back instead.
fn skylight(rel: vec3f, n: vec3f, open: f32) -> vec3f {
    let o = openness(rel, n);
    return (ambient(n) * o.x + frame.bounce.rgb * (1.0 - o.x)) * o.y * open;
}

// The share of the sky seen from here past walls and crowns, 1 for all, and
// how much a corner close by darkens.
fn openness(rel: vec3f, n: vec3f) -> vec2f {
    let depth = frame.canopy.x;
    if (depth <= 0.0) { return vec2f(1.0); }
    let at = (frame.cover * vec4f(rel + n * 0.3, 1.0)).xyz;
    let rim = max(abs(at.x - 0.5), abs(at.y - 0.5)) * 2.0;
    if (rim > 0.96) { return vec2f(1.0); }
    var seen = 0.0;
    var near = 0.0;
    for (var i = 0u; i < 8u; i++) {
        let step = SPIRAL[i];
        // What is farther away must be higher to hide as much.
        let off = (step + n.xz * length(step)) * vec2f(0.5, 0.5) / frame.canopy.y;
        let free = textureSampleCompareLevel(cover_map, shadow_sampler, at.xy + off, at.z - (0.35 + 0.7 * length(step)) / depth);
        seen += free;
        if (i < 4u) { near += free; }
    }
    let contact = mix(mix(0.60, 0.72, frame.dome.w), 1.0, near / 4.0);
    return mix(vec2f(1.0), vec2f(seen / 8.0, contact), (1.0 - smoothstep(0.8, 0.96, rim)) * frame.sun.w);
}

fn lit(albedo: vec3f, n: vec3f, rel: vec3f, open: f32) -> vec3f {
    let facing = dot(n, frame.sun.xyz);
    var sun = 0.0;
    if (facing > 0.0) { sun = facing * sunlit(rel, n); }
    return albedo * (frame.sunlight.rgb * sun + skylight(rel, n, open)) + lamplit(albedo, lamplight(rel, n));
}

// White light on saturated greens looks fluorescent: leaves and grass return
// less of it, and greyer.
fn lamplit(albedo: vec3f, light: vec3f) -> vec3f {
    let leaf = smoothstep(0.02, 0.15, (albedo.g - max(albedo.r, albedo.b)) / max(albedo.g, 0.001));
    return mix(albedo, vec3f(luma(albedo)), 0.45 * leaf) * light * (1.0 - 0.35 * leaf);
}

// ------------------------------------------------------------------- lamps

// Keep them like those of the host's own scene (scene.wgsl in the viewer), or
// its cars would stand in another light than the street.
fn lamplight(rel: vec3f, n: vec3f) -> vec3f {
    var light = street_lamps(rel, n);
    if (frame.beam.z > 0.0) {
        light += own_lamps((frame.scene * vec4f(rel, 1.0)).xyz, normalize((frame.scene * vec4f(n, 0.0)).xyz));
    }
    return light;
}

// One lamp's low beam on level ground, `x` to the right of it and `ahead`: a
// hot core over a wide foreground. The right side reaches farther.
fn low_beam(x: f32, ahead: f32) -> f32 {
    let core = x / (0.36 + 0.16 * ahead);
    let wide = x / (0.60 + 0.52 * ahead);
    let kerb = smoothstep(-0.10, 0.14, x / (ahead + 3.0));
    let far = saturate(ahead / mix(58.0, 92.0, kerb));
    let near = saturate(ahead / 44.0);
    return smoothstep(-0.15, 2.4, ahead)
        * (0.60 * exp2(-1.4 * core * core) * pow(saturate(1.0 - far), 2.2) * (1.0 + 1.6 * far) + 0.30 * exp2(-2.0 * wide * wide) * (1.0 - near) * (1.0 - near));
}

const LED: vec3f = vec3f(2.45, 2.42, 2.36);

// What of the beams passes a place, before it falls on anything. They cut off
// just above the bumper, higher along the kerb.
fn beams(at: vec3f) -> f32 {
    let ahead = frame.beam.x - at.z;
    if (ahead < -0.15 || ahead > 92.0 || abs(at.x) > 34.0) { return 0.0; }
    let cut = 0.72 + 0.022 * ahead * smoothstep(-0.05, 0.12, at.x / (ahead + 3.0));
    return (low_beam(at.x - 0.66, ahead) + low_beam(at.x + 0.66, ahead)) * (1.0 - 0.93 * smoothstep(cut - 0.15, cut + 0.75, at.y));
}

fn own_lamps(at: vec3f, n: vec3f) -> vec3f {
    let power = frame.beam.z;
    let beam = beams(at);
    if (beam > 0.0) {
        let ray = normalize(vec3f(-at.x, 0.66 - at.y, frame.beam.x - at.z + 0.5));
        // Pale paving and walls roll off instead of clipping.
        let light = beam * (0.70 * max(n.y, 0.0) + 0.80 * max(dot(n, ray), 0.0));
        return LED * (power * light / (1.0 + 0.30 * light));
    }
    let behind = at.z - frame.beam.y;
    if (frame.beam.w > 0.0 && behind > -0.4 && behind < 5.0 && abs(at.x) < 3.4) {
        let x = max(abs(at.x) - 0.6, 0.0) / (0.5 + 0.28 * max(behind, 0.0));
        let reach = smoothstep(-0.4, 0.5, behind) * (1.0 - smoothstep(0.3, 5.0, behind));
        return vec3f(1.15, 0.03, 0.012) * (0.62 * power * frame.beam.w * reach * (0.5 * max(n.y, 0.0) + 0.7 * max(-n.z, 0.0)) * exp2(-x * x * 1.6));
    }
    return vec3f(0.0);
}

// Glass beads in paint and the foil of signs send the beams back to the car,
// also where they fall too flat to light the road.
fn returned(rel: vec3f) -> vec3f {
    if (frame.beam.z <= 0.0) { return vec3f(0.0); }
    let at = (frame.scene * vec4f(rel, 1.0)).xyz;
    let ahead = max(frame.beam.x - at.z, 0.0);
    return LED * (frame.beam.z * beams(at) * 0.55 * smoothstep(3.0, 25.0, ahead));
}

fn street_lamps(rel: vec3f, n: vec3f) -> vec3f {
    let power = frame.pool.w;
    if (power <= 0.0) { return vec3f(0.0); }
    let away = distance(rel.xz, frame.pool.xy);
    if (away > 160.0) { return vec3f(0.0); }
    let p = vec4f(rel, 1.0);
    let t = textureSampleLevel(lamp_map, clamped, vec2f(dot(p, frame.lamps[0]), dot(p, frame.lamps[1])), 0.0);
    // How far the lamps are above: they shine down, and not on what lies below
    // their bridge.
    let above = (t.g - 0.5) * 128.0 - dot(p, frame.lamps[2]);
    let down = mix(0.06, 1.0, smoothstep(-1.5, 0.8, above)) * (1.0 - smoothstep(11.0, 14.0, above));
    let facing = 0.80 * max(n.y, 0.0) + 0.95 * max(dot(n.xz, t.ba * 2.0 - 1.0), 0.0) + 0.06;
    // Where pools meet, eyes adapt: pale paving must not look like day.
    // Low over the ground it is a shop window.
    let warm = (1.0 - smoothstep(2.4, 4.2, above)) * max(n.y, 0.0);
    return mix(vec3f(1.0, 0.86, 0.69), vec3f(1.0, 0.74, 0.46), warm) * (2.3 * t.r / (1.0 + 0.8 * t.r) * power * facing * down * (1.0 - smoothstep(115.0, 160.0, away)));
}

// ------------------------------------------------------------------ output

// Scale the toe by luminance so even dark tinted glass keeps its hues.
// Start the shoulder sooner in daylight, where pale stone faces the sun.
// As in PBR Neutral, compress all channels together then ease toward white.
fn tone(c: vec3f) -> vec3f {
    let y = max(luma(c), 0.0);
    let day = mix(c, vec3f(y), 0.055) * (1.0 - 0.029 / (y + 0.14));
    let night = c * (1.0 - 0.009 / (y + 0.05));
    let x = mix(day, night, frame.dome.w);
    let peak = max(x.r, max(x.g, x.b));
    let knee = mix(0.57, 0.76, frame.dome.w);
    if (peak < knee) { return x; }
    let range = 1.0 - knee;
    let top = 1.0 - range * range / (peak + range - knee);
    let white = mix(0.36, 0.15, frame.dome.w);
    return mix(x * (top / peak), vec3f(top), 1.0 - 1.0 / (white * (peak - top) + 1.0));
}

// Of the pixel. Every entry point that writes a colour sets it.
var<private> dither: f32;

fn dithered(clip: vec4f) {
    dither = (grainy(clip.xy) - 0.5) / 255.0;
}

// Dark gradients have few steps: grain hides them.
fn written(c: vec3f) -> vec4f {
    let t = clamp(c, vec3f(0.0), vec3f(1.0));
    if (frame.look.y < 0.5) { return vec4f(t + dither * max(vec3f(0.077), 2.2 * sqrt(t)), 1.0); }
    return vec4f(select(1.055 * pow(t, vec3f(1.0 / 2.4)) - 0.055, t * 12.92, t <= vec3f(0.0031308)) + dither, 1.0);
}

fn encoded(c: vec3f) -> vec4f {
    return written(tone(c * frame.canopy.z));
}

fn finished(c: vec3f, rel: vec3f) -> vec4f {
    let d = length(rel);
    return encoded(mix(c, haze_colour(rel / d), haze(d)));
}
