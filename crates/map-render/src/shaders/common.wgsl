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
    // Direction from the reflected eye to clip space.
    mirror: mat4x4f,
    // To the cached street view. In disk.xy the share of its width and
    // height occupied by a metre a metre ahead, then near plane and texel.
    contact: mat4x4f,
    disk: vec4f,
    // The cover's depth in metres, 0 without one, its radius, the exposure
    // and the water plane relative to the eye (negative, or zero to skip).
    canopy: vec4f,
    // The host's light (light.rs): of the sun and how many lamps are lit, of
    // the sky and one over the reach of sight, from below, and what walls
    // send into the shade. bounce.w powers the distant street lights.
    sunlight: vec4f,
    skylight: vec4f,
    groundlight: vec4f,
    bounce: vec4f,
    haze: vec4f,
    // Tints the sky's photo. w: how much of the tone curve is a night's.
    dome: vec4f,
    // From here to the picture of street light (lamps.rs): u, v, and metres
    // above its middle. Then where it counts (x, z) and tunnel, street power.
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
@group(0) @binding(2) var noise_map: texture_2d_array<f32>;
// 3 and 4 are material-specific, in tile.wgsl and model.wgsl.
@group(0) @binding(5) var turf_map: texture_2d<f32>;
@group(0) @binding(6) var sky_map: texture_2d<f32>;
@group(0) @binding(7) var relief_map: texture_2d<f32>;
@group(0) @binding(8) var clamped: sampler;
@group(0) @binding(9) var lamp_map: texture_2d<f32>;
@group(0) @binding(10) var seen_map: texture_2d<f32>;
@group(1) @binding(0) var shadow_map: texture_depth_2d;
@group(1) @binding(1) var shadow_sampler: sampler_comparison;
@group(1) @binding(2) var cover_map: texture_depth_2d;
@group(1) @binding(3) var thrown_map: texture_depth_2d;
@group(1) @binding(4) var reflection_map: texture_2d<f32>;
@group(1) @binding(5) var bounce_map: texture_2d<f32>;
@group(1) @binding(6) var detail_map: texture_2d<f32>;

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
    return textureSampleLevel(noise_map, tiled, (at + 0.5) / 256.0, 0, log2(max(foot, 1.0)) + 0.4 * step(1.0, foot));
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

// The viewer supplies the sun's true elevation, including through dusk.
fn high_sun() -> f32 {
    return (1.0 - frame.dome.w) * smoothstep(0.15, 0.57, frame.sun.y);
}

// Warm light on the underside of clouds when the sun is low.
fn evening() -> f32 {
    return (1.0 - smoothstep(0.11, 0.37, frame.sun.y)) * (1.0 - frame.dome.w);
}

// The photographed sky, turned so that its sun is ours. `blur` counts halvings
// of the picture. Its hills lie below what is looked up.
fn sky(d: vec3f, blur: f32) -> vec3f {
    // Crop the photographed ridge off the bottom of the hemisphere.
    // A fixed angular scale keeps cloud edges sharp down to the horizon.
    let up = 0.126 + 0.874 * asin(min(abs(d.y), 1.0)) / (0.5 * PI);
    let turn = atan2(d.z, d.x) - atan2(frame.sun.z, frame.sun.x);
    // In replay the sun can be at a different altitude from the small
    // white disk in the panorama. Diffuse that disk before adding ours.
    let radius = length(vec2f(1.48 * sin(0.5 * turn), 1.57 * (up - 0.473)));
    let shifted = smoothstep(0.027, 0.12, abs(frame.sun.y - 0.59)) * (1.0 - smoothstep(0.027, 0.095, radius));
    let level = max(blur, 5.4 * shifted);
    let edge = 0.6 * exp2(level) / 512.0;
    let photo = textureSampleLevel(sky_map, tiled, vec2f(0.6 + turn / (2.0 * PI), clamp(1.0 - up, edge, 1.0 - edge)), level).rgb;
    // The photo is exposed for the clouds. Put the light back into the
    // part around the sun, including in what glass and water reflect.
    let a = max(0.0, 1.0 - dot(frame.sun.xyz, d));
    let glow = 0.15 / (1.0 + a * 13.0) + 0.68 / (1.0 + a * 275.0) + 2.4 / (1.0 + a * 7400.0);
    // Deepest blue across the sun. Leave the bright cloud tops alone.
    let blue = smoothstep(0.025, 0.28, photo.b - photo.r) * (1.0 - frame.dome.w);
    let clean = blue * (1.0 - pow(abs(dot(frame.sun.xyz, d)), 2.0));
    // The sky plate was exposed for the clouds. A camera exposed
    // for the street sees more light, particularly along the horizon.
    // Match this light in glass and on the water, as well as overhead.
    let noon = high_sun();
    let air = noon * (1.0 - smoothstep(0.0, 0.86, abs(d.y)));
    let dome = photo * (1.0 - clean * vec3f(0.23, 0.08, 0.02))
        * (1.0 + 0.68 * noon + 0.65 * air) + air * vec3f(0.037, 0.07, 0.112);
    // The underside of a cloud sees a longer path through the air than
    // its top. The unclouded sky above it stays blue.
    let low = evening() * (1.0 - smoothstep(0.12, 0.75, abs(d.y)));
    let warmth = low * (0.19 + 0.81 * saturate(1.0 - a)) * smoothstep(0.04, 0.72, photo.r);
    let clouds = dome * frame.dome.rgb * (1.0 + warmth * vec3f(1.65, 0.45, -0.37));
    // Sun subtends about half a degree. Filter its edge over a pixel.
    let pixel = max(frame.look.z, 0.0005);
    let disc = (1.0 - smoothstep(0.00465 - pixel, 0.00465 + pixel, sqrt(2.0 * a))) * exp2(-blur);
    return clouds + (glow + 7.0 * disc) * frame.sunlight.rgb * (1.0 - frame.dome.w);
}

fn haze_colour(d: vec3f) -> vec3f {
    // Sunlight scattered forward by the air warms the sunward hills. Keep
    // the blue of the open sky on the other side of the valley.
    let toward = saturate(0.5 + 0.5 * dot(d, frame.sun.xyz));
    let forward = toward * toward * toward;
    let sunset = evening() * (1.0 - smoothstep(0.02, 0.48, abs(d.y)));
    let horizon = vec3f(0.048, 0.042, 0.021) + 0.16 * forward * forward;
    return frame.haze.rgb * (1.0 + 0.51 * high_sun()) + frame.sunlight.rgb * forward * (horizon + sunset * vec3f(0.18, 0.12, 0.08));
}

// The share of the air's colour over `d` metres.
fn haze(ray: vec3f, d: f32) -> f32 {
    // Most of the dust hangs over the valley floor. Rays near the horizon
    // travel through more of it, particularly looking towards the sun.
    let forward = max(0.0, dot(ray, frame.sun.xyz));
    let low = 1.0 - smoothstep(0.0, 0.54, abs(ray.y));
    // A clear foreground, then a denser layer over the town. The
    // edge of a ridge a few hundred metres away should read through air.
    let ratio = d * frame.skylight.w;
    let layer = smoothstep(0.0009, 0.028, ratio);
    let density = 0.50 + 0.33 * layer + 0.36 * smoothstep(0.025, 0.26, ratio);
    let depth = density * (1.0 + low * (0.35 + 0.85 * forward * forward * forward));
    // Integrate a falling aerosol density up to the ridge. The uniform
    // already accounts for the height of the eye above the terrain, so
    // the downward path to the valley needs no further correction.
    let climb = max(ray.y * d / 1100.0, 0.0);
    let column = select(1.0 - 0.5 * climb, (1.0 - exp(-climb)) / max(climb, 0.01), climb > 0.01);
    let path = d * frame.skylight.w * mix(depth * column, 1.0, frame.dome.w);
    return 1.0 - exp(-mix(path, pow(path, 1.25), frame.dome.w));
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
        // A sill casts a much harder edge on the wall than a crown does
        // on the road. Test for a blocker several metres toward the sun.
        let z = near.z - 3.5 * length(transpose(frame.shadow[0])[2].xyz);
        let step = vec2f(1.5, 3.0) * frame.texel.z;
        let close = textureSampleCompareLevel(shadow_map, shadow_sampler, near.xy + step, z)
                  + textureSampleCompareLevel(shadow_map, shadow_sampler, near.xy - step, z);
        light = penumbra(near, mix(3.5, 1.2, 0.5 * close));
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

// Reserve more range in the night-time mirror for lamp filaments.
// The linear colour target uses sRGB storage to retain dark detail.
fn mirror_range() -> f32 {
    return 2.0 + 30.0 * frame.sunlight.w;
}

// Both pictures of the surroundings use the sun's atlas. In the overhead
// one keep the light a surface sends upwards. In the water add the air and
// leave transparent sky for the clouds. Half scale leaves room for highlights.
fn reflected_colour(rel: vec3f, n: vec3f, colour: vec3f, glow: vec3f) -> vec4f {
    let overhead = frame.facing.w > 0.5;
    if (!overhead && rel.y < frame.canopy.w - 0.035) { discard; }
    var sun = max(dot(n, frame.sun.xyz), 0.0);
    let q = shadow_at(1u, rel, n).xyz;
    if (sun > 0.0 && inside(q, 1u)) {
        let light = textureSampleCompareLevel(shadow_map, shadow_sampler, q.xy, q.z);
        sun *= mix(1.0, light, frame.sun.w);
    }
    let c = colour * (ambient(n) + frame.sunlight.rgb * sun) + glow;
    if (overhead) { return vec4f(c * 0.5, 1.0); }
    let from_eye = rel - vec3f(0.0, 2.0 * frame.canopy.w, 0.0);
    let ray = normalize(from_eye);
    let lit = c + colour * street_lamps(rel, n).light;
    return vec4f(mix(lit, haze_colour(ray), haze(ray, length(from_eye))) / mirror_range(), 1.0);
}

const SPIRAL = array<vec2f, 8>(
    vec2f(0.5, 0.1), vec2f(-0.45, 0.75), vec2f(-0.55, -1.1), vec2f(1.35, -0.9),
    vec2f(1.5, 1.7), vec2f(-2.6, 0.9), vec2f(-1.2, -3.1), vec2f(3.7, 0.6),
);

// Average neighbours at the same depth. A wall that comes into view
// behind a balcony must not pick up the shadow on the balcony itself.
fn contact_shade(rel: vec3f) -> vec2f {
    if (frame.disk.x <= 0.0 || dot(rel, rel) > 3600.0) { return vec2f(1.0); }
    let q = frame.contact * vec4f(rel, 1.0);
    if (q.w <= frame.disk.z) { return vec2f(1.0); }
    let uv = q.xy / q.w * vec2f(0.5, -0.5) + 0.5;
    let edge = max(abs(uv.x - 0.5), abs(uv.y - 0.5));
    if (edge > 0.49) { return vec2f(1.0); }
    var sum = vec3f(0.0);
    var d = vec2f(1.08, 0.39) * frame.disk.w;
    for (var i = 0u; i < 4u; i++) {
        let tap = textureSampleLevel(detail_map, clamped, uv + d, 0.0);
        let depth = dot(tap.gb, vec2f(63.75, 0.25));
        let weight = saturate(1.0 - abs(depth - q.w) / (0.075 + 0.032 * q.w));
        sum += vec3f(tap.ra, 1.0) * weight;
        d = vec2f(d.y, -d.x);
    }
    let fade = (1.0 - smoothstep(0.42, 0.49, edge)) * (1.0 - smoothstep(32.0, 60.0, length(rel)));
    return 1.0 - sum.xy * fade / max(sum.z, 0.75);
}

// The light of the sky, less what walls and crowns hide of it, and what they
// send back instead.
fn indirect(rel: vec3f, n: vec3f, o: vec2f) -> vec3f {
    var fill = mix(frame.bounce.rgb, ambient(n), o.x);
    // Walls and soffits see the pavement below. Upward faces pick up less,
    // only where the sky is obscured. Don't project a sharp image of the
    // ground onto a wall: average a footprint in front of the surface.
    let share = saturate(0.85 - n.y) + 0.25 * (1.0 - o.x);
    if (frame.canopy.x > 0.0 && share > 0.02) {
        let at = (frame.cover * vec4f(rel + vec3f(n.x, 0.0, n.z) * 3.6, 1.0)).xy;
        let edge = max(abs(at.x - 0.5), abs(at.y - 0.5));
        if (edge < 0.47) {
            let c = textureSampleLevel(bounce_map, clamped, at, 0.0);
            let weight = (1.0 - smoothstep(0.36, 0.47, edge)) * frame.sun.w * (1.0 - frame.dome.w);
            fill += (min(c.rgb * 2.0, vec3f(0.84)) - frame.groundlight.rgb * c.a * 0.34) * (0.43 * weight * share);
        }
    }
    // A roof overhead screens the zenith, but a wall under the eaves
    // still faces the bright, open street. Keep some of that side light
    // even when all the closest sky probes land on the roof.
    let upright = 1.0 - abs(n.y);
    let side = upright * (1.0 - frame.dome.w) * smoothstep(0.04, 0.54, o.x);
    fill += frame.skylight.rgb * (side * 0.16);
    return max(fill, vec3f(0.0)) * mix(o.y, 1.0, side * 0.57);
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
    let contact = mix(mix(0.40, 0.72, frame.dome.w), 1.0, near / 4.0);
    return mix(vec2f(1.0), vec2f(seen / 8.0, contact), (1.0 - smoothstep(0.8, 0.96, rim)) * frame.sun.w);
}

// Looking out from metal or glass. Where a wall or tree cuts off the sky, pick
// up the colour it sends back. Beyond the overhead map use the horizon.
fn reflected(rel: vec3f, ray: vec3f, blur: f32) -> vec3f {
    let clouds = sky(ray, blur);
    let street = mix(frame.groundlight.rgb, frame.skylight.rgb, smoothstep(-0.6, 0.6, ray.y)) * 0.32;
    var seen = mix(street, clouds, smoothstep(-0.08, 0.09, ray.y));
    if (frame.canopy.x > 0.0 && ray.y < 0.9) {
        let start = (frame.cover * vec4f(rel, 1.0)).xyz;
        let step = (frame.cover * vec4f(ray, 0.0)).xyz;
        for (var d = 3.5; d <= 56.0; d *= 2.0) {
            let p = start + step * d;
            let rim = max(abs(p.x - 0.5), abs(p.y - 0.5));
            let free = textureSampleCompareLevel(cover_map, shadow_sampler, p.xy, p.z);
            if (free < 1.0 && rim < 0.49) {
                let hit = textureSampleLevel(bounce_map, clamped, p.xy, 0.0);
                // The top of the object gets more daylight than its sides.
                let colour = mix(street, hit.rgb * 2.0, 0.62 - 0.34 * ray.y);
                seen = mix(seen, colour, (1.0 - free) * frame.sun.w * (1.0 - smoothstep(0.39, 0.49, rim)));
                if (free < 0.1) { break; }
            }
        }
    }
    return seen;
}

// Bright, neutral metal exposes the conductor beneath the finish.
// Painted or blackened iron retains a diffuse component.
fn bare_metal(rgb: vec3f) -> f32 {
    let tint = max(rgb.r, max(rgb.g, rgb.b)) - min(rgb.r, min(rgb.g, rgb.b));
    return 0.74 * smoothstep(0.075, 0.35, luma(rgb)) * (1.0 - smoothstep(0.095, 0.31, tint));
}

// GGX with colour at normal incidence. The light is already scaled for Lambert, so the pi
// in the distribution cancels. Use a joint visibility term at grazing angles.
fn specular(n: vec3f, v: vec3f, l: vec3f, roughness: f32, f0: vec3f) -> vec3f {
    let nl = saturate(dot(n, l));
    let half = v + l;
    let h = half * inverseSqrt(max(dot(half, half), 1e-5));
    let nv = saturate(dot(n, v));
    let nh = saturate(dot(n, h));
    let alpha = roughness * roughness;
    let a2 = alpha * alpha;
    let d = 1.0 + nh * nh * (a2 - 1.0);
    let visibility = 0.5 / max(0.001, mix(2.0 * nl * nv, nl + nv, alpha));
    let fresnel = f0 + (1.0 - f0) * pow(1.0 - saturate(dot(h, v)), 5.0);
    return fresnel * visibility * a2 / (d * d);
}

// Zero roughness here means diffuse only. Sample the shadow once for both
// lobes, and keep the sky reflection out of the shade under a canopy.
// Offset visibility tests along the geometric normal. At grazing incidence
// the surface hides even sun-facing grains on the dark side of the terminator.
fn material_light(albedo: vec3f, face: vec3f, n: vec3f, rel: vec3f, open: f32, roughness: f32, metal: f32) -> vec3f {
    let facing = min(dot(n, frame.sun.xyz), 1.35 * dot(face, frame.sun.xyz));
    let o = openness(rel, face);
    let shade = contact_shade(rel);
    let contact = shade.x;
    let fill = indirect(rel, n, o) * (open * contact);
    let lamps = street_lamps(rel, n);
    let diffuse = (1.0 - metal) * albedo;
    var c = diffuse * fill + lamplit(diffuse, lamps.light + car_lights(rel, n)) * contact;
    var direct = diffuse;
    if (roughness > 0.0) {
        let v = -normalize(rel);
        let glance = 1.0 - saturate(dot(n, v));
        let sky = 0.020 + (1.0 - roughness) * 0.36 * pow(glance, 4.0);
        let f0 = mix(vec3f(0.035), min(albedo, vec3f(0.94)), metal);
        c += fill * sky * (o.x * (1.0 - metal));
        if (metal > 0.0) {
            let mirror = reflect(-v, n);
            let spec = f0 + (1.0 - f0) * pow(glance, 5.0);
            let occlusion = contact * mix(0.33, 1.0, o.x);
            c += spec * reflected(rel, mirror, 4.0) * (occlusion * (1.0 - 0.26 * roughness) * smoothstep(0.0, 0.19, metal));
        }
        // On a rough, porous surface only the exposed grains give a
        // specular return. Otherwise dry asphalt looks wet at grazing angles.
        let coat = 1.0 - 0.89 * smoothstep(0.38, 0.70, roughness);
        direct += coat * specular(n, v, frame.sun.xyz, roughness, f0);
        if (lamps.light.r > 0.001) {
            let l = lamp_direction(lamps.slope);
            let sheen = specular(n, v, l, max(0.44, roughness - 0.07), f0);
            c += lamps.light * (contact * coat * saturate(dot(n, l)) * min(sheen, vec3f(1.2)));
        }
    }
    if (facing > 0.0) { c += direct * frame.sunlight.rgb * (facing * min(sunlit(rel, face), mix(0.17, 1.0, shade.y)) * mix(0.53, 1.0, contact)); }
    return c;
}

fn surface_light(albedo: vec3f, face: vec3f, n: vec3f, rel: vec3f, open: f32, roughness: f32) -> vec3f {
    return material_light(albedo, face, n, rel, open, roughness, 0.0);
}

fn lit(albedo: vec3f, n: vec3f, rel: vec3f, open: f32) -> vec3f {
    return surface_light(albedo, n, n, rel, open, 0.0);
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
    return street_lamps(rel, n).light + car_lights(rel, n);
}

fn car_lights(rel: vec3f, n: vec3f) -> vec3f {
    if (frame.beam.z <= 0.0) { return vec3f(0.0); }
    return own_lamps((frame.scene * vec4f(rel, 1.0)).xyz, normalize((frame.scene * vec4f(n, 0.0)).xyz));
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

struct StreetLight {
    light: vec3f,
    slope: vec2f,
}

// Each texel stores the brightness-weighted horizontal direction
// d / sqrt(d² + 0.35 h²) from lamps.rs. Recover the height component
// for a broad, continuous reflection.
fn lamp_direction(slope: vec2f) -> vec3f {
    let up = sqrt(saturate(1.0 - dot(slope, slope)) / 0.35);
    return normalize(vec3f(slope.x, up, slope.y));
}

// The two levels share one atlas. A lamp directly above an underpass
// should neither take the place of a strip below it nor add to its beam.
fn street_lamps(rel: vec3f, n: vec3f) -> StreetLight {
    if (frame.pool.z + frame.pool.w + frame.bounce.w <= 0.0) { return StreetLight(); }
    let away = distance(rel.xz, frame.pool.xy);
    if (away >= 350.0 || (away >= 160.0 && frame.bounce.w <= 0.0)) { return StreetLight(); }
    let p = vec4f(rel, 1.0);
    let uv = vec2f(dot(p, frame.lamps[0]), dot(p, frame.lamps[1]) * 0.5);
    let y = dot(p, frame.lamps[2]);
    let fade = 1.0 - smoothstep(115.0, 160.0, away);
    var c = StreetLight();
    var enclosed = 0.0;
    if (frame.pool.z > 0.0 && fade > 0.0) {
        let t = textureSampleLevel(lamp_map, clamped, uv + vec2f(0.0, 0.5), 0.0);
        let above = (t.g - 0.5) * 128.0 - y;
        let inside = smoothstep(-0.72, -0.1, above) * (1.0 - smoothstep(5.4, 7.1, above));
        enclosed = smoothstep(0.0, 0.046, t.r) * inside;
        let facing = 0.25 + 0.74 * saturate(n.y) + saturate(dot(n.xz, t.ba * 2.0 - 1.0));
        let energy = t.r * (1.5 + 0.12 / (0.09 + t.r));
        c = StreetLight(vec3f(1.0, 0.91, 0.77) * (energy * facing * inside * fade), t.ba * 2.0 - 1.0);
    }
    if (frame.pool.w > 0.0 && fade > 0.0 && enclosed < 1.0) {
        let t = textureSampleLevel(lamp_map, clamped, uv, 0.0);
        let light = open_light(t, y, n, (1.0 - enclosed) * frame.pool.w * fade);
        c.slope = mix(c.slope, t.ba * 2.0 - 1.0, light.r / max(0.001, light.r + c.light.r));
        c.light += light;
    }
    if (frame.bounce.w > 0.0 && fade < 1.0 && enclosed < 1.0) {
        // The upper half of mip one spans twice as far. Blend light
        // after testing heights so a distant pier cannot light a bridge.
        let t = textureSampleLevel(lamp_map, clamped, uv * 0.5 + vec2f(0.25, 0.125), 1.0);
        let falloff = (1.0 - fade) * (1.0 - smoothstep(255.0, 350.0, away));
        let light = open_light(t, y, n, (1.0 - enclosed) * frame.bounce.w * falloff);
        c.slope = mix(c.slope, t.ba * 2.0 - 1.0, light.r / max(0.001, light.r + c.light.r));
        c.light += light;
    }
    return c;
}

fn open_light(t: vec4f, y: f32, n: vec3f, beam: f32) -> vec3f {
    let above = (t.g - 0.5) * 128.0 - y;
    let down = mix(0.06, 1.0, smoothstep(-1.5, 0.8, above)) * (1.0 - smoothstep(11.0, 14.0, above));
    let facing = 0.80 * max(n.y, 0.0) + 0.95 * max(dot(n.xz, t.ba * 2.0 - 1.0), 0.0) + 0.06;
    // Where pools meet, eyes adapt. Low over the ground it is a shop.
    let warm = (1.0 - smoothstep(2.4, 4.2, above)) * max(n.y, 0.0);
    let colour = mix(vec3f(1.0, 0.86, 0.69), vec3f(1.0, 0.74, 0.46), warm);
    return colour * (2.3 * t.r / (1.0 + 0.8 * t.r) * beam * facing * down);
}

// ------------------------------------------------------------------ output

// Scale the toe by luminance so even dark tinted glass keeps its hues.
// Start the shoulder sooner in daylight, where pale stone faces the sun.
// As in PBR Neutral, compress all channels together then ease toward white.
fn tone(c: vec3f) -> vec3f {
    let y = max(luma(c), 0.0);
    // Keep the hue all the way through the toe. The middle of the curve
    // crosses neutral grey and its slope puts contrast back in pale stone.
    let day = c * (1.165 - 0.058 / (y + 0.098));
    let night = c * (1.0 - 0.009 / (y + 0.05));
    let x = mix(day, night, frame.dome.w);
    let peak = max(x.r, max(x.g, x.b));
    let knee = mix(0.58, 0.76, frame.dome.w);
    if (peak < knee) { return x; }
    let range = 1.0 - knee;
    let top = 1.0 - range * range / (peak + range - knee);
    let white = mix(0.31, 0.15, frame.dome.w);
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

// A short integral along the actual view ray. Scatter towards the eye
// only where the sun reaches the air, so an occluded low sun can shine
// through branches without shining through the inside of a building.
// Stop at the nearest surface. Beyond the street use the smooth haze.
fn shafts(ray: vec3f, distance: f32) -> vec3f {
    let angle = dot(ray, frame.sun.xyz);
    let ahead = smoothstep(0.68, 0.96, angle);
    let reach = min(distance, 76.0);
    let power = ahead * frame.sun.w * (1.0 - frame.dome.w) * reach * frame.skylight.w;
    if (power < 0.00035 || frame.disk.w <= 0.0) { return vec3f(0.0); }
    let energy = power * smoothstep(0.00035, 0.001, power) * (1.0 - smoothstep(42.0, 60.0, frame.look.x));
    let start = frame.shadow[1][3].xyz;
    let step = (frame.shadow[1] * vec4f(ray * (reach / 8.0), 0.0)).xyz;
    var p = start + step * (dither * 255.0 + 0.5);
    var light = 0.0;
    for (var i = 0u; i < 8u; i++) {
        if (inside(p, 1u)) { light += textureSampleCompareLevel(shadow_map, shadow_sampler, p.xy, p.z); }
        p += step;
    }
    let phase = 0.055 / (0.0625 + max(0.0, 1.0 - angle));
    return frame.sunlight.rgb * (energy * light * phase * (0.30 + 0.36 * evening()));
}

fn finished(c: vec3f, rel: vec3f) -> vec4f {
    let d = length(rel);
    let ray = rel / max(d, 0.001);
    return encoded(mix(c, haze_colour(ray), haze(ray, d)) + shafts(ray, d));
}
