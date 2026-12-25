// Shared by the environment layers (render/layers/env_gpu.rs appends it to
// scene.wgsl, then the layer's own shader). Layer bindings: group 1 from 8.

// sRGB hex (as the TypeScript `color(0x…)`) to linear.
fn rgb(c: u32) -> vec3f {
    let s = vec3f(f32((c >> 16u) & 255u), f32((c >> 8u) & 255u), f32(c & 255u)) / 255.0;
    return select(pow((s + 0.055) / 1.055, vec3f(2.4)), s / 12.92, s <= vec3f(0.04045));
}

// Lamplight on a surface. White light on saturated greens looks fluorescent:
// leaves and grass return less of it, and greyer.
fn lamp_lit(albedo: vec3f, light: vec3f) -> vec3f {
    let leaf = smoothstep(0.02, 0.15, (albedo.g - max(albedo.r, albedo.b)) / max(albedo.g, 0.001));
    let grey = vec3f(dot(albedo, vec3f(0.2126, 0.7152, 0.0722)));
    return mix(albedo, grey, 0.35 * leaf) * light * (1.0 - 0.4 * leaf);
}

// Lambert with the scene's sun (shadow map and cloud shadows), hemisphere
// fill and sky light: the models' material without the specular terms.
fn env_lit(albedo: vec3f, n: vec3f, world: vec3f) -> vec3f {
    let n_dot_l = max(dot(n, frame.to_sun.xyz), 0.0);
    var shadow = 1.0;
    if (n_dot_l > 0.0) {
        shadow = sun_visibility(world, n);
    }
    let direct = albedo / PI * frame.sun.rgb * n_dot_l * shadow;
    let fill = mix(frame.ground.rgb, frame.sky.rgb, n.y * 0.5 + 0.5);
    // Downward faces (a garage slab) see the dark ground, not the sky.
    let sky_light = sky_reflection(n, 1.0) * frame.sky.w / PI * (1.0 + min(n.y, 0.0) * 0.75);
    return direct + albedo * (fill + sky_light * PI * 0.7) + lamp_lit(albedo, headlights(world, n));
}

// Asphalt and concrete under a low sun: the eye adapts, so most of the
// orange leaves them. Lamplight after dark keeps its colour.
fn adapted(lit: vec3f, amount: f32) -> vec3f {
    let grey = dot(lit, vec3f(0.2126, 0.7152, 0.0722)) * vec3f(0.97, 1.0, 1.05);
    return mix(lit, grey, amount * (1.0 - frame.scenery.w));
}

// Distance haze and the output encoding.
fn env_out(color: vec3f, world: vec3f) -> vec4f {
    return vec4f(finish(mix(color, air(world), haze(world))), 1.0);
}

// Concrete and plaster grain without a texture: two octaves of the
// cloud noise, about 0.5 on average.
fn grain(p: vec2f) -> f32 {
    return cloud_noise(p) * 0.6 + cloud_noise(p * 3.1 + 7.0) * 0.4;
}

fn asphalt_uv(xy: vec2f) -> vec2f {
    return vec2f(0.8 * xy.x + 0.6 * xy.y, 0.8 * xy.y - 0.6 * xy.x) / 6.8;
}

// Dry, worn asphalt, linear. The map and the road beside it share it.
const ASPHALT_ALBEDO: vec3f = vec3f(0.084, 0.082, 0.080);

// The aggregate, about 0 on average: photographed stones near true scale and
// a turned, wider copy against visible repeats, over soft patches of wear.
// Mips average the stones out. `d` is the footprint of `xy` in screen x and y.
fn asphalt_grain(map: texture_2d<f32>, tiles: sampler, xy: vec2f, d: vec4f) -> f32 {
    let turn = mat2x2f(0.8, -0.6, 0.6, 0.8) * (1.0 / 13.0);
    let stones = textureSampleGrad(map, tiles, xy / 4.6, d.xy / 4.6, d.zw / 4.6).a * (255.0 / 180.0) - 1.0;
    let coarse = textureSampleGrad(map, tiles, turn * xy, turn * d.xy, turn * d.zw).r - 91.0 / 255.0;
    let wear = cloud_noise(xy * vec2f(0.27, 0.31)) - 0.5;
    if (!REPLAY) {
        return clamp(1.4 * stones + 1.0 * coarse + 0.22 * wear, -0.45, 0.6);
    }
    return clamp(0.90 * stones + 0.60 * coarse + 0.10 * wear, -0.28, 0.34);
}

// A carriageway's tone, about 1 on average: broad fading and stains, and the
// odd crack sealed with bitumen. `d` as above.
fn asphalt_tone(xy: vec2f, d: vec4f) -> f32 {
    let foot = max(length(d.xy), length(d.zw));
    let tone = 1.0 + 0.20 * (cloud_noise(xy * vec2f(0.083, 0.071)) - 0.5) + 0.12 * (cloud_noise(xy.yx * 0.43) - 0.5);
    let cell = floor(xy / 8.0);
    let seed = cloud_hash(cell);
    if (seed > 0.2 || foot > 0.2) { return tone; }
    let angle = seed * 5.0 * PI;
    let q = xy - (cell + 0.5) * 8.0;
    let along = q.x * cos(angle) + q.y * sin(angle);
    let across = q.y * cos(angle) - q.x * sin(angle);
    let bend = 0.9 * (cloud_noise(vec2f(along * 0.8, seed * 700.0)) - 0.5) + 0.12 * (cloud_noise(vec2f(along * 5.0, seed * 900.0)) - 0.5);
    let half = 0.022 * (1.0 - smoothstep(1.6, 3.1, abs(along)));
    let seal = (1.0 - smoothstep(half, half + 0.006 + foot, abs(across - bend))) * min(1.0, 2.0 * half / (foot + 0.001));
    return tone * (1.0 - 0.36 * seal * (1.0 - smoothstep(0.08, 0.2, foot)));
}

// `env_lit` for recorded asphalt. Seen along the road its stones line up into
// a dull mirror of the low sky and sun; `sheen` 0 leaves that out.
fn asphalt_lit(albedo: vec3f, n: vec3f, world: vec3f, sheen: f32) -> vec3f {
    if (!recorded_light() || sheen <= 0.0) { return env_lit(albedo, n, world); }
    let n_dot_l = max(dot(n, frame.to_sun.xyz), 0.0);
    var sun = vec3f(0.0);
    if (n_dot_l > 0.0) { sun = frame.sun.rgb * (n_dot_l * sun_visibility(world, n)); }
    let sky = mix(frame.ground.rgb, frame.sky.rgb, n.y * 0.5 + 0.5) + sky_reflection(n, 1.0) * frame.sky.w * 0.7;
    let to_eye = normalize(frame.camera.xyz - world);
    let mirrored = reflect(-to_eye, n);
    let low = air_toward(normalize(vec3f(mirrored.x, abs(mirrored.y) + 0.05, mirrored.z)));
    let middle = normalize(to_eye + frame.to_sun.xyz + vec3f(0.0, 1e-4, 0.0));
    let lobe = pow(max(dot(n, middle), 0.0), 20.0) * (0.04 + 0.96 * schlick(dot(to_eye, middle)));
    let gloss = 0.20 * schlick(dot(n, to_eye)) * low + 0.10 * lobe * sun;
    return albedo * (sun / PI + sky) + lamp_lit(albedo, headlights(world, n)) + sheen * gloss;
}

// How far the surface scans have settled what is painted at a place in the
// scene. Traced lanes, inferred crossings and mapped paint yield to them,
// also where they show bare road. `place` moves the remembered paint into the
// scene; `seen` is the map's corner, one over its side, and whether it's on.
fn remembered(map: texture_2d<f32>, clamped: sampler, place: vec4f, seen: vec4f, world: vec2f) -> f32 {
    if (seen.w < 0.5) { return 0.; }
    let d = world - place.zw;
    let uv = (vec2f(d.x * place.x - d.y * place.y, d.y * place.x + d.x * place.y) - seen.xy) * seen.z;
    if (any(uv < vec2f(0.)) || any(uv > vec2f(1.))) { return 0.; }
    return textureSampleLevel(map, clamped, uv, 0.).r;
}

// What a camera sees around a lamp, `r` 0..1 across its quad: the lens, as
// wide as `core`, and a faint skirt that thins out with the square of the
// distance.
fn lamp_glare(light: vec3f, r: f32, core: f32) -> vec3f {
    let edge = saturate(1.0 - r * r);
    let lens = r / core;
    return light_step(light * (1.5 * exp2(-2.0 * lens * lens) * edge + 0.07 * edge * edge / (1.0 + 24.0 * r * r)));
}

// Light to screen blend over the finished picture: the step it makes on
// surroundings of the usual brightness. Encoded alone, even a trace of it
// would show as a bright disc.
fn light_step(light: vec3f) -> vec3f {
    let around = frame.fog.rgb * 0.4 + 0.01;
    return max(finish(around + light) - finish(around), vec3f(0.0));
}
