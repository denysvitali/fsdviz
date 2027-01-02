// Shared by the environment layers (render/layers/env_gpu.rs appends it to
// scene.wgsl, then the layer's own shader). Layer bindings: group 1 from 8.

// sRGB hex (as the TypeScript `color(0x…)`) to linear.
fn rgb(c: u32) -> vec3f {
    return srgb_to_linear(vec3f(f32((c >> 16u) & 255u), f32((c >> 8u) & 255u), f32(c & 255u)) / 255.0);
}

fn srgb_to_linear(c: vec3f) -> vec3f {
    return select(pow((max(c, vec3f(0.0)) + 0.055) / 1.055, vec3f(2.4)), c / 12.92, c <= vec3f(0.04045));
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
    return bare_lit(weathered(albedo, n, world, 1.0), n, world);
}

// Out of the weather, or with it in the albedo.
fn bare_lit(albedo: vec3f, n: vec3f, world: vec3f) -> vec3f {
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

// Concrete and plaster grain: two octaves of the cloud noise in one read,
// about 0.5 on average.
fn grain(p: vec2f) -> f32 {
    return dot(noise_octaves(p), vec2f(0.6, 0.4));
}

fn asphalt_uv(xy: vec2f) -> vec2f {
    return vec2f(0.8 * xy.x + 0.6 * xy.y, 0.8 * xy.y - 0.6 * xy.x) / 6.8;
}

// Dry, worn asphalt, linear. The map and the road beside it share it.
const ASPHALT_ALBEDO: vec3f = vec3f(0.087, 0.088, 0.090);

// The aggregate, about 0 on average: photographed stones near true scale and
// a turned, wider copy against visible repeats. `asphalt_tone` has the wear.
// Mips average the stones out. `d` is the footprint of `xy` in screen x and y.
fn asphalt_grain(map: texture_2d<f32>, tiles: sampler, xy: vec2f, d: vec4f) -> f32 {
    let turn = mat2x2f(0.8, -0.6, 0.6, 0.8) * (1.0 / 13.0);
    let stones = textureSampleGrad(map, tiles, xy / 4.6, d.xy / 4.6, d.zw / 4.6).a * (255.0 / 180.0) - 1.0;
    let coarse = textureSampleGrad(map, tiles, turn * xy, turn * d.xy, turn * d.zw).r - 91.0 / 255.0;
    return clamp(1.75 * stones + 1.15 * coarse, -0.52, 0.74);
}

// Micro-surface normal from the packed neighbour heights in `asphalt_map.rgb`
// (road_maps.rs `pack_aggregate`), distance-filtered so distant tarmac stays calm.
fn asphalt_bump(map: texture_2d<f32>, tiles: sampler, xy: vec2f, d: vec4f) -> vec2f {
    let span = max(length(d.xy), length(d.zw));
    let fade = 1.0 - smoothstep(0.025, 0.14, span);
    if (fade <= 0.0) { return vec2f(0.0); }
    let h = textureSampleGrad(map, tiles, xy / 4.6, d.xy / 4.6, d.zw / 4.6).rgb;
    return clamp(vec2f(h.r - h.g, h.r - h.b) * 2.4, vec2f(-0.24), vec2f(0.24)) * fade;
}

// A jagged line about 0: random heights every unit, straight in between.
fn jagged(x: f32, seed: f32) -> f32 {
    let i = floor(x);
    return mix(cloud_hash(vec2f(i, seed)), cloud_hash(vec2f(i + 1.0, seed)), x - i) - 0.5;
}

// How dark a crack is at `off` from its middle, `wide` to either side. One
// thinner than a pixel is fainter instead.
fn crack(off: f32, wide: f32, foot: f32) -> f32 {
    return (1.0 - smoothstep(wide, wide + 0.004 + foot, abs(off))) * min(1.0, 2.0 * wide / (foot + 0.001));
}

// A carriageway's tone, about 1 on average: broad fading and wear, and here
// and there a crack. It breaks off at angles, opens and closes, and forks.
// `d` as above.
fn asphalt_tone(xy: vec2f, d: vec4f) -> f32 {
    let span = max(length(d.xy), length(d.zw));
    let tone = 1.0 + dot(noise_octaves(xy * vec2f(0.083, 0.071)) - 0.5, vec2f(0.34, 0.26));
    let cell = floor(xy / 8.0);
    let seed = cloud_hash(cell);
    if (seed > 0.36 || span > 0.32) { return tone; }
    let angle = seed * 11.0 * PI;
    let axis = vec2f(cos(angle), sin(angle));
    let normal = vec2f(-axis.y, axis.x);
    let q = xy - (cell + 0.5) * 8.0;
    let along = dot(q, axis);
    let across = dot(q, normal);
    // A resurfaced cut with a darker bead of bitumen at the join.
    // Both the cut and the fracture below end inside their own cell.
    if (seed > 0.24) {
        let half_size = vec2f(0.9 + 1.8 * fract(seed * 41.), 0.32 + 0.65 * fract(seed * 107.));
        let edge = abs(vec2f(along, across)) - half_size;
        let seam = max(edge.x, edge.y) + 0.045 * (grain(q * 3.) - 0.5);
        let inside = 1. - smoothstep(-span - 0.01, span + 0.01, seam);
        let join = crack(seam, 0.024, span);
        return tone * (1. - (0.18 * inside + 0.32 * join) * (1. - smoothstep(0.12, 0.32, span)));
    }
    // At grazing angles a pixel is long down the street but can still
    // resolve a longitudinal seam. Filter primarily across the fracture.
    let foot = max(0.22 * span, length(vec2f(dot(d.xy, normal), dot(d.zw, normal))));
    let bend = 0.9 * jagged(along * 0.9, seed * 700.0) + 0.16 * jagged(along * 5.0, seed * 900.0) + 0.04 * jagged(along * 19.0, seed * 500.0);
    let open = max(0.0, 0.55 + 1.3 * jagged(along * 1.7, seed * 300.0)) * (1.0 - smoothstep(1.2, 3.1, abs(along)));
    // The fork leaves it at an angle and soon closes.
    let on = along - 4.0 * (fract(seed * 16.0) - 0.5);
    let fork = 0.7 * on + 0.22 * jagged(along * 4.0, seed * 400.0) * min(1.0, on * 3.0);
    let twig = select(0.0, open * (1.0 - smoothstep(0.3, 1.7, on)), on > 0.0);
    let dark = max(crack(across - bend, 0.019 * open, foot), 0.8 * crack(across - bend - fork, 0.011 * twig, foot));
    return tone * (1.0 - 0.55 * dark * (1.0 - smoothstep(0.12, 0.32, span)));
}

// `env_lit` for asphalt, which is cleared of snow and shines when wet. By day
// its stones, seen along the road, line up into a dull mirror of the low sky
// and sun. `sheen` 0 is the land beside it.
fn asphalt_lit(dry: vec3f, n: vec3f, world: vec3f, sheen: f32) -> vec3f {
    let albedo = weathered(dry, n, world, 1.0 - 0.9 * sheen);
    if (sheen <= 0.0) { return bare_lit(albedo, n, world); }
    let film = sheen * wet_sheen(world, n);
    if (!recorded_light()) { return bare_lit(albedo, n, world) + film; }
    let n_dot_l = max(dot(n, frame.to_sun.xyz), 0.0);
    var sun = vec3f(0.0);
    if (n_dot_l > 0.0) { sun = frame.sun.rgb * (n_dot_l * sun_visibility(world, n)); }
    let sky = mix(frame.ground.rgb, frame.sky.rgb, n.y * 0.5 + 0.5) + sky_reflection(n, 1.0) * frame.sky.w * 0.7;
    let to_eye = normalize(frame.camera.xyz - world);
    let mirrored = reflect(-to_eye, n);
    let low = air_toward(normalize(vec3f(mirrored.x, abs(mirrored.y) + 0.05, mirrored.z)));
    let middle = normalize(to_eye + frame.to_sun.xyz + vec3f(0.0, 1e-4, 0.0));
    let lobe = pow(max(dot(n, middle), 0.0), 26.0) * (0.04 + 0.96 * schlick(dot(to_eye, middle)));
    let gloss = 0.24 * schlick(dot(n, to_eye)) * low + 0.14 * lobe * sun;
    return albedo * (sun / PI + sky) + lamp_lit(albedo, headlights(world, n)) + sheen * gloss + film;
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
