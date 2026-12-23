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

// Recorded light's asphalt, about 0 on average: the photographed aggregate
// near true scale and a turned, wider copy against visible repeats, over soft
// patches of wear. `d` is the footprint of `xy` in screen x and y.
fn asphalt_grain(map: texture_2d<f32>, tiles: sampler, xy: vec2f, d: vec4f) -> f32 {
    let turn = mat2x2f(0.8, -0.6, 0.6, 0.8) * (1.0 / 13.0);
    let stones = textureSampleGrad(map, tiles, xy / 4.6, d.xy / 4.6, d.zw / 4.6).a * (255.0 / 180.0) - 1.0;
    let coarse = textureSampleGrad(map, tiles, turn * xy, turn * d.xy, turn * d.zw).r - 91.0 / 255.0;
    let wear = cloud_noise(xy * vec2f(0.27, 0.31)) - 0.5;
    return clamp(2.0 * stones + 2.4 * coarse + 0.28 * wear, -0.55, 0.8);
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
