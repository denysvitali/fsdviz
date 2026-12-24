// Scene shader: a PBR-lite lit material (GGX sun with one shadow map,
// hemisphere fill, analytic sky reflections, a clear coat for paint),
// unlit decals, the sky gradient and the shadow depth pass. Colours are
// linear until `finish` tone maps and encodes sRGB. Layouts: render/uniforms.rs and
// render/material.rs.

struct Frame {
    view_proj: mat4x4f,
    inv_view_proj: mat4x4f,
    shadow: mat4x4f,
    camera: vec4f,   // eye, shadow viewport fraction
    to_sun: vec4f,   // direction, tone mapping on
    sun: vec4f,      // radiance, 1 / shadow map size
    sky: vec4f,      // fill (sky side), environment scale
    ground: vec4f,   // fill (ground side), indoor factor
    fog: vec4f,      // haze colour, sRGB encoding (0 hardware, 1 exact, 2 software live)
    horizon: vec4f,  // sky gradient at the horizon, valley drawn
    zenith: vec4f,   // sky gradient at zenith, 0 replay / -1 live day / 1 live night
    clouds: vec4f,   // pose east, north, heading, cloud shadow strength
    scenery: vec4f,  // real scenery haze opening (render/haze.rs), 3D map, hybrid imagery, darkness
    // Recorded light (render/daylight.rs), replay only:
    solar: vec4f,    // toward the drawn sun, on
    moon: vec4f,     // toward the moon, illuminated share
    glow: vec4f,     // light scattered around the sun, headlight power
    beam: vec4f,     // ego front and rear z, running and brake lights
    compass: vec4f,  // cos/sin of the heading, seconds, ground draped (aerial)
    tint: vec4f,     // unlit palettes relative to midday, 1 without recorded light
    street: array<vec4f, 2>, // scene x,z,1 -> light field u, v; lamp power, field span
    city: vec4f,     // toward the built-up area (x, z), its size, -
    hills: array<vec4f, 2>, // scene x,z,1 -> raised ground u, v; strength, eased
    hollow: array<vec4f, 2>, // scene x,z,1 -> sunken ground u, v; strength, turned
}

struct Lamp {
    surface: u32, // 1 reflector, 2 glass, 3 camera housing, 4 shell, 5 diffuser, 6 signal, 7 footprint
    design: u32,  // 0 Model 3, 1 Model Y, 2 Highland, 3 Juniper
    front_y: f32,
    rear_y: f32,
    rear_x: vec2f,
    repeater_zy: vec2f,
    projectors: vec4f, // inner and outer XY
}

struct Material {
    base: vec4f,
    pbr: vec4f,      // metallic, roughness, occlusion, environment
    flags: vec4f,    // unlit, surface, clearcoat, ORM metallic/roughness
    lamp: Lamp,
}

@group(0) @binding(0) var<uniform> frame: Frame;
@group(0) @binding(1) var shadow_map: texture_depth_2d;
@group(0) @binding(2) var shadow_sampler: sampler_comparison;
// 3 and 4 belong to the frame meter.
@group(0) @binding(5) var light_field: texture_2d<f32>;
@group(0) @binding(6) var light_sampler: sampler;
@group(0) @binding(7) var lift_field: texture_2d<f32>;
@group(0) @binding(8) var lift_sampler: sampler;
@group(0) @binding(9) var hollow_field: texture_2d<f32>;

@group(1) @binding(0) var<uniform> material: Material;
@group(1) @binding(1) var base_texture: texture_2d<f32>;
@group(1) @binding(2) var orm_texture: texture_2d<f32>;
@group(1) @binding(3) var texture_sampler: sampler;

const PI: f32 = 3.14159265;

struct Instance {
    model: mat4x4f,
    tint: vec4f,
    lamps: u32, // four bytes, 0..1 each
}

// The copies of a model (render/model.rs). Bindings 0 and 1 are aerial.wgsl's.
@group(2) @binding(2) var<uniform> instances: array<Instance, 160>;

fn instance_lamps(i: u32) -> vec4f {
    let lamps = instances[i].lamps;
    return vec4f((vec4u(lamps) >> vec4u(0u, 8u, 16u, 24u)) & vec4u(255u)) / 255.;
}

struct VertexIn {
    @location(0) position: vec3f,
    @location(1) normal: vec4f,
    @location(2) uv: vec2f,
    @builtin(instance_index) instance: u32,
}

struct VertexOut {
    @builtin(position) clip: vec4f,
    @location(0) world: vec3f,
    @location(1) normal: vec3f,
    @location(2) uv: vec2f,
    @location(3) @interpolate(flat) tint: vec4f,
    @location(4) local: vec3f,
    @location(5) @interpolate(flat) lamps: vec4f,
}

@vertex
fn vs_main(v: VertexIn) -> VertexOut {
    return model_vertex(v);
}

fn model_vertex(v: VertexIn) -> VertexOut {
    let model = instances[v.instance].model;
    let world = model * vec4f(v.position, 1.0);
    // Inverse transpose of rotation × scale without an inverse: divide by
    // the squared column lengths (instances never shear).
    let inv_scale2 = vec3f(1.0 / dot(model[0].xyz, model[0].xyz), 1.0 / dot(model[1].xyz, model[1].xyz), 1.0 / dot(model[2].xyz, model[2].xyz));
    let normal = mat3x3f(model[0].xyz, model[1].xyz, model[2].xyz) * (v.normal.xyz * inv_scale2);
    var out: VertexOut;
    out.clip = frame.view_proj * world;
    out.world = world.xyz;
    out.normal = normal;
    out.uv = v.uv;
    out.tint = instances[v.instance].tint;
    out.local = v.position;
    out.lamps = instance_lamps(v.instance);
    return out;
}

// The sky: daylight.ts's canvas gradient, deep blue overhead to a pale
// horizon, fading into the haze below it.
fn sky_color(dir: vec3f) -> vec3f {
    let e = dir.y;
    let up = mix(frame.horizon.rgb, frame.zenith.rgb, smoothstep(0.0, 0.55, e));
    return mix(up, frame.fog.rgb * 0.92, 1.0 - smoothstep(-0.12, 0.0, e));
}

fn live_view() -> bool {
    return abs(frame.zenith.w) == 1.;
}

// Scattered light only, no geometry beyond the observations. Keep the
// lower hemisphere at exactly the fog colour where the road mesh ends.
fn atmosphere(dir: vec3f) -> vec3f {
    let night = frame.zenith.w > 0.;
    if (frame.scenery.y > 0.5 && !night) {
        return mix(frame.fog.rgb, vec3f(0.185, 0.468, 0.82), smoothstep(0.0, 0.38, dir.y));
    }
    let up = max(dir.y + 0.018, 0.);
    let towards = dot(dir.xz, normalize(frame.to_sun.xz));
    let key = smoothstep(-0.06, 1., towards);
    let blue = select(vec3f(0.24, 0.50, 0.86), vec3f(0.009, 0.034, 0.09), night);
    let scatter = mix(blue, frame.horizon.rgb, 0.04 + 0.65 * key * key);
    let high = frame.zenith.rgb * select(vec3f(0.60, 0.71, 0.81), vec3f(0.64), night);
    let sky = mix(high, scatter, exp2(-up * select(7.7, 20., night)));
    let rim = select(vec3f(0.98, 0.53, 0.26), vec3f(0.17, 0.050, 0.031), night);
    let glow = rim * key * key * key * exp2(-up * 10.);
    return mix(frame.fog.rgb, sky + glow, smoothstep(0., 0.114, up));
}

fn recorded_light() -> bool {
    // REPLAY: render/layers/env_gpu.rs.
    return REPLAY && frame.solar.w > 0.5;
}

// Lamplight scattered over a town, low on the horizon after dark.
fn city_glow(dir: vec3f) -> vec3f {
    let amount = frame.city.z * frame.scenery.w;
    if (amount <= 0.) {
        return vec3f(0.);
    }
    let flat = dot(normalize(dir.xz + vec2f(1e-5)), frame.city.xy);
    return vec3f(0.058, 0.034, 0.019) * (amount * (0.62 + 0.38 * flat) * exp2(-max(dir.y, 0.) * 11.));
}

// The colour a ray fades to at the horizon: the haze, and the sunlight it
// scatters forward. `heavens` starts from it, so land meets sky unseen.
fn air_toward(dir: vec3f) -> vec3f {
    let t = 0.5 + 0.5 * dot(dir, frame.solar.xyz);
    let t4 = t * t * t * t;
    return frame.fog.rgb + frame.glow.rgb * (0.10 * t + t4 * t4 * (0.34 + 0.40 * t4 * t4)) + city_glow(dir);
}

fn air(world: vec3f) -> vec3f {
    if (!recorded_light()) {
        return frame.fog.rgb;
    }
    return air_toward(normalize(world - frame.camera.xyz));
}

// One lamp's low beam on level ground, `x` to the right of it and `ahead`:
// a hot core over a wide foreground. The right side reaches farther.
fn low_beam(x: f32, ahead: f32) -> f32 {
    let core = x / (0.34 + 0.15 * ahead);
    let wide = x / (0.55 + 0.44 * ahead);
    let kerb = smoothstep(-0.07, 0.10, x / (ahead + 3.));
    let far = saturate(ahead / mix(36., 60., kerb));
    let fade = (1. - far) * (1. - far) * (1. + 2. * far);
    return smoothstep(-0.15, 2.4, ahead)
        * (0.62 * exp2(-1.5 * core * core) * fade + 0.30 * exp2(-2.4 * wide * wide) * (1. - smoothstep(1., 24., ahead)));
}

// The recording car's low beams and tail lights. The beam cuts off just
// above the bumper, higher along the kerb.
fn own_lamps(world: vec3f, n: vec3f) -> vec3f {
    let power = frame.glow.w;
    if (power <= 0. || abs(world.x) > 28.) {
        return vec3f(0.);
    }
    let ahead = frame.beam.x - world.z;
    if (ahead > -0.15 && ahead < 60.) {
        let beam = low_beam(world.x - 0.66, ahead) + low_beam(world.x + 0.66, ahead);
        let cut = 0.72 + 0.022 * ahead * smoothstep(-0.05, 0.12, world.x / (ahead + 3.));
        let below = 1. - 0.94 * smoothstep(cut - 0.10, cut + 0.30, world.y);
        let ray = normalize(vec3f(-world.x, 0.66 - world.y, ahead + 0.5));
        let facing = 0.70 * max(n.y, 0.) + 0.80 * max(dot(n, ray), 0.);
        // Pale paving and façades roll off instead of clipping.
        let light = beam * below * facing;
        return vec3f(2.65, 2.40, 2.00) * (power * light / (1. + 0.30 * light));
    }
    // Brake lamps redden the road by the bumper. Running lights alone
    // would only tint the blue night purple.
    let behind = world.z - frame.beam.y;
    if (frame.beam.w > 0. && behind > -0.4 && behind < 3.6 && abs(world.x) < 3.) {
        let x = max(abs(world.x) - 0.6, 0.) / (0.5 + 0.28 * max(behind, 0.));
        let reach = smoothstep(-0.4, 0.5, behind) * (1. - smoothstep(0.3, 3.6, behind));
        let facing = 0.5 * max(n.y, 0.) + 0.7 * max(-n.z, 0.);
        return vec3f(1.15, 0.03, 0.012) * (0.62 * power * frame.beam.w * reach * facing * exp2(-x * x * 1.6));
    }
    return vec3f(0.);
}

// LED street light, about 3800 K, to old sodium.
fn street_colour(amber: f32) -> vec3f {
    return mix(vec3f(1., 0.80, 0.56), vec3f(1., 0.52, 0.16), amber);
}

// Height of the ground beside the road, zero on it. Vertex stage only
// (`Renderer::ground_at` for the rest).
fn lift_at(p: vec2f) -> f32 {
    return hill_at(p) - sunk_at(p);
}

// Clear of the ground's mesh, which is coarser than what lies on it.
fn clear_of(height: f32) -> f32 {
    return height + 0.02 * abs(height);
}

// Metres the land lies lower below our own bridges, whatever crosses it up
// here (render/layers/bridges/hollow.rs).
fn sunk_at(p: vec2f) -> f32 {
    if (frame.hollow[0].w <= 0.) {
        return 0.;
    }
    let at = vec3f(p, 1.);
    let uv = vec2f(dot(at, frame.hollow[0].xyz), dot(at, frame.hollow[1].xyz));
    let field = textureSampleLevel(hollow_field, lift_sampler, uv, 0.).xy;
    return mix(field.x, field.y, frame.hollow[1].w) * frame.hollow[0].w;
}

// The hills (render/layers/hillside.rs). The car stays in sight: nothing
// rises into the view from the camera down to it, nor right beside it.
fn hill_at(p: vec2f) -> f32 {
    if (frame.hills[0].w <= 0.) {
        return 0.;
    }
    let at = vec3f(p, 1.);
    let uv = vec2f(dot(at, frame.hills[0].xyz), dot(at, frame.hills[1].xyz));
    let field = textureSampleLevel(lift_field, lift_sampler, uv, 0.).xy;
    let car = vec2f(0., -1.35);
    let ray = frame.camera.xz - car;
    let along = saturate(dot(p - car, ray) / max(dot(ray, ray), 0.01));
    let clear = 0.8 * frame.camera.y * along + 0.67 * max(0., distance(p, car + ray * along) - 4.);
    return min(mix(field.x, field.y, frame.hills[1].w) * frame.hills[0].w, clear);
}

// Street lamps after dark, baked around the car (render/layers/lamps.rs):
// strength, amber share and the mean direction toward them.
fn street_lamps(world: vec3f, n: vec3f) -> vec3f {
    let power = frame.street[0].w;
    let r = length(world.xz);
    if (power <= 0. || r > 140.) {
        return vec3f(0.);
    }
    let p = vec3f(world.xz, 1.);
    let uv = vec2f(dot(p, frame.street[0].xyz), dot(p, frame.street[1].xyz));
    let t = textureSampleLevel(light_field, light_sampler, uv, 0.);
    let toward = (t.ba * 2. - 1.) * frame.street[1].w;
    let side = vec2f(frame.street[0].x * toward.x + frame.street[1].x * toward.y, frame.street[0].y * toward.x + frame.street[1].y * toward.y);
    let facing = 0.80 * max(n.y, 0.) + 0.95 * max(dot(n.xz, side), 0.) + 0.06;
    let below = 1. - 0.92 * smoothstep(4., 9.5, world.y);
    return street_colour(t.g) * (1.6 * t.r * power * facing * below * (1. - smoothstep(95., 140., r)));
}

// Lamps on a surface, as light to multiply with its albedo.
fn headlights(world: vec3f, n: vec3f) -> vec3f {
    if (!REPLAY) {
        return vec3f(0.);
    }
    // Our own bridge is between its lamps and the land below.
    return own_lamps(world, n) * smoothstep(-4., -1., world.y) + street_lamps(world, n);
}

// Rough surfaces see a blurrier sky: lean toward the average colour.
// Indoors the environment is the dark interior panorama (garage.ts), not
// the bright fill: lean on the reflected gradient there.
fn sky_reflection(dir: vec3f, roughness: f32) -> vec3f {
    return mix(sky_color(dir), sky_average(), roughness * roughness);
}

// What is left of that sky at a roughness of 1, whatever the direction.
fn sky_average() -> vec3f {
    let open = mix(frame.ground.rgb, frame.sky.rgb, 0.5) * PI * 1.1;
    return mix(open, mix(frame.horizon.rgb, frame.zenith.rgb, 0.5), frame.ground.w);
}

// Intersect reflected rays with finite studio panels. The highlight moves
// along a flat door too, not just where the body normal changes.
fn softbox(uv: vec2f, blur: f32) -> f32 {
    let d = dot(uv * uv, uv * uv);
    return 1. / (1. + d * (1. + d)) / (1. + 6. * blur);
}

fn studio_light(world: vec3f, r: vec3f, blur: f32) -> vec3f {
    let p = world - vec3f(0., 0., frame.clouds.x);
    let ceiling = p.xz + r.xz * ((4.7 - p.y) / max(0.01, r.y));
    let key = softbox((ceiling + vec2f(1.2, 1.)) / (vec2f(2.6, 4.1) + 3. * blur), blur);
    let wall = p.zy + r.zy * ((4.6 - sign(r.x) * p.x) / max(0.01, abs(r.x)));
    let side = softbox((wall - vec2f(-1.6, 2.6)) / (vec2f(3.5, 0.94) + 3. * blur), blur);
    // Long narrow diffuser above the beltline, with a dark flag below
    // it. The break between the two describes the shape of the doors.
    let shoulder = softbox((wall - vec2f(3.25, 1.85)) / (vec2f(4., 0.54) + 2. * blur), blur);
    let back = p.xy + r.xy * ((5.6 - p.z) / max(0.01, r.z));
    let rim = softbox((back - vec2f(1., 2.4)) / (vec2f(3.4, 1.35) + 3. * blur), blur);
    // Low bounce card opposite the side light catches the wheel faces.
    let card = softbox((wall - vec2f(2.6, 0.64)) / (vec2f(2.8, 0.46) + 1.8 * blur), blur);
    let room = 0.033 + 0.27 * smoothstep(-0.05, 0.8, r.y) + 0.12 * smoothstep(0.06, 0.58, -r.y);
    return vec3f(room) + vec3f(2.65, 2.78, 3.0) * key * smoothstep(0., 0.3, r.y)
        + vec3f(1.42, 1.57, 1.74) * (side + 0.84 * shoulder)
        + vec3f(0.39, 0.43, 0.48) * card
        + vec3f(1.4, 1.33, 1.25) * rim * smoothstep(0., 0.3, r.z);
}

// Continuous charcoal cyclorama. A broad pool of light on the backdrop
// fades into a slightly rough floor at the foot of the sweep.
fn studio_floor(ndc: vec2f) -> vec3f {
    let ray = frame.inv_view_proj * vec4f(ndc, 1., 1.);
    let dir = normalize(ray.xyz / ray.w - frame.camera.xyz);
    let depth = frame.camera.y / max(0.001, -dir.y);
    let p = frame.camera.xz + dir.xz * depth - vec2f(0., frame.clouds.x);
    let distance = length(p);
    let wall = vec2f((ndc.x + 0.28) * 1.05, (ndc.y - 0.04) * 1.46);
    let sweep = vec3f(0.009, 0.012, 0.018) + vec3f(0.156, 0.186, 0.218) * exp(-dot(wall, wall));
    let pool = p * vec2f(0.25, 0.19);
    let floor_rgb = vec3f(0.074, 0.084, 0.099) + vec3f(0.08, 0.092, 0.11) * exp(-dot(pool, pool));
    // Rounded footprint with a soft penumbra beneath the rocker panels.
    let d = abs(p) - vec2f(0.61, 1.76);
    let edge = length(max(d, vec2f(0.))) + min(max(d.x, d.y), 0.);
    let shadow = 0.045 + 0.955 * smoothstep(0.02, 0.94, edge);
    let q = vec2f(abs(p.x) - 0.72, p.y);
    let front = vec2f(q.x * 1.1, (q.y + 3.6) * 0.65);
    let rear = vec2f(q.x * 1.6, (q.y - 2.65) * 1.35);
    let cool = vec3f(0.058, 0.073, 0.096) * frame.clouds.y * exp(-dot(front, front));
    let red = vec3f(1., 0.035, 0.013) * (0.018 * frame.clouds.y + 0.14 * frame.clouds.z) * exp(-dot(rear, rear));
    let floor_weight = (1. - smoothstep(4.3, 10., distance)) * smoothstep(0., 0.035, -dir.y);
    let falloff = 1. - 0.54 * smoothstep(0.34, 1.18, length(ndc * vec2f(0.78, 1.)));
    return mix(sweep, (floor_rgb + cool + red) * shadow, floor_weight) * falloff;
}

// A car reflects dark pavement below the skyline even when the UI
// background is white. A broad skylight rolls across shoulders, glass
// and wheel rims as the camera moves. Blur the horizon with roughness.
fn exterior_light(world: vec3f, r: vec3f, roughness: f32) -> vec3f {
    let blur = roughness * roughness;
    if (frame.zenith.w > 1.5) { return studio_light(world, r, blur); }
    let width = 0.045 + blur * 0.8;
    let asphalt = mix(vec3f(0.13, 0.14, 0.17), vec3f(0.024, 0.033, 0.048), smoothstep(-0.55, 0., r.y)) * frame.tint.rgb;
    let dome = mix(frame.horizon.rgb, frame.zenith.rgb * 0.6, smoothstep(0.03, 0.64, r.y));
    let side = dot(r.xz, vec2f(0.84, 0.54));
    let strip = 1.0 - smoothstep(0.025, 0.19 + width, abs(r.y - 0.23 + 0.09 * side));
    var sky = dome * (0.70 + strip * (1.35 + 0.7 * side));
    if (frame.zenith.w > 0.5) {
        // At night the background is too dark to define the glass and
        // metallic paint by itself. Two broad area lights in reflection
        // space roll over the haunches and roof as their normals change.
        let band = 1.0 - smoothstep(0.045, 0.23 + width, abs(r.y - 0.42 - 0.28 * side));
        let rim = smoothstep(0.32, 0.95, abs(r.x)) * (1.0 - smoothstep(0.0, 0.45 + width, abs(r.y - 0.63)));
        sky += vec3f(0.54, 0.68, 0.96) * (0.065 + 0.47 * band + 0.68 * rim);
    }
    let field = mix(asphalt, sky, smoothstep(0.08 - width, 0.08 + width, r.y));
    return mix(field, sky_reflection(r, roughness), max(blur, frame.ground.w));
}

// Analytic environment for automotive paint, chrome and glass. The
// reflection of a long bright source narrows on clear coat and spreads
// over satin finishes. Its position is angular, never screen-relative.
fn live_reflection(r: vec3f, rough: f32) -> vec3f {
    let night = frame.zenith.w > 0.;
    let blur = rough * rough;
    let spread = 0.032 + 0.58 * blur;
    let pavement = mix(vec3f(0.009, 0.014, 0.024), vec3f(0.087, 0.106, 0.137), smoothstep(0.01, 0.9, -r.y)) * frame.tint.rgb;
    let sky = mix(frame.horizon.rgb, frame.zenith.rgb, smoothstep(0.05, 0.82, r.y));
    let outside = mix(pavement, sky, smoothstep(0.018 - spread, 0.09 + spread, r.y));
    let band = abs(r.y + r.x * 0.30 - r.z * 0.09 - 0.41);
    let shoulder = abs(r.y - 0.17 * r.x - 0.13);
    let edge = 1. - smoothstep(0., spread + 0.025, shoulder);
    let key = 1. - smoothstep(0.07, 0.29 + spread, band);
    let strip = 1. - smoothstep(0., 0.12 + spread, abs(r.x + r.z * 0.39 - 0.25));
    let panel = mix(vec3f(0.43, 0.69, 1.), vec3f(1., 0.91, 0.79), smoothstep(0., 0.9, r.x));
    let soft = key * (1. - 0.72 * r.x) + 0.68 * strip * smoothstep(0.34, 0.95, r.y);
    let highlights = panel * (soft + edge * 0.87) * select(1.7, 0.90, night) / (1. + 12. * blur);
    // Reflection from overhead, strongest at grazing angles on the
    // windscreen. The second lobe catches the rounded bumper.
    let plane = r.z + 0.60 + r.x * 0.88;
    let ceiling = smoothstep(0.44, 0.74, r.y) * (1. - smoothstep(-0.01, 0.29 + blur, abs(plane)));
    let bounce = (1. - smoothstep(0., 0.115 + blur, abs(r.y + 0.19 - 0.12 * r.x))) * max(0., r.z);
    let cards = (ceiling * vec3f(0.59, 0.79, 1.) + bounce * vec3f(0.24, 0.25, 0.28)) / (1. + 19. * blur);
    // The studio highlights dim with the day. Some stay to draw the body.
    let studio = mix(frame.tint.rgb, vec3f(0.32, 0.39, 0.52), 0.85 * frame.scenery.w);
    let light = outside * select(0.85, 0.68, night) + (highlights + cards) * studio;
    return mix(light, 0.55 * (frame.sky.rgb + frame.ground.rgb), blur);
}

// Khronos PBR Neutral (three.js NeutralToneMapping).
fn neutral(color: vec3f) -> vec3f {
    let start = 0.76;
    let desaturation = 0.15;
    let x = min(color.r, min(color.g, color.b));
    let offset = select(0.04, x - 6.25 * x * x, x < 0.08);
    // Preserve dark finishes and low-contrast glass against the night
    // ground while retaining the highlight roll-off on bright lamps.
    // Under a recorded sky the full toe would turn every shadow teal.
    var toe = select(1.0, 0.22, frame.zenith.w > 0.5);
    if (recorded_light()) {
        toe = mix(0.52, 0.22, frame.scenery.w);
    }
    var c = color - offset * toe;
    let peak = max(c.r, max(c.g, c.b));
    if (peak < start) {
        return c;
    }
    let d = 1.0 - start;
    let new_peak = 1.0 - d * d / (peak + d - start);
    c *= new_peak / peak;
    let g = 1.0 - 1.0 / (desaturation * (peak - new_peak) + 1.0);
    return mix(c, vec3f(new_peak), g);
}

fn srgb(c: vec3f) -> vec3f {
    if (frame.fog.w > 1.5) {
        // On software EGL three powers per pixel dominate the flat road
        // and sky. Fit 1.055*x^(5/3)-0.055 over x = fourth root of linear
        // light, from the sRGB knee to white. Maximum error < 0.022/255.
        let x = sqrt(sqrt(c));
        let y = (((0.07755349 * x - 0.32481670) * x + 1.11203509) * x + 0.20051248) * x - 0.06522965;
        return select(y, c * 12.92, c <= vec3f(0.0031308));
    }
    return select(1.055 * pow(c, vec3f(1.0 / 2.4)) - 0.055, c * 12.92, c <= vec3f(0.0031308));
}

// A low winter sun leaves the streets in shade: open up. A high one would
// bleach paving and plaster.
fn exposure() -> f32 {
    if (!recorded_light()) {
        return 1.;
    }
    return mix(mix(1.55, 1.2, smoothstep(0.25, 0.65, frame.to_sun.y)), 1., frame.scenery.w);
}

// Tone mapping (Full) or clamping (Fast), then the output encoding.
fn finish(color: vec3f) -> vec3f {
    var c = min(color, vec3f(1.0));
    if (frame.to_sun.w > 0.5) {
        c = neutral(color * exposure());
    }
    if (frame.fog.w > 0.5) {
        c = srgb(max(c, vec3f(0.0)));
    }
    return c;
}

fn cloud_hash(p: vec2f) -> f32 {
    let q = fract(p * vec2f(0.1031, 0.1030));
    let r = q + dot(q, q.yx + 33.33);
    return fract((r.x + r.y) * r.x);
}

fn cloud_noise(p: vec2f) -> f32 {
    let i = floor(p);
    let f = fract(p);
    let u = f * f * (3.0 - 2.0 * f);
    let a = cloud_hash(i);
    let b = cloud_hash(i + vec2f(1.0, 0.0));
    let c = cloud_hash(i + vec2f(0.0, 1.0));
    let d = cloud_hash(i + vec2f(1.0, 1.0));
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

// The same in three dimensions, for grain on faces of any direction.
fn solid_noise(p: vec3f) -> f32 {
    let f = fract(p.z);
    let slice = floor(p.z) * vec2f(37.17, 17.83);
    return mix(cloud_noise(p.xy + slice), cloud_noise(p.xy + slice + vec2f(37.17, 17.83)), f * f * (3.0 - 2.0 * f));
}

// Fixed to the ground, for materials and cloud shadows.
fn ground_enu(ground: vec2f) -> vec2f {
    let s = sin(frame.clouds.z);
    let c = cos(frame.clouds.z);
    // Scene (x right, z back) to east/north around the pose.
    return vec2f(ground.x * s - ground.y * c, -ground.x * c - ground.y * s) + frame.clouds.xy;
}

// Cloud shadows (daylight.ts): a coarse field fixed in road coordinates,
// projected along the sun ray so one patch of shade crosses the road,
// bodywork and roadside furniture alike. 0 = clear, up to the strength.
fn cloud_cover(world: vec3f) -> f32 {
    let strength = frame.clouds.w;
    if (strength <= 0.0) {
        return 0.0;
    }
    let ground = world.xz - frame.to_sun.xz / max(frame.to_sun.y, 0.05) * world.y;
    let road = ground_enu(ground);
    let p = road / vec2f(150.0, 111.0);
    let field = cloud_noise(p) * 0.62 + cloud_noise(p * 2.7 + 17.0) * 0.38;
    return smoothstep(0.5, 0.58, field) * strength;
}

// 0 = shadowed, 1 = lit. Four hardware-filtered taps (≈ three.js PCF radius 2).
fn sun_visibility(world: vec3f, normal: vec3f) -> f32 {
    if (frame.camera.w < 0.5) {
        return 1.0;
    }
    return sun_shadow(world, normal) * (1.0 - cloud_cover(world));
}

fn sun_shadow(world: vec3f, normal: vec3f) -> f32 {
    let p = frame.shadow * vec4f(world + normal * 0.05, 1.0);
    let uv = p.xy * vec2f(0.5, -0.5) + 0.5;
    if (any(uv < vec2f(0.0)) || any(uv > vec2f(1.0)) || p.z > 1.0) {
        return 1.0;
    }
    let z = p.z - 0.001;
    // A long shadow thins out where the map ends.
    let far = smoothstep(0.8, 1.0, max(abs(p.x), abs(p.y)));
    if (frame.camera.w < 1.0) {
        // One bilinear depth comparison in the centred compact viewport.
        return mix(textureSampleCompareLevel(shadow_map, shadow_sampler, (uv - 0.5) * frame.camera.w + 0.5, z), 1.0, far);
    }
    let t = frame.sun.w * 1.5;
    var lit = 0.0;
    lit += textureSampleCompareLevel(shadow_map, shadow_sampler, uv + vec2f(-t, -t), z);
    lit += textureSampleCompareLevel(shadow_map, shadow_sampler, uv + vec2f(t, -t), z);
    lit += textureSampleCompareLevel(shadow_map, shadow_sampler, uv + vec2f(-t, t), z);
    lit += textureSampleCompareLevel(shadow_map, shadow_sampler, uv + vec2f(t, t), z);
    return mix(lit * 0.25, 1.0, far);
}

// Real scenery near the car opens the `stock` haze at `r` metres
// (render/haze.rs): ~2% at 100 m, 39% at 200 m, complete by 320 m
// (HAZE_END), or 82% with the valley. Never thicker than stock.
fn scenery_haze(stock: f32, r: f32) -> f32 {
    if (recorded_light()) {
        // Clear air: the map runs on to where buildings and tiles end.
        // Night air is a little thicker.
        let t = saturate((r - 16.0) / 270.0);
        return pow(t * t * (3.0 - 2.0 * t), mix(1.9, 1.25, frame.scenery.w));
    }
    if (frame.scenery.y > 0.5) {
        let t = saturate((r - 9.0) / 173.0);
        return mix(t, smoothstep(0.0, 1.0, t), 0.82);
    }
    let s = smoothstep(30.0, 320.0, r);
    let open = s * s * mix(1.0, 0.82, frame.horizon.w);
    return mix(stock, min(stock, open), frame.scenery.x);
}

// Distance haze around the car (daylight.ts Fast fog): 20 m to 106 m;
// under a garage slab it closes in from 5 m to the far wall at 44 m.
fn haze(world: vec3f) -> f32 {
    let r = length(world.xz);
    let h = smoothstep(20.0, 106.0, r);
    let open = mix(h * (h * 0.87 + 0.13), smoothstep(20.0, 172.0, r) * 0.82, frame.horizon.w);
    return mix(scenery_haze(open, r), smoothstep(5.0, 44.0, r) * 0.94, frame.ground.w);
}

// Schlick's (1 - cosine)⁵. The cosine of two unit vectors can round to more
// than 1, and `pow` of a negative number is NaN: a stray pixel for the bloom.
fn schlick(cosine: f32) -> f32 {
    let x = saturate(1.0 - cosine);
    return x * x * x * x * x;
}

fn ggx(n_dot_h: f32, roughness: f32) -> f32 {
    let a = roughness * roughness;
    let a2 = a * a;
    let d = n_dot_h * n_dot_h * (a2 - 1.0) + 1.0;
    return a2 / (PI * d * d);
}

// Karis' mobile split-sum approximation of the environment BRDF.
fn env_brdf(f0: vec3f, roughness: f32, n_dot_v: f32) -> vec3f {
    let c0 = vec4f(-1.0, -0.0275, -0.572, 0.022);
    let c1 = vec4f(1.0, 0.0425, 1.04, -0.04);
    let r = roughness * c0 + c1;
    let a004 = min(r.x * r.x, exp2(-9.28 * n_dot_v)) * r.x + r.y;
    let ab = vec2f(-1.04, 1.04) * a004 + r.zw;
    return f0 * ab.x + ab.y;
}

// Distance to a rounded light guide. Filter the bright centre separately
// from the translucent rim so a narrow guide survives the chase camera.
fn guide_distance(x: f32, dy: f32, ends: vec2f) -> f32 {
    return length(vec2f(x - clamp(x, ends.x, ends.y), dy));
}

// RGB is emitted light, alpha is the fraction of the passive surface
// it replaces. There is no geometry outside the lamp or extra draw pass.
fn amber_guide(d: f32, pixel: f32, glass: bool) -> vec4f {
    let glow = exp(-d * 45.);
    if (glass) {
        return vec4f(0.24, 0.10, 0.003, 0.12) * glow;
    }
    let rim = 1. - smoothstep(0.009, 0.021 + pixel, d);
    let core = 1. - smoothstep(0.001 + 0.3 * pixel, 0.008 + pixel, d);
    let light = vec3f(1.12, 0.090, 0.001) * glow + vec3f(0.78, 0.47, 0.001) * rim
              + vec3f(1.45, 2.90, 2.60 * core) * core * core;
    return vec4f(light, 0.96 * rim);
}

// Projector centres in model space, separate from the switchback guide.
// The refreshed Y has its low beams in a second lens below the light bar.
fn headlight(p: vec2f, pixel: f32, glass: bool) -> vec4f {
    let lamp = material.lamp;
    let inner = lamp.projectors.xy;
    let outer = lamp.projectors.zw;
    let shape = vec2f(0.73, 1.);
    let d = min(length((p - inner) * shape), length((p - outer) * shape));
    let hot = 1. - smoothstep(0.004, 0.016 + pixel, d);
    let glow = exp(-d * 48.);
    let intensity = hot * 4.5 + glow * 1.36;
    let light = vec3f(0.74, 0.87, 1.) * intensity;
    // The classic lamps have a reflector under the cover. Give the
    // glass only a faint scatter, leaving reflections over the emitters.
    if (glass && lamp.design != 3u) {
        return vec4f(vec3f(0.16, 0.22, 0.29) * glow, 0.19 * glow);
    }
    return vec4f(light, hot * 0.85 + glow * 0.13);
}

// Signed distance to the upper and lower returns around the outside
// corner. The original Y shares the 3's lens shape, offset on the body.
fn tail_distance(xy: vec2f) -> f32 {
    let p = xy - select(vec2f(0.), vec2f(0.020, 0.126), material.lamp.design == 1u);
    let highland = material.lamp.design == 2u;
    let arch = 0.945 - 0.32 * (p.x - 0.65) * (p.x - 0.65);
    let upper = select(arch - 0.051 * (1. - smoothstep(0.388, 0.465, p.x)), max(arch, 0.936), highland);
    let outer = 0.735 - 0.30 * (p.y - 0.89);
    let lower = select(0.60, 0.55, highland);
    let side = p.x - outer;
    let top = p.y - upper;
    let bottom = 0.837 - p.y;
    // Round the two outer corners and stop the lower guide at the seam.
    let radius = select(0.011, 0.024, top > bottom);
    let q = vec2f(side, max(top, bottom)) + radius;
    let corner = length(max(q, vec2f(0.))) + min(max(q.x, q.y), 0.) - radius;
    return select(corner, max(top, 0.402 - p.x), p.x < lower);
}

fn tail_light(p: vec3f, lens: vec3f, pixel: f32) -> vec4f {
    let lamp = material.lamp;
    let x = abs(p.x);
    // The lower lenses in the bumper are passive reflectors.
    if (p.y < 0.8 || p.y > 1.10) {
        return vec4f(0.);
    }
    if (lamp.design == 3u) {
        // The wrap at each end of the rear diffuser, below the turn strip.
        let h = 1.045 - 0.011 * smoothstep(0.42, 0.71, x);
        let d = abs(p.y - h);
        let strip = 1. - smoothstep(0.005, 0.014 + pixel, d);
        return vec4f(1.35, 0.018, 0.004, 0.8) * strip;
    }
    let d = abs(tail_distance(vec2f(x, p.y)));
    if (lamp.surface == 2u) {
        return vec4f(0.25, 0.008, 0.003, 0.19) * exp(-d * 52.);
    }
    // Use the native red pigment mask for the actual perimeter. The
    // distance field shapes the bright core without tinting silver cells.
    let red = smoothstep(0.06, 0.36, lens.r - lens.g) * smoothstep(2.00, 2.04, p.z);
    let core = 1. - smoothstep(0.001, 0.010 + pixel, d);
    return (vec4f(0.64, 0., 0.004, 0.56) + vec4f(1.21, 0.088, 0.044, 0.32) * core) * red;
}

// Reverse lamps. 3/Y: the clear cells of the boot-lid lens, inboard of
// the seam. Highland/Juniper: the fog/reverse unit in each bumper strip.
fn reverse_light(p: vec3f, lens: vec3f, pixel: f32) -> vec4f {
    let lamp = material.lamp;
    let x = abs(p.x);
    if (p.z < 2.) {
        return vec4f(0.);
    }
    if (lamp.design >= 2u) {
        // |x| from, y from, |x| to, y to.
        let strip = select(vec4f(0.29, 0.36, 0.59, 0.42), vec4f(0.42, 0.515, 0.65, 0.565), lamp.design == 3u);
        if (x < strip.x || x > strip.z || p.y < strip.y || p.y > strip.w) {
            return vec4f(0.);
        }
        return vec4f(3.2, 3.2, 3.0, 0.9);
    }
    if (p.y < 0.8 || p.y > 1.10) {
        return vec4f(0.);
    }
    // Inset from the lens edge so the red rim and guide stay visible
    // around the lit chamber, as on the car.
    let seam = lamp.rear_x.x - 0.009;
    let inside = 1. - smoothstep(-0.014 - pixel, -0.014 + pixel, tail_distance(vec2f(x, p.y)));
    let span = smoothstep(0.41, 0.42, x) * (1. - smoothstep(seam - 0.014, seam - 0.008, x));
    // An LED hot spot in a chrome chamber, not a flat fill: it falls off
    // towards the rim, and the atlas's reflector cells shade it.
    let q = vec2f((x - 0.5 * (0.42 + seam)) / 0.06, (p.y - 0.878) / 0.022);
    let hot = exp(-dot(q, q));
    if (lamp.surface == 2u) {
        return vec4f(0.9, 0.9, 0.85, 0.35) * hot * inside * span;
    }
    let clear = 1. - smoothstep(0.04, 0.2, lens.r - lens.g);
    let cells = 0.15 + 0.85 * smoothstep(0.15, 0.8, max(lens.g, lens.b));
    let light = vec3f(4.2, 4.2, 3.9) * (0.08 + hot) * cells;
    return vec4f(light, 0.15 + 0.7 * hot) * inside * span * clear;
}

fn lamp_light(p: vec3f, lens: vec3f, state: vec4f, pixel: f32) -> vec4f {
    let lamp = material.lamp;
    let x = abs(p.x);
    let turn = select(state.x, state.y, p.x > 0.);
    // High-mounted stop lamp, on the parcel shelf or under the Y spoiler.
    if (state.w > 0.5 && lamp.surface == 1u && x < 0.23 && p.y > 1.11 && p.z > 1.4) {
        return vec4f(6., 0.12, 0.03, 1.);
    }
    // From above, the 3's lamp is a sliver behind the glass. Light the
    // glass in front of it, as the real one does.
    if (lamp.surface == 10u) {
        if (state.w < 0.5 || p.z < 1.7) {
            return vec4f(0.);
        }
        let q = vec2f(max(x - 0.19, 0.) / 0.035, (p.y - 1.148) / 0.010);
        let glow = exp(-dot(q, q));
        return vec4f(vec3f(4.5, 0.09, 0.025) * glow, 0.8 * glow);
    }
    let braking = state.w > 0.5 && p.z > 1.6;
    // REVERSE (0x40) in the brake byte; traffic styles stay below it.
    let reversing = (u32(round(state.w * 255.)) & 0x40u) != 0u && p.z > 1.6;
    if (turn == 0. && state.z == 0. && !braking && !reversing) {
        return vec4f(0.);
    }
    let glass = lamp.surface == 2u;
    let bar = lamp.design == 3u;

    if (lamp.surface == 5u) {
        if ((!braking && state.z == 0.) || p.z < 2.05 || x > 0.72 || p.y < 0.95 || p.y > 1.052) {
            return vec4f(0.);
        }
        let y = p.y + 0.011 * smoothstep(0.42, 0.71, x);
        let wash = smoothstep(0.965, 1.044, y) * (1. - smoothstep(1.044, 1.052, y));
        let edge = 1. - smoothstep(0.66, 0.72, x);
        return select(vec4f(1.32, 0.011, 0.005, 0.81), vec4f(4.8, 0.12, 0.035, 1.), braking) * wash * wash * edge;
    }

    // The side marker sits along the upper lip of the fender camera.
    if (lamp.surface == 3u || abs(p.z) < 1.6) {
        let q = p.zy - lamp.repeater_zy;
        if (turn == 0. || x < 0.86 || abs(q.x) > 0.068 || abs(q.y) > 0.019) {
            return vec4f(0.);
        }
        let d = guide_distance(q.x, q.y - 0.064 * q.x, vec2f(-0.034, 0.032));
        return amber_guide(1.65 * d, pixel, false);
    }

    var d = 0.;
    var running = vec4f(0.);
    var flash = turn;
    if (p.z > 0.) {
        // 3/Y: only the clear lens in the fixed outer cluster flashes.
        // Keep the matching silver line on the boot and the red rim intact.
        let ends = lamp.rear_x;
        let dx = x - 0.5 * (ends.x + ends.y);
        let height = lamp.rear_y + select(0.02 * dx, -0.012 * dx - 0.008 * smoothstep(0.62, 0.71, x), lamp.design >= 2u);
        d = guide_distance(x, p.y - height, ends);
        flash *= smoothstep(ends.x - 0.005, ends.x + 0.003, x);
        if (state.z > 0. || braking) {
            running = tail_light(p, lens, pixel);
            if (braking) {
                // Boost the red lens and its cover, keeping amber cells clear.
                running += vec4f(4.2, 0.105, 0.028, 0.7) * running.a;
            }
        }
        if (reversing) {
            // The red guide crosses the reverse chamber and stays on top.
            let white = reverse_light(p, lens, pixel);
            running += white * (1. - min(running.a, 1.));
        }
    } else {
        // Follow the curved lower guide, leaving the upper optics clear.
        let offset = select(0., 0.034, lamp.design == 1u);
        let u = x - offset;
        var height = lamp.front_y + 1.18 * (u - 0.60) * (u - 0.60);
        var ends = vec2f(0.491, 0.783) + offset;
        if (lamp.design == 2u) {
            height = lamp.front_y + 0.065 * (x - 0.5) + 0.022 * smoothstep(0.775, 0.833, x);
            ends = vec2f(0.493, 0.816);
        } else if (bar) {
            // The central white bar remains on while an end flashes.
            height = lamp.front_y + 0.15 * max(0., x - 0.53);
            flash *= smoothstep(0.515, 0.535, x);
            ends = vec2f(0.535, 0.85);
        }
        d = guide_distance(x, p.y - height, ends);
        if (state.z > 0.) {
            running = headlight(vec2f(x, p.y), pixel, glass);
            if (!glass || bar) {
                // Only the white guide on the signalling side yields to amber.
                let white = 1. - smoothstep(0.004, 0.014 + pixel, select(d, abs(p.y - height), bar));
                running += vec4f(0.91, 1.07, 1.42, 0.78) * white * (1. - flash);
            }
        }
    }
    var result = vec4f(0.);
    if (flash > 0.) {
        result = amber_guide(d, pixel, glass && !bar) * flash;
    }
    // Amber takes precedence in the shared cells. The rest stays lit.
    result += running * (1. - result.a);
    return vec4f(result.rgb, min(result.a, 1.));
}

// Textured vehicle shells (scripts/models.mjs). The mask holds paint
// coverage, glass and lamp lenses. Keep glass neutral even on dark paint.
fn shell_color(texel: vec3f, mask: vec3f, tint: vec4f) -> vec3f {
    let paint = select(material.base.rgb, tint.rgb, tint.a > 0.);
    // Paint is stored white. A texel filtered across its edge holds that much
    // white: tint just this share, or shut lines get a pale rim.
    let coated = min(texel, vec3f(mask.r));
    return mix(texel - coated + coated * paint, vec3f(0.009, 0.016, 0.026), mask.g);
}

// The colour of a lens says what it does: amber flashes, red marks the tail
// and brakes, clear is a headlight in front and a reverse light behind.
fn shell_light(p: vec3f, lens: vec3f, mask: f32, state: vec4f) -> vec4f {
    if (mask <= 0.35) {
        return vec4f(0.);
    }
    let bits = u32(round(state.w * 255.));
    let brake = select(0., 1., (bits & 0x80u) != 0u);
    let reverse = select(0., 1., (bits & 0x40u) != 0u);
    let turn = select(state.x, state.y, p.x > 0.);
    let clear = smoothstep(0.35, 0.75, lens.b / max(lens.r, 0.01));
    let amber = (1. - clear) * smoothstep(0.10, 0.22, lens.g / max(lens.r, 0.01));
    let red = 1. - clear - amber;
    let flash = vec3f(3.4, 1.05, 0.015);
    var light = amber * turn * flash;
    if (p.z < 0.) {
        let side = turn * smoothstep(0.42, 0.48, abs(p.x));
        light += clear * mix(vec3f(2.1, 2.5, 3.) * state.z, flash, side);
    } else {
        // The high stop lamp only brakes.
        let running = select(state.z, 0., p.y > material.lamp.rear_y);
        light += clear * reverse * vec3f(3.2, 3.2, 3.);
        light += red * (vec3f(1.15, 0.045, 0.030) * running + vec3f(4.2, 0.10, 0.03) * brake);
    }
    let power = max(light.r, max(light.g, light.b));
    return vec4f(light, min(1., power)) * smoothstep(0.35, 0.75, mask);
}

// Signal lens in metres. Filter the luminous core and its falloff together
// so a subpixel arrow doesn't wink out as the camera moves. The plane faces
// out of the housing, so the case, visor and other vehicles still occlude it.
fn signal_lens(p: vec2f, lens: f32, tint: vec3f, air_color: vec3f, fog: f32) -> vec4f {
    let radius = length(p);
    let footprint = fwidth(p);
    let pixel = clamp(max(footprint.x, footprint.y), 0.002, 0.40);
    let aa = pixel * 0.56;
    var d = radius - 0.148;
    if (lens > 0.25 && lens < 0.75) {
        // Return arrow: semicircle, two vertical legs and a downward tip.
        let bend = abs(length(vec2f(p.x, max(p.y - 0.035, 0.))) - 0.065);
        let legs = length(vec2f(abs(p.x) - 0.065, p.y - clamp(p.y, -0.082, 0.035)));
        let q = vec2f(abs(p.x + 0.065), p.y + 0.092);
        let arm = vec2f(0.047, 0.055);
        let wing = length(q - arm * clamp(dot(q, arm) / dot(arm, arm), 0., 1.));
        let curve = select(legs, bend, p.y > 0.035);
        d = mix(min(curve, wing) - 0.022, d, smoothstep(0.035, 0.11, pixel));
    } else if (lens >= 0.75) {
        let stem = length(vec2f(p.x, p.y - clamp(p.y, -0.10, 0.095)));
        let q = vec2f(abs(p.x), p.y - 0.11);
        let arm = vec2f(0.098, -0.107);
        let wing = length(q - arm * clamp(dot(q, arm) / dot(arm, arm), 0., 1.));
        // Below four pixels across, conserve the light's colour.
        d = mix(min(stem, wing) - 0.035, d, smoothstep(0.046, 0.12, pixel));
    }
    let core = 1. - smoothstep(-aa, aa, d);
    let spill = 1. - smoothstep(0., 0.55, radius);
    let alpha = mix(0.58 * spill * spill, 1., core);
    let light = tint * (1. + core * 0.34) + vec3f(0.044) * core * core;
    let rgb = finish(mix(light, air_color, fog));
    return vec4f(rgb * alpha, alpha);
}

// Retroreflective speed faces. The same small distance field serves every
// reported limit, including single digits and three-digit motorway signs.
// tint.x picks the design (analysis::signs::Face): 0 red ring, 1 limit
// ends, 2 road works, 3 blue minimum, 4 digital, 5 white square, 6 yellow
// square, 7 blue square, 8 yellow diamond. A count of 0 draws no digits.
@fragment
fn fs_sign(in: VertexOut) -> @location(0) vec4f {
    let p = (in.uv - 0.5) * 256.;
    let px = max(max(fwidth(p.x), fwidth(p.y)), 0.5);
    let digits = round(in.lamps * 255.);
    let count = digits.w;
    let step_x = select(76., 56., count == 3.);
    let col = p.x / step_x + 0.5 * count;
    let digit = digits[u32(clamp(col, 0., 2.))];
    let cell = vec2f(fract(col), clamp(0.5 + p.y / 120., 0.024, 0.976));
    let uv = vec2f((digit + cell.x) / 13., cell.y);
    let dist = textureSampleLevel(base_texture, texture_sampler, uv, 0.).r * 16.;
    let aa = min(7., 0.65 * px * 80. / step_x);
    let visible = col >= 0. && col < count && abs(p.y) < 57.;
    let ink = select(0., 1. - smoothstep(7.8 - aa, 7.8 + aa, dist), visible);
    let edge = min(12., px * 0.7);
    let style = u32(in.tint.x + 0.5);
    let white = vec3f(0.94, 0.96, 0.98);
    let yellow = vec3f(0.86, 0.6, 0.02);
    let blue = vec3f(0.02, 0.12, 0.42);
    let black = vec3f(0.006);
    let red = vec3f(0.69, 0.009, 0.019);
    let round_edge = abs(length(p) - 111.);
    let square_edge = abs(max(abs(p.x), abs(p.y)) - 108.);
    let diamond_edge = abs((abs(p.x) + abs(p.y)) * 0.7071 - 106.);
    var paper = white;
    var digit_ink = black;
    var border = red;
    var border_d = round_edge;
    var border_w = 12.;
    switch style {
        case 1u: { digit_ink = vec3f(0.2); border = black; border_d = abs(length(p) - 117.); border_w = 3.; }
        case 2u: { paper = yellow; }
        case 3u: { paper = blue; digit_ink = white; border_w = 0.; }
        case 4u: { paper = vec3f(0.012); digit_ink = vec3f(0.98, 0.94, 0.8); }
        case 5u: { border = black; border_d = square_edge; border_w = 5.; }
        case 6u: { paper = yellow; border = black; border_d = square_edge; border_w = 5.; }
        case 7u: { paper = blue; digit_ink = white; border = white; border_d = square_edge; border_w = 5.; }
        case 8u: { paper = yellow; border = black; border_d = diamond_edge; border_w = 5.; }
        default: {}
    }
    // Retroreflective sheeting reads dimmer and cooler at night.
    paper = select(paper, paper * vec3f(0.65, 0.71, 0.8), frame.zenith.w > 0.);
    var face = mix(paper, digit_ink, ink);
    if (style == 1u) {
        // Five thin diagonal strokes across the ended limit.
        let d = (p.x - p.y) * 0.7071;
        let k = clamp(round(d / 18.), -2., 2.);
        let stripe = 1. - smoothstep(2.5 - edge * 0.5, 2.5 + edge * 0.5, abs(d - k * 18.));
        face = mix(face, black, stripe * step(length(p), 108.));
    }
    let band = select(0., 1. - smoothstep(border_w - edge, border_w + edge, border_d), border_w > 0.);
    face = mix(face, border, band);
    if (recorded_light()) {
        // The sheeting returns the headlights to the car: legible at night.
        face *= mix(frame.tint.rgb, vec3f(0.62, 0.66, 0.70), 0.75 * frame.scenery.w);
    }
    return vec4f(finish(mix(face, air(in.world), haze(in.world))), 1.);
}

// Rough opaque surfaces in Fast. Sign posts, signal housings and
// truck siding share the tyre shader instead of compiling a full
// paint and glass variant on the first sighting of a new texture.
@fragment
fn fs_matte(in: VertexOut, @builtin(front_facing) front: bool) -> @location(0) vec4f {
    let texel = textureSample(base_texture, texture_sampler, in.uv);
    let tint = select(material.base.rgb, in.tint.rgb, material.flags.y > 0.5 && in.tint.a > 0.);
    var color = tint * texel.rgb;
    if (material.flags.x < 0.5) {
        let n = normalize(select(-in.normal, in.normal, front));
        let fill = mix(frame.ground.rgb, frame.sky.rgb, n.y * 0.5 + 0.5);
        let sun = frame.sun.rgb * max(0., dot(n, frame.to_sun.xyz));
        var light = fill * 1.42 + sun / PI;
        if (material.pbr.x > 0.1) {
            let r = reflect(normalize(in.world - frame.camera.xyz), n);
            let strip = 1. - smoothstep(0.03, 0.46, abs(r.y - r.x * 0.20 - 0.33));
            let sky = mix(frame.ground.rgb, frame.horizon.rgb, smoothstep(-0.14, 0.17, r.y));
            light = mix(light, sky + strip * frame.sky.rgb * 1.35, material.pbr.x * material.pbr.w);
        }
        let contact = 0.36 + 0.64 * smoothstep(0., 0.62, in.world.y);
        color = ((color + 0.009) * light + color * headlights(in.world, n) + 0.009 * fill) * contact;
    }
    return vec4f(finish(mix(color, air(in.world), haze(in.world))), 1.);
}

// Fast traffic evaluates the lighting on the existing smooth normals.
// Keep the material boundaries and the lamps at pixel resolution.
struct Shell {
    @builtin(position) clip: vec4f,
    @location(0) uv: vec2f,
    @location(1) local: vec3f,
    @location(2) @interpolate(flat) lamps: vec4f,
    @location(3) light: vec4f,
    @location(4) highlight: vec4f,
    @location(5) glass: vec3f,
    @location(6) world: vec3f,
    @location(7) @interpolate(flat) tint: vec4f,
}

@vertex
fn vs_shell(vertex: VertexIn) -> Shell {
    let in = model_vertex(vertex);
    let n = normalize(in.normal);
    let v = normalize(frame.camera.xyz - in.world);
    let r = reflect(-v, n);
    let grazing = 1. - clamp(dot(n, v), 0., 1.);
    let edge = grazing * grazing;
    let fill = mix(frame.ground.rgb, frame.sky.rgb, n.y * 0.5 + 0.5);
    let sun = frame.sun.rgb * max(0., dot(n, frame.to_sun.xyz));
    let ambient = fill * 1.31 + sun * 0.18;
    let sky = mix(frame.horizon.rgb, frame.zenith.rgb, smoothstep(0.04, 0.86, r.y));
    let dome = mix(vec3f(0.036, 0.050, 0.071) * frame.tint.rgb, sky, smoothstep(-0.08, 0.16, r.y));
    let key = 1. - smoothstep(0.02, 0.27, abs(r.y + r.x * 0.31 - r.z * 0.12 - 0.43));
    let rim = 1. - smoothstep(0., 0.10, abs(r.y - 0.17 * r.x - 0.12));
    let spec = (key + rim * 0.62) * (1. - r.x * 0.63) * select(1.35, 0.84, frame.zenith.w > 0.);
    let light = dome + vec3f(0.65, 0.83, 1.) * spec * frame.tint.rgb;
    let coat = light * (0.043 + edge * 0.17);
    let window = smoothstep(0.90, 1.54, in.world.y);
    let glass = vec3f(0.005, 0.010, 0.018) + light * (0.032 + 0.064 * window + 0.43 * edge * edge);
    let contact = 0.33 + 0.67 * smoothstep(0., 0.72, in.world.y);
    let diffuse = ambient + light * 0.36 + headlights(in.world, n);
    return Shell(in.clip, in.uv, in.local, in.lamps, vec4f(diffuse, contact), vec4f(coat, haze(in.world)), glass, in.world, in.tint);
}

@fragment
fn fs_shell(in: Shell) -> @location(0) vec4f {
    let texel = textureSample(base_texture, texture_sampler, in.uv).rgb;
    let mask = textureSample(orm_texture, texture_sampler, in.uv).rgb;
    let lens = shell_light(in.local, texel, mask.b, in.lamps);
    let coat = shell_color(texel, mask, in.tint) * in.light.rgb + in.highlight.rgb * (0.3 + 0.7 * mask.r);
    let body = mix(coat, in.glass, mask.g) * in.light.w * (1. - lens.a) + lens.rgb;
    return vec4f(finish(mix(body, air(in.world), in.highlight.w)), 1.);
}

// One quad per car. Precompute the fog colour and project the Fast
// shadow in world space. Full already has a depth map from the sun.
struct Footprint {
    @builtin(position) clip: vec4f,
    @location(0) uv: vec4f,
    @location(1) shade: vec4f,
    @location(2) @interpolate(flat) contact: f32,
}

@vertex
fn vs_footprint(v: VertexIn) -> Footprint {
    let model = instances[v.instance].model;
    let lamps = instance_lamps(v.instance);
    let p = model[3].xyz + v.position.x * model[0].xyz + v.position.z * model[2].xyz;
    let span_x = model[0].xz * (2. * abs(v.position.x));
    let span_z = model[2].xz * (2. * abs(v.position.z));
    let height = min(1.42, model[1].y * 0.54);
    let offset = -frame.to_sun.xz * (height / max(frame.to_sun.y, 0.3));
    let delta = vec2f(dot(offset, span_x), dot(offset, span_z)) / max(vec2f(0.01), vec2f(dot(span_x, span_x), dot(span_z, span_z)));
    // Limit the offset to the baked overscan minus the penumbra. Even
    // a tall, narrow vehicle must reach zero before the quad boundary.
    let limit = vec2f(0.78, 2.02) / (2. * abs(v.position.xz));
    let projected = v.uv - clamp(delta, -limit, limit);
    let fog = haze(p);
    let shade = finish(mix(vec3f(0.0044, 0.0060, 0.0123), air(p), fog));
    let glow = select(0., lamps.z * (1. - fog), frame.zenith.w > 0.);
    return Footprint(frame.view_proj * vec4f(p, 1.), vec4f(v.uv, projected), vec4f(shade, glow), select(1., 0., lamps.w > 0.));
}

@fragment
fn fs_footprint(in: Footprint) -> @location(0) vec4f {
    let t = textureSample(base_texture, texture_sampler, in.uv.xy);
    var alpha = t.a * in.contact;
    if (live_view() && frame.camera.w == 0.) {
        let uv = clamp(in.uv.zw, vec2f(0.015), vec2f(0.985));
        let projected = textureSampleLevel(base_texture, texture_sampler, uv, 0.).b;
        alpha += (1. - alpha) * projected * mix(select(0.39, 0.18, frame.zenith.w > 0.), 0.18, frame.scenery.w);
    }
    let pool = vec3f(0.21, 0.012, 0.009) * t.r + vec3f(0.15, 0.19, 0.23) * t.g;
    return vec4f(in.shade.rgb * alpha + in.shade.w * pool, alpha);
}

// Headlight falloff on painted lines.
fn live_enamel(pos: vec2f, shade: f32) -> f32 {
    let reach = 1. - smoothstep(2.7, 7.3, abs(pos.x));
    let beam = reach * smoothstep(-3., 3., -pos.y) * (1. - smoothstep(13., 38., -pos.y));
    let exposure = select(0.98, 0.40 + 0.56 * beam, frame.zenith.w > 0.);
    return exposure * (0.48 + 0.52 * shade);
}

struct Stone {
    joint: f32, // metres to the nearest joint, up to 5 cm
    seed: f32,
}

// Irregular stones fixed to the ground: cells about `size` metres wide. A
// vertical face cuts through them along `tangent`, so it needs no distance
// along the wall. A zero tangent measures in all directions, for flags.
fn stone_cell(p: vec2f, size: f32, tangent: vec2f) -> Stone {
    let q = p / size;
    let home = floor(q);
    var sites: array<vec2f, 9>;
    var near = vec2f(0.);
    var best = 1e3;
    var seed = 0.;
    for (var i = 0u; i < 9u; i++) {
        let cell = home + vec2f(f32(i % 3u), f32(i / 3u)) - 1.;
        let h = cloud_hash(cell);
        let site = cell + 0.5 + 0.76 * (vec2f(h, fract(h * 57.31)) - 0.5) - q;
        let d = dot(site, site);
        sites[i] = site;
        if (d < best) {
            best = d;
            near = site;
            seed = h;
        }
    }
    let flat = dot(tangent, tangent) < 0.5;
    var edge = 1e3;
    for (var i = 0u; i < 9u; i++) {
        let gap = sites[i] - near;
        let apart = length(gap);
        if (apart > 1e-4) {
            let across = select(abs(dot(gap, tangent)), apart, flat);
            edge = min(edge, 0.5 * (dot(sites[i], sites[i]) - best) / max(across, 0.02));
        }
    }
    return Stone(edge * size, fract(seed * 13.7));
}

const COURSE: f32 = 0.36;

// Rubble in rough courses. Some stones fill one, most share it with a
// second or a third.
fn rubble(p: vec2f, y: f32, tangent: vec2f) -> Stone {
    let level = y / COURSE + 0.34 * (cloud_noise(p * 1.7) - 0.5);
    let course = floor(level);
    var stone = stone_cell(p + course * vec2f(7.31, 4.17), 0.40, tangent);
    let at = level - course;
    var low = 0.;
    var high = 1.;
    if (stone.seed > 0.24) {
        let cut = mix(0.32, 0.68, fract(stone.seed * 7.9));
        let upper = at > cut;
        low = select(0., cut, upper);
        high = select(cut, 1., upper);
        stone.seed = fract(stone.seed * 5.3 + select(0., 0.47, upper));
    }
    // Round the corners off.
    let gap = max(vec2f(0.05) - vec2f(stone.joint, min(at - low, high - at) * COURSE), vec2f(0.));
    stone.joint = 0.05 - length(gap);
    return stone;
}

// A wall by the road, lit. The height is the only clue to what it is made
// of: a `tall` one holds back a slope and gets stone, also where it runs
// out. A low one is a rendered plinth under a coping. Everything fades to
// its average below a pixel.
fn wall(world: vec3f, face: vec3f, top: f32, tall: f32, coping: bool, pixel: f32) -> vec3f {
    var n = face;
    let masonry = smoothstep(0.90, 1.20, tall);
    let ground = ground_enu(world.xz);
    let y = world.y;
    let tangent = select(normalize(ground_enu(world.xz + vec2f(n.z, -n.x)) - ground), vec2f(0.), abs(n.y) > 0.6);
    let near = 1. - smoothstep(0.012, 0.05, pixel);
    var chips = 0.;
    var grit = 0.;
    if (near > 0.) {
        chips = (solid_noise(vec3f(ground, y) * 19.) - 0.5) * near;
        grit = (solid_noise(vec3f(ground, y) * 47.) - 0.5) * near;
    }
    // Streaks run down the face.
    let stains = cloud_noise(ground * 2.3 + y * vec2f(0.35, -0.2)) - 0.5;

    var stone = vec3f(0.315, 0.312, 0.300);
    let seen = masonry * (1. - smoothstep(0.05, 0.16, pixel));
    if (seen > 0.) {
        let block = rubble(ground, y, tangent);
        let tone = fract(block.seed * 3.7);
        let hue = fract(block.seed * 9.1);
        let proud = smoothstep(0.008 - pixel * 0.5, 0.026 + pixel * 0.5, block.joint + 0.022 * chips);
        var rock = mix(vec3f(0.345, 0.358, 0.372), vec3f(0.345, 0.320, 0.280), hue * hue);
        rock *= (0.62 + 0.70 * tone) * (1. + 0.75 * chips + 0.55 * grit);
        // The bed is set back and shaded by the stones around it.
        let mortar = vec3f(0.235, 0.205, 0.165) * (0.80 + 0.5 * grit);
        stone = mix(stone, mix(mortar, rock, proud), seen);
        // Hewn faces: each stone leans its own way.
        let lean = (vec2f(tone, fract(block.seed * 17.3)) - 0.5) * 0.75 + vec2f(chips, grit) * 0.9;
        n = normalize(n + seen * proud * (vec3f(n.z, 0., -n.x) * lean.x + vec3f(0., lean.y + 0.10, 0.)));
    }
    let render = vec3f(0.37, 0.355, 0.325) * (1. + 0.22 * stains + 0.20 * chips + 0.14 * grit);
    var albedo = mix(render, stone, masonry);
    if (coping) {
        albedo *= mix(1.16, 0.96, masonry);
    } else {
        // Damp and splashed dirt at the foot, runs below the coping.
        let foot = 1. - smoothstep(0.02, 0.34 + 0.30 * stains, y);
        albedo = mix(albedo, albedo * vec3f(0.52, 0.53, 0.46), 0.85 * foot);
        albedo *= 1. - 0.30 * (1. - smoothstep(0., 0.10, top - y)) * (1. - 0.5 * masonry);
        albedo *= 0.52 + 0.48 * smoothstep(-0.02, 0.22, y - 0.04);
    }
    n = normalize(n + vec3f(0., 0.14, 0.));
    let sky = mix(frame.ground.rgb, frame.sky.rgb, n.y * 0.5 + 0.5) + sky_average() * frame.sky.w * 0.7;
    // Higher than 3 m it carries a bridge (barriers.rs), which keeps the sun
    // and half of the sky off it.
    let under = top > 3.;
    let direct = select(frame.sun.rgb / PI * max(0., dot(n, frame.to_sun.xyz)) * sun_visibility(world, face), vec3f(0.), under);
    return albedo * (sky * select(1., 0.5, under) + direct + headlights(world, n));
}

struct ModelPaint {
    base: vec4f,
    texel: vec3f,
    orm: vec4f,
    mask: vec3f,
}

fn model_paint(in: VertexOut) -> ModelPaint {
    // Sample first: implicit-derivative sampling must stay in uniform control flow.
    let texel = textureSample(base_texture, texture_sampler, in.uv);
    var base = material.base * texel;
    // A traffic shell uses this texture as its paint mask as well.
    // The many solid materials have neither a mask nor an ORM map.
    var orm = vec4f(1.);
    if (material.flags.y > 1.5 || material.flags.w > 0.5 || material.pbr.z != 0.) {
        orm = textureSample(orm_texture, texture_sampler, in.uv);
    }
    // Ordinary materials are all paint: their own PBR values apply.
    var mask = vec3f(1., 0., 0.);
    if (material.flags.y > 1.5) {
        mask = orm.rgb;
        base = vec4f(shell_color(texel.rgb, mask, in.tint), 1.);
    } else if (material.flags.y > 0.5 && in.tint.a > 0.0) {
        base = vec4f(in.tint.rgb * texel.rgb, base.a);
    }
    // A smoked reflector masks the metal behind the clear outer lens.
    // Preserve the narrow silver guide in the atlas and the red surround.
    if (material.lamp.surface == 1u && in.local.z > 1.6 && in.local.y > 0.78) {
        let silver = smoothstep(0.30, 0.88, texel.g);
        let red = smoothstep(0.03, 0.24, texel.r - texel.g);
        base = vec4f(base.rgb * (0.12 + 0.26 * silver + 0.40 * red), base.a);
    }
    return ModelPaint(base, texel.rgb, orm, mask);
}

fn unlit_model(in: VertexOut, base: vec4f) -> vec4f {
    let fog = haze(in.world);
    if (material.lamp.surface == 6u) {
        return signal_lens(in.local.xy, in.lamps.x, in.tint.rgb, air(in.world), fog);
    }
    // Unlit decals, including traffic lamps, use premultiplied alpha.
    let c = finish(mix(base.rgb, air(in.world), fog));
    return vec4f(c * base.a, base.a);
}

fn shade_model(in: VertexOut, front: bool) -> vec4f {
    let paint = model_paint(in);
    if (material.flags.x > 0.5) {
        return unlit_model(in, paint.base);
    }
    // The wall flag varies per instance. Finish every derivative before
    // it can split a fragment quad between masonry and steel.
    let lamp_pixel = clamp(0.55 * fwidth(in.local.y), 0.001, 0.019);
    if (material.lamp.surface == 11u) {
        let pixel = max(length(dpdx(in.world)), length(dpdy(in.world)));
        if (in.lamps.w > 0.5) {
            // Measured faces (render/layers/barriers.rs): face or coping and
            // its height. Nothing says what they are made of.
            let lit = wall(in.world, normalize(in.normal), 8. * in.lamps.z, 0., in.lamps.x < 0.5, pixel);
            return vec4f(finish(mix(lit, air(in.world), haze(in.world))), 1.);
        }
    }
    var lamp = vec4f(0.);
    if (material.lamp.surface != 0u && material.lamp.surface != 4u) {
        lamp = lamp_light(in.local, paint.texel, in.lamps, lamp_pixel);
    }
    return lit_model(in, front, paint, lamp);
}

fn lit_model(in: VertexOut, front: bool, paint: ModelPaint, lamp: vec4f) -> vec4f {
    let base = paint.base;
    let mask = paint.mask;
    let orm = paint.orm;
    let pbr = select(vec2f(1.0), orm.bg, material.flags.w > 0.5);
    let metallic = clamp(material.pbr.x * pbr.x, 0.0, 1.0) * mask.r;
    let roughness = mix(mix(0.6, clamp(material.pbr.y * pbr.y, 0.045, 1.0), mask.r), 0.11, max(mask.g, mask.b));
    let ao = mix(1.0, orm.r, material.pbr.z);

    var n = normalize(in.normal);
    if (!front) {
        n = -n;
    }
    let v = normalize(frame.camera.xyz - in.world);
    let n_dot_v = max(dot(n, v), 1e-3);
    let diffuse_color = base.rgb * (1.0 - metallic);
    let f0 = mix(vec3f(0.04), base.rgb, metallic);

    // The sun, and its glint in the clear coat. Half of a body faces away.
    let l = frame.to_sun.xyz;
    let n_dot_l = dot(n, l);
    var direct = vec3f(0.);
    var glint = vec3f(0.);
    if (n_dot_l > 0.) {
        let h = normalize(l + v);
        let n_dot_h = max(dot(n, h), 0.0);
        let fresnel = f0 + (1.0 - f0) * schlick(dot(h, v));
        // Smith visibility (approximate, Kelemen) with GGX distribution.
        let visibility = 0.25 / max(dot(l, h) * dot(l, h), 0.1);
        let specular = fresnel * ggx(n_dot_h, roughness) * visibility;
        // A point sun on a small glossy mesh otherwise produces flashing
        // single-pixel highlights, especially on the Fast renderer.
        let incident = frame.sun.rgb * n_dot_l * sun_visibility(in.world, n);
        direct = (diffuse_color / PI + specular / (1.0 + 2.8 * specular)) * incident;
        let spec = ggx(n_dot_h, 0.19) * visibility;
        glint = spec / (1. + spec) * incident;
    }

    let fill = mix(frame.ground.rgb, frame.sky.rgb, n.y * 0.5 + 0.5);
    // The sky dome lights diffuse surfaces too (three.js's environment probe).
    let sky_light = sky_average() * frame.sky.w / PI;
    let ambient = diffuse_color * (fill + sky_light * PI * 0.7 + headlights(in.world, n)) * ao;

    let r = reflect(-v, n);
    let env = material.pbr.w * frame.sky.w;
    var probe: vec3f;
    if (live_view()) {
        probe = live_reflection(r, roughness);
    } else {
        probe = exterior_light(in.world, r, roughness);
    }
    if (frame.zenith.w > 1.5) {
        if (material.flags.y == -1.) {
            // A high clerestory reflects sky light across the glazing.
            // Keep the cabin visible through the lower windshield.
            let p = in.world - vec3f(0., 0., frame.clouds.x);
            let roof = p.xz + r.xz * ((4.3 - p.y) / max(0.06, r.y));
            let window = softbox((roof - vec2f(2.4, -1.1)) / vec2f(1.65, 4.2), 0.025);
            probe = probe * vec3f(0.68, 0.82, 0.90) + vec3f(0.72, 1.04, 1.32) * window * smoothstep(0., 0.5, r.y);
        } else if (material.flags.y == -2.) {
            // Recessed spokes receive less fill than the polished face.
            let face = smoothstep(0.45, 0.98, abs(n.x));
            probe *= 0.55 + 1.45 * face;
        } else if (material.flags.y == -3.) {
            probe *= 0.54;
        }
    }
    let reflection = probe * env_brdf(f0, roughness, n_dot_v) * env * ao;

    var coat = vec3f(0.0);
    if (material.flags.z > 0.0) {
        let coat_f = 0.04 + 0.96 * schlick(n_dot_v);
        coat = material.flags.z * (mask.r + mask.b) * coat_f * (probe * env + glint);
    }

    // Premultiplied: glass keeps its reflections while the body shows through.
    let contact = 0.36 + 0.64 * smoothstep(0.0, 0.62, in.world.y);
    var lit = ((direct + ambient) * base.a + reflection + coat) * contact;
    if (frame.zenith.w > 1.5) {
        if (material.flags.y == -1.) {
            let tint = smoothstep(0.94, 1.56, in.world.y);
            lit *= mix(vec3f(0.96, 1., 1.), vec3f(0.52, 0.69, 0.82), tint);
        } else if (material.flags.y < -1.5) {
            // Wheel arch occlusion is fixed to the body as the tyres turn.
            lit *= 1.0 - 0.64 * smoothstep(0.45, 0.74, in.world.y);
        } else if (material.flags.y >= 1.) {
            // Slightly cooler skylight on the upper clear coat.
            lit += vec3f(0.013, 0.018, 0.023) * smoothstep(0.15, 0.92, n.y) * ao;
        }
    }
    var alpha = clamp(base.a + dot(reflection + coat, vec3f(0.333)), 0.0, 1.0);
    if (material.lamp.surface == 4u) {
        let light = shell_light(in.local, paint.texel, mask.b, in.lamps);
        lit = lit * (1. - light.a) + light.rgb;
    } else if (material.lamp.surface != 0u) {
        lit = lit * (1. - lamp.a) + lamp.rgb;
        alpha = min(1., alpha + lamp.a);
    }
    // Tone map and encode straight colour, then premultiply again.
    let fog = haze(in.world);
    if (fog > 0.) {
        lit = mix(lit, air(in.world) * alpha, fog);
    }
    return vec4f(finish(lit / max(alpha, 1e-3)) * alpha, alpha);
}

@fragment
fn fs_main(in: VertexOut, @builtin(front_facing) front: bool) -> @location(0) vec4f {
    // A zero tint selects the material. Tinted instances can fade the
    // complete premultiplied surface, including its specular highlights.
    return shade_model(in, front) * select(1., in.tint.a, in.tint.a > 0.);
}

// Ordinary opaque parts and textured traffic shells share the same PBR
// shading. Keep the detailed lamp optics and procedural masonry out of
// this pipeline, even on drivers that cannot optimise uniform branches.
@fragment
fn fs_painted(in: VertexOut, @builtin(front_facing) front: bool) -> @location(0) vec4f {
    let colour = lit_model(in, front, model_paint(in), vec4f(0.));
    return colour * select(1., in.tint.a, in.tint.a > 0.);
}

// Unlit decals need no PBR work.
@fragment
fn fs_decal(in: VertexOut) -> @location(0) vec4f {
    return unlit_model(in, model_paint(in).base);
}

// GLSL cannot textureLoad a depth texture. Save the exact depth bits in
// an integer attachment next to the static body's colour.
struct BodyPixel {
    @location(0) color: vec4f,
    @location(1) depth: u32,
    @location(2) lit: vec4f,
}

fn capture_body(in: VertexOut, front: bool, glass: bool) -> BodyPixel {
    // Shade both phases in one capture. Each lamp pixel belongs to one
    // side in local model space, even when the camera is off centre.
    var body = in;
    body.lamps = vec4f(0., 0., in.lamps.zw);
    var color = shade_model(body, front);
    var lit = color;
    if (material.lamp.surface != 0u && material.lamp.surface != 5u) {
        body.lamps = vec4f(1., 1., in.lamps.zw);
        lit = shade_model(body, front);
    }
    if (!glass) {
        color.a = 1.;
        lit.a = 1.;
    }
    // The depth is non-negative, leaving its sign bit for the lamp side.
    let side = select(0u, 0x80000000u, in.local.x > 0.);
    return BodyPixel(color, bitcast<u32>(in.clip.z) | side, lit);
}

@fragment
fn fs_body(in: VertexOut, @builtin(front_facing) front: bool) -> BodyPixel {
    return capture_body(in, front, false);
}

@fragment
fn fs_body_glass(in: VertexOut, @builtin(front_facing) front: bool) -> BodyPixel {
    return capture_body(in, front, true);
}

// Depth-only pass from the sun: positions and instances only.
struct ShadowIn {
    @location(0) position: vec3f,
    @builtin(instance_index) instance: u32,
}

@vertex
fn vs_shadow(v: ShadowIn) -> @builtin(position) vec4f {
    let model = instances[v.instance].model;
    let tint = instances[v.instance].tint;
    // Shorten just the projected shadow as a roadside strip fades.
    let p = model * vec4f(v.position, 1.0);
    let height = select(1., tint.a, tint.a > 0.);
    return frame.shadow * vec4f(p.x, p.y * height, p.zw);
}

@fragment
fn fs_shadow() {}

@vertex
fn vs_mirror(v: VertexIn) -> VertexOut {
    var out = model_vertex(v);
    out.clip = frame.view_proj * vec4f(out.world * vec3f(1., -1., 1.), 1.);
    return out;
}

@fragment
fn fs_mirror(in: VertexOut) -> @location(0) vec4f {
    let texel = textureSample(base_texture, texture_sampler, in.uv);
    let n = normalize(in.normal);
    let v = normalize(frame.camera.xyz * vec3f(1., -1., 1.) - in.world);
    let probe = studio_light(in.world, reflect(-v, n), 0.16);
    let mask = textureSample(orm_texture, texture_sampler, in.uv).rgb;
    let shell = material.lamp.surface == 4u;
    let base = select(texel.rgb * material.base.rgb, shell_color(texel.rgb, mask, in.tint), shell);
    var reflected = base * (0.26 + 0.53 * max(0., dot(n, frame.to_sun.xyz))) + probe * 0.065;
    if (material.lamp.surface == 1u) {
        let light = lamp_light(in.local, texel.rgb, in.lamps, 0.018);
        reflected += light.rgb * 0.48;
    } else if (shell) {
        reflected += shell_light(in.local, texel.rgb, mask.b, in.lamps).rgb * 0.48;
    }
    let fade = 1. - smoothstep(0., 1.15, in.world.y);
    let strength = 0.37 * fade * fade * (1. - smoothstep(0.18, 0.75, -v.y));
    return vec4f(reflected * strength, strength);
}

// Background: a full-screen triangle at the far plane, drawn after opaque
// geometry so depth rejection skips it under the road and the cars.
struct SkyOut {
    @builtin(position) clip: vec4f,
    @location(0) ndc: vec2f,
}

@vertex
fn vs_sky(@builtin(vertex_index) i: u32) -> SkyOut {
    let uv = vec2f(f32((i << 1u) & 2u), f32(i & 2u));
    let ndc = uv * 2.0 - 1.0;
    return SkyOut(vec4f(ndc, 1.0, 1.0), ndc);
}

@fragment
fn fs_resolve(in: SkyOut) -> @location(0) vec4f {
    let uv = in.ndc * vec2f(0.5, -0.5) + 0.5;
    return textureSample(base_texture, texture_sampler, uv);
}

// The built-in sky is a smooth gradient. Interpolate its display
// colours on a grid instead of unprojecting, normalizing, tone mapping
// and encoding each pixel of the background.
struct Gradient {
    @builtin(position) clip: vec4f,
    @location(0) color: vec3f,
}

// Two vertices per column. The strip keeps the same diagonal in
// each cell while reusing the shading along the shared edge.
fn grid_position(i: u32, row: u32, grid: vec2u) -> vec2f {
    let xy = vec2u(i >> 1u, row + (i & 1u));
    return vec2f(xy) * 2. / vec2f(grid) - 1.;
}

struct StudioOut {
    @builtin(position) clip: vec4f,
    @location(0) floor_rgb: vec3f,
    @location(1) uv: vec2f,
}

@vertex
fn vs_studio(@builtin(vertex_index) i: u32, @builtin(instance_index) row: u32) -> StudioOut {
    let ndc = grid_position(i, row, vec2u(64, 80));
    return StudioOut(vec4f(ndc, 1., 1.), studio_floor(ndc), ndc * vec2f(0.5, -0.5) + 0.5);
}

// Bilinear taps on a reduced-resolution, premultiplied image spread the
// light vertically. Clamp at the panel edge to avoid wrapping the floor.
@fragment
fn fs_studio(in: StudioOut) -> @location(0) vec4f {
    let step = 1. / vec2f(textureDimensions(base_texture));
    let uv = clamp(in.uv, 2. * step, 1. - 2. * step);
    let a = vec2f(0.76, 1.2) * step;
    let b = vec2f(-a.x, a.y);
    let mirror = textureSample(base_texture, texture_sampler, uv) * 0.28 +
        0.18 * (textureSample(base_texture, texture_sampler, uv + a) +
                textureSample(base_texture, texture_sampler, uv - a) +
                textureSample(base_texture, texture_sampler, uv + b) +
                textureSample(base_texture, texture_sampler, uv - b));
    return vec4f(finish(in.floor_rgb * (1. - mirror.a) + mirror.rgb), 1.);
}

@vertex
fn vs_gradient(@builtin(vertex_index) i: u32, @builtin(instance_index) row: u32) -> Gradient {
    let clip = vec4f(grid_position(i, row, vec2u(24, 32)), 1., 1.);
    let far = frame.inv_view_proj * clip;
    let dir = normalize(far.xyz / far.w - frame.camera.xyz);
    // Meet the ground haze below the vanishing point. A hard change
    // from pale blue to grey here looks like a wall across the road.
    if (recorded_light()) {
        return Gradient(clip, finish(heavens(dir)));
    }
    if (live_view()) {
        return Gradient(clip, finish(atmosphere(dir)));
    }
    return Gradient(clip, finish(mix(frame.fog.rgb, sky_color(dir), smoothstep(0., 0.13, dir.y))));
}

// The recorded sky without its small lights: a deep zenith, a band of
// horizon colour and the glow over the sun, dawn and dusk alike.
fn heavens(dir: vec3f) -> vec3f {
    let up = max(dir.y, 0.);
    let t = 0.5 + 0.5 * dot(dir, frame.solar.xyz);
    let t4 = t * t * t * t;
    let flat = 0.5 + 0.5 * dot(normalize(dir.xz + vec2f(1e-5)), normalize(frame.solar.xz + vec2f(1e-5)));
    let band = exp2(-up * mix(5.2, 3.4, flat * flat));
    var sky = mix(frame.zenith.rgb, frame.horizon.rgb, band);
    sky += frame.glow.rgb * (0.10 * t + t4 * t4 * (0.30 + 0.55 * t4 * t4) + 0.42 * flat * flat * flat * exp2(-up * 11.));
    sky += city_glow(dir);
    return mix(air_toward(dir), sky, smoothstep(0., 0.085, dir.y));
}

@fragment
fn fs_gradient(in: Gradient) -> @location(0) vec4f {
    return vec4f(in.color, 1.);
}

struct FpsOut {
    @builtin(position) clip: vec4f,
    @location(0) pos: vec2f,
    @location(1) @interpolate(flat) rate: u32,
}

@vertex fn vs_fps(@builtin(vertex_index) i: u32) -> FpsOut {
    let corner = array<u32, 6>(0u, 1u, 2u, 2u, 1u, 3u)[i % 6u];
    let uv = vec2f(f32(corner & 1u), f32(corner >> 1u));
    return FpsOut(vec4f(uv * 2. - 1., 0., 1.), vec2f(uv.x, 1. - uv.y) * vec2f(32., 11.), i / 6u);
}

// Rounded numerals share their outlines with the speed signs. Resolve
// the stroke at screen resolution, including during a scale change.
@group(0) @binding(3) var meter_glyphs: texture_2d<f32>;
@group(0) @binding(4) var meter_filter: sampler;
@fragment fn fs_fps(in: FpsOut) -> @location(0) vec4f {
    let p = in.pos;
    let px = max(fwidth(p.y), 0.1);
    let q = abs(p - vec2f(16., 5.5)) - vec2f(13.7, 3.2);
    let edge = length(max(q, vec2f(0.))) - 2.3;
    let shape = 1. - smoothstep(-0.55 * px, 0.55 * px, edge);
    let rim = smoothstep(-1.45 * px, -0.3 * px, edge);
    let bg = vec4f(vec3f(0.04, 0.072, 0.12) + 0.18 * rim, 0.77);

    let label = p.x >= 15.5;
    let step_x = select(5.6, 4.25, label);
    let col = (p.x - select(3.2, 16.0, label)) / step_x;
    let number = select(in.rate / 10u, in.rate % 10u, col >= 1.);
    let glyph = select(number, 10u + u32(max(0., col)), label);
    let cell = vec2f(fract(col), 0.5 + (p.y - 5.5) / (1.5 * step_x));
    let uv = vec2f((f32(glyph) + cell.x) / 13., cell.y);
    let distance = textureSampleLevel(meter_glyphs, meter_filter, uv, 0.).r * 16.;
    let aa = px * 52. / step_x;
    let valid = col >= 0. && col < select(2., 3., label) && (label || col >= 1. || number > 0u);
    let ink = select(0., 1. - smoothstep(7. - aa, 7. + aa, distance), valid);
    let text = select(vec3f(1.), vec3f(0.79, 0.86, 0.94), label);
    return mix(bg, vec4f(text, 1.), ink) * vec4f(1., 1., 1., shape);
}
