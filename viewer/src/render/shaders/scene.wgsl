// Shared frame, light, sky and ground. The model pipeline and each scenery
// layer append their own entry points (layers/env_gpu.rs). Colours are
// linear until finish tone maps and encodes sRGB. Frame layout in uniforms.rs.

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
    compass: vec4f,  // cos/sin of the heading, seconds (in the Park studio how far the charging current has run, 0..1), ground draped (aerial)
    tint: vec4f,     // unlit palettes relative to midday, 1 without recorded light
    street: array<vec4f, 2>, // scene x,z,1 -> light field u, v; lamp power, field span
    city: vec4f,     // toward the built-up area (x, z), its size, how far inside a tunnel
    hills: array<vec4f, 2>, // scene x,z,1 -> raised ground u, v; strength, eased
    hollow: array<vec4f, 2>, // scene x,z,1 -> sunken ground u, v; strength, turned
    grade: array<vec4f, 3>, // scene x,z,1 -> height of our road u, v; strength, eased; at the car, lowest, highest
    world: array<vec4f, 9>, // the map's shadows: two matrices from the scene as it is drawn; their texels in metres, 1 with the map's lamps, exposure
    weather: vec4f,  // cloud cover, wet streets, snow on the ground, haze per metre
    fall: vec4f,     // rain, snow, metres a second into it, seconds
}

@group(0) @binding(0) var<uniform> frame: Frame;
@group(0) @binding(1) var shadow_map: texture_depth_2d;
@group(0) @binding(2) var shadow_sampler: sampler_comparison;
// 3 and 4 belong to the frame meter.
@group(0) @binding(5) var light_field: texture_2d<f32>;
@group(0) @binding(6) var light_sampler: sampler;
@group(0) @binding(7) var lift_field: texture_2d<f32>;
@group(0) @binding(8) var field_sampler: sampler;
@group(0) @binding(9) var hollow_field: texture_2d<f32>;
@group(0) @binding(10) var noise_map: texture_2d<f32>;
@group(0) @binding(11) var wrapped_field_sampler: sampler;
@group(0) @binding(12) var grade_field: texture_2d<f32>;
@group(0) @binding(13) var world_shadow: texture_depth_2d;

const PI: f32 = 3.14159265;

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

// How much of the sun is gone (`Weather::overcast`).
fn overcast() -> f32 {
    return smoothstep(0.45, 1.0, frame.weather.x);
}

// Scattered light only, no geometry beyond the observations. Keep the
// lower hemisphere at exactly the fog colour where the road mesh ends.
fn atmosphere(dir: vec3f) -> vec3f {
    let o = overcast();
    let clear = clear_atmosphere(dir);
    if (o <= 0.0) { return clear; }
    return mix(clear, mix(frame.fog.rgb, frame.zenith.rgb, smoothstep(0.0, 0.5, dir.y)), o);
}

fn clear_atmosphere(dir: vec3f) -> vec3f {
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

// REPLAY and RECORDED: render/layers/env_gpu.rs. The layers are compiled for
// one look (1 or 0), so the driver drops the other. The models ask the frame
// (-1), as Park has no recorded light.
fn recorded_light() -> bool {
    return REPLAY && select(frame.solar.w > 0.5, RECORDED > 0, RECORDED >= 0);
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
    let core = x / (0.36 + 0.16 * ahead);
    let wide = x / (0.60 + 0.52 * ahead);
    let kerb = smoothstep(-0.10, 0.14, x / (ahead + 3.));
    let far = saturate(ahead / mix(58., 92., kerb));
    let near = saturate(ahead / 44.);
    return smoothstep(-0.15, 2.4, ahead)
        * (0.60 * exp2(-1.4 * core * core) * pow(saturate(1. - far), 2.2) * (1. + 1.6 * far) + 0.30 * exp2(-2. * wide * wide) * (1. - near) * (1. - near));
}

// One lamp's high beam: wider, taller, and reaching far past the low-beam cutoff.
fn high_beam(x: f32, ahead: f32) -> f32 {
    let core = x / (0.65 + 0.24 * ahead);
    let wide = x / (1.10 + 0.58 * ahead);
    let far = saturate(ahead / 175.);
    let mid = saturate(ahead / 85.);
    return smoothstep(-0.15, 3.0, ahead)
        * (0.95 * exp2(-1.2 * core * core) * pow(saturate(1. - far), 1.8) * (1. + 1.4 * far)
         + 0.35 * exp2(-1.8 * wide * wide) * (1. - mid) * (1. - mid));
}

// One front fog lamp: low, short, and extra wide across both shoulders.
fn front_fog_beam(x: f32, ahead: f32) -> f32 {
    let wide = x / (1.25 + 0.85 * ahead);
    let reach = smoothstep(-0.15, 1.4, ahead) * pow(saturate(1. - ahead / 26.), 1.9);
    return 0.55 * exp2(-1.6 * wide * wide) * reach;
}

// The recording car's headlights, fog lamps, brake and reverse lights.
fn own_lamps(world: vec3f, n: vec3f) -> vec3f {
    let power = frame.glow.w;
    if (power <= 0. || abs(world.x) > 48.) {
        return vec3f(0.);
    }
    let bits = u32(round(frame.beam.z));
    let drl = (bits & 0x01u) != 0u;
    let tail = (bits & 0x02u) != 0u;
    let low = (bits & 0x04u) != 0u;
    let high = (bits & 0x08u) != 0u;
    let front_fog = (bits & 0x10u) != 0u;
    let rear_fog = (bits & 0x20u) != 0u;
    let rev = (bits & 0x40u) != 0u;
    let braking = frame.beam.w > 0.5;
    let ahead = frame.beam.x - world.z;
    if (ahead > -0.15 && ahead < 175.) {
        let ray = normalize(vec3f(-world.x, 0.66 - world.y, ahead + 0.5));
        let facing = 0.70 * max(n.y, 0.) + 0.80 * max(dot(n, ray), 0.);
        var front = vec3f(0.);
        if (low && ahead < 92.) {
            let beam = low_beam(world.x - 0.66, ahead) + low_beam(world.x + 0.66, ahead);
            let cut = 0.72 + 0.022 * ahead * smoothstep(-0.05, 0.12, world.x / (ahead + 3.));
            let below = 1. - 0.93 * smoothstep(cut - 0.15, cut + 0.75, world.y);
            front += vec3f(2.45, 2.42, 2.36) * (beam * below * facing);
        }
        if (high) {
            let beam = high_beam(world.x - 0.60, ahead) + high_beam(world.x + 0.60, ahead);
            let below = 1. - 0.35 * smoothstep(3.5, 9.0, world.y);
            front += vec3f(2.75, 2.78, 2.82) * (beam * below * facing);
        }
        if (front_fog && ahead < 26.) {
            let beam = front_fog_beam(world.x - 0.68, ahead) + front_fog_beam(world.x + 0.68, ahead);
            let below = 1. - 0.94 * smoothstep(0.45, 0.90, world.y);
            front += vec3f(2.25, 2.16, 1.98) * (beam * below * facing);
        }
        if (!low && !high && !front_fog && (drl || tail) && ahead < 10.) {
            let x = world.x / (1.2 + 0.45 * max(ahead, 0.));
            let near = smoothstep(-0.15, 0.8, ahead) * pow(saturate(1. - ahead / 10.), 2.);
            front += vec3f(0.28, 0.32, 0.38) * (exp2(-x * x) * near * facing);
        }
        // Pale paving and façades roll off instead of clipping.
        return front * power / (vec3f(1.) + 0.28 * front);
    }
    // Brake, rear fog and reverse lights behind the bumper.
    let behind = world.z - frame.beam.y;
    if (behind > -0.4 && behind < 10. && abs(world.x) < 5.5) {
        let facing = 0.5 * max(n.y, 0.) + 0.7 * max(-n.z, 0.);
        var back = vec3f(0.);
        if (braking && behind < 5. && abs(world.x) < 3.4) {
            let x = max(abs(world.x) - 0.6, 0.) / (0.5 + 0.28 * max(behind, 0.));
            let reach = smoothstep(-0.4, 0.5, behind) * (1. - smoothstep(0.3, 5., behind));
            back += vec3f(1.15, 0.03, 0.012) * (0.62 * reach * facing * exp2(-x * x * 1.6));
        }
        if (rear_fog && behind < 9.5) {
            let x = max(abs(world.x) - 0.5, 0.) / (0.65 + 0.32 * max(behind, 0.));
            let reach = smoothstep(-0.4, 0.5, behind) * (1. - smoothstep(0.6, 9.5, behind));
            back += vec3f(1.65, 0.024, 0.010) * (0.85 * reach * facing * exp2(-x * x * 1.4));
        }
        if (rev && behind < 8.5) {
            let x = max(abs(world.x) - 0.55, 0.) / (0.7 + 0.35 * max(behind, 0.));
            let reach = smoothstep(-0.4, 0.5, behind) * (1. - smoothstep(0.5, 8.5, behind));
            back += vec3f(1.35, 1.38, 1.42) * (0.70 * reach * facing * exp2(-x * x * 1.3));
        }
        return back * power;
    }
    return vec3f(0.);
}

// LED street light, a warm white, to old sodium.
fn street_colour(amber: f32) -> vec3f {
    return mix(vec3f(1., 0.86, 0.69), vec3f(1., 0.52, 0.16), amber);
}

// The scene is flat along our road: light, shade and everything that compares
// places can count on it. Its slope comes in here, on the way to the screen,
// so whatever stands or lies there rises and falls with it (render/lift.rs).
// Upright things stay upright. Vertex stage only.
fn project(world: vec3f) -> vec4f {
    return on_screen(vec3f(world.x, world.y + grade_at(world.xz), world.z));
}

fn on_screen(at: vec3f) -> vec4f {
    return frame.view_proj * vec4f(at, 1.);
}

// The same pixel, as deep as if it lay `down` metres lower. The surfaces of
// the ground follow a slope with meshes of their own, each a little off: this
// keeps their order, and whatever lies on them in sight.
fn project_below(world: vec3f, down: f32) -> vec4f {
    let at = vec3f(world.x, world.y + grade_at(world.xz), world.z);
    return on_screen(at + (at - frame.camera.xyz) * (down / max(frame.camera.y, 1.)));
}
const PAINT_ABOVE: f32 = -0.06; // straight strokes on a crest
const GROUND_BELOW: f32 = 0.07; // aerial.wgsl, below the paint and wear
const FLOOR_BELOW: f32 = 0.14; // road.wgsl
const VALLEY_BELOW: f32 = 0.5; // valley.wgsl, the coarsest

// In the shade of the map's houses and trees (render/world.rs), 1 in the sun.
fn world_sun(world: vec3f, normal: vec3f) -> f32 {
    if (frame.world[8].x <= 0.) {
        return 1.;
    }
    let at = vec4f(world.x, world.y + grade_at(world.xz), world.z, 1.);
    let near = mat4x4f(frame.world[0], frame.world[1], frame.world[2], frame.world[3]) * (at + vec4f(normal * frame.world[8].x * 1.6, 0.));
    if (near.x > 0.004 && near.x < 0.496 && near.y > 0.004 && near.y < 0.996) {
        return world_penumbra(near.xyz);
    }
    let far = mat4x4f(frame.world[4], frame.world[5], frame.world[6], frame.world[7]) * (at + vec4f(normal * frame.world[8].y * 1.6, 0.));
    if (far.x < 0.504 || far.x > 0.996 || far.y < 0.004 || far.y > 0.996) {
        return 1.;
    }
    return world_penumbra(far.xyz);
}

fn world_penumbra(q: vec3f) -> f32 {
    let e = vec2f(0.5, 1.) / f32(textureDimensions(world_shadow).y);
    var light = 0.;
    light += textureSampleCompareLevel(world_shadow, shadow_sampler, q.xy + e * vec2f(0.5, -1.4), q.z);
    light += textureSampleCompareLevel(world_shadow, shadow_sampler, q.xy + e * vec2f(1.4, 0.5), q.z);
    light += textureSampleCompareLevel(world_shadow, shadow_sampler, q.xy + e * vec2f(-0.5, 1.4), q.z);
    light += textureSampleCompareLevel(world_shadow, shadow_sampler, q.xy + e * vec2f(-1.4, -0.5), q.z);
    return light * 0.25;
}

// Metres our road lies higher there than at the car.
fn grade_at(p: vec2f) -> f32 {
    if (frame.grade[0].w <= 0.) {
        // Flat, or for the cached body the slope below the car.
        return dot(p, frame.grade[2].yz);
    }
    let at = vec3f(p, 1.);
    let uv = vec2f(dot(at, frame.grade[0].xyz), dot(at, frame.grade[1].xyz));
    let field = textureSampleLevel(grade_field, field_sampler, uv, 0.).xy;
    return (mix(field.x, field.y, frame.grade[1].w) - frame.grade[2].x) * frame.grade[0].w;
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
    let field = textureSampleLevel(hollow_field, field_sampler, uv, 0.).xy;
    return mix(field.x, field.y, frame.hollow[1].w) * frame.hollow[0].w;
}

// Match Renderer::hill_at. Orbiting the camera must not change the
// terrain, parked cars, foundations or their shadows. Reserve only the
// body of the car while a new driven strip is being incorporated.
fn hill_at(p: vec2f) -> f32 {
    if (frame.hills[0].w <= 0.) {
        return 0.;
    }
    let at = vec3f(p, 1.);
    let uv = vec2f(dot(at, frame.hills[0].xyz), dot(at, frame.hills[1].xyz));
    let field = textureSampleLevel(lift_field, field_sampler, uv, 0.).xy;
    let outside = max(abs(p - vec2f(0., -1.35)) - vec2f(1.2, 2.6), vec2f(0.));
    let clear = 1.25 * length(outside);
    return min(mix(field.x, field.y, frame.hills[1].w) * frame.hills[0].w, clear);
}

// Street lamps after dark, baked around the car (render/layers/lamps.rs):
// strength, amber share and the mean direction toward them. The map's own
// (render/world.rs) are all the same white, with their height for the amber.
fn street_lamps(world: vec3f, n: vec3f) -> vec3f {
    let power = frame.street[0].w;
    let r = length(world.xz);
    if (power <= 0. || r > 160.) {
        return vec3f(0.);
    }
    let p = vec3f(world.xz, 1.);
    let uv = vec2f(dot(p, frame.street[0].xyz), dot(p, frame.street[1].xyz));
    // The map stacks street and tunnel light vertically in one texture.
    // Transform the sample only. The two direction vectors stay unit scale.
    let field = select(uv, vec2f(uv.x, 0.5 * (uv.y + frame.world[8].z - 1.)), frame.world[8].z > 0.);
    let t = textureSampleLevel(light_field, light_sampler, field, 0.);
    let toward = (t.ba * 2. - 1.) * frame.street[1].w;
    let side = vec2f(frame.street[0].x * toward.x + frame.street[1].x * toward.y, frame.street[0].y * toward.x + frame.street[1].y * toward.y);
    let facing = 0.80 * max(n.y, 0.) + 0.95 * max(dot(n.xz, side), 0.) + 0.06;
    let below = 1. - 0.92 * smoothstep(4., 9.5, world.y);
    return street_colour(select(t.g, 0., frame.world[8].z > 0.)) * (select(1.7 * t.r, 2.3 * t.r / (1. + 0.8 * t.r), frame.world[8].z > 0.) * power * facing * below * (1. - smoothstep(115., 160., r)));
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

// Film for the recorded light. The toe scales by luminance: subtracting it
// from each channel, as below, turns grey shade blue. The shoulder starts
// early enough to keep sunlit plaster apart from white. After dark the lamps
// need the longer straight part.
fn film(color: vec3f) -> vec3f {
    let night = frame.scenery.w;
    let y = max(dot(color, vec3f(0.2126, 0.7152, 0.0722)), 0.0);
    return shoulder(color * (1.0 - mix(0.022, 0.009, night) / (y + 0.05)), mix(0.55, 0.76, night));
}

// Khronos PBR Neutral (three.js NeutralToneMapping).
fn neutral(color: vec3f) -> vec3f {
    let x = min(color.r, min(color.g, color.b));
    let offset = select(0.04, x - 6.25 * x * x, x < 0.08);
    // Preserve dark finishes and low-contrast glass against the night
    // ground while retaining the highlight roll-off on bright lamps.
    return shoulder(color - offset * select(1.0, 0.22, frame.zenith.w > 0.5), 0.76);
}

// Rolls the strongest channel off from `start` toward 1, and to white far
// beyond it.
fn shoulder(c: vec3f, start: f32) -> vec3f {
    let peak = max(c.r, max(c.g, c.b));
    if (peak < start) {
        return c;
    }
    let d = 1.0 - start;
    let new_peak = 1.0 - d * d / (peak + d - start);
    let g = 1.0 - 1.0 / (0.15 * (peak - new_peak) + 1.0);
    return mix(c * (new_peak / peak), vec3f(new_peak), g);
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
    return select(1.055 * pow(max(c, vec3f(0.0)), vec3f(1.0 / 2.4)) - 0.055, c * 12.92, c <= vec3f(0.0031308));
}

// A low winter sun leaves the streets in shade: open up. A high one would
// bleach paving and plaster.
fn exposure() -> f32 {
    return mix(mix(1.95, 1.65, smoothstep(0.25, 0.65, frame.to_sun.y)), 1., frame.scenery.w);
}

// Tone mapping (Full) or clamping (Fast), then the output encoding.
fn finish(color: vec3f) -> vec3f {
    var c = min(color, vec3f(1.0));
    if (frame.to_sun.w > 0.5) {
        if (recorded_light()) {
            c = film(color * exposure() * max(frame.world[8].w, 1.));
        } else {
            c = neutral(color * max(frame.world[8].w, 1.));
        }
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

// The baked noise (render/noise.rs) at `p`, whose whole numbers are its
// texels. One read, blended smoothly between them.
fn noise_at(p: vec2f) -> vec4f {
    let i = floor(p);
    let f = p - i;
    // Wrapped before the division: ground coordinates run to kilometres.
    let uv = (i - 256.0 * floor(i / 256.0) + f * f * (3.0 - 2.0 * f) + 0.5) / 256.0;
    return textureSampleLevel(noise_map, wrapped_field_sampler, uv, 0.0);
}

fn cloud_noise(p: vec2f) -> f32 {
    return noise_at(p).r;
}

// Two octaves in one read: `cloud_noise` at `p` and, unrelated, at `3 p`.
// They repeat every 32.
fn noise_octaves(p: vec2f) -> vec2f {
    let t = (p - 32.0 * floor(p / 32.0)) * 8.0;
    let i = floor(t);
    let f = t - i;
    return textureSampleLevel(noise_map, wrapped_field_sampler, (i + f * f * (3.0 - 2.0 * f) + 0.5) / 256.0, 0.0).ba;
}

// The same in three dimensions, for grain on faces of any direction. Green
// is the layer after red's.
fn solid_noise(p: vec3f) -> f32 {
    let layer = floor(p.z);
    let f = p.z - layer;
    let t = noise_at(p.xy + layer * vec2f(37.0, 17.0)).rg;
    return mix(t.x, t.y, f * f * (3.0 - 2.0 * f));
}

// How much snow lies on a surface that faces `n`, 0 to 1. A thin cover has
// holes.
fn snow_on(world: vec3f, n: vec3f) -> f32 {
    let cover = frame.weather.z;
    if (cover <= 0.0 || n.y < 0.3) {
        return 0.0;
    }
    let lumps = dot(noise_octaves(ground_enu(world.xz) * 0.7), vec2f(0.65, 0.35));
    return smoothstep(0.3, 0.7, n.y) * smoothstep(0.75 - cover, 1.1 - cover, lumps);
}

const SNOW: vec3f = vec3f(0.74, 0.77, 0.81);

// A surface in the weather. Snow `stays` less where it is cleared.
fn weathered(albedo: vec3f, n: vec3f, world: vec3f, stays: f32) -> vec3f {
    let damp = albedo * (1.0 - 0.38 * frame.weather.y * saturate(n.y));
    return mix(damp, SNOW, stays * snow_on(world, n));
}

// What a wet street mirrors, to add to its own light: a film all over and
// puddles in its hollows, seen at a flat angle.
fn wet_sheen(world: vec3f, n: vec3f) -> vec3f {
    let wet = frame.weather.y;
    if (wet <= 0.0) {
        return vec3f(0.0);
    }
    let hollows = dot(noise_octaves(ground_enu(world.xz) * vec2f(0.21, 0.27)), vec2f(0.7, 0.3));
    let puddle = wet * smoothstep(0.60 - 0.06 * wet, 0.70, hollows);
    let to_eye = normalize(frame.camera.xyz - world);
    let level = normalize(mix(n, vec3f(0.0, 1.0, 0.0), 0.7 + 0.3 * puddle));
    let mirrored = reflect(-to_eye, level);
    let sky = sky_color(normalize(vec3f(mirrored.x, abs(mirrored.y), mirrored.z)));
    return sky * ((0.02 + 0.98 * schlick(saturate(dot(level, to_eye)))) * wet * mix(0.5, 1.0, puddle));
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
    let field = dot(noise_octaves(p), vec2f(0.62, 0.38));
    return smoothstep(0.5, 0.58, field) * strength;
}

// 0 = shadowed, 1 = lit.
fn sun_visibility(world: vec3f, normal: vec3f) -> f32 {
    if (frame.camera.w < 0.5) {
        return world_sun(world, normal);
    }
    return sun_shadow(world, normal) * world_sun(world, normal) * (1.0 - cloud_cover(world));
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
    return mix(penumbra(uv, z), 1.0, far);
}

// Average a 3 × 3 window, interpolated between texel centres. Every window
// covers the whole pattern in fs_fading_shadow, even as the camera moves.
// On each axis fold [1-t, 1, 1, t] into two bilinear taps of weights a,b.
fn penumbra(uv: vec2f, z: f32) -> f32 {
    let t = fract(uv / frame.sun.w - 0.5);
    let a = 2. - t;
    let b = 1. + t;
    let lo = uv + (1. / a - 1. - t) * frame.sun.w;
    let hi = uv + (t / b + 1. - t) * frame.sun.w;
    return (a.x * a.y * textureSampleCompareLevel(shadow_map, shadow_sampler, lo, z)
        + a.x * b.y * textureSampleCompareLevel(shadow_map, shadow_sampler, vec2f(lo.x, hi.y), z)
        + b.x * a.y * textureSampleCompareLevel(shadow_map, shadow_sampler, vec2f(hi.x, lo.y), z)
        + b.x * b.y * textureSampleCompareLevel(shadow_map, shadow_sampler, hi, z)) / 9.;
}

// Real scenery near the car opens the `stock` haze at `r` metres
// (render/haze.rs): ~2% at 100 m, 39% at 200 m, complete by 320 m
// (HAZE_END), or 82% with the valley. Never thicker than stock.
fn scenery_haze(stock: f32, r: f32) -> f32 {
    return 1.0 - (1.0 - dry_haze(stock, r)) * exp(-r * frame.weather.w);
}

fn dry_haze(stock: f32, r: f32) -> f32 {
    if (recorded_light() || frame.scenery.y > 0.5) {
        // Clear air: 1% at 100 m, 13% at 150 m, 45% at 200 m, complete by
        // 290 m on the ground. Night air is thicker.
        let dark = select(select(0.0, 1.0, frame.zenith.w == 1.0), frame.scenery.w, recorded_light());
        return pow(smoothstep(30.0, 290.0, r), mix(2.5, 1.25, dark));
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

// The ground ends sooner than the skyline. Keep footings and trunks in
// street haze, then clear it over the first two floors above local ground.
// The upper haze reaches its limit near 500 m, inside the last buildings.
fn skyline_haze(world: vec3f, height: f32) -> f32 {
    let mist = haze(world);
    if (!recorded_light() || frame.scenery.y < 0.5 || frame.to_sun.w < 0.5) {
        return mist;
    }
    let clear = scenery_haze(1.0, length(world.xz) * 0.58);
    let high = smoothstep(0.0, 6.0, height) * (1.0 - frame.ground.w);
    return mix(mist, clear, high * (1.0 - 0.65 * frame.scenery.w));
}

// Schlick's (1 - cosine)⁵. The cosine of two unit vectors can round to more
// than 1, and `pow` of a negative number is NaN: a stray pixel for the bloom.
fn schlick(cosine: f32) -> f32 {
    let x = saturate(1.0 - cosine);
    return x * x * x * x * x;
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

// Depth-only pass for models, buildings, bridges and other solid casters.
@fragment
fn fs_shadow() {}

// Changing a caster's height would sweep a hard shadow up nearby walls.
// Keep its silhouette in place and change the share of covered depth
// texels. Front and back faces agree, and the penumbra filters the pattern.
struct Caster {
    @builtin(position) clip: vec4f,
    @location(0) @interpolate(flat) coverage: f32,
}

fn caster(world: vec3f, coverage: f32) -> Caster {
    return Caster(frame.shadow * vec4f(world, 1.), coverage);
}

@fragment
fn fs_fading_shadow(in: Caster) {
    if (in.coverage < 1.) {
        let cell = floor(in.clip.xy) % vec2f(3.);
        let rank = 3. * ((cell.x + cell.y) % 3.) + cell.x;
        if (rank + 0.5 > 9. * in.coverage) { discard; }
    }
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
