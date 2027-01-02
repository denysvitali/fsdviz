// Model, studio and background passes, appended to scene.wgsl. The sun
// casts one shadow map. Lit surfaces combine GGX with sky reflections
// and a clear coat for paint. Layouts in uniforms.rs and material.rs.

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

@group(1) @binding(0) var<uniform> material: Material;
@group(1) @binding(1) var base_texture: texture_2d<f32>;
@group(1) @binding(2) var orm_texture: texture_2d<f32>;
@group(1) @binding(3) var texture_sampler: sampler;

struct Instance {
    model: mat4x4f,
    tint: vec4f,
    lamps: u32, // four bytes, 0..1 each
    joints_after: u32, // of the same copy
    reach: vec2f, // of a footprint, zero for the quad's own
}

// The copies of a model (render/model.rs). Bindings 0 and 1 are aerial.wgsl's.
@group(2) @binding(2) var<uniform> instances: array<Instance, 160>;

// The instance of a vertex: the joint that `position.w` names, of this copy.
fn own(copy: u32, position: vec4f) -> u32 {
    return copy * (instances[0].joints_after + 1u) + u32(position.w);
}

fn instance_lamps(i: u32) -> vec4f {
    let lamps = instances[i].lamps;
    return vec4f((vec4u(lamps) >> vec4u(0u, 8u, 16u, 24u)) & vec4u(255u)) / 255.;
}

struct VertexIn {
    @location(0) position: vec4f, // the joint in w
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
    @location(6) ray: vec3f, // from the eye, in model space
    @location(7) wheel_height: f32,
}

@vertex
fn vs_main(v: VertexIn) -> VertexOut {
    return model_vertex(v);
}

fn model_vertex(v: VertexIn) -> VertexOut {
    let i = own(v.instance, v.position);
    let model = instances[i].model;
    let world = model * vec4f(v.position.xyz, 1.0);
    // Inverse transpose of rotation × scale without an inverse: divide by
    // the squared column lengths (instances never shear).
    let inv_scale2 = vec3f(1.0 / dot(model[0].xyz, model[0].xyz), 1.0 / dot(model[1].xyz, model[1].xyz), 1.0 / dot(model[2].xyz, model[2].xyz));
    let normal = mat3x3f(model[0].xyz, model[1].xyz, model[2].xyz) * (v.normal.xyz * inv_scale2);
    var out: VertexOut;
    out.clip = project(world.xyz);
    out.world = world.xyz;
    out.normal = normal;
    out.uv = v.uv;
    out.tint = instances[i].tint;
    out.local = v.position.xyz;
    out.lamps = instance_lamps(i);
    out.wheel_height = -1.;
    if (REPLAY) {
        let ray = world.xyz - frame.camera.xyz;
        out.ray = vec3f(dot(ray, model[0].xyz), dot(ray, model[1].xyz), dot(ray, model[2].xyz)) * inv_scale2;
        // Axles, wheels and brakes precede the steering column (wheels.rs).
        // Measure from this car's floor, after the wheel has turned. A
        // parked van can stand a metre higher than the recording car.
        if (v.position.w > 0. && v.position.w < 7.) {
            let root = instances[i - u32(v.position.w)].model;
            let up = root[1].xyz;
            out.wheel_height = max(0., dot(world.xyz - root[3].xyz, up) / max(1e-5, dot(up, up)));
        }
    }
    return out;
}

// A tint of zero selects the material. Any other alpha is the opacity of a
// copy on its way in or out (Instance::faded).
fn presence(tint: vec4f) -> f32 {
    return select(1., tint.a, tint.a > 0.);
}

// Intersect reflected rays with finite studio panels. The highlight moves
// along a flat door too, not just where the body normal changes.
fn softbox(uv: vec2f, blur: f32) -> f32 {
    let d = dot(uv * uv, uv * uv);
    return 1. / (1. + d * (1. + d)) / (1. + 6. * blur);
}

// Directional sky visibility from high returns around the car. The
// blocked fractions are right, back, left, front in car coordinates.
fn studio_blocked(dir: vec3f) -> f32 {
    let w = max(vec4f(dir.xz, -dir.xz), vec4f(0.));
    return dot(w * w, frame.street[0]);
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
    let night = frame.scenery.w;
    let cover = frame.scenery.x;
    let open = 1. - studio_blocked(r);
    let ridge = smoothstep(0.035 - blur, 0.13 + blur, r.y);
    let dome = mix(frame.horizon.rgb, frame.zenith.rgb, smoothstep(0.1, 0.85, r.y));
    let pavement = mix(vec3f(0.014, 0.02, 0.032), vec3f(0.17, 0.2, 0.24), smoothstep(0.08, 0.6, -r.y));
    let sky = dome * 0.74 + frame.sun.rgb * pow(saturate(dot(r, frame.to_sun.xyz)), 18.) * 0.68;
    let panel = mix(vec3f(0.70, 0.85, 1.), vec3f(1., 0.83, 0.65), cover);
    let fill = mix(pavement, sky, ridge * open) * (1. - 0.45 * night);
    return fill + panel * (2. + cover) * key * smoothstep(0., 0.3, r.y)
        + panel * (0.5 + open) * (side + 0.68 * shoulder)
        + vec3f(0.39, 0.43, 0.48) * card
        + vec3f(1.4, 1.13, 0.86) * rim * smoothstep(0., 0.3, r.z);
}

// A defocused horizon behind the plinth. Only the lighting and occlusion
// come from the car. No inferred structures in the parking-assist view.
fn studio_horizon(dir: vec3f) -> vec3f {
    let night = frame.scenery.w;
    let low = 1. - smoothstep(0.24, 0.52, frame.to_sun.y);
    let warm = mix(vec3f(1., 0.72, 0.48), vec3f(1., 0.29, 0.09), low);
    let glow = pow(saturate(dot(dir, frame.to_sun.xyz)), 6.) * (0.18 + 0.57 * low);
    let mist = mix(frame.horizon.rgb * 1.5, vec3f(1.75, 0.68, 0.32), low);
    let sky = mix(mist, frame.zenith.rgb, smoothstep(0.035, 0.26, dir.y));
    let h = dir.y + 0.04;
    let a = atan2(dir.x, dir.z + 1e-6);
    let hills = 0.026 * sin(13. * a) + 0.011 * cos(31. * a) + 0.005 * sin(103. * a);
    let far = smoothstep(0.057, 0.084, h - hills);
    let mid = smoothstep(0.029, 0.053, h + 0.52 * hills - 0.004 * cos(139. * a));
    let near = smoothstep(-0.002, 0.022, h + 0.013 * sin(33. * a) + 0.009 * cos(21. * a));
    let ridge = mix(vec3f(0.025, 0.054, 0.076), vec3f(0.062, 0.106, 0.18) + mist * 0.09, near);
    let alps = mix(ridge, vec3f(0.14, 0.22, 0.32) + mist * 0.22, mid);
    let landscape = mix(alps, sky, far) + warm * (glow + 0.09 * low);
    let blue = mix(vec3f(0.006, 0.012, 0.034), vec3f(0.058, 0.12, 0.23), exp(-17. * abs(h - 0.024)));
    let outside = mix(landscape, blue * (0.21 + 0.27 * near + 0.52 * mid), night);
    // Broad bays of light on the sheltered side. The view and the
    // reflections turn together as the camera orbits.
    let bay = 0.5 + 0.5 * cos(30. * a);
    let light = exp(-12. * abs(h - 0.065)) * bay;
    let wall = smoothstep(0., 0.17, bay) * smoothstep(-0.05, 0.01, h);
    let strip = smoothstep(0.65, 0.75, bay) * exp(-125. * abs(h - 0.16));
    let inside = vec3f(0.012, 0.02, 0.035) + vec3f(0.054, 0.072, 0.088) * wall
        + vec3f(0.83, 0.58, 0.33) * (light * 0.21 + strip);
    return mix(outside, inside, max(studio_blocked(dir), frame.scenery.x) * 0.96);
}

fn footprint_distance(p: vec2f) -> f32 {
    let d = abs(p) - vec2f(0.61, 1.76);
    return length(max(d, vec2f(0.))) + min(max(d.x, d.y), 0.);
}

// RGB is the floor lighting. W admits the surroundings outside the
// contact patch, with a softer transition on the pavement near the car.
fn studio_floor(ndc: vec2f, dir: vec3f) -> vec4f {
    let depth = frame.camera.y / max(0.001, -dir.y);
    let p = frame.camera.xz + dir.xz * depth - vec2f(0., frame.clouds.x);
    let night = frame.scenery.w;
    let pool = p * vec2f(0.21, 0.16);
    let key = frame.to_sun.xyz;
    let offset = key.xz / max(key.y, 0.36);
    // Penumbra widens away from the car. A second, smaller lobe puts
    // the roof shadow behind the body at low sun angles.
    let body = footprint_distance(p + 0.48 * offset);
    let roof = footprint_distance((p + 1.2 * offset) * vec2f(1.16, 1.49));
    let sunlit = smoothstep(-0.24, 0.86, min(body, roof));
    let contact = 0.045 + 0.955 * smoothstep(0.02, 0.85, footprint_distance(p));
    let fill = mix(vec3f(0.093, 0.124, 0.165), vec3f(0.014, 0.025, 0.049), night);
    let floor_rgb = (fill + frame.sun.rgb * 0.078 * sunlit * (1. - 0.75 * night))
        * (0.60 + 0.67 * exp(-dot(pool, pool))) * (1. - 0.43 * studio_blocked(dir));
    let bits = u32(round(frame.clouds.w));
    let explicit = (bits & 0x3fu) != 0u || frame.clouds.y == 0.;
    let drl = select(frame.clouds.y, select(0., 1., (bits & 0x01u) != 0u), explicit);
    let tail = select(frame.clouds.y, select(0., 1., (bits & 0x02u) != 0u), explicit);
    let low = select(frame.clouds.y, select(0., 1., (bits & 0x04u) != 0u), explicit);
    let high = select(0., 1., (bits & 0x08u) != 0u);
    let ffog = select(0., 1., (bits & 0x10u) != 0u);
    let rfog = select(0., 1., (bits & 0x20u) != 0u);
    let rev = select(0., 1., (bits & 0x40u) != 0u);
    let q = vec2f(abs(p.x) - 0.72, p.y);
    let front = vec2f(q.x * 1.1, (q.y + 3.6) * 0.65);
    let high_cone = vec2f(q.x * 0.75, (q.y + 5.0) * 0.36);
    let fog_cone = vec2f((abs(p.x) - 1.15) * 0.55, (q.y + 2.9) * 0.85);
    let near_front = vec2f(q.x * 1.6, (q.y + 2.55) * 1.5);
    let rear = vec2f(q.x * 1.6, (q.y - 2.65) * 1.35);
    let rear_far = vec2f(q.x * 1.1, (q.y - 3.25) * 0.85);
    let cool = vec3f(0.088, 0.128, 0.18) * low * exp(-dot(front, front))
        + vec3f(0.155, 0.215, 0.28) * high * exp(-dot(high_cone, high_cone))
        + vec3f(0.095, 0.105, 0.100) * ffog * exp(-dot(fog_cone, fog_cone))
        + vec3f(0.024, 0.036, 0.052) * max(drl, tail * 0.6) * (1. - max(low, high)) * exp(-dot(near_front, near_front));
    let red = vec3f(1., 0.035, 0.013) * (0.018 * tail + 0.14 * frame.clouds.z) * exp(-dot(rear, rear))
        + vec3f(1.25, 0.024, 0.008) * (0.16 * rfog) * exp(-dot(rear_far, rear_far))
        + vec3f(0.18, 0.19, 0.20) * rev * exp(-dot(rear_far, rear_far));
    let floor_weight = (1. - smoothstep(13., 24., length(p))) * smoothstep(0., 0.04, -dir.y);
    let falloff = 1. - 0.55 * smoothstep(0.32, 1.38, length(ndc * vec2f(0.76, 1.)));
    let ground = (floor_rgb + cool + red) * contact;
    if (frame.scenery.y > 0.5) {
        let far = smoothstep(2.3, 8.5, length(p));
        let backdrop = mix(0.32, 0.96, far) * contact * (0.25 + 0.75 * sunlit);
        return vec4f(ground * falloff, backdrop);
    }
    return vec4f(mix(studio_horizon(dir), ground, floor_weight) * falloff, 0.);
}

// A car reflects dark pavement below the skyline even when the UI
// background is white. A broad skylight rolls across shoulders, glass
// and wheel rims as the camera moves. Blur the horizon with roughness.
fn exterior_light(world: vec3f, r: vec3f, roughness: f32) -> vec3f {
    let blur = roughness * roughness;
    if (frame.zenith.w > 1.5) { return studio_light(world, r, blur); }
    let width = 0.045 + blur * 0.8;
    let asphalt = mix(vec3f(0.13, 0.14, 0.17), vec3f(0.024, 0.033, 0.048), smoothstep(-0.55, 0., r.y));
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
    let pavement = mix(vec3f(0.009, 0.014, 0.024), vec3f(0.087, 0.106, 0.137), smoothstep(0.01, 0.9, -r.y));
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
    let light = outside * select(0.85, 0.68, night) + highlights + cards;
    return mix(light, 0.55 * (frame.sky.rgb + frame.ground.rgb), blur);
}

// Light on a surface that sees half of the sky, as a radiance.
fn open_light() -> vec3f {
    return 0.5 * (frame.sky.rgb + frame.ground.rgb) + sky_average() * (0.7 * frame.sky.w);
}

// The street a recorded car stands in, as its paint sees it: road, a row of
// façades on either side, sky. Rays meet the façades where they stand, so the
// skyline slides along the doors while driving. `soft` widens every edge.
fn street_reflection(world: vec3f, r: vec3f, soft: f32) -> vec3f {
    let level = max(length(r.xz), 1e-3);
    let gap = max(11. - select(-world.x, world.x, r.x > 0.), 3.5);
    let run = min(gap * level / max(abs(r.x), 1e-3), 90.);
    let heading = r.xz / level;
    // Houses differ in height and plaster. Only the town's size is known here.
    let house = mix(cloud_noise(ground_enu(world.xz + heading * run) * 0.085), 0.5, smoothstep(0.04, 0.35, soft));
    let height = mix(4., 13., frame.city.z) * (0.65 + 0.70 * house);
    let rise = height - world.y;
    let top = rise / length(vec2f(run, rise));
    let foot = -world.y / length(vec2f(run, world.y));

    let open = open_light();
    let sun = frame.sun.rgb / PI;
    let lamps = street_colour(0.3) * frame.street[0].w;
    let t = 0.5 + 0.5 * dot(r, frame.to_sun.xyz);
    let t4 = t * t * t * t;
    var sky = mix(frame.zenith.rgb, frame.horizon.rgb, exp2(-3.6 * max(r.y, 0.)));
    sky += frame.glow.rgb * (0.10 * t + 0.45 * t4 * t4) + city_glow(r);
    if (r.y > 0.05) {
        // Thin cloud, fixed to the compass: it wanders over the glass in a turn.
        let at = r.xz / (r.y + 0.25);
        let turned = vec2f(at.x * frame.compass.y - at.y * frame.compass.x, -at.x * frame.compass.x - at.y * frame.compass.y);
        let cloud = smoothstep(0.38, 0.85, cloud_noise(turned * vec2f(1.3, 2.4) + frame.compass.z * 0.002));
        sky = mix(sky, frame.horizon.rgb + frame.sky.rgb, 0.55 * cloud * smoothstep(0.05, 0.3, r.y));
    }
    if (frame.street[0].w > 0. && r.y > 0.) {
        // The rows of street lamps, as one long soft light on either side.
        let x = (abs(world.x + r.x * (8. - world.y) / max(r.y, 0.05)) - 5.) / (1.8 + 6. * soft);
        sky += lamps * (0.55 * exp2(-x * x) * smoothstep(0.12, 0.50, r.y));
    }

    // The sun reaches the upper floors of the side that faces it.
    let storey = (world.y + r.y * run / level) / height;
    let sunlit = max(0., -dot(heading, frame.to_sun.xz)) * smoothstep(0.1, 0.8, storey);
    let plaster = mix(vec3f(0.23, 0.22, 0.21), vec3f(0.45, 0.42, 0.37), house);
    var town = plaster * (0.7 * open + 0.8 * sun * sunlit + 0.16 * lamps * (1. - smoothstep(0.2, 0.9, storey)));
    town = mix(town, frame.fog.rgb, 0.3 * run / 90.);

    // The car keeps the light off the ground beside it.
    let beside = smoothstep(0., 1.4, world.y * level / max(-r.y, 1e-3));
    let road = 0.10 * (open + 0.6 * sun * frame.to_sun.y + 0.3 * lamps) * (0.25 + 0.75 * beside);

    let edge = 0.025 + soft;
    let below = mix(road, town, smoothstep(foot - edge, foot + edge, r.y));
    return mix(below, sky, smoothstep(top - edge, top + edge, r.y));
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
fn headlight(p: vec2f, pixel: f32, glass: bool, low_beam: bool, high_beam: bool) -> vec4f {
    let lamp = material.lamp;
    let inner = lamp.projectors.xy;
    let outer = lamp.projectors.zw;
    let shape = vec2f(0.73, 1.);
    let d_in = length((p - inner) * shape);
    let d_out = length((p - outer) * shape);
    let d = min(d_in, d_out);
    var light = vec3f(0.);
    var alpha = 0.;
    var scatter = 0.;
    if (low_beam) {
        let hot = 1. - smoothstep(0.004, 0.016 + pixel, d);
        let glow = exp(-d * 48.);
        light += vec3f(0.74, 0.87, 1.) * (hot * 4.5 + glow * 1.36);
        alpha += hot * 0.85 + glow * 0.13;
        scatter += glow;
    }
    if (high_beam) {
        // High beams blaze brightest in the inner optic and spill across the lens.
        let hi_hot = 1. - smoothstep(0.005, 0.024 + pixel, d_in);
        let hi_out = 1. - smoothstep(0.004, 0.018 + pixel, d_out);
        let hi_glow = exp(-d_in * 30.) + 0.45 * exp(-d_out * 38.);
        light += vec3f(0.84, 0.93, 1.) * (hi_hot * 6.2 + hi_out * 2.4 + hi_glow * 2.0);
        alpha += hi_hot * 0.92 + hi_out * 0.55 + hi_glow * 0.18;
        scatter += hi_glow * 1.4;
    }
    // The classic lamps have a reflector under the cover. Give the
    // glass only a faint scatter, leaving reflections over the emitters.
    if (glass && lamp.design != 3u) {
        return vec4f(vec3f(0.16, 0.22, 0.29) * scatter, min(0.55, 0.19 * scatter));
    }
    return vec4f(light, min(1., alpha));
}

// Lower-bumper front fog bars on pre-refresh Model 3 and Model Y.
fn front_fog_light(p: vec3f, pixel: f32, glass: bool) -> vec4f {
    let lamp = material.lamp;
    let x = abs(p.x);
    if (lamp.design >= 2u || p.z > -1.8 || x < 0.42) {
        return vec4f(0.);
    }
    let y0 = select(0.385, 0.475, lamp.design == 1u);
    let max_y = select(0.52, 0.58, lamp.design == 1u);
    if (p.y < 0.20 || p.y > max_y) {
        return vec4f(0.);
    }
    let ends = select(vec2f(0.54, 0.74), vec2f(0.57, 0.77), lamp.design == 1u);
    let d = guide_distance(x, (p.y - y0) * 1.25, ends);
    let hot = 1. - smoothstep(0.006, 0.020 + pixel, d);
    let glow = exp(-d * 38.);
    if (glass) {
        return vec4f(vec3f(0.24, 0.23, 0.20) * glow, min(0.45, 0.24 * glow));
    }
    return vec4f(vec3f(1.0, 0.96, 0.88) * (hot * 4.2 + glow * 1.45), min(1., hot * 0.88 + glow * 0.16));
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
fn reverse_light(p: vec3f, lens: vec3f, pixel: f32, rear_fog: bool) -> vec4f {
    let lamp = material.lamp;
    let x = abs(p.x);
    if (p.z < 2.) {
        return vec4f(0.);
    }
    if (lamp.design >= 2u) {
        // |x| from, y from, |x| to, y to. Yield the inboard half when rear fog is also lit.
        var strip = select(vec4f(0.29, 0.36, 0.59, 0.42), vec4f(0.42, 0.515, 0.65, 0.565), lamp.design == 3u);
        if (rear_fog) {
            strip.x = select(0.46, 0.555, lamp.design == 3u);
        }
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

// High-intensity rear fog lamps. Highland/Juniper: inboard half of the bumper
// reflector strip. Pre-refresh 3/Y: red inner chamber on the boot-lid lens.
fn rear_fog_light(p: vec3f, pixel: f32) -> vec4f {
    let lamp = material.lamp;
    let x = abs(p.x);
    if (p.z < 2.) {
        return vec4f(0.);
    }
    if (lamp.design >= 2u) {
        let strip = select(vec4f(0.29, 0.36, 0.46, 0.42), vec4f(0.42, 0.515, 0.555, 0.565), lamp.design == 3u);
        if (x < strip.x || x > strip.z || p.y < strip.y || p.y > strip.w) {
            return vec4f(0.);
        }
        let c = 0.5 * (strip.xy + strip.zw);
        let span = max(0.5 * (strip.zw - strip.xy), vec2f(0.01));
        let q = (vec2f(x, p.y) - c) / span;
        let hot = exp(-0.8 * dot(q, q));
        return vec4f(vec3f(6.2, 0.055, 0.018) * (0.45 + 0.75 * hot), 0.95);
    }
    let y_off = select(0., 0.126, lamp.design == 1u);
    if (p.y < 0.8 + y_off || p.y > 1.06 + y_off) {
        return vec4f(0.);
    }
    let seam = lamp.rear_x.x - 0.009;
    let inside = 1. - smoothstep(-0.012 - pixel, -0.012 + pixel, tail_distance(vec2f(x, p.y)));
    let span = smoothstep(0.41, 0.425, x) * (1. - smoothstep(seam - 0.012, seam - 0.006, x));
    let q = vec2f((x - 0.5 * (0.42 + seam)) / 0.065, (p.y - (0.912 + y_off)) / 0.026);
    let hot = exp(-dot(q, q));
    if (lamp.surface == 2u) {
        return vec4f(1.25, 0.02, 0.008, 0.42) * hot * inside * span;
    }
    return vec4f(vec3f(6.2, 0.06, 0.018) * (0.25 + hot), 0.35 + 0.65 * hot) * inside * span;
}

fn lamp_light(p: vec3f, lens: vec3f, state: vec4f, pixel: f32) -> vec4f {
    let lamp = material.lamp;
    let x = abs(p.x);
    let turn = select(state.x, state.y, p.x > 0.);
    let bits = u32(round(state.w * 255.));
    let braking_bit = (bits & 0x80u) != 0u;
    // High-mounted stop lamp, on the parcel shelf or under the Y spoiler.
    if (braking_bit && lamp.surface == 1u && x < 0.23 && p.y > 1.11 && p.z > 1.4) {
        return vec4f(6., 0.12, 0.03, 1.);
    }
    // From above, the 3's lamp is a sliver behind the glass. Light the
    // glass in front of it, as the real one does.
    if (lamp.surface == 10u) {
        if (!braking_bit || p.z < 1.7) {
            return vec4f(0.);
        }
        let q = vec2f(max(x - 0.19, 0.) / 0.035, (p.y - 1.148) / 0.010);
        let glow = exp(-dot(q, q));
        return vec4f(vec3f(4.5, 0.09, 0.025) * glow, 0.8 * glow);
    }
    let explicit = (bits & 0x3fu) != 0u || state.z == 0.;
    let drl = select(state.z > 0., (bits & 0x01u) != 0u, explicit);
    let tail = select(state.z > 0., (bits & 0x02u) != 0u, explicit);
    let low_beam = select(state.z > 0., (bits & 0x04u) != 0u, explicit);
    let high_beam = (bits & 0x08u) != 0u;
    let front_fog = (bits & 0x10u) != 0u;
    let rear_fog = (bits & 0x20u) != 0u;
    let braking = braking_bit && p.z > 1.6;
    // REVERSE (0x40) in the rear byte; traffic styles stay below it.
    let reversing = (bits & 0x40u) != 0u && p.z > 1.6;
    if (turn == 0. && !drl && !tail && !low_beam && !high_beam && !front_fog && !rear_fog && !braking && !reversing) {
        return vec4f(0.);
    }
    let glass = lamp.surface == 2u;
    let bar = lamp.design == 3u;

    if (lamp.surface == 5u) {
        if ((!braking && !tail) || p.z < 2.05 || x > 0.72 || p.y < 0.95 || p.y > 1.052) {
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
        if (tail || braking) {
            running = tail_light(p, lens, pixel);
            if (braking) {
                // Boost the red lens and its cover, keeping amber cells clear.
                running += vec4f(4.2, 0.105, 0.028, 0.7) * running.a;
            }
        }
        if (rear_fog) {
            let fog_lamp = rear_fog_light(p, pixel);
            running = vec4f(running.rgb * (1. - fog_lamp.a * 0.5) + fog_lamp.rgb, min(1., running.a + fog_lamp.a));
        }
        if (reversing) {
            // The red guide crosses the reverse chamber and stays on top.
            let white = reverse_light(p, lens, pixel, rear_fog);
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
        if (low_beam || high_beam) {
            running = headlight(vec2f(x, p.y), pixel, glass, low_beam, high_beam);
        }
        if (front_fog) {
            let ff = front_fog_light(p, pixel, glass);
            running = vec4f(running.rgb + ff.rgb, min(1., running.a + ff.a));
        }
        let guide_level = select(select(0., 0.55, tail), 1., drl || low_beam || high_beam);
        if (guide_level > 0. && (!glass || bar)) {
            // Only the white guide on the signalling side yields to amber.
            let white = 1. - smoothstep(0.004, 0.014 + pixel, select(d, abs(p.y - height), bar));
            running += vec4f(0.91, 1.07, 1.42, 0.78) * (white * guide_level * (1. - flash));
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
    return mix(texel - coated + coated * paint, vec3f(0.015, 0.023, 0.033), mask.g);
}

// The colour of a lens says what it does: amber flashes, red marks the tail
// and brakes, clear is a headlight in front and a reverse/fog light behind.
fn shell_light(p: vec3f, lens: vec3f, mask: f32, state: vec4f) -> vec4f {
    let bits = u32(round(state.w * 255.));
    let ego = material.lamp.rear_y < 10.;
    let front_fog = ego && (bits & 0x10u) != 0u;
    if (front_fog && p.z < -1.9 && p.y > 0.35 && p.y < 0.46 && abs(p.x) > 0.44 && abs(p.x) < 0.78) {
        let d = guide_distance(abs(p.x), (p.y - 0.405) * 1.6, vec2f(0.51, 0.70));
        let bar = 1. - smoothstep(0.010, 0.022, d);
        let glow = exp(-d * 34.);
        if (bar > 0.001 || glow > 0.02) {
            return vec4f(vec3f(3.6, 3.45, 3.15) * (bar + 0.30 * glow), min(1., bar * 0.92 + 0.14 * glow));
        }
    }
    if (mask <= 0.35) {
        return vec4f(0.);
    }
    let brake = select(0., 1., (bits & 0x80u) != 0u);
    let reverse = (bits & 0x40u) != 0u;
    let turn = select(state.x, state.y, p.x > 0.);
    let clear = smoothstep(0.35, 0.75, lens.b / max(lens.r, 0.01));
    let amber = (1. - clear) * smoothstep(0.10, 0.22, lens.g / max(lens.r, 0.01));
    let red = 1. - clear - amber;
    let flash = vec3f(3.4, 1.05, 0.015);
    var light = amber * turn * flash;
    if (ego) {
        let explicit = (bits & 0x3fu) != 0u || state.z == 0.;
        let drl = select(state.z > 0., (bits & 0x01u) != 0u, explicit);
        let tail = select(state.z > 0., (bits & 0x02u) != 0u, explicit);
        let low_beam = select(state.z > 0., (bits & 0x04u) != 0u, explicit);
        let high_beam = (bits & 0x08u) != 0u;
        let rear_fog = (bits & 0x20u) != 0u;
        if (p.z < 0.) {
            let ax = abs(p.x);
            let eyebrow = ax < 0.48 || p.y > 0.671 + 0.065 * max(ax - 0.47, 0.);
            let guide = select(select(0., 0.55, tail), 1., drl || low_beam || high_beam);
            let proj = select(0., 1., low_beam) + select(0., 1.85, high_beam);
            let front_tint = select(vec3f(2.1, 2.5, 3.), vec3f(2.6, 2.9, 3.3), high_beam && !eyebrow);
            let side = turn * smoothstep(0.42, 0.48, ax);
            light += clear * mix(front_tint * select(proj, guide, eyebrow), flash, side);
        } else if (p.y < 0.60) {
            let ax = abs(p.x);
            let fog_zone = select(1., 1. - smoothstep(0.53, 0.545, ax), reverse);
            let rev_zone = select(1., smoothstep(0.53, 0.545, ax), rear_fog);
            if (rear_fog) {
                light += clear * fog_zone * vec3f(5.6, 0.045, 0.015);
            }
            if (reverse) {
                light += clear * rev_zone * vec3f(3.2, 3.2, 3.);
            }
        } else {
            // The high stop lamp only brakes.
            let running = select(select(0., 1., tail), 0., p.y > material.lamp.rear_y);
            light += red * (vec3f(1.15, 0.045, 0.030) * running + vec3f(4.2, 0.10, 0.03) * brake);
        }
    } else if (p.z < 0.) {
        let side = turn * smoothstep(0.42, 0.48, abs(p.x));
        light += clear * mix(vec3f(2.1, 2.5, 3.) * state.z, flash, side);
    } else {
        // The high stop lamp only brakes.
        let running = select(state.z, 0., p.y > material.lamp.rear_y);
        light += clear * select(0., 1., reverse) * vec3f(3.2, 3.2, 3.);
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
    var light = tint * (1. + core * 0.34) + vec3f(0.044) * core * core;
    if (recorded_light()) {
        // Prisms 24 mm wide and a brighter middle, both neutral on average.
        let prisms = cos(p.x * 262.) * cos(p.y * 262.) * (1. - smoothstep(0.004, 0.008, pixel));
        light *= 1. + core * (0.20 * prisms + 0.16 * (1. - 2. * min(1., radius * radius / 0.0219)));
    }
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
        // White sheeting has an albedo of 0.65. After dark it returns the
        // headlights to the car, so a sign stays legible.
        let n = normalize(in.normal);
        let night = frame.scenery.w;
        let sun = frame.sun.rgb / PI * (max(0., dot(n, frame.to_sun.xyz)) * sun_visibility(in.world, n));
        let returned = mix(frame.tint.rgb, vec3f(0.62, 0.66, 0.70), 0.75 * night) * night;
        face *= max(0.69 * (open_light() + sun), returned);
    }
    return vec4f(finish(mix(face, air(in.world), haze(in.world))), 1.) * presence(in.tint);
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
    @location(3) @interpolate(flat) presence: f32,
    @location(4) world: vec3f,
    // Its cell of the texture: corner and size.
    @location(5) @interpolate(flat) cell: vec3f,
}

@vertex
fn vs_footprint(v: VertexIn) -> Footprint {
    let model = instances[v.instance].model;
    let lamps = instance_lamps(v.instance);
    let reach = instances[v.instance].reach;
    let at = v.position.xz * select(reach, vec2f(1.), reach.x == 0.);
    // The first two lamps count the cells, and those along a side.
    let grid = max(1., round(lamps.y * 255.));
    let nth = round(lamps.x * 255.);
    let cell = vec3f(nth % grid, floor(nth / grid), 1.) / grid;
    let p = model[3].xyz + at.x * model[0].xyz + at.y * model[2].xyz;
    let span_x = model[0].xz * (2. * abs(at.x));
    let span_z = model[2].xz * (2. * abs(at.y));
    let height = min(1.42, model[1].y * 0.54);
    let offset = -frame.to_sun.xz * (height / max(frame.to_sun.y, 0.3));
    let delta = vec2f(dot(offset, span_x), dot(offset, span_z)) / max(vec2f(0.01), vec2f(dot(span_x, span_x), dot(span_z, span_z)));
    // Limit the offset to the baked overscan minus the penumbra. Even
    // a tall, narrow vehicle must reach zero before the quad boundary.
    let limit = vec2f(0.78, 2.02) / (2. * abs(at));
    let projected = v.uv - clamp(delta, -limit, limit);
    let fog = haze(p);
    let dark = select(vec3f(0.0044, 0.0060, 0.0123), vec3f(0.0050), recorded_light());
    let shade = finish(mix(dark, air(p), fog));
    let glow = select(0., lamps.z * (1. - fog), frame.zenith.w > 0.);
    return Footprint(project(p), vec4f(v.uv, projected), vec4f(shade, glow), select(1., 0., lamps.w > 0.),
        presence(instances[v.instance].tint), p, cell);
}

@fragment
fn fs_footprint(in: Footprint) -> @location(0) vec4f {
    let t = textureSample(base_texture, texture_sampler, in.cell.xy + in.uv.xy * in.cell.z);
    var alpha = t.a * in.contact;
    // Most of the quad is its clear rim, which needs no shadow map.
    if (recorded_light() && frame.camera.w > 0. && alpha > 0.001) {
        // The body only keeps the sky off the road. Where the sun gets there
        // too little is missing, in shade almost everything.
        let sun = frame.sun.rgb * (max(frame.to_sun.y, 0.) / PI * sun_shadow(in.world, vec3f(0., 1., 0.)));
        let open = open_light().g;
        alpha = (1. - exp2(-4.2 * alpha)) * open / (open + sun.g + 1e-4);
    }
    if (live_view() && frame.camera.w == 0.) {
        let uv = clamp(in.uv.zw, vec2f(0.015), vec2f(0.985));
        let projected = textureSampleLevel(base_texture, texture_sampler, in.cell.xy + uv * in.cell.z, 0.).b;
        alpha += (1. - alpha) * projected * mix(select(0.39, 0.18, frame.zenith.w > 0.), 0.18, frame.scenery.w);
    }
    let pool = vec3f(0.21, 0.012, 0.009) * t.r + vec3f(0.15, 0.19, 0.23) * t.g;
    return vec4f(in.shade.rgb * alpha + in.shade.w * pool, alpha) * in.presence;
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
        // Red plastic under the sky passes for a light. The high stop lamp says
        // that we brake, so it is smoked until then.
        let high = material.lamp.surface == 4u && in.local.z > 0. && in.local.y > material.lamp.rear_y;
        base = vec4f(base.rgb * (1. - select(0., 0.86, high) * smoothstep(0.1, 0.5, mask.b)), 1.);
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

// Joints in a plain cast wall and its shorter coping stones. Lay them
// out on the ground axes so matching, trimming or splitting a scan never
// restarts the pattern. Blend across the diagonal and fade below a pixel.
fn cast_wall(in: VertexOut, pixel: f32) -> vec3f {
    let coping = in.lamps.x < 0.5;
    let lit = wall(in.world, normalize(in.normal), 8. * in.lamps.z, 0., coping, pixel);
    let length_m = select(3.2, 1.6, coping);
    let bay = ground_enu(in.world.xz) / length_m;
    let edge = abs(fract(bay + 0.5) - 0.5) * length_m;
    let cut = vec2f(1.) - smoothstep(vec2f(0.004), vec2f(0.013 + 0.75 * pixel), edge);
    let along = smoothstep(0.2, 0.8, in.lamps.y);
    let joint = mix(cut.y, cut.x, along) * min(1., 0.028 / max(pixel, 0.001));
    let tone = mix(cloud_hash(vec2f(7., floor(bay.y))), cloud_hash(vec2f(floor(bay.x), 13.)), along);
    return lit * vec3f(0.87, 0.89, 0.93) * (0.96 + 0.08 * tone - 0.43 * joint);
}

fn shade_model(in: VertexOut, front: bool) -> vec4f {
    let paint = model_paint(in);
    if (material.flags.x > 0.5) {
        return unlit_model(in, paint.base);
    }
    // The wall flag varies per instance. Finish every derivative before
    // it can split a fragment quad between masonry and steel.
    let lamp_pixel = clamp(0.55 * fwidth(in.local.y), 0.001, 0.019);
    let footprint = model_footprint(in);
    if (material.lamp.surface == 11u) {
        let pixel = max(length(dpdx(in.world)), length(dpdy(in.world)));
        if (in.lamps.w > 0.5) {
            // Measured faces (render/layers/barriers.rs). A neutral finish
            // throughout as the reports say nothing about material.
            let lit = cast_wall(in, pixel);
            return vec4f(finish(mix(lit, air(in.world), haze(in.world))), 1.);
        }
    }
    var lamp = vec4f(0.);
    if (material.lamp.surface != 0u && material.lamp.surface != 4u) {
        lamp = lamp_light(in.local, paint.texel, in.lamps, lamp_pixel);
    }
    if (recorded_light()) {
        return recorded_model(in, front, paint, lamp, footprint);
    }
    return display_model(in, front, paint, lamp);
}

// How far the normal turns within a pixel, as roughness (Tokuyoshi and
// Kaplanyan 2019), and the pixel's size in model metres. Highlights widen
// with it instead of sparkling.
fn model_footprint(in: VertexOut) -> vec2f {
    if (!recorded_light()) {
        return vec2f(0.);
    }
    let n = normalize(in.normal);
    let dx = dpdx(n);
    let dy = dpdy(n);
    return vec2f(min(0.5 * (dot(dx, dx) + dot(dy, dy)), 0.18), length(fwidth(in.local)));
}

// What shows through tinted glass: rows of seats a hand below it, and the
// street beyond the far windows for a level look.
fn cabin(p: vec3f, ray: vec3f, pixel: f32, light: vec3f) -> vec3f {
    let d = normalize(ray);
    let q = p + d * min(0.38 / max(-d.y, 0.05), 2.);
    let seat = vec2f((abs(q.x) - 0.36) / 0.21, (fract(q.z / 0.92) - 0.5) / 0.24);
    let seats = mix(exp2(-dot(seat, seat)), 0.3, smoothstep(0.03, 0.12, pixel));
    let through = smoothstep(-0.30, -0.04, d.y);
    return vec3f(0.30, 0.34, 0.35) * light * mix(0.02 + 0.05 * seats, 0.22, through);
}

// Models in the light of a recorded drive: a clear coat over the base coat,
// one reflection of the street for whichever of them is the outer surface.
fn recorded_model(in: VertexOut, front: bool, paint: ModelPaint, lamp: vec4f, footprint: vec2f) -> vec4f {
    let mask = paint.mask;
    let shell = material.flags.y > 1.5;
    let wheel = shell && in.wheel_height >= 0.;
    let n = normalize(select(-in.normal, in.normal, front));
    let v = normalize(frame.camera.xyz - in.world);
    let n_dot_v = max(dot(n, v), 0.05);
    let pbr = select(vec2f(1.), paint.orm.bg, material.flags.w > 0.5);
    let ao = mix(1., paint.orm.r, material.pbr.z);
    let roughness = mix(0.6, clamp(material.pbr.y * pbr.y, 0.045, 1.), mask.r);
    var base = paint.base;
    var metallic = saturate(material.pbr.x * pbr.x) * mask.r;
    var pale_paint = 0.;
    if (shell) {
        // Flakes in greys and colours, solid whites.
        let light = dot(base.rgb, vec3f(0.2126, 0.7152, 0.0722));
        metallic = 0.55 * mask.r * (1. - smoothstep(0.40, 0.70, light));
        pale_paint = mask.r * smoothstep(0.15, 0.65, light);
    }
    // A matte finish has less coat (Finish in material.rs). Windows and
    // lenses are as smooth as the coat.
    let coat = saturate(2.5 * material.flags.z * (mask.r + mask.b) + mask.g);
    let coat_f = 0.04 + 0.96 * schlick(n_dot_v);
    let under = 1. - coat * coat_f;
    let diffuse = base.rgb * (1. - metallic) * (1. - mask.g) * under;
    let f0 = mix(mix(vec3f(0.04), base.rgb, metallic), base.rgb * metallic, coat);

    let l = frame.to_sun.xyz;
    let n_dot_l = dot(n, l);
    var direct = vec3f(0.);
    var glint = vec3f(0.);
    var sunny = 0.;
    if (n_dot_l > 0.) {
        sunny = sun_visibility(in.world, n);
        let incident = frame.sun.rgb * (n_dot_l * sunny);
        let h = normalize(l + v);
        let n_dot_h = saturate(dot(n, h));
        let l_dot_h = dot(l, h);
        let visibility = 0.25 / max(l_dot_h * l_dot_h, 0.1);
        let grazing = schlick(l_dot_h);
        let spread = sqrt(sqrt(roughness * roughness * roughness * roughness + footprint.x));
        let sheen = (f0 + (1. - f0) * grazing * (1. - coat)) * ggx(n_dot_h, spread) * visibility;
        direct = (diffuse / PI + sheen / (1. + 0.6 * sheen)) * incident;
        // Leave headroom for panel highlights on sunlit whites.
        direct *= 1. - 0.48 * pale_paint;
        // A recessed wheel sees less sun towards the top of its arch.
        if (wheel) { direct *= 0.57 - 0.38 * smoothstep(0.36, 0.68, in.wheel_height); }
        // The sun's image in the coat, far wider and dimmer than the real one:
        // that clips to a hard white patch. A Gaussian lobe has no long tail
        // that would smear it over a flat window.
        let a2 = 4e-3 + footprint.x;
        let nh2 = max(n_dot_h * n_dot_h, 0.01);
        let image = coat * (0.04 + 0.96 * grazing) * exp(-(1. - nh2) / (nh2 * a2)) * (4e-3 / a2);
        glint = image / (1. + 2. * image) * incident;
    }

    let up = n.y * 0.5 + 0.5;
    let sky_light = sky_average() * (0.7 * frame.sky.w);
    var ambient = mix(frame.ground.rgb, frame.sky.rgb, up) + sky_light * mix(0.45, 1.25, up);
    // A night would leave paint black: a little cool light from above, less
    // on pale paint, keeps the colour of a car.
    let night = frame.scenery.w;
    let pale = 1. + 4. * dot(base.rgb, vec3f(0.2126, 0.7152, 0.0722));
    ambient += vec3f(0.19, 0.24, 0.40) * (night * saturate(0.35 + 0.65 * n.y) / pale);
    var body = direct + diffuse * (ambient + headlights(in.world, n)) * ao;

    let r = reflect(-v, n);
    let gloss = mix(roughness * roughness, 0.002, coat);
    let open = open_light();
    var probe = street_reflection(in.world, r, 0.8 * gloss + 1.4 * sqrt(footprint.x));
    probe = mix(probe, open, gloss);
    // The flakes under the coat see the same street, much blurred.
    body += coat * under * f0 * open * mix(0.30, 1.45, smoothstep(-0.7, 0.8, r.y)) * ao;
    let outer = mix(env_brdf(f0, roughness, n_dot_v), vec3f(coat_f), coat);
    // The environment scale tames rough materials. Glass and bare metal in
    // the same mesh (Ink in traffic_mesh.rs) mirror the street in full.
    let mirror = max(coat, 1. - smoothstep(0.15, 0.50, roughness));
    let reflection = probe * outer * mix(min(material.pbr.w, 1.), 1., mirror) * ao;
    if (mask.g > 0. && shell) {
        body += mask.g * under * cabin(in.local, in.ray, footprint.y, open + 0.35 * sunny * frame.sun.rgb / PI);
    }

    // Wheel arches and sills see little of the sky. What the coat mirrors
    // there is dark already.
    let height = select(in.world.y, in.local.y, shell);
    let tyre = 0.23 + 0.45 * smoothstep(0., 0.55, in.wheel_height);
    let contact = select(0.36 + 0.64 * smoothstep(0., 0.62, height), tyre, wheel);
    // And a cool rim along roof and shoulders its outline.
    let graze = 1. - n_dot_v;
    let rim = vec3f(0.10, 0.16, 0.30) * (night * coat * graze * graze * saturate(0.12 + 1.1 * n.y));
    let shine = reflection * sqrt(contact) + glint + rim;
    var lit = body * base.a * contact + shine;
    var alpha = saturate(base.a + dot(shine, vec3f(0.333)));
    if (material.lamp.surface == 4u) {
        if (mask.b > 0.35) {
            // The light sits in cells 3 cm behind the lens, which keeps its shine.
            var light = shell_light(in.local, paint.texel, mask.b, in.lamps);
            let q = (in.local + normalize(in.ray) * 0.03).xy * 190.;
            let cells = 1. + 0.35 * cos(q.x) * cos(q.y) * (1. - smoothstep(0.005, 0.014, footprint.y));
            light = vec4f(light.rgb * (cells * (0.55 + 0.60 * n_dot_v)), light.a);
            lit = body * (contact * cells * (1. - light.a)) + light.rgb + shine;
        }
    } else if (material.lamp.surface != 0u) {
        lit = lit * (1. - lamp.a) + lamp.rgb;
        alpha = min(1., alpha + lamp.a);
    }
    return veiled(in.world, lit, alpha);
}

// Haze, then tone map and encode straight colour and premultiply again.
fn veiled(world: vec3f, lit: vec3f, alpha: f32) -> vec4f {
    let fog = haze(world);
    var seen = lit;
    if (fog > 0.) {
        seen = mix(lit, air(world) * alpha, fog);
    }
    return vec4f(finish(seen / max(alpha, 1e-3)) * alpha, alpha);
}

fn display_model(in: VertexOut, front: bool, paint: ModelPaint, lamp: vec4f) -> vec4f {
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
    // A window mirrors the sky with both of its faces.
    let f0 = mix(vec3f(0.04 + 0.045 * mask.g), base.rgb, metallic);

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
    // The headlight and street fields are populated only for recorded light.
    let ambient = diffuse_color * (fill + sky_light * PI * 0.7) * ao;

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
    return veiled(in.world, lit, alpha);
}

@fragment
fn fs_main(in: VertexOut, @builtin(front_facing) front: bool) -> @location(0) vec4f {
    // Fade the complete premultiplied surface, including its highlights.
    return shade_model(in, front) * presence(in.tint);
}

// Ordinary opaque parts and textured traffic shells share the same PBR
// shading. Pick the lighting once for the frame so a fragment never runs
// two reflection models, two shadow filters or the masonry shader.
@fragment
fn fs_painted(in: VertexOut, @builtin(front_facing) front: bool) -> @location(0) vec4f {
    let colour = display_model(in, front, model_paint(in), vec4f(0.));
    return colour * presence(in.tint);
}

@fragment
fn fs_recorded(in: VertexOut, @builtin(front_facing) front: bool) -> @location(0) vec4f {
    let colour = recorded_model(in, front, model_paint(in), vec4f(0.), model_footprint(in));
    return colour * presence(in.tint);
}

// Unlit decals need no PBR work.
@fragment
fn fs_decal(in: VertexOut) -> @location(0) vec4f {
    return unlit_model(in, model_paint(in).base) * presence(in.tint);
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

// Depth-only pass from the sun: positions, joints and instances only.
struct ShadowIn {
    @location(0) position: vec4f, // the joint in w
    @builtin(instance_index) instance: u32,
}

@vertex
fn vs_shadow(v: ShadowIn) -> Caster {
    let i = own(v.instance, v.position);
    let model = instances[i].model;
    let p = model * vec4f(v.position.xyz, 1.0);
    return caster(p.xyz, presence(instances[i].tint));
}

@vertex
fn vs_mirror(v: VertexIn) -> VertexOut {
    var out = model_vertex(v);
    out.clip = project(out.world * vec3f(1., -1., 1.));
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
    var reflected = base * (frame.sky.rgb + frame.sun.rgb * 0.23 * max(0., dot(n, frame.to_sun.xyz))) + probe * 0.065;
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

@fragment
fn fs_resolve(in: SkyOut) -> @location(0) vec4f {
    let uv = in.ndc * vec2f(0.5, -0.5) + 0.5;
    return textureSample(base_texture, texture_sampler, uv);
}

// How far along the charging cable a pixel lies, times its share of the cable.
@fragment
fn fs_cable(in: VertexOut) -> @location(0) vec4f {
    return vec4f(in.uv.x, 1., 0., 1.);
}

// The current at `cable` (from fs_cable): waves that run to the car, each with
// a bright front and a long tail, over a faint steady glow.
fn current(cable: vec2f) -> f32 {
    let along = cable.x / max(cable.y, 0.002);
    let behind = fract(frame.compass.z - 1.5 * along);
    let wave = pow(max(1. - behind, 0.), 3.) * smoothstep(0., 0.06, behind);
    return cable.y * (0.1 + 0.9 * wave) * smoothstep(0., 0.07, min(along, 1. - along));
}

// Over the finished picture, so that only the cable's pixels cost anything
// while the car charges. The wide taps spill light on what is around it.
@fragment
fn fs_current(in: SkyOut) -> @location(0) vec4f {
    let uv = in.ndc * vec2f(0.5, -0.5) + 0.5;
    let texel = 1. / vec2f(textureDimensions(base_texture));
    var spill = vec2f(0.);
    for (var i = 0u; i < 12u; i++) {
        let a = 2.4 * f32(i);
        let at = vec2f(cos(a), sin(a)) * (1.5 + 0.75 * f32(i));
        spill += textureSampleLevel(base_texture, texture_sampler, uv + at * texel, 0.).rg;
    }
    let light = current(textureSampleLevel(base_texture, texture_sampler, uv, 0.).rg);
    let glow = clamp(light + 0.55 * current(spill / 12.), 0., 1.);
    let mint = mix(vec3f(0.03, 0.83, 0.49), vec3f(0.62, 1., 0.86), light * light);
    return vec4f(finish(mint) * glow, glow);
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
    @location(0) floor_rgb: vec4f,
    @location(1) uv: vec2f,
}

@vertex
fn vs_studio(@builtin(vertex_index) i: u32, @builtin(instance_index) row: u32) -> StudioOut {
    let ndc = grid_position(i, row, vec2u(128, 96));
    let ray = frame.inv_view_proj * vec4f(ndc, 1., 1.);
    let dir = normalize(ray.xyz / ray.w - frame.camera.xyz);
    return StudioOut(vec4f(ndc, 1., 1.), studio_floor(ndc, dir), ndc * vec2f(0.5, -0.5) + 0.5);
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
    let grain = fract(52.982 * fract(dot(in.clip.xy, vec2f(0.06711, 0.00584)))) - 0.5;
    let floor_rgb = in.floor_rgb.rgb;
    if (frame.scenery.y > 0.5) {
        // The map is already tone mapped into the same target format.
        // Defocus just the background, preserving the car's silhouette.
        let texel = 1. / vec2f(textureDimensions(orm_texture));
        let at = clamp(in.uv, 2. * texel, 1. - 2. * texel);
        let u = texel * vec2f(1.24, 0.53);
        let v = texel * vec2f(-0.53, 1.24);
        let town = (textureSampleLevel(orm_texture, texture_sampler, at, 0.).rgb +
                    textureSampleLevel(orm_texture, texture_sampler, at + u, 0.).rgb +
                    textureSampleLevel(orm_texture, texture_sampler, at - u, 0.).rgb +
                    textureSampleLevel(orm_texture, texture_sampler, at + v, 0.).rgb +
                    textureSampleLevel(orm_texture, texture_sampler, at - v, 0.).rgb) * 0.2;
        let rim = 1. - 0.33 * smoothstep(0.17, 0.72, length(in.uv - 0.5));
        let floor_color = finish(floor_rgb * (1. - mirror.a) + mirror.rgb);
        return vec4f(mix(floor_color, town * rim, in.floor_rgb.w * (1. - mirror.a)) + 0.006 * grain, 1.);
    }
    return vec4f(finish(floor_rgb * (1. - mirror.a + 0.034 * grain) + mirror.rgb), 1.);
}

@vertex
fn vs_gradient(@builtin(vertex_index) i: u32, @builtin(instance_index) row: u32) -> Gradient {
    let clip = vec4f(grid_position(i, row, vec2u(24, 32)), 1., 1.);
    let far = frame.inv_view_proj * clip;
    let dir = normalize(far.xyz / far.w - frame.camera.xyz);
    // Meet the ground haze below the vanishing point. A hard change
    // from pale blue to grey here looks like a wall across the road.
    if (frame.ground.w > 0.5) {
        return Gradient(clip, finish(mix(frame.fog.rgb, frame.zenith.rgb, smoothstep(0., 0.38, dir.y))));
    }
    if (recorded_light()) {
        return Gradient(clip, finish(heavens(dir)));
    }
    if (live_view()) {
        return Gradient(clip, finish(atmosphere(dir)));
    }
    return Gradient(clip, finish(mix(frame.fog.rgb, sky_color(dir), smoothstep(0., 0.13, dir.y))));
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
