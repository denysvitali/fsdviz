// Town blocks (town.ts `town`): unit blocks scaled per lot, gable roofs
// rising 0.36 of the depth, facades from the atlas in 3.2 m bays and 3 m
// storeys (shop front below 3 m, plain wall in the gables and the cornice
// band), roofs in the lot's tint. Local frame of the snapped centre:
// render/layers/town.rs.

@group(1) @binding(8) var<uniform> town_anchor: mat4x4f;
@group(1) @binding(9) var facades: texture_2d<f32>;
@group(1) @binding(10) var facade_sampler: sampler;

struct TownIn {
    @location(0) position: vec3f,
    @location(1) normal: vec3f,
    @location(2) place: vec4f,   // x, z, cos, sin of the local x axis
    @location(3) size: vec4f,    // width, height, depth, style
    @location(4) roof: vec4f,    // linear rgb
}

struct TownOut {
    @builtin(position) clip: vec4f,
    @location(0) world: vec3f,
    @location(1) normal: vec3f,
    @location(2) block: vec3f,     // scaled block position
    @location(3) geometry: vec3f,  // unit mesh normal
    @location(4) size: vec4f,
    @location(5) roof: vec3f,
}

fn town_turn(v: vec3f, place: vec4f) -> vec3f {
    return vec3f(v.x * place.z + v.z * place.w, v.y, v.z * place.z - v.x * place.w);
}

fn town_block(v: TownIn) -> vec3f {
    let dims = v.size.xyz;
    let local = v.position;
    let y = select(local.y * dims.y, dims.y + (local.y - 1.0) * dims.z * 0.36, local.y > 1.001);
    return vec3f(local.x * dims.x, y, local.z * dims.z);
}

fn town_local(v: TownIn, p: vec3f) -> vec3f {
    return town_turn(p, v.place) + vec3f(v.place.x, 0.0, v.place.y);
}

@vertex
fn vs_town(v: TownIn) -> TownOut {
    let p = town_block(v);
    let world = (town_anchor * vec4f(town_local(v, p), 1.0)).xyz;
    let n = v.normal;
    // The gable rises 0.36 of the depth over half of it, not the unit slope.
    let slope = normalize(vec3f(0.0, 1.0, sign(n.z) * 0.72));
    let shaded = select(n, slope, n.y > 0.3 && n.y < 0.99);
    var out: TownOut;
    out.clip = frame.view_proj * vec4f(world, 1.0);
    out.world = world;
    out.normal = (town_anchor * vec4f(town_turn(shaded, v.place), 0.0)).xyz;
    out.block = p;
    out.geometry = n;
    out.size = v.size;
    out.roof = v.roof.rgb;
    return out;
}

@vertex
fn vs_town_shadow(v: TownIn) -> @builtin(position) vec4f {
    return frame.shadow * town_anchor * vec4f(town_local(v, town_block(v)), 1.0);
}

@fragment
fn fs_town(in: TownOut) -> @location(0) vec4f {
    let p = in.block;
    let dims = in.size.xyz;
    let kind = in.size.w;
    let side = abs(in.geometry.x) > 0.5;
    let span = select(dims.x, dims.z, side);
    let along = select(p.x, p.z, side) + span * 0.5;
    let bays = max(round(span / 3.2), 1.0);
    let u = along / span * bays;
    let v = p.y / 3.0;
    // Derivatives of the continuous coordinates, in uniform control flow,
    // so the wrapped atlas lookups pick mips without seams.
    let continuous = vec2f(u * 0.25, v * 0.5);
    let ddx = dpdx(continuous);
    let ddy = dpdy(continuous);
    let facade = vec2f((kind + fract(u) * 0.98 + 0.01) * 0.25, select(0.0, 0.5, p.y < 3.0) + (1.0 - fract(v)) * 0.5);
    // Gables above the eaves and the cornice band use the plain wall.
    let plain = vec2f(kind * 0.25 + 0.02, 0.02);
    let sampled = textureSampleGrad(facades, facade_sampler, select(facade, plain, p.y > dims.y - 0.4), ddx, ddy);
    let top = in.geometry.y > 0.3;
    let albedo = select(sampled.rgb, in.roof, top);
    let n = normalize(in.normal);
    let glass = sampled.a < 0.9 && !top;
    // Glass is partly metallic in town.ts (0.35): less diffuse, plus the
    // sky in the panes (env_lit has no specular).
    var color = env_lit(albedo * select(1.0, 0.65, glass), n, in.world);
    if (glass) {
        let view = normalize(frame.camera.xyz - in.world);
        let fresnel = 0.06 + 0.5 * pow(1.0 - max(dot(n, view), 0.0), 5.0);
        color += sky_reflection(reflect(-view, n), 0.12) * fresnel * frame.sky.w;
    }
    return env_out(color, in.world);
}
