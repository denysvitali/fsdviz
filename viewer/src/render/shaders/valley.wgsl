// Countryside beyond the scan (valley.ts, hamlet.ts; render/layers/valley.rs):
// the hill lattice and the farmhouses, unlit like the TypeScript
// MeshBasic materials, in daylight.ts's air light with forward scatter
// toward the sun, fading into the panorama (env_sky.wgsl, appended before
// this file) between 305 and 460 m. Local frame: x east, y up, z south,
// centred on the lattice centre.

struct Valley {
    anchor: mat4x4f,
    centre: vec4f,   // east, north of the local origin
    params: vec4f,   // warmth, urban, farms, -
}

@group(1) @binding(11) var<uniform> valley: Valley;
@group(1) @binding(12) var grass_map: texture_2d<f32>;
@group(1) @binding(13) var turf_map: texture_2d<f32>;
@group(1) @binding(14) var repeat_sampler: sampler;
@group(1) @binding(15) var shadow_mask: texture_2d<f32>;
@group(1) @binding(16) var atlas: texture_2d<f32>;

// Road coordinates (east, north) as in surface.ts `coords`; three.js
// images are flipped, so v runs against north.
fn road(local: vec3f) -> vec2f {
    return valley.centre.xy + vec2f(local.x, -local.z);
}

fn tile(c: vec2f) -> vec2f {
    return vec2f(c.x, -c.y);
}

fn sky_at(dir: vec3f) -> vec3f {
    return mix(outdoors(equirect(dir)), rgb(0x26272au), sky.b.y);
}

// Extra forward scattering when looking into the sun.
fn scatter(world: vec3f) -> f32 {
    let facing = max(dot(normalize(world - frame.camera.xyz), frame.to_sun.xyz), 0.0);
    return pow(facing, 6.0) * mix(0.38, 0.94, valley.params.x) * sky.a.w * (1.0 - sky.b.y);
}

fn air_light(s: f32) -> vec3f {
    return mix(mix(rgb(0xaabcccu), rgb(0xc8abbau), valley.params.x), rgb(0xffcc8eu), s);
}

// daylight.ts `foot`: the pasture just beyond the scan, in the same air.
fn foot(coords: vec2f, range: f32, s: f32) -> vec3f {
    let field = textureSampleLevel(grass_map, repeat_sampler, tile(coords / 65.0), 3.0).r;
    // Slightly curved mowing swaths, blended out by distance.
    let rows = coords.x * 0.46 + coords.y * 0.79 + field * 3.0;
    let swath = sin(rows) * 0.094 + 1.0;
    let fields = textureSampleLevel(grass_map, repeat_sampler, tile(coords / 237.0), 3.0).r;
    // Less hay gold around a town (settlement.ts).
    let hay = smoothstep(0.39, 0.54, fields) * (valley.params.y * -0.7 + 0.8);
    let pasture = mix(rgb(0x56652du), rgb(0xcda045u), hay) * max(field * 3.8 - 0.67, 0.35)
        * mix(swath, 1.0, smoothstep(63.0, 120.0, range));
    return mix(pasture, air_light(s), smoothstep(36.0, 275.0, range) * 0.54 + 0.12 + s * 0.37);
}

// daylight.ts `valley(…, atmosphere)`.
fn valley_air(surface: vec3f, land: bool, world: vec3f, coords: vec2f) -> vec3f {
    let range = length(world.xz);
    let s = scatter(world);
    let atmospheric = mix(surface, air_light(s), smoothstep(85.0, 510.0, range) * 0.52 + 0.09 + s * 0.31);
    var near = atmospheric;
    if (land) {
        near = mix(foot(coords, range, s), atmospheric, smoothstep(135.0, 207.0, range));
    }
    return mix(near, sky_at(normalize(world - frame.camera.xyz)), smoothstep(305.0, 460.0, range));
}

fn ambient() -> vec3f {
    return mix(rgb(0xbecad7u), rgb(0xa4afccu), valley.params.x);
}

fn sunshine(n: vec3f) -> vec3f {
    let w = valley.params.x;
    return mix(rgb(0xffefcdu), rgb(0xffba6au), w) * max(dot(n, frame.to_sun.xyz), 0.0) * mix(1.16, 3.9, w);
}

struct GroundIn {
    @location(0) position: vec3f,
    @location(1) normal: vec3f,
    @location(2) tint: vec3f,
}

struct GroundOut {
    @builtin(position) clip: vec4f,
    @location(0) world: vec3f,
    @location(1) local: vec3f,
    @location(2) normal: vec3f,
    @location(3) tint: vec3f,
}

@vertex
fn vs_ground(v: GroundIn) -> GroundOut {
    let world = (valley.anchor * vec4f(v.position, 1.0)).xyz;
    var out: GroundOut;
    out.clip = frame.view_proj * vec4f(world, 1.0);
    out.world = world;
    out.local = v.position;
    out.normal = (valley.anchor * vec4f(v.normal, 0.0)).xyz;
    out.tint = v.tint;
    return out;
}

@fragment
fn fs_ground(in: GroundOut) -> @location(0) vec4f {
    let coords = road(in.local);
    let field = textureSample(grass_map, repeat_sampler, tile(coords / 83.0)).r;
    let folded = textureSample(turf_map, repeat_sampler, tile(coords / 24.0)).g;
    let pasture = in.tint * max(field * 2.8 - 0.21, 0.45) * (folded * 1.5 + 0.32);
    // Around a town the gold hay and mowing contrast give way to an even,
    // darker green of parks and tree belts (settlement.ts).
    let grass = mix(pasture, rgb(0x4c5a3eu) * (field * 0.9 + 0.6), valley.params.y * 0.7);
    let n = normalize(in.normal);
    var color = valley_air(grass * (ambient() + sunshine(n)), true, in.world, coords);
    // Baked farmhouse shadows (hamlet.rs), faded before the sky takes over.
    let uv = in.local.xz / 1024.0 + 0.5;
    var baked = textureSampleLevel(shadow_mask, repeat_sampler, uv, 0.0).r;
    if (any(uv < vec2f(0.0)) || any(uv > vec2f(1.0))) {
        baked = 1.0;
    }
    let visibility = (1.0 - smoothstep(330.0, 430.0, length(in.world.xz))) * valley.params.z;
    color *= mix(1.0, baked, visibility * 0.76);
    return vec4f(finish(color), 1.0);
}

struct HouseIn {
    @location(0) position: vec3f,
    @location(1) normal: vec3f,
    @location(2) uv: vec2f,
    @location(3) place: vec4f,   // local xyz, rotation
    @location(4) scale: vec4f,   // width, height, depth, atlas row
}

struct HouseOut {
    @builtin(position) clip: vec4f,
    @location(0) world: vec3f,
    @location(1) normal: vec3f,
    @location(2) uv: vec2f,
}

fn turn_y(v: vec3f, r: f32) -> vec3f {
    let c = cos(r);
    let s = sin(r);
    return vec3f(v.x * c + v.z * s, v.y, -v.x * s + v.z * c);
}

@vertex
fn vs_house(v: HouseIn) -> HouseOut {
    let local = turn_y(v.position * v.scale.xyz, v.place.w) + v.place.xyz;
    let world = (valley.anchor * vec4f(local, 1.0)).xyz;
    // Normals of a scaled mesh: divide by the scale before turning.
    let n = turn_y(v.normal / v.scale.xyz, v.place.w);
    var out: HouseOut;
    out.clip = frame.view_proj * vec4f(world, 1.0);
    out.world = world;
    out.normal = (valley.anchor * vec4f(n, 0.0)).xyz;
    out.uv = v.uv + vec2f(0.0, v.scale.w / 4.0);
    return out;
}

@fragment
fn fs_house(in: HouseOut, @builtin(front_facing) front: bool) -> @location(0) vec4f {
    let albedo = textureSample(atlas, repeat_sampler, in.uv).rgb;
    var n = normalize(in.normal);
    if (!front) {
        n = -n;
    }
    let lit = albedo * (ambient() * 0.6 + sunshine(n) * 0.6);
    return vec4f(finish(valley_air(lit, false, in.world, vec2f(0.0))), 1.0);
}
