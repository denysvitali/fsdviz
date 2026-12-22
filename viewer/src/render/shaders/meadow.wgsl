// Grass clumps (meadow.ts): one patch of blades per instance, scaled
// 0.71 across and by the clump's height, turned, placed 0.104 m up in the
// scene frame. Lambert with vertex colours and an emissive lift, both faces.

struct Meadow {
    emissive: vec4f,
}

@group(1) @binding(8) var<uniform> meadow: Meadow;

struct GrassIn {
    @location(0) position: vec3f,
    @location(1) normal: vec3f,
    @location(2) color: vec3f,
    @location(3) clump: vec4f,   // x, z, rotation, height
}

struct GrassOut {
    @builtin(position) clip: vec4f,
    @location(0) world: vec3f,
    @location(1) normal: vec3f,
    @location(2) color: vec3f,
}

fn spin(v: vec3f, a: f32) -> vec3f {
    let c = cos(a);
    let s = sin(a);
    return vec3f(v.x * c + v.z * s, v.y, -v.x * s + v.z * c);
}

@vertex
fn vs_grass(v: GrassIn) -> GrassOut {
    let scale = vec3f(0.71, v.clump.w, 0.71);
    let world = spin(v.position * scale, v.clump.z) + vec3f(v.clump.x, 0.104, v.clump.y);
    var out: GrassOut;
    out.clip = frame.view_proj * vec4f(world, 1.0);
    out.world = world;
    out.normal = spin(v.normal / scale, v.clump.z);
    out.color = v.color;
    return out;
}

@fragment
fn fs_grass(in: GrassOut, @builtin(front_facing) front: bool) -> @location(0) vec4f {
    var n = normalize(in.normal);
    if (!front) {
        n = -n;
    }
    return env_out(env_lit(in.color, n, in.world) + meadow.emissive.rgb, in.world);
}
