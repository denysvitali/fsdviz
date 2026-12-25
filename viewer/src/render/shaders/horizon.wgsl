// DHM25/200 sampled around the last fix. Project onto a vertical
// cylinder so the slopes interpolate in the camera projection.
struct Terrain {
    orientation: vec4f,
    ridge: array<vec4f, 256>,
}
@group(1) @binding(8) var<uniform> terrain: Terrain;
@group(1) @binding(9) var relief: texture_2d<f32>;
@group(1) @binding(10) var relief_sampler: sampler;

struct Ridge {
    @builtin(position) clip: vec4f,
    @location(0) coords: vec3f,
    @location(1) @interpolate(flat) key: vec3f,
    @location(2) ray: vec3f,
}

@vertex
fn vs_horizon(@builtin(vertex_index) i: u32) -> Ridge {
    let column = i >> 1u;
    let bin = column & 1023u;
    let peak = terrain.ridge[bin / 4u][bin % 4u];
    let y = select(-0.015, peak + 0.004, (i & 1u) != 0u);
    // Type 9 heading is counterclockwise from east. Forward is -Z.
    let heading = terrain.orientation.x;
    let angle = heading - f32(bin) * (2.0 * PI / 1024.0);
    let d = vec3f(sin(angle), y, -cos(angle));
    let p = frame.view_proj * vec4f(d, 0.);
    let coords = vec3f(y, (f32(column) + 0.5) / 1024., peak);
    let forward = vec2f(cos(heading), sin(heading));
    let key = vec3f(vec2f(forward.y, -forward.x) * frame.to_sun.x - forward * frame.to_sun.z, frame.to_sun.y);
    return Ridge(vec4f(p.xy, p.w, p.w), coords, key, d);
}

@fragment
fn fs_horizon(in: Ridge) -> @location(0) vec4f {
    let y = in.coords.x;
    let uv = vec2f(clamp(y * 2., 0.004, 0.996), in.coords.y);
    let hill = textureSample(relief, relief_sampler, uv);
    // Break up the coarse survey's straight facets. Project detail onto
    // the compass circle so it turns with the hills and wraps at north.
    let angle = (in.coords.y - 0.5 / 1024.0) * (2.0 * PI);
    let bearing = vec2f(cos(angle), sin(angle));
    let p = bearing * (1.0 + y);
    let folds = grain(p * 36.0) - 0.5;
    let forest = grain(p * 250.0) - 0.5;
    let crest = in.coords.z + folds * 0.005 + forest * 0.002;
    let edge = max(fwidth(y - crest), 0.00055);
    let shape = smoothstep(-edge, edge, crest - y) * smoothstep(0., 0.02, in.coords.z);
    let night = frame.zenith.w > 0.;
    let rock = select(vec3f(0.039, 0.076, 0.111), vec3f(0.003, 0.007, 0.016), night);
    let lit = select(vec3f(0.34, 0.32, 0.27), vec3f(0.028, 0.045, 0.087), night);
    let incidence = dot(hill.rgb * 2. - 1., in.key);
    let shade = smoothstep(0.08, 0.93, incidence + 0.42 * folds + 0.16 * forest);
    let depth = 1. - exp2(-hill.a * 2.5);
    var glaze = mix(depth, 0.92, 0.30 + 0.58 * exp2(-max(y, 0.) * 13.0));
    if (recorded_light()) {
        // Each ridge a step paler than the one before it, woods still dark
        // on the near ones, the foot lost in the valley's haze.
        let far = 1. - exp2(-hill.a * 5.5);
        let low = exp2(-max(y, 0.) * 42.);
        glaze = mix(mix(0.50, 0.93, far), 1., 0.75 * low);
    }
    let land = (rock + lit * shade * (0.75 + 0.4 * folds + 0.16 * forest)) * frame.tint.rgb;
    let color = mix(land, select(frame.fog.rgb, air_toward(in.ray), recorded_light()), glaze);
    let opacity = shape * smoothstep(select(0.008, -0.002, recorded_light()), select(0.155, 0.022, recorded_light()), y);
    return vec4f(finish(color) * opacity, opacity);
}
