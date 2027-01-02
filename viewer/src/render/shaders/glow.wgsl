// Lamp halos and pools of light on the road
// (render/layers/glow.rs), screen blended over the opaque scene.

struct Glow {
    @builtin(position) clip: vec4f,
    @location(0) uv: vec2f,
    @location(1) @interpolate(flat) light: vec3f,
    @location(2) @interpolate(flat) shape: f32,
    @location(3) road: vec2f, // metres right of and ahead of the lamp
    @location(4) @interpolate(flat) core: f32, // lens radius in a halo
}

@vertex
fn vs_glow(@builtin(vertex_index) i: u32, @location(0) at: vec4f, @location(1) light: vec4f, @location(2) aim: vec4f) -> Glow {
    let corner = array<u32, 6>(0u, 1u, 2u, 2u, 1u, 3u)[i];
    let uv = vec2f(f32(corner & 1u), f32(corner >> 1u)) * 2. - 1.;
    let eye = frame.camera.xyz;
    let ray = at.xyz - eye;
    let distance = max(length(ray), 0.5);
    let toward = -ray / distance;
    // Lenses throw most light ahead and a little to the side.
    let faced = smoothstep(-0.05, 0.75, dot(vec3f(aim.x, 0., aim.y), toward));
    var strength = mix(1., faced, aim.w * step(0.01, length(aim.xy))) * (1. - 0.85 * haze(at.xyz));
    var p: vec3f;
    var road = vec2f(0.);
    var core = 1.;
    if (at.w > 2.5) {
        // Rough ground smears the image of a lamp toward the eye, the more the
        // flatter it is seen.
        let flat = length(ray.xz);
        let low = max(eye.y, 0.3) / (max(eye.y, 0.3) + max(at.y, 0.2));
        let along = ray.xz / max(flat, 0.01);
        let half_size = vec2f(light.w + 0.014 * flat * low, clamp(0.22 * flat * low, 0.5, 8.));
        let q = eye.xz + ray.xz * low + along * (uv.y * half_size.y) + vec2f(-along.y, along.x) * (uv.x * half_size.x);
        let grazing = flat / distance;
        // A film of water makes it a mirror.
        strength *= (1. + 3.5 * frame.weather.y) * pow(saturate(grazing), mix(8., 4., frame.weather.y)) * (1. - smoothstep(60., 90., distance));
        p = vec3f(q.x, 0.03, q.y);
    } else if (at.w < 0.5) {
        // Glare spans an angle, not metres. A distant lens still covers a
        // pixel, dimmer instead.
        let size = max(light.w, distance * 0.018);
        let lens = 0.16 * light.w;
        let seen = max(lens, distance * 0.002);
        strength *= lens / seen;
        core = seen / size;
        let right = normalize(cross(vec3f(0., 1., 0.), toward));
        p = at.xyz + toward * 0.45 + (right * uv.x + cross(toward, right) * uv.y) * size;
    } else {
        let forward = aim.xy;
        let start = select(0.46, 0.5, at.w > 1.5);
        // A follower's beam would flood the view from under the camera.
        strength *= mix(0.3, 1., smoothstep(8., 30., distance));
        // Seen edge-on a short pool is a line.
        strength *= select(1. - smoothstep(25., 60., distance), 1., at.w > 1.5);
        road = vec2f(uv.x * light.w, (uv.y * 0.5 + 0.5) * aim.z);
        let q = at.xz + forward * ((uv.y * 0.5 + start) * aim.z) + vec2f(-forward.y, forward.x) * (uv.x * light.w);
        p = vec3f(q.x, 0.03, q.y);
    }
    var clip = project(p);
    clip.z -= 3e-5 * clip.w;
    return Glow(clip, uv, light.rgb * strength, at.w, road, core);
}

@fragment
fn fs_glow(in: Glow) -> @location(0) vec4f {
    if (in.shape < 0.5) {
        return vec4f(lamp_glare(in.light, length(in.uv), in.core), 0.);
    }
    let side = 1. - in.uv.x * in.uv.x;
    var v: f32;
    if (in.shape > 2.5) {
        let end = 1. - in.uv.y * in.uv.y;
        v = side * side * end * end;
    } else if (in.shape > 1.5) {
        // The recording car's beam, shortened to the quad.
        v = low_beam(in.road.x, in.road.y * 1.55) * side * side * (1. - smoothstep(0.4, 1., in.uv.y));
    } else {
        // Inverse square from 0.8 m up, gone at the quad's edge.
        let q = 1. + dot(in.road, in.road) / 0.64;
        let t = in.uv.y * 0.5 + 0.5;
        v = side * side * smoothstep(0., 0.1, t) * (1. - t) * (1. - t) / (q * sqrt(q)) * 2.;
    }
    return vec4f(light_step(in.light * v), 0.);
}
