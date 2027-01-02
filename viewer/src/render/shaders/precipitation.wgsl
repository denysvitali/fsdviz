// Rain and snow around the camera (render/layers/precipitation.rs). Nothing
// is stored: each instance finds its place from its number, the clock and the
// ground below, so a seek shows the same drops and driving runs into them.

struct Drop {
    @builtin(position) clip: vec4f,
    @location(0) uv: vec2f,
    @location(1) @interpolate(flat) light: vec4f, // radiance, opacity
    @location(2) @interpolate(flat) ring: f32,
}

// Metres across and up of the air that repeats.
const WIDE: f32 = 30.;
const TALL: f32 = 15.;

// The copy of `at` (east, north) nearest to `middle`, as an offset in the scene.
fn nearest(at: vec2f, middle: vec2f, wide: f32) -> vec2f {
    let e = (fract((at - ground_enu(middle)) / wide + 0.5) - 0.5) * wide;
    let s = sin(frame.clouds.z);
    let c = cos(frame.clouds.z);
    return vec2f(e.x * s - e.y * c, -e.x * c - e.y * s);
}

fn unlit() -> vec3f {
    return frame.horizon.rgb * 0.55 + (frame.sky.rgb + frame.sun.rgb * 0.05) * 0.9;
}

// What falls: a capsule along its way through the air, as long as the eye
// smears it. `snow` sways and hardly has a length.
fn falling(seed: vec3f, snow: bool, uv: vec2f) -> Drop {
    let eye = frame.camera.xyz;
    let far = frame.inv_view_proj * vec4f(0., 0., 1., 1.);
    let ahead = normalize(far.xyz / far.w - eye);
    let middle = eye + ahead * (0.36 * WIDE);
    let time = frame.fall.w;
    let speed = select(8. + 1.6 * seed.x, 1.1 + 0.6 * seed.x, snow);
    var at = seed.xy * WIDE;
    if (snow) {
        let phase = seed.z * 40. + time * (0.7 + 0.9 * seed.y);
        at += vec2f(sin(phase), cos(phase * 0.83)) * 0.30;
    }
    let off = nearest(at, middle.xz, WIDE);
    let up = (fract(seed.z + (-time * speed - middle.y) / TALL + 0.5) - 0.5) * TALL;
    let p = middle + vec3f(off.x, up, off.y);
    let ray = p - eye;
    let distance = max(length(ray), 0.1);
    // The car takes the camera along, so what hangs in the air comes at it.
    let way = vec3f(0., -speed, frame.fall.z);
    let streak = way * select(0.030, 0.011, snow);
    let half_width = select(0.0045, 0.011 + 0.010 * seed.y, snow);
    // One thinner than a pixel is fainter instead.
    let drawn = max(half_width, distance * 0.00085);
    let along = normalize(way);
    let side = normalize(cross(along, ray) + vec3f(1e-5, 0., 0.));
    let half_length = max(0.5 * length(streak), 0.) + drawn;
    let corner = p + side * (uv.x * drawn) + along * (uv.y * half_length);
    let edge = 1. - smoothstep(0.34 * WIDE, 0.5 * WIDE, length(off));
    let opacity = select(0.34, 0.90, snow) * (half_width / drawn) * edge
        * smoothstep(1.2, 3.2, distance) * (1. - smoothstep(0.35, 0.5, abs(up) / TALL));
    var light = unlit() * select(1., 1.25, snow);
    if (REPLAY) { light += own_lamps(p, normalize(-ray)) * 0.35; }
    return Drop(on_screen(corner), uv, vec4f(light, opacity), 0.);
}

// A drop that hits the ground, somewhere else each time.
fn splash(number: f32, uv: vec2f) -> Drop {
    const AREA: f32 = 24.;
    let life = frame.fall.w * 2.6 + cloud_hash(vec2f(number, 7.1));
    let turn = floor(life);
    let age = life - turn;
    let at = vec2f(cloud_hash(vec2f(number, turn + 3.7)), cloud_hash(vec2f(number + 51.3, turn))) * AREA;
    let off = nearest(at, vec2f(0., -3.), AREA) + vec2f(0., -3.);
    let radius = 0.025 + 0.085 * age;
    let p = vec3f(off.x + uv.x * radius, 0.03, off.y + uv.y * radius);
    let edge = 1. - smoothstep(0.36 * AREA, 0.5 * AREA, length(off - vec2f(0., -3.)));
    let opacity = 0.42 * (1. - age) * edge * (1. - smoothstep(18., 30., distance(p, frame.camera.xyz)));
    return Drop(project(p), uv, vec4f(unlit(), opacity), 1.);
}

@vertex
fn vs_fall(@builtin(vertex_index) i: u32, @builtin(instance_index) k: u32) -> Drop {
    let corner = array<u32, 6>(0u, 1u, 2u, 2u, 1u, 3u)[i];
    let uv = vec2f(f32(corner & 1u), f32(corner >> 1u)) * 2. - 1.;
    let number = f32(k);
    let seed = vec3f(cloud_hash(vec2f(number, 1.7)), cloud_hash(vec2f(number + 0.37, 23.1)), cloud_hash(vec2f(number + 0.71, 57.9)));
    let snow = cloud_hash(vec2f(number + 0.13, 91.3)) * (frame.fall.x + frame.fall.y) < frame.fall.y;
    // Every fourth drop shows where it lands.
    if (k % 4u == 3u && !snow) {
        return splash(number, uv);
    }
    return falling(seed, snow, uv);
}

@fragment
fn fs_fall(in: Drop) -> @location(0) vec4f {
    let r = length(in.uv);
    let streak = (1. - in.uv.x * in.uv.x) * (1. - in.uv.y * in.uv.y);
    let ring = smoothstep(0.45, 0.75, r) * (1. - smoothstep(0.80, 1., r));
    let a = saturate(in.light.a * select(streak, ring, in.ring > 0.5));
    return vec4f(finish(in.light.rgb) * a, a);
}
