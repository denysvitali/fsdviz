// The sky, and the land beyond the last tile: no edge of the world.
struct SkyOut {
    @builtin(position) clip: vec4f,
    @location(0) ray: vec3f,
}

@vertex
fn vs_sky(@builtin(vertex_index) i: u32) -> SkyOut {
    let p = vec2f(f32((i << 1u) & 2u), f32(i & 2u)) * 2.0 - 1.0;
    var out: SkyOut;
    out.clip = vec4f(p, frame.host.w, 1.0);
    let q = frame.unclip * vec4f(p, 1.0, 1.0);
    out.ray = q.xyz / q.w;
    return out;
}

fn land(d: vec3f) -> vec4f {
    // Where the ray meets a sphere this far below.
    let above = max(frame.look.x, 1.0);
    let q = d.y * d.y - 2.0 * above / EARTH;
    if (d.y >= 0.0 || q <= 0.0) { return vec4f(0.0); }
    let t = EARTH * (-d.y - sqrt(q));
    let p = (frame.ground * vec4f(d * t, 1.0)).xz;
    let foot = frame.look.z * t / max(-d.y, 0.02);
    let wide = noise4(p / 900.0, foot / 900.0);
    let near = noise4(p / 170.0 + wide.zw, foot / 170.0);
    var c = mix(vec3f(0.135, 0.180, 0.066), vec3f(0.235, 0.235, 0.125), 0.12 + near.x * 0.4 + wide.y * 0.2);
    c = mix(c, vec3f(0.060, 0.100, 0.044), 0.7 * smoothstep(0.55, 0.63, wide.x * 0.6 + near.y * 0.4));
    // Where the ground opens for the sight of the host's car, there is earth.
    if (frame.sight.w > 0.0) { c = mix(c, vec3f(0.060, 0.052, 0.044), smoothstep(0.08, 0.16, -d.y)); }
    return vec4f(c * (frame.sunlight.rgb * frame.sun.y + ambient(vec3f(0.0, 1.0, 0.0))), t);
}

@fragment
fn fs_sky(in: SkyOut) -> @location(0) vec4f {
    dithered(in.clip);
    let d = normalize(in.ray);
    let ground = land(d);
    if (ground.w > 0.0) { return finished(ground.rgb, d * ground.w); }
    if (frame.host.z > 1.5) { discard; }
    // Air fills more of a view along the horizon than one overhead.
    let clouds = sky(d, 0.0);
    let share = smoothstep(-0.01, 0.105, d.y) * (1.0 - 0.72 * exp(-6.0 * max(0.0, d.y)));
    let sky_light = mix(haze_colour(d), clouds, share) + shafts(d, 76.0);
    return written(tone(sky_light * mix(1.0, frame.canopy.z, 0.45)));
}

// Light scattered around a bright lens. Only map lamps produce these
// instances. The depth test keeps them behind the buildings and foliage.
struct Glow {
    @builtin(position) clip: vec4f,
    @location(0) uv: vec2f,
    @location(1) @interpolate(flat) light: vec2f,
}

@vertex
fn vs_glow(@builtin(vertex_index) i: u32, @location(0) lens: vec4f) -> Glow {
    let j = array<u32, 6>(0u, 1u, 2u, 2u, 1u, 3u)[i];
    let uv = 2.0 * vec2f(f32(j & 1u), f32(j >> 1u)) - 1.0;
    if ((frame.clip * vec4f(lens.xyz, 1.0)).w <= 0.35) { return Glow(); }
    let distance = max(length(lens.xyz), 0.45);
    let toward = -lens.xyz / distance;
    let axis = vec3f(toward.z, 0.0, -toward.x);
    let right = axis / max(0.0001, length(axis));
    let width = min(max(1.03, distance * 0.033), 12.0 * max(0.123, distance * frame.look.z));
    let point = lens.xyz + toward * 0.19 + (uv.x * right + uv.y * cross(toward, right)) * width;
    let size = max(0.123, distance * frame.look.z);
    let visible = mix(1.0, 0.095 + 0.385 * max(0.0, lens.w), smoothstep(0.0, 0.34, toward.y));
    let fade = select(1.0 - smoothstep(470.0, 900.0, distance), 1.0 - smoothstep(105.0, 170.0, distance), lens.w < 0.0);
    let power = select(frame.sunlight.w, mix(0.46, 0.9, frame.dome.w), lens.w < 0.0) * visible * fade * 0.123 / size;
    return Glow(frame.clip * vec4f(point, 1.0), uv, vec2f(power, size / width));
}

@fragment
fn fs_glow(in: Glow) -> @location(0) vec4f {
    let r2 = dot(in.uv, in.uv);
    let edge = saturate(1.0 - r2);
    let lens = exp2(-1.65 * r2 / (in.light.y * in.light.y));
    let glow = (2.7 * lens + 0.24 * edge / (1.0 + 19.0 * r2)) * edge * in.light.x;
    let around = 0.25 * frame.haze.rgb + 0.008;
    return vec4f(encoded(around + glow * vec3f(1.0, 0.72, 0.39)).rgb - encoded(around).rgb, 0.0);
}

// A lens seen in the mirror is a bright small source. Draw it against
// the reflected scene's depth, *before* the waves scatter it. The air
// around a street light must not be reflected as another camera flare.
@vertex
fn vs_lens(@builtin(vertex_index) i: u32, @location(0) lens: vec4f) -> Glow {
    let eye = vec3f(0.0, 2.0 * frame.canopy.w, 0.0);
    let distance = length(lens.xyz - eye);
    if (lens.y <= frame.canopy.w || lens.w < 0.0 || distance > 900.0) { return Glow(); }
    let j = array<u32, 6>(0u, 1u, 2u, 2u, 1u, 3u)[i];
    let uv = 2.0 * vec2f(f32(j & 1u), f32(j >> 1u)) - 1.0;
    let toward = (eye - lens.xyz) / max(distance, 0.01);
    let axis = vec3f(toward.z, 0.0, -toward.x);
    let right = axis / max(0.0001, length(axis));
    let radius = max(0.39, distance * 0.0066);
    let point = lens.xyz + toward * 0.21 + (uv.x * right + uv.y * cross(toward, right)) * radius * 2.5;
    let attenuation = (1.0 - smoothstep(470.0, 900.0, distance)) * 0.26 / (radius * radius);
    return Glow(frame.clip * vec4f(point, 1.0), uv, vec2f(attenuation * frame.sunlight.w, lens.w));
}

@fragment
fn fs_lens(in: Glow) -> @location(0) vec4f {
    let strength = exp2(-8.5 * dot(in.uv, in.uv)) * in.light.x;
    let colour = mix(vec3f(1.0, 0.82, 0.59), vec3f(1.0, 0.64, 0.33), in.light.y);
    return vec4f(strength * colour, 0.0);
}
