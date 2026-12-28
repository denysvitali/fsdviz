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
    // The photo is already exposed. Haze takes over toward the horizon.
    return written(mix(tone(haze_colour(d)), sky(d, 0.0), smoothstep(-0.01, 0.14, d.y)) * mix(1.0, frame.canopy.z, 0.5));
}
