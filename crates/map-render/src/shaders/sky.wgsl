// The sky, and the land beyond the last tile: no edge of the world.
struct SkyOut {
    @builtin(position) clip: vec4f,
    @location(0) ray: vec3f,
}

@vertex
fn vs_sky(@builtin(vertex_index) i: u32) -> SkyOut {
    let p = vec2f(f32((i << 1u) & 2u), f32(i & 2u)) * 2.0 - 1.0;
    var out: SkyOut;
    // Depth 0 is infinitely far.
    out.clip = vec4f(p, 0.0, 1.0);
    let q = frame.unclip * vec4f(p, 1.0, 1.0);
    out.ray = q.xyz / q.w;
    return out;
}

// Fair-weather cumulus on one level, thinning toward the horizon.
fn clouds(d: vec3f, behind: vec3f) -> vec3f {
    if (d.y < 0.015) { return behind; }
    let at = (frame.ground * vec4f(0.0, 0.0, 0.0, 1.0)).xz * 0.00016 + d.xz / (d.y + 0.12) * 1.9;
    let foot = frame.look.z * 1.9 / ((d.y + 0.12) * (d.y + 0.12));
    let broad = noise4(at * 0.9 + 3.0, foot * 0.9);
    let puffs = noise4(at * 2.7 + broad.zw * 0.5, foot * 2.7);
    let fine = noise4(at * 7.9, foot * 7.9);
    let body = broad.x * 0.58 + puffs.x * 0.27 + fine.x * 0.15;
    let cover = smoothstep(0.575, 0.70, body);
    if (cover <= 0.0) { return behind; }
    let shade = noise4((at + frame.sun.xz * 0.13) * 2.7 + broad.zw * 0.5, foot * 2.7).x;
    let light = clamp(0.80 + 0.75 * (puffs.x - shade) - 0.30 * smoothstep(0.62, 0.86, body), 0.4, 1.0);
    let c = mix(vec3f(0.60, 0.68, 0.80), vec3f(1.12, 1.09, 1.04), light);
    return mix(behind, c, cover * smoothstep(0.03, 0.22, d.y) * 0.86);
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
    return vec4f(c * (SUN * frame.sun.y + ambient(vec3f(0.0, 1.0, 0.0))), t);
}

@fragment
fn fs_sky(in: SkyOut) -> @location(0) vec4f {
    let d = normalize(in.ray);
    let ground = land(d);
    if (ground.w > 0.0) { return finished(ground.rgb, d * ground.w); }
    var c = sky(d);
    let disc = dot(d, frame.sun.xyz);
    c += vec3f(5.0, 4.5, 3.6) * smoothstep(0.99992, 0.99997, disc);
    c = clouds(d, c);
    return encoded(mix(haze_colour(d), c, smoothstep(-0.005, 0.075, d.y)));
}
