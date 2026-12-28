// The inspector's colours and lines. Appended to tile.wgsl.
fn hue(h: f32) -> vec3f {
    return clamp(abs(fract(h + vec3f(0.0, 0.667, 0.333)) * 6.0 - 3.0) - 1.0, vec3f(0.0), vec3f(1.0));
}

@fragment
fn fs_debug(in: TileOut) -> @location(0) vec4f {
    let n = upright(in);
    let shade = 0.55 + 0.45 * max(dot(n, frame.sun.xyz), 0.0);
    var c = vec3f(0.5);
    switch u32(frame.look.w) {
        case 1u: { c = mix(vec3f(0.6), hue(tile.look.x * 0.31), 0.65) * (0.85 + 0.3 * tile.look.y); }
        case 2u: { c = mix(vec3f(0.35 + 0.3 * fract(f32(in.kind.x) * 0.37)), hue(f32(in.kind.x) * 0.618), 0.7); }
        default: { return vec4f(n * 0.5 + 0.5, 1.0); }
    }
    return vec4f(c * shade, 1.0);
}

@vertex
fn vs_wire(@location(0) a: vec4u) -> @builtin(position) vec4f {
    var clip = frame.clip * vec4f(place(a), 1.0);
    clip.z *= 1.0008;
    return unless_finer(clip, a.z);
}

@fragment
fn fs_wire() -> @location(0) vec4f {
    return vec4f(0.02, 0.05, 0.08, 0.55);
}

struct LineOut {
    @builtin(position) clip: vec4f,
    @location(0) colour: vec4f,
}

// A quad along each segment, `ends.w` pixels wide.
@vertex
fn vs_line(@builtin(vertex_index) i: u32, @location(0) a: vec3f, @location(1) b: vec4f, @location(2) colour: vec4f) -> LineOut {
    var p = frame.clip * vec4f(a, 1.0);
    var q = frame.clip * vec4f(b.xyz, 1.0);
    // Cut at the near plane: w is the distance ahead.
    let near = 0.05;
    if (p.w < near && q.w > near) { p = mix(p, q, (near - p.w) / (q.w - p.w)); }
    if (q.w < near && p.w > near) { q = mix(q, p, (near - q.w) / (p.w - q.w)); }
    let wide = length(vec3f(frame.clip[0].x, frame.clip[1].x, frame.clip[2].x));
    let tall = length(vec3f(frame.clip[0].y, frame.clip[1].y, frame.clip[2].y));
    let aspect = wide / tall;
    let d = (q.xy / q.w - p.xy / p.w) / vec2f(aspect, 1.0);
    let side = normalize(vec2f(-d.y, d.x) + vec2f(1e-7, 0.0)) * vec2f(aspect, 1.0);
    // The height of a pixel in clip space.
    let pixel = tall * frame.look.z;
    var out: LineOut;
    out.clip = select(p, q, (i & 1u) == 1u);
    out.clip = vec4f(out.clip.xy + side * (select(-1.0, 1.0, i >= 2u) * b.w * 0.5 * pixel * out.clip.w), out.clip.z * 1.001, out.clip.w);
    out.colour = colour;
    return out;
}

@fragment
fn fs_line(in: LineOut) -> @location(0) vec4f {
    return in.colour;
}
