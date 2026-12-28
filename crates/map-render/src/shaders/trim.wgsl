// Boxes in front of walls (trim.rs).
struct Block {
    // From steps about its middle to metres about the eye.
    place: mat4x4f,
    // Metres to a step.
    step: vec4f,
}

@group(2) @binding(0) var<uniform> block: Block;

struct TrimOut {
    @builtin(position) clip: vec4f,
    @location(0) rel: vec3f,
    @location(1) normal: vec3f,
    @location(2) rgb: vec3f,
    // Metres up from the middle, and 1 for louvres.
    @location(3) slats: vec2f,
}

@vertex
fn vs_trim(@location(0) corner: vec4f, @location(1) normal: vec4f, @location(2) at: vec4i, @location(3) size: vec4u, @location(4) rgb: vec4u) -> TrimOut {
    let yaw = f32(at.w) / 65536.0 * 2.0 * PI;
    // The size's last is signed.
    let slope = f32((i32(size.w) << 16u) >> 16u) / 65536.0 * 2.0 * PI;
    let right = vec3f(cos(yaw), 0.0, sin(yaw));
    let out_ = vec3f(-right.z, 0.0, right.x);
    let tall = vec3f(0.0, cos(slope), 0.0) - out_ * sin(slope);
    let face = out_ * cos(slope) + vec3f(0.0, sin(slope), 0.0);
    let p = corner.xyz * 0.5 * vec3f(size.xyz) * 0.001;
    let fine = vec3f(vec3u(rgb.a >> 1u, rgb.a >> 3u, rgb.a >> 5u) & vec3u(3u)) * 0.25;
    let local = (vec3f(at.xyz) + fine) * block.step.x + right * p.x + tall * p.y + face * p.z;
    var out: TrimOut;
    out.rel = (block.place * vec4f(local, 1.0)).xyz;
    out.normal = (block.place * vec4f(right * normal.x + tall * normal.y + face * normal.z, 0.0)).xyz;
    out.rgb = linear(vec3f(rgb.rgb) / 255.0);
    out.slats = vec2f(p.y, f32(rgb.a & 1u));
    out.clip = frame.clip * vec4f(out.rel, 1.0);
    return out;
}

@fragment
fn fs_trim(in: TrimOut) -> @location(0) vec4f {
    dithered(in.clip);
    var albedo = in.rgb;
    if (in_the_way(in.rel, in.clip.xy) || driven_through(in.rel)) { discard; }
    if (in.slats.y > 0.5) {
        let wide = fwidth(in.slats.x) / 0.09;
        let t = fract(in.slats.x / 0.09);
        albedo *= mix(select(0.62 + 0.38 * t, 0.38, t < 0.2), 0.76, smoothstep(0.2, 0.6, wide));
    }
    return finished(lit(albedo, normalize(in.normal), in.rel, 1.0), in.rel);
}
