// Resolve the opaque body only inside its projected rectangle. The rest
// of the scene is already drawn, including the independently moving wheels.
@group(0) @binding(0) var body_color: texture_2d<f32>;
@group(0) @binding(1) var body_depth: texture_2d<u32>;
@group(0) @binding(2) var<uniform> rect: vec4f;
@group(0) @binding(3) var body_lit: texture_2d<f32>;

struct Vertex {
    @builtin(position) clip: vec4f,
    @location(0) uv: vec2f,
    @location(1) @interpolate(flat) signals: u32,
}

@vertex
fn vertex(@builtin(vertex_index) i: u32) -> Vertex {
    let uv = vec2f(f32(i & 1u), f32((i >> 1u) & 1u));
    return Vertex(vec4f(rect.xy + uv * rect.zw, 0., 1.), uv, i >> 2u);
}

struct Pixel {
    @location(0) color: vec4f,
    @builtin(frag_depth) depth: f32,
}

fn sample_body(xy: vec2i, signals: u32) -> Pixel {
    let packed = textureLoad(body_depth, xy, 0).r;
    let bits = packed & 0x7fffffffu;
    var color = textureLoad(body_color, xy, 0);
    if (signals != 0u) {
        let lit = textureLoad(body_lit, xy, 0);
        let side = 1u + (packed >> 31u);
        color = select(color, lit, (signals & side) != 0u);
    }
    return Pixel(color, select(bitcast<f32>(bits), 1., bits == 0u));
}

@fragment
fn fragment(in: Vertex) -> Pixel {
    // Four quadrants of the current scene pixel. The crop itself stays
    // at the panel's full sample density across resolution changes.
    let xy = in.uv * vec2f(textureDimensions(body_color));
    let delta = 0.25 * fwidth(xy);
    let a = sample_body(vec2i(xy - delta), in.signals);
    let b = sample_body(vec2i(xy + vec2f(delta.x, -delta.y)), in.signals);
    let c = sample_body(vec2i(xy + vec2f(-delta.x, delta.y)), in.signals);
    let d = sample_body(vec2i(xy + delta), in.signals);
    let color = (a.color + b.color + c.color + d.color) * 0.25;
    let depth = min(min(a.depth, b.depth), min(c.depth, d.depth));
    return Pixel(color, depth);
}
