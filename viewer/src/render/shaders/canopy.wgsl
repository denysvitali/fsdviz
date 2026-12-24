// Crowns of leaf cards (render/layers/canopy.rs). Quad 0 is the trunk,
// quad 1 the shaded inside, the rest are cards spread over the crown by a
// low-discrepancy sequence: any prefix of it covers the crown evenly.
@group(1) @binding(8) var leaf_map: texture_2d<f32>;
@group(1) @binding(9) var leaf_sampler: sampler;

const BROADLEAF = 0u;
const CYPRESS = 1u;
const CONIFER = 2u;
const ORNAMENTAL = 3u;
const BUSH = 4u;

struct Leaf {
    @builtin(position) clip: vec4f,
    @location(0) world: vec3f,
    @location(1) normal: vec3f,
    @location(2) uv: vec2f,
    @location(3) tint: vec3f,
    // Quad (0 trunk, 1 inside, 2 card), veil before the car.
    @location(4) @interpolate(flat) part: vec2f,
    // The air's colour and its share.
    @location(5) air: vec4f,
    @location(6) sunlit: f32,
}

struct Shade {
    @builtin(position) clip: vec4f,
    @location(0) uv: vec2f,
    @location(1) @interpolate(flat) quad: f32,
}

// A corner of a card.
struct Corner {
    world: vec3f,
    normal: vec3f,
    uv: vec2f,
    tint: vec3f,
    quad: f32,
    veil: f32,
    // Where this card asks for shade, and the reach of the crown.
    spot: vec3f,
    radius: f32,
}

// Bottom of the crown as a share of the height.
fn crown_base(species: u32) -> f32 {
    switch species {
        case CYPRESS: { return 0.04; }
        case CONIFER: { return 0.10; }
        case ORNAMENTAL: { return 0.34; }
        case BUSH: { return -0.22; }
        default: { return 0.25; }
    }
}

// Radius at y (-1 bottom, 1 top) as a share of the widest.
fn crown_width(species: u32, y: f32) -> f32 {
    let round = sqrt(max(1.0 - y * y, 0.0));
    switch species {
        case CYPRESS: { return round * (1.0 - 0.32 * y); }
        case CONIFER: { return 0.04 + 0.94 * (0.5 - 0.5 * y); }
        default: { return round * (1.0 - 0.12 * y); }
    }
}

fn crown_colour(species: u32, seed: f32) -> vec3f {
    // Hue drifts from blue-green to a warm olive between neighbours.
    let drift = fract(seed * 7.3);
    switch species {
        case CYPRESS: { return mix(vec3f(0.040, 0.125, 0.062), vec3f(0.062, 0.150, 0.060), drift); }
        case CONIFER: { return mix(vec3f(0.052, 0.135, 0.070), vec3f(0.078, 0.168, 0.066), drift); }
        case ORNAMENTAL: { return mix(vec3f(0.130, 0.205, 0.078), vec3f(0.180, 0.222, 0.088), drift); }
        case BUSH: { return mix(vec3f(0.080, 0.160, 0.072), vec3f(0.122, 0.182, 0.074), drift); }
        default: { return mix(vec3f(0.076, 0.165, 0.076), vec3f(0.138, 0.196, 0.078), drift); }
    }
}

// Share of the crown to dissolve where it hides the car from the camera.
fn veil(centre: vec3f, radius: f32) -> f32 {
    let car = vec3f(0.0, 0.8, 0.0);
    let ray = frame.camera.xyz - car;
    let t = clamp(dot(centre - car, ray) / dot(ray, ray), 0.0, 1.0);
    let gap = distance(centre, car + ray * t) - radius;
    return 0.86 * (1.0 - smoothstep(0.3, 1.6, gap));
}

fn canopy_vertex(i: u32, place: vec4f, look: vec4f, toward_sun: bool) -> Corner {
    let quad = i / 4u;
    let corner = vec2f(select(-1.0, 1.0, (i & 3u) == 1u || (i & 3u) == 2u), select(-1.0, 1.0, (i & 3u) >= 2u));
    let species = u32(look.x);
    let seed = look.y;
    let height = place.z * look.w;
    let radius = place.w;
    let base = crown_base(species);
    let half_height = 0.5 * (1.0 - base) * height;
    let foot = vec3f(place.x, lift_at(place.xy), place.y);
    let centre = foot + vec3f(0.0, height - half_height, 0.0);
    let toward = select(normalize(frame.camera.xyz - centre), frame.to_sun.xyz, toward_sun);
    let right = normalize(vec3f(toward.z, 0.0, -toward.x) + vec3f(1e-4, 0.0, 0.0));
    let up = cross(toward, right);

    var out: Corner;
    out.uv = corner;
    out.spot = centre;
    let through = select(veil(centre, max(radius, half_height * 0.7)), 0.0, toward_sun);
    out.quad = min(f32(quad), 2.0);
    out.radius = radius;
    let colour = crown_colour(species, seed);
    if (quad == 0u) {
        let top = height * (max(base, 0.0) + 0.3 * (1.0 - base));
        let width = select(0.018 * height + 0.03, 0.0, species == BUSH) * select(1.25, 0.8, corner.y > 0.0);
        out.world = foot + right * (corner.x * width) + vec3f(0.0, select(-0.05, top, corner.y > 0.0), 0.0);
        out.normal = right * corner.x + toward * 0.6;
        out.tint = vec3f(0.120, 0.088, 0.064) * select(1.0, 0.45, corner.y > 0.0);
    } else if (quad == 1u) {
        // The crown's outline from this height of view.
        let reach = length(vec2f(half_height * up.y, radius * length(up.xz))) * 0.80;
        var across = radius * select(0.78, 0.92, species == CYPRESS);
        if (species == CONIFER) {
            across *= select(1.0, 0.10, corner.y > 0.0);
            out.uv = corner * 0.7;
        }
        out.world = centre + right * (corner.x * across) + up * (corner.y * reach);
        out.normal = normalize(right * corner.x * 0.6 + up * corner.y * 0.6 + toward * 0.6);
        out.tint = colour * mix(0.42, 0.60, corner.y * 0.5 + 0.5);
    } else {
        let k = f32(quad - 2u);
        let spread = fract(k * 0.7548777 + seed);
        let turn = 2.0 * PI * fract(k * 0.5698403 + seed * 7.0);
        let y = select(spread * 2.0 - 1.0, 1.0 - 2.0 * sqrt(spread), species == CONIFER);
        // Large boughs swell the round crowns unevenly.
        let bough = select(0.0, 0.13, species == BROADLEAF) * sin(turn * 2.0 + seed * 40.0) * cos(y * 4.0 + seed * 17.0);
        let reach = crown_width(species, y) * (1.0 + bough);
        let shell = vec3f(cos(turn) * reach, y, sin(turn) * reach);
        let outward = normalize(shell / vec3f(radius, half_height, radius));
        // The k-th card fades in as detail rises; the others make room.
        let count = look.z;
        let grown = saturate(count - k);
        let facing = smoothstep(-0.62, -0.25, dot(outward, toward));
        let taper = select(1.0, 1.18 - 0.72 * spread_top(y), species == CONIFER);
        // Slim crowns keep a smooth edge.
        let size = min(0.47 * sqrt(radius * half_height), 0.72 * radius) * pow(44.0 / max(count, 5.0), 0.36)
            * (0.84 + 0.32 * fract(k * 0.381 + seed)) * taper * grown * facing;
        // A cypress is a flame of upright boughs.
        let slim = species == CYPRESS;
        let roll = select(6.2832, 0.5, slim) * (fract(k * 0.618 + seed * 3.0) - 0.5);
        let stretched = corner * vec2f(1.0, select(1.0, 2.6, slim));
        let turned = vec2f(stretched.x * cos(roll) - stretched.y * sin(roll), stretched.x * sin(roll) + stretched.y * cos(roll));
        let middle = centre + shell * vec3f(radius, half_height, radius) * select(vec3f(0.80), vec3f(0.55, 0.80, 0.55), slim);
        let bend = right * turned.x + up * turned.y;
        out.world = middle + bend * size;
        // Scattered, so the edge of a shadow breaks up among the cards.
        let stray = fract(vec3f(k) * vec3f(0.819, 0.671, 0.550) + seed) - 0.5;
        out.spot = middle + stray * vec3f(radius, half_height, radius) * 0.9;
        out.normal = normalize(outward + (right * corner.x + up * corner.y) * 0.45 + toward * 0.15);
        // Shade gathers low in the crown; the top catches the sky.
        let level = saturate((out.world.y - (height - 2.0 * half_height)) / (2.0 * half_height));
        out.tint = colour * mix(0.56, 1.24, level) * (0.86 + 0.28 * fract(k * 0.273 + seed * 5.0));
    }
    // Nothing right in front of the lens. It dissolves on the way there.
    let near = distance(frame.camera.xyz, centre) - max(radius, half_height);
    if (!toward_sun) {
        out.veil = max(through, 1.0 - smoothstep(0.8, 2.6, near));
        if (near < 0.8) {
            out.world = foot;
        }
    }
    return out;
}

fn spread_top(y: f32) -> f32 {
    return 0.5 + 0.5 * y;
}

@vertex
fn vs_canopy(@builtin(vertex_index) i: u32, @location(0) place: vec4f, @location(1) look: vec4f) -> Leaf {
    let c = canopy_vertex(i, place, look, false);
    var out = Leaf(frame.view_proj * vec4f(c.world, 1.0), c.world, c.normal, c.uv, c.tint, vec2f(c.quad, c.veil), vec4f(air(c.world), haze(c.world)), 1.0);
    // Here and not per pixel: cards overlap many times over.
    if (c.quad > 0.5) {
        // From outside the crown, or its own cards would speckle it.
        // Leaves scatter light into a shadow: never black, never a hard line.
        let spot = c.spot + frame.to_sun.xyz * c.radius * 1.3;
        let apart = vec3f(0.0, c.radius * 0.3, 0.0);
        out.sunlit = 0.28 + 0.36 * (sun_visibility(spot + apart, c.normal) + sun_visibility(spot - apart, c.normal));
    }
    return out;
}

@vertex
fn vs_canopy_shadow(@builtin(vertex_index) i: u32, @location(0) place: vec4f, @location(1) look: vec4f) -> Shade {
    let c = canopy_vertex(i, place, look, true);
    return Shade(frame.shadow * vec4f(c.world, 1.0), c.uv, c.quad);
}

fn outside(part: f32, uv: vec2f, cover: f32) -> bool {
    return (part > 1.5 && cover < 0.5) || (part > 0.5 && part < 1.5 && dot(uv, uv) > 1.0);
}

@fragment
fn fs_canopy_shadow(in: Shade) {
    if (outside(in.quad, in.uv, textureSample(leaf_map, leaf_sampler, in.uv * 0.5 + 0.5).r)) {
        discard;
    }
}

// Leaves pass some light on: a wide wrap, a glow against the sun, and a
// brighter rim from the sky that lifts crowns off the night's ground.
fn leaf_light(albedo: vec3f, n: vec3f, in: Leaf) -> vec3f {
    let sun = frame.to_sun.xyz;
    let eye = normalize(frame.camera.xyz - in.world);
    let wrap = saturate((dot(n, sun) + 0.4) / 1.4);
    let behind = saturate(-dot(eye, sun));
    let glow = behind * behind * (0.25 + 0.75 * saturate(1.0 - dot(n, eye)));
    let direct = frame.sun.rgb / PI * in.sunlit * (0.85 * wrap * wrap + glow * vec3f(0.60, 0.62, 0.24));
    let fill = mix(frame.ground.rgb, frame.sky.rgb, saturate(n.y * 0.5 + 0.5 + 0.35 * frame.scenery.w));
    let sky = sky_average() * frame.sky.w * 0.7;
    let edge = 1.0 - saturate(dot(n, eye));
    let rim = frame.sky.rgb * edge * edge * (0.25 + 1.35 * frame.scenery.w) * saturate(0.55 + 0.45 * n.y);
    // Low beams cut off below the crown: the road throws some back up.
    let low = vec3f(in.world.x, min(in.world.y, 0.62 + 0.07 * in.world.y), in.world.z);
    // Large crowns close by have nothing behind them to stand out from.
    let close = 1.0 - smoothstep(12.0, 45.0, distance(frame.camera.xyz, in.world));
    return albedo * (direct + fill * (1.0 + (2.9 + 1.5 * close) * frame.scenery.w) + sky + rim + headlights(low, n) * 0.8);
}

@fragment
fn fs_canopy(in: Leaf) -> @location(0) vec4f {
    let leaf = textureSample(leaf_map, leaf_sampler, in.uv * 0.5 + 0.5);
    if (outside(in.part.x, in.uv, leaf.r)) {
        discard;
    }
    let grid = fract(52.9829189 * fract(dot(floor(in.clip.xy), vec2f(0.06711056, 0.00583715))));
    if (grid < in.part.y) {
        discard;
    }
    let n = normalize(in.normal);
    if (in.part.x < 0.5) {
        return leaf_out(env_lit(in.tint, n, in.world), in);
    }
    var albedo = in.tint;
    if (in.part.x > 1.5) {
        albedo *= 0.52 + 0.78 * leaf.g;
    }
    if (frame.scenery.y < 0.5) {
        // Over a photo: its muted, darker green.
        albedo = mix(vec3f(dot(albedo, vec3f(0.3, 0.6, 0.1))), albedo, 0.7) * 0.55;
    }
    return leaf_out(leaf_light(albedo, n, in), in);
}

fn leaf_out(color: vec3f, in: Leaf) -> vec4f {
    return vec4f(finish(mix(color, in.air.rgb, in.air.w)), 1.0);
}

struct Contact {
    @builtin(position) clip: vec4f,
    @location(0) world: vec3f,
    @location(1) uv: vec2f,
    @location(2) @interpolate(flat) strength: f32,
}

@vertex
fn vs_contact(@builtin(vertex_index) i: u32, @location(0) place: vec4f, @location(1) look: vec4f) -> Contact {
    let uv = vec2f(select(-1.0, 1.0, i == 1u || i == 2u || i == 4u), select(-1.0, 1.0, i == 2u || i >= 4u));
    var out: Contact;
    out.uv = uv;
    let ground = place.xy + uv * (place.w * 1.12 + 0.25);
    out.world = vec3f(ground.x, 0.03 + clear_of(lift_at(ground)), ground.y);
    out.strength = 0.46 * look.w * smoothstep(5.0, 9.0, look.z);
    out.clip = frame.view_proj * vec4f(out.world, 1.0);
    return out;
}

@fragment
fn fs_contact(in: Contact) -> @location(0) vec4f {
    let shade = saturate(1.0 - dot(in.uv, in.uv));
    return vec4f(0.0, 0.0, 0.0, in.strength * shade * sqrt(shade) * (1.0 - haze(in.world)));
}
