// Crowns of leaf cards (render/layers/canopy.rs). Quad 0 is the trunk, on the
// web without its branches, which are BOUGHS. Quad 1 is the shaded inside, the
// rest are cards spread over the crown by a
// low-discrepancy sequence: any prefix of it covers the crown evenly.
// The car's own pane draws `canopy_vertex`, the web `tree_vertex`.
@group(1) @binding(8) var leaf_map: texture_2d<f32>;
@group(1) @binding(9) var leaf_sampler: sampler;

const BROADLEAF = 0u;
const CYPRESS = 1u;
const CONIFER = 2u;
const ORNAMENTAL = 3u;
const BUSH = 4u;
const THICKET = 5u; // the edge of a wood: leaves hide the trunk

struct Leaf {
    @builtin(position) clip: vec4f,
    @location(0) world: vec3f,
    // On the web the sunlight on a card and across the trunk.
    @location(1) normal: vec3f,
    // Metres across and up the web's trunk.
    @location(2) uv: vec2f,
    // On the web the other light on a card.
    @location(3) tint: vec3f,
    // Quad (0 trunk, 1 inside, 2 card), veil before the car, height of the
    // tree and of its first fork.
    @location(4) @interpolate(flat) part: vec4f,
    // The air's colour and its share.
    @location(5) air: vec4f,
    @location(6) sunlit: f32,
    // How far each main branch leans across the view, metres.
    @location(7) @interpolate(flat) limbs: vec4f,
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
    // The web's: open to the sky 0..1, height, first fork, branches.
    open: f32,
    height: f32,
    fork: f32,
    limbs: vec4f,
}

// Bottom of the crown as a share of the height.
fn crown_base(species: u32) -> f32 {
    switch species {
        case CYPRESS: { return 0.04; }
        case CONIFER: { return 0.10; }
        case ORNAMENTAL: { return 0.34; }
        case BUSH: { return -0.22; }
        case THICKET: { return -0.30; }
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
    return hides(centre, radius, frame.camera.xyz, vec3f(0.0, 0.8, 0.0));
}

fn hides(centre: vec3f, radius: f32, eye: vec3f, car: vec3f) -> f32 {
    let ray = eye - car;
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
        let bough = select(0.0, 0.13, species == BROADLEAF || species == THICKET) * sin(turn * 2.0 + seed * 40.0) * cos(y * 4.0 + seed * 17.0);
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

// How a kind of tree grows. Broadleaves are planes, limes, maples and
// birches by their seed.
struct Habit {
    leaf: vec3f,
    bark: vec3f,
    // Bottom of the crown as a share of the height.
    base: f32,
    // How much narrower the top is than the middle, and the whole crown.
    taper: f32,
    wide: f32,
    // Twigs hang, 0..1.
    droop: f32,
}

fn habit(species: u32, seed: f32) -> Habit {
    let brown = vec3f(0.095, 0.078, 0.062);
    switch species {
        case CYPRESS: { return Habit(vec3f(0.024, 0.046, 0.022), brown, 0.04, 0.32, 1.0, 0.0); }
        case CONIFER: { return Habit(vec3f(0.025, 0.048, 0.027), vec3f(0.105, 0.072, 0.052), 0.10, 0.0, 1.0, 0.0); }
        case ORNAMENTAL: { return Habit(vec3f(0.052, 0.082, 0.032), brown, 0.32, 0.10, 1.0, 0.2); }
        case BUSH: { return Habit(vec3f(0.042, 0.072, 0.029), brown, -0.22, 0.10, 1.0, 0.1); }
        case THICKET: {
            var bushy = broadleaf(seed, brown);
            bushy.base = -0.30;
            return bushy;
        }
        default: { return broadleaf(seed, brown); }
    }
}

fn broadleaf(seed: f32, brown: vec3f) -> Habit {
    if (seed < 0.32) {
        return Habit(vec3f(0.050, 0.082, 0.030), vec3f(0.245, 0.228, 0.180), 0.32, 0.06, 1.0, 0.1);
    }
    if (seed < 0.62) {
        return Habit(vec3f(0.039, 0.072, 0.026), brown, 0.25, 0.30, 0.94, 0.25);
    }
    if (seed < 0.86) {
        return Habit(vec3f(0.034, 0.064, 0.027), vec3f(0.118, 0.104, 0.088), 0.28, 0.12, 1.0, 0.0);
    }
    return Habit(vec3f(0.058, 0.088, 0.036), vec3f(0.420, 0.408, 0.380), 0.26, 0.36, 0.74, 0.8);
}

const CLUMPS = 8u;
const BOUGHS = 63u; // canopy.rs has the same

// A direction of a low-discrepancy sequence over the sphere.
fn scattered(k: f32, seed: f32) -> vec3f {
    let y = 1.0 - 2.0 * fract(k * 0.7548777 + seed);
    let turn = 2.0 * PI * fract(k * 0.5698403 + seed * 7.0);
    let flat = sqrt(max(1.0 - y * y, 0.0));
    return vec3f(cos(turn) * flat, y, sin(turn) * flat);
}

// The smallest quad around the opaque texels of the spray (leaves.rs tests
// it), in half cards from its middle. Six tenths of the whole square: the
// rest would only run the shader to discard.
const SPRAY = array<vec2f, 4>(vec2f(-0.592, 1.195), vec2f(-0.888, -0.514), vec2f(0.413, -0.858), vec2f(1.083, 0.354));

// Leaf masses on main branches, each its own dome with a dark underside,
// in place of one shell.
fn tree_vertex(i: u32, place: vec4f, look: vec4f, toward_sun: bool) -> Corner {
    let quad = i / 4u;
    let corner = vec2f(select(-1.0, 1.0, (i & 3u) == 1u || (i & 3u) == 2u), select(-1.0, 1.0, (i & 3u) >= 2u));
    let species = u32(look.x);
    let seed = look.y;
    let kind = habit(species, seed);
    let height = place.z * look.w;
    let half_height = 0.5 * (1.0 - kind.base) * height;
    let size = vec3f(place.w * kind.wide, half_height, place.w * kind.wide);
    let foot = vec3f(place.x, lift_at(place.xy), place.y);
    let centre = foot + vec3f(0.0, height - half_height, 0.0);
    let toward = select(normalize(frame.camera.xyz - centre), frame.to_sun.xyz, toward_sun);
    let right = normalize(vec3f(toward.z, 0.0, -toward.x) + vec3f(1e-4, 0.0, 0.0));
    let up = cross(toward, right);
    var spray = SPRAY;
    let tight = spray[i & 3u];

    var out: Corner;
    out.uv = tight;
    out.spot = centre;
    out.quad = min(f32(quad), 2.0);
    out.radius = size.x;
    out.height = height;
    out.fork = height * max(kind.base, 0.0) * 0.86;
    if (quad == 0u || quad == BOUGHS) {
        out.quad = 0.0;
        let top = select(height * (max(kind.base, 0.0) + 0.55 * (1.0 - kind.base)), 0.0, species == BUSH || species == THICKET);
        // fs_canopy cuts the stem and the branches out of these. Below the
        // first fork a narrow quad will do: they are mostly air, and in a
        // wood nothing else runs for as many pixels.
        let bare = toward_sun || species == CONIFER || species == CYPRESS || top <= 0.0;
        let fork = select(0.92 * out.fork, top, bare);
        let stem = max(1.7 * trunk_width(height), 0.0025 * distance(frame.camera.xyz, foot));
        let width = select(select(stem, trunk_width(height), toward_sun), select(0.62 * size.x, 0.0, bare), quad == BOUGHS);
        let ends = select(vec2f(-0.05, fork), vec2f(fork, top), quad == BOUGHS);
        out.uv = vec2f(corner.x * width, select(ends.x, ends.y, corner.y > 0.0));
        out.world = foot + right * out.uv.x + vec3f(0.0, out.uv.y, 0.0);
        out.normal = right;
        out.tint = kind.bark * (0.85 + 0.3 * fract(seed * 9.1));
        // Fixed to the tree: they swing past each other as the car drives by.
        let turn = 2.0 * PI * (vec4f(0.0, 0.27, 0.52, 0.76) + seed * 3.0);
        let reach = select(vec4f(0.50, 0.42, 0.55, 0.36) * size.x, vec4f(0.0), species == CONIFER || species == CYPRESS);
        out.limbs = (cos(turn) * right.x + sin(turn) * right.z) * reach;
    } else if (quad == 1u) {
        // The crown's outline from this height of view, behind the cards.
        let reach = length(vec2f(half_height * up.y, size.x * length(up.xz))) * select(0.84, 0.66, species == CONIFER);
        // A conifer's is a cone, which the quad around a spray doesn't fit.
        let at = select(tight, corner, species == CONIFER);
        var across = size.x * select(0.80, 0.92, species == CYPRESS) * (1.0 - 0.8 * kind.taper * at.y);
        if (species == CONIFER) {
            across *= select(1.0, 0.10, corner.y > 0.0);
        }
        out.uv = at;
        out.world = centre - toward * (0.12 * size.x) + right * (at.x * across) + up * (at.y * reach);
        out.normal = normalize(right * at.x * 0.6 + up * at.y * 0.6 + toward * 0.6);
        out.tint = kind.leaf;
        out.open = mix(0.20, 0.42, at.y * 0.5 + 0.5);
    } else {
        let card = quad - 2u;
        let k = f32(card);
        let grown = saturate(look.z - k);
        // Its place in the crown, in shares of the crown's size.
        var at: vec3f;
        var normal: vec3f;
        var stretch = mix(vec2f(1.0), vec2f(0.72, 1.35), kind.droop);
        var roll = 6.2832 * (1.0 - kind.droop) * (fract(k * 0.618 + seed * 3.0) - 0.5);
        var clump = vec3f(0.0);
        var share = 1.0;
        if (species == CONIFER) {
            // Whorls of boughs that reach out and sag, shorter to the top.
            let y = floor((1.0 - sqrt(fract(k * 0.7548777 + seed))) * 9.0 + 0.5) / 9.0;
            let turn = 2.0 * PI * fract(k * 0.5698403 + seed * 7.0);
            let out_from = vec3f(cos(turn), 0.0, sin(turn));
            let reach = (0.05 + 0.80 * (1.0 - y)) * (0.82 + 0.36 * fract(k * 0.381 + seed));
            at = out_from * reach * 0.72 + vec3f(0.0, 1.9 * y - 0.98, 0.0);
            normal = normalize(out_from + vec3f(0.0, 0.7, 0.0));
            clump = at + vec3f(0.0, 0.05, 0.0);
            let lean = vec2f(dot(out_from, right), -0.32 - 0.5 * max(dot(out_from, toward), 0.0));
            roll = atan2(lean.y, lean.x);
            stretch = vec2f(1.15, 0.62);
            share = 1.22 - 0.80 * y;
        } else if (species == CYPRESS) {
            // A flame of upright boughs.
            let way = scattered(k, seed);
            at = way * vec3f(0.55, 0.80, 0.55) * (1.0 - vec3f(0.32, 0.0, 0.32) * way.y);
            normal = way;
            clump = at;
            roll = 0.5 * (fract(k * 0.618 + seed * 3.0) - 0.5);
            stretch = vec2f(1.0, 2.6);
        } else {
            let j = f32(card % CLUMPS);
            var limb = scattered(j, seed);
            // More of them high up, and some reach farther than others.
            limb.y = mix(limb.y, 1.0, 0.16);
            let far = 0.44 + 0.18 * fract(j * 0.43 + seed * 11.0);
            clump = limb * far * vec3f(1.0 - kind.taper * limb.y, 1.0, 1.0 - kind.taper * limb.y);
            var way = limb;
            if (card >= CLUMPS) {
                way = normalize(scattered(k, seed * 3.0) + limb * 0.75 + vec3f(0.0, 0.25, 0.0));
            }
            at = clump + way * 0.34;
            normal = normalize(way * 1.1 + limb * 0.5 + vec3f(0.0, 0.15, 0.0));
        }
        let facing = smoothstep(-0.70, -0.30, dot(normalize(at / size), toward));
        let half = min(0.38 * sqrt(size.x * half_height), 0.60 * size.x) * pow(44.0 / max(look.z, 5.0), 0.36)
            * (0.82 + 0.36 * fract(k * 0.381 + seed)) * share * grown * facing;
        let s = sin(roll);
        let c = cos(roll);
        let leaning = tight * stretch;
        let turned = vec2f(leaning.x * c - leaning.y * s, leaning.x * s + leaning.y * c);
        let middle = centre + at * size;
        let bend = right * turned.x + up * turned.y;
        out.world = middle + bend * half;
        // Scattered, so the edge of a shadow breaks up among the cards.
        out.spot = middle + (fract(vec3f(k) * vec3f(0.819, 0.671, 0.550) + seed) - 0.5) * size * 0.9;
        out.normal = normalize(normal + bend * 0.45 + toward * 0.10);
        // Darker inside the crown, under each mass and low in the tree for
        // photographic depth rather than uniform bright canopies.
        let inside = (out.world - centre) / size;
        let dome = (out.world.y - centre.y) / size.y - clump.y;
        out.open = mix(0.32, 1.0, smoothstep(0.30, 1.05, length(inside)))
            * mix(0.44, 1.0, smoothstep(-0.45, 0.38, dome)) * mix(0.56, 1.0, saturate(0.5 + 0.5 * inside.y));
        let hue = fract(f32(card % CLUMPS) * 0.291 + seed * 5.0);
        out.tint = kind.leaf * mix(vec3f(0.84, 0.90, 0.96), vec3f(1.14, 1.08, 0.92), hue)
            * mix(vec3f(0.88, 0.94, 1.06), vec3f(1.10, 1.04, 0.90), fract(seed * 23.7));
    }
    // As in `canopy_vertex`: it hides neither the car nor the lens.
    // Measured with the crown squeezed to a ball: a tall one beside the road
    // is not in the way.
    let squeeze = vec3f(1.0, size.x / half_height, 1.0);
    let eye = frame.camera.xyz * squeeze;
    let near = distance(eye, centre * squeeze) - size.x;
    if (!toward_sun) {
        out.veil = max(hides(centre * squeeze, size.x, eye, vec3f(0.0, 0.8, 0.0) * squeeze), 1.0 - smoothstep(0.8, 2.6, near));
        if (near < 0.8) {
            out.world = foot;
        }
    }
    return out;
}

// Half the width of a trunk above its flare, metres.
fn trunk_width(height: f32) -> f32 {
    return 0.03 + 0.013 * min(height, 12.0) + 0.005 * max(height - 12.0, 0.0);
}

fn corner_of(i: u32, place: vec4f, look: vec4f, toward_sun: bool) -> Corner {
    if (REPLAY) {
        return tree_vertex(i, place, look, toward_sun);
    }
    return canopy_vertex(i, place, look, toward_sun);
}

@vertex
fn vs_canopy(@builtin(vertex_index) i: u32, @location(0) place: vec4f, @location(1) look: vec4f) -> Leaf {
    // A smaller crown in the batch used to shade zero-area cards, including
    // two shadow lookups per vertex. Keep the trunk and inner crown.
    if (i / 4u >= 2u + u32(ceil(look.z)) && i / 4u != BOUGHS) {
        var skipped: Leaf;
        skipped.clip = vec4f(2., 2., 2., 1.);
        return skipped;
    }
    let c = corner_of(i, place, look, false);
    var out = Leaf(project(c.world), c.world, c.normal, c.uv, c.tint, vec4f(c.quad, c.veil, c.height, c.fork), vec4f(air(c.world), skyline_haze(c.world, c.world.y)), 1.0, c.limbs);
    // Here and not per pixel: cards overlap many times over.
    if (c.quad > 0.5) {
        // From outside the crown, or its own cards would speckle it.
        // Leaves scatter light into a shadow: never black, never a hard line.
        let spot = c.spot + frame.to_sun.xyz * c.radius * 1.3;
        let apart = vec3f(0.0, c.radius * 0.3, 0.0);
        out.sunlit = 0.28 + 0.36 * (sun_visibility(spot + apart, c.normal) + sun_visibility(spot - apart, c.normal));
        if (REPLAY) {
            let albedo = over_photo(c.tint);
            out.normal = albedo * leaf_sun(c.normal, c.world, c.open) * out.sunlit;
            out.tint = albedo * leaf_fill(c.normal, c.world) * c.open;
        }
    }
    return out;
}

@vertex
fn vs_canopy_shadow(@builtin(vertex_index) i: u32, @location(0) place: vec4f, @location(1) look: vec4f) -> Shade {
    if (i / 4u >= 2u + u32(ceil(look.z))) {
        return Shade(vec4f(2., 2., 2., 1.), vec2f(0.), 0.);
    }
    let c = corner_of(i, place, look, true);
    return Shade(frame.shadow * vec4f(c.world, 1.0), c.uv, c.quad);
}

fn outside(part: f32, uv: vec2f, cover: f32) -> bool {
    return (part > 1.5 && cover < 0.5) || (part > 0.5 && part < 1.5 && dot(uv, uv) > 1.0);
}

@fragment
fn fs_canopy_shadow(in: Shade) {
    let leaf = textureSample(leaf_map, leaf_sampler, in.uv * 0.5 + 0.5);
    if (REPLAY) {
        // Holes in the inside too: they let flecks of sun through.
        if (in.quad > 0.5 && leaf.b < 0.5) {
            discard;
        }
    } else if (outside(in.quad, in.uv, leaf.r)) {
        discard;
    }
}

// The web's sunlight on leaves: scattered around the lit side, and warm
// translucency through thin outer leaves standing against the sun.
fn leaf_sun(n: vec3f, world: vec3f, open: f32) -> vec3f {
    let sun = frame.to_sun.xyz;
    let wrap = saturate((dot(n, sun) + 0.20) / 1.20);
    let against = saturate(dot(normalize(world - frame.camera.xyz), sun));
    let through = (0.08 + 0.58 * against * against * against) * open * open;
    return frame.sun.rgb / PI * (wrap * mix(0.28, 1.05, open) + through * vec3f(1.15, 1.24, 0.38));
}

// Over a photo: its muted, darker green.
fn over_photo(albedo: vec3f) -> vec3f {
    if (frame.scenery.y < 0.5) {
        return mix(vec3f(dot(albedo, vec3f(0.3, 0.6, 0.1))), albedo, 0.7) * 0.55;
    }
    return albedo;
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
    return albedo * (direct + leaf_fill(n, in.world));
}

// Everything but the sun.
fn leaf_fill(n: vec3f, world: vec3f) -> vec3f {
    let eye = normalize(frame.camera.xyz - world);
    let fill = mix(frame.ground.rgb, frame.sky.rgb, saturate(n.y * 0.5 + 0.5 + 0.35 * frame.scenery.w));
    let sky = sky_average() * frame.sky.w * 0.7;
    let edge = 1.0 - saturate(dot(n, eye));
    let rim = frame.sky.rgb * edge * edge * (0.25 + 1.35 * frame.scenery.w) * saturate(0.55 + 0.45 * n.y);
    // Low beams cut off below the crown: the road throws some back up.
    let low = vec3f(world.x, min(world.y, 0.62 + 0.07 * world.y), world.z);
    // Large crowns close by have nothing behind them to stand out from.
    let close = 1.0 - smoothstep(12.0, 45.0, distance(frame.camera.xyz, world));
    return fill * (1.0 + (2.9 + 1.5 * close) * frame.scenery.w) + sky + rim + headlights(low, n) * 0.8;
}

// The web's trunk and four main branches, cut out of one quad. `pixel` is
// its footprint: they never get thinner, or they would flicker.
fn trunk(in: Leaf, pixel: f32) -> vec3f {
    let y = in.uv.y;
    let height = in.part.z;
    let fork = in.part.w;
    let least = 0.55 * pixel;
    let stem = trunk_width(height);
    // Share of the way across, -1..1, of the part this pixel is on.
    var across = in.uv.x / max(stem * (1.1 - 0.75 * y / height + 0.55 * exp2(-5.0 * max(y, 0.0))), least);
    let bough = (vec4f(y) - fork * vec4f(0.92, 1.0, 1.12, 1.26)) / max(0.42 * height, 0.1);
    let from_bough = (vec4f(in.uv.x) - in.limbs * sqrt(max(bough, vec4f(0.0)))) / max(stem * (0.62 - 0.45 * bough), vec4f(least));
    for (var i = 0u; i < 4u; i++) {
        if (bough[i] > 0.0 && abs(from_bough[i]) < abs(across)) {
            across = from_bough[i];
        }
    }
    if (abs(across) > 1.0) {
        discard;
    }
    let right = normalize(in.normal);
    let n = normalize(right * across + vec3f(-right.z, 0.0, right.x) * sqrt(1.0 - across * across));
    var bark = in.tint;
    let near = 1.0 - smoothstep(0.02, 0.07, pixel);
    if (near > 0.0) {
        let seed = in.limbs.x * 7.0;
        let pale = smoothstep(0.18, 0.26, bark.g);
        let furrows = cloud_noise(vec2f(across * 4.0 + seed, y * 2.6)) - 0.5;
        // Flakes of a plane, scars of a birch.
        let scars = smoothstep(0.60, 0.72, cloud_noise(vec2f(across * 1.6 + seed, y * 6.5)));
        bark *= 1.0 + near * mix(1.1 * furrows, 0.3 * furrows - 0.55 * scars, pale);
    }
    // In the crown's own shade.
    return env_lit(bark * mix(1.0, 0.42, smoothstep(0.75, 1.35, y / max(fork, 0.1))), n, in.world);
}

@fragment
fn fs_canopy(in: Leaf) -> @location(0) vec4f {
    let leaf = textureSample(leaf_map, leaf_sampler, in.uv * 0.5 + 0.5);
    let pixel = fwidth(in.uv.x);
    let core = REPLAY && in.part.x < 1.5 && dot(in.uv, in.uv) < 0.30;
    if (REPLAY && in.part.x > 0.5 && !core && leaf.b < 0.5) {
        discard;
    }
    if (!REPLAY && outside(in.part.x, in.uv, leaf.r)) {
        discard;
    }
    let grid = fract(52.9829189 * fract(dot(floor(in.clip.xy), vec2f(0.06711056, 0.00583715))));
    if (grid < in.part.y) {
        discard;
    }
    if (REPLAY) {
        if (in.part.x < 0.5) {
            return leaf_out(trunk(in, pixel), in);
        }
        // Upper leaves of a spray catch the sun, those below sit in deeper shade.
        return leaf_out(in.tint * (0.36 + 0.92 * leaf.a) + in.normal * (0.14 + 1.85 * leaf.a * leaf.a), in);
    }
    let n = normalize(in.normal);
    if (in.part.x < 0.5) {
        return leaf_out(env_lit(in.tint, n, in.world), in);
    }
    var albedo = in.tint;
    if (in.part.x > 1.5) {
        albedo *= 0.52 + 0.78 * leaf.g;
    }
    return leaf_out(leaf_light(over_photo(albedo), n, in), in);
}

fn leaf_out(color: vec3f, in: Leaf) -> vec4f {
    return vec4f(finish(mix(color, in.air.rgb, in.air.w)), 1.0);
}

struct Contact {
    @builtin(position) clip: vec4f,
    @location(0) world: vec3f,
    @location(1) uv: vec2f,
    // Strength, metres to the rim.
    @location(2) @interpolate(flat) blob: vec2f,
}

@vertex
fn vs_contact(@builtin(vertex_index) i: u32, @location(0) place: vec4f, @location(1) look: vec4f) -> Contact {
    let uv = vec2f(select(-1.0, 1.0, i == 1u || i == 2u || i == 4u), select(-1.0, 1.0, i == 2u || i >= 4u));
    var out: Contact;
    out.uv = uv;
    let reach = place.w * 1.12 + 0.25;
    let ground = place.xy + uv * reach;
    out.world = vec3f(ground.x, 0.03 + clear_of(lift_at(ground)), ground.y);
    out.blob = vec2f(0.46 * look.w * smoothstep(5.0, 9.0, look.z), reach);
    out.clip = project(out.world);
    return out;
}

@fragment
fn fs_contact(in: Contact) -> @location(0) vec4f {
    let shade = saturate(1.0 - dot(in.uv, in.uv));
    var dark = shade * sqrt(shade);
    if (REPLAY) {
        // Darkest where the trunk meets the ground.
        let trunk = length(in.uv) * in.blob.y;
        dark = 0.85 * dark + 0.75 * shade * exp2(-5.0 * trunk * trunk);
    }
    return vec4f(0.0, 0.0, 0.0, in.blob.x * dark * (1.0 - haze(in.world)));
}
