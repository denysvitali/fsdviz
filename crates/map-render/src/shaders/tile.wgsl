// Meshes of a tile. pack.rs describes the vertex.
struct Tile {
    // North-west, north-east, south-west and south-east at a height all tiles
    // of the pass share, and the way up at each.
    corner: array<vec4f, 4>,
    up: array<vec4f, 4>,
    look: vec4f,
    // x: the tile's base above that height, millimetres. Neighbours add it to
    // theirs in whole numbers, so that they meet without a rounding between.
    base: vec4i,
}

@group(2) @binding(0) var<uniform> tile: Tile;

struct TileOut {
    @builtin(position) clip: vec4f,
    @location(0) rel: vec3f,
    @location(1) site: vec3f,
    @location(2) normal: vec3f,
    @location(3) uv: vec2f,
    // Blends between runs that share a face, as distant land does.
    @location(4) rgb: vec3f,
    // Material, seed, storeys, and bits: 1 for a blind wall, 2 for a colour
    // of its own.
    @location(5) @interpolate(flat) kind: vec4u,
}

const GRASS = 2u;
const WOODLAND = 3u;
const FARMLAND = 4u;
const SAND = 5u;
const ROCK = 6u;
const WATER = 7u;
const ASPHALT = 8u;
const PAVING = 9u;
const KERB = 10u;
const GRAVEL = 11u;
const PAINT_WHITE = 12u;
const PAINT_YELLOW = 13u;
const PAINT_RED = 14u;
const FACADE = 15u;
const WALL = 16u;
const ROOF_TILE = 17u;
const ROOF_FLAT = 18u;
const CONCRETE = 19u;
const RAIL = 20u;
const BALLAST = 21u;
const PITCH = 22u;
const TUNNEL_LINING = 23u;
const METAL = 24u;

// As TileId::place in map-format.
fn place(a: vec4u) -> vec3f {
    let u = (f32(a.x & 0xfffffu) - 491520.0) / 65536.0;
    let v = (f32(a.y & 0xfffffu) - 491520.0) / 65536.0;
    let h = f32(i32((a.x >> 20u) | ((a.y >> 20u) << 12u)) - 4194304 + tile.base.x) * 0.001;
    let nw = tile.corner[0].xyz + tile.up[0].xyz * h;
    let ne = tile.corner[1].xyz + tile.up[1].xyz * h;
    let sw = tile.corner[2].xyz + tile.up[2].xyz * h;
    let se = tile.corner[3].xyz + tile.up[3].xyz * h;
    // Not mix(): some GPUs miss the far end by a rounding, and neighbours
    // would no longer meet exactly.
    return (nw * (1.0 - u) + ne * u) * (1.0 - v) + (sw * (1.0 - u) + se * u) * v;
}

fn unpack_normal(bits: u32) -> vec3f {
    let e = vec2f(f32(bits & 1023u), f32((bits >> 10u) & 1023u)) / 511.5 - 1.0;
    var n = vec3f(e.x, 1.0 - abs(e.x) - abs(e.y), e.y);
    let t = max(-n.y, 0.0);
    n.x += select(t, -t, n.x >= 0.0);
    n.z += select(t, -t, n.z >= 0.0);
    return normalize(n);
}

@vertex
fn vs_tile(@location(0) a: vec4u, @location(1) b: u32) -> TileOut {
    var out: TileOut;
    out.rel = place(a);
    out.clip = frame.clip * vec4f(out.rel, 1.0);
    let material = (a.z >> 20u) & 31u;
    // Paint lies a hair above the asphalt. Bring it nearer by a share of the
    // distance, which works at every distance and on every backend.
    if (material >= PAINT_WHITE && material <= PAINT_RED) { out.clip.z *= 1.0004; }
    out.site = (frame.ground * vec4f(out.rel, 1.0)).xyz;
    out.normal = unpack_normal(a.z);
    out.uv = vec2f(f32(b & 0xffffu) / 256.0, f32(b >> 16u) / 1024.0);
    out.rgb = unpack_rgb(a.w);
    out.kind = vec4u(material, a.z >> 25u, (a.w >> 24u) & 63u, ((a.w >> 30u) & 1u) | select(0u, 2u, (a.w & 0xffffffu) != 0u));
    return out;
}

@vertex
fn vs_tile_shadow(@location(0) a: vec4u) -> @builtin(position) vec4f {
    return frame.clip * vec4f(place(a), 1.0);
}

// The pixel's size on the surface, metres: its longer side, tamed so that
// ground seen at a flat angle keeps some detail.
fn footprint(rel: vec3f) -> f32 {
    let x = length(dpdx(rel));
    let y = length(dpdy(rel));
    return max(max(min(x, y), max(x, y) * 0.55), 0.0005);
}

fn tint(in: TileOut, plain: vec3f) -> vec3f {
    return select(plain, in.rgb, in.kind.w >= 2u);
}

// Toward the viewer: thin things have one face. The ground is only seen from
// above, but a smooth normal can point away near a crest.
fn upright(in: TileOut) -> vec3f {
    let n = normalize(in.normal);
    if (in.kind.x < FACADE && in.kind.x != KERB) { return n; }
    return select(n, -n, dot(n, in.rel) > 0.0);
}

// ------------------------------------------------------------------ ground

fn speckle(p: vec2f, size: f32, foot: f32) -> f32 {
    return patches(p, size, foot) + 0.7 * patches(p.yx + 11.3, size * 2.7, foot);
}

fn asphalt(p: vec2f, foot: f32) -> vec3f {
    let wear = 0.17 * patches(p, 7.3, foot) + 0.13 * patches(p.yx, 1.9, foot);
    return vec3f(0.118, 0.121, 0.128) * (1.0 + wear + 0.34 * speckle(p, 0.013, foot) + 0.16 * patches(p, 0.09, foot));
}

fn slabs(p: vec2f, size: vec2f, foot: f32) -> vec2f {
    let row = floor(p.y / size.y);
    let along = p.x / size.x + 0.5 * fract(row * 0.5) * 2.0;
    let at = vec2f(fract(along), fract(p.y / size.y));
    let edge = min(min(at.x, 1.0 - at.x) * size.x, min(at.y, 1.0 - at.y) * size.y);
    let seen = 1.0 - smoothstep(0.06, 0.20, foot);
    let joint = (1.0 - smoothstep(0.006, 0.010 + foot, edge)) * min(1.0, 0.016 / foot) * seen;
    return vec2f(joint, (hash(vec2f(floor(along), row)) - 0.5) * seen);
}

fn paving(p: vec2f, foot: f32) -> vec3f {
    let s = slabs(p, vec2f(0.8, 0.5), foot);
    let stain = 0.13 * patches(p, 2.7, foot) + 0.10 * patches(p, 0.6, foot);
    return vec3f(0.345, 0.332, 0.308) * (1.0 + stain + 0.15 * s.y + 0.16 * speckle(p, 0.02, foot)) * (1.0 - 0.42 * s.x);
}

// Soft patches of several sizes, each turned: one alone shows its grid.
fn meadow(p: vec2f, foot: f32) -> f32 {
    let q = vec2f(0.8 * p.x - 0.6 * p.y, 0.6 * p.x + 0.8 * p.y);
    let r = vec2f(0.28 * p.x + 0.96 * p.y, 0.28 * p.y - 0.96 * p.x);
    return 0.75 * patches(q, 71.0, foot) + 0.6 * patches(p, 23.0, foot) + 0.45 * patches(r, 9.1, foot) + 0.35 * patches(q, 3.7, foot);
}

fn grass(p: vec2f, foot: f32) -> vec3f {
    let broad = meadow(p, foot);
    let tufts = patches(p, 0.43, foot) + 0.8 * patches(p.yx, 0.15, foot);
    let blades = speckle(p, 0.035, foot);
    let c = mix(vec3f(0.078, 0.148, 0.040), vec3f(0.158, 0.200, 0.066), clamp(0.42 + 0.9 * broad + 0.5 * patches(p, 1.7, foot), 0.0, 1.0));
    return c * (1.0 + 0.30 * tufts + 0.55 * blades + 0.16 * broad);
}

fn water(in: TileOut, colour: vec3f, foot: f32) -> vec3f {
    let p = in.site.xz;
    let d = length(in.rel);
    // Ripples on a swell, calmer than they are fine.
    let e = 0.12;
    var slope = vec2f(0.0);
    for (var i = 0u; i < 3u; i++) {
        let size = array<f32, 3>(4.3, 1.1, 0.31)[i];
        let q = p / size + vec2f(1.7, 0.3) * f32(i) + 0.35 * p.yx / size;
        let f = foot / size;
        if (f > 1.2) { continue; }
        let h = noise(q, f);
        slope += vec2f(noise(q + vec2f(e, 0.0), f) - h, noise(q + vec2f(0.0, e), f) - h) / e * array<f32, 3>(0.045, 0.05, 0.05)[i] * (1.0 - smoothstep(0.4, 1.2, f));
    }
    let view = in.rel / d;
    let m = normalize(vec3f(slope.x, 1.0, slope.y));
    var mirror = reflect(view, m);
    mirror.y = abs(mirror.y) + 0.02;
    let glance = 1.0 - max(dot(-view, m), 0.0);
    let fresnel = 0.025 + 0.72 * glance * glance * glance * glance * glance;
    let broad = patches(p, 60.0, foot) + 0.7 * patches(p, 17.0, foot);
    let deep = colour * (1.0 + 0.35 * broad);
    let sun = sunlit(in.rel, vec3f(0.0, 1.0, 0.0));
    let glint = pow(max(dot(normalize(mirror), frame.sun.xyz), 0.0), 220.0) * 3.0 * sun;
    return deep * (0.75 + 0.75 * sun) * 1.15 + sky(normalize(mirror)) * fresnel + SUN * glint * fresnel * 4.0;
}

// Land coloured from an aerial photo, metres to a pixel. Crowns grow where it
// is dark green, more so on slopes too steep to farm.
fn distant(in: TileOut, p: vec2f, foot: f32) -> vec3f {
    let c = in.rgb;
    let green = smoothstep(0.02, 0.35, (c.g - max(c.r, c.b)) / max(c.g, 0.01));
    let wood = clamp(green * (1.0 - smoothstep(0.10, 0.24, luma(c))) + 0.7 * smoothstep(0.10, 0.35, 1.0 - in.normal.y) * green, 0.0, 1.0);
    let q = vec2f(0.8 * p.x - 0.6 * p.y, 0.6 * p.x + 0.8 * p.y);
    let crowns = patches(p, 7.0, foot) + 0.8 * patches(q, 13.0, foot) + 0.7 * patches(q, 31.0, foot) + 0.5 * patches(p, 83.0, foot);
    return c * 1.12 * mix(vec3f(1.0 + 0.35 * meadow(p, foot)), mix(vec3f(0.80, 0.92, 0.82), vec3f(1.06, 1.05, 0.92), 0.5 + 0.5 * crowns) * (1.0 + 0.85 * crowns), wood);
}

fn ground_albedo(in: TileOut, foot: f32) -> vec3f {
    let p = in.site.xz;
    switch in.kind.x {
        case ASPHALT: { return asphalt(p, foot) * select(vec3f(1.0), in.rgb / 0.12, in.kind.w >= 2u); }
        case PAVING: { return paving(p, foot) * select(vec3f(1.0), in.rgb / 0.33, in.kind.w >= 2u); }
        case KERB: {
            return tint(in, vec3f(0.385, 0.38, 0.365)) * (1.0 + 0.22 * speckle(p, 0.02, foot) + 0.12 * patches(p, 1.1, foot));
        }
        case GRASS: { return grass(p, foot) * select(vec3f(1.0), in.rgb / 0.14, in.kind.w >= 2u); }
        case WOODLAND: {
            let broad = patches(p, 11.0, foot) + 0.6 * patches(p, 3.1, foot);
            return mix(vec3f(0.052, 0.082, 0.030), vec3f(0.115, 0.105, 0.055), clamp(0.45 + broad, 0.0, 1.0)) * (1.0 + 0.7 * speckle(p, 0.06, foot));
        }
        case FARMLAND: {
            let field = patches(p, 90.0, foot);
            let rows = sin((p.x * 0.8 + p.y * 0.6) * 8.4) * (1.0 - smoothstep(0.12, 0.35, foot));
            return mix(vec3f(0.205, 0.215, 0.085), vec3f(0.290, 0.235, 0.130), clamp(0.5 + field, 0.0, 1.0)) * (1.0 + 0.09 * rows + 0.3 * speckle(p, 0.09, foot) + 0.12 * patches(p, 14.0, foot));
        }
        case SAND: { return tint(in, vec3f(0.52, 0.44, 0.31)) * (1.0 + 0.10 * patches(p, 2.0, foot) + 0.22 * speckle(p, 0.02, foot)); }
        case ROCK: {
            return tint(in, vec3f(0.27, 0.262, 0.25)) * (1.0 + 0.45 * patches(p + in.site.y, 3.7, foot) + 0.35 * patches(p, 0.7, foot) + 0.25 * speckle(p, 0.05, foot));
        }
        case GRAVEL: { return tint(in, vec3f(0.355, 0.325, 0.28)) * (1.0 + 0.15 * patches(p, 3.0, foot) + 0.6 * speckle(p, 0.022, foot)); }
        case BALLAST: { return vec3f(0.215, 0.195, 0.175) * (1.0 + 0.2 * patches(p, 2.2, foot) + 0.95 * speckle(p, 0.045, foot)); }
        case PITCH: {
            return tint(in, vec3f(0.115, 0.235, 0.085)) * (1.0 + 0.10 * sign(sin(p.x * 0.9)) * (1.0 - smoothstep(1.0, 3.0, foot)) + 0.25 * speckle(p, 0.04, foot));
        }
        default: {
            let broad = meadow(p, foot);
            let fine = 1.0 + 0.22 * patches(p, 0.5, foot) + 0.4 * speckle(p, 0.04, foot);
            if (in.kind.w >= 2u) { return distant(in, p, foot) * fine; }
            return mix(vec3f(0.135, 0.180, 0.066), vec3f(0.235, 0.235, 0.125), clamp(0.40 + broad, 0.0, 1.0)) * fine;
        }
    }
}

fn painted(in: TileOut, foot: f32) -> vec3f {
    let p = in.site.xz;
    var c = vec3f(0.80, 0.80, 0.77);
    if (in.kind.x == PAINT_YELLOW) { c = vec3f(0.86, 0.53, 0.035); }
    if (in.kind.x == PAINT_RED) { c = vec3f(0.42, 0.080, 0.055); }
    // Worn through to the stones here and there.
    let worn = smoothstep(0.13, 0.42, patches(p, 0.8, foot) * 0.75 + patches(p, 0.06, foot) * 0.7 + 0.10);
    return mix(c * (1.0 + 0.12 * speckle(p, 0.015, foot) + 0.07 * patches(p, 1.3, foot)), asphalt(p, foot), 0.38 * worn);
}

@fragment
fn fs_ground(in: TileOut) -> @location(0) vec4f {
    let foot = footprint(in.rel);
    let n = upright(in);
    let lake = vec3f(0.018, 0.080, 0.098);
    if (in.kind.x == WATER) { return finished(water(in, tint(in, lake), foot), in.rel); }
    var albedo: vec3f;
    if (in.kind.x >= PAINT_WHITE && in.kind.x <= PAINT_RED) {
        albedo = painted(in, foot);
    } else {
        albedo = ground_albedo(in, foot);
    }
    var c = lit(albedo, n, in.rel, 1.0);
    if (in.kind.x == 1u && in.kind.w >= 2u) {
        // Dark and perfectly level in the photo is a lake.
        let wet = smoothstep(0.9997, 0.99997, n.y) * (1.0 - smoothstep(0.06, 0.10, luma(in.rgb)));
        if (wet > 0.0) { c = mix(c, water(in, lake, foot), wet); }
    }
    if (in.kind.x == ASPHALT) {
        // A dull mirror of the low sky at flat angles.
        let view = normalize(in.rel);
        let glance = 1.0 - max(dot(-view, n), 0.0);
        c += HORIZON * 0.11 * pow(glance, 6.0);
    }
    return finished(c, in.rel);
}

// --------------------------------------------------------------- buildings

struct Bay {
    // Whole numbers of the bay and storey, and metres within them from the
    // bay's middle and the floor.
    cell: vec2f,
    p: vec2f,
    aa: vec2f,
    seed: f32,
}

fn glass(in: TileOut, n: vec3f, up: f32, pick: f32) -> vec3f {
    let view = normalize(in.rel);
    // Panes are never quite in one plane.
    let bent = normalize(n + vec3f(pick - 0.5, 0.0, fract(pick * 7.0) - 0.5) * 0.05);
    let mirror = reflect(view, bent);
    let glance = 1.0 - abs(dot(view, n));
    let room = mix(vec3f(0.030, 0.036, 0.042), vec3f(0.10, 0.095, 0.085), pick * pick) * (1.25 - 0.6 * up);
    // Below the horizon it mirrors the houses across the street.
    let seen = mix(vec3f(0.16, 0.16, 0.155), sky(vec3f(mirror.x, max(mirror.y, 0.0), mirror.z)), smoothstep(-0.02, 0.16, mirror.y));
    return room + seen * (0.17 + 0.6 * glance * glance * glance);
}

struct Front {
    albedo: vec3f,
    // Light that doesn't depend on the sun.
    glow: vec3f,
}

const BAY: f32 = 2.9;
const STOREY: f32 = 3.05;

fn shopfront(in: TileOut, n: vec3f, b: Bay, wall: vec3f) -> Front {
    let unit = floor(b.cell.x / 2.0);
    let open = boxed(vec2f(abs(b.p.x), b.p.y), vec2f(-1.0, 0.32), vec2f(BAY * 0.5 - 0.16, 2.35), b.aa);
    let bars = max(1.0 - smoothstep(0.03, 0.03 + b.aa.x, abs(b.p.x)), 1.0 - smoothstep(0.03, 0.03 + b.aa.y, abs(b.p.y - 1.95)));
    let hue = hash3(unit, 1.0, b.seed);
    let sign = mix(mix(vec3f(0.07, 0.09, 0.11), vec3f(0.28, 0.06, 0.05), step(0.55, hue)), vec3f(0.05, 0.16, 0.12), step(0.8, hue));
    var out: Front;
    out.albedo = mix(wall * 0.66, sign, within(b.p.y, 2.48, 2.86, b.aa.y));
    let pick = hash3(b.cell.x, 2.0, b.seed);
    // Shelves and lamps, seen dimly.
    let goods = 0.6 + 0.8 * noise(vec2f(in.uv.x * 9.0, b.p.y * 3.0) + 40.0 * b.seed, max(b.aa.x * 6.0, b.aa.y * 6.0));
    out.glow = (glass(in, n, b.p.y / 2.4, pick) + vec3f(0.16, 0.125, 0.085) * goods * smoothstep(2.4, 0.6, b.p.y)) * open * (1.0 - 0.85 * bars);
    out.albedo = mix(out.albedo, vec3f(0.06) * bars, open);
    return out;
}

fn facade(in: TileOut, n: vec3f) -> Front {
    let seed = f32(in.kind.y);
    let soft = max(fwidth(in.uv) * vec2f(BAY, STOREY), vec2f(0.0015));
    let storeys = f32(in.kind.z);
    let h = in.uv.y;
    let wall = tint(in, vec3f(0.62, 0.56, 0.46));
    let grey = luma(wall);

    // Rain and dust: darker at the foot, streaked, and shaded by the eaves.
    var plaster = wall * (1.0 + 0.10 * (noise(vec2f(in.uv.x * 1.7 + seed, h * 0.6), soft.x) - 0.5) + 0.05 * (noise(in.uv * vec2f(9.0, 21.0), max(soft.x, soft.y) * 7.0) - 0.5));
    plaster *= mix(0.80, 1.0, smoothstep(0.0, 0.45, h));
    let below = (storeys - h) * STOREY;
    if (below > 0.0) { plaster *= mix(0.66, 1.0, smoothstep(0.0, 0.55, below)); }
    var out = Front(plaster, vec3f(0.0));
    // A stone plinth.
    out.albedo = mix(out.albedo, vec3f(grey) * vec3f(0.60, 0.575, 0.54), 1.0 - smoothstep(0.17 - soft.y * 0.4, 0.17 + soft.y * 0.4, h));
    if ((in.kind.w & 1u) == 1u || h > storeys) { return out; }

    var b: Bay;
    b.cell = floor(in.uv);
    b.p = (in.uv - b.cell) * vec2f(BAY, STOREY) - vec2f(BAY * 0.5, 0.0);
    b.aa = soft * 0.6;
    b.seed = seed;
    let style = hash(vec2f(seed, 7.0));
    let blurred = max(soft.x / BAY, soft.y / STOREY);
    let detail = 1.0 - smoothstep(0.22, 0.55, blurred);
    let business = storeys >= 6.0 && style > 0.72;
    let shops = storeys >= 3.0 && style > 0.30 && b.cell.y < 0.5;
    let average = select(plaster * 0.78 + vec3f(0.012, 0.016, 0.022), plaster * 0.42 + vec3f(0.05, 0.065, 0.08), business || shops);
    if (detail <= 0.0) { return Front(average, vec3f(0.0)); }

    // A moulding at each floor of the taller ones.
    if (storeys >= 3.0) {
        let lip = select(0.0, 1.0, b.cell.y > 0.5);
        out.albedo *= 1.0 + lip * (0.10 * within(b.p.y, 0.0, 0.12, b.aa.y) - 0.13 * within(b.p.y, STOREY - 0.09, STOREY + 1.0, b.aa.y));
    }
    let pick = hash3(b.cell.x, b.cell.y, seed);
    if (shops) {
        out = shopfront(in, n, b, out.albedo);
    } else {
        let door = b.cell.y < 0.5 && !business && hash3(b.cell.x, 5.0, seed) > 0.80;
        let blank = !business && !door && pick > 0.93;
        let french = b.cell.y > 0.5 && !business && fract(style * 9.0) > 0.55;
        var wide = 0.50 + 0.16 * fract(style * 5.0);
        var foot = 0.92;
        var head = 2.36;
        if (business) { wide = BAY * 0.5 - 0.14; foot = 0.75; head = 2.6; }
        if (french) { foot = 0.12; }
        if (door) { wide = 0.58; foot = 0.02; head = 2.2; }
        let lo = vec2f(-wide, foot);
        let hi = vec2f(wide, head);
        let shown = select(1.0, 0.0, blank);
        // Surround, sill, and the sill's shadow.
        let rim = boxed(b.p, lo - vec2f(0.12, 0.0), hi + vec2f(0.12, 0.13), b.aa) * shown;
        out.albedo = mix(out.albedo, mix(wall, vec3f(0.72, 0.70, 0.66), 0.62), rim * step(0.35, fract(style * 3.3)));
        out.albedo *= 1.0 + shown * (0.22 * boxed(b.p, vec2f(-wide - 0.16, foot - 0.09), vec2f(wide + 0.16, foot), b.aa) - 0.25 * boxed(b.p, vec2f(-wide - 0.12, foot - 0.20), vec2f(wide + 0.12, foot - 0.09), b.aa)) * select(1.0, 0.0, door || french);
        // Shutters on homes of a few floors.
        if (storeys <= 5.0 && fract(style * 13.0) < 0.62 && !door && !business) {
            let leaf = boxed(vec2f(abs(b.p.x) - wide, b.p.y), vec2f(0.04, foot), vec2f(0.04 + wide * 0.86, head), b.aa) * shown;
            let hue = fract(style * 17.0);
            var paint = mix(vec3f(0.050, 0.130, 0.085), vec3f(0.20, 0.10, 0.055), step(0.42, hue));
            paint = mix(paint, vec3f(0.30, 0.33, 0.34), step(0.74, hue));
            let slats = 1.0 - 0.25 * step(0.5, fract(b.p.y / 0.085)) * (1.0 - smoothstep(0.02, 0.05, soft.y));
            out.albedo = mix(out.albedo, paint * slats, leaf);
        }
        let opening = boxed(b.p, lo, hi, b.aa) * shown;
        let inner = boxed(vec2f(abs(b.p.x), b.p.y), vec2f(0.028, foot + 0.07), vec2f(wide - 0.07, head - 0.07), b.aa);
        // Blinds, drawn to all heights.
        let blind = max(0.0, hash3(b.cell.x, b.cell.y, seed + 3.0) - 0.55) * 1.7;
        let drawn = smoothstep(-b.aa.y, b.aa.y, b.p.y - mix(head, foot, blind));
        // The reveal shades the top and the sun's side.
        let reveal = mix(0.55, 1.0, smoothstep(0.0, 0.26, head - b.p.y));
        if (door) {
            out.albedo = mix(out.albedo, mix(vec3f(0.13, 0.075, 0.045), vec3f(0.10, 0.12, 0.125), step(0.5, style)) * (0.8 + 0.35 * inner) * reveal, opening);
        } else {
            let pane = inner * (1.0 - drawn);
            let frame_paint = select(vec3f(0.62, 0.61, 0.58), vec3f(0.13, 0.14, 0.15), business || fract(style * 11.0) > 0.7);
            let solid = mix(frame_paint, vec3f(0.55, 0.54, 0.50) * (1.0 - 0.18 * step(0.5, fract(b.p.y / 0.06)) * (1.0 - smoothstep(0.015, 0.04, soft.y))), inner);
            out.albedo = mix(out.albedo, solid * reveal * (1.0 - pane), opening);
            out.glow = glass(in, n, (b.p.y - foot) / (head - foot), pick) * reveal * opening * pane;
        }
        // Balconies: a slab and a railing before some of the windows.
        if (french && storeys >= 3.0 && fract(style * 21.0) > 0.45 && hash3(b.cell.x, 11.0, seed) > 0.35) {
            let rail = boxed(b.p, vec2f(-1.3, 0.1), vec2f(1.3, 1.02), b.aa);
            let posts = mix(0.42, within(abs(fract(b.p.x / 0.12) - 0.5), 0.0, 0.14, soft.x * 5.0), 1.0 - smoothstep(0.02, 0.06, soft.x));
            let bar = max(posts, within(b.p.y, 0.95, 1.02, b.aa.y));
            out.albedo = mix(out.albedo, vec3f(0.10, 0.11, 0.115), rail * bar * 0.85);
            out.glow *= 1.0 - rail * bar * 0.85;
            let slab = boxed(b.p, vec2f(-1.36, -0.02), vec2f(1.36, 0.13), b.aa);
            out.albedo = mix(out.albedo, vec3f(0.50, 0.49, 0.47), slab);
            out.glow *= 1.0 - slab;
        }
    }
    out.albedo = mix(average, out.albedo, detail);
    out.glow *= detail;
    return out;
}

fn tiles(in: TileOut, n: vec3f, foot: f32) -> vec3f {
    // Rows along the eaves, columns up the slope.
    let eaves = normalize(vec2f(-n.z, n.x) + vec2f(1e-4, 0.0));
    let steep = max(sqrt(max(1.0 - n.y * n.y, 0.0)), 0.15);
    let p = vec2f(dot(in.site.xz, eaves), in.site.y / steep);
    let base = tint(in, vec3f(0.36, 0.135, 0.075));
    let seen = 1.0 - smoothstep(0.05, 0.16, foot);
    let row = p.y / 0.34;
    let column = p.x / 0.23 + 0.5 * fract(floor(row) * 0.5) * 2.0;
    let id = vec2f(floor(column), floor(row));
    let round = 1.0 - abs(fract(column) - 0.5) * 2.0;
    let lap = smoothstep(0.0, 0.22, fract(row));
    let shade = mix(1.0, (0.78 + 0.30 * sqrt(round)) * (0.70 + 0.34 * lap), seen);
    let burnt = (hash(id) - 0.5) * 0.34 * seen;
    let moss = patches(p, 2.9, foot) + 0.5 * patches(p, 0.7, foot);
    return mix(base, base * vec3f(0.72, 0.80, 0.78), clamp(0.3 + moss, 0.0, 1.0)) * shade * (1.0 + burnt + 0.18 * patches(p, 6.0, foot));
}

@fragment
fn fs_built(in: TileOut) -> @location(0) vec4f {
    let foot = footprint(in.rel);
    let n = upright(in);
    let p = in.site;
    // Walls are textured across and up, the rest from above.
    let wide = normalize(vec2f(-n.z, n.x) + vec2f(1e-4, 0.0));
    let flat_uv = select(vec2f(dot(p.xz, wide), p.y), p.xz, abs(n.y) > 0.7);
    let streak = noise(vec2f(flat_uv.x * 1.1, flat_uv.y * 0.12), foot) - 0.5;
    var out = Front(vec3f(0.5), vec3f(0.0));
    var open = 1.0;
    var gloss = 0.0;
    switch in.kind.x {
        case FACADE: { out = facade(in, n); }
        case ROOF_TILE: { out.albedo = tiles(in, n, foot); }
        case ROOF_FLAT: {
            out.albedo = tint(in, vec3f(0.27, 0.265, 0.255)) * (1.0 + 0.16 * patches(p.xz, 5.0, foot) + 0.35 * speckle(p.xz, 0.04, foot) + 0.08 * patches(p.xz, 0.9, foot));
        }
        case CONCRETE: {
            let form = abs(fract(flat_uv.y / 1.25) - 0.5) * 1.25;
            let seam = smoothstep(0.608 - foot, 0.618, form) * min(1.0, 0.02 / foot) * (1.0 - smoothstep(0.05, 0.2, foot));
            out.albedo = tint(in, vec3f(0.42, 0.41, 0.39)) * (1.0 + 0.22 * streak + 0.12 * patches(flat_uv, 1.9, foot) + 0.15 * speckle(flat_uv, 0.02, foot)) * (1.0 - 0.3 * seam);
        }
        case RAIL: { out.albedo = vec3f(0.30, 0.27, 0.25) * (1.0 + 0.2 * patches(p.xz, 0.4, foot)); gloss = select(0.1, 0.5, n.y > 0.8); }
        case TUNNEL_LINING: {
            // Lamps in a row would need the road's line: an even dim light.
            out.albedo = tint(in, vec3f(0.36, 0.355, 0.33)) * (1.0 + 0.2 * streak);
            out.glow = out.albedo * vec3f(0.34, 0.31, 0.24);
            open = 0.35;
        }
        case METAL: { out.albedo = tint(in, vec3f(0.30, 0.32, 0.33)) * (1.0 + 0.1 * streak); gloss = 0.25; }
        default: { out.albedo = tint(in, vec3f(0.52, 0.48, 0.42)) * (1.0 + 0.18 * streak + 0.08 * patches(flat_uv, 0.8, foot) + 0.10 * speckle(flat_uv, 0.03, foot)); }
    }
    var c = lit(out.albedo, n, in.rel, open) + out.glow;
    if (gloss > 0.0) {
        let mirror = reflect(normalize(in.rel), n);
        c += sky(vec3f(mirror.x, abs(mirror.y), mirror.z)) * gloss * 0.35;
    }
    return finished(c, in.rel);
}
