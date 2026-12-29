// Meshes of a tile. pack.rs describes the vertex.
struct Tile {
    // North-west, north-east, south-west and south-east at a height all tiles
    // of the pass share, and the way up at each.
    corner: array<vec4f, 4>,
    up: array<vec4f, 4>,
    look: vec4f,
    // x: the tile's base above that height, millimetres. Neighbours add it to
    // theirs in whole numbers, so that they meet without a rounding between.
    // y: which sixteenths finer tiles fill, a bit for each.
    base: vec4i,
}

@group(2) @binding(0) var<uniform> tile: Tile;

struct TileOut {
    @builtin(position) clip: vec4f,
    @location(0) rel: vec3f,
    @location(1) site: vec3f,
    @location(2) normal: vec3f,
    // Blends between runs that share a face, as distant land does.
    @location(3) rgb: vec3f,
    // Material, 1 for a colour of its own, surface finish for solids.
    @location(4) @interpolate(flat) kind: vec3u,
    // The way of the street, for paving and kerbs.
    @location(5) @interpolate(flat) lane: vec2f,
    // Metres to the kerb, and for paving and kerbs those along it.
    // Walls reuse the pair for total height and height above the foot.
    @location(6) aside: f32,
    @location(7) along: f32,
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

// Finish in map.proto. Unknown finishes fall back to the base material.
const ASHLAR = 1u;
const GLASS = 2u;
const MARBLE = 3u;
const FROSTED = 4u;
const TIMBER = 5u;
const BOARD_FORMED = 6u;
const LUMINAIRE = 7u;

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

// Nowhere at all, if a finer tile is drawn in place of the vertex's sixteenth.
// All corners of a triangle have the same.
fn unless_finer(clip: vec4f, bits: u32) -> vec4f {
    let gone = ((u32(tile.base.y) >> ((bits >> 25u) & 15u)) & 1u) != 0u;
    return select(clip, vec4f(0.0, 0.0, 2.0, 1.0), gone);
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
    let material = (a.z >> 20u) & 31u;
    // What a host lays on the ground stays in sight.
    var by = 1.0;
    if (material < FACADE) { by += frame.host.y / max(frame.look.x, 1.0); }
    // Paint lies a hair above the asphalt. Bring it nearer by a share of the
    // distance, which works at every distance and on every backend.
    if (material >= PAINT_WHITE && material <= PAINT_RED) { by *= 0.9996; }
    out.clip = unless_finer(deeper(out.rel, by), a.z);
    out.site = (frame.ground * vec4f(out.rel, 1.0)).xyz;
    out.normal = unpack_normal(a.z);
    out.rgb = unpack_rgb(a.w);
    let way = f32(a.w >> 24u) / 256.0 * PI;
    let along = f32(b & 0xffffu);
    out.along = select(along * 0.02, along * 0.01 - 10.0, material == WALL);
    out.lane = vec2f(cos(way), sin(way));
    out.aside = f32(b >> 16u) * 0.01;
    out.kind = vec3u(material, select(0u, 1u, (a.w & 0xffffffu) != 0u && material != FACADE), a.w >> 24u);
    return out;
}

@vertex
fn vs_tile_shadow(@location(0) a: vec4u) -> @builtin(position) vec4f {
    return unless_finer(frame.clip * vec4f(place(a), 1.0), a.z);
}

// The pixel's size on the surface, metres: its longer side, tamed so that
// ground seen at a flat angle keeps some detail.
fn footprint(rel: vec3f) -> f32 {
    let x = length(dpdx(rel));
    let y = length(dpdy(rel));
    return max(max(min(x, y), max(x, y) * 0.55), 0.0005);
}

fn tint(in: TileOut, plain: vec3f) -> vec3f {
    return select(plain, in.rgb, in.kind.y != 0u);
}

// Toward the viewer: thin things have one face. The ground is only seen from
// above, but a smooth normal can point away near a crest.
fn upright(in: TileOut) -> vec3f {
    let n = normalize(in.normal);
    if (in.kind.x < FACADE && in.kind.x != KERB) { return n; }
    return select(n, -n, dot(n, in.rel) > 0.0);
}

// ------------------------------------------------------------------ ground

// How the place on the ground changes from pixel to pixel, for photographs,
// and the height of what they show, 1 for about 3 cm.
var<private> across: vec2f;
var<private> down: vec2f;
var<private> relief: f32;

fn speckle(p: vec2f, size: f32, foot: f32) -> f32 {
    return patches(p, size, foot) + 0.7 * patches(p.yx + 11.3, size * 2.7, foot);
}

fn grain(p: vec2f, size: f32) -> f32 {
    return textureSampleGrad(grain_map, tiled, p / size, across / size, down / size).r;
}

// The same without its repeats: two turns of it take over from one another.
fn stones(p: vec2f, size: f32) -> f32 {
    let turned = mat2x2f(0.8, 0.6, -0.6, 0.8);
    let w = smoothstep(0.42, 0.58, noise(p / (size * 1.3), 0.0));
    let other = textureSampleGrad(grain_map, tiled, turned * p / size * 1.13 + 0.37, turned * across / size * 1.13, turned * down / size * 1.13).r;
    return mix(grain(p, size), other, w);
}

fn asphalt(in: TileOut, foot: f32) -> vec3f {
    let p = in.site.xz;
    relief = stones(p, 3.5);
    var tone = 1.0 + 0.30 * patches(p, 7.3, foot) + 0.16 * patches(p.yx, 1.9, foot) + 0.18 * patches(p, 31.0, foot) + 0.14 * patches(p, 0.45, foot);
    // The nearest kerb switches sides at medians and side streets. Its
    // distance is useful in the gutter only. Keep repairs in ground space
    // so they continue unbroken across the triangles of a junction.
    let q = mat2x2f(0.96, 0.28, -0.28, 0.96) * p;
    // Where pipes were laid the surface is younger.
    let cell = floor(q / vec2f(19.0, 5.3));
    let luck = hash(cell);
    if (luck > 0.80) {
        let half = vec2f(1.0 + 4.5 * hash(cell + 9.0), 0.45 + 0.9 * hash(cell + 5.0));
        let d = abs(q - (cell + 0.5) * vec2f(19.0, 5.3)) - half;
        let edge = max(d.x, d.y);
        let soft = foot * 0.7 + 0.004;
        tone *= mix(1.0, select(0.86, 1.10, luck > 0.92), 1.0 - smoothstep(-soft, soft, edge));
    }
    // Hairlines wander where it is old.
    let wander = noise(p / 3.7, foot / 3.7) - 0.5 + 0.10 * (noise(p.yx / 0.7, foot / 0.7) - 0.5) + 0.03 * (noise(p / 0.17, foot / 0.17) - 0.5);
    let old = smoothstep(0.62, 0.72, noise(p / 9.0 + 7.7, foot / 9.0)) * smoothstep(0.35, 0.6, noise(p / 1.9 + 3.1, foot / 1.9));
    let crack = old * (1.0 - smoothstep(0.0006, 0.0028 + foot * 0.12, abs(wander))) * min(1.0, 0.012 / foot);
    // Dust and damp gather in the gutter, in the corner of the kerb.
    let gutter = (1.0 - smoothstep(0.0, 0.45, in.aside)) * (0.6 + 0.8 * noise(p / 1.3, foot / 1.3));
    tone *= (1.0 - 0.6 * crack) * (1.0 - 0.28 * gutter) * (1.0 - 0.35 * (1.0 - smoothstep(0.0, 0.07, in.aside)));
    return vec3f(0.106, 0.107, 0.110) * (0.80 + 4.9 * relief) * tone;
}

// Joints between slabs, and a tone for each.
fn slabs(p: vec2f, size: vec2f, foot: f32) -> vec2f {
    let row = floor(p.y / size.y);
    let along = p.x / size.x + 0.5 * fract(row * 0.5) * 2.0;
    let at = vec2f(fract(along), fract(p.y / size.y));
    let edge = min(min(at.x, 1.0 - at.x) * size.x, min(at.y, 1.0 - at.y) * size.y);
    let seen = 1.0 - smoothstep(0.08, 0.35, foot);
    let joint = (1.0 - smoothstep(0.004, 0.010 + foot, edge)) * min(1.0, 0.02 / foot) * seen;
    return vec2f(joint, hash(vec2f(floor(along), row)) * seen + 0.5 * (1.0 - seen));
}

// Whether metres along the kerb are about that on the ground in this triangle.
// Not where its corners belong to different kerbs.
fn follows(along: f32) -> bool {
    let gx = dpdx(along);
    let gy = dpdy(along);
    let area = across.x * down.y - across.y * down.x;
    let slope = length(vec2f(gx * down.y - gy * across.y, gy * across.x - gx * down.x));
    return slope > 0.5 * abs(area) && slope < 3.0 * abs(area);
}

// Rows of slabs follow the kerb round every bend. Farther from it than a
// sidewalk is wide, a square has rows of its own.
const WALK: f32 = 3.32;
// Their length, and that of a kerb stone (pack.rs).
const SLAB: f32 = 1.25;

fn paving(in: TileOut, foot: f32) -> vec3f {
    let p = in.site.xz;
    let detail = grain(p, 2.4);
    relief = detail;
    let bent = follows(in.along) && in.aside < WALK;
    let plain = vec2f(dot(p, in.lane), dot(p, vec2f(-in.lane.y, in.lane.x)));
    let s = slabs(select(plain, vec2f(in.along, in.aside), bent), vec2f(SLAB, 0.83), foot);
    let stain = 0.20 * patches(p, 2.7, foot) + 0.14 * patches(p, 0.6, foot) + 0.16 * patches(p, 11.0, foot);
    return vec3f(0.262, 0.257, 0.250) * (0.80 + 1.3 * detail + 0.17 * s.y) * (1.0 + stain) * (1.0 - 0.42 * s.x);
}

// Soft patches of several sizes, each turned: one alone shows its grid.
fn meadow(p: vec2f, foot: f32) -> f32 {
    let q = vec2f(0.8 * p.x - 0.6 * p.y, 0.6 * p.x + 0.8 * p.y);
    let r = vec2f(0.28 * p.x + 0.96 * p.y, 0.28 * p.y - 0.96 * p.x);
    return 0.75 * patches(q, 71.0, foot) + 0.6 * patches(p, 23.0, foot) + 0.45 * patches(r, 9.1, foot) + 0.35 * patches(q, 3.7, foot);
}

fn grass(p: vec2f, foot: f32) -> vec3f {
    let broad = meadow(p, foot);
    let photo = textureSampleGrad(turf_map, tiled, p / 3.1, across / 3.1, down / 3.1).rgb;
    relief = luma(photo);
    let c = mix(vec3f(0.070, 0.118, 0.040), vec3f(0.135, 0.160, 0.058), clamp(0.42 + 0.9 * broad + 0.5 * patches(p, 1.7, foot), 0.0, 1.0));
    return mix(c * (0.25 + 3.2 * relief), photo * vec3f(0.40, 0.62, 0.30), 0.3) * (1.0 + 0.22 * patches(p, 0.43, foot));
}

// The slope of waves of one size that run along their own way.
fn ripples(p: vec2f, size: f32, foot: f32) -> vec2f {
    let f = foot / size;
    if (f > 1.2) { return vec2f(0.0); }
    let q = p / size;
    let h = noise(q, f);
    return vec2f(noise(q + vec2f(0.35, 0.0), f) - h, noise(q + vec2f(0.0, 0.35), f) - h) / 0.35 * (1.0 - smoothstep(0.35, 1.2, f));
}

fn water(in: TileOut, colour: vec3f, foot: f32) -> vec3f {
    let p = in.site.xz;
    // Wind leaves smooth streaks between rougher water.
    let calm = 0.35 + 0.9 * noise(p * vec2f(0.013, 0.03), foot * 0.03);
    let slope = calm * (0.070 * ripples(p, 3.0, foot) + 0.100 * ripples(p.yx + 7.0, 0.77, foot) + 0.075 * ripples(p + 31.0, 0.244, foot));
    let view = normalize(in.rel);
    let n = normalize(vec3f(-slope.x, 1.0, -slope.y));
    var mirror = reflect(view, n);
    mirror.y = abs(mirror.y) + 0.03 + 0.1 * calm;
    mirror = normalize(mirror);
    // Hills and houses on the far shore stand before the lowest sky.
    let ridge = 0.10 + 0.05 * noise(mirror.xz * 9.0 + 3.0, 0.0);
    let seen = mix(vec3f(0.14, 0.185, 0.175) * frame.skylight.rgb + frame.haze.rgb * 0.12, sky(mirror, 3.5), smoothstep(ridge - 0.09, ridge + 0.16, mirror.y));
    let glance = 1.0 - max(dot(-view, n), 0.0);
    let fresnel = min(0.02 + 0.98 * pow(glance, 5.0), 0.72);
    let sun = sunlit(in.rel, vec3f(0.0, 1.0, 0.0));
    // Waves too small to see from up there spread it.
    let spread = smoothstep(0.1, 2.5, foot);
    let glint = pow(max(dot(mirror, frame.sun.xyz), 0.0), mix(350.0, 110.0, spread)) * mix(2.5, 0.4, spread) * sun;
    var body = colour;
    // In clear shallow water, refracted sunlight gathers in fine
    // ridges on the floor. Fade them before they become subpixel noise.
    if (in.kind.x == WATER && in.kind.y != 0u) {
        let q = p + 1.35 * slope;
        let waves = noise(q * 1.85, foot * 1.85) + 0.32 * patches(q.yx, 0.23, foot);
        let ridge_light = 1.0 - smoothstep(0.01, 0.11 + foot * 0.16, abs(waves - 0.51));
        let caustic = (ridge_light - 0.28) * (1.0 - smoothstep(0.04, 0.27, foot));
        body = colour * (1.0 + 0.30 * patches(q, 2.8, foot) + 0.25 * caustic * sun)
            + vec3f(0.075, 0.095, 0.11) * max(caustic, 0.0) * sun;
    }
    return mix(body * (frame.skylight.rgb + 0.4 * frame.sunlight.rgb * sun), seen, fresnel) + frame.sunlight.rgb * glint;
}

// Land coloured from an aerial photo, metres to a pixel. Crowns grow where it
// is dark green, more so on slopes too steep to farm.
fn distant(in: TileOut, p: vec2f, foot: f32) -> vec3f {
    // The air under the plane took colour away that the town beside it has.
    let c = max(mix(vec3f(luma(in.rgb)), in.rgb, 1.3), vec3f(0.0)) * vec3f(0.98, 0.94, 0.80);
    let green = smoothstep(0.02, 0.35, (c.g - max(c.r, c.b)) / max(c.g, 0.01));
    let wood = clamp(green * (1.0 - smoothstep(0.10, 0.24, luma(c))) + 0.7 * smoothstep(0.10, 0.35, 1.0 - in.normal.y) * green, 0.0, 1.0);
    let q = vec2f(0.8 * p.x - 0.6 * p.y, 0.6 * p.x + 0.8 * p.y);
    let crowns = patches(p, 7.0, foot) + 0.9 * patches(q, 13.0, foot) + 0.9 * patches(q, 31.0, foot) + 0.7 * patches(p, 83.0, foot) + 0.5 * patches(q, 240.0, foot);
    // From the side a wood is darker than the photo from above, and the
    // conifers in it darker still.
    let wooded = mix(vec3f(0.62, 0.76, 0.66), vec3f(1.02, 1.03, 0.82), clamp(0.5 + 0.8 * crowns, 0.0, 1.0)) * (1.0 + 1.1 * crowns);
    // Houses, gardens and yards between the pixels of the photo.
    let built = (1.0 - green) * (1.0 - wood);
    let plots = 1.0 + 0.35 * meadow(p, foot) + built * (0.9 * patches(q, 14.0, foot) + 0.6 * patches(p, 29.0, foot));
    return c * mix(vec3f(plots), wooded, wood);
}

fn ground_albedo(in: TileOut, foot: f32) -> vec3f {
    let p = in.site.xz;
    switch in.kind.x {
        case ASPHALT: { return asphalt(in, foot) * select(vec3f(1.0), in.rgb / 0.12, in.kind.y != 0u); }
        case PAVING: { return paving(in, foot) * select(vec3f(1.0), in.rgb / 0.33, in.kind.y != 0u); }
        case KERB: {
            // Blocks of a metre, each a little different.
            let detail = grain(p, 2.4);
            relief = detail;
            let along = select(dot(p, in.lane), in.along, follows(in.along)) / SLAB;
            let joint = (1.0 - smoothstep(0.006, 0.012 + foot, (0.5 - abs(fract(along) - 0.5)) * SLAB)) * min(1.0, 0.02 / foot);
            return tint(in, vec3f(0.50, 0.455, 0.385)) * (0.72 + 1.3 * detail + 0.14 * hash(vec2f(along, 3.0))) * (1.0 - 0.45 * joint);
        }
        case GRASS: { return grass(p, foot) * select(vec3f(1.0), in.rgb / 0.14, in.kind.y != 0u); }
        case WOODLAND: {
            let broad = patches(p, 11.0, foot) + 0.6 * patches(p, 3.1, foot);
            return mix(vec3f(0.070, 0.085, 0.036), vec3f(0.150, 0.125, 0.075), clamp(0.45 + broad, 0.0, 1.0)) * (1.0 + 0.7 * speckle(p, 0.06, foot));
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
            if (in.kind.y != 0u) { return distant(in, p, foot) * fine; }
            return mix(vec3f(0.135, 0.165, 0.075), vec3f(0.235, 0.225, 0.135), clamp(0.40 + broad, 0.0, 1.0)) * fine;
        }
    }
}

fn painted(in: TileOut, foot: f32) -> vec3f {
    let p = in.site.xz;
    var c = vec3f(0.62, 0.62, 0.58);
    if (in.kind.x == PAINT_YELLOW) { c = vec3f(0.68, 0.42, 0.075); }
    if (in.kind.x == PAINT_RED) { c = vec3f(0.36, 0.085, 0.060); }
    c = tint(in, c);
    // Traffic wears it down to the stones of the asphalt below.
    let under = asphalt(in, foot);
    let detail = grain(p, 2.4);
    let worn = smoothstep(0.025, 0.17, relief) * smoothstep(0.025, 0.14, detail);
    let bare = smoothstep(0.10, 0.36, patches(p, 0.9, foot) * 0.8 + patches(p, 0.07, foot) * 0.6);
    return mix(c * mix(0.44, 1.0, worn) + detail * 0.25, under, 0.55 * bare);
}

// Tilts a surface by the slope of `relief` between neighbouring pixels.
fn embossed(n: vec3f, rel: vec3f) -> vec3f {
    let right = dpdx(rel);
    let below = dpdy(rel);
    let u = cross(below, n);
    let v = cross(n, right);
    let area = dot(right, u);
    let bent = abs(area) * n - sign(area) * 0.030 * (dpdx(relief) * u + dpdy(relief) * v);
    return bent / max(length(bent), 1e-9);
}

@fragment
fn fs_ground(in: TileOut) -> @location(0) vec4f {
    dithered(in.clip);
    let foot = footprint(in.rel);
    if (frame.cut.x > 0.0 && opened(in.rel, 0.001) > grainy(in.clip.xy)) { discard; }
    let n = upright(in);
    across = dpdx(in.site.xz);
    down = dpdy(in.site.xz);
    relief = 0.0;
    let lake = vec3f(0.012, 0.052, 0.050);
    if (in.kind.x == WATER) { return finished(water(in, tint(in, lake), foot), in.rel); }
    var albedo: vec3f;
    var beads = 0.0;
    if (in.kind.x >= PAINT_WHITE && in.kind.x <= PAINT_RED) {
        albedo = painted(in, foot);
        // The car saw something else.
        let gone = seen_at(in.rel).x;
        if (gone > 0.0) { albedo = mix(albedo, asphalt(in, foot), gone); }
        beads = 1.0 - gone;
    } else {
        albedo = ground_albedo(in, foot);
        // Where the car went is a road.
        if ((in.kind.x == PAVING || in.kind.x == KERB || in.kind.x == GRASS) && driven_through(in.rel)) { albedo = asphalt(in, foot); }
    }
    var c = lit(albedo, embossed(n, in.rel), in.rel, 1.0);
    if (beads > 0.0) { c += albedo * beads * returned(in.rel); }
    if (in.kind.x == 1u && in.kind.y != 0u) {
        // Dark and perfectly level in the photo is a lake.
        let wet = smoothstep(0.9997, 0.99997, n.y) * (1.0 - smoothstep(0.06, 0.10, luma(in.rgb)));
        if (wet > 0.0) { c = mix(c, water(in, lake, foot), wet); }
    }
    // Even rough ground mirrors a little of the sky at a low angle.
    let glance = 1.0 - max(dot(-normalize(in.rel), n), 0.0);
    return finished(c + vec3f(0.14, 0.155, 0.175) * frame.skylight.rgb * pow(glance, 5.0), in.rel);
}

// --------------------------------------------------------------- buildings

struct Front {
    albedo: vec3f,
    // Light that doesn't depend on the sun.
    glow: vec3f,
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
    // Keep the broader colour variation after adjacent ridges share a pixel.
    relief = (1.0 - smoothstep(0.025, 0.085, foot)) * (0.32 * round + 0.27 * lap);
    let shade = mix(1.0, (0.78 + 0.30 * sqrt(round)) * (0.70 + 0.34 * lap), seen);
    let burnt = (hash(id) - 0.5) * 0.34 * seen;
    let moss = patches(p, 2.9, foot) + 0.5 * patches(p, 0.7, foot);
    return mix(base, base * vec3f(0.72, 0.80, 0.78), clamp(0.3 + moss, 0.0, 1.0)) * shade * (1.0 + burnt + 0.27 * patches(p, 6.0, foot) + 0.17 * patches(p, 1.4, foot));
}

// Looking out from a window. Trace a few points in the existing overhead
// depth map so buildings and trees across the street break up the skyline.
// At low quality or beyond its edge use the horizon alone.
fn reflected(rel: vec3f, ray: vec3f, blur: f32) -> vec3f {
    var clear = smoothstep(-0.08, 0.09, ray.y);
    if (frame.canopy.x > 0.0 && clear > 0.0 && ray.y < 0.9) {
        let start = (frame.cover * vec4f(rel, 1.0)).xyz;
        let step = (frame.cover * vec4f(ray, 0.0)).xyz;
        for (var d = 7.0; d <= 56.0; d *= 2.0) {
            let p = start + step * d;
            let rim = max(abs(p.x - 0.5), abs(p.y - 0.5));
            let free = textureSampleCompareLevel(cover_map, shadow_sampler, p.xy, p.z);
            clear *= mix(1.0, free, frame.sun.w * (1.0 - smoothstep(0.40, 0.49, rim)));
        }
    }
    let clouds = sky(ray, blur);
    let street = mix(frame.groundlight.rgb, frame.skylight.rgb, smoothstep(-0.6, 0.6, ray.y)) * 0.22;
    return mix(street, clouds, clear);
}

// Project onto the dominant axis. A slightly different packed normal
// on the next triangle must not move joints across a long wall.
fn surface_uv(p: vec3f, n: vec3f) -> vec2f {
    let side = select(p.x, p.z, abs(n.x) > abs(n.z));
    return select(vec2f(side, p.y), p.xz, abs(n.y) > 0.7);
}

// The room sits back from the plane of the glass. Its projection slides
// behind the actual mullions as the eye moves past an entrance.
fn glazing(in: TileOut, n: vec3f, uv: vec2f, foot: f32) -> vec3f {
    let ray = normalize(in.rel);
    let facing = clamp(-dot(ray, n), 0.0, 1.0);
    let slide = surface_uv(ray + n * facing, n);
    let pane = hash(floor(uv / vec2f(1.65, 3.6))) - 0.5;
    let tilt = normalize(n + vec3f(-n.z, 0.55, n.x) * (0.026 * pane));
    let mirror = reflect(ray, tilt);
    let fresnel = 0.19 + 0.79 * pow(1.0 - facing, 5.0);
    let scene = reflected(in.rel, mirror, 1.7 + smoothstep(0.04, 0.25, foot) * 2.5);
    let room = uv + slide * (1.3 / max(facing, 0.28));
    let at = room / vec2f(4.5, 4.2);
    let spot = vec2f(fract(at.x), 1.0 - fract(at.y));
    let box = vec2f(0.042 + 0.25 * floor(hash(at) * 4.0), 0.79) + spot * vec2f(0.166, 0.195);
    let inside = textureSampleLevel(room_map, tiled, box, clamp(log2(foot * 36.0), 0.0, 5.0)).rgb;
    let light = mix(0.22 * frame.skylight.rgb, vec3f(1.45, 1.04, 0.60), frame.sunlight.w);
    let colour = tint(in, vec3f(0.05, 0.08, 0.09));
    let behind = inside * light + colour * (frame.skylight.rgb * 0.54 + lamplight(in.rel, n));
    return mix(behind, scene * vec3f(0.79, 0.92, 0.96), fresnel) * (1.0 + 0.14 * pane);
}

// Veins follow the folds in the stone, from broad beds down to pale hairs.
// Fade the fine calcite first as the projected width approaches a pixel.
fn marble(uv: vec2f, foot: f32, base: vec3f) -> vec3f {
    let bed = vec2f(uv.x, dot(uv, vec2f(0.47, 1.0)));
    let fold = patches(bed, 1.8, foot) + 0.32 * patches(bed, 0.42, foot) + 0.11 * patches(bed, 0.12, foot);
    let p = vec2f(bed.x * 0.53, bed.y + fold * 1.45);
    let grain = speckle(p, 0.045, foot);
    let seam = patches(p, 0.74, foot) + 0.11 * grain;
    let veins = (1.0 - smoothstep(0.004, 0.029 + foot * 0.4, abs(seam))) * min(1.0, 0.028 / foot);
    return base * (0.92 + 0.72 * fold + 0.54 * seam + 0.44 * grain) + vec3f(0.11, 0.135, 0.12) * veins;
}

@fragment
fn fs_built(in: TileOut) -> @location(0) vec4f {
    dithered(in.clip);
    let foot = footprint(in.rel);
    // A wall along the road stays: only what stands right in the line goes.
    if (opened(in.rel, 0.35 * frame.sight.w) > grainy(in.clip.xy) || driven_through(in.rel)) { discard; }
    let n = upright(in);
    let p = in.site;
    let uv = surface_uv(p, n);
    let finish = in.kind.z;
    if (finish == GLASS) { return finished(glazing(in, n, uv, foot), in.rel); }
    across = dpdx(uv);
    down = dpdy(uv);
    relief = 0.0;
    let streak = noise(uv * vec2f(1.1, 0.12), foot) - 0.5;
    var out = Front(vec3f(0.5), vec3f(0.0));
    var open = 1.0;
    var gloss = 0.0;
    if (finish == TIMBER || finish == BOARD_FORMED) {
        // Both sawn boards and concrete cast against them carry the grain.
        // Use the wall base so the courses continue around corners.
        let timber = finish == TIMBER;
        let pitch = select(0.225, 0.158, timber);
        let course = select(uv.y, in.along, in.aside > 0.0) / pitch;
        let row = floor(course);
        let t = fract(course);
        let edge = min(t, 1.0 - t) * pitch;
        let joint = (1.0 - smoothstep(0.0, 0.009 + foot, edge)) * min(1.0, 0.013 / foot);
        let visible = 1.0 - smoothstep(0.025, 0.14, foot);
        let board = hash(vec2f(row, 31.0)) - 0.5;
        let warp = patches(uv, 0.64, foot);
        let fibres = patches(vec2f(uv.x * 0.052, uv.y + warp * 0.035), 0.023, foot);
        let tooth = grain(uv, 2.1) - 0.04;
        relief = tooth * select(1.0, 0.43, timber) + visible * (0.06 * t - joint * 0.24 + fibres * 0.045);
        let sawn = visible * (0.36 * board - 0.66 * joint) + 0.42 * fibres;
        let weather = 0.32 * streak + 0.28 * warp + 0.23 * patches(uv, 3.5, foot);
        out.albedo = tint(in, vec3f(0.28)) * max(0.15, 0.96 + weather + sawn * select(0.55, 1.0, timber) + 2.4 * tooth);
    } else if (finish == LUMINAIRE) {
        out.albedo = tint(in, vec3f(0.85));
        out.glow = out.albedo * frame.sunlight.w * 2.2;
    } else if (finish == ASHLAR) {
        let block = slabs(uv, vec2f(1.10, 0.48), foot);
        let flecks = grain(uv, 2.6) - 0.04;
        relief = 0.7 * flecks - 0.32 * block.x;
        let weather = 0.20 * streak + 0.18 * patches(uv, 2.4, foot) + 0.16 * speckle(uv, 0.17, foot);
        let tone = 0.79 + 0.31 * block.y + weather + 2.2 * flecks;
        out.albedo = tint(in, vec3f(0.47, 0.42, 0.35)) * tone * (1.0 - 0.50 * block.x);
    } else if (finish == MARBLE) {
        out.albedo = marble(uv, foot, tint(in, vec3f(0.04, 0.09, 0.075)));
        gloss = 0.07 + 0.025 * streak;
    } else if (finish == FROSTED) {
        // Diffusing panels transmit some daylight even on the underside.
        let ribs = (1.0 - smoothstep(0.01, 0.06, foot)) * cos(uv.x * 70.0);
        let panel = tint(in, vec3f(0.6, 0.63, 0.61));
        out.albedo = panel * (0.72 + 0.14 * streak + 0.04 * ribs);
        out.glow = panel * frame.skylight.rgb * (0.18 + 0.31 * max(-n.y, 0.0));
        gloss = 0.065;
    } else {
        switch in.kind.x {
            case ROOF_TILE: { out.albedo = tiles(in, n, foot); }
            case ROOF_FLAT: {
                relief = grain(uv, 3.4);
                out.albedo = tint(in, vec3f(0.27, 0.265, 0.255)) * (0.90 + 2.4 * relief + 0.24 * patches(uv, 5.0, foot) + 0.16 * patches(uv, 0.9, foot));
            }
            case CONCRETE: {
                let form = abs(fract(uv.y / 1.25) - 0.5) * 1.25;
                let seam = smoothstep(0.608 - foot, 0.618, form) * min(1.0, 0.02 / foot) * (1.0 - smoothstep(0.05, 0.2, foot));
                relief = grain(uv, 2.6) - 0.18 * seam;
                out.albedo = tint(in, vec3f(0.42, 0.41, 0.39)) * (0.91 + 2.0 * relief + 0.26 * streak + 0.21 * patches(uv, 1.9, foot) + 0.16 * speckle(uv, 0.07, foot));
            }
            case RAIL: { out.albedo = vec3f(0.30, 0.27, 0.25) * (1.0 + 0.2 * patches(p.xz, 0.4, foot)); gloss = select(0.1, 0.5, n.y > 0.8); }
            case TUNNEL_LINING: {
                // Lamps in a row would need the road's line: an even dim light.
                out.albedo = tint(in, vec3f(0.36, 0.355, 0.33)) * (1.0 + 0.2 * streak);
                out.glow = out.albedo * vec3f(0.34, 0.31, 0.24);
                open = 0.35;
            }
            case METAL: { out.albedo = tint(in, vec3f(0.30, 0.32, 0.33)) * (0.9 + 0.14 * streak); gloss = 0.16; }
            default: {
                relief = grain(uv, 2.4) * 0.48;
                out.albedo = tint(in, vec3f(0.52, 0.48, 0.42)) * (0.94 + 2.4 * relief + 0.22 * streak + 0.14 * patches(uv, 0.8, foot));
            }
        }
    }
    if (in.kind.x == WALL && in.aside > 0.0) {
        // Fill in the last few centimetres the overhead depth map cannot
        // resolve. The foot gathers dirt and receives less bounced light.
        let vertical = 1.0 - abs(n.y);
        let base = max(0.0, in.along);
        let grime = exp(-base * (2.9 + 2.6 * streak));
        out.albedo *= 1.0 - vertical * grime * vec3f(0.27, 0.29, 0.32);
        let ceiling = max(0.0, in.aside - in.along);
        open *= 1.0 - vertical * (0.52 * exp(-base * 7.0) + 0.46 * exp(-ceiling * 2.8));
    }
    var c = lit(out.albedo, embossed(n, in.rel), in.rel, open) + out.glow;
    if (gloss > 0.0) {
        let ray = normalize(in.rel);
        let mirror = reflect(ray, n);
        let glance = pow(1.0 - clamp(-dot(n, ray), 0.0, 1.0), 5.0);
        let shine = gloss + (1.0 - gloss) * 0.32 * glance;
        c = mix(c, reflected(in.rel, mirror, select(4.0, 2.5, finish == MARBLE)), shine);
    }
    return finished(c, in.rel);
}
