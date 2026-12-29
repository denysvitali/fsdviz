@group(0) @binding(3) var grain_map: texture_2d<f32>;
@group(0) @binding(4) var room_map: texture_2d<f32>;
@group(0) @binding(11) var shop_map: texture_2d<f32>;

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
const TRANSLUCENT = 25u;

// Finish in map.proto. Unknown finishes fall back to the base material.
const ASHLAR = 1u;
const GLASS = 2u;
const MARBLE = 3u;
const FROSTED = 4u;
const TIMBER = 5u;
const BOARD_FORMED = 6u;
const LUMINAIRE = 7u;
const VERTICAL_TIMBER = 8u;
const FABRIC = 9u;
const QUAY = 10u;
const RIPRAP = 11u;
const CASCADE = 12u;
const SOLID_WOOD = 14u;
const HERRINGBONE = 15u;
const SHOWCASE = 16u;
const BACKLIT = 17u;
const TREAD = 18u;
const RIBBED = 19u;
const EXPOSED_AGGREGATE = 20u;
const SETTS = 21u;
// The first 256 values in kind.z on paving are street directions.
const LOCAL_GRID = 256u;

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
    out.clip = unless_finer(deeper(out.rel, select(by, 1.0, frame.facing.w > 0.5)), a.z);
    out.site = (frame.ground * vec4f(out.rel, 1.0)).xyz;
    out.normal = unpack_normal(a.z);
    out.rgb = unpack_rgb(a.w);
    let way = f32(a.w >> 24u) / 256.0 * PI;
    let along = f32(b & 0xffffu);
    out.along = select(along * 0.02, along * 0.01 - 10.0, material == WALL);
    out.lane = vec2f(cos(way), sin(way));
    out.aside = f32(b >> 16u) * 0.01;
    out.kind = vec3u(material, select(0u, 1u, (a.w & 0xffffffu) != 0u && material != FACADE), a.w >> 24u);
    if (material == WALL && out.kind.z == SHOWCASE) {
        out.along = along / 65535.0;
        out.aside = f32(b >> 16u) / 65535.0;
    }
    if (material == METAL && (out.kind.z == TREAD || out.kind.z == RIBBED)) {
        out.along = (along - 32768.0) / 256.0;
        out.aside = (f32(b >> 16u) - 32768.0) / 256.0;
    }
    if ((a.z & (1u << 29u)) != 0u) {
        let scale = select(128.0, 256.0, out.kind.z == HERRINGBONE);
        out.along = (along - 32768.0) / scale;
        out.aside = (f32(b >> 16u) - 32768.0) / scale;
        out.kind.z += LOCAL_GRID;
    }
    if (material == WATER && out.kind.z != 0u) {
        out.along = (along - 32768.0) / 8192.0;
        out.aside = (f32(b >> 16u) - 32768.0) / 512.0;
    }
    if (material == TRANSLUCENT) {
        out.along = (along - 32768.0) / 64.0;
        out.aside = (f32(b >> 16u) - 32768.0) / 64.0;
    }
    if (material == PITCH) {
        out.kind.z = ((a.w >> 24u) << 16u) | (b & 0xffffu);
        out.aside = (f32(b >> 16u) - 32768.0) / 256.0;
    }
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

// Integral of a repeating wire. Filtering in units of the weave keeps a
// distant fence transparent and avoids moiré as its diamonds get smaller.
fn threads(q: vec2f, width: f32) -> vec2f {
    return floor(q) * width + min(fract(q), vec2f(width));
}

@fragment
fn fs_translucent(in: TileOut) -> @location(0) vec4f {
    dithered(in.clip);
    let n = upright(in);
    if (opened(in.rel, 0.35 * frame.sight.w) > grainy(in.clip.xy) || driven_through(in.rel)) { discard; }
    let view = normalize(in.rel);
    let facing = abs(dot(n, view));
    if (in.kind.z == CASCADE) {
        // The sheet thins as it falls. Break up sky reflections along
        // the flow while letting the ground beyond show through.
        let foot = footprint(in.rel);
        let p = vec2f(dot(in.site.xz, vec2f(0.8, 0.6)), in.site.y * 0.37);
        let flow = waves(p, 0.29, foot) + 0.58 * waves(p, 0.94, foot);
        let normal = normalize(n + vec3f(flow.x, flow.y, flow.z));
        let ray = reflect(view, normal);
        let back = sunlit(in.rel, n);
        let sparkle = pow(saturate(dot(ray, frame.sun.xyz)), 145.0) * back;
        let froth = smoothstep(0.58, 0.92, in.rgb.r);
        let incident = frame.skylight.rgb + frame.sunlight.rgb * back;
        let shine = reflected(in.rel, ray, 2.0) + 2.2 * sparkle * frame.sunlight.rgb;
        let c = 0.68 * shine + in.rgb * incident * (0.22 + 0.36 * froth + 0.58 * flow.z);
        let alpha = saturate(0.39 + 1.07 * flow.z + froth * 0.27 + sparkle + 0.27 * pow(1.0 - facing, 3.0));
        return vec4f(finished(c, in.rel).rgb, alpha);
    }
    let width = 0.047 / max(0.23, sqrt(facing));
    let grid = vec2f(in.along, in.aside);
    let pixel = clamp(fwidth(grid), vec2f(0.01), vec2f(2.0));
    let lo = grid + (width - pixel) * 0.5;
    let covered = saturate((threads(lo + pixel, width) - threads(lo, width)) / pixel);
    let alpha = 1.0 - (1.0 - covered.x) * (1.0 - covered.y);
    if (alpha < 0.002) { discard; }
    let c = surface_light(in.rgb, n, n, in.rel, 1.0, 0.47);
    return vec4f(finished(c, in.rel).rgb, alpha);
}

@fragment
fn fs_reflected_tile(in: TileOut) -> @location(0) vec4f {
    if (in.kind.x == WATER && frame.facing.w < 0.5) { discard; }
    var c = vec3f(0.23, 0.21, 0.18);
    switch in.kind.x {
        case WATER: { c = vec3f(0.01, 0.07, 0.1); }
        case GRASS, WOODLAND, FARMLAND: { c = vec3f(0.080, 0.121, 0.046); }
        case ASPHALT: { c = vec3f(0.09); }
        case WALL, CONCRETE: { c = vec3f(0.45, 0.42, 0.37); }
        case ROOF_TILE: { c = vec3f(0.30, 0.11, 0.048); }
        default: {}
    }
    let emission = select(0.0, 2.2, in.kind.z == LUMINAIRE) + select(0.0, 0.76, in.kind.z == BACKLIT);
    let glow = select(vec3f(0.0), in.rgb * frame.sunlight.w * emission, in.kind.x == WALL);
    return reflected_colour(in.rel, upright(in), tint(in, c), glow);
}

// ------------------------------------------------------------------ ground

// How the place on the ground changes from pixel to pixel, for photographs,
// and the height of what they show, 1 for about 3 cm.
var<private> across: vec2f;
var<private> down: vec2f;
var<private> relief: f32;
var<private> aligned: bool;

fn speckle(p: vec2f, size: f32, foot: f32) -> f32 {
    return patches(p, size, foot) + 0.7 * patches(p.yx + 11.3, size * 2.7, foot);
}

// Ground scans packed by scale. Fine aggregate in red, repairs and
// tyre marks in green, displacement of damp beach sand in blue.
fn ground_scan(p: vec2f, size: f32) -> vec3f {
    return textureSampleGrad(grain_map, tiled, p / size, across / size, down / size).rgb;
}

fn grain(p: vec2f, size: f32) -> f32 {
    return ground_scan(p, size).r;
}

// Independent seamless scans, centred on their means in linear light.
// R is the print of wood on concrete, G aggregate, B painted plaster.
fn finish_at(p: vec2f, size: f32) -> vec3f {
    let d = textureSampleGrad(relief_map, tiled, p / size, across / size, down / size).rgb;
    return clamp(d - 0.217, vec3f(-0.21), vec3f(0.27));
}

// The same without its repeats: two turns of it take over from one another.
fn scatter(p: vec2f, size: f32) -> vec3f {
    let turned = mat2x2f(0.8, 0.6, -0.6, 0.8);
    let w = smoothstep(0.36, 0.64, noise(p / (size * 0.69), 0.0));
    let other = textureSampleGrad(grain_map, tiled, turned * p / size * 1.13 + 0.37, turned * across / size * 1.13, turned * down / size * 1.13).rgb;
    return mix(ground_scan(p, size), other, w);
}

// In the lee of a kerb, small clusters of curled leaves. Only shade
// unpainted ground, and stop as soon as a leaf is a pixel or two across.
fn litter(in: TileOut, foot: f32, base: vec3f) -> vec3f {
    let aside = in.aside;
    let p = in.site.xz;
    if (aside > 0.65 || foot > 0.044) { return base; }
    let cell = floor(p * 6.0);
    let drift = noise(cell / 9.0, 0.0) * (1.0 - smoothstep(0.09, 0.65, aside));
    if (hash(cell) + drift * 0.7 < 1.16) { return base; }
    if (frame.pool.z > 0.0) {
        let at = vec4f(in.rel, 1.0);
        let uv = vec2f(dot(at, frame.lamps[0]), 0.5 + dot(at, frame.lamps[1]) * 0.5);
        let lamp = textureSampleLevel(lamp_map, clamped, uv, 0.0);
        let above = (lamp.g - 0.5) * 128.0 - dot(at, frame.lamps[2]);
        if (lamp.r > 0.0 && above > 1.0 && above < 6.5) { return base; }
    }
    let rnd = noise4(cell, 0.0);
    let q = (fract(p * 6.0) - 0.5 - (rnd.xy - 0.5) * 0.27) / 6.0;
    let d = vec2f(cos(rnd.z * PI), sin(rnd.z * PI));
    let u = dot(q, d);
    let v = dot(q, vec2f(-d.y, d.x)) + 2.9 * u * u;
    let radius = 0.025 + rnd.w * 0.029;
    let edge = abs(v) + 0.4 * (abs(u) + 0.34 * u * u / radius - 1.34 * radius);
    let fade = 1.0 - smoothstep(0.017, 0.044, foot);
    let curl = smoothstep(-foot, foot, v);
    let colour = mix(vec3f(0.082, 0.048, 0.022), vec3f(0.36, 0.23, 0.069), rnd.y) * (0.68 + 0.61 * curl);
    let shadow = 1.0 - 0.48 * fade * (1.0 - smoothstep(-0.003, 0.008 + foot, edge));
    return mix(base * shadow, colour, fade * (1.0 - smoothstep(-0.55 * foot, 0.55 * foot, edge)));
}

fn asphalt(in: TileOut, foot: f32) -> vec3f {
    let p = in.site.xz;
    let grit = scatter(p, 3.5).r;
    let wear = scatter(p, 8.17).g - 0.222;
    relief = grit + 0.52 * wear;
    var tone = 1.0 + 0.22 * patches(p, 7.3, foot) + 0.20 * patches(p, 31.0, foot)
        + 0.12 * patches(p, 0.45, foot) + 1.45 * wear;
    // The nearest kerb switches sides at medians and side streets. Its
    // distance is useful in the gutter only. Keep repairs in ground space
    // so they continue unbroken across the triangles of a junction.
    let q = mat2x2f(0.96, 0.28, -0.28, 0.96) * p;
    // Where pipes were laid the surface is younger.
    let cell = floor(q / vec2f(19.0, 5.3));
    let luck = hash(cell);
    var split = 0.0;
    if (luck > 0.73) {
        let half = vec2f(0.94 + 4.1 * hash(cell + 9.0), 0.28 + 0.62 * hash(cell + 5.0));
        let r = q - (cell + 0.5) * vec2f(19.0, 5.3);
        // Edges set out by hand. One end runs beyond the trench, the
        // filled crack survives only in short stretches along each cut.
        let run = vec2f(r.x + r.y * (luck - 0.7), r.y + 0.072 * patches(q, 0.79, foot));
        let extra = 0.24 * smoothstep(0.06, 0.16, run.y);
        let d = abs(run) - half - vec2f(extra, 0.0);
        let edge = max(d.x, d.y) + 0.086 * wear + 0.082 * patches(q, 0.17, foot);
        let soft = foot * 0.7 + 0.004;
        let seam = smoothstep(-0.04, 0.31, patches(p, 1.25, foot) + 0.6 * patches(p, 0.24, foot));
        split = (1.0 - smoothstep(0.003, soft + 0.012, abs(edge))) * min(0.74, 0.017 / soft) * seam;
        let age = 0.79 + 0.59 * patches(p, 2.2, foot);
        tone *= mix(1.0, select(0.85, 1.12, luck > 0.92), age * (1.0 - smoothstep(-soft - 0.04, soft + 0.06, edge)));
    }
    // Sealed joints between strips of asphalt. At junctions, where
    // the corners belong to different streets, only draw the gutter.
    let dirt = noise(p / 1.3, foot / 1.3);
    var gutter = 0.0;
    if (follows(in.aside)) {
        let wander = patches(p, 0.83, foot) * 0.046 + wear * 0.061;
        let joint = abs(in.aside - 3.19 + wander);
        let aa = max(fwidth(in.aside) * 0.64, 0.006);
        let tar = (1.0 - smoothstep(0.005, 0.018 + aa, joint)) * min(1.0, 0.027 / aa);
        if (aligned) { split = max(split, tar * smoothstep(0.36, 0.64, noise(p / 10.7, foot / 10.7))); }
        gutter = (1.0 - smoothstep(0.015, 0.46, in.aside + 1.6 * wander)) * (0.51 + dirt);
        tone *= 1.0 - 0.56 * (1.0 - smoothstep(0.0, 0.089, in.aside + wander));
    }
    // Water and dust collect in the joints and beside the kerb.
    tone *= (1.0 - 0.75 * split) * (1.0 - 0.41 * gutter);
    if (in.kind.x == ASPHALT) { relief -= 0.12 * split; }
    let dust = vec3f(0.019, 0.007, -0.006) * gutter;
    return (vec3f(0.097, 0.100, 0.106) + dust) * (0.78 + 4.4 * grit) * max(0.08, tone);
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

// Only let a straight joint or wheel track follow a reliable stretch
// of kerb. The two coordinates must advance at one metre per metre,
// perpendicular to each other. A triangle spanning both sides of the
// street or two unrelated kerbs can have a plausible distance alone.
fn straight(uv: vec2f) -> bool {
    let du = dpdx(uv);
    let dv = dpdy(uv);
    let x = du * down.y - dv * across.y;
    let y = dv * across.x - du * down.x;
    let area = across.x * down.y - across.y * down.x;
    let scale = area * area;
    let error = max(abs(dot(x, x) - scale), abs(dot(y, y) - scale));
    return max(error, abs(dot(x, y))) < 0.13 * scale;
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

// A herringbone bond repeats along diagonals. The two cells of each
// paver share both an origin and a shade. Fade the narrow joints into
// the average before the pattern can alias.
fn herringbone(p: vec2f, foot: f32) -> vec2f {
    let q = p / 0.106;
    let cell = floor(q);
    let phase = i32(cell.x + cell.y) & 3;
    let long = select(vec2f(1.0, 0.0), vec2f(0.0, 1.0), phase > 1);
    let origin = cell - f32(phase & 1) * long;
    let at = q - origin;
    let edge = min(at, 1.0 + long - at) * 0.106;
    let seen = 1.0 - smoothstep(0.024, 0.12, foot);
    let joint = (1.0 - smoothstep(0.001, 0.0028 + foot * 0.7, min(edge.x, edge.y))) * min(1.0, 0.006 / foot);
    return mix(vec2f(0.057, 0.5), vec2f(joint, hash(origin)), seen);
}

// A row of small stone setts curves across the path in repeating arcs.
// Stagger the short joints in neighbouring courses. Once the gaps are
// smaller than a pixel their average darkness remains.
fn setts(p: vec2f, foot: f32, grainy_edge: f32) -> vec2f {
    let seen = 1.0 - smoothstep(0.022, 0.095, foot);
    let average = vec2f(0.145, 0.5);
    if (seen == 0.0) { return average; }
    let arc = floor(p.y / 1.26);
    let y = p.y - (arc + 0.5) * 1.26;
    let x = sqrt(0.86 * 0.86 - y * y);
    let course = (p.x - x) / 0.106;
    let row = floor(course);
    // Arc length from the centre, in stones.
    let s = y * (1.0 + y * y * (0.225 + y * y * 0.22)) / 0.099;
    let along = s + 0.5 * (row - 2.0 * floor(0.5 * row)) + 0.29 * hash(vec2f(row, arc));
    let cell = vec2f(course, along);
    let edge = 0.5 - abs(fract(cell) - 0.5);
    let gap = min(edge.x * x / 0.86, edge.y) * 0.10 + grainy_edge * 0.009;
    let joint = (1.0 - smoothstep(0.001, 0.006 + foot * 0.68, gap)) * min(1.0, 0.008 / foot);
    return mix(average, vec2f(joint, hash(floor(cell) + arc * 113.0)), seen);
}

fn paving(in: TileOut, foot: f32) -> vec3f {
    let p = in.site.xz;
    let detail = finish_at(p, 2.5).g;
    let bent = follows(in.along) && in.aside < WALK;
    let plain = vec2f(dot(p, in.lane), dot(p, vec2f(-in.lane.y, in.lane.x)));
    let uv = vec2f(in.along, in.aside);
    let colour = vec3f(0.257, 0.248, 0.233) * select(vec3f(1.0), in.rgb / 0.33, in.kind.y != 0u);
    let stain = 0.26 * patches(p, 2.7, foot) + 0.14 * patches(p, 0.6, foot) + 0.18 * patches(p, 11.0, foot);
    if (in.kind.z == LOCAL_GRID + EXPOSED_AGGREGATE) {
        // Poured panels separated by light stone strips. The binder
        // and the rough aggregate weather at different rates.
        let coarse = finish_at(p, 0.94).g;
        let seam = abs(fract(uv.x / 8.0 + 0.5) - 0.5) * 8.0;
        let band = (1.0 - smoothstep(0.058, 0.074 + foot, seam)) * min(1.0, 0.14 / foot);
        let mix_in = 0.95 + 1.3 * coarse + 0.5 * detail + 0.10 * patches(p, 0.27, foot);
        relief = 0.55 * coarse + 0.15 * detail + 0.025 * band;
        return mix(colour * mix_in, vec3f(0.42 + detail), band) * (1.0 + stain);
    }
    if (in.kind.z == LOCAL_GRID + SETTS) {
        let stone = setts(uv, foot, detail);
        relief = 0.32 * detail + 0.077 * stone.y - 0.16 * stone.x;
        let range = vec3f(0.72, 0.62, 0.55) + vec3f(0.57, 0.76, 0.92) * stone.y;
        return colour * range * (1.0 + 1.75 * detail + stain) * (1.0 - 0.64 * stone.x);
    }
    var s: vec2f;
    if (in.kind.z == LOCAL_GRID + HERRINGBONE) { s = herringbone(uv, foot); }
    else { s = slabs(select(plain, uv, bent), vec2f(SLAB, 0.83), foot); }
    relief = 0.33 * detail - 0.11 * s.x;
    return colour * (0.86 + 1.6 * detail + 0.28 * s.y) * (1.0 + stain) * (1.0 - 0.50 * s.x);
}

// Soft patches of several sizes, each turned: one alone shows its grid.
fn meadow(p: vec2f, foot: f32) -> f32 {
    let q = vec2f(0.8 * p.x - 0.6 * p.y, 0.6 * p.x + 0.8 * p.y);
    let r = vec2f(0.28 * p.x + 0.96 * p.y, 0.28 * p.y - 0.96 * p.x);
    return 0.75 * patches(q, 71.0, foot) + 0.6 * patches(p, 23.0, foot) + 0.45 * patches(r, 9.1, foot) + 0.35 * patches(q, 3.7, foot);
}

fn grass(p: vec2f, foot: f32) -> vec3f {
    // Mix two scales of real blades and clover. Only use both within a
    // few metres, where the surface can resolve the smallest leaves.
    let turn = mat2x2f(0.8, 0.6, -0.6, 0.8);
    let q = turn * p;
    var photo = textureSampleGrad(turf_map, tiled, p / 2.45, across / 2.45, down / 2.45).rgb;
    if (foot < 0.065) {
        let small = textureSampleGrad(turf_map, tiled, q / 1.47, turn * across / 1.47, turn * down / 1.47).rgb;
        let local = smoothstep(-0.33, 0.34, patches(q, 0.67, foot));
        photo = mix(photo, small, local * (1.0 - smoothstep(0.025, 0.065, foot)));
    }
    let dry = smoothstep(0.018, 0.91, meadow(p, foot) + 0.55 * patches(q, 1.3, foot) + 0.32 * patches(p, 0.31, foot));
    let shade = 1.0 + 0.43 * patches(q, 8.2, foot) + 0.26 * patches(p, 0.54, foot);
    relief = luma(photo) * 0.56;
    let blade = mix(vec3f(luma(photo)), photo, 0.66);
    return shade * blade * mix(vec3f(0.46, 0.61, 0.52), vec3f(1.46, 0.97, 0.86), dry);
}

// Six tapered blades around each root. The same planted patch survives a
// turn of the head, and the blades lean in their own directions.
struct Blade {
    @builtin(position) clip: vec4f,
    @location(0) rel: vec3f,
    @location(1) uv: vec2f,
    @location(2) tint: vec3f,
    @location(3) normal: vec3f,
}

@vertex
fn vs_lawn(@location(0) root: vec4f, @builtin(vertex_index) index: u32) -> Blade {
    let axes = mat3x3f(frame.ground[0].xyz, frame.ground[1].xyz, frame.ground[2].xyz);
    let origin = transpose(axes) * (root.xyz - frame.ground[3].xyz);
    let distance = length(origin);
    var out: Blade;
    if (distance >= 4.9 || driven_through(origin)) {
        out.clip = vec4f(0.0, 0.0, 2.0, 1.0);
        return out;
    }
    let blade = f32(index / 3u);
    let corner = index % 3u;
    let tip = corner == 2u;
    let h = fract(root.w * vec4f(59.0, 181.0, 13.0, 83.0) + blade * vec4f(0.58, 0.82, 0.37, 0.52));
    let angle = root.w * 6.283185 + blade * 2.39996;
    let lean = vec2f(cos(angle), sin(angle));
    let fade = 1.0 - smoothstep(2.6, 4.9, distance);
    let long = (0.020 + h.x * 0.027) * (0.73 + 0.65 * root.w);
    let spread = (h.yz - 0.5) * 0.062 + lean * select(0.0, long * (0.23 + h.z * 0.64), tip);
    let edge = select((f32(corner) - 0.5) * (0.0045 + 0.005 * h.w) * fade, 0.0, tip);
    let offset = spread + vec2f(-lean.y, lean.x) * edge;
    let y = select(-0.008, long * fade, tip);
    out.rel = origin + vec3f(offset.x, y, offset.y);
    out.clip = frame.clip * vec4f(out.rel, 1.0);
    out.uv = root.xz + offset;
    out.tint = select(vec3f(0.55, 0.62, 0.51), vec3f(2.08, 1.68, 1.05), tip) * (0.85 + 0.40 * h.y);
    out.normal = normalize(vec3f(lean.x, 1.95 + h.w, lean.y));
    return out;
}

@fragment
fn fs_lawn(in: Blade) -> @location(0) vec4f {
    dithered(in.clip);
    if (in_the_way(in.rel, in.clip.xy)) { discard; }
    across = vec2f(0.019, 0.0);
    down = vec2f(0.0, 0.019);
    let albedo = grass(in.uv, 0.019) * in.tint;
    let n = in.normal;
    let up = vec3f(0.0, 1.0, 0.0);
    return finished(surface_light(albedo, up, n, in.rel, 1.0, 0.0), in.rel);
}

// The slope of waves of one size that run along their own way.
// Repeat the wave field at overlapping scales. The mips conserve
// the light on the bottom and flatten waves smaller than a pixel.
fn waves(p: vec2f, size: f32, foot: f32) -> vec3f {
    let level = log2(max(1.0, foot * (256.0 / size)));
    return textureSampleLevel(noise_map, tiled, p / size, 1, level).rgb - vec3f(0.5, 0.5, 0.20);
}

// A ripple changes the reflected direction, it doesn't move the shoreline.
// Preserve the photographed sky where the reflected camera sees no land.
fn above_water(rel: vec3f, ray: vec3f, spread: f32) -> vec3f {
    var seen = mix(haze_colour(ray), sky(ray, 2.1), smoothstep(0.0, 0.19, ray.y));
    if (frame.canopy.w >= 0.0) { return seen; }
    let q = frame.mirror * vec4f(ray, 0.0);
    if (q.w <= 0.0) { return seen; }
    let at = q.xy / q.w;
    let edge = max(abs(at.x), abs(at.y));
    let level = abs(rel.y - frame.canopy.w);
    // At a secondary water level the same horizon is still useful if
    // its parallax error is small. Fade nearby, not across the lake.
    let range = length(rel);
    let weight = (1.0 - smoothstep(0.82, 1.0, edge)) * (1.0 - smoothstep(0.25 + 0.026 * range, 2.0 + 0.074 * range, level));
    if (weight > 0.0) {
        // Unresolved waves stretch a reflection more vertically than across
        // the water, especially near the horizon.
        let uv = vec2f(0.5, -0.5) * at + 0.5;
        let width = 1.15 + spread * 4.1 + 1.7 * (1.0 - smoothstep(0.01, 0.17, ray.y));
        let blur = vec2f(0.43 + 1.3 * spread, width) / vec2f(textureDimensions(reflection_map));
        var image = 0.4 * textureSampleLevel(reflection_map, clamped, uv, 0.0)
            + 0.3 * (textureSampleLevel(reflection_map, clamped, uv + blur, 0.0) + textureSampleLevel(reflection_map, clamped, uv - blur, 0.0));
        if (spread > 0.01) {
            let far = vec2f(-0.78, 2.1) * blur;
            let wide = textureSampleLevel(reflection_map, clamped, uv + far, 0.0) + textureSampleLevel(reflection_map, clamped, uv - far, 0.0);
            image = mix(image, 0.5 * wide, 0.32 * spread);
        }
        seen = seen * (1.0 - image.a * weight) + mirror_range() * image.rgb * weight;
    }
    return seen;
}

// The lane grid is continuous across tile cuts, even when the marked
// rectangle occupies just one arm of an L-shaped basin. Recover its two
// gradients per metre from the projected surface. Follow the refracted
// ray to an assumed depth of 1.8 m and paint the Ts there.
fn pool_floor(in: TileOut, offset: vec2f, foot: f32) -> vec2f {
    let lanes = f32(in.kind.z);
    if (lanes == 0.0) { return vec2f(0.0); }
    let x = dpdx(in.rel.xz);
    let y = dpdy(in.rel.xz);
    let det = x.x * y.y - x.y * y.x;
    if (abs(det) < 1e-10) { return vec2f(0.0); }
    let gradients = mat2x2f(y.y, -y.x, -x.y, x.x) * (1.0 / det);
    let u = gradients * vec2f(dpdx(in.along), dpdy(in.along));
    let v = gradients * vec2f(dpdx(in.aside), dpdy(in.aside));
    let axial = in.along + dot(u, offset);
    let side = in.aside + dot(v, offset);
    let end = (1.0 - abs(axial)) / max(0.01, length(u));
    let stripe = abs(fract(side) - 0.5) / max(0.1, length(v));
    let bar = max(stripe - 0.55, abs(end - 1.6) - 0.12);
    let line = max(stripe - 0.12, 1.6 - end);
    let aa = max(0.006, 0.72 * foot);
    let coverage = 1.0 - smoothstep(-aa, aa, min(bar, line));
    let ink = select(0.0, coverage * min(1.0, 0.22 / aa), side >= 0.0 && side <= lanes);
    // Four millimetres of grout on roughly 30 cm tiles. Filter out
    // subpixel joints before they shimmer behind the refracted image.
    let cell = vec2f(axial, side) / max(vec2f(0.01), vec2f(length(u), length(v))) * 3.2;
    let edge = (0.5 - abs(fract(cell) - 0.5)) / 3.2;
    let joint = 1.0 - smoothstep(0.0, aa + 0.002, min(edge.x, edge.y));
    return vec2f(ink, joint * min(1.0, 0.004 / aa) * (1.0 - smoothstep(0.025, 0.105, foot)));
}

fn water(in: TileOut, colour: vec3f, foot: f32) -> vec3f {
    let p = in.site.xz;
    let pool = in.kind.x == WATER && in.kind.y != 0u;
    // Wind leaves smooth streaks between rougher water.
    let wind = 0.32 + 0.82 * noise(p * vec2f(0.013, 0.03), foot * 0.03);
    // Near grazing, a single pixel spans metres of water along the
    // view and centimetres across. Use the area of that footprint,
    // leaning toward the longer axis for the non-linear reflection.
    let pixel = min(foot, length(in.rel) * frame.look.z);
    let size = mix(sqrt(pixel * foot), foot, select(0.67, 0.87, pool));
    let spread = smoothstep(0.022, 0.25, size) * 0.68 + 0.32 * smoothstep(0.22, 1.2, size);
    let turn = mat2x2f(0.8, -0.6, 0.6, 0.8);
    let q = p + 0.28 * noise4(p / 3.1, size / 3.1).yz;
    let swell = waves(q, 14.2, size);
    let ripples = waves(q, 3.84, size);
    let fine = transpose(turn) * waves(turn * q, 0.97, size).xy;
    let tiny = turn * waves(transpose(turn) * q, 0.31, size).xy;
    let gust = 0.78 + 0.76 * noise(q / 6.2, size / 6.2);
    let slope = select(wind * (0.33 * swell.xy + 0.37 * ripples.xy + 0.26 * fine + 0.17 * tiny),
        gust * (0.14 * swell.xy + 0.23 * ripples.xy + 0.085 * fine + 0.042 * tiny), pool);
    let view = normalize(in.rel);
    let n = normalize(vec3f(-slope.x, 1.0, -slope.y));
    var mirror = reflect(view, n);
    mirror.y = abs(mirror.y);
    // Distant, almost edge-on waves hide their back slopes.
    mirror = normalize(mix(mirror, vec3f(view.x, -view.y, view.z), 0.58 * (1.0 - smoothstep(0.0, 0.12, -view.y))));
    let seen = above_water(in.rel, mirror, spread);
    // Fresnel reflectance for unpolarised light. Use the same index
    // ratio for the angles on both sides and the path to the floor.
    const eta = 0.75;
    let air = saturate(dot(-view, n));
    let inside = sqrt(1.0 - eta * eta * (1.0 - air * air));
    let a = vec2f(air, eta * air);
    let b = vec2f(eta * inside, inside);
    let r = (a - b) / (a + b);
    let fresnel = 0.5 * dot(r, r);
    let sun = sunlit(in.rel, vec3f(0.0, 1.0, 0.0));
    // Waves too small to see from up there spread it.
    let alignment = saturate(dot(mirror, frame.sun.xyz));
    let power = 1.0 / mix(1.0 / 2700.0, 1.0 / 115.0, spread);
    let sparkle = pow(alignment, power) * (0.0034 * power);
    let glint = (sparkle + 0.28 * pow(alignment, 210.0)) * sun;
    var body = colour * (0.82 + 0.36 * wind + 0.30 * patches(q, 37.0, size));
    // Proximity to a surveyed bank is a proxy for how much of the
    // gravel bed shows through. Long stretches of open water keep the
    // deeper colour, broken up by broad streaks of suspended sediment.
    if (!pool) {
        let basin = patches(p + 9.0 * wind, 79.0, size);
        body *= vec3f(1.0, 1.0 + 0.25 * basin, 1.0 + 0.12 * basin);
        if (in.aside > 0.0) {
            let bottom = p + 2.6 * slope + 4.1 * noise4(q / 9.0, size / 9.0).zw;
            let gravel = 0.38 * patches(bottom, 5.2, size) + 0.21 * patches(bottom, 1.4, size);
            let shallow = smoothstep(0.06, 1.14, in.aside * (1.0 + 0.65 * gravel));
            let bed = mix(vec3f(0.035, 0.117, 0.089), vec3f(0.120, 0.198, 0.125), smoothstep(0.45, 1.0, shallow));
            body = mix(body, bed * (1.0 + 1.12 * gravel + 0.35 * basin), shallow);
        }
    }
    // The surface bends the image on the floor. Intersecting bands of
    // concentrated light stay under the glossy reflection and go away
    // under a shadow. Integrate the finer patterns away at a distance.
    if (pool) {
        let through = refract(view, n, eta);
        let path = 1.8 / max(0.25, -through.y);
        let offset = through.xz * path;
        let bottom = p + offset;
        let travel = refract(-frame.sun.xyz, vec3f(0.0, 1.0, 0.0), eta);
        let source = bottom - travel.xz * (1.8 / max(0.25, -travel.y));
        let pattern = source + 0.28 * noise4(source / 3.1, size / 3.1).yz;
        let floor_pixel = footprint(vec3f(source.x, 0.0, source.y));
        let filter_size = max(0.018, max(0.57 * size, min(0.28, 0.84 * floor_pixel)));
        let focus = waves(pattern, 3.84, filter_size).z;
        let shimmer = waves(turn * pattern, 1.55, filter_size).z;
        // Moonlight and diffuse light from the banks cannot focus the
        // same way as unfiltered sunlight passing through the surface.
        let light = (1.12 * focus + 0.38 * shimmer) * smoothstep(0.03, 1.6, luma(frame.sunlight.rgb));
        let marks = pool_floor(in, offset, foot);
        let ink = marks.x;
        // Pale ceramic shows through bright pools most clearly when
        // looking down. At grazing angles the body keeps its blue tint.
        let glaze = saturate(2.4 * luma(colour)) * (0.085 + 0.53 * smoothstep(0.05, 0.83, air));
        let tile = mix(colour * vec3f(0.72, 1.25, 1.01), vec3f(0.72, 0.89, 0.96), glaze);
        let floor = mix(tile, colour * vec3f(0.116, 0.129, 0.164), ink);
        body = floor * (1.0 - 0.28 * marks.y + 0.57 * patches(bottom, 2.8, foot) + light * sun);
        body += vec3f(0.215, 0.188, 0.164) * max(light, 0.0) * sun * (1.0 - 0.81 * ink);
        // Haze on the way back up lets even the black markings take
        // some colour from the water, more at shallow viewing angles.
        let clear = exp(-path * vec3f(0.34, 0.207, 0.168));
        body = mix(colour * vec3f(0.49, 0.92, 0.82), body, clear);
    }
    let lamps = street_lamps(in.rel, n);
    var highlights = frame.sunlight.rgb * glint;
    if (frame.canopy.w >= 0.0 && lamps.light.r > 0.001) {
        let l = lamp_direction(lamps.slope);
        // The lens occupies a tiny fraction of a texel in the reflected
        // view. Spread its highlight over the unresolved ripples as well.
        let strength = mix(130.0, 14.0, spread);
        let image = pow(saturate(dot(l, mirror)), strength);
        highlights += lamps.light * (image * strength * (0.025 + 0.12 * fresnel));
    }
    // A light pool lining returns more of the direct beam than a lake.
    let direct = select(vec3f(0.40), vec3f(0.73, 0.57, 0.65), pool);
    let fill = frame.skylight.rgb + direct * frame.sunlight.rgb * sun + 0.61 * lamps.light;
    return mix(body * fill, seen, fresnel) + highlights;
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

fn rock(p: vec3f, foot: f32) -> vec3f {
    // Keep detail on the face of the cliff, even where its plan is thin.
    let q = p.xz + p.y * vec2f(0.54, 1.13);
    return vec3f(0.27, 0.262, 0.25) * (1.0 + 0.45 * patches(q, 3.7, foot)
        + 0.35 * patches(q, 0.7, foot) + 0.25 * speckle(q, 0.05, foot));
}

fn woodland(in: TileOut, foot: f32) -> vec3f {
    let p = in.site.xz;
    let grade = normalize(in.normal).y;
    let cliffs = smoothstep(0.29, 0.56, grade + 0.13 * patches(p, 12.0, foot));
    let broad = patches(p, 11.0, foot) + 0.6 * patches(p, 3.1, foot);
    // Leaf litter under individual trees. In the distance the canopy
    // closes over the ground as fewer trees get their own geometry.
    let litter = mix(vec3f(0.070, 0.085, 0.036), vec3f(0.150, 0.125, 0.075), saturate(0.45 + broad));
    var c = litter * (1.0 + 0.7 * speckle(p, 0.06, foot));
    let far = smoothstep(52.0, 197.0, length(in.rel));
    if (far > 0.0) {
        // Crowns block each other on the side facing away from the sun.
        // Sample the same irregular height field a few metres up-sun.
        let stand = noise4(p / 44.0, foot / 44.0);
        let q = p + 13.0 * stand.yz;
        let crown = patches(q, 4.8, foot);
        let higher = patches(q + 4.5 * frame.sun.xz, 4.8, foot) - crown;
        let exposure = 1.0 - 0.64 * smoothstep(-0.12, 0.48, higher);
        let colour = mix(vec3f(0.013, 0.035, 0.017), vec3f(0.076, 0.108, 0.034),
                         saturate(0.62 * stand.x + 0.10 + 0.47 * broad + 0.28 * crown));
        let flecks = 0.65 * patches(q, 1.7, foot) + 0.35 * patches(q, 0.63, foot);
        c = mix(c, colour * exposure * (0.85 + 0.61 * crown + flecks), far);
    }
    if (cliffs < 1.0) { c = mix(rock(in.site, foot), c, cliffs); }
    return c;
}

fn ground_albedo(in: TileOut, foot: f32) -> vec3f {
    let p = in.site.xz;
    switch in.kind.x {
        case ASPHALT: { return asphalt(in, foot) * select(vec3f(1.0), in.rgb / 0.12, in.kind.y != 0u); }
        case PAVING: { return paving(in, foot); }
        case KERB: {
            // Blocks of a metre, each a little different.
            let detail = grain(p, 2.4);
            let scrape = patches(p, 0.18, foot) * 0.49 + detail - 0.11;
            relief = detail + 0.22 * scrape;
            let along = select(dot(p, in.lane), in.along, follows(in.along)) / SLAB;
            let joint = (1.0 - smoothstep(0.006, 0.012 + foot, (0.5 - abs(fract(along) - 0.5)) * SLAB)) * min(1.0, 0.02 / foot);
            let stain = 0.91 + 0.36 * patches(p, 2.1, foot) + 0.72 * scrape;
            let stone = 0.67 + 1.5 * detail + 0.34 * hash(vec2f(floor(along), 3.0));
            return tint(in, vec3f(0.41, 0.383, 0.343)) * stain * stone * (1.0 - 0.67 * joint);
        }
        case GRASS: { return grass(p, foot) * select(vec3f(1.0), in.rgb / 0.14, in.kind.y != 0u); }
        case WOODLAND: { return woodland(in, foot); }
        case FARMLAND: {
            let field = patches(p, 90.0, foot);
            let rows = sin((p.x * 0.8 + p.y * 0.6) * 8.4) * (1.0 - smoothstep(0.12, 0.35, foot));
            return mix(vec3f(0.205, 0.215, 0.085), vec3f(0.290, 0.235, 0.130), clamp(0.5 + field, 0.0, 1.0)) * (1.0 + 0.09 * rows + 0.3 * speckle(p, 0.09, foot) + 0.12 * patches(p, 14.0, foot));
        }
        case SAND: {
            // Irregular, overlapping scuffs over long, broken ripples.
            let grit = grain(p, 1.65) - 0.11;
            let sand = scatter(p, 3.84).b - 0.233;
            let shift = p + 0.67 * noise4(p / 1.9, foot / 1.9).yz;
            let churn = patches(shift, 0.73, foot);
            let ripple = sin(dot(p, vec2f(24.0, 13.0)) + churn * 11.0) * (1.0 - smoothstep(0.02, 0.14, foot));
            let tracks = speckle(shift, 0.19, foot) * (0.5 + patches(p, 2.1, foot));
            relief = 0.48 * grit + 0.21 * churn + 0.37 * tracks + 0.034 * ripple + 1.23 * sand;
            let ground = tint(in, vec3f(0.420, 0.349, 0.250));
            return ground * (1.0 + 0.26 * patches(p, 7.2, foot) + 0.19 * churn + 0.76 * grit + 0.31 * tracks + 0.24 * speckle(p, 0.035, foot) + 0.66 * sand);
        }
        case ROCK: { return tint(in, rock(in.site, foot)); }
        case GRAVEL: { return tint(in, vec3f(0.355, 0.325, 0.28)) * (1.0 + 0.15 * patches(p, 3.0, foot) + 0.6 * speckle(p, 0.022, foot)); }
        case BALLAST: { return vec3f(0.215, 0.195, 0.175) * (1.0 + 0.2 * patches(p, 2.2, foot) + 0.95 * speckle(p, 0.045, foot)); }
        case PITCH: {
            if (in.kind.y != 0u) {
                // Loose grains over a compacted surface, darker in streaks
                // and where a brush has just passed over the dust.
                let grit = finish_at(p, 2.1).g;
                let dragging = patches(p * vec2f(1.0, 0.12), 0.15, foot);
                let scuffs = speckle(p + noise4(p / 0.8, foot / 0.8).xy * 0.1, 0.054, foot);
                relief = 0.17 * grit + 0.081 * scuffs;
                var colour = in.rgb;
                if (in.kind.z != 0u) {
                    // Intersect the pixel with the stripe [-1, 1]. Even a
                    // line narrower than a single sample remains continuous.
                    let width = max(fwidth(in.aside), 0.01);
                    let lo = max(-1.0, in.aside - 0.5 * width);
                    let hi = min(1.0, in.aside + 0.5 * width);
                    colour = mix(colour, unpack_rgb(in.kind.z), saturate((hi - lo) / width));
                }
                return colour * (1.0 + grit + 0.31 * patches(p, 4.6, foot) + 0.24 * dragging + 0.22 * scuffs);
            }
            return vec3f(0.115, 0.235, 0.085) * (1.0 + 0.10 * sign(sin(p.x * 0.9)) * (1.0 - smoothstep(1.0, 3.0, foot)) + 0.25 * speckle(p, 0.04, foot));
        }
        default: {
            let broad = meadow(p, foot);
            let fine = 1.0 + 0.22 * patches(p, 0.5, foot) + 0.4 * speckle(p, 0.04, foot);
            if (in.kind.y != 0u) { return distant(in, p, foot) * fine; }
            // Unclassified margins and verges. Let the ground show through
            // the sparser blades, especially in the drier patches.
            let soil = mix(vec3f(0.095, 0.091, 0.054), vec3f(0.196, 0.146, 0.084), saturate(0.47 + broad));
            let bare = smoothstep(-0.23, 0.68, broad + 0.8 * patches(p, 0.41, foot));
            return mix(grass(p, foot), soil * fine, 0.18 + 0.48 * bare);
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
    // Repainted repairs keep the full width of a line. Wear follows
    // the aggregate, independently of where the previous cut ended.
    let detail = grain(p, 2.4);
    let worn = smoothstep(0.025, 0.17, relief) * smoothstep(0.025, 0.14, detail);
    let bare = smoothstep(0.10, 0.36, patches(p, 0.9, foot) * 0.8 + patches(p, 0.07, foot) * 0.6);
    let chips = smoothstep(0.11, 0.48, 0.18 - detail + 0.45 * bare);
    return mix(c * mix(0.47, 1.0, worn) + detail * 0.25, under, 0.48 * bare * chips);
}

// Tilts a surface by the slope of `relief` between neighbouring pixels.
fn embossed(n: vec3f, rel: vec3f) -> vec3f {
    let right = dpdx(rel);
    let below = dpdy(rel);
    let u = cross(below, n);
    let v = cross(n, right);
    let area = dot(right, u);
    let slope = 0.030 * (dpdx(relief) * u + dpdy(relief) * v);
    // A scan includes colour changes, not just height. Integrate the slope
    // over at least 6 mm and limit steep edges to a 1:4 gradient. Otherwise
    // a single dark grain can flip the lighting of an entire pixel quad.
    let width2 = max(dot(right, right), dot(below, below));
    let scale = inverseSqrt(max(1e-20, area * area + 0.000036 * width2 + 16.0 * dot(slope, slope)));
    return normalize(n - sign(area) * scale * slope);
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
    let alongside = follows(in.aside);
    aligned = straight(vec2f(in.along, in.aside));
    let lake = vec3f(0.009, 0.062, 0.078);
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
    // Bitumen shines between the stones. Keep the sparkle of its smaller
    // facets in a broad highlight when the camera is farther away.
    var roughness = 0.0;
    if (in.kind.x == ASPHALT || beads > 0.0) {
        let aggregate = patches(in.site.xz, 1.8, foot);
        roughness = clamp(0.56 + 0.90 * relief + 0.17 * aggregate, 0.49, 0.84);
        // Intermittent polish from passing tyres. Only in triangles
        // where distance from the kerb increases at about a metre per metre.
        if (in.kind.x == ASPHALT && in.aside < 3.6 && aligned) {
            let track = abs(abs(in.aside - 1.91 + aggregate * 0.22) - 0.81);
            let wear = (1.0 - smoothstep(0.03, 0.49 + foot, track)) * (0.55 + 0.9 * patches(in.site.xz, 5.8, foot)) * (1.0 - smoothstep(0.12, 0.32, foot));
            roughness = max(0.40, roughness - 0.095 * wear);
            albedo *= 1.0 - 0.17 * wear;
        }
        relief *= 0.62;
    } else if (in.kind.x == PAVING || in.kind.x == KERB) {
        roughness = 0.78;
    } else if (in.kind.x == SAND && in.aside > 0.0) {
        // Water left in the sand darkens it. Right at the edge a thin
        // film of water catches the sun, even after the waves recede.
        let line = in.aside + 0.19 * patches(in.site.xz, 1.9, foot) + 0.069 * relief;
        albedo *= mix(vec3f(1.0), vec3f(0.56, 0.50, 0.44), smoothstep(0.47, 0.79, line));
        let wet = smoothstep(0.77, 1.01, line);
        roughness = mix(0.82, 0.27, wet);
        relief *= 1.0 - 0.61 * wet;
    }
    // A triangle with both edges snapped to kerbs can report zero
    // distance across the entire lane. Keep the gutter on its own side.
    if (alongside && (in.kind.x == ASPHALT || (in.kind.x == PAVING && in.kind.z < LOCAL_GRID))) {
        albedo = litter(in, foot, albedo);
    }
    var c = surface_light(albedo, n, embossed(n, in.rel), in.rel, 1.0, roughness);
    if (beads > 0.0) { c += albedo * beads * returned(in.rel); }
    if (in.kind.x == 1u && in.kind.y != 0u) {
        // Dark and perfectly level in the photo is a lake.
        let wet = smoothstep(0.9997, 0.99997, n.y) * (1.0 - smoothstep(0.06, 0.10, luma(in.rgb)));
        if (wet > 0.0) { c = mix(c, water(in, lake, foot), wet); }
    }
    return finished(c, in.rel);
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
    let base = select(0.135, 0.075, in.kind.z == BACKLIT);
    let fresnel = base + (0.98 - base) * pow(1.0 - facing, 5.0);
    let scene = reflected(in.rel, mirror, 1.7 + smoothstep(0.04, 0.25, foot) * 2.5);
    if (in.kind.z == BACKLIT) {
        // Lightbox behind glass. At grazing angles the street wins over
        // the light behind the diffuser, just as it does on a shop window.
        let colour = tint(in, vec3f(0.7));
        let scattering = 0.88 + 0.30 * patches(uv, 2.1, foot) + 0.18 * patches(uv, 0.57, foot);
        let daylight = mix(vec3f(0.13), colour, 0.38) * frame.skylight.rgb;
        let panel = (daylight + colour * frame.sunlight.w * 1.23) * scattering;
        return mix(panel, scene, fresnel) * (1.0 + 0.12 * pane);
    }
    if (in.kind.z == SHOWCASE) {
        // One display can continue across a curved wall. The artist places
        // it on the same 4x4 sheet as ordinary shops. Keep the projected
        // room inside its cell even when looking along the glass.
        let sheet = vec2f(in.along, 1.0 - in.aside);
        let q = sheet * 4.0;
        let shift = vec2f(dot(ray, vec3f(n.z, 0.0, -n.x)), -ray.y) / max(facing, 0.25);
        let room = floor(q) + clamp(fract(q) + clamp(0.13 * shift, vec2f(-0.105), vec2f(0.105)), vec2f(0.016), vec2f(0.984));
        let display = textureSampleGrad(shop_map, tiled, room * 0.25, dpdx(sheet), dpdy(sheet)).rgb;
        let bulbs = mix(vec3f(0.64), vec3f(1.42, 1.27, 1.06), frame.sunlight.w);
        let behind = display * tint(in, vec3f(1.0)) * (bulbs + 0.42 * frame.skylight.rgb);
        return mix(behind, scene, fresnel) * (1.0 + 0.08 * pane);
    }
    // Move the back wall with the eye, while the room divisions, mullions
    // and occupants' lights stay fixed to the building. Near-horizontal
    // glass (skylights, canopies) shows the environment alone.
    let colour = tint(in, vec3f(0.05, 0.08, 0.09));
    let exterior = colour * (frame.skylight.rgb * 0.54 + lamplight(in.rel, n));
    let reflection = scene * vec3f(0.85, 0.96, 0.99);
    if (abs(n.y) > 0.65) { return mix(exterior, reflection, 0.15 + 0.73 * fresnel); }
    let size = vec2f(5.7, 4.0);
    let at = uv / size;
    let id = floor(at);
    let key = hash(id + 71.0);
    let row = hash(vec2f(id.y, 11.0));
    let temper = hash(id + 373.0);
    let shift = slide * (0.92 / max(facing, 0.25)) / size;
    let local = (fract(at) - 0.5) * vec2f(0.82, 0.77);
    let back = 0.5 + local + clamp(shift, vec2f(-0.085, -0.11), vec2f(0.085, 0.11));
    let spot = vec2f(select(back.x, 1.0 - back.x, key > 0.5), 1.0 - back.y);
    let unit = vec2f(0.04 + 0.25 * floor(hash(id) * 3.999), 0.79);
    let room = textureSampleLevel(room_map, tiled, unit + spot * vec2f(0.166, 0.195), clamp(log2(foot * 36.0), 0.0, 5.0)).rgb;
    // Broad pools of cool office light beside smaller warm rooms. A room
    // seen edge on is mostly wall, with less light reaching the street.
    let white = mix(vec3f(1.2, 0.92, 0.65), vec3f(0.71, 0.94, 1.17), temper);
    let on = smoothstep(0.36, 0.55, 0.65 * key + 0.35 * row);
    let artificial = white * (0.048 + on * (0.41 + 0.76 * temper));
    let light = mix(frame.skylight.rgb * 0.46, artificial, frame.sunlight.w);
    let inside = mix(room, vec3f(luma(room)), 0.34) * light * (0.26 + 0.74 * facing);
    return mix(inside + exterior, reflection, fresnel) * (1.0 + 0.15 * pane);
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
    let plane = surface_uv(p, n);
    let finish = in.kind.z;
    let upright_boards = finish == VERTICAL_TIMBER;
    let uv = select(plane, plane.yx, upright_boards);
    if (finish == GLASS || finish == SHOWCASE || finish == BACKLIT) { return finished(glazing(in, n, uv, foot), in.rel); }
    across = dpdx(uv);
    down = dpdy(uv);
    relief = 0.0;
    let streak = noise(uv * vec2f(1.1, 0.12), foot) - 0.5;
    var out = Front(vec3f(0.5), vec3f(0.0));
    var open = 1.0;
    var gloss = 0.0;
    let timber = finish == TIMBER || upright_boards || finish == SOLID_WOOD;
    if (timber || finish == BOARD_FORMED) {
        // Both sawn boards and concrete cast against them carry the grain.
        // Use the wall base so the courses continue around corners.
        let pitch = select(0.225, select(0.158, 0.196, upright_boards), timber);
        let course = select(uv.y, in.along, in.aside > 0.0 && !upright_boards) / pitch;
        let row = floor(course);
        let t = fract(course);
        let edge = min(t, 1.0 - t) * pitch;
        let joint = (1.0 - smoothstep(0.0, 0.009 + foot, edge)) * min(1.0, 0.013 / foot);
        let visible = select(1.0 - smoothstep(0.025, 0.14, foot), 0.0, finish == SOLID_WOOD);
        let board = hash(vec2f(row, 31.0)) - 0.5;
        let warp = patches(uv, 0.64, foot);
        let fibres = patches(vec2f(uv.x * 0.052, uv.y + warp * 0.035), 0.023, foot);
        let print = finish_at(uv, 2.25);
        let tooth = print.r + select(0.50 * print.g, 0.0, timber);
        relief = tooth * select(0.40, 0.22, timber) + visible * (0.06 * t - joint * 0.24 + fibres * 0.045);
        let sawn = visible * (0.42 * board - 0.66 * joint) + 0.42 * fibres;
        let weather = 0.19 * streak + 0.26 * warp + 0.23 * patches(uv, 3.5, foot);
        out.albedo = tint(in, vec3f(0.28)) * max(0.15, 1.0 + weather + sawn * select(0.47, 1.0, timber) + 1.6 * tooth);
    } else if (finish == TREAD || finish == RIBBED) {
        // Keep the raised pattern in the model's frame. Filter away
        // the profile and its highlight at the same distance.
        let tread = finish == TREAD;
        let period = select(0.072, 0.029, tread);
        let cell = abs(fract(vec2f(in.along, in.aside) / period) - 0.5);
        let edge = select(cell.x, length(cell), tread);
        let sharp = 1.0 - smoothstep(0.15, 0.65, foot / period);
        let crest = 1.0 - smoothstep(0.08, select(0.49, 0.32, tread), edge);
        let groove = smoothstep(select(0.33, 0.18, tread), select(0.45, 0.29, tread), edge)
            * select(1.0, 1.0 - smoothstep(0.29, 0.43, edge), tread);
        relief = sharp * (0.11 * crest - 0.06 * groove);
        out.albedo = in.rgb * (0.91 + sharp * (0.28 * crest - 0.47 * groove));
        gloss = select(0.05, 0.21, tread);
    } else if (finish == FABRIC) {
        // The camera sees the shadowed side of backlit canvas. Admit
        // transmitted sunlight only if the far side can actually see it.
        let weave = patches(uv, 0.012, foot);
        out.albedo = tint(in, vec3f(0.72)) * (0.98 + 0.21 * weave + 0.081 * patches(uv, 0.38, foot));
        let back = max(0.0, -dot(n, frame.sun.xyz));
        if (back > 0.0) {
            out.glow = out.albedo * frame.sunlight.rgb * (0.29 * back * sunlit(in.rel, -n));
        }
        relief = 0.017 * weave;
    } else if (finish == LUMINAIRE) {
        out.albedo = tint(in, vec3f(0.85));
        out.glow = out.albedo * frame.sunlight.w * 2.2;
    } else if (finish == RIPRAP) {
        let stone = vec2f(p.x + p.z * 0.69, p.y + p.z * 0.42 - p.x * 0.22);
        let flaws = 0.92 * patches(stone, 0.31, foot) + 0.67 * patches(stone, 0.094, foot);
        let streaks = patches(stone * vec2f(0.37, 2.6) + 0.074 * flaws, 0.12, foot);
        let chip = finish_at(uv, 1.63).g;
        let dry = in.rgb * max(0.18, 0.95 + 0.52 * flaws + 0.43 * streaks + 1.70 * chip);
        let wet = 1.0 - smoothstep(0.11 - foot, 0.60 + foot, in.along - flaws * 0.43);
        let moss = smoothstep(0.08, 0.44, streaks - 0.64 * flaws) * wet;
        out.albedo = mix(dry, dry * vec3f(0.23, 0.31, 0.30), wet) * mix(vec3f(1.0), vec3f(0.75, 0.95, 0.39), moss);
        relief = 0.38 * flaws + 0.112 * streaks + 0.75 * chip;
        gloss = 0.093 * wet;
    } else if (finish == QUAY) {
        let stone = vec2f(uv.x, in.along);
        let mottling = patches(uv, 0.26, foot);
        let block = slabs(stone + 0.038 * mottling, vec2f(0.98, 0.39), foot);
        let chip = finish_at(uv, 2.6).g;
        relief = 0.78 * chip + 0.11 * mottling - 0.45 * block.x;
        let dry = tint(in, vec3f(0.26)) * (0.67 + 0.66 * block.y + 0.23 * streak + 0.26 * mottling + 2.0 * chip) * (1.0 - 0.58 * block.x);
        // Darken the submerged courses and the band reached by spray.
        let line = 0.18 + 0.24 * mottling + 0.17 * patches(uv, 1.9, foot);
        let damp = 1.0 - smoothstep(line - foot, line + 0.41 + foot, in.along);
        out.albedo = mix(dry, dry * vec3f(0.25, 0.34, 0.23), damp);
        gloss = 0.071 * damp;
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
                let grit = finish_at(uv, 3.4).g;
                relief = 0.6 * grit;
                out.albedo = tint(in, vec3f(0.27, 0.265, 0.255)) * (0.98 + 1.5 * grit + 0.32 * patches(uv, 5.0, foot) + 0.18 * patches(uv, 0.9, foot));
            }
            case CONCRETE: {
                let form = abs(fract(uv.y / 1.25) - 0.5) * 1.25;
                let seam = smoothstep(0.608 - foot, 0.618, form) * min(1.0, 0.02 / foot) * (1.0 - smoothstep(0.05, 0.2, foot));
                let grit = finish_at(uv, 2.6).g;
                relief = 0.23 * grit - 0.16 * seam;
                out.albedo = tint(in, vec3f(0.42, 0.41, 0.39)) * (0.98 + 1.55 * grit - 0.38 * seam + 0.24 * streak + 0.27 * patches(uv, 1.9, foot));
            }
            case RAIL: { out.albedo = vec3f(0.30, 0.27, 0.25) * (1.0 + 0.2 * patches(p.xz, 0.4, foot)); gloss = select(0.1, 0.5, n.y > 0.8); }
            case TUNNEL_LINING: {
                let grit = finish_at(uv, 3.2).g;
                let joint = slabs(uv, vec2f(3.6, 1.3), foot);
                relief = 0.25 * grit - 0.12 * joint.x;
                let face = tint(in, vec3f(0.43, 0.42, 0.39));
                let stain = 0.17 * streak + 0.19 * patches(uv, 1.32, foot);
                out.albedo = face * (0.86 + 1.55 * grit + stain + 0.21 * joint.y) * (1.0 - 0.42 * joint.x);
                // A small share of the light scatters back between the walls.
                // The strip lights themselves are in the lower half of lamp_map.
                out.glow = out.albedo * vec3f(0.076, 0.068, 0.055);
                open = 0.53;
            }
            case METAL: {
                let brush = patches(uv * vec2f(0.13, 1.0), 0.014, foot);
                let grain = finish_at(uv, 2.2).g;
                relief = 0.044 * grain + 0.005 * brush;
                let metal = tint(in, vec3f(0.30, 0.32, 0.33));
                out.albedo = metal * (0.87 + 0.16 * streak + 0.078 * brush + 0.31 * grain);
                gloss = 0.11 + 0.31 * smoothstep(0.08, 0.5, luma(metal));
            }
            default: {
                let plaster = finish_at(uv, 2.8).b;
                relief = 0.28 * plaster;
                out.albedo = tint(in, vec3f(0.52, 0.48, 0.42)) * (1.0 + 1.6 * plaster + 0.16 * streak + 0.14 * patches(uv, 0.8, foot));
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
        let eave = select(0.46, 0.0, finish == QUAY || finish == RIPRAP);
        open *= 1.0 - vertical * (0.52 * exp(-base * 7.0) + eave * exp(-ceiling * 2.8));
    }
    let roughness = select(0.84, 0.58, timber);
    let polished = select(roughness, clamp(0.56 - gloss, 0.31, 0.54), gloss > 0.0);
    let metal = select(0.0, bare_metal(tint(in, out.albedo)), (in.kind.x == METAL && finish != RIBBED) || in.kind.x == RAIL);
    var c = material_light(out.albedo, n, embossed(n, in.rel), in.rel, open, polished, metal) + out.glow;
    gloss *= 1.0 - smoothstep(0.0, 0.19, metal);
    if (gloss > 0.0) {
        let ray = normalize(in.rel);
        let mirror = reflect(ray, n);
        let glance = pow(1.0 - clamp(-dot(n, ray), 0.0, 1.0), 5.0);
        let shine = gloss + (1.0 - gloss) * 0.32 * glance;
        c = mix(c, reflected(in.rel, mirror, select(4.0, 2.5, finish == MARBLE)), shine);
    }
    return finished(c, in.rel);
}
