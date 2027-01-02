// Aerial imagery draped on the ground (render/layers/aerial.rs, aerial_gpu.rs),
// appended to scene.wgsl + env_common.wgsl.

struct Aerial {
    // path points, left and right half-widths, feather (metres)
    mask: vec4f,
    // opacity (registration quality), night tone, distance fade start, end
    look: vec4f,
    // Driven road fade start and end, photo confidence, distance driven.
    road: vec4f,
    // Layers → Perceived road strength (0 off), mip bias, forward reach, urban kerb
    overlay: vec4f,
    asphalt: vec4f, // linear median, stripe confidence, confirmed divider offset, travel since survey
    paint: array<vec4f, 2>, // signed offsets of recorded solid and dashed lines
    runs: array<vec4f, 16>, // confirmed paint by metre, starting 24 m behind
    frontage: array<vec4f, 24>, // widths of road and outer parking on each side
    // scene (x, z) pairs, two per entry (aerial.rs MAX_POINTS)
    points: array<vec4f, 24>,
    map_uv: array<vec4f, 2>, // scene x,z,1 -> local road texture u,v
    lanes: vec4f, // scene -> observed lanes (road.wgsl transforms), or zero
    pavement: vec4f, // asphalt (0 off, 1 on, 2 on a replay's laid road, negative in Fast), seen half widths and metres ahead where they end
    pose: vec4f, // car heading (cos, sin), east, north (metres)
    wake: vec4f, // manoeuvring 0..1, seen half widths and metres behind where they end
    pull_in: array<vec4f, 2>, // centre and axis, then half widths and fade
    kerbs: array<vec4f, 4>, // two states of the roadside, two rows per scene-to-memory transform
    carry: vec4f, // metres the kerbs lie beyond the map: ahead left and right, behind left and right
    markings: array<vec4f, 2>, // scene to the visible parking paint, opacity and scale
    far_uv: array<vec4f, 2>, // as map_uv, to the coarser map around it
    segments: array<vec4u, 64>, // 16 x 16 cells, first and exclusive last path point
    patches: array<vec4f, 12>, // six stationary vehicle footprints, same layout as pull_in
}

// Corners north-west, north-east, south-east, south-west; uv (u0, v0, u1, v1).
struct Leaf {
    north: vec4f,
    south: vec4f,
    uv: vec4f,
    masked: vec4f, // mask, raised steps, grade steps, packed edge counts
}

@group(1) @binding(8) var<uniform> aerial: Aerial;
@group(1) @binding(9) var<uniform> leaves: array<Leaf, 112>; // aerial_gpu/painter.rs SLOTS
// Patches of the raised mesh: leaf << 16 | south << 8 | east.
@group(1) @binding(19) var<uniform> mesh: array<vec4u, 512>;
@group(2) @binding(0) var photo: texture_2d<f32>;
@group(2) @binding(1) var photo_sampler: sampler;
@group(1) @binding(10) var markings: texture_2d<f32>;
@group(1) @binding(11) var roads: texture_2d<f32>;
@group(1) @binding(12) var cover: texture_2d<f32>;
@group(1) @binding(13) var asphalt_map: texture_2d<f32>;
@group(1) @binding(14) var asphalt_sampler: sampler;
@group(1) @binding(15) var lanes: texture_2d<f32>;
@group(1) @binding(18) var kerbs: texture_2d<f32>;

// Above the road floor (y ≤ 0.006 off the bank) and the valley (−0.085).
const AERIAL_Y: f32 = 0.04;
// Land below our own bridge starts lower, just under the paint on our lanes
// (paint.rs), which run over its rim.
const BED: f32 = 0.005;

struct AerialOut {
    @builtin(position) clip: vec4f,
    @location(0) world: vec3f,
    @location(1) uv: vec2f,
    @location(2) @interpolate(flat) masked: f32,
    @location(3) @interpolate(flat) map: vec4f, // scene metres to tile uv
}

fn leaf_map(leaf: Leaf) -> vec4f {
    let east = leaf.north.zw - leaf.north.xy;
    let down = leaf.south.zw - leaf.north.xy;
    let det = east.x * down.y - east.y * down.x;
    return vec4f(down.y, -down.x, -east.y, east.x) * (leaf.uv.zzww - leaf.uv.xxyy) / det;
}

// The ground's normal, and whether it rises or sinks here: no lane guess runs
// up a bank or down into a valley. The flat ground keeps both.
var<private> upward: vec3f = vec3f(0., 1., 0.);
var<private> hill: f32 = 0.;
// Below our own bridge nothing counts that the car saw from up there.
var<private> sunk: bool = false;
// Metres past the kerb the map drew, once `aerial_colour` ran.
var<private> past_kerb: f32 = 4.;

// Where the ground is raised or sunk beside our road it is drawn as a mesh of
// its own. The rest shows in whatever that leaves out, and ends where the land
// is sunk below our own bridge.
struct RaisedOut {
    @builtin(position) clip: vec4f,
    @location(0) world: vec3f,
    @location(1) uv: vec2f,
    @location(2) @interpolate(flat) masked: f32,
    @location(3) @interpolate(flat) map: vec4f,
    @location(4) normal: vec3f,
}

const FLAT: f32 = 0.02;

// A leaf has `masked.y`² squares, a patch of it 8², six vertices each
// (aerial_gpu/ground.rs `PATCH`).
@vertex
fn vs_raised(@builtin(vertex_index) i: u32, @builtin(instance_index) nth: u32) -> RaisedOut {
    let own = mesh[nth / 4u][nth % 4u];
    let leaf = leaves[own >> 16u];
    let side = u32(leaf.masked.y);
    let cell = i / 6u;
    var order = array<vec2u, 6>(vec2u(0u, 0u), vec2u(0u, 1u), vec2u(1u, 0u), vec2u(1u, 0u), vec2u(0u, 1u), vec2u(1u, 1u));
    let square = 8u * vec2u(own & 255u, (own >> 8u) & 255u) + vec2u(cell % 8u, cell / 8u);
    let east = (leaf.north.zw - leaf.north.xy) / f32(side);
    let south = (leaf.south.zw - leaf.north.xy) / f32(side);
    var out: RaisedOut;
    let corner = leaf.north.xy + east * f32(square.x) + south * f32(square.y);
    let rise = vec4f(lift_at(corner), lift_at(corner + east), lift_at(corner + south), lift_at(corner + east + south));
    let t = vec2f(square + order[i % 6u]) / f32(side);
    let p = leaf.north.xy + (leaf.north.zw - leaf.north.xy) * t.x + (leaf.south.zw - leaf.north.xy) * t.y;
    if (all(abs(rise) < vec4f(FLAT))) {
        out.clip = vec4f(2., 2., 2., 1.);
        return out;
    }
    let grade = vec2f(lift_at(p + vec2f(1., 0.)) - lift_at(p - vec2f(1., 0.)), lift_at(p + vec2f(0., 1.)) - lift_at(p - vec2f(0., 1.)));
    out.world = vec3f(p.x, select(AERIAL_Y, BED, any(rise <= vec4f(-FLAT))) + lift_at(p), p.y);
    out.clip = project(out.world);
    out.normal = vec3f(-0.5 * grade.x, 1., -0.5 * grade.y);
    out.uv = mix(leaf.uv.xy, leaf.uv.zw, t);
    out.masked = leaf.masked.x;
    out.map = leaf_map(leaf);
    return out;
}

@fragment
fn fs_raised(in: RaisedOut) -> @location(0) vec4f {
    upward = normalize(in.normal);
    let low = in.world.y < BED + 0.005;
    // The rim looks like the flat ground it meets. That gives way down on the
    // bank: higher up a line of equal depth shows the field's cells.
    sunk = low && in.world.y < BED - 1.2;
    hill = select(smoothstep(0.3, 0.8, in.world.y - AERIAL_Y), smoothstep(0.4, 1.2, BED - in.world.y), low);
    let colour = aerial_colour(AerialOut(in.clip, in.world, in.uv, in.masked, in.map), false);
    if (low) { return colour; }
    // The mesh is coarser than a kerb: our road and its paint stay flat, also
    // where a bank reaches over it. Higher up a hole would show what is under
    // the hill. A road that climbs away from ours hardly tilts.
    let scan = measured_edge(in.world.xz);
    let ours = hill < 0.6 && (length(in.normal.xz) > 0.2 || in.world.y < AERIAL_Y + 0.03);
    let kerb = select(4., min(past_kerb, network_edge(in.world.xz)), ours);
    if (min(kerb, select(4., scan.d, scan.sure > 0.5)) < 0.12) {
        discard;
    }
    return colour;
}

// An instance is a leaf in `masked.z`² squares, one where our road is level.
// Drawn after the mesh above, and as deep as below the paint (scene.wgsl).
@vertex
fn vs_aerial(@builtin(vertex_index) i: u32, @builtin(instance_index) nth: u32) -> AerialOut {
    let leaf = leaves[nth];
    let side = u32(leaf.masked.z);
    let cell = i / 6u;
    var order = array<vec2u, 6>(vec2u(0u, 0u), vec2u(0u, 1u), vec2u(1u, 0u), vec2u(1u, 0u), vec2u(0u, 1u), vec2u(1u, 1u));
    let corner = vec2u(cell % side, cell / side) + order[i % 6u];
    var t = vec2f(corner) / f32(side);
    // Share each boundary's grade samples with the neighbouring grid.
    // Snap the UV and position together, leaving the interior alone.
    let edges = u32(leaf.masked.w);
    if (edges != 0u) {
        if (corner.x == 0u || corner.x == side) {
            let n = f32((edges >> select(0u, 6u, corner.x == side)) & 63u);
            t.y = round(t.y * n) / n;
        }
        if (corner.y == 0u || corner.y == side) {
            let n = f32((edges >> select(12u, 18u, corner.y == side)) & 63u);
            t.x = round(t.x * n) / n;
        }
    }
    let p = mix(mix(leaf.north.xy, leaf.north.zw, t.x), mix(leaf.south.zw, leaf.south.xy, t.x), t.y);
    var out: AerialOut;
    out.world = vec3f(p.x, AERIAL_Y, p.y);
    out.clip = project_below(out.world, GROUND_BELOW);
    out.uv = mix(leaf.uv.xy, leaf.uv.zw, t);
    out.masked = leaf.masked.x;
    out.map = leaf_map(leaf);
    return out;
}

fn path_point(k: u32) -> vec2f {
    let v = aerial.points[k / 2u];
    return select(v.xy, v.zw, (k & 1u) == 1u);
}

// Metres beyond the perceived road's edge (negative on it):
// RoadMask::beyond in aerial/mask.rs.
fn frontage_at(ahead: f32) -> vec4f {
    let station = clamp((ahead + 24.0) * 0.25, 0.0, 23.0);
    let i = u32(station + 0.5);
    let t = station - f32(i);
    return aerial.frontage[max(1u, i) - 1u] * (0.5 * (0.5 - t) * (0.5 - t))
        + aerial.frontage[i] * (0.75 - t * t)
        + aerial.frontage[min(i + 1u, 23u)] * (0.5 * (0.5 + t) * (0.5 + t));
}

// Metres to the right of the line the path runs along at the pixel, also past
// its ends, where the distance to it grows with every metre ahead.
var<private> lateral: f32 = 1e3;

fn road_at(p: vec2f, widths: vec2f) -> vec4f {
    var n = u32(aerial.mask.x);
    var first = 0u;
    let cell = floor(p * 0.25 + vec2f(8., 11.));
    if (n > 8u && all(cell >= vec2f(0.)) && all(cell < vec2f(16.))) {
        let index = u32(cell.y) * 16u + u32(cell.x);
        let span = aerial.segments[index / 4u][index % 4u];
        first = span & 255u;
        n = span >> 8u;
    }
    var best = 1e12;
    var origin = p;
    var along = vec2f(0.0, -1.0);
    var a = path_point(first);
    for (var k = first + 1u; k < n; k++) {
        let b = path_point(k);
        let ab = b - a;
        let t = clamp(dot(p - a, ab) / max(dot(ab, ab), 1e-6), 0.0, 1.0);
        // At a reversal, both arms can be closest at the shared tip.
        // Use the exact same subtraction or neighbouring pixels may
        // choose opposite sides of the street (RoadMask::beyond).
        let off = select(p - a - ab * t, p - b, t >= 1.);
        // Choose the nearest segment before subtracting the width.
        // A wider, distant segment must not steal the inside of a bend.
        let squared = dot(off, off);
        if (squared < best) {
            best = squared;
            origin = a;
            along = ab;
        }
        a = b;
    }
    lateral = (along.x * (p.y - origin.y) - along.y * (p.x - origin.x)) / max(0.001, length(along));
    let radius = sqrt(best);
    let left = along.x * (p.y - origin.y) - along.y * (p.x - origin.x) < 0.0;
    return vec4f(radius - select(widths.y, widths.x, left), along / max(0.001, length(along)), select(radius, -radius, left));
}

// `road_at` the pixel, looked up once: its loop is long, and a laid road needs
// it only beside some of its kerbs.
var<private> route: vec4f;
var<private> widths: vec4f = vec4f(0.);
var<private> routed: bool = false;

fn route_at(p: vec2f) -> vec4f {
    if (!routed) {
        widths = frontage_at(-p.y);
        route = road_at(p, widths.xy);
        routed = true;
    }
    return route;
}

// How far past the sampler's anisotropy (16) the footprint of a pixel is
// stretched: 0 sharp, 1 where grazing views smear the photo into streaks.
fn smear(uv: vec2f) -> f32 {
    let size = vec2f(textureDimensions(photo));
    let dx = length(dpdx(uv) * size);
    let dy = length(dpdy(uv) * size);
    let ratio = max(dx, dy) / max(min(dx, dy), 1e-4);
    return smoothstep(10.0, 40.0, ratio);
}

// env_lit for flat ground. The photo has its own shadows baked in: ours
// would double them and hide detail. Unsure (`aerial.road.z` 0), scene
// shadows at half strength off our road (`surface` 0) and full on it;
// sure, none, only a soft contact shadow under our car.
fn aerial_lit(photo_albedo: vec3f, world: vec3f, surface: f32) -> vec3f {
    let up = vec3f(0.0, 1.0, 0.0);
    let albedo = weathered(photo_albedo, up, world, 1.0 - 0.9 * surface);
    let n_dot_l = max(frame.to_sun.y, 0.0);
    let sure = aerial.road.z;
    var shadow = 1.0;
    if (n_dot_l > 0.0 && sure < 0.999) {
        let v = sun_visibility(world, up);
        shadow = mix(mix(mix(0.5, 1.0, v), v, surface), 1.0, sure);
    }
    shadow *= mix(1.0, ego_contact(world.xz), sure);
    let direct = albedo / PI * frame.sun.rgb * n_dot_l * shadow;
    let sky_light = sky_reflection(up, 1.0) * frame.sky.w / PI;
    return direct + albedo * (frame.sky.rgb + sky_light * PI * 0.7 + headlights(world, up));
}

// A soft rounded shadow under the car (centred on the scene origin, x
// right, −z ahead): 0.45 under the body, gone ~0.8 m past it.
fn ego_contact(p: vec2f) -> f32 {
    let q = abs(p) - vec2f(0.85, 2.2);
    let d = length(max(q, vec2f(0.0))) + min(max(q.x, q.y), 0.0);
    return mix(0.45, 1.0, smoothstep(-0.3, 0.8, d));
}

const LUMA: vec3f = vec3f(0.2126, 0.7152, 0.0722);

fn brightness(uv: vec2f) -> f32 {
    return dot(textureSampleLevel(photo, photo_sampler, uv, 0.0).rgb, LUMA);
}

// Retain narrow white strokes along a registered road. A white car
// usually fails the two dark flanks, a glint fails the length test.
// Look along the nearest road segment so a crossing deck cannot vote.
fn white_paint(tile: AerialOut, tangent: vec2f, offset: f32, texel: vec3f, base: f32, pixel: vec2f) -> f32 {
    let gap = min(abs(aerial.paint[0] - offset), abs(aerial.paint[1] - offset));
    // A raw photo stripe can drift well inside a measured lane. Leave a
    // half-lane clear of recorded paint, including the gaps between dashes.
    // In town the stripe is already fitted to a confirmed lane boundary.
    let margin = select(2.25, 1.0, aerial.overlay.w > 0.0);
    let nearest = min(min(gap.x, gap.y), min(gap.z, gap.w));
    let confidence = smoothstep(0.25, 0.5, aerial.asphalt.y) * smoothstep(margin, margin + 0.25, nearest);
    if (confidence < 0.001) {
        return 0.0;
    }
    if (aerial.overlay.w > 0.0) {
        // Fit the width to the lane boundary. Only the run lengths come
        // from the photograph, so a car roof cannot widen the paint.
        let across = abs(aerial.asphalt.z - offset);
        let along = 24.0 + aerial.asphalt.w - tile.world.z;
        if (across > 0.08 + pixel.x || along < 0.0 || along >= 63.0) {
            return 0.0;
        }
        let a = u32(along);
        let b = a + 1u;
        let edge = smoothstep(0.5 - pixel.y * 0.5, 0.5 + pixel.y * 0.5, fract(along));
        let run = mix(aerial.runs[a / 4u][a % 4u], aerial.runs[b / 4u][b % 4u], edge);
        let line = 1.0 - smoothstep(0.075 - pixel.x * 0.55, 0.075 + pixel.x * 0.55, across);
        return line * run * confidence * min(1.0, 0.18 / pixel.x);
    }
    let peak = min(texel.r, min(texel.g, texel.b));
    let weight = confidence * smoothstep(max(0.23, base + 0.045), max(0.38, base + 0.2), peak);
    if (weight < 0.001) {
        return 0.0;
    }
    let normal = vec2f(-tangent.y, tangent.x);
    let across = vec2f(dot(tile.map.xy, normal), dot(tile.map.zw, normal)) * 0.42;
    let along = vec2f(dot(tile.map.xy, tangent), dot(tile.map.zw, tangent)) * 0.64;
    let span = max(abs(across), abs(along));
    let pixels = length(across * vec2f(textureDimensions(photo)));
    if (any(min(tile.uv, 1.0 - tile.uv) < span) || pixels < 1.65) {
        return 0.0;
    }
    let left = brightness(tile.uv - across);
    let right = brightness(tile.uv + across);
    // Require the stroke to continue in both directions. A bright
    // isolated corner on a parked car can pass a one-sided test.
    let next = min(brightness(tile.uv - along), brightness(tile.uv + along));
    let flank = max(left, right);
    let ridge = smoothstep(0.05, 0.18, peak - flank) * smoothstep(0.016, 0.095, next - flank);
    // Skylights break up white car roofs. At ~1.6 m per texel the
    // whole roof stays bright, but a thin stripe averages into asphalt.
    let area = textureSampleLevel(photo, photo_sampler, tile.uv, log2(pixels * 3.8)).rgb;
    let broad = smoothstep(0.085, 0.17, dot(area, LUMA) - base);
    return weight * ridge * (1.0 - broad) * smoothstep(0.04, 0.105, min(left, right));
}

// Carry low-contrast grey detail into the synthetic asphalt, replacing
// coloured pixels, bright roofs and deep shadows with the local median.
fn asphalt_colour(texel: vec3f, base: f32) -> vec3f {
    let grey = dot(texel, LUMA);
    let chroma = max(texel.r, max(texel.g, texel.b)) - min(texel.r, min(texel.g, texel.b));
    let neutral = (1.0 - smoothstep(0.046, 0.135, chroma)) * (1.0 - smoothstep(0.035, 0.115, abs(grey - base)));
    let clean = mix(vec3f(base), texel, 0.31 * neutral);
    return (clean * 0.88 + 0.0216) * 0.85;
}

// The kerb and paving occupy the space between the measured street
// and the buildings. Joints are fixed to distance driven.
fn footway(d: f32, world: vec3f, aa: vec2f) -> vec3f {
    let along = aerial.road.w - world.z;
    let coord = vec2f(d, along);
    let noise = grain(coord * 4.0) - 0.5;
    let joints = abs(fract((coord - vec2f(0.25, 0.0)) / vec2f(0.7, 1.35) + 0.5) - 0.5) * vec2f(0.7, 1.35);
    let seam = (vec2f(1.0) - smoothstep(vec2f(0.006), aa + 0.015, joints)) * min(vec2f(1.0), 0.026 / aa);
    let kerb = 1.0 - smoothstep(0.22 - aa.x, 0.22 + aa.x, d);
    let slab = vec3f(0.28, 0.263, 0.238) * (0.87 + 0.17 * cloud_hash(floor(coord / vec2f(0.7, 1.35))));
    var stone = mix(slab, vec3f(0.48, 0.46, 0.414), kerb);
    stone *= (1.0 + noise * 0.48) * (1.0 - 0.34 * max(seam.x, seam.y));
    let lip = smoothstep(-aa.x, 0.075 + aa.x, d);
    let gutter = vec3f(0.045, 0.045, 0.05) * (1.0 + noise * 0.6);
    return mix(gutter, stone, lip) * (1.0 - 0.26 * smoothstep(1.15, 2.4, d));
}

// The network supplies junctions and the road beyond the sensor range.
// Join signed distances, so a side road opens a gap in the kerb and
// overlapping segments never put a second line through a carriageway.
// Two maps share each texture, one below the other: a fine one about the car
// and a coarse one that goes on into the haze (street_map.rs).
struct Place {
    near: vec2f,
    far: vec2f,
    share: vec2f, // of the near map and the far one, together 1 on the map
}

fn map_coords(world: vec2f) -> Place {
    let p = vec3f(world, 1.0);
    let near = vec2f(dot(p, aerial.map_uv[0].xyz), dot(p, aerial.map_uv[1].xyz));
    let edge = min(near, 1.0 - near);
    let here = aerial.map_uv[0].w * smoothstep(0.0, 0.05, min(edge.x, edge.y));
    if (here >= 1.0) { return Place(near * vec2f(1.0, 0.5), vec2f(0.0), vec2f(1.0, 0.0)); }
    let far = vec2f(dot(p, aerial.far_uv[0].xyz), dot(p, aerial.far_uv[1].xyz));
    let rim = min(far, 1.0 - far);
    let beyond = aerial.far_uv[0].w * smoothstep(0.0, 0.02, min(rim.x, rim.y));
    return Place(near * vec2f(1.0, 0.5), far * vec2f(1.0, 0.5) + vec2f(0.0, 0.5), vec2f(here, (1.0 - here) * beyond));
}

// These fields have one level. Their distances (including the four
// bilinear taps in cubic) need a linear lookup at this texel. Only
// photographs and materials use anisotropic filtering.
fn far_map(map: texture_2d<f32>, at: Place) -> vec4f {
    if (at.share.y <= 0.0) { return vec4f(0.0); }
    return at.share.y * textureSampleLevel(map, field_sampler, at.far, 0.0);
}

fn map_at(map: texture_2d<f32>, at: Place) -> vec4f {
    var here = vec4f(0.0);
    if (at.share.x > 0.0) { here = at.share.x * textureSampleLevel(map, field_sampler, at.near, 0.0); }
    return here + far_map(map, at);
}

// Without what the car measured of it.
fn mapped_edge(world: vec2f) -> f32 {
    return 4.0 - 8.0 * map_at(roads, map_coords(world)).r;
}

// Metres by which the kerbs around the pixel lie beyond the mapped ones: what
// was measured beside the car goes on along our road, or the kerb would jog
// where the sensors end, at the same place ahead of the car all the time.
// See `Carry` in barriers/onward.rs.
var<private> carried: f32 = 0.;
// The same by which they lie beyond the lanes seen, where no map has our road.
var<private> beyond_lanes: f32 = 0.;

// `across` our road, negative to the left.
fn carry_at(world: vec2f, across: f32) -> f32 {
    let sides = mix(aerial.carry.zw, aerial.carry.xy, smoothstep(-6., 6., -world.y));
    // A crossing street passes through the middle. Don't splice two
    // different width corrections together at the projected centreline.
    let correction = mix(sides.x, sides.y, smoothstep(-2., 2., across));
    return correction * (1. - smoothstep(40., 140., length(world))) * (1. - smoothstep(12., 24., abs(across)));
}

// Saturated land stays land and road stays road.
fn moved_by(d: f32, by: f32) -> f32 {
    return d - by * (1. - smoothstep(3., 4., abs(d)));
}

fn moved_kerb(d: f32) -> f32 {
    return moved_by(d, carried);
}

// Of the car itself. The mapped kerb can run right under it.
fn car_edge() -> f32 {
    return moved_by(mapped_edge(vec2f(0.)), max(0., max(aerial.carry.x, aerial.carry.y)));
}

fn network_edge(world: vec2f) -> f32 {
    return moved_kerb(mapped_edge(world));
}

// A map through a cubic filter, four bilinear taps: no trace of its grid in the
// kerbs.
fn cubic(map: texture_2d<f32>, tiles: sampler, uv: vec2f) -> vec4f {
    let size = vec2f(textureDimensions(map));
    let p = uv * size - 0.5;
    let f = fract(p);
    let g = 1.0 - f;
    let far = (4.0 - 6.0 * g * g + 3.0 * g * g * g) / 6.0 + f * f * f / 6.0;
    let near = 1.0 - far;
    let a = (floor(p) - 0.5 + (4.0 - 6.0 * f * f + 3.0 * f * f * f) / 6.0 / near) / size;
    let b = (floor(p) + 1.5 + f * f * f / 6.0 / far) / size;
    let low = mix(textureSampleLevel(map, tiles, a, 0.0), textureSampleLevel(map, tiles, vec2f(b.x, a.y), 0.0), far.x);
    let high = mix(textureSampleLevel(map, tiles, vec2f(a.x, b.y), 0.0), textureSampleLevel(map, tiles, b, 0.0), far.x);
    return mix(low, high, far.y);
}

// Metres past the edge of the network, and how far inside a roundabout's
// island. The coarse map lies too far off to show its own grid.
fn network_smooth(at: Place) -> vec2f {
    var field = far_map(roads, at).rg;
    if (at.share.x > 0.0) { field += at.share.x * cubic(roads, field_sampler, at.near).rg; }
    return vec2f(moved_kerb(4.0 - 8.0 * field.r), field.g);
}

// Every lane the car has seen is paved, whatever the map knows: its own
// road before the tiles arrive and the lanes across the median. Metres
// past their outline (street_map/seen.rs). On a mapped road outside a
// surveyed street (`trusted`) only paint, traffic and the driven lane add
// to the map, not the perceived width: that cannot hold along the path.
fn observed_edge(seen: vec4f, trusted: f32) -> f32 {
    return 4.0 - 8.0 * mix(seen.r, seen.g, trusted);
}

// What a recording laid here (laid/course.rs). Its kerb is final: our road,
// measured where it could be, and the mapped streets that meet it.
struct Laid {
    known: f32, // whether it did
    foot: f32,  // what lines the kerb, as in Side
    walk: f32,  // how much of a sidewalk it has
}

fn laid(seen: vec4f) -> Laid {
    let known = select(0.0, smoothstep(0.1, 0.24, seen.g), settled());
    let lining = 2.0 * clamp((seen.g * 255.0 - 64.0) / 191.0, 0.0, 1.0);
    return Laid(known, min(lining, 1.0), max(lining - 1.0, 0.0));
}

// What people on foot find at a place on the road edge: 1 is a raised kerb,
// 0 a wall and a half open or unknown, as the car remembers it. That comes and
// goes with the car, so nothing on ground that was laid goes by it.
fn footing(at: vec2f, road: Laid) -> f32 {
    if (road.known >= 1.0) { return 0.5; }
    let scan = measured_edge(at);
    return mix(0.5, scan.foot, scan.sure * (1.0 - road.known));
}

// How much of a sidewalk the kerb of a laid road has there, settled for good
// (laid/walks.rs), and how far a place on the road edge is on that kerb. The
// streets that meet it go by the map.
fn laid_walk(here: vec4f, road: Laid) -> vec2f {
    return vec2f(road.walk, road.known * (1.0 - smoothstep(2.5, 3.5, 4.0 - 5.8 * here.b)));
}

// Where a place is on the ground the car's lanes are kept on.
fn seen_at(world: vec2f) -> vec2f {
    let t = aerial.lanes;
    return vec2f(world.x * t.x + world.y * t.y + t.z, world.y * t.x - world.x * t.y + t.w);
}

fn observed(world: vec2f) -> vec4f {
    let t = aerial.lanes;
    if (sunk || dot(t.xy, t.xy) < 0.5) {
        return vec4f(0.0);
    }
    let at = seen_at(world);
    // WebGL2 allows one sampler per texture, so both use the repeating one.
    if (settled()) {
        // Fixed to the ground, it wraps around past the haze.
        return textureSampleLevel(lanes, wrapped_field_sampler, at / 768.0, 0.0);
    }
    let size = vec2f(255.0, 384.0);
    let pixel = at * 3.0 + vec2f(127.0, 329.5);
    let border = min(pixel, size - 1.0 - pixel);
    let fade = smoothstep(0.0, 19.0, min(border.x, border.y));
    return fade * textureSampleLevel(lanes, wrapped_field_sampler, (pixel + 0.5) / size, 0.0);
}

fn rounded_union(a: f32, b: f32, k: f32) -> f32 {
    let h = max(k - abs(a - b), 0.0) / k;
    return min(a, b) - h * h * k * 0.25;
}

// Past the last seen lanes their width narrows to the driven lane over
// 70 m, or until the mapped road is wider. `across` is signed, left negative.
fn handover(across: f32, ahead: f32) -> f32 {
    let end = select(aerial.wake, aerial.pavement, ahead > 0.0);
    let t = (abs(ahead) - end.w) / 70.0;
    if (end.w <= 0.0 || t < 0.0 || t > 1.0) {
        return 4.0;
    }
    let seen = select(end.z, end.y, across < 0.0);
    let half = mix(seen, min(seen, 2.4), smoothstep(0.0, 1.0, t));
    return clamp(abs(across) - half + 5.0 * smoothstep(0.9, 1.0, t), -4.0, 4.0);
}

// What the car remembers of the edge of the road (render/layers/barriers).
struct Side {
    d: f32,      // metres past it
    sure: f32,   // confidence where returns support it
    seen: f32,   // confidence in the drivable area alone
    height: f32, // above grade
    foot: f32,   // 1 at a raised kerb, 0 along a wall, a half in the open
}

// The two placements share the cells of the pose plane, so their blend
// moves a line instead of showing it twice.
fn measured_edge(world: vec2f) -> Side {
    var side = Side(0., 0., 0., 0., 0.);
    let p = vec3f(world, 1.);
    // Returns come once a second and put a far kerb somewhere else each time.
    // What carries on from there moves gradually (`carried`), so lead over to
    // that well before the last of them.
    var near = 1.;
    if (!settled()) { near = 1. - smoothstep(15., 27., length(world)); }
    for (var i = 0u; i < 2u; i++) {
        let u = aerial.kerbs[2u * i];
        let v = aerial.kerbs[2u * i + 1u];
        if (sunk || u.w <= 0.) { continue; }
        let xy = vec2f(dot(p, u.xyz), dot(p, v.xyz));
        // It ends 32 m out. Kerbs lead over to the map before that.
        let rim = 0.5 - max(abs(xy.x - 0.5), abs(xy.y - 0.5));
        if (rim < 0.005) { continue; }
        let share = u.w * near * smoothstep(0.005, 0.08, rim);
        let uv = vec2f(xy.x, (xy.y + f32(i)) * 0.5);
        let sample = textureSampleLevel(kerbs, field_sampler, uv, 0.);
        let weight = smoothstep(0.08, 0.45, sample.g) * share;
        side.d += (255. * sample.r - 128.) * (v.w / 127.) * weight;
        side.height += 2. * sample.b * weight;
        side.foot += sample.a * weight;
        side.seen += weight;
        // The upper half encodes the quality of the kerb fit (verge.rs).
        // Use the whole ramp as returns spread across a junction.
        side.sure += smoothstep(0.5, 1., sample.g) * share;
    }
    let total = max(0.001, side.seen);
    return Side(side.d / total, min(side.sure, 1.), min(side.seen, 1.), side.height / total, side.foot / total);
}

// Negative on the paved area required by a measured symbol or stripe. Past a
// measured kerb that is only the paint itself, or the kerb would bulge around
// every dash beside it.
fn marked_road(world: vec2f, scan: Side) -> f32 {
    let u = aerial.markings[0];
    let v = aerial.markings[1];
    if (sunk || u.w <= 0.) { return 4.; }
    let p = vec3f(world, 1.);
    let uv = vec2f(dot(u.xyz, p), dot(v.xyz, p));
    if (any(abs(uv - 0.5) > vec2f(0.49))) { return 4.; }
    let distance = textureSampleLevel(markings, field_sampler, uv, 0.).r * v.w;
    let bank = scan.sure * smoothstep(-0.25, 0., scan.d);
    return distance - 1.68 + 1.6 * bank + 2.2 * (1. - u.w);
}

// Where the paving ends. `seen` is `observed` here and `path` what `route_at`
// says, which matter only until the road is laid. `court`: on a forecourt.
// For the derivatives see `aerial_colour`.
@diagnostic(off, derivative_uniformity)
fn map_edge(world: vec2f, at: Place, seen: vec4f, path: vec4f, kerb: f32, reach: f32, scan: Side, marked: f32, court: bool) -> Edge {
    let road = laid(seen);
    let sure = scan.sure * (1.0 - road.known);
    // On a laid road only its forecourts and banks ask the map: four reads
    // less for most of the screen.
    var mapped = vec2f(0.0);
    if (road.known < 1.0 || court || hill > 0.0) { mapped = network_smooth(at); }
    var ink = 4.0;
    var paired = 0.0;
    var estimate: f32;
    if (settled()) {
        // It has the driven path and holds still. Its outline already includes
        // kerb margins and parked rows (laid/course.rs).
        // It meets the margins around paint in creases, which show as teeth
        // along a kerb unless the filter is smooth.
        var laid_edge = seen;
        if (abs(4.0 - 8.0 * seen.r) < 1.5) { laid_edge = cubic(lanes, wrapped_field_sampler, seen_at(world) / 768.0); }
        ink = 4.0 - 5.8 * laid_edge.b;
        let own = 4.0 - 8.0 * laid_edge.r;
        estimate = min(ink, mix(rounded_union(mapped.x, own + 3.0 * mapped.y, 1.0), own, road.known));
    } else {
        // Where the map has the road, its kerb wins over a seen edge a little
        // past it. Ease off slowly: a flat stretch would fray the kerb.
        // Islands stay green past the kerb line painted around them, half a
        // lane being paved beside every seen line.
        let known = clamp(1.0 - 0.25 * mapped.x, 0.0, 1.0);
        let trusted = 1.0 - smoothstep(0.5, 2.5, car_edge());
        // Manoeuvring, only the map and the driven path stay put.
        let still = aerial.wake.x;
        let outline = mix(moved_by(min(observed_edge(seen, trusted), handover(path.w, -world.y)), beyond_lanes), 4.0, still);
        // One live scan is noisier than the map: next to a mapped road only
        // several metres of it add to the width.
        let network = rounded_union(mapped.x, outline + max(4.0 * known, 3.0 * mapped.y), 1.0);
        // The lane ahead is a guess that swings, and so does a street of
        // constant width along it: past the known kerbs both would push the
        // map's in and out. On a mapped street only the car itself needs
        // room along the path. Parked rows have their own fixed aprons.
        let taken = abs(path.w) - 1.0;
        let lane = mix(moved_by(kerb, beyond_lanes), max(kerb, taken), trusted * (1.0 - still));
        let driven = clamp(lane + mapped.y * mix(1.6, 1.0, trusted), -4.0, 4.0);
        // Unpack the outer part of the live strip (pavement.rs).
        let packed = 4.0 - 5.8 * seen.b;
        ink = mix(packed + 2.0 * max(0.0, packed - 2.0), 4.0, still);
        let prior = mix(network, rounded_union(network, driven, 1.0), reach);
        // A sustained pair on a single carriageway locates both edges.
        // Keep a junction open where the network continues a lane past
        // this stripe. Probe from the stripe so the blend stays constant
        // across the kerb and its footway.
        // Paint extends past the lane spline. Its own normal still
        // locates the outside of the bend there.
        let dx = dpdx(world);
        let dy = dpdy(world);
        let grad = vec2f(dpdx(ink), dpdy(ink));
        let normal = vec2f(grad.x * dy.y - grad.y * dx.y, grad.y * dx.x - grad.x * dy.x) * sign(dx.x * dy.y - dy.x * dx.y);
        if (seen.a > 0.0 && ink > -1.8) {
            let out = normal / max(length(normal), 1e-9);
            let beyond = network_edge(world + out * max(0.0, 6.5 - ink));
            paired = seen.a * smoothstep(-0.75, 1.5, beyond) * (1.0 - still) * (1.0 - hill);
        }
        // Move the street used for footway materials with the asphalt.
        // Weak or short traces only protect the paint from a mapped kerb.
        mapped.x = mix(mapped.x, ink, paired);
        estimate = mix(min(ink, prior), ink, paired);
    }
    // The estimated lane can swing across a whole traffic island, and the
    // map can be metres off. What the car remembers is neither. Without
    // returns it only adds to the map, such as a yard or the way into it:
    // right at a mapped edge that takes most of a metre.
    let opening = scan.d + 0.8 * (1. - smoothstep(0.5, 2.5, mapped.x));
    let guess = rounded_union(mix(estimate, mapped.x, hill), mix(4., opening, scan.seen * (1.0 - road.known) * (1.0 - paired)), 1.0);
    let d = rounded_union(mix(guess, scan.d, sure), marked, mix(1.35, 0.1, scan.sure));
    let right = dpdx(world);
    let down = dpdy(world);
    let slope = vec2f(dpdx(d), dpdy(d));
    let width = clamp((abs(slope.x) + abs(slope.y)) * 0.55, 0.012, 0.7);
    let steepest = vec2f(slope.x * down.y - slope.y * right.y, slope.y * right.x - slope.x * down.x) * sign(right.x * down.y - down.x * right.y);
    let outward = steepest / max(length(steepest), 1e-9);
    // What a laid kerb looks like is settled with it. Only walls come and go.
    let bare = 1.0 - smoothstep(0.0, 0.2, road.walk);
    let measured = mix(scan.sure, bare * abs(2.0 * road.foot - 1.0), road.known);
    let height = scan.height * mix(1.0, scan.sure, road.known);
    let face = mix(scan.d, d, road.known);
    return Edge(d, width, mix(kerb, scan.d, sure), mapped.x, ink + 0.35, road.known, measured, height, marked, face, mix(scan.foot, road.foot, road.known), world - d * outward, outward);
}

// Metres past the mapped street, widened to the road edge where that is
// supported. The driven path and observed outline both grow with the car. A
// wider street can still have a kerb if a mapped lane runs along it.
// Probe a lane inward, either side of the point, to reject crossings.
// Require a lane ahead as well, so a short path alone never qualifies.
// The laid road is as wide whatever is in view, and so is its kerb.
fn street_edge(edge: Edge, world: vec2f, reach: f32) -> f32 {
    var street = edge.mapped;
    let ahead = select(smoothstep(5.0, 10.0, aerial.overlay.z) * reach * (1.0 - aerial.wake.x), 1.0, settled());
    if (edge.known < 1.0 && edge.mapped > edge.d && edge.d < 3.0 && ahead > 0.0) {
        let road = route_at(world);
        if (abs(road.w) < 30.0) {
            let tangent = road.yz;
            let inside = world - vec2f(-tangent.y, tangent.x) * sign(road.w) * (edge.d + 4.0);
            let gap = max(network_edge(inside - tangent * 6.0), network_edge(inside + tangent * 6.0));
            street = mix(street, edge.d, (1.0 - smoothstep(-0.5, 0.5, gap)) * ahead);
        }
    }
    // All of a laid kerb is the street's, wherever the car is.
    street = mix(street, edge.d, edge.known);
    // An isolated stripe or parked car gets a soft apron, never a
    // second hard kerb that could read as a detached strip of road.
    return min(street, edge.ink);
}

// 1 if a mapped street runs along the edge. One well past the mapped edge is
// the street's if that runs along it, give or take the map's own error.
// Otherwise it is the way into a yard.
fn beside_street(edge: Edge, world: vec2f) -> f32 {
    if (edge.known >= 1.0) { return 1.0; }
    let past = network_edge(edge.kerb);
    if (past <= 0.8) { return 1.0; }
    var beside = 1.0 - smoothstep(0.8, 2.0, past);
    let road = route_at(world);
    if (abs(road.w) < 30.0) {
        let middle = world - vec2f(-road.z, road.y) * road.w;
        beside = max(beside, (1.0 - smoothstep(1.0, 2.5, network_edge(middle))) * (1.0 - smoothstep(0.35, 0.65, abs(dot(edge.outward, road.yz)))));
    }
    return mix(beside, 1.0, edge.known);
}

// Both the mapped network and the measured road must be clear. Keep
// the real pixels across the rest of the tile, including built-up land.
fn hybrid_land(base: vec3f, mean: vec3f, texel: vec3f, edge: f32, streaks: f32) -> vec3f {
    let detail = mix(texel, mean, streaks);
    let colour = mix(detail, vec3f(dot(detail, LUMA)), aerial.look.y * 0.6);
    let photo_land = (colour * 0.92 + 0.018) * (1.0 - 0.5 * aerial.look.y);
    let strength = frame.scenery.z * smoothstep(0.35, 1.8, edge) * smoothstep(0.5, 0.9, aerial.look.x);
    return mix(base, photo_land, strength);
}

// Whether the pixel lies so far inside a laid road that `map_edge` and
// `map_ground` come to plain asphalt, whatever the map, the kerb memory and
// the remembered paint say: only they can widen a laid road, and the edge
// filter is at most as wide as assumed here.
fn midroad(seen: vec4f, step: vec4f) -> bool {
    let road = laid(seen);
    if (road.known < 1.0 || hill > 0.0 || upward.y < 0.95) { return false; }
    let own = 4.0 - 5.8 * seen.b;
    let d = min(own, 4.0 - 8.0 * seen.r);
    let aa = min(0.7 * (length(step.xy) + length(step.zw)), 0.7);
    // A wall at the kerb darkens the road before it, as far as it is tall.
    let walled = (1.0 - smoothstep(0.0, 0.2, road.walk)) * abs(2.0 * road.foot - 1.0) > 0.0;
    // A forecourt beside the road is paved up to it.
    let court = 0.6 * max(length(step.xy), length(step.zw)) + 0.02;
    return d < select(-0.75 - 2.0 * max(aa, 0.06), -2.4, walled) && (4.0 - 8.0 * seen.a > court || own + 1.0 < -court);
}

// Scene to ground axes, about the car.
fn turned(p: vec2f) -> vec2f {
    let o = aerial.pose.xy;
    return vec2f(p.x * o.y - p.y * o.x, -p.x * o.x - p.y * o.y);
}

// Fixed to the ground, so textures pass under the car.
fn ground_coords(p: vec2f) -> vec2f {
    return turned(p) + aerial.pose.zw;
}

fn textured() -> bool {
    return abs(aerial.pavement.x) > 0.5;
}

// On the 3D map of a recording, whose whole road is laid (laid.rs).
fn settled() -> bool {
    return abs(aerial.pavement.x) > 1.5;
}

// Grey, matte and textured, as road.wgsl draws it beside the map.
fn tarmac(colour: vec3f, aggregate: f32) -> vec3f {
    return dot(colour, LUMA) * vec3f(1.04, 0.965, 0.937) * (1.0 + aggregate);
}

fn grain_at(world: vec3f, step: vec4f) -> f32 {
    return asphalt_grain(asphalt_map, asphalt_sampler, ground_coords(world.xz), step);
}

// A measured row of stationary cars can be well outside the street fit.
// Keep the paving under the tyres as the car turns across the entrance.
// Metres past the apron's outline, negative on it, and its strength.
fn driveway(world: vec2f, seen: vec4f, measured: Side, mark: f32) -> vec2f {
    let wall = measured.sure * smoothstep(0.30, 0.42, measured.height);
    let clear = measured.d - 8. * (1. - wall);
    // A replay has laid every forecourt along the road (laid/court.rs).
    if (settled()) { return vec2f(max(4. - 8. * seen.a, clear), 1.); }
    let size = aerial.pull_in[1];
    if (size.z <= 0.) { return vec2f(4., 0.); }
    let row = aerial.pull_in[0];
    let d = world - row.xy;
    let edge = abs(vec2f(dot(d, vec2f(-row.w, row.z)), dot(d, row.zw))) - size.xy;
    let outside = length(max(edge + 0.6, vec2f(0.))) + min(max(edge.x, edge.y) + 0.6, 0.) - 0.6;
    // Bridge only short gaps between the parked row and the street.
    // The extra paving stops at an observed wall. A lip was driven over.
    let access = min(mark, min(network_edge(world), mix(4., measured.d, measured.sure)));
    let gap = max(access, 0.) + max(outside, 0.);
    let link = max(gap - 3.5, outside - 2.8);
    // Right up to the foot of a wall beside it, leaving no sliver of lawn.
    let foot = max(-1.8 - measured.d, outside - 4.5) + 8. * (1. - wall);
    return vec2f(max(rounded_union(rounded_union(outside, link, 3.), foot, 1.), clear), size.z);
}

fn on_apron(drive: vec2f, pixel: f32) -> f32 {
    let soft = max(0.6 * pixel, 0.02);
    return drive.y * (1. - smoothstep(-soft, soft, drive.x));
}

// Natural stone flags in front of garages, inside a course of edging.
fn flags(world: vec2f, pixel: f32, past: f32) -> vec3f {
    let p = ground_coords(world);
    let mean = vec3f(0.186, 0.184, 0.178);
    let seen = 1. - smoothstep(0.06, 0.18, pixel);
    if (seen <= 0.) { return mean; }
    let flag = stone_cell(p, 0.40, vec2f(0.));
    let joint = (1. - smoothstep(0.004, 0.012 + 0.7 * pixel, flag.joint)) * min(1., 0.035 / pixel);
    let grit = (grain(p * 13.) - 0.5) * (1. - smoothstep(0.02, 0.08, pixel));
    let tone = 0.90 + 0.22 * flag.seed + 0.35 * grit + 0.22 * (cloud_noise(p * 0.8) - 0.5);
    let edging = smoothstep(-0.13 - pixel, -0.13 + pixel, past);
    let laid = mix(tone * (1. - 0.24 * joint), 1.32 + 0.3 * grit, edging);
    return mean * mix(1., laid, seen);
}

@fragment
fn fs_aerial(in: AerialOut) -> @location(0) vec4f {
    if (sunk_at(in.world.xz) > 0.03) { discard; }
    return aerial_colour(in, false);
}

// Keep the same kerbs, material, shadows and coverage. A constant here
// lets the driver remove all the photo processing from the 3D map.
@fragment
fn fs_map(in: AerialOut) -> @location(0) vec4f {
    if (sunk_at(in.world.xz) > 0.03) { discard; }
    return aerial_colour(in, true);
}

// Beside a pixel that left early (`midroad`) the later derivatives mean
// nothing, but so far inside the road nothing uses them.
@diagnostic(off, derivative_uniformity)
fn aerial_colour(in: AerialOut, map_only: bool) -> vec4f {
    let mapped = map_only || frame.scenery.y > 0.5;
    let hybrid = !map_only && frame.scenery.z > 0.;
    let trust = select(aerial.road.z, 0., map_only);
    // Derivatives first, in uniform control flow.
    // A mild unsharp mask against a level-coarser copy offsets bilinear
    // softness; the difference is clamped so edges never ring.
    var sharp = vec3f(0.);
    var texel = vec3f(0.);
    var streaks = 0.;
    if (!mapped || hybrid || trust > 0.) {
        sharp = textureSampleBias(photo, photo_sampler, in.uv, aerial.overlay.y).rgb;
        let soft = textureSampleBias(photo, photo_sampler, in.uv, aerial.overlay.y + 1.5).rgb;
        texel = clamp(sharp + clamp(sharp - soft, vec3f(-0.06), vec3f(0.06)) * 0.6, vec3f(0.0), vec3f(1.0));
        streaks = smear(in.uv);
    }
    let ground = turned(in.world.xz);
    let step = vec4f(dpdx(ground), dpdy(ground));
    let pixel = max(0.005, max(length(step.xy), length(step.zw)));
    let r = length(in.world.xz);
    var alpha = aerial.look.x * (1.0 - smoothstep(aerial.look.z, aerial.look.w, r));
    // Satellite too draws the streets from the map, if the car is on one. The
    // photo's are blurred, full of old cars and shadows, and never quite where
    // the measured kerbs are.
    let streets = aerial.map_uv[0].w * (1. - smoothstep(0.5, 2.5, car_edge()));
    let drawn = mapped || streets > 0. || aerial.markings[0].w > 0.;
    var seen = vec4f(0.);
    if (drawn) { seen = observed(in.world.xz); }
    // Most of the screen is asphalt well inside a laid road. No kerb, map or
    // paint memory changes it there, so none is read.
    if (mapped && !hybrid && trust <= 0. && aerial.overlay.x <= 0. && midroad(seen, step)) {
        past_kerb = -0.7;
        return vec4f(midroad_ground(in, step) * alpha, alpha);
    }
    let measured = measured_edge(in.world.xz);
    // A laid road needs the driven path only for the strip up to a measured
    // kerb, and with a photo or the overlay.
    var road = vec4f(1e6, 0.0, -1.0, 1e3);
    if (in.masked < 0.5) {
        route = road;
        routed = true;
    }
    if (!settled() || aerial.overlay.x > 0.0 || hybrid || trust > 0.0 || (measured.sure > 0.0 && measured.d < -0.12)) {
        road = route_at(in.world.xz);
    }
    if (!settled()) {
        let by = carry_at(in.world.xz, lateral);
        let on_map = 1.0 - smoothstep(0.5, 2.5, car_edge());
        carried = by * on_map;
        // Manoeuvring, no lane tells where the road goes.
        beyond_lanes = by * (1.0 - on_map) * (1.0 - aerial.wake.x);
    }
    // Keep the renderer's road through the lanes even with perfect
    // registration: photographed vehicles and decks belong to another time.
    let beyond = road.x;
    let tangent = road.yz;
    let offset = road.w;
    var surface = (1.0 - smoothstep(0.0, aerial.mask.w, beyond)) * (1.0 - smoothstep(aerial.road.x, aerial.road.y, r));
    // When the live lane spline ends, dissolve along the street instead
    // of drawing the rounded end of an asphalt strip over the photo.
    let end = aerial.overlay.z;
    let ahead = -in.world.z;
    let fade_length = min(38.0, max(13.0, end * mix(0.58, 0.36, aerial.overlay.w)));
    let reach = max(select(0.0, aerial.wake.x, mapped), 1.0 - smoothstep(max(7.0, end - fade_length), max(10.0, end), ahead));
    surface *= reach * (1. - hill);
    // Continue the kerb around the back of a parking bay. Masking it
    // under parked cars would leave a gap in the footway on both sides.
    let bay = select(widths.w, widths.z, offset < 0.0);
    let estimate = select(beyond, min(beyond, abs(offset) - bay), bay > 0.0);
    let marked = marked_road(in.world.xz, measured);
    let drive = driveway(in.world.xz, seen, measured, marked);
    let paving_weight = 1. - smoothstep(-0.25, 0.9, marked);
    let kerb = mix(estimate, measured.d, measured.sure);
    let aa = clamp(fwidth(vec2f(kerb, in.world.z)), vec2f(0.008), vec2f(1.0));
    let parking = smoothstep(-0.3, 0.0, beyond) * (1.0 - smoothstep(-0.26, -0.12, kerb))
        * smoothstep(0.0, 0.35, beyond - kerb) * reach;
    let coverage = alpha;
    let base = aerial.asphalt.x;
    let confidence = smoothstep(0.009, 0.026, base) * trust;
    var stripe = 0.0;
    if (surface * confidence > 0.05 && beyond < 0.0 && r < 80.0) {
        stripe = white_paint(in, tangent, offset, sharp, base, aa);
    }
    var tint = 0.0;
    if (aerial.overlay.x > 0.0) {
        let line = 1.0 - smoothstep(0.08 + 0.004 * r, 0.16 + 0.008 * r, abs(beyond));
        let fill = select(0.0, 0.14, beyond < 0.0);
        tint = max(line * 0.75, fill) * aerial.overlay.x * (1.0 - haze(in.world));
    }
    // On Satellite use the same surface at a mapped, scanned junction
    // as on the map. A second, unrelated photographic road and footway
    // must not cross an island. Ease back to the image beyond its edges.
    var local = vec4f(0.);
    if (drawn) {
        let at = map_coords(in.world.xz);
        let edge = map_edge(in.world.xz, at, seen, road, estimate, reach, measured, marked, drive.x < max(0.6 * pixel, 0.02));
        past_kerb = edge.d;
        if (mapped && coverage <= 0.) { return vec4f(0.); }
        var weight = 1.;
        if (!mapped) {
            let sensed = streets * (1. - smoothstep(110., 180., r));
            weight = max(paving_weight, sensed * max(on_apron(drive, pixel), 1. - smoothstep(2., 5., edge.d)));
        }
        if (weight > 0.001) {
            let map = map_ground(in, at, edge, measured, reach, parking, stripe * aerial.overlay.w, texel, streaks, step, drive, hybrid);
            local = vec4f(map * coverage, weight);
            if (weight > 0.999) {
                return vec4f(mix(map, PERCEIVED, tint) * coverage, coverage);
            }
        }
    }
    // Only open the pavement where the street continues past its full
    // width. A small mismatch between parallel edges cannot make a gap.
    let near = aerial.overlay.w * reach * (1.0 - smoothstep(30.0, 65.0, r));
    var junction = 0.0;
    if (near > 0.0 && kerb > -0.4 && kerb < 20.0 && aerial.map_uv[0].w > 0.0) {
        let outwards = vec2f(-tangent.y, tangent.x) * sign(offset);
        let probe = in.world.xz + outwards * max(0.0, 2.8 - kerb);
        let entrance = 1.0 - smoothstep(-0.55, 0.5, network_edge(probe));
        let street = 1.0 - smoothstep(-0.27, 0.35, network_edge(in.world.xz));
        junction = entrance * street * (1.0 - smoothstep(12.0, 20.0, kerb));
    }
    // At a measured face, let the paving terminate at its foot. Keep
    // the photographed land beyond the lip of a traffic island.
    junction *= 1. - measured.sure;
    let walk = mix(near * (1.0 - junction), 1., measured.sure);
    let outer = mix(2.2, 0.22, measured.sure);
    let foot = walk * smoothstep(-0.24 - aa.x, -0.13 + aa.x, kerb)
        * (1.0 - smoothstep(outer - aa.x, outer + aa.x + 0.3, kerb));
    let inside = 1. - smoothstep(-0.26 - aa.x, -0.12 + aa.x, kerb);
    surface = mix(surface, inside, measured.sure);
    let pad = on_apron(drive, pixel) * smoothstep(-0.8, 0.12, beyond);
    let extension = max(parking, near * junction * smoothstep(-0.4, -0.04, kerb));
    let apron = max(pad, mix(extension, inside, measured.sure));
    let paving = min(1.0, foot + apron);
    // Between pavement and facade, parallax can leave part of the same
    // photographed roof on the ground. Blend hard surfaces into the local
    // stone colour, keeping patches of garden around the buildings.
    let frontage = aerial.overlay.w * (1.0 - smoothstep(30.0, 60.0, r))
        * smoothstep(0.9, 1.8, beyond) * (1.0 - smoothstep(14.0, 28.0, beyond));
    // The original road supplies grain, tyre wear and lane paint. Lay
    // translucent, shadow-receiving asphalt over it to match the photo.
    // Shade baked into the daytime photo isn't the current sun shadow.
    // Keep enough of the underlying road to avoid darkening it twice.
    let shaded = mix(0.68, 0.92, aerial.look.y);
    let tint_weight = mix(shaded, 0.57, smoothstep(0.04, 0.115, base));
    let asphalt = surface * (1.0 - paving) * confidence * mix(tint_weight, 0.94, stripe);
    let photo_weight = (1.0 - surface) * (1.0 - paving);
    alpha *= photo_weight + asphalt + paving;
    alpha += (coverage - alpha) * tint;
    if (alpha <= 0.003 && local.w <= 0.) {
        discard;
    }
    // Photos carry their own daylight and saturation: keep them a little
    // below the illustrative ground's albedo, slightly greyer and flatter,
    // then light them like it (sun, the car's shadow, sky fill). Night
    // drains colour and brightness.
    let grey_in = dot(texel, LUMA);
    var albedo = mix(vec3f(grey_in), texel, 0.8);
    albedo = mix(albedo, vec3f(0.18), 0.12) * 0.85;
    let grey = dot(albedo, LUMA);
    albedo = mix(albedo, vec3f(grey), aerial.look.y * 0.6) * (1.0 - 0.5 * aerial.look.y);
    // Streaks dissolve into the haze instead of reading as smudges.
    let mist = max(haze(in.world), streaks * 0.85);
    var color = vec3f(0.0);
    if (photo_weight > 0.001) {
        var lit = aerial_lit(albedo, in.world, surface);
        if (frontage > 0.001) {
            // Use a two-metre average for the blend factor. A threshold on
            // individual texels leaves speckles around every bright object.
            let resolution = length(in.map.xy) * f32(textureDimensions(photo).x);
            let local_mean = textureSampleLevel(photo, photo_sampler, in.uv, log2(max(1.0, 2.0 * resolution))).rgb;
            let garden = smoothstep(-0.006, 0.018, local_mean.g - max(local_mean.r, local_mean.b));
            // The low mip carries the local paving colour without duplicate
            // cars, satellite roof outlines or a second set of cast shadows.
            let light = clamp(dot(local_mean, LUMA), 0.09, 0.40);
            let coord = vec2f(beyond, aerial.road.w + ahead);
            let graininess = grain(coord * 5.0) - 0.5;
            // Stagger paving courses and fade their joints below a pixel.
            let block = vec2f(0.45, 0.9);
            let uv = coord / block + vec2f(0.0, floor(coord.x / block.x) * 0.5);
            let joint = abs(fract(uv + 0.5) - 0.5) * block;
            let lines = (vec2f(1.0) - smoothstep(vec2f(0.005), aa + 0.008, joint)) * min(vec2f(1.0), 0.014 / aa);
            let paver = (0.96 + 0.08 * cloud_hash(floor(uv))) * (1.0 - 0.25 * max(lines.x, lines.y));
            let stone = vec3f(0.185, 0.177, 0.164) * (0.84 + light * 0.8 + graininess * 0.40) * paver;
            let grass = mix(vec3f(0.085, 0.128, 0.061), albedo, 0.54) * (1.0 + graininess * 0.54);
            let clean = mix(stone, grass, garden);
            let shadowed = env_lit(clean, upward, in.world);
            lit = mix(lit, shadowed, frontage);
        }
        color = finish(mix(lit, air(in.world), mist)) * photo_weight;
    }
    let solid = paving + asphalt;
    if (solid > 0.001) {
        var grey = asphalt_colour(sharp, base);
        if (textured()) {
            grey = tarmac(grey, grain_at(in.world, step));
        }
        let white = mix(clamp(sharp * 1.35, vec3f(0.42), vec3f(0.78)), vec3f(0.57), aerial.overlay.w);
        var material = mix(grey, white, stripe);
        if (paving > 0.001) {
            let pavement = footway(kerb, in.world, aa);
            let bay_colour = mix(mix(vec3f(0.134, 0.132, 0.13), grey, confidence) * (0.82 + 0.36 * grain(vec2f(beyond, aerial.road.w + ahead) * 3.0)), grey, measured.sure);
            material = mix(material, mix(pavement, bay_colour, apron / paving), paving / solid);
            if (pad > 0.001) {
                material = mix(material, flags(in.world.xz, pixel, drive.x), pad);
            }
        }
        let shade = asphalt_lit(material, upward, in.world, asphalt / solid);
        color += finish(mix(shade, air(in.world), haze(in.world))) * solid;
    }
    color *= 1. - 0.24 * measured.sure * (1. - smoothstep(0., 0.38 + measured.height, abs(kerb)));
    return mix(vec4f(mix(color, PERCEIVED, tint) * coverage, alpha), vec4f(mix(local.xyz, PERCEIVED * coverage, tint), coverage), local.w);
}

// Layers → Perceived road: a light cyan apart from asphalt and grass.
const PERCEIVED: vec3f = vec3f(0.45, 0.85, 1.0);

// The AP pane's Esri credit: lettering placed by the CPU in clip space,
// light strokes over a dark offset copy (shade 0).
struct CreditOut {
    @builtin(position) clip: vec4f,
    @location(0) shade: f32,
}

@vertex
fn vs_credit(@location(0) ndc: vec2f, @location(1) shade: f32) -> CreditOut {
    return CreditOut(vec4f(ndc, 0.0, 1.0), shade);
}

@fragment
fn fs_credit(in: CreditOut) -> @location(0) vec4f {
    let light = select(0.92, 0.7, frame.zenith.w > 0.5);
    let a = mix(0.45, 0.85, in.shade);
    return vec4f(finish(vec3f(light * in.shade)) * a, a);
}
