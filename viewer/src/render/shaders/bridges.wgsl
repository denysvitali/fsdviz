// Decks in metres about an anchor (render/layers/bridges/mesh.rs): local
// coordinates run along and across the deck, right positive.
struct Works {
    model: mat4x4f,
    lanes: vec4f, // our carriageway's half widths left and right, opacity
    slots: array<vec4f, 99>, // presence, metres to lower the deck, 1 once it is on our level
    roads: array<vec4f, 33>, // our road nearest to a deck: point, direction
}

@group(1) @binding(8) var<uniform> works: Works;

const CONCRETE = 0u;
const ROADWAY = 1u;
const RAILWAY = 2u;
const RAIL = 3u;
const SHADE = 4u;
const EDGE = 5u;
const COLUMN = 6u;
const STEEL = 7u;
const GLASS = 8u;
const ROOF = 9u;
const LAID = 10u;
const LINING = 11u;
const LAMP = 12u;
const GALLERY = 96u; // slots from here on (bridges/gallery.rs)

struct Span {
    @builtin(position) clip: vec4f,
    @location(0) world: vec3f,
    @location(1) normal: vec3f,
    @location(2) local: vec2f,
    // Half width on this side, height of the surface, presence, height of
    // the ground below.
    @location(3) size: vec4f,
    @location(4) @interpolate(flat) finish: u32,
    // Metres right of the middle of our carriageway, its half width, and 1
    // on our own bridge.
    @location(5) lane: vec3f,
}

struct SpanIn {
    @location(0) position: vec3f,
    @location(1) normal: vec4f,
    @location(2) local: vec2f,
    @location(3) size: vec2f,
    @location(4) kind: u32,
}

const WALK: f32 = 1.9; // beside the lanes of our own bridge (bridges/lines.rs)
const NOWHERE: vec4f = vec4f(2.0, 2.0, 2.0, 1.0);

// Shade, galleries and the foot of whatever carries a deck are on the ground.
fn raised(v: SpanIn) -> vec3f {
    let slot = v.kind & 255u;
    let world = (works.model * vec4f(v.position, 1.0)).xyz;
    let ground = world.y - sunk_at(world.xz);
    let deck = world.y - works.slots[slot].y;
    let grounded = slot >= GALLERY || v.kind >> 8u == SHADE;
    let y = select(select(deck, min(deck, ground), v.position.z < -0.2), ground + hill_at(world.xz), grounded);
    return vec3f(world.x, y, world.z);
}

@vertex
fn vs_bridge(v: SpanIn) -> Span {
    let slot = works.slots[v.kind & 255u];
    let world = raised(v);
    let road = works.roads[(v.kind & 255u) / 3u];
    let off = v.position.xy - road.xy;
    let right = off.x * road.w - off.y * road.z;
    let lanes = works.lanes;
    var out: Span;
    // The shade is straighter than raised ground: nearer on the same line of sight.
    let near = select(0.0, 0.015 * frame.camera.y, v.kind >> 8u == SHADE);
    out.clip = select(NOWHERE, project_below(world, -near), slot.x > 0.0);
    out.world = world;
    out.normal = (works.model * vec4f(v.normal.xyz, 0.0)).xyz;
    out.local = v.local;
    let ground = -sunk_at(world.xz);
    out.size = vec4f(v.size.x, v.size.y + select(-slot.y, ground, (v.kind & 255u) >= GALLERY), slot.x, ground);
    out.finish = v.kind >> 8u;
    out.lane = vec3f(right - (lanes.y - lanes.x) * 0.5, (lanes.x + lanes.y) * 0.5, slot.z);
    return out;
}

@vertex
fn vs_bridge_shadow(v: SpanIn) -> @builtin(position) vec4f {
    // Only the solid structure casts shadows. On the 3D map a low sun would
    // sweep a hard edge far along the road: the soft shade below is enough.
    // Our own bridge has to: it keeps the shadows of the cars on it from the
    // land below. It casts them from just below the lanes, not onto them.
    let finish = v.kind >> 8u;
    let slot = works.slots[v.kind & 255u];
    let solid = finish != RAIL && finish != SHADE && slot.x > 0.5 && (frame.scenery.y < 0.5 || finish == LAID);
    let at = raised(v) - vec3f(0.0, select(0.0, 0.3, finish == LAID), 0.0);
    return select(NOWHERE, frame.shadow * vec4f(at, 1.0), solid);
}

// Share to dissolve. From above, a deck opens around the car below it and
// its edges only where they cover the car. A gallery follows our road, so its
// roof opens along it. From below it is simply overhead. Of the bridge we are
// on, only the edges can be in the way.
fn opened(in: Span) -> f32 {
    let car = vec3f(0.0, 0.9, 0.0);
    let eye = frame.camera.xyz;
    let ray = eye - car;
    let k = clamp(dot(in.world - car, ray) / dot(ray, ray), 0.0, 1.0);
    let sight = (1.0 - smoothstep(0.0, 1.0, distance(in.world, car + ray * k) - mix(1.6, 0.9, k))) * smoothstep(0.0, 0.15, k)
        * (1.0 - smoothstep(-0.2, 0.2, in.world.y - eye.y));
    let under = in.size.y - 1.4;
    let over = smoothstep(under - 0.2, under + 0.5, eye.y) * smoothstep(2.4, 4.4, in.size.y);
    let t = clamp((under - car.y) / max(ray.y, 0.1), 0.0, 1.0);
    let slim = in.finish == EDGE || in.finish == RAIL || in.finish == COLUMN || in.finish == STEEL;
    let light = in.finish == ROOF || in.finish == GLASS;
    let reach = select(mix(8.5, 3.0, t) * select(1.0, 0.4, slim), 45.0, light);
    let hole = 1.0 - smoothstep(reach, reach * 1.6, distance(in.world.xz, mix(car.xz, eye.xz, t)));
    return max(sight, over * hole) * select(1.0, 0.0, in.lane.z > 0.5 && !slim);
}

// Our own bridge stays for as long as the land is low below it.
fn visible(in: Span) -> f32 {
    let far = select(vec2f(150.0, 235.0), vec2f(270.0, 330.0), in.lane.z > 0.5);
    return works.lanes.z * (1.0 - smoothstep(far.x, far.y, length(in.world.xz)));
}

// Dissolving, not blending: what stays writes depth, and nothing behind a
// see-through deck may go missing.
fn dissolves(in: Span, share: f32) -> bool {
    return fract(52.9829189 * fract(dot(floor(in.clip.xy), vec2f(0.06711056, 0.00583715)))) < share;
}

// The aerial photo contains the deck, hiding both carriageways beneath.
// Outside the recorded lanes continue the ground from either side of the
// span. The far mosaic crosses tile boundaries and softens cars.
fn beneath(in: Span, opacity: f32) -> vec4f {
    let w = in.size.x;
    let d = in.local.y;
    let map = frame.scenery.y > 0.5;
    let shade = select(1.0 - smoothstep(w - 0.8, w + 3.8, abs(d)), 1.0 - smoothstep(w - 3.0, w + 6.8, abs(d)), map);
    let strength = select(select(0.54, 0.35, frame.camera.w > 0.0), 0.5, map);
    let contact = vec4f(0.022, 0.032, 0.046, 1.0) * (strength * shade);
    let outside = smoothstep(0.1, 2.8, abs(in.lane.x) - in.lane.y);
    let cover = outside * (1.0 - smoothstep(w + 0.3, w + 3.9, abs(d)));
    if (map || cover * ortho.look.x < 0.001) { return contact * opacity; }
    let centre = in.world.xz - d * in.normal.xz;
    // A side that runs on into the next deck has no width of its own.
    let half = min(w, 12.0);
    let delta = in.normal.xz * (half + 6.0);
    let a = ortho_uv(ortho.far, centre - delta);
    let b = ortho_uv(ortho.far, centre + delta);
    let before = textureSampleLevel(ortho_far, ortho_sampler, a, 0.5) * inside(a);
    let after = textureSampleLevel(ortho_far, ortho_sampler, b, 0.5) * inside(b);
    let photo = mix(before, after, smoothstep(-half - 4.0, half + 4.0, d));
    let base = photo_albedo(photo.rgb / max(photo.a, 0.001));
    let lit = env_lit(base, vec3f(0.0, 1.0, 0.0), in.world) * (1.0 - 0.45 * shade);
    let ground = finish(mix(lit, air(in.world), haze(in.world)));
    return mix(contact, vec4f(ground, 1.0), cover * ortho.look.x * photo.a) * opacity;
}

// Soft contact shade across the ground, including the flat photographed span.
@fragment
fn fs_shade(in: Span) -> @location(0) vec4f {
    if (in.finish == GLASS) {
        let film = 0.20 * visible(in) * (1.0 - opened(in));
        let pane = env_lit(vec3f(0.42, 0.50, 0.50), vec3f(0.0, 1.0, 0.0), in.world);
        return vec4f(finish(mix(pane, air(in.world), haze(in.world))) * film, film);
    }
    let ground = beneath(in, visible(in) * in.size.z * smoothstep(2.0, 4.5, in.size.y - in.size.w));
    if (ground.a < 0.003) { discard; }
    return ground;
}

@fragment
fn fs_bridge(in: Span) -> @location(0) vec4f {
    let aa = max(fwidth(in.local), vec2f(0.01));
    let width = in.size.x;
    let side = abs(in.local.y);
    var opacity = visible(in);
    if (opacity < 0.01 || dissolves(in, max(opened(in), 1.0 - in.size.z))) { discard; }
    // Our lanes begin before the road's floor ends (road.wgsl), and before the
    // map above it does: at a low angle one sees in under its edge.
    if (in.finish == LAID && sunk_at(in.world.xz) < 0.01) { discard; }
    if (in.finish == LAMP) {
        return vec4f(finish(mix(vec3f(1.7, 1.6, 1.38), air(in.world), haze(in.world))) * opacity, opacity);
    }
    let noise = grain(in.local + vec2f(0.0, in.world.y)) - 0.5;
    var base = vec3f(0.40, 0.39, 0.365) * (1.0 + 0.16 * noise);
    if (in.finish == ROADWAY) {
        base = deck_top(in.local, width, aa, noise);
    } else if (in.finish == LAID) {
        base = laid(in.local, width, aa, noise);
    } else if (in.finish == RAILWAY) {
        // One or more tracks across a shared bed of ballast.
        let count = max(1.0, round(2.0 * width / 4.4));
        let spacing = 2.0 * width / count;
        let d = abs(fract((in.local.y + width) / spacing) - 0.5) * spacing;
        let tie = bar(abs(fract(in.local.x / 0.62) - 0.5) * 0.62, 0.11, aa.x) * bar(d, 1.27, aa.y);
        let steel = bar(abs(d - 0.72), 0.04, aa.y);
        base = mix(vec3f(0.14, 0.12, 0.105) * (1.0 + 0.46 * noise), vec3f(0.25), tie);
        base = mix(base, vec3f(0.43, 0.45, 0.46), steel);
    } else if (in.finish == RAIL) {
        opacity *= railing(in, aa);
        if (opacity < 0.02) { discard; }
        base = vec3f(0.30, 0.32, 0.34);
    } else if (in.finish == LINING) {
        // Pale panels below sooty concrete.
        let up = in.local.y;
        let joint = min(abs(fract(in.local.x / 4.0) - 0.5) * 4.0, abs(up - 1.8));
        let panel = vec3f(0.44, 0.44, 0.42) * (1.0 + 0.10 * noise) * (1.0 - 0.3 * (1.0 - smoothstep(0.012, 0.03 + aa.x, joint)) * min(1.0, 0.05 / aa.x));
        let soot = vec3f(0.19, 0.185, 0.175) * (1.0 + 0.3 * noise);
        base = mix(panel, soot, smoothstep(3.5 - aa.y, 3.6 + aa.y, up)) * mix(0.5, 1.0, smoothstep(0.0, 0.7, up));
    } else if (in.finish == STEEL || in.finish == ROOF) {
        base = vec3f(0.27, 0.29, 0.30) * mix(0.75, 1.0, smoothstep(0.0, 1.5, in.world.y - in.size.w));
    } else {
        let joint = abs(fract(in.local.x / 4.0) - 0.5) * 4.0;
        let seam = select(1.0 - smoothstep(0.015, 0.035 + aa.x, joint), 0.0, in.finish == COLUMN);
        base *= 1.0 - 0.28 * seam * min(1.0, 0.05 / aa.x);
        if (abs(in.normal.y) < 0.5) {
            // Rain streaks run down from the coping.
            let streak = cloud_noise(vec2f(in.local.x * 1.7 + in.local.y, in.world.y * 0.25));
            base *= 1.0 - 0.22 * streak * (1.0 - smoothstep(0.2, 0.9, aa.x));
        }
        if (in.normal.y < -0.8) {
            // Occlusion where the girders meet the underside of the slab.
            let girder = abs(side - 0.64 * min(width, 6.0));
            base *= mix(0.46, 0.84, smoothstep(0.28, 1.2, girder));
        }
        // The slab's overhang shades the girders and the abutments.
        let below = in.size.y - 0.82 - in.world.y;
        base *= mix(1.0, mix(0.5, 0.88, smoothstep(0.0, 3.0, below)), smoothstep(-0.03, 0.03, below));
        base *= mix(0.6, 1.0, smoothstep(0.0, 1.8, in.world.y - in.size.w));
    }
    let lit = adapted(
        select(env_lit(base, in.normal, in.world), asphalt_lit(base, in.normal, in.world, select(0.0, 0.85, in.finish == LAID && abs(in.local.y) < width - WALK)), in.finish == LAID),
        select(0.6, 0.75, in.finish == LAID),
    );
    return vec4f(finish(mix(lit, air(in.world), haze(in.world))) * opacity, opacity);
}

// Asphalt with edge lines between two raised concrete strips.
fn deck_top(local: vec2f, width: f32, aa: vec2f, noise: f32) -> vec3f {
    let side = abs(local.y);
    let wide = width > 4.0;
    let strip = width - select(0.35, 1.05, wide);
    let edge = abs(side - (strip - 0.45));
    let dash = select(0.0, 1.0, wide && fract(local.x / 9.0) < 0.4);
    let divider = select(side, abs(side - width * 0.5), width > 7.0);
    let paint = 1.0 - smoothstep(0.045, 0.10 + aa.y * 0.5, min(edge, divider + 10.0 * (1.0 - dash)));
    let wear = patches_on(local, 7.0, aa) * 0.16 + noise * 0.2;
    var top = mix(vec3f(0.105, 0.112, 0.122) * (1.0 + wear), vec3f(0.72), paint * min(1.0, 0.15 / aa.y));
    let raised = smoothstep(strip - aa.y, strip + aa.y, side);
    let lip = 1.0 - smoothstep(0.0, 0.14 + aa.y, abs(side - strip - 0.07));
    top = mix(top, vec3f(0.34, 0.332, 0.312) * (1.0 + 0.2 * noise), raised);
    return mix(top, vec3f(0.50, 0.49, 0.465), lip * raised * min(1.0, 0.14 / aa.y));
}

// The street goes on over our own bridge as the map draws it, between a granite
// kerb and stone-slab footway on either side. The recorded paint lies on top.
fn laid(local: vec2f, width: f32, aa: vec2f, noise: f32) -> vec3f {
    let past = abs(local.y) - (width - WALK);
    let foot = max(aa.x, aa.y);
    let fine = (grain(local * 7.5) - 0.5) * (1.0 - smoothstep(0.03, 0.16, foot));
    let wear = patches_on(local, 7.0, aa) * 0.14 + noise * 0.18 + fine * 0.24;
    let gutter = 0.44 * (1.0 - smoothstep(0.0, 0.42, -past));
    let tone = asphalt_tone(local, vec4f(aa.x, 0.0, 0.0, aa.y));
    let street = ASPHALT_ALBEDO * tone * (1.0 + wear) * (1.0 - gutter);
    // Running-bond stone slabs matching ground.wgsl's sidewalk.
    let tile_size = vec2f(0.92, 0.58);
    let row = floor(max(past - 0.17, 0.0) / tile_size.y);
    let along = local.x / tile_size.x + 0.5 * (row - 2.0 * floor(row * 0.5));
    let slab_tone = cloud_hash(vec2f(floor(along), row));
    let jx = 1.0 - smoothstep(0.005, 0.015 + foot, abs(fract(along + 0.5) - 0.5) * tile_size.x);
    let jy = 1.0 - smoothstep(0.005, 0.015 + foot, abs(fract(max(past - 0.17, 0.0) / tile_size.y + 0.5) - 0.5) * tile_size.y);
    let seam = max(jx, jy) * min(1.0, 0.024 / max(foot, 0.005));
    let slab = vec3f(0.192, 0.188, 0.180) * (1.0 + 0.12 * (slab_tone - 0.5) + 0.35 * wear - 0.26 * seam);
    let kjoint = 1.0 - smoothstep(0.004, 0.012 + foot, abs(fract(local.x) - 0.5));
    let stone = vec3f(0.32, 0.315, 0.302) * (1.0 + 0.22 * noise - 0.32 * kjoint * min(1.0, 0.022 / max(foot, 0.005)))
        * mix(0.62, 1.0, smoothstep(0.01, 0.05 + aa.y, past));
    let top = (1.0 - smoothstep(0.17 - aa.y, 0.17 + aa.y, past)) * min(1.0, 0.2 / aa.y);
    return mix(street, mix(slab, stone, top), smoothstep(-aa.y, aa.y, past));
}

fn patches_on(p: vec2f, size: f32, aa: vec2f) -> f32 {
    return (cloud_noise(p / size) - 0.5) * (1.0 - smoothstep(0.25, 0.9, max(aa.x, aa.y) / size));
}

// How much of a pixel the steel fills: a handrail, a foot rail, posts and
// thin balusters. Far away they average into a veil.
fn railing(in: Span, aa: vec2f) -> f32 {
    if (abs(in.normal.y) > 0.5) { return 1.0; }
    let post = bar(abs(fract(in.local.x / 2.4) - 0.5) * 2.4, 0.045, aa.x);
    let baluster = bar(abs(fract(in.local.x / 0.15) - 0.5) * 0.15, 0.011, aa.x);
    let fine = mix(baluster, 0.15, smoothstep(0.03, 0.08, aa.x));
    // local.y runs from 1 at the top to 0 at the parapet or back.
    let v = in.local.y;
    let hand = bar(min(v, 1.0 - v), 0.075, aa.y);
    return max(max(post, hand), fine);
}

fn bar(d: f32, half: f32, aa: f32) -> f32 {
    return (1.0 - smoothstep(half - aa * 0.5, half + aa * 0.5, d)) * min(1.0, 2.0 * half / aa);
}
