// The 3D map's ground (render/layers/street_map.rs and street_map/land.rs),
// appended to aerial.wgsl: mapped cover, sidewalks, kerbs and road edges.
// Patterns are fixed to the ground and fade below a pixel.

@group(1) @binding(16) var kinds: texture_2d<f32>; // vegetation, paving, asphalt, water
@group(1) @binding(17) var turf_map: texture_2d<f32>;

const MEADOW: vec3f = vec3f(54.0, 80.0, 33.0) / 255.0; // land.rs
const WALK: f32 = 2.1; // kerb and sidewalk, metres

struct Site {
    p: vec2f,    // ground metres
    step: vec4f, // footprint of `p` in screen x and y
    foot: f32,   // its longer side
}

// Soft patches `size` metres wide, about -0.5..0.5.
fn patches(s: Site, size: f32) -> f32 {
    return (cloud_noise(s.p / size) - 0.5) * (1.0 - smoothstep(0.25, 0.9, s.foot / size));
}

// Blades and leaf litter, 0 on average. Levelling the photo against its
// own blur hides the repeats.
fn blades(s: Site) -> f32 {
    let uv = s.p / 3.7;
    let sharp = textureSampleGrad(turf_map, asphalt_sampler, uv, s.step.xy / 3.7, s.step.zw / 3.7).g;
    return (sharp - textureSampleLevel(turf_map, asphalt_sampler, uv, 6.0).g) * (1.0 - smoothstep(0.1, 0.4, s.foot));
}

fn lawn(colour: vec3f, s: Site) -> vec3f {
    let broad = patches(s, 31.0) + 0.6 * patches(s, 9.0);
    let fine = 0.5 * patches(s, 1.7) + 3.0 * blades(s);
    let dry = mix(colour, colour * vec3f(1.32, 1.06, 0.88), clamp(0.5 + broad, 0.0, 1.0));
    let greens = dry * vec3f(0.415, 0.505, 0.225) * (1.0 + 0.46 * patches(s, 0.48) + 0.38 * patches(s, 0.17));
    return greens * clamp(1.0 + 0.43 * broad + 1.44 * fine, 0.25, 1.85);
}

// Mottled stone and gravel, coarser where nothing is paved.
fn mineral(colour: vec3f, s: Site, loose: f32) -> vec3f {
    let fine = patches(s, 0.11) + patches(s, 0.34);
    return colour * (1.0 + 0.10 * patches(s, 6.0) + mix(0.16, 0.42, loose) * fine);
}

// Concrete slabs between the kerb and the back edge. The cross joints
// follow the mapped road in 15° steps, so they stay put on the ground.
fn sidewalk(d: f32, aa: f32, s: Site, world: vec2f) -> vec3f {
    var stone = mineral(vec3f(0.335, 0.32, 0.292), s, 0.0);
    let visible = 1.0 - smoothstep(0.05, 0.16, s.foot);
    if (visible > 0.0) {
        let e = vec2f(0.9, 0.0);
        let slope = vec2f(network_edge(world + e.xy) - network_edge(world - e.xy), network_edge(world + e.yx) - network_edge(world - e.yx));
        if (dot(slope, slope) > 0.09) {
            let q = turned(slope);
            let angle = round(atan2(q.y, q.x) * 12.0 / PI) * PI / 12.0;
            let along = dot(s.p, vec2f(-sin(angle), cos(angle))) / 1.6;
            let row = select(0.0, 0.5, d > 1.14);
            let cross = abs(fract(along + row) - 0.5) * 1.6;
            let long = abs(d - 1.14);
            let joint = 1.0 - smoothstep(0.008, 0.02 + aa, min(cross, long));
            let tone = cloud_hash(vec2f(floor(along + row), row * 7.0 + angle)) - 0.5;
            stone *= 1.0 + visible * (0.11 * tone - 0.34 * joint * min(1.0, 0.035 / aa));
        }
    }
    return stone;
}

fn water_lit(lit: vec3f, s: Site, world: vec3f) -> vec3f {
    let swell = vec2f(patches(s, 2.3), patches(Site(s.p.yx + 17.0, s.step, s.foot), 2.9)) * 0.05;
    let n = normalize(vec3f(swell.x, 1.0, swell.y));
    let to_eye = normalize(frame.camera.xyz - world);
    let fresnel = 0.03 + 0.75 * pow(1.0 - max(dot(n, to_eye), 0.0), 5.0);
    return mix(lit, sky_reflection(reflect(-to_eye, n), 0.2), fresnel);
}

struct Edge {
    d: f32,         // metres past the road edge, negative on the road
    aa: f32,
    clearance: f32, // past the measured road alone
    street: f32,    // past the mapped street, including supported widening
    measured: f32,  // confidence at the observed kerb or wall
    height: f32,
    marked: f32,    // past the paving supported by road paint
}

fn map_ground(tile: AerialOut, edge: Edge, parking: f32, stripe: f32, texel: vec3f, streaks: f32, step: vec4f, drive: f32) -> vec3f {
    let world = tile.world.xz;
    let s = Site(ground_coords(world), step, max(length(step.xy), length(step.zw)));
    let uv = map_coords(world);
    let cover_here = textureSampleLevel(cover, photo_sampler, uv.xy, 0.0);
    let colour = mix(MEADOW, cover_here.rgb, uv.z);
    let kind = mix(vec4f(1.0, 0.0, 0.0, 0.0), textureSampleLevel(kinds, photo_sampler, uv.xy, 0.0), uv.z);
    // Fade the edging across the metre used to round road joins. A
    // growing path through a lot must never drag a sidewalk along with it.
    let inferred = smoothstep(0.0, 1.0, edge.street - edge.d);
    // The lot is already driveable. Keep its colour beyond the mapped
    // street instead of laying a dark strip behind the car.
    let paved = min(1.0, kind.y + kind.z);
    let d = min(edge.marked, mix(edge.d, edge.street, paved * smoothstep(0.0, 1.5, edge.street)));
    let apron = max(kind.z, inferred) * (1. - edge.measured);
    let aa = mix(edge.aa, mix(0.38, 1.5, smoothstep(0., 1.6, edge.marked)), apron);
    let hard = min(1.0, kind.z + kind.w);
    let town = cover_here.a * uv.z;
    let built = smoothstep(0.32, 0.52, town);
    let country = 1.0 - smoothstep(0.12, 0.3, town);
    let edging = mix((1.0 - hard) * (1.0 - inferred), 1., edge.measured);
    let kerbed = built * edging * (1. - edge.measured * smoothstep(0.2, 0.5, edge.height));

    var base = vec3f(0.0);
    var bare = 1.0 - kind.x;
    if (d > -aa) {
        var land = colour;
        if (textured()) {
            land = mineral(colour, s, 1.0 - min(1.0, kind.x + kind.y + hard)) * (1.0 - kind.x);
            if (kind.x > 0.004) {
                land += lawn(colour, s) * kind.x;
            }
        }
        // Moonlight leaves little colour.
        land = mix(land, vec3f(dot(land, LUMA)), 0.3 * aerial.look.y);
        let clearance = min(d, edge.clearance) - edge.measured * 1.4;
        if (frame.scenery.z > 0.0 && clearance > 0.35 && textureDimensions(photo).x > 1u) {
            let resolution = length(tile.map.xy) * f32(textureDimensions(photo).x);
            let mean = textureSampleLevel(photo, photo_sampler, tile.uv, log2(max(1.0, 3.0 * resolution))).rgb;
            land = hybrid_land(land, mean, texel, clearance, streaks);
        }
        // Country roads fray into gravel, then longer grass.
        let ragged = d + 0.3 * patches(s, 0.5) + 0.2 * patches(s, 2.4);
        let gravel = (1.0 - smoothstep(0.4 - aa, 0.62 + aa, ragged)) * country * (1.0 - hard);
        let verge = (1.0 - smoothstep(0.8, 2.6, d)) * country * kind.x;
        bare = max(bare, gravel);
        land = mix(land * (1.0 - 0.16 * verge), mineral(vec3f(0.21, 0.195, 0.168), s, 1.0), 0.85 * gravel);
        // The lawn or lot meets the back of the sidewalk in its shade.
        land *= 1.0 - 0.24 * kerbed * (1.0 - smoothstep(WALK, WALK + 0.7, d));
        let walk = kerbed * (1.0 - smoothstep(WALK - aa, WALK + aa, d));
        if (walk > 0.003) {
            land = mix(land, sidewalk(d, aa, s, world), walk);
        }
        let top = (1.0 - smoothstep(0.17 - aa, 0.17 + aa, d)) * min(1.0, 0.2 / aa);
        // An edging stone outlines country roads and their islands.
        base = mix(land, vec3f(0.55, 0.54, 0.505), top * max(kerbed, 0.45 * edging));
    }
    if (d < aa) {
        let gutter = (1.0 - smoothstep(0.0, 0.42, -d)) * mix(0.12 * (1.0 - apron), 0.42, kerbed);
        let street = mix(tarmac_base(tile.world, step), vec3f(0.13, 0.139, 0.15), parking * 0.10);
        let road = mix(street * (1.0 - gutter), vec3f(0.79, 0.82, 0.86), stripe);
        base = mix(road, base, smoothstep(-aa, aa, d));
    }
    if (drive > 0.001) {
        let pad = drive * smoothstep(-0.24 - edge.aa, 0.08 + edge.aa, min(edge.street, edge.marked)) * (1. - kind.w);
        base = mix(base, pavers(world, max(0.005, s.foot)), pad);
    }
    base *= 1. - edge.measured * (0.18 + 0.31 * smoothstep(0.18, 0.8, edge.height))
        * (1. - smoothstep(0., 0.38 + edge.height, abs(d)));
    var lit = env_lit(base, vec3f(0.0, 1.0, 0.0), tile.world);
    lit = adapted(lit, mix(0.75, 0.55 * bare, smoothstep(-aa, aa, d)));
    let open_water = kind.w * smoothstep(-aa, aa, d);
    if (open_water > 0.004) {
        lit = mix(lit, water_lit(lit, s, tile.world), open_water);
    }
    return finish(mix(lit, air(tile.world), haze(tile.world)));
}

fn tarmac_base(world: vec3f, step: vec4f) -> vec3f {
    var street = vec3f(0.116, 0.106, 0.099);
    if (frame.scenery.z > 0.0) {
        // Use the surveyed median across the lanes. No camera pixels enter
        // the asphalt, so a photographed car cannot appear under a track.
        let shade = aerial.asphalt.x;
        let gray = vec3f(0.073, 0.083, 0.098) + 0.068 * smoothstep(0.035, 0.215, shade);
        let trust = smoothstep(0.009, 0.026, shade) * aerial.road.z * frame.scenery.z;
        street = mix(street, gray, 0.72 * trust);
        if (frame.camera.w > 0.0 && !textured()) {
            let grit = grain(ground_coords(world.xz) * 8.0) - 0.5;
            street *= 1.0 + 0.24 * grit * trust * (1.0 - smoothstep(14.0, 46.0, length(world.xz)));
        }
    }
    if (textured()) {
        street = tarmac(street * 1.12, world, step);
    }
    return street;
}
