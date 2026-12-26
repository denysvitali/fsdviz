// The 3D map's ground (render/layers/street_map.rs and street_map/land.rs),
// appended to aerial.wgsl: mapped cover, sidewalks, kerbs and road edges.
// Patterns are fixed to the ground and fade below a pixel.

@group(1) @binding(16) var kinds: texture_2d<f32>; // vegetation, paving, asphalt, water
@group(1) @binding(17) var turf_map: texture_2d<f32>;

const MEADOW: vec3f = vec3f(54.0, 80.0, 33.0) / 255.0; // land.rs
const WALK: f32 = 1.9; // kerb and sidewalk, metres
const RAISED: f32 = 0.10; // height of a kerb

struct Site {
    p: vec2f,    // ground metres
    step: vec4f, // footprint of `p` in screen x and y
    foot: f32,   // its longer side
}

// Soft patches `size` metres wide, about -0.5..0.5.
fn patches(s: Site, size: f32) -> f32 {
    let fade = 1.0 - smoothstep(0.25, 0.9, s.foot / size);
    if (fade <= 0.0) { return 0.0; }
    return (cloud_noise(s.p / size) - 0.5) * fade;
}

// Blades and leaf litter, 0 on average. Levelling the photo against its
// own blur hides the repeats.
fn blades(s: Site) -> f32 {
    if (s.foot >= 0.4) { return 0.0; }
    let uv = s.p / 3.7;
    let sharp = textureSampleGrad(turf_map, asphalt_sampler, uv, s.step.xy / 3.7, s.step.zw / 3.7).g;
    return (sharp - textureSampleLevel(turf_map, asphalt_sampler, uv, 6.0).g) * (1.0 - smoothstep(0.1, 0.4, s.foot));
}

// Mown but not manicured: grey-green, with dry spots and darker weeds.
// The tone curve deepens saturated greens, so they start out pale.
fn lawn(colour: vec3f, s: Site) -> vec3f {
    let broad = patches(s, 31.0) + 0.6 * patches(s, 9.0);
    let tufts = patches(s, 0.48) + 0.8 * patches(s, 0.17);
    let weeds = patches(s, 2.6);
    let straw = vec3f(1.55, 1.12, 0.95);
    if (recorded_light()) {
        let dry = saturate(0.22 + 0.9 * broad + 0.9 * weeds);
        // Keep most contrast in broad patches. Fine blades on a steep
        // bank otherwise shimmer as their projected width changes.
        let green = mix(vec3f(dot(colour, LUMA)), colour, 0.58) * vec3f(0.305, 0.355, 0.375);
        let hue = mix(vec3f(0.94, 1.0, 1.04), vec3f(1.06, 1.01, 0.92), saturate(0.5 + 0.8 * broad - 0.9 * weeds));
        let shade = 1.0 + 0.24 * broad + 0.32 * tufts + 0.22 * weeds + 1.8 * blades(s);
        return green * hue * mix(vec3f(1.0), straw, 0.42 * dry * dry) * clamp(shade, 0.5, 1.48);
    }
    let grass = mix(vec3f(dot(colour, LUMA)), colour, 0.70) * vec3f(0.50, 0.55, 0.40);
    let dry = saturate(0.12 + 0.55 * broad + 0.6 * weeds);
    let shade = 1.0 + 0.26 * broad + 0.40 * tufts + 0.5 * patches(s, 1.7) + 3.4 * blades(s);
    return grass * mix(vec3f(0.94, 1.0, 0.98), straw, dry * dry) * clamp(shade, 0.3, 1.8);
}

// The land grid is 0.75 m wide. Cut its blurred borders half way, so that
// grass meets paving in a line, a little ragged where it grows over.
fn crisp(raw: vec4f, s: Site) -> vec4f {
    if (raw.x == 0.) { return raw; }
    if (raw.x == 1.) { return vec4f(1., 0., 0., 0.); }
    let half = clamp(0.75 * s.foot, 0.05, 0.5);
    let grown = raw.x + (0.15 * patches(s, 0.9) + 0.09 * patches(s, 0.21)) * 4.0 * raw.x * (1.0 - raw.x);
    let plants = smoothstep(0.5 - half, 0.5 + half, grown);
    return vec4f(plants, raw.yzw * ((1.0 - plants) / max(1.0 - raw.x, 0.02)));
}

// Mottled stone and gravel, coarser where nothing is paved. The aggregate of
// the asphalt passes for its pebbles.
fn mineral(colour: vec3f, s: Site, loose: f32, aggregate: f32) -> vec3f {
    var fine = patches(s, 0.11) + patches(s, 0.34);
    if (recorded_light()) { fine += 2.4 * loose * aggregate; }
    return colour * (1.0 + 0.10 * patches(s, 6.0) + mix(0.16, 0.42, loose) * fine);
}

// Worn asphalt between the kerb and the back edge, a shade paler than the
// street: the kerbstones are what sets the two apart. Laid in bays, some of
// them dug up since and darker.
fn sidewalk(s: Site, aggregate: f32, station: Station) -> vec3f {
    let worn = 1.0 + 0.16 * patches(s, 2.6) + 0.10 * patches(s, 0.5);
    if (!recorded_light()) { return tarmac(vec3f(0.195), aggregate) * worn; }
    let along = station.along / 2.4;
    let bay = cloud_hash(vec2f(floor(along), station.angle + 5.0));
    let joint = 1.0 - smoothstep(0.005, 0.014 + s.foot, 2.4 * abs(fract(along + 0.5) - 0.5));
    let tone = 0.08 * (bay - 0.5) - 0.14 * step(0.88, bay) - 0.30 * joint * min(1.0, 0.02 / s.foot);
    let stains = 0.14 * smoothstep(0.12, 0.38, patches(s, 0.9) + 0.5 * patches(s, 0.27));
    // Finer than what a road is made of.
    return tarmac(vec3f(0.142, 0.140, 0.136), 0.6 * aggregate) * (worn - stains) * (1.0 + tone * station.seen);
}

// Metres along the road and its direction in 15° steps, so that joints across
// the kerb stay put on the ground. Only where joints are `seen`.
struct Station {
    along: f32,
    angle: f32,
    seen: f32,
}

fn kerb_line(world: vec2f, own: bool) -> f32 {
    if (own) { return 4.0 - 8.0 * observed(world).r; }
    return network_edge(world);
}

fn kerb_station(s: Site, world: vec2f, known: f32) -> Station {
    let seen = 1.0 - smoothstep(0.05, 0.08, s.foot);
    if (seen <= 0.0) { return Station(0.0, 0.0, 0.0); }
    // The road the recording laid has a kerb of its own, not the map's.
    let own = known > 0.5 && recorded_light();
    let e = vec3f(0.9, -0.45, 0.78);
    let a = kerb_line(world + vec2f(e.x, 0.0), own);
    let b = kerb_line(world + e.yz, own);
    let c = kerb_line(world + vec2f(e.y, -e.z), own);
    let q = turned(vec2f(a - 0.5 * (b + c) + 1e-5, 0.866 * (b - c)));
    let angle = round(atan2(q.y, q.x) * 12.0 / PI) * PI / 12.0;
    return Station(dot(s.p, vec2f(-sin(angle), cos(angle))), angle, seen);
}

// How far the face of a kerb covers the ground behind it as seen from the
// camera, in metres: what makes a flat strip stand up.
fn kerb_face(edge: Edge, world: vec3f, lip: f32) -> f32 {
    if (!recorded_light()) { return 0.0; }
    let ray = world - frame.camera.xyz;
    return clamp(RAISED * lip * (1.0 - hill) * dot(ray.xz, edge.outward) / max(-ray.y, 0.5), 0.0, 0.3);
}

// Granite kerbstones, a metre each: a worn light arris over the face, whose
// foot is dirty and in the shade of the gutter.
fn kerbstone(d: f32, face: f32, aa: f32, s: Site, station: Station) -> vec3f {
    var stone = vec3f(0.340, 0.336, 0.324) * (1.0 + 0.30 * patches(s, 0.05) + 0.18 * patches(s, 0.6));
    let joint = 1.0 - smoothstep(0.004, 0.012 + s.foot, abs(fract(station.along) - 0.5));
    let tone = 0.16 * cloud_hash(vec2f(floor(station.along), station.angle)) - 0.08;
    stone *= 1.0 + station.seen * (tone - 0.35 * joint * min(1.0, 0.02 / max(s.foot, 0.005)));
    if (!recorded_light()) { return stone * mix(0.55, 1.0, smoothstep(0.01, 0.05 + aa, d)); }
    let arris = (1.0 - smoothstep(0.015, 0.03 + aa, abs(d - face))) * min(1.0, 0.03 / aa);
    let foot = mix(0.75, 1.0, smoothstep(0.0, max(face, 0.03), d));
    return stone * vec3f(0.82, 0.82, 0.80) * foot * (1.0 + 0.16 * arris);
}

// Open water in a breeze. Waves turn the facets one sees far out towards the
// eye: they mirror less than still water does and a higher, darker part of
// the sky, never the bright band at the horizon (Bruneton et al. 2010 with a
// slope of 0.15). Gusts leave broad dull and shiny lanes.
fn water_lit(body: vec3f, s: Site, world: vec3f) -> vec3f {
    let swell = vec2f(patches(s, 2.3), patches(Site(s.p.yx + 17.0, s.step, s.foot), 2.9)) * 0.12;
    let n = normalize(vec3f(swell.x, 1.0, swell.y));
    let to_eye = normalize(frame.camera.xyz - world);
    let gust = 1.0 + 0.55 * patches(s, 70.0) + 0.45 * patches(s, 19.0);
    let fresnel = 0.02 + 0.42 * gust * pow(1.0 - max(dot(n, to_eye), 0.0), 3.3);
    let r = reflect(-to_eye, n);
    let up = normalize(vec3f(r.x, abs(r.y) + 0.26, r.z));
    var sky = sky_reflection(up, 0.2);
    if (recorded_light()) {
        sky = heavens(up);
    }
    return mix(body, sky, fresnel);
}

struct Edge {
    d: f32,         // metres past the road edge, negative on the road
    aa: f32,
    clearance: f32, // past the measured road alone
    mapped: f32,    // past the mapped street
    ink: f32,       // the most `street_edge` can be, near recorded paint
    known: f32,     // 1 where a recording laid the kerb, for good
    measured: f32,  // confidence at the observed kerb or wall
    height: f32,
    marked: f32,    // past the paving supported by road paint
    face: f32,      // past the measured kerb or wall itself
    foot: f32,      // 1 at a raised kerb, 0 along a wall, a half in the open
    kerb: vec2f,    // the nearest place on the road edge
    outward: vec2f, // from there to the land
}

// How far the edge at a point is one with a sidewalk, 0..1. Asked at the
// kerb and not at the pixel, or the back of the sidewalk would be as ragged
// as what is known of each. A recording's own road knows for itself. Elsewhere
// the map says which streets have them (land.rs). They go on past dropped
// kerbs, and most kerbs give no returns, so only a wall at the edge rules one
// out. In town a kerb the car measured protects a footway, whatever the map
// makes of the street.
fn walked(edge: Edge, world: vec2f) -> f32 {
    // The map knows it beside its own kerb.
    let at = map_coords(edge.kerb + (0.9 - carried) * edge.outward);
    let town = map_at(cover, at).a;
    let here = observed(edge.kerb);
    let road = laid(here);
    let own = laid_walk(here, road);
    if (max(town - 0.24, own.x * own.y) <= 0.0) { return 0.0; }
    // Through the smooth filter, or its cells show as teeth where a sidewalk
    // ends.
    var ground = far_map(kinds, at);
    if (at.share.x > 0.0) { ground += at.share.x * cubic(kinds, field_sampler, at.near); }
    // Up to the border of a lot, which is sharp, or a strip of lawn is left.
    let soft = 1.0 - smoothstep(0.5, 0.9, ground.z + ground.w);
    let built = clamp((town - 0.31) / 0.69, 0.0, 1.0) * soft;
    let foot = footing(edge.kerb, road);
    let open = built * clamp(2.2 * foot - 0.1, 0.0, 1.0);
    let raised = smoothstep(0.25, 0.3, town) * smoothstep(0.6, 0.95, foot);
    return beside_street(edge, world) * mix(max(open, raised), own.x * soft, own.y);
}

// Reduce the contrast of a lawn under a parked car without changing
// the road, the kerb or the height field. Only its colour eases in.
fn worn_ground(world: vec2f) -> f32 {
    var weight = 0.;
    for (var i = 0u; i < 12u; i += 2u) {
        let size = aerial.patches[i + 1u];
        if (size.x == 0.) { break; }
        let row = aerial.patches[i];
        let d = world - row.xy;
        let edge = abs(vec2f(dot(d, vec2f(-row.w, row.z)), dot(d, row.zw))) - size.xy;
        let border = length(max(edge + 0.48, vec2f(0.)));
        weight = max(weight, size.z * (1. - smoothstep(0.2, 0.72, border)));
    }
    return weight;
}

fn map_ground(tile: AerialOut, at: Place, edge: Edge, scan: Side, reach: f32, parking: f32, stripe: f32, texel: vec3f, streaks: f32, step: vec4f, drive: vec2f, hybrid: bool) -> vec3f {
    let world = tile.world.xz;
    let s = Site(ground_coords(world), step, max(length(step.xy), length(step.zw)));
    let wall = smoothstep(0.2, 0.5, edge.height);
    let sure = scan.sure * (1.0 - edge.known);
    var yard = min(edge.mapped, edge.ink);
    // The most it can be on a laid road, which rarely needs to know better.
    var street = min(mix(edge.mapped, edge.d, edge.known), edge.ink);
    if (!settled()) {
        street = street_edge(edge, world, reach);
        yard = street;
    }
    // The apron ends at the street in the same edging as at the lawn.
    let apart = max(drive.x, -mix(yard, edge.face, edge.measured * (1. - wall)));
    let court = drive.y > 0.0 && apart < max(0.6 * s.foot, 0.02);
    // What a road and its sidewalk take up is level. The mesh tilts there only
    // because it is coarse, or in a wall between two of them.
    let steep = 1.0 - smoothstep(0.90, 0.95, upward.y);
    // Nothing but a wall stands that upright.
    let cliff = 1.0 - smoothstep(0.42, 0.55, upward.y);
    var bank = 0.0;
    street = mix(street, scan.d, sure);

    var d = min(edge.marked, edge.d);
    var aa = edge.aa;
    var base = vec3f(0.0);
    var kind = vec4f(0.0);
    var town = 0.0;
    var bare = 0.0;
    var kerbed = 0.0;
    var apron = 0.0;
    var aggregate = 0.0;
    // Well inside the road nothing of the land shows.
    if (d > -0.7 - 2.0 * max(aa, 0.06) || street > 0.0 || steep > 0.0 || court) {
        let cover_here = map_at(cover, at);
        town = cover_here.a;
        // Meadow until the map is there.
        let missing = 1.0 - at.share.x - at.share.y;
        var colour = MEADOW * missing + cover_here.rgb;
        kind = crisp(vec4f(missing, 0.0, 0.0, 0.0) + map_at(kinds, at), s);
        // Nobody paves a bank. The map only knows a yard around the houses.
        let level = mix(0.4, WALK + 0.1, smoothstep(0.1, 0.22, town));
        bank = steep * smoothstep(level, level + 0.3, d) * (1.0 - kind.w);
        colour = mix(colour, MEADOW, bank * (1.0 - kind.x));
        kind = mix(kind, vec4f(1.0, 0.0, 0.0, 0.0), bank);
        // No lawn in a tunnel (bridges/tunnel.rs).
        let inside = frame.city.w * (1.0 - smoothstep(5.0, 7.0, d));
        if (inside > 0.0) {
            colour = mix(colour, vec3f(0.17), inside);
            kind = mix(kind, vec4f(0.0, 0.0, 1.0, 0.0), inside);
        }
        // Nobody mows the last metres between the street and a wall.
        let foot = edge.measured * smoothstep(0.35, 0.55, edge.height) * smoothstep(-1.9, -1.7, edge.face) * (1.0 - smoothstep(0.0, 0.1, edge.face));
        if (foot * kind.x > 0.0) {
            colour = mix(colour, vec3f(0.18), foot * kind.x);
            kind = mix(kind, vec4f(0.0, 1.0, 0.0, 0.0), foot);
        }
        // The lot is already driveable. Keep its colour beyond the mapped
        // street instead of laying a dark strip behind the car.
        let paved = min(1.0, kind.y + kind.z);
        if (settled() && edge.known < 1.0 && paved > 0.0 && street > 0.0) { street = mix(street_edge(edge, world, reach), scan.d, sure); }
        // Fade the edging across the metre used to round road joins. A
        // growing path through a lot must never drag a sidewalk along with it.
        // A laid road doesn't grow, and is often wider than its map.
        let inferred = select(smoothstep(0.0, 1.0, street - edge.d), 0.0, settled());
        d = mix(min(edge.marked, mix(edge.d, street, paved * smoothstep(0.0, 1.5, street))), 4.0, bank);
        apron = max(kind.z, inferred) * (1. - edge.measured);
        aa = mix(edge.aa, max(edge.aa, 0.06), apron);
        let hard = min(1.0, kind.z + kind.w);
        let country = 1.0 - smoothstep(0.1, 0.22, town);
        // Kerb, sidewalk, gravel and what grows over the edge end here.
        let near = d < WALK + 1.0;
        var lip = 0.0;
        var frayed = 0.0;
        if (near && d > -0.7 - aa) {
            kerbed = walked(edge, world) * (1.0 - inferred * (1.0 - edge.measured));
            let edging = mix((1.0 - hard) * (1.0 - inferred), 1., edge.measured);
            var island = 0.0;
            if (country > 0.0 && edge.measured < 1.0) { island = smoothstep(0.1, 0.5, map_at(roads, at).g); }
            // A gate may have an edging stone with no sidewalk past it.
            let stone = smoothstep(0.055, 0.115, edge.height) * (1. - smoothstep(0.18, 0.28, edge.height));
            let raised = max(smoothstep(0.6, 0.95, edge.foot), stone * (1. - edge.known));
            lip = max(kerbed, edging * mix(island * country, raised, edge.measured));
            // Without a kerb the lawn frays over the tarmac. The least kerb is
            // straight.
            frayed = kind.x * (1.0 - smoothstep(0.0, 0.3, max(lip, edge.measured * wall)));
            if (frayed > 0.0) { d += frayed * (0.12 * patches(s, 0.7) + 0.14 * patches(s, 0.17)); }
        }

        bare = 1.0 - kind.x - kind.w;
        let sealed = min(1.0, kind.y + hard) / max(1.0 - kind.x, 0.02);
        if (kerbed > 0.05 || (textured() && (d < aa || (kind.x < 0.996 && (sealed > 0.01 || recorded_light()))))) {
            aggregate = grain_at(tile.world, step);
        }
        if (d > -aa) {
            // Where the kerb ends the sidewalk narrows away: a cut looks like a
            // lost slab.
            let width = WALK * smoothstep(0.05, 0.85, kerbed);
            // What lies as high as the kerb moves back behind its face.
            let face = kerb_face(edge, tile.world, lip);
            let level = d - face;
            let walk = smoothstep(0.05, 0.25, kerbed) * (1.0 - smoothstep(width - aa, width + aa, level));
            if (walk < 1.0) {
                var land = colour;
                if (textured()) {
                    // The colours blur across a border too: no green on the stone.
                    if (kind.x < 0.996) {
                        var grey = vec3f(colour.r, min(colour.g, 1.02 * max(colour.r, colour.b)), colour.b);
                        // At a recording's exposure the map's palette would bleach.
                        if (recorded_light()) { grey *= 0.62; }
                        land = mineral(grey, s, 1.0 - sealed, aggregate);
                        if (sealed > 0.01) {
                            // Lots are worn asphalt, paler than the street.
                            land = mix(land, tarmac(grey, aggregate) * (1.0 + 0.22 * patches(s, 3.3)), 0.8 * sealed);
                        }
                        land = mix(land, colour, kind.w / max(1.0 - kind.x, 0.02));
                    }
                    if (kind.x > 0.004) {
                        land = mix(land, lawn(mix(MEADOW, colour, smoothstep(0.0, 0.05, colour.g - colour.r)), s), kind.x);
                    }
                }
                // Moonlight leaves little colour.
                land = mix(land, vec3f(dot(land, LUMA)) * vec3f(1.06, 1.0, 0.90), 0.62 * aerial.look.y);
                let clearance = min(d, edge.clearance) - edge.measured * 1.4;
                if (hybrid && clearance > 0.35 && textureDimensions(photo).x > 1u) {
                    let resolution = length(tile.map.xy) * f32(textureDimensions(photo).x);
                    let mean = textureSampleLevel(photo, photo_sampler, tile.uv, log2(max(1.0, 3.0 * resolution))).rgb;
                    land = hybrid_land(land, mean, texel, clearance, streaks);
                }
                if (near && country > 0.0) {
                    // The grass grows up to a country road. Only grit washed
                    // off it lies between the first tufts, and beyond the
                    // strip the mower takes it stands longer.
                    let ragged = d + 0.35 * patches(s, 0.5) + 0.3 * patches(s, 2.4);
                    let gravel = (1.0 - smoothstep(0.05 - aa, 0.32 + aa, ragged)) * country * (1.0 - hard) * (1.0 - edge.measured);
                    let verge = (1.0 - smoothstep(0.9, 1.7, ragged)) * country * kind.x;
                    land *= mix(vec3f(1.0), vec3f(1.10, 1.06, 0.92), verge);
                    if (gravel > 0.0) {
                        bare = max(bare, gravel);
                        land = mix(land, mineral(vec3f(0.150, 0.137, 0.110), s, 1.0, aggregate), 0.7 * gravel);
                    }
                }
                if (frayed > 0.0 && d < 0.3) {
                    let soil = frayed * (1.0 - smoothstep(0.02, 0.17, d + 0.12 * patches(s, 0.3)));
                    land = mix(land, mineral(vec3f(0.115, 0.102, 0.082), s, 1.0, aggregate), 0.75 * soil);
                }
                // The lawn or lot meets the back of the sidewalk in its shade.
                base = land * (1.0 - 0.24 * kerbed * (1.0 - smoothstep(width, width + 0.7, d)));
            }
            // An edging stone outlines sidewalks and islands.
            let top = lip * (1.0 - smoothstep(0.17 - aa, 0.17 + aa, level)) * min(1.0, 0.2 / aa);
            if (max(top, walk) > 0.003) {
                let station = kerb_station(s, world, edge.known);
                base = mix(base, sidewalk(s, aggregate, station), walk);
                bare = max(bare, walk);
                base = mix(base, kerbstone(d, face, aa, s, station), top);
                let front = top * min(1.0, face / aa) * (1.0 - smoothstep(-aa, aa, level));
                // `upward` lights the pixel: the face looks at the road.
                upward = normalize(mix(upward, vec3f(-edge.outward.x, 0.2, -edge.outward.y), front));
            }
        }
    } else if (textured()) {
        aggregate = grain_at(tile.world, step);
    }
    let ashore = smoothstep(-aa, aa, d);
    if (d < aa) {
        let gutter = (1.0 - smoothstep(0.0, 0.42, -d)) * mix(0.12 * (1.0 - apron), 0.42, kerbed);
        let paving = mix(tarmac_base(tile.world, s, aggregate, hybrid), vec3f(0.13, 0.139, 0.15), parking * 0.10);
        var tar = paving * (1.0 - gutter);
        if (recorded_light() && gutter > 0.0) {
            // Grit and leaves collect along the kerb, in patches, and the kerb
            // keeps the sky off the last hand's breadth.
            let grit = gutter * (0.75 + 0.6 * patches(s, 1.3) + 0.3 * patches(s, 0.23));
            let corner = 0.20 * kerbed * (1.0 - smoothstep(0.0, 0.14, -d));
            tar = paving * (1.0 - saturate(grit) * vec3f(0.84, 0.90, 1.0)) * (1.0 - corner);
        }
        base = mix(mix(tar, vec3f(0.79, 0.82, 0.86), stripe), base, ashore);
    }
    // Open country keeps its meadow, whoever parks there.
    var pad = 0.0;
    if (court) {
        pad = on_apron(vec2f(apart, drive.y), s.foot) * (1. - kind.w) * smoothstep(0., 0.004, town);
        if (pad > 0.001) {
            base = mix(base, flags(world, s.foot, apart), pad);
            bare = max(bare, pad);
        }
    }
    if (aerial.patches[1].x > 0. && d > 0. && town > 0. && bare < 1.) {
        let worn = worn_ground(world) * smoothstep(0., 0.004, town) * smoothstep(0., 0.16, d)
            * (1. - steep) * saturate(1. - bare - kind.w);
        if (worn > 0.001) {
            base = mix(base, mineral(vec3f(0.153, 0.142, 0.126), s, 1., aggregate), 0.94 * worn);
            bare += worn;
        }
    }
    base *= 1. - edge.measured * (0.18 + 0.31 * smoothstep(0.18, 0.8, edge.height))
        * (1. - smoothstep(0., 0.38 + edge.height, abs(d)));
    if (cliff > 0.0) { base = mix(base, vec3f(0.17, 0.165, 0.155) * (1.0 + 0.3 * patches(s, 0.6) + 0.3 * patches(s, 3.0)), cliff); }
    var lit = asphalt_lit(base, upward, tile.world, (1.0 - ashore) * (1.0 - cliff));
    lit = adapted(lit, mix(0.75, 0.68 * bare, max(pad, ashore)));
    let open_water = kind.w * ashore;
    if (open_water > 0.004) {
        lit = mix(lit, water_lit(lit, s, tile.world), open_water);
    }
    return finish(mix(lit, air(tile.world), haze(tile.world)));
}

// What `map_ground` comes to well inside the road (`midroad`).
fn midroad_ground(tile: AerialOut, step: vec4f) -> vec3f {
    let s = Site(ground_coords(tile.world.xz), step, max(length(step.xy), length(step.zw)));
    var aggregate = 0.0;
    if (textured()) { aggregate = grain_at(tile.world, step); }
    let lit = adapted(asphalt_lit(tarmac_base(tile.world, s, aggregate, false), upward, tile.world, 1.0), 0.75);
    return finish(mix(lit, air(tile.world), haze(tile.world)));
}

fn tarmac_base(world: vec3f, s: Site, aggregate: f32, hybrid: bool) -> vec3f {
    var street = vec3f(0.116, 0.106, 0.099);
    if (hybrid) {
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
        if (REPLAY && !hybrid) {
            return ASPHALT_ALBEDO * asphalt_tone(s.p, s.step) * (1.0 + aggregate);
        }
        street = tarmac(street * 1.12, aggregate);
    }
    return street;
}
