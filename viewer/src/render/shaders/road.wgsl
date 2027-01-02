// Road surface: the relief
// bank and the floor around it, appended to scene.wgsl + env_common.wgsl
// (render/layers/env_gpu.rs). Four registered scan layers (RGBA8 255×384,
// encoding in analysis/surface.rs) blend front 0→1, rear 2→3 over 6–12 m
// behind the car; curbs rise 12 cm, the colours come from the profile.

struct Road {
    // Per slot: scene x, z → scan x', z' (c, s, dx, dz).
    transforms: array<vec4f, 4>,
    // front blend, rear blend, rear weight, extend (floor shows the border colour)
    blend: vec4f,
    // cos/sin of the car heading, east, north: ground texture coordinates
    pose: vec4f,
    // warmth (evening), urban share, built-up left, right
    look: vec4f,
    // fast, packed asphalt, scenery, surface (-1 live scan, 0 relief, 1 estimate)
    mode: vec4f,
    // Front and rear offsets from the centreline, reach from the
    // centre to the bumpers, and the selected model's body origin Z.
    mounts: vec4f,
    // Left, right, running and brake phases on the displayed body.
    lamps: vec4f,
}

@group(1) @binding(8) var<uniform> road: Road;
@group(1) @binding(9) var layer0: texture_2d<f32>;
@group(1) @binding(10) var layer1: texture_2d<f32>;
@group(1) @binding(11) var layer2: texture_2d<f32>;
@group(1) @binding(12) var layer3: texture_2d<f32>;
@group(1) @binding(13) var layer_sampler: sampler;
@group(1) @binding(14) var asphalt_map: texture_2d<f32>;
@group(1) @binding(15) var grass_map: texture_2d<f32>;
@group(1) @binding(16) var turf_map: texture_2d<f32>;
@group(1) @binding(17) var tile_sampler: sampler;

const SCAN_COL: f32 = 127.0;
const SCAN_ROW: f32 = 329.5;
const SCAN_SCALE: f32 = 3.0;
const SCAN_SIZE: vec2f = vec2f(255.0, 384.0);

struct Sample {
    // intensity, profile, slopes x, z. Flat estimates instead use
    // coverage, wheel support, local density and shoulder definition.
    profile: vec4f,
    fade: f32,
}

fn layer_texel(i: u32, uv: vec2f) -> vec4f {
    switch i {
        case 0u: { return textureSampleLevel(layer0, layer_sampler, uv, 0.0); }
        case 1u: { return textureSampleLevel(layer1, layer_sampler, uv, 0.0); }
        case 2u: { return textureSampleLevel(layer2, layer_sampler, uv, 0.0); }
        default: { return textureSampleLevel(layer3, layer_sampler, uv, 0.0); }
    }
}

// One registered scan at scene (x, z). Beyond the scan the border texel
// repeats (the outer rows carry no slopes): the verge keeps its colour out
// to the haze; only the edge evidence and slopes fade, so curbs sink.
fn layer_sample(i: u32, p: vec2f) -> Sample {
    let t = road.transforms[i];
    let pixel = vec2f(p.x * t.x + p.y * t.y + t.z, p.y * t.x - p.x * t.y + t.w) * SCAN_SCALE + vec2f(SCAN_COL, SCAN_ROW);
    let border = min(pixel, SCAN_SIZE - 1.0 - pixel);
    let fade = smoothstep(0.0, 19.0, min(border.x, border.y));
    let clamped = clamp(pixel, vec2f(1.0), SCAN_SIZE - 2.0);
    let texel = layer_texel(i, (clamped + 0.5) / SCAN_SIZE);
    if (road.mode.w > 0.5 && road.mode.z < 0.5) {
        return Sample(vec4f(texel.r * 255.0 * fade, texel.g * 15.0, texel.ba * fade), fade);
    }
    let slopes = (texel.ba * 255.0 - 128.0) / 500.0;
    let normal = vec2f(slopes.x * t.x - slopes.y * t.y, slopes.y * t.x + slopes.x * t.y);
    return Sample(vec4f(texel.r * 255.0 * fade, texel.g * 15.0, normal * fade), fade);
}

fn pair(a: u32, b: u32, k: f32, p: vec2f) -> Sample {
    let x = layer_sample(a, p);
    let y = layer_sample(b, p);
    return Sample(mix(x.profile, y.profile, k), mix(x.fade, y.fade, k));
}

// The blended profile; only the 6–12 m overlap reads all four layers.
fn profile_at(p: vec2f) -> Sample {
    if (road.mode.w > 0.5) {
        return layer_sample(0u, p);
    }
    let rear = smoothstep(6.0, 12.0, p.y) * road.blend.z;
    var value = Sample(vec4f(0.0), 0.0);
    if (rear < 1.0) {
        value = pair(0u, 1u, road.blend.x, p);
    }
    if (rear > 0.0) {
        let behind = pair(2u, 3u, road.blend.y, p);
        value = Sample(mix(value.profile, behind.profile, rear), mix(value.fade, behind.fade, rear));
    }
    return value;
}

fn rise_of(s: Sample) -> f32 {
    return max(smoothstep(32.0, 52.0, s.profile.x), smoothstep(3.3, 4.7, s.profile.y) * s.fade);
}

struct RoadOut {
    @builtin(position) clip: vec4f,
    @location(0) world: vec3f,
    // 1 on the relief bank, 0 on the floor
    @location(1) raise: f32,
}

// Vertex: scene x, z; per draw (one instance): height, raise. The bank
// lifts with the profile and stays 6 mm above the floor (a sawtooth seam
// would show at its foot).
@vertex
fn vs_road(@location(0) xz: vec2f, @location(1) level: vec2f) -> RoadOut {
    var world = vec3f(xz.x, level.x, xz.y);
    if (level.y > 0.5) {
        if (road.mode.w > 0.5) {
            let t = road.transforms[0];
            let p = xz - t.zw;
            world.x = t.x * p.x - t.y * p.y;
            world.z = t.x * p.y + t.y * p.x;
        }
        // Stay under a draped photo or map (aerial.wgsl AERIAL_Y): a
        // raised verge would hide it over the whole scan.
        let height = select(0.12, 0.03, frame.compass.w > 0.5);
        world.y = rise_of(profile_at(world.xz)) * height - 0.006;
    }
    var out: RoadOut;
    out.clip = project_below(world, FLOOR_BELOW);
    out.world = world;
    out.raise = level.y;
    return out;
}

// Undo the ego pose: grain and mottling follow the ground through a turn.
fn ground_coords(world: vec3f) -> vec2f {
    return turned(world) + road.pose.zw;
}

fn turned(world: vec3f) -> vec2f {
    let o = road.pose.xy;
    return vec2f(world.x * o.y - world.z * o.x, -world.x * o.x - world.z * o.y);
}

// Full's lit asphalt: diffuse only, with the models' sky and fill.
fn road_lit(dry: vec3f, n: vec3f, world: vec3f) -> vec3f {
    let base = weathered(dry, n, world, 0.1);
    let direct = base / PI * frame.sun.rgb * max(dot(n, frame.to_sun.xyz), 0.0) * sun_visibility(world, n);
    let fill = mix(frame.ground.rgb, frame.sky.rgb, n.y * 0.5 + 0.5);
    let sky_light = sky_reflection(n, 1.0) * frame.sky.w / PI;
    return direct + base * (fill + sky_light * PI * 0.7 + headlights(world, n));
}

// daylight.ts's road air: Full fades the unobserved flanks earlier.
fn road_fog(world: vec3f) -> f32 {
    let range = length(world.xz);
    var distance = range;
    if (road.mode.x < 0.5) {
        distance = max(range, abs(world.x) * 2.1 - 8.0);
    }
    let h = smoothstep(20.0, 106.0, distance);
    return mix(scenery_haze(h * (h * 0.87 + 0.13), distance), smoothstep(5.0, 44.0, range) * 0.94, frame.ground.w);
}

// daylight.ts `air()` for the road (Full): mist, warmer toward the sun,
// and from 48 m the valley's near ground (`foot`, valley.wgsl) when the
// countryside is drawn, so the road meets it without a band of haze.
// Without the valley the panorama horizon would follow; the haze stands in.
fn road_air(world: vec3f, coords: vec2f) -> vec3f {
    if (road.mode.x > 0.5 || recorded_light()) {
        return air(world);
    }
    let warmth = road.look.x;
    let indoor = frame.ground.w;
    let facing = dot(normalize(world - frame.camera.xyz), frame.to_sun.xyz);
    let s = pow(max(facing, 0.0), 6.0) * mix(0.38, 0.94, warmth) * road.mode.z * (1.0 - indoor);
    var tint = mix(mix(rgb(0xa5b6c3u), rgb(0x9c9badu), warmth), rgb(0xffdfacu), s);
    let range = length(world.xz);
    let distance = max(range, abs(world.x) * 2.1 - 8.0);
    if (distance > 48.0) {
        var horizon = frame.fog.rgb;
        if (frame.horizon.w > 0.5) {
            let field = textureSampleLevel(grass_map, tile_sampler, coords / 65.0, 3.0).r;
            let rows = coords.x * 0.46 + coords.y * 0.79 + field * 3.0;
            let swath = sin(rows) * 0.094 + 1.0;
            let fields = textureSampleLevel(grass_map, tile_sampler, coords / 237.0, 3.0).r;
            let hay = smoothstep(0.39, 0.54, fields) * (road.look.y * -0.7 + 0.8);
            let pasture = mix(rgb(0x56652du), rgb(0xcda045u), hay) * max(field * 3.8 - 0.67, 0.35)
                * mix(swath, 1.0, smoothstep(63.0, 120.0, range));
            let air_light = mix(mix(rgb(0xaabcccu), rgb(0xc8abbau), warmth), rgb(0xffcc8eu), s);
            horizon = mix(pasture, air_light, smoothstep(36.0, 275.0, range) * 0.54 + 0.12 + s * 0.37);
        }
        tint = mix(tint, horizon, smoothstep(48.0, 96.0, distance));
    }
    return mix(tint, rgb(0x26272au), indoor);
}

// Short, soft pools in the ego frame. Keep them on the pavement and
// below markings and the path, even in the driver's seat.
fn lamp_spill(world: vec2f) -> vec3f {
    let bits = u32(round(road.lamps.w * 255.));
    let masked = (bits & 0x3fu) != 0u || road.lamps.z == 0.;
    let drl = select(road.lamps.z, select(0., 1., (bits & 0x01u) != 0u), masked);
    let tail = select(road.lamps.z, select(0., 1., (bits & 0x02u) != 0u), masked);
    let low = select(road.lamps.z, select(0., 1., (bits & 0x04u) != 0u), masked);
    let high = select(0., 1., (bits & 0x08u) != 0u);
    let ffog = select(0., 1., (bits & 0x10u) != 0u);
    let rfog = select(0., 1., (bits & 0x20u) != 0u);
    let rev = select(0., 1., (bits & 0x40u) != 0u);
    let brake = select(0., 1., (bits & 0x80u) != 0u);
    // `headlights` takes over as recorded daylight fades.
    let fade = 1. - frame.glow.w;
    let beam = vec3f(0.043, 0.052, 0.065) * fade;
    let p = world - vec2f(0., road.mounts.w);
    if (live_view()) {
        let max_fwd = select(37., 72., high > 0.);
        let max_lat = select(12., 18., high > 0. || ffog > 0.);
        let max_back = select(8., 11., rfog > 0. || rev > 0.);
        if (frame.zenith.w < 0. || road.mounts.z <= 0. || abs(p.x) > max_lat || p.y < -max_fwd || p.y > max_back) {
            return vec3f(0.);
        }
        let x = abs(p.x);
        let offset_z = abs(p.y) - road.mounts.z;
        let lateral = x - select(road.mounts.y, road.mounts.x, p.y < 0.);
        // Reflect just the active lens, including the dark half of
        // each flash. The phase is shared with the model.
        let turn = select(road.lamps.x, road.lamps.y, p.x > 0.);
        let spread = smoothstep(-0.65, 0.32, offset_z) * (1. - smoothstep(0., 2.8, offset_z));
        let amber = vec3f(0.135, 0.044, 0.001) * (turn * spread * spread)
                    / (1. + 7. * lateral * lateral + offset_z * offset_z * 0.64);
        if (p.y < 0.) {
            let z = max(offset_z, 0.);
            var fwd = vec3f(0.);
            if (low > 0.) {
                // A pair of overlapping low beams. The central lobe reaches
                // further than the feathered near field at either shoulder.
                let cone = lateral / (0.55 + 0.32 * z);
                let centre = 1. / (1. + cone * cone * 1.8);
                let wash = 1. - smoothstep(0., 2.2, abs(cone));
                let reach = smoothstep(0., 3.8, z) * (1. - smoothstep(9., 34., z));
                fwd += beam * low * (1.12 * centre + 0.35 * wash) * reach;
            }
            if (high > 0.) {
                let cone = lateral / (0.85 + 0.36 * z);
                let centre = 1. / (1. + cone * cone * 1.2);
                let wash = 1. - smoothstep(0., 2.5, abs(cone));
                let reach = smoothstep(0., 4.2, z) * (1. - smoothstep(26., 68., z));
                fwd += vec3f(0.068, 0.080, 0.096) * fade * (1.45 * centre + 0.45 * wash) * reach;
            }
            if (ffog > 0. && z < 19.) {
                // Wide, short foreground wash reaching out across both shoulders.
                let wide = lateral / (1.35 + 0.72 * z);
                let fan = 1. / (1. + wide * wide * 1.3);
                let reach = smoothstep(0., 1.8, z) * (1. - smoothstep(6., 18., z));
                fwd += vec3f(0.056, 0.060, 0.056) * fade * (1.05 * fan) * reach;
            }
            if (low == 0. && high == 0. && ffog == 0. && max(drl, tail) > 0. && z < 7.) {
                let cone = lateral / (0.55 + 0.35 * z);
                let reach = smoothstep(0., 1.2, z) * (1. - smoothstep(2., 6.5, z));
                fwd += beam * (0.30 * max(drl, tail * 0.6)) * reach / (1. + cone * cone * 2.5);
            }
            return fwd + amber;
        }
        let width = 0.36 + max(offset_z, 0.) * 0.22;
        let d = lateral / width;
        let bounce = smoothstep(-0.76, 0.3, offset_z) * (1. - smoothstep(0., 4.8, offset_z));
        var rear = (vec3f(0.061, 0.0021, 0.0026) * tail + vec3f(0.168, 0.005, 0.001) * brake)
                   * bounce * bounce / (1. + d * d + offset_z * offset_z * 0.57);
        if (rfog > 0.) {
            let rw = 0.55 + max(offset_z, 0.) * 0.32;
            let rd = lateral / rw;
            let rb = smoothstep(-0.6, 0.4, offset_z) * (1. - smoothstep(1.2, 8.8, offset_z));
            rear += vec3f(0.26, 0.005, 0.0015) * rb * rb / (1. + rd * rd + offset_z * offset_z * 0.22);
        }
        if (rev > 0.) {
            let z = max(offset_z, 0.);
            let reach = smoothstep(0., 0.8, z) * (1. - smoothstep(2.5, 7.8, z));
            let lat = 1. - smoothstep(0.6 + 0.22 * z, 1.4 + 0.32 * z, x);
            rear += vec3f(0.18, 0.19, 0.20) * reach * lat;
        }
        return rear + amber;
    }
    let x = abs(p.x);
    var back = vec3f(0.);
    // Reverse lamps: a short white pool behind the car, with or without other lights.
    if (rev > 0. && x < 4.5 && p.y > 2. && p.y < 10.) {
        let z = p.y - 2.2;
        let reach = smoothstep(0., 0.8, z) * (1. - smoothstep(2.5, 7.5, z));
        let lateral = 1. - smoothstep(0.6 + 0.22 * z, 1.4 + 0.32 * z, x);
        back += vec3f(0.34, 0.35, 0.37) * reach * lateral;
    }
    // Rear fog: concentrated crimson spill behind the bumper.
    if (rfog > 0. && x < 4.2 && p.y > 1.8 && p.y < 9.) {
        let z = p.y - 2.15;
        let reach = smoothstep(0., 0.7, z) * (1. - smoothstep(1.5, 6.8, z));
        let lateral = 1. - smoothstep(0.45 + 0.22 * z, 1.35 + 0.32 * z, x);
        back += vec3f(0.16, 0.004, 0.002) * fade * reach * lateral;
    }
    if (p.y < 0.) {
        if (abs(p.x) > 10. || p.y < -26.) {
            return vec3f(0.);
        }
        let z = -p.y - 2.15;
        var fwd = vec3f(0.);
        if (low > 0. && z < 10.) {
            let forward = smoothstep(0., 1.5, z) * (1. - smoothstep(1.5, 10., z));
            let width = 0.45 + 0.28 * max(z, 0.);
            let lateral = 1. - smoothstep(0., width, abs(x - 0.66));
            fwd += beam * low * forward * lateral;
        }
        if (high > 0. && z < 23.) {
            let forward = smoothstep(0., 1.8, z) * (1. - smoothstep(7., 23., z));
            let width = 0.75 + 0.36 * max(z, 0.);
            let lateral = 1. - smoothstep(0., width, abs(x - 0.60));
            fwd += vec3f(0.068, 0.080, 0.096) * fade * forward * lateral;
        }
        if (ffog > 0. && z < 10.) {
            let forward = smoothstep(0., 1.0, z) * (1. - smoothstep(2.5, 10., z));
            let width = 1.25 + 0.65 * max(z, 0.);
            let lateral = 1. - smoothstep(0., width, abs(x - 0.75));
            fwd += vec3f(0.056, 0.060, 0.056) * fade * forward * lateral;
        }
        return fwd;
    }
    if (tail == 0. || abs(p.x) > 5. || p.y > 4.) {
        return back;
    }
    let d = vec2f((x - 0.65) * 1.9, (p.y - 2.18) * 0.63);
    let rear_tail = max(0., 1. - dot(d, d));
    return vec3f(0.016, 0., 0.) * tail * rear_tail * rear_tail + back;
}

// Flat mode. The same colours, spill, shoulder evidence and distance
// haze are evaluated at vertices for live software views, or per
// pixel in the shadowed passes.
fn paving(world: vec3f, grain: f32, shadow: f32, s: Sample) -> vec3f {
    // No sun, no shadows.
    let shade = mix(shadow, 1., 0.9 * overcast());
    let p = world.xz;
    let distance = length(p);
    let flank = abs(p.x);
    let reach = max(distance, 2.15 * flank - 8.0);
    var mist = smoothstep(17.0, 94.0, reach);
    // Linear palette. Avoid repeated sRGB power functions on software GPUs.
    let night = frame.zenith.w > 0.5;
    let centre = select(vec3f(0.7529, 0.7682, 0.8228), vec3f(0.0168, 0.0232, 0.0369), night);
    let outer = select(vec3f(0.6376, 0.6584, 0.7379), vec3f(0.0056, 0.0080, 0.0152), night);
    var base = mix(centre, outer, smoothstep(3.0, 22.0, flank));
    if (live_view()) {
        let depth = smoothstep(13., 101., reach);
        mist = depth * (0.57 + 0.43 * depth);
    }
    // The flat scan floor also runs under the garage camera. Finish the
    // fade before the mesh ends, in the same colour as the backdrop.
    let covered = frame.ground.w > 0.5;
    mist = select(scenery_haze(mist, reach), smoothstep(5., 36., reach), covered);
    if (road.blend.w > 0.5) {
        let estimated = road.mode.w > 0.5;
        // Flat estimates store filtered coverage in R (layer_sample
        // already attenuates that channel at the edge of the tile).
        let coverage = smoothstep(0.24, 0.62, s.profile.x / 240.0);
        // G fills unsupported wheel contacts between road fits.
        let apron = s.profile.y * (1.0 / 15.0) * s.fade;
        let edge = select(rise_of(s), (1.0 - coverage) * (1.0 - apron), estimated);
        // The road picks up a little skylight at grazing angles. The
        // effect is broad so nothing reads as an extra lane marking.
        let ray = normalize(frame.camera.xyz - world);
        let sheen = 1.0 - smoothstep(0., 0.55, abs(ray.y));
        var paving = select(vec3f(0.0823, 0.0953, 0.1170), vec3f(0.0369, 0.0467, 0.0666), night);
        var reflection = select(vec3f(0.2542, 0.2831, 0.3231), vec3f(0.0865, 0.1119, 0.1620), night);
        var shoulder = select(mix(vec3f(0.4735, 0.5210, 0.6038), vec3f(0.6376, 0.6724, 0.7379), sheen), mix(outer, centre, sheen), night);
        if (covered) {
            // Diffuse concrete, without a reflected strip of sky at grazing angles.
            paving = vec3f(0.12, 0.125, 0.135);
            reflection = vec3f(0.17, 0.18, 0.19);
            shoulder = vec3f(0.19, 0.20, 0.21);
        } else if (live_view()) {
            let key = smoothstep(-0.30, 0.52, ray.x);
            paving = select(vec3f(0.082, 0.088, 0.098), vec3f(0.010, 0.015, 0.023), night);
            reflection = select(vec3f(0.14, 0.21, 0.31), vec3f(0.012, 0.032, 0.068), night);
            reflection += select(vec3f(0.45, 0.31, 0.16), vec3f(0.053, 0.079, 0.111), night) * key;
            shoulder = select(vec3f(0.172, 0.202, 0.208), vec3f(0.004, 0.008, 0.014), night) + reflection * (0.16 * sheen);
        }
        // Snow beside the road, wet asphalt on it.
        let snowy = snow_on(world, vec3f(0., 1., 0.));
        shoulder = mix(shoulder, select(vec3f(0.66, 0.70, 0.76), vec3f(0.045, 0.055, 0.075), night), snowy);
        paving *= 1. - 0.35 * frame.weather.y;
        reflection = mix(reflection, frame.horizon.rgb * 0.8, 0.7 * frame.weather.y * overcast());
        var pavement = mix(paving, reflection, sheen) * (1.0 + grain * 0.76);
        if (recorded_light()) {
            // Matte from every angle.
            pavement = vec3f(0.128, 0.129, 0.132) * (1. + grain) * (1. - 0.35 * frame.weather.y);
        }
        // Lamp falloff crosses surface boundaries. The verge scatters
        // less than the asphalt, even where a scan cuts through a bay.
        let spill = lamp_spill(p);
        let field = shoulder * (1. + grain * 0.25) + spill * select(0., 0.35, live_view());
        let bevel = edge * (1.0 - edge);
        let asphalt = pavement + spill;
        if (road.mode.w < -0.5) {
            // Live R is continuous pavement coverage. Mixing it before
            // shading keeps small scan changes from flipping entire islands.
            let support = clamp(s.profile.x / 240., 0., 1.);
            let verge = mix(field, pavement, 0.22);
            let contrast = 1. - 0.65 * smoothstep(8., 38., max(flank * 1.8, distance));
            base = mix(verge, asphalt, mix(0.55, support, contrast));
        } else if (estimated) {
            // A trace or footprint has no reliable outer contour. Its
            // surroundings share a low-contrast, textured ground until
            // sustained lane reports support a distinct verge or median.
            let density = smoothstep(0., 0.48, s.profile.z);
            let definition = smoothstep(0.06, 1., s.profile.w) * (1. - 0.84 * smoothstep(15., 56., distance));
            var surround = select(mix(vec3f(0.2582, 0.2874, 0.3325), vec3f(0.4910, 0.5395, 0.6038), sheen), mix(centre, paving, sheen), night) * (1. + grain * 0.42);
            if (live_view()) {
                surround = mix(pavement, shoulder, 0.63);
            }
            let flank_light = smoothstep(3., 26., flank);
            let lift = (1. - density) * (0.18 + 0.58 * flank_light) + edge * 0.065;
            let ground = mix(asphalt, surround, lift);
            let split = mix(surround, field, 0.62);
            let divided = mix(asphalt, split, edge) * (1. - 0.22 * bevel);
            base = mix(ground, divided, definition);
        } else {
            let lip = bevel * (1.8 * edge - 0.72);
            // Keep measured curbs prominent nearby. Distant scan
            // boundaries should disappear into the same horizon.
            let far = 0.45 * smoothstep(12., 35., distance);
            let surface = mix(asphalt, field, edge) * (1.0 + lip);
            base = mix(field, surface, s.fade * (1. - far));
        }
    }
    if (recorded_light()) {
        // A low sun or the moon casts a weaker shadow than noon.
        let strength = 0.52 * saturate(dot(frame.sun.rgb, vec3f(0.08)));
        base *= 1. - strength * (1. - shade) * vec3f(1., 0.96, 0.90);
    } else if (live_view()) {
        let rim = smoothstep(0.24, 0.9, abs(normalize(world - frame.camera.xyz).x));
        base *= (1. - 0.37 * rim) * mix(vec3f(0.43, 0.54, 0.68), vec3f(1.), shade);
    } else {
        base *= mix(vec3f(0.57, 0.63, 0.73), vec3f(1.), shade);
    }
    base = base * frame.tint.rgb + vec3f(0.115, 0.118, 0.124) * headlights(world, vec3f(0., 1., 0.));
    base += wet_sheen(world, vec3f(0., 1., 0.)) * (1. - snow_on(world, vec3f(0., 1., 0.)));
    return mix(base, select(air(world), frame.fog.rgb, covered), mist);
}

// The mip chain filters the aggregate and its lighting together.
fn road_detail(uv: vec2f) -> f32 {
    return textureSample(asphalt_map, tile_sampler, uv).a * (255. / 180.);
}

struct PavingOut {
    @builtin(position) clip: vec4f,
    @location(0) color: vec3f,
    @location(1) uv: vec2f,
    @location(2) at: vec2f,
}

@vertex
fn vs_paving(@location(0) xz: vec2f) -> PavingOut {
    // The blended Live mask contains coverage, not elevation.
    let s = profile_at(xz);
    let world = vec3f(xz.x, -0.014, xz.y);
    return PavingOut(project_below(world, FLOOR_BELOW), finish(paving(world, 0., 1., s)), asphalt_uv(ground_coords(world)), xz);
}

@fragment
fn fs_paving(in: PavingOut) -> @location(0) vec4f {
    if (sunk_at(in.at) > 0.03) { discard; }
    var grain = road_detail(in.uv);
    if (frame.ground.w > 0.5) { grain = mix(grain, 1., smoothstep(12., 36., length(in.at))); }
    return vec4f(in.color * grain, 1.);
}

fn recorded_road(world: vec3f) -> vec4f {
    let xy = ground_coords(world);
    // Not from `xy`: far into a drive f32 is too coarse to difference.
    let near = turned(world);
    let step = vec4f(dpdx(near), dpdy(near));
    var grain = 0.;
    // The map covers this ground and brings its own texture.
    if (frame.scenery.y < 0.5) {
        grain = asphalt_tone(xy, step) * (1. + asphalt_grain(asphalt_map, tile_sampler, xy, step)) - 1.;
    }
    let shade = sun_visibility(world, vec3f(0., 1., 0.));
    return vec4f(finish(paving(world, grain, shade, profile_at(world.xz))), 1.);
}

// Keep the high quality Live pass separate from the landscape shader.
// Sampling the same textures under both dynamic branches can stall the
// software GL driver on narrow triangles along measured kerbs.
@fragment
fn fs_live_road(in: RoadOut) -> @location(0) vec4f {
    // Our own bridge has lanes of its own, and nothing beside them.
    if (sunk_at(in.world.xz) > 0.03) { discard; }
    if (recorded_light()) {
        return recorded_road(in.world);
    }
    let xy = ground_coords(in.world);
    let aggregate = textureSample(asphalt_map, tile_sampler, asphalt_uv(xy));
    let large = textureSample(asphalt_map, tile_sampler, xy / 24.6).r;
    let scan = profile_at(in.world.xz);
    let shade = sun_visibility(in.world, vec3f(0., 1., 0.));
    let color = finish(paving(in.world, 0., shade, scan));
    let grain = (aggregate.a * (255. / 180.) - 1.) * 0.88;
    let gain = 1. + grain + 0.55 * clamp(large - 0.355, -0.12, 0.18);
    let range = length(in.world.xz);
    let fade = select(smoothstep(32., 80., range), smoothstep(12., 36., range), frame.ground.w > 0.5);
    return vec4f(color * select(1., mix(gain, 1., fade), road.blend.w > 0.5), 1.);
}

@fragment
fn fs_road(in: RoadOut) -> @location(0) vec4f {
    if (sunk_at(in.world.xz) > 0.03) { discard; }
    let fast = road.mode.x > 0.5;
    // Without decorative scenery, use a quiet, continuous ground plane.
    // Retain measured curbs. Soften the silhouette of weak estimates.
    if (road.mode.z < 0.5) {
        if (recorded_light()) {
            return recorded_road(in.world);
        }
        var grain = 0.;
        if (road.blend.w > 0.5) {
            // Mipmapped aggregate locked to the local pose. In Full a
            // second, rotated scale breaks up visible repetitions.
            let xy = ground_coords(in.world);
            grain = textureSample(asphalt_map, tile_sampler, xy / 6.4).r - 0.35;
            if (!fast) {
                let rotated = vec2f(0.8 * xy.x + 0.6 * xy.y, 0.8 * xy.y - 0.6 * xy.x);
                let coarse = textureSample(asphalt_map, tile_sampler, rotated / 18.0).r;
                grain = grain * 0.9 + (coarse - 0.35) * 0.35;
            }
            grain = clamp(grain, -0.10, 0.15);
        }
        let shade = sun_visibility(in.world, vec3f(0., 1., 0.));
        return vec4f(finish(paving(in.world, grain, shade, profile_at(in.world.xz))), 1.);
    }
    let coords = ground_coords(in.world);
    // Tile reads first: implicit derivatives need uniform control flow.
    let aggregate = textureSample(asphalt_map, tile_sampler, coords / 4.8);
    let wear = textureSample(asphalt_map, tile_sampler, vec2f(coords.x * 0.8 + coords.y * 0.6, coords.y * 0.8 - coords.x * 0.6) / 24.6).r;
    let dirt = textureSample(grass_map, tile_sampler, coords / 29.0).r;
    let flecks = textureSample(turf_map, tile_sampler, coords / 4.3).g;
    let blades_full = textureSample(turf_map, tile_sampler, coords.yx / 8.1).g;
    let weather_full = textureSample(grass_map, tile_sampler, coords.yx / 74.0).r;
    let paving = coords / 1.18;
    let footprint = fwidth(paving);

    let grain = aggregate.r;
    let blades = select(blades_full, flecks, fast);
    let weather = select(weather_full, dirt, fast);
    let mottling = grain * 1.65 + wear * 0.98;
    let asphalt = rgb(0x62605bu) * max(grain * 1.64 + wear * 1.18 - 0.075, 0.22) * (dirt * 1.55 + 0.45);
    let o = road.pose.xy;
    var bump = vec2f(0.0);
    if (road.mode.y > 0.5) {
        let rough = (aggregate.gb - grain) * 0.42;
        bump = vec2f(rough.x * o.y - rough.y * o.x, -(rough.x * o.x + rough.y * o.y));
    }

    let s = profile_at(in.world.xz);
    let profile = s.profile;
    let intensity = profile.x;
    let rise = rise_of(s);
    let warmth = road.look.x;
    let turf = max(flecks * 2.7 + blades * 1.2 - 0.96, 0.27);
    let growth = smoothstep(0.36, 0.53, dirt * 0.54 + weather * 0.46);
    let variation = select((weather - 0.44) * 1.15 + 1.0, 1.0, fast);
    let lawn = mix(mix(rgb(0x344927u), rgb(0x425622u), warmth), mix(rgb(0x9c934fu), rgb(0xbab361u), warmth), growth) * turf * variation;

    // World-space expansion joints in the pale paving band, faded under
    // minification; the gutter stays on the asphalt side.
    let seam = abs(fract(paving + 0.5) - 0.5);
    let cuts = (1.0 - smoothstep(vec2f(0.005), footprint + 0.014, seam)) * (1.0 - smoothstep(vec2f(0.01), vec2f(0.09), footprint));
    let joint = max(cuts.x, cuts.y);
    let slab = rgb(0xada99fu) * mottling * (joint * -0.52 + 1.0);
    let shoulder = smoothstep(5.44, 6.23, profile.y + dirt * 1.15 + flecks * 0.86);
    // Built-up stretches: a ~2.7 m sidewalk (profile 8), then forecourts
    // and trimmed lawn; an open field beside a town street keeps its verge.
    let local = road.look.y * mix(road.look.z, road.look.w, smoothstep(-2.0, 2.0, in.world.x));
    let forecourt = asphalt * 1.25;
    let trimmed = mix(rgb(0x3d5a2au), rgb(0x55702fu), growth) * (turf * 0.5 + 0.55);
    let frontage = mix(forecourt, trimmed, smoothstep(0.47, 0.53, weather * 0.6 + dirt * 0.4));
    let sidewalk = mix(slab, frontage, smoothstep(8.05, 8.3, profile.y));
    let verge = mix(mix(slab, lawn, shoulder), sidewalk, local);
    let median = mix(mix(slab, lawn, smoothstep(62.0, 75.0, intensity)), slab, local);
    let evidence = smoothstep(32.0, 48.0, intensity) * (1.0 - smoothstep(7.0, 12.0, profile.y));
    let sides = mix(asphalt, verge, smoothstep(3.4, 4.5, profile.y));
    let gutter = max(smoothstep(19.0, 32.0, intensity), smoothstep(2.0, 3.3, profile.y) * s.fade) * (1.0 - smoothstep(0.08, 0.6, rise));
    // A thin concrete lip and a darker drainage seam give the sloped scan
    // boundary a readable cross-section even at low camera angles.
    let lip = smoothstep(0.38, 0.67, rise) * (1.0 - smoothstep(0.89, 1.0, rise));
    let curb = mix(mix(sides, median, evidence), slab, lip) * (gutter * -0.39 + 1.0) * (lip * 0.29 + 1.0);
    // The floor carries the clamped border colour while a scan shows.
    let bank = in.raise > 0.5;
    var base = select(mix(asphalt, curb, road.blend.w), curb, bank);
    if (road.mode.w > 0.5) {
        // Predicted roads have no measured border texel to extend.
        // Blend their far ends into the terrain before the scan ends.
        let far = smoothstep(68.0, 95.0, length(in.world.xz));
        let flank = smoothstep(30.0, 41.0, abs(in.world.x));
        base = mix(base, mix(lawn, frontage, local), max(far, flank));
    }
    var color = base;
    if (!fast) {
        var n = vec3f(bump.x, 1.0, bump.y);
        if (bank) {
            // The cast curb catches light where its painted lip is.
            let bevel = lip * 1.8 + 1.0;
            n = vec3f(profile.z * bevel + bump.x, 1.0, profile.w * bevel + bump.y);
        }
        color = road_lit(base, normalize(n), in.world);
    }
    color += lamp_spill(in.world.xz) * (1. - smoothstep(3.4, 4.5, profile.y));
    return vec4f(finish(mix(color, road_air(in.world, coords), road_fog(in.world))), 1.0);
}

// Multisampling can expose the sky through subpixel cracks where a merged
// plateau meets finer triangles: the floor under the bank is unlit asphalt.
@fragment
fn fs_seal(in: RoadOut) -> @location(0) vec4f {
    if (sunk_at(in.world.xz) > 0.03) { discard; }
    return vec4f(finish(select(rgb(0x4a4d51u), rgb(0x75757bu), road.mode.z < 0.5) * frame.tint.rgb), 1.0);
}
