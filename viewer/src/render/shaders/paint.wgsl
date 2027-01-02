// Flat overlays on the road (port of scene.ts `paintLayer`, the ribbon and
// the APE comparison), appended to scene.wgsl + env_common.wgsl. Geometry
// is in its source frame; `place` moves it into the car's scene frame
// (three.js position + rotation.y). Blended premultiplied, no depth writes.

struct Flat {
    // c, s, dx, dz: local x, z → scene x·c + z·s + dx, z·c − x·s + dz
    place: vec4f,
    // paint shift weight (ribbon: metres since forecast), slot (ribbon: Thread style), rear paint shown (ribbon: driven path), warmth (ribbon: half width)
    paint: vec4f,
    // cos/sin of the car heading, east, north (ground texture coordinates)
    pose: vec4f,
    // fast, ground (0 scenery, 1 plain, 2 asphalt), world units per pixel at unit depth, laid road
    // On a recorded ribbon, xy bound the span overlapping an estimated wall.
    mode: vec4f,
    // Of `remembered` in env_common.wgsl.
    memory: vec4f,
    seen: vec4f,
}

@group(1) @binding(8) var<uniform> flat: Flat;
@group(1) @binding(9) var asphalt_map: texture_2d<f32>;
@group(1) @binding(10) var tile_sampler: sampler;
@group(1) @binding(13) var seen_map: texture_2d<f32>;

fn place(p: vec3f) -> vec3f {
    let t = flat.place;
    return vec3f(p.x * t.x + p.z * t.y + t.z, p.y, p.z * t.x - p.x * t.y + t.w);
}

struct PaintOut {
    @builtin(position) clip: vec4f,
    @location(0) world: vec3f,
    @location(1) color: vec3f,
    @location(2) edge: vec2f,
    @location(3) ink: vec4f,
}

// position, lateral shift toward the matched scan (× weight), colour,
// shift onto the front slot's line at the 12 m seam (rear slot)
@vertex
fn vs_paint(@location(0) position: vec3f, @location(1) shift: vec3f, @location(2) color: vec3f,
            @location(3) edge: vec3f, @location(4) ink: vec4f, @location(5) seam: vec3f) -> PaintOut {
    // Meet the front paint at the seam, back to this scan 12 m further.
    let join = (1. - smoothstep(12., 24., place(position).z)) * seam.z;
    let local = position + vec3f(shift.x, 0.0, shift.y) * flat.paint.x * (1. - join) + vec3f(seam.x, 0., seam.y) * join;
    // Leave room for a one-pixel filter outside each stroke, even without MSAA.
    let depth = project(place(local)).w;
    let pad = clamp(depth * flat.mode.z * select(0.85, 1.6, recorded_light()), 0.0, 0.6);
    let width = length(edge.xy);
    let offset = edge.xy * (pad / max(width, 0.001));
    let world = place(local + vec3f(offset.x, 0.0, offset.y));
    var out: PaintOut;
    out.edge = vec2f(edge.z * (width + pad), width);
    out.ink = vec4f(srgb_to_linear(ink.rgb), ink.a);
    // Switch scans at the midpoint. Keep shared stripes opaque and
    // ease only the ones that appear in a single observation.
    // What the next one lacks goes as they come.
    let handoff = shift.z * (2. * flat.paint.x) * (1. - join);
    let share = clamp(select(1. - handoff, -handoff, shift.z < 0.), 0., 1.);
    // Over scenery the colour carries the lane confidence.
    out.ink.a = share * select(1., ink.a, flat.mode.y > 0.5);
    out.clip = project(world);
    out.world = world;
    out.color = select(color * ink.a, color, flat.mode.y > 0.5);
    return out;
}

// Scene to ground axes, about the car.
fn paint_axes(p: vec2f) -> vec2f {
    let o = flat.pose.xy;
    return vec2f(p.x * o.y - p.y * o.x, -p.x * o.x - p.y * o.y);
}

struct Wear {
    left: f32, // share of the paint left
    tone: f32,
    chip: f32, // metres the edge gives way
}

// Thermoplastic on tarmac. Tyres take it in patches, off the tops of the
// stones first. Everything fades to its average below a pixel, so a line is
// as strong far away as near, and never worn enough to look like a gap.
fn worn(world: vec2f, dx: vec2f, dy: vec2f) -> Wear {
    let xy = paint_axes(world) + flat.pose.zw;
    let pixel = max(length(dx), length(dy));
    let stones = textureSampleGrad(asphalt_map, tile_sampler, xy / 4.6, paint_axes(dx) / 4.6, paint_axes(dy) / 4.6).a * (255. / 180.) - 1.;
    var broad = 0.5;
    if (pixel < 0.8) {
        broad = mix(cloud_noise(xy * 1.3), 0.5, smoothstep(0.2, 0.8, pixel));
        if (pixel < 0.09) {
            broad += 0.36 * (cloud_noise(xy * 11.3) - 0.5) * (1. - smoothstep(0.03, 0.09, pixel));
        }
    }
    let tops = saturate(0.4 + 2.2 * stones);
    let rubbed = smoothstep(0.35, 0.95, broad);
    return Wear(1. - 0.08 * tops - rubbed * (0.12 + 0.36 * tops), 1. + 0.45 * stones - 0.22 * (broad - 0.5), 0.02 * stones);
}

// Daylight on it as on the road, so that it lies in the same shade. At night
// its glass beads return the beam, compressed: one line reads as one line
// near and far. Beyond the beam the lanes keep enough light to read.
fn enamel_light(world: vec3f) -> vec3f {
    let up = vec3f(0., 1., 0.);
    let sun = frame.sun.rgb / PI * max(frame.to_sun.y, 0.) * sun_visibility(world, up);
    let day = adapted(sun + frame.sky.rgb + sky_average() * frame.sky.w * 0.7, 0.75);
    let beam = headlights(world, up);
    return mix(day, vec3f(0.33, 0.35, 0.40), 0.85 * frame.scenery.w) + 1.35 * beam / (0.8 + dot(beam, vec3f(0.33)));
}

@fragment
fn fs_paint(in: PaintOut) -> @location(0) vec4f {
    let fast = flat.mode.x > 0.5;
    let simple = flat.mode.y > 0.5;
    let aa = max(0.0001, fwidth(in.edge.x));
    let along = dpdx(in.world.xz);
    let down = dpdy(in.world.xz);
    var wear = Wear(1., 1., 0.);
    if (recorded_light() && simple) {
        wear = worn(in.world.xz, along, down);
    }
    // A line keeps about 1.4 pixels far away, so it doesn't thin to grey.
    let half_width = max(in.edge.y - wear.chip, aa * select(0.42, 0.72, recorded_light()));
    let line = clamp((half_width - abs(in.edge.x)) / aa + 0.5, 0.0, 1.0);
    var coverage = select(1.0, line, in.edge.y > 0.0) * wear.left;
    coverage *= 1. - remembered(seen_map, clamp_sampler, flat.memory, flat.seen, in.world.xz);
    if (!fast && !simple) {
        // The stripes pick up the road's cracks (surface.ts paintCoverage).
        let o = flat.pose.xy;
        let coords = vec2f(in.world.x * o.y - in.world.z * o.x, -in.world.x * o.x - in.world.z * o.y) + flat.pose.zw;
        let grain = textureSample(asphalt_map, tile_sampler, coords / 4.8).r;
        let wear = textureSample(asphalt_map, tile_sampler, vec2f(coords.x * 0.8 + coords.y * 0.6, coords.y * 0.8 - coords.x * 0.6) / 24.6).r;
        coverage *= (smoothstep(0.16, 0.36, grain) * 0.5 + 0.5) * (smoothstep(0.17, 0.4, wear) * 0.55 + 0.45);
    }
    // The current paint covers up to 17 m behind the car: one set of
    // stripes at the 12 m handoff, even while the surfaces blend.
    let behind = step(12.0, in.world.z) * flat.paint.z;
    let slot = select(1.0 - behind, behind, flat.paint.y > 0.5);
    let r = length(in.world.xz);
    // The paint of a laid road goes on until its dashes are finer than the
    // pixels, wherever the camera is.
    let pixel = max(length(along), length(down));
    let laid = (1.0 - smoothstep(1.2, 3.0, pixel)) * (1.0 - smoothstep(240.0, 310.0, r));
    let alpha = coverage * slot * select(1.0 - smoothstep(61.0, 94.0, r), laid, flat.mode.w > 0.5);
    if (simple) {
        // White and yellow on asphalt, graphite and cyan on plain ground.
        // The alpha carries the same lane confidence in both palettes.
        var paint = in.ink.rgb;
        if (recorded_light()) {
            // Driven-on thermoplastic reflects just under half of the light.
            let fresh = select(in.ink.rgb, in.color * 0.64, flat.mode.y > 1.5);
            paint = fresh * wear.tone * enamel_light(in.world);
        } else if (flat.mode.y > 1.5) {
            let intensity = select(1.18, 0.85, frame.zenith.w > 0.5);
            let bright = min(in.color * intensity, vec3f(1.0));
            let shade = sun_visibility(in.world, vec3f(0., 1., 0.));
            paint = bright * (0.71 + 0.29 * shade);
            if (live_view()) {
                // Texture changes the enamel's response to light, never
                // the geometry, confidence or dashed/solid classification.
                let o = flat.pose.xy;
                let pos = in.world.xz;
                let xy = vec2f(pos.x * o.y - pos.y * o.x, -pos.x * o.x - pos.y * o.y) + flat.pose.zw;
                let grain = textureSample(asphalt_map, tile_sampler, asphalt_uv(xy)).r;
                let enamel = clamp(0.51 + grain * 1.35, 0.6, 1.18);
                paint = in.color * enamel * live_enamel(pos, shade);
            }
        }
        let c = finish(mix(paint, air(in.world), haze(in.world)));
        return vec4f(c, 1.0) * (alpha * in.ink.a);
    }
    var emissive = rgb(0x343634u);
    if (!fast) {
        emissive = mix(emissive, in.color * 0.34, flat.paint.w);
    }
    let lit = bare_lit(in.color, vec3f(0.0, 1.0, 0.0), in.world) + emissive;
    let c = finish(mix(lit, air(in.world), haze(in.world)));
    return vec4f(c, 1.0) * (alpha * in.ink.a);
}

struct RibbonOut {
    @builtin(position) clip: vec4f,
    @location(0) world: vec3f,
    @location(1) color: vec4f,
    @location(2) guide: vec4f,
    @location(3) brakes: f32,
}

// The path carries lateral and longitudinal coordinates in one strip.
@vertex
fn vs_ribbon(@location(0) position: vec3f, @location(1) color: vec4f, @location(2) guide: vec4f, @location(3) brakes: f32) -> RibbonOut {
    let world = place(position);
    var out: RibbonOut;
    out.clip = project(world);
    out.world = world;
    out.color = color;
    out.guide = guide;
    out.brakes = brakes;
    return out;
}

// An open centre keeps lane paint, obstacles and the road visible.
// Braking uses amber only for a plan the car is following. Unused
// forecasts stay grey, including during a planned stop.
fn recorded_path(inside: f32, side: f32, along: f32, total: f32, braking: f32, engaged: bool, pixel: f32) -> vec4f {
    let run = smoothstep(0., max(total, 0.2), along);
    let slowing = select(0., smoothstep(0.25, 0.75, braking), engaged);
    let path = mix(rgb(0x0877ffu), rgb(0x15bcffu), run);
    let ink = mix(select(rgb(0x94a4b8u), path, engaged), rgb(0xffa322u), slowing);
    let rail = mix(select(rgb(0xc6d2dfu), rgb(0x86dcffu), engaged), rgb(0xffd28au), slowing);
    let coverage = saturate(inside / pixel + 0.5);
    let stroke = max(0.044, 1.1 * pixel);
    let edge = 1. - smoothstep(stroke - 0.5 * pixel, stroke + 0.5 * pixel, inside);
    let band = smoothstep(0.45, 1., side);
    let wash = mix(0.38, 0.20, run) + 0.21 * band;
    let alpha = mix(wash, 0.91, edge) * select(0.61, 1., engaged);
    return vec4f(mix(ink, rail, edge), alpha * coverage);
}

// Both styles use the same forecast geometry and taper. Thread keeps
// a blue surround so the pale centre is visible on light pavement.
fn forecast_path(x: f32, distance: f32, aa: f32) -> vec4f {
    if (flat.paint.y > 0.5) {
        let core = 1. - smoothstep(0.15 - aa, 0.15 + aa, x);
        let edge = 1. - smoothstep(0.205 - aa, 0.205 + aa, x);
        let glow = 0.65 * exp(-2.84 * x) * (1. - smoothstep(0.88, 1.24, x));
        return vec4f(mix(rgb(0x0038abu), rgb(0xd4f7ffu), core), max(0.98 * edge, glow));
    }
    let satin = mix(rgb(0x0448f2u), rgb(0x0aaeffu), smoothstep(2., 22., distance));
    return vec4f(satin, 0.81 * (1. - smoothstep(1. - aa, 1. + aa, x)));
}

@fragment
fn fs_ribbon(in: RibbonOut) -> @location(0) vec4f {
    let at = in.guide.y;
    let remaining = in.guide.z - at;
    let replay = flat.paint.z > 0.5;
    let reach_end = select(8., 2.5, replay);
    let fade = smoothstep(0., clamp(in.guide.z * 0.24, 0.01, reach_end), remaining);
    let distance = at - flat.paint.x;
    let side = abs(in.guide.x);
    let width = mix(0.08, 1., sqrt(fade));
    let across = side / width;
    // Derivatives need uniform control flow: taken before any branch.
    // Signed distance inside the swept bumper with a small radius on
    // the two corners of the end cap. It ends at the last planned pose.
    let radius = min(0.18, 0.25 * in.guide.z);
    let corner = vec2f(flat.paint.w * (1. - side), remaining) - radius;
    let inside = radius + max(min(corner.x, corner.y), 0.) - length(min(corner, vec2f(0.)));
    let inside_step = max(fwidth(inside), 0.002);
    let aa = clamp(fwidth(across) * 0.5, 0.012, 0.32);
    let line = distance + 0.83 * across;
    let pixel = clamp(fwidth(line) * 0.5, 0.02, 1.);
    let diagonal = distance + 0.52 * in.guide.x;
    let blur = clamp(fwidth(diagonal), 0.01, 0.24);
    var color = in.color.rgb;
    var alpha = in.color.a;
    // Interpolation leaves the style a hair off its value.
    let path_style = abs(abs(in.guide.w) - 1.) < 0.4;
    if (replay && path_style) {
        // A single direction arrow on the actual path through the bend.
        // Keep this visually distinct from an engaged blue forecast.
        let edge = abs(across - 1.018);
        let lip = 1. - smoothstep(0.018, 0.063 + aa, edge);
        let halo = 1. - smoothstep(0., 0.41, edge);
        let body = 1. - smoothstep(1.009 - aa, 1.038 + aa, across);
        color = mix(rgb(0x87b8e0u), rgb(0xdff1ffu), 0.34 * body + 0.60 * halo);
        color = mix(color, rgb(0xf6fcffu), lip);
        alpha = max(0.57 * halo, mix(0.73, 0.99, max(lip, 0.35 * halo)) * body);
        let tip = min(in.guide.z * 0.70, 18.5);
        let back = tip - at;
        let head = 1. - smoothstep(-aa, 0.01 + aa, across - back * 0.65);
        let stem = 1. - smoothstep(0.147 - aa, 0.165 + aa, across);
        let arrow = max(head * (1. - smoothstep(0.76 - pixel, 0.76 + pixel, back)),
            stem * smoothstep(0.26 - pixel, 0.26 + pixel, back) * (1. - smoothstep(1.91 - pixel, 1.91 + pixel, back)))
            * smoothstep(4., 7., in.guide.z);
        color = mix(color, rgb(0x07518eu), arrow);
        alpha = mix(alpha, 0.98, arrow) * fade * smoothstep(0., 1.8, at);
    } else if (recorded_light() && path_style && (flat.paint.y < 0.5 || in.guide.w < 0.)) {
        let travel = max(0., in.guide.z - flat.paint.x);
        let engaged = in.guide.w > 0.;
        let path = recorded_path(inside, side, distance, travel, in.brakes, engaged, inside_step);
        color = path.rgb;
        // The horizon can change by metres in one report. Soften the
        // far cap without moving it or drawing any of the previous plan.
        // Keep the corners, short manoeuvres and braking legible.
        let tail = smoothstep(0., clamp(0.31 * travel, 0.35, 4.5), remaining);
        let corner_ink = 0.10 + 0.25 * smoothstep(0.55, 0.9, side);
        let taper = smoothstep(0.3, 2.5, travel) * select(1., 1. - in.brakes, engaged);
        alpha = path.a * mix(1., mix(corner_ink, 1., tail), taper);
        if (flat.mode.y > flat.mode.x) {
            // A stationary hatch, distinct from the amber braking gradient.
            let conflict = smoothstep(-0.08, 0.08, min(at - flat.mode.x, flat.mode.y - at));
            let stripe = abs(fract(diagonal / 0.42) - 0.5) * 0.42;
            let ink = 1. - smoothstep(0.055 - blur * 0.5, 0.055 + blur * 0.5, stripe);
            color = mix(color, mix(rgb(0x785b2eu), rgb(0xffdf9bu), ink), conflict);
            alpha = mix(alpha, path.a * (1. + ink * 0.85), conflict);
        }
        // The shade of the street runs on across it, or it would hover.
        color *= mix(1., 0.85 + 0.15 * sun_visibility(in.world, vec3f(0., 1., 0.)), 1. - frame.scenery.w);
        alpha = min(alpha, 0.95) * smoothstep(0., clamp(in.guide.z * 0.2, 0.01, 0.28), distance);
    } else if (in.guide.w > 1.5) {
        alpha *= 1. - smoothstep(0.32, 1., side);
    } else if (in.guide.w != 0.) {
        if (in.guide.w > 0.) {
            let path = forecast_path(across, distance, aa);
            color = path.rgb;
            alpha = path.a;
        } else {
            let edge = abs(across - 0.89);
            let rail = 1. - smoothstep(0.018, 0.066 + aa, edge);
            let halo = 1. - smoothstep(0., 0.42, edge);
            let body = 1. - smoothstep(0.91 - aa, 1.02 + aa, across);
            let lip = 1. - smoothstep(0.99 - aa, 1.09 + aa, across);
            color = mix(color, rgb(0xd5e4efu), 0.65 * halo);
            color = mix(color, rgb(0xf4faffu), rail);
            color = mix(vec3f(0.005, 0.028, 0.12), color, body);
            alpha = mix(0.44, mix(0.32, 0.98, max(rail, 0.5 * halo)), body) * lip;

            let tip = 6. + 10. * max(0., floor((distance - 1.) / 10.));
            let arrow = (1. - smoothstep(0.16 - pixel, 0.16 + pixel, abs(line - tip)))
                * (1. - smoothstep(0.44 - aa, 0.54 + aa, across))
                * smoothstep(0., 1., in.guide.z - flat.paint.x - tip) * min(1., 0.34 / pixel);
            color = mix(color, rgb(0x304c69u), arrow);
            alpha = mix(alpha, 0.97, arrow);
        }
        alpha *= fade * smoothstep(0., clamp(in.guide.z * 0.3, 0.01, 1.8), distance);
    }
    let c = finish(mix(color, air(in.world), haze(in.world)));
    return vec4f(c * alpha, alpha);
}

// Fast rendering's projected road and sky (analysis/road_view.rs), drawn
// as the background while playing; rows run bottom to top.
@group(1) @binding(11) var backdrop_map: texture_2d<f32>;
@group(1) @binding(12) var clamp_sampler: sampler;

struct BackdropOut {
    @builtin(position) clip: vec4f,
    @location(0) uv: vec2f,
}

@vertex
fn vs_backdrop(@builtin(vertex_index) i: u32) -> BackdropOut {
    let uv = vec2f(f32((i << 1u) & 2u), f32(i & 2u));
    return BackdropOut(vec4f(uv * 2.0 - 1.0, 1.0, 1.0), uv);
}

@fragment
fn fs_backdrop(in: BackdropOut) -> @location(0) vec4f {
    return vec4f(finish(textureSampleLevel(backdrop_map, clamp_sampler, in.uv, 0.0).rgb * frame.tint.rgb), 1.0);
}

// Tyre wear (road_wear.rs): multiplied into the road, no fog and no tone
// mapping (three.js MultiplyBlending, toneMapped false). Multiplying sRGB
// values matches multiplying linear ones closely (a power law).
struct WearOut {
    @builtin(position) clip: vec4f,
    @location(0) color: vec3f,
}

@vertex
fn vs_wear(@location(0) position: vec3f, @location(1) color: vec3f) -> WearOut {
    let world = place(position);
    let fade = smoothstep(24.0, 60.0, length(world.xz));
    return WearOut(project(world), mix(color, vec3f(1.0), fade));
}

@fragment
fn fs_wear(in: WearOut) -> @location(0) vec4f {
    var c = in.color;
    if (frame.fog.w > 0.5) {
        c = srgb(c);
    }
    return vec4f(c, 1.0);
}
