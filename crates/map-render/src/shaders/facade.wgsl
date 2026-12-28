// Walls with windows. facade.rs fits their design. Appended to tile.wgsl.
@group(3) @binding(0) var designs: texture_2d<f32>;

struct FacadeOut {
    @builtin(position) clip: vec4f,
    @location(0) rel: vec3f,
    // Metres along the front and up from its base.
    @location(1) at: vec2f,
    @location(2) @interpolate(flat) normal: vec3f,
    // Ground floor, storey, their count, eaves.
    @location(3) @interpolate(flat) floors: vec4f,
    // Margin, bay, their count, front.
    @location(4) @interpolate(flat) bays: vec4f,
    // The wall's colour and a random number.
    @location(5) @interpolate(flat) wall: vec4f,
    // Width, height and sill of a window, and the front's length.
    @location(6) @interpolate(flat) window: vec4f,
    // The shutters' colour. Bits: 1 for shutters, 2 for shops, 4 for arches.
    @location(7) @interpolate(flat) shutter: vec4f,
}

const PALACE = 1.0;
const STUCCO = 2.0;
const MODERN = 3.0;
const PLAIN = 4.0;
const GLAZED = 5.0;
const HALL = 6.0;
const STONE = 7.0;

@vertex
fn vs_facade(@location(0) a: vec4u, @location(1) b: u32) -> FacadeOut {
    var out: FacadeOut;
    out.rel = place(a);
    out.clip = unless_finer(frame.clip * vec4f(out.rel, 1.0), a.z);
    out.at = vec2f(f32(b & 0xffffu), f32(b >> 16u) - 1000.0) * 0.01;
    out.normal = unpack_normal(a.z);
    let row = i32(a.w / 100u);
    let column = i32(a.w % 100u) * 5;
    out.floors = textureLoad(designs, vec2i(column, row), 0);
    out.bays = textureLoad(designs, vec2i(column + 1, row), 0);
    out.wall = textureLoad(designs, vec2i(column + 2, row), 0);
    out.window = textureLoad(designs, vec2i(column + 3, row), 0);
    out.shutter = textureLoad(designs, vec2i(column + 4, row), 0);
    return out;
}

// Thin lines every `period`, gone once a pixel covers much of the pattern.
fn groove(x: f32, period: f32, thick: f32, w: f32) -> f32 {
    let d = abs(fract(x / period + 0.5) - 0.5) * period;
    return (1.0 - smoothstep(thick - w, thick + w, d)) * (1.0 - smoothstep(0.2, 0.5, w / period));
}

struct Look {
    albedo: vec3f,
    normal: vec3f,
    // What the glass mirrors, and how much of it.
    mirror: vec3f,
    shine: f32,
    // Lamps behind it.
    glow: vec3f,
}

fn facade(in: FacadeOut) -> Look {
    let px = max(fwidth(in.at) * 0.7, vec2f(0.002));
    let gx = dpdx(in.at);
    let gy = dpdy(in.at);
    let ray = normalize(in.rel);
    // Toward the viewer, also from within an open building.
    let outward = select(in.normal, -in.normal, dot(in.normal, ray) > 0.0);
    let along = vec3f(in.normal.z, 0.0, -in.normal.x);
    let dir = vec3f(dot(ray, along), ray.y, min(dot(ray, outward), -0.04));
    let front = in.bays.w;
    let h = in.at.y;
    let seed = in.wall.w * 97.0;
    let bits = u32(in.shutter.w + 0.5);
    let hinged = (bits & 1u) != 0u;
    let shops = (bits & 2u) != 0u;
    let arched = (bits & 4u) != 0u;
    let palace = front == PALACE;
    let old = palace || front == STUCCO;
    let glazed = front == GLAZED;
    let column = (in.at.x - in.bays.x) / in.bays.y;
    let bay = floor(column);
    let ground = h < in.floors.x;
    let level = select(floor((h - in.floors.x) / in.floors.y), -1.0, ground);
    let cell = vec2f(bay + seed, level + 3.0);
    let luck = hash(cell);
    let luck2 = hash(cell + 41.7);
    // The opening in this bay, from its bottom centre.
    var size = in.window.xy;
    var sill = in.window.z;
    let real = bay >= 0.0 && bay < in.bays.z && level < in.floors.z && h > 0.0;
    var door = false;
    if (ground) {
        if (shops) {
            size = vec2f(in.bays.y - select(0.4, 0.75, old), in.floors.x - min(1.35, in.floors.x * 0.31));
            sill = min(0.4, in.floors.x * 0.1);
            if (arched) { size = vec2f(in.bays.y - 0.95, in.floors.x - 0.75); sill = 0.05; }
        } else {
            door = in.bays.z > 2.5 && bay == floor(in.wall.w * in.bays.z);
            size.y = min(size.y, in.floors.x * 0.5);
            sill = in.floors.x * 0.3;
            if (door) { size = vec2f(1.1, min(2.35, in.floors.x - 0.4)); sill = 0.05; }
        }
    }
    let q = vec2f((fract(column) - 0.5) * in.bays.y, select(h - in.floors.x - level * in.floors.y, h, ground) - sill);
    let half = size.x * 0.5;

    // Plaster, stains and stone courses.
    let stone = mix(vec3f(0.62, 0.59, 0.53), in.wall.rgb, 0.35);
    let foot = max(px.x, px.y) * 1.4;
    let fine = 1.0 - smoothstep(0.01, 0.05, px.y);
    let at = in.at + seed;
    var c = in.wall.rgb;
    c *= 0.93 + 0.1 * noise(at * 0.31, foot * 0.31) + 0.05 * noise(at * vec2f(2.7, 0.22), foot * 2.7) + fine * 0.07 * (noise(in.at * 38.0, foot * 38.0) - 0.5);
    let edge = min(in.at.x, in.window.w - in.at.x);
    if (front == STONE) {
        let course = floor(h / 0.42);
        let joints = max(groove(h, 0.42, 0.010, px.y), groove(in.at.x + (course % 2.0) * 0.4, 0.8, 0.008, px.x));
        c *= (0.84 + 0.26 * hash(vec2f(floor((in.at.x + (course % 2.0) * 0.4) / 0.8 + 0.5), course)) * fine + 0.13 * (1.0 - fine)) * (1.0 - 0.35 * joints);
    }
    if (old && in.floors.x > 0.0) {
        let top = select(0.9, in.floors.x, palace);
        let base = 1.0 - smoothstep(top - px.y, top + px.y, h);
        var rough = stone * (0.86 + 0.2 * noise(at * vec2f(1.1, 2.0), foot * 2.0) + fine * 0.12 * (noise(in.at * 23.0, foot * 23.0) - 0.5));
        if (palace) {
            let course = floor(h / 0.48);
            rough *= 1.0 - 0.45 * max(groove(h, 0.48, 0.012, px.y), groove(in.at.x + (course % 2.0) * 0.55, 1.1, 0.009, px.x));
        }
        c = mix(c, rough, base);
        if (palace && h > in.floors.x && in.bays.z > 1.0) {
            let wide = 0.36 + 0.2 * (floor(h / 0.42) % 2.0);
            c = mix(c, stone * 1.08 * (1.0 - 0.35 * groove(h, 0.42, 0.012, px.y)), 1.0 - smoothstep(wide - px.x, wide + px.x, edge));
        }
    }
    if (!old && front != STONE && in.bays.z > 0.0) {
        // Cladding panels and floor joints.
        let seams = max(groove(h - in.floors.x, in.floors.y, 0.012, px.y), groove(in.at.x - in.bays.x, in.bays.y, 0.008, px.x));
        c *= 1.0 - 0.3 * seams * step(in.floors.x, h);
    }
    // Rain runs off the ends of the sills. Streets splash the foot.
    if (real && !ground) {
        let run = smoothstep(-1.1, -0.05, q.y) * (1.0 - smoothstep(-0.05, 0.0, q.y)) * (1.0 - smoothstep(half, half + 0.22, abs(q.x)));
        c *= 1.0 - 0.2 * run * noise(vec2f(in.at.x * 9.0, h * 0.6), foot * 9.0);
    }
    c *= 1.0 - 0.16 * (1.0 - smoothstep(0.0, 1.1, h));
    c *= 0.7 + 0.3 * smoothstep(0.0, 1.5, in.floors.w - h);
    var out = Look(c, outward, vec3f(0.0), 0.0, vec3f(0.0));
    if (!real) { return out; }

    var hole = boxed(q, vec2f(-half, 0.0), vec2f(half, size.y), px);
    if (arched && ground) {
        let spring = size.y - half;
        let ring = length(q - vec2f(0.0, spring)) - half;
        if (q.y > spring) { hole = 1.0 - smoothstep(-px.x, px.x, ring); }
        // The stones of the arch.
        let rim = select(abs(q.x) - half, ring, q.y > spring);
        c = mix(c, stone * 1.1, within(rim, 0.0, 0.24, px.x) * step(0.0, q.y));
    }
    if (old && !ground) {
        c = mix(c, stone * 1.12, boxed(q, vec2f(-half - 0.15, -0.12), vec2f(half + 0.15, size.y + 0.17), px));
    }
    if (hinged && (!ground || (!shops && !door))) {
        let leaf = boxed(vec2f(abs(q.x) - half - 0.04, q.y), vec2f(0.0), vec2f(half, size.y), px);
        c = mix(c, in.shutter.rgb * (1.0 - 0.4 * groove(q.y, 0.09, 0.022, px.y)), leaf);
    }
    if (ground && shops && !arched) {
        // The dark fascia that carries a shop's sign.
        c = mix(c, mix(vec3f(0.035, 0.040, 0.043), vec3f(0.18, 0.16, 0.13), step(0.6, luck2)), boxed(q, vec2f(-half, size.y), vec2f(half, size.y + 0.42), px));
    }
    out.albedo = c;
    if (hole < 0.003) { return out; }

    // Trace the view into the recess, to its side or to the glass.
    let deep = select(select(0.24, 0.32, front == MODERN), 0.06, glazed) + select(0.0, 0.3, arched && ground);
    let g = q + dir.xy * (deep / -dir.z);
    var inside: vec3f;
    var facing = outward;
    if (g.y < 0.0) {
        inside = stone;
        facing = vec3f(0.0, 1.0, 0.0);
    } else if (g.y > size.y) {
        inside = in.wall.rgb * 0.62;
        facing = vec3f(0.0, -1.0, 0.0);
    } else if (abs(g.x) > half) {
        inside = in.wall.rgb * 0.85;
        facing = -along * sign(g.x);
    } else if (door) {
        let panel = boxed(vec2f(abs(g.x), g.y), vec2f(0.10, 0.25), vec2f(half - 0.1, size.y - 0.5), px);
        inside = mix(vec3f(0.095, 0.052, 0.030), vec3f(0.060, 0.075, 0.080), step(0.5, in.wall.w)) * (0.75 + 0.4 * panel);
    } else {
        let uv = vec2f(g.x / size.x + 0.5, g.y / size.y);
        let store = ground && shops;
        // Rooms in the photo: x, y, width and height of the first of four.
        var box = vec4f(0.061, 0.050, 0.128, 0.144);
        if (store) { box = vec4f(0.041, 0.786, 0.171, 0.208); } else if (!old) { box = vec4f(0.052, 0.542, 0.150, 0.190); }
        var spot = uv;
        if (luck2 > 0.5) { spot.x = 1.0 - spot.x; }
        let scale = box.zw / size;
        spot = clamp(vec2f(spot.x, 1.0 - spot.y), vec2f(0.02), vec2f(0.98));
        inside = textureSampleGrad(room_map, tiled, box.xy + vec2f(floor(luck * 3.999) * 0.25, 0.0) + spot * box.zw, gx * scale, gy * scale).rgb;
        inside *= select(0.55, 1.05, store);
        var clear = 1.0;
        if (!store && luck2 > 0.62 && front != HALL) {
            // A blind, lowered part of the way.
            let drop = size.y * select(0.25 + 0.6 * luck, 0.04, luck < 0.35);
            let blind = smoothstep(drop - px.y, drop + px.y, g.y);
            inside = mix(inside, vec3f(0.55, 0.53, 0.48) * (1.0 - 0.35 * groove(g.y, 0.07, 0.012, px.y)), blind);
            clear = 1.0 - 0.45 * blind;
        }
        let bar = select(select(0.045, 0.06, old), 0.045, store);
        var sash = 1.0 - boxed(g, vec2f(-half + bar, bar), vec2f(half - bar, size.y - bar), px);
        let split = select(0.0, size.x / 3.0, front == MODERN || front == HALL || store);
        sash = max(sash, 1.0 - smoothstep(bar * 0.6 - px.x, bar * 0.6 + px.x, abs(abs(g.x) - split * 0.5)));
        if (palace && !ground) { sash = max(sash, 1.0 - smoothstep(0.028 - px.y, 0.028 + px.y, abs(g.y - size.y * 0.72))); }
        let paint = select(select(vec3f(0.09, 0.095, 0.10), vec3f(0.72, 0.70, 0.64), old), vec3f(0.050, 0.052, 0.055), store);
        inside = mix(inside, paint, sash);
        clear *= 1.0 - sash;
        // The edge of the opening shades the glass on the sunny side.
        let sun = dot(frame.sun.xyz, outward);
        if (sun > 0.02) {
            let s = g + vec2f(dot(frame.sun.xyz, along), frame.sun.y) * (deep / sun);
            inside *= mix(0.5, 1.0, boxed(s, vec2f(-half, 0.0), vec2f(half, size.y), vec2f(0.015)));
        } else {
            inside *= 0.8;
        }
        // Panes never sit quite flat, so neighbours reflect different clouds.
        let tilt = normalize(outward + along * (luck - 0.5) * 0.05 + vec3f(0.0, (luck2 - 0.5) * 0.035, 0.0));
        let r = reflect(ray, tilt);
        // Below the horizon it mirrors the houses across the street.
        let clouds = sky(r, 2.0);
        out.mirror = mix(vec3f(0.15, 0.155, 0.15) * frame.skylight.rgb, mix(clouds, vec3f(luma(clouds)), 0.35), smoothstep(-0.02, 0.03, r.y));
        out.shine = clear * hole * (select(0.17, 0.34, glazed) + 0.83 * pow(1.0 - clamp(dot(-ray, tilt), 0.0, 1.0), 4.0));
        // In the evening some are at home, and shops keep their lights on.
        let lit_up = frame.sunlight.w * select(step(0.62, hash(cell + 7.3)), 1.0, store);
        out.glow = inside * vec3f(1.75, 1.36, 0.92) * lit_up * hole * (0.6 + 0.8 * luck);
        inside *= 1.0 - out.shine;
    }
    out.normal = normalize(mix(outward, facing, hole));
    out.albedo = mix(c, inside, hole);
    return out;
}

@fragment
fn fs_facade(in: FacadeOut) -> @location(0) vec4f {
    dithered(in.clip);
    let look = facade(in);
    if (in_the_way(in.rel, in.clip.xy) || driven_through(in.rel)) { discard; }
    return finished(lit(look.albedo, look.normal, in.rel, 1.0) + look.mirror * look.shine + look.glow, in.rel);
}
