// Buildings of the 3D map (render/layers/buildings_mesh/map.rs): painted
// plaster, storeys of windows, shops, tiled and gravel roofs. Everything is
// drawn from metres along the wall and fades to its own average before it
// gets finer than a pixel. Materials: 0–4 walls by use, 5 trim, 7 tiles,
// 8 gable, 9 deck, 10 light on the pavement, 11 an apartment wall with
// balconies, 6 homes and 12 flats without shutters. Recorded light gets the finer finish of the second half.

const MAP_TILES: u32 = 7u;
const MAP_GABLE: u32 = 8u;
const MAP_DECK: u32 = 9u;
const MAP_SPILL: u32 = 10u;
const MAP_BALCONIES: u32 = 11u;
const WARM: vec3f = vec3f(1.0, 0.61, 0.29);

// Facade coordinates of the map's own materials; walls keep theirs.
fn map_facade(v: BuildingIn, facade: vec2f) -> vec2f {
    let kind = (v.id >> 20u) & 15u;
    if (kind == MAP_TILES) {
        // Metres along the eaves and up the slope.
        let eaves = normalize(vec2f(-v.normal.y, v.normal.x) + vec2f(1e-5, 0.0));
        return vec2f(dot(v.position.xy, eaves), v.colour.a * f32(v.id >> 24u) * 0.1);
    }
    if (kind == MAP_GABLE || kind == MAP_SPILL) {
        return vec2f(v.normal.w, v.colour.a) * vec2f(v.wall) * 0.01;
    }
    return facade;
}

fn hash2(a: f32, b: f32, seed: f32) -> f32 {
    return cloud_hash(vec2f(a * 3.7 + seed * 91.3, b * 5.9 + seed * 47.1 + 0.37));
}

// 1 between lo and hi.
fn span(x: f32, lo: f32, hi: f32, aa: f32) -> f32 {
    return smoothstep(lo - aa, lo + aa, x) * (1.0 - smoothstep(hi - aa, hi + aa, x));
}

fn boxed(p: vec2f, lo: vec2f, hi: vec2f, aa: vec2f) -> f32 {
    return span(p.x, lo.x, hi.x, aa.x) * span(p.y, lo.y, hi.y, aa.y);
}

// 0 day to 1 night, by the recorded sun or the car's display.
fn night() -> f32 {
    return select(select(0.0, 1.0, frame.zenith.w == 1.0), frame.scenery.w, recorded_light());
}

fn shuttered(material: u32) -> bool {
    return (material & 15u) < 3u;
}

fn wall_kind(material: u32) -> u32 {
    let kind = material & 15u;
    return select(select(kind, 1u, kind == 6u), 2u, kind >= MAP_BALCONIES);
}

// Two neighbouring windows often share a room. Few homes are lit, each
// with its own lamp. Constant over time.
fn map_room(bay: vec2f, seed: f32, business: bool) -> vec3f {
    let share = mix(0.18, 0.40, cloud_hash(vec2f(seed * 57.0, 3.0)));
    let flat_lit = step(hash2(floor(bay.x * 0.5), bay.y, seed), share * 0.7);
    let room_lit = step(hash2(bay.x, bay.y, seed + 0.31), share * 0.45);
    let tone = hash2(bay.x, bay.y, seed + 0.57);
    let level = hash2(bay.x, bay.y, seed + 0.83);
    var lamp = mix(vec3f(1.0, 0.50, 0.19), vec3f(1.0, 0.77, 0.50), tone);
    lamp = select(lamp, vec3f(0.80, 0.88, 0.95), business && tone > 0.4);
    return lamp * (0.24 + 0.60 * level * level) * max(flat_lit, room_lit);
}

fn map_glass(input: BuildingOut, level: f32, tone: f32) -> vec3f {
    let view = normalize(frame.camera.xyz - input.world);
    let grazing = 1.0 - abs(dot(view, normalize(input.normal)));
    if (recorded_light()) {
        return mix(vec3f(0.06, 0.065, 0.07), vec3f(0.24, 0.27, 0.30), clamp(0.35 * level + 0.7 * grazing * grazing, 0.0, 1.0)) * (0.7 + 0.5 * tone);
    }
    let sky = mix(vec3f(0.13, 0.17, 0.21), vec3f(0.34, 0.44, 0.54), clamp(0.55 * level + 0.7 * grazing * grazing, 0.0, 1.0));
    return sky * (0.62 + 0.5 * tone);
}

// The centre of a shopfront in the bottom atlas row. Keep the mip tied
// to the pane's screen size, including the two panes either side of a mullion.
fn shop_interior(uv: vec2f, pane: f32, unit: f32, seed: f32, texels: f32) -> vec3f {
    let cell = floor(hash2(pane, unit, seed) * 4.0);
    let at = clamp(uv, vec2f(0.0), vec2f(1.0));
    let st = vec2f((cell + 0.17 + 0.66 * at.x) * 0.25, 0.985 - 0.19 * at.y);
    return textureSampleLevel(facades, ortho_sampler, st, clamp(log2(texels), 0.0, 4.0)).rgb * 0.75;
}

// Ground floor of a shop wall: piers, glazing, a sign band.
fn map_shop(input: BuildingOut, wall: vec3f, x: f32, h: f32, storey: f32, aa: vec2f, seed: f32) -> vec3f {
    let count = max(1.0, round(input.size.x / 3.6));
    let pitch = input.size.x / count;
    let bay = floor(x / pitch);
    let at = x - bay * pitch;
    let top = min(storey - 0.75, 2.75);
    let unit = floor(bay / 2.0);
    let glazed = boxed(vec2f(at, h), vec2f(0.22, 0.38), vec2f(pitch - 0.22, top), aa);
    let bars = max(1.0 - smoothstep(0.03, 0.03 + aa.x, abs(at - pitch * 0.5)), 1.0 - smoothstep(0.03, 0.03 + aa.y, abs(h - top + 0.5)));
    let sign_hue = hash2(unit, 1.0, seed);
    let accent = mix(mix(vec3f(0.10, 0.13, 0.15), vec3f(0.30, 0.09, 0.07), step(0.55, sign_hue)), vec3f(0.08, 0.18, 0.15), step(0.8, sign_hue));
    let stone = wall * 0.72;
    var colour = mix(stone, accent, span(h, top + 0.12, top + 0.58, aa.y));
    var glass = map_glass(input, h / top, hash2(bay, 2.0, seed));
    // Full daytime map. Only the view through the existing glass changes.
    let seen = 1.0 - smoothstep(0.045, 0.18, max(aa.x, aa.y));
    if (seen > 0.0 && glazed > 0.0 && top > 0.4 && night() == 0.0 && textureDimensions(facades).x > 1u) {
        let s = sight_of(input);
        let pane = 2.0 * at / pitch;
        let size = vec2f(pitch * 0.5, top - 0.38);
        let uv = vec2f(fract(pane), (h - 0.38) / size.y) - s.eye * 0.16 / size;
        let texels = max(aa.x * 200.0 / size.x, aa.y * 250.0 / size.y);
        let goods = shop_interior(uv, floor(pane), bay, seed, texels);
        let facing = saturate(dot(s.normal, s.view));
        glass = mix(glass, goods, seen * (0.40 + 0.43 * facing));
    }
    colour = mix(colour, mix(glass, vec3f(0.09), 0.8 * bars), glazed);
    // Most windows stay dimly lit after closing.
    let on = step(hash2(unit, 5.0, seed), 0.7);
    let lamp = mix(WARM, vec3f(0.95, 0.88, 0.76), hash2(unit, 7.0, seed));
    lamplight = lamp * night() * on * (0.20 + 0.30 * h / top) * glazed * (1.0 - 0.8 * bars);
    return colour;
}

fn map_industrial(input: BuildingOut, wall: vec3f, x: f32, h: f32, aa: vec2f, blur: vec2f) -> vec3f {
    let ribs = 1.0 - smoothstep(0.10, 0.30, blur.x);
    var colour = wall * (1.0 + 0.10 * ribs * sin(x * 20.94));
    let size = input.size;
    let count = max(1.0, round(size.x / 6.0));
    let pitch = size.x / count;
    let bay = floor(x / pitch);
    let at = x - bay * pitch;
    let seed = input.style;
    let near = 1.0 - smoothstep(0.10, 0.42, blur.x / pitch);
    let glass = map_glass(input, h / size.y, hash2(bay, 0.0, seed));
    let high = span(h, size.y - 1.75, size.y - 0.8, aa.y) * span(at, 0.35, pitch - 0.35, aa.x);
    colour = mix(colour, glass, high * select(0.0, 1.0, size.y > 4.0) * near);
    // Offices behind parts of the front.
    let low = span(h, 1.0, 2.3, aa.y) * span(at, 0.5, pitch - 0.5, aa.x) * step(hash2(floor(bay * 0.34), 3.0, seed), 0.6);
    colour = mix(colour, glass, low * near);
    // Loading doors in some of the bays.
    if (size.y > 4.4 && hash2(bay, 9.0, seed) < 0.22) {
        let slats = 1.0 - 0.10 * step(0.5, fract(h / 0.45)) * (1.0 - smoothstep(0.1, 0.25, blur.y));
        colour = mix(colour, vec3f(0.36, 0.39, 0.41) * slats, boxed(vec2f(at, h), vec2f(pitch * 0.5 - 1.7, 0.0), vec2f(pitch * 0.5 + 1.7, 3.4), aa) * near);
    }
    lamplight = vec3f(0.75, 0.83, 0.88) * night() * high * near * 0.22 * step(hash2(floor(bay * 0.34), 4.0, seed), 0.2);
    return colour;
}

fn map_wall(input: BuildingOut, blur: vec2f) -> vec3f {
    let size = input.size;
    let x = abs(input.facade.x);
    let h = input.facade.y;
    let kind = wall_kind(input.material);
    let bits = input.material >> 4u;
    let floors = max(1.0, f32(bits & 63u));
    let under_gable = (bits & 64u) != 0u;
    let shop = (bits & 128u) != 0u;
    let seed = fract(input.style + size.x * 0.173);
    let aa = max(blur * 0.6, vec2f(0.006));
    let edge = size.y - h;

    // Paler with height, darker where the ground and the eaves shade it.
    let plaster = mix(input.colour, vec3f(0.46, 0.41, 0.35), 0.20);
    var wall = plaster * mix(0.76, 1.01, smoothstep(0.0, max(6.0, size.y), h));
    wall *= mix(0.74, 1.0, smoothstep(0.0, 1.5, h)) * mix(0.62, 1.0, smoothstep(0.0, 0.30, h));
    if (!under_gable) {
        wall *= mix(0.58, 1.0, smoothstep(0.05, 0.85, edge));
    }
    wall *= 1.0 + 0.10 * (cloud_noise(vec2f(x * 0.7 + seed * 40.0, h * 0.35)) - 0.5);
    if (kind == 4u) {
        return map_industrial(input, wall, x, h, aa, blur);
    }
    let business = kind == 3u;
    let storey = size.y / floors;
    let level = min(floor(h / storey), floors - 1.0);
    let y = h - level * storey;
    // A stone plinth and, on blocks, a moulding at each floor.
    let luma = dot(wall, vec3f(0.2126, 0.7152, 0.0722));
    wall = mix(wall, vec3f(luma) * vec3f(0.70, 0.67, 0.63), 1.0 - smoothstep(0.45 - aa.y, 0.45 + aa.y, h));
    if (floors >= 3.0 || kind == 2u) {
        let fine = 1.0 - smoothstep(0.08, 0.35, blur.y);
        let above = select(1.0, 0.0, level < 0.5);
        wall *= 1.0 + fine * above * (0.13 * span(y, 0.0, 0.13, aa.y) - 0.16 * span(y, -0.10, 0.0, aa.y));
    }
    if (tile.params.y == 0.0 || size.x < 1.9 || size.y < 2.2) {
        return wall;
    }
    if (shop && level < 0.5) {
        let plain = mix(wall * 0.72, vec3f(0.17, 0.21, 0.25), 0.55);
        let seen = 1.0 - smoothstep(0.25, 0.9, max(blur.x, blur.y));
        let front = map_shop(input, wall, x, h, storey, aa, seed);
        lamplight = mix(WARM * night() * 0.12, lamplight, seen);
        return mix(plain, front, seen);
    }

    let spacing = select(2.7 + 0.9 * input.style, 1.9, business);
    let count = max(1.0, round(size.x / spacing));
    let pitch = size.x / count;
    let bay = vec2f(min(floor(x / pitch), count - 1.0), level);
    let p = vec2f(x - (bay.x + 0.5) * pitch, y);
    let pick = hash2(bay.x, bay.y, seed);
    let door = !business && level < 0.5 && input.facade.x < 0.0 && count >= 2.0 && bay.x == floor(count * 0.5);
    // Homes leave some bays blank; French windows on some upper floors.
    let blank = !business && !door && count > 2.0 && pick > 0.91;
    let tall = kind == 2u && level > 0.5 && fract(input.style * 7.3) > 0.45;
    // The same recessed bays as the photo view, sized to each mapped
    // wall. Leave the shop, entrance and plain industrial bays alone.
    if (textureDimensions(facades).x > 1u && !business && !door && !blank && pitch >= 2.1 && storey >= 2.45) {
        let row = select(select(0., 1., input.style < 0.29), 2., floors > 3. || kind == 2u);
        let uv = vec2f(p.x / pitch + 0.5, y / storey);
        let pixel = blur / vec2f(pitch, storey);
        let light = map_room(bay, seed, false) * night();
        let detail = 1. - smoothstep(0.09, 0.30, max(pixel.x, pixel.y));
        let finish = facade_bay(input, wall, uv, row, furnishings(bay, seed, pick), pixel, light * detail);
        return mix(wall * 0.87, finish, detail);
    }
    var half_width = min(0.5 + 0.16 * fract(input.style * 5.1), pitch * 0.30);
    var foot = 0.31 * storey;
    if (business) {
        half_width = pitch * 0.44;
        foot = 0.27 * storey;
    }
    if (tall || door) {
        foot = 0.10;
    }
    var head = min(0.80 * storey, 2.5);
    if (door) {
        half_width = 0.55;
        head = 2.15;
    }
    let lo = vec2f(-half_width, foot);
    let hi = vec2f(half_width, head);
    let present = select(1.0, 0.0, blank);
    let opening = boxed(p, lo, hi, aa) * present;
    let up = (y - foot) / max(head - foot, 0.1);

    // Reveal, frame, mullion, and a roller blind part of the way down.
    var pane = map_glass(input, up, pick);
    let blind_draw = hash2(bay.x, bay.y, seed + 0.43);
    let blind = max(0.0, blind_draw - 0.52) * 2.0;
    let slats = 1.0 - 0.14 * step(0.5, fract(y / 0.09)) * (1.0 - smoothstep(0.02, 0.045, blur.y));
    let covered = smoothstep(1.0 - blind - aa.y, 1.0 - blind + aa.y, up) * select(1.0, 0.0, door || blind == 0.0);
    pane = mix(pane, mix(input.colour, vec3f(0.62, 0.61, 0.58), 0.6) * 0.72 * slats, covered);
    let bars = 1.0 - boxed(vec2f(abs(p.x), y), vec2f(0.03, foot + 0.07), vec2f(half_width - 0.07, head - 0.07), aa);
    let frame_colour = select(select(vec3f(0.70, 0.69, 0.66), vec3f(0.20, 0.15, 0.11), fract(input.style * 11.7) > 0.68), vec3f(0.17, 0.18, 0.19), business);
    pane = mix(pane, frame_colour, bars);
    if (door) {
        pane = mix(vec3f(0.16, 0.095, 0.06), vec3f(0.12, 0.15, 0.15), step(0.5, input.style)) * (1.0 - 0.3 * bars);
    }
    let reveal = smoothstep(0.0, 0.22, head - y) * mix(0.72, 1.0, smoothstep(0.0, 0.12, p.x + half_width));
    pane *= mix(0.42, 1.0, reveal);

    // Painted surround, sill with its shadow, shutters on low houses.
    var finish_near = wall;
    if (!business) {
        let trim = boxed(p, lo - vec2f(0.13, 0.0), hi + vec2f(0.13, 0.13), aa) * present;
        finish_near = mix(finish_near, mix(wall, vec3f(luma) * 1.14, 0.75), trim * step(0.4, fract(input.style * 3.3)));
        if (shuttered(input.material) && floors <= 4.0 && fract(input.style * 13.1) < 0.6 && !door) {
            let across = abs(p.x) - half_width;
            let leaf = boxed(vec2f(across, y), vec2f(0.03, foot), vec2f(0.03 + half_width * 0.92, head), aa) * present;
            let hue = fract(input.style * 17.9);
            var wood = mix(vec3f(0.075, 0.135, 0.095), vec3f(0.17, 0.085, 0.045), step(0.42, hue));
            wood = mix(wood, vec3f(0.20, 0.24, 0.27), step(0.78, hue));
            let louvre = 1.0 - 0.25 * step(0.5, fract(y / 0.11)) * (1.0 - smoothstep(0.02, 0.05, blur.y));
            finish_near = mix(finish_near, wood * louvre, leaf);
        }
    }
    if (!door && !tall) {
        finish_near *= 1.0 + present * (0.16 * boxed(p, vec2f(lo.x - 0.1, foot - 0.09), vec2f(hi.x + 0.1, foot), aa)
            - 0.24 * boxed(p, vec2f(lo.x - 0.1, foot - 0.24), vec2f(hi.x + 0.1, foot - 0.09), aa));
    }
    finish_near = mix(finish_near, pane, opening);

    // The same wall from far away, as its average.
    let cover = 2.0 * half_width * (head - foot) / (pitch * storey) * select(0.9, 1.0, business);
    let mean = mix(wall, map_glass(input, 0.6, 0.5) * 0.85, cover * 0.8);
    let seen = 1.0 - smoothstep(0.10, 0.40, max(blur.x / pitch, blur.y / storey));
    let dark = night();
    if (dark > 0.0) {
        // A lamp low in the room: brightest around the middle, less at curtains.
        let glow = (0.55 + 0.45 * smoothstep(0.0, 0.7, up)) * mix(0.55, 1.0, smoothstep(0.0, 0.3, half_width - abs(p.x)));
        var lit = map_room(bay, seed, business) * opening * (1.0 - 0.85 * bars) * (1.0 - 0.72 * covered) * glow;
        if (door) {
            lit = vec3f(0.0);
        }
        // A porch lamp over some of the entrances.
        if (input.facade.x < 0.0 && level < 0.5 && !business && fract(input.style * 23.0) < 0.5 && count >= 2.0) {
            let porch = vec2f(x - (floor(count * 0.5) + 0.5) * pitch, h - 2.45);
            lit += input.colour * WARM * 0.42 * exp2(-1.3 * dot(porch, porch));
        }
        let average = WARM * 0.09 * cover;
        lamplight = mix(average, lit, seen) * dark;
    }
    return mix(mean, finish_near, seen);
}

fn map_tiles(input: BuildingOut, blur: vec2f) -> vec3f {
    let s = input.facade.y;
    let slope = f32(input.material >> 4u) * 0.1;
    // The tone curve's toe deepens dark reds: start greyer.
    let colour = mix(vec3f(dot(input.colour, vec3f(0.2126, 0.7152, 0.0722))), input.colour, 0.78);
    let worn = cloud_noise(input.facade * vec2f(0.55, 0.9) + input.style * 60.0) - 0.5;
    var roof = colour * (0.94 + 0.12 * s / max(slope, 0.5) + 0.16 * worn);
    if (recorded_light()) {
        // Lichen in patches, and what the rain washes down the slope.
        let runs = cloud_noise(vec2f(input.facade.x * 2.4, s * 0.25) + input.style * 30.0) - 0.5;
        roof = mix(roof, vec3f(0.17, 0.16, 0.13), 0.55 * smoothstep(0.05, 0.42, worn + 0.4 * runs)) * (1.0 + 0.22 * runs);
    }
    // Courses, then single tiles, each gone before it aliases.
    let course = s / 0.36;
    let rows = 1.0 - smoothstep(0.09, 0.26, blur.y);
    let row = fract(course);
    // Sunlit bevel on each clay/slate course lip and shaded overlap underneath.
    let overlap = 0.14 * row - 0.05 - 0.26 * (1.0 - smoothstep(0.0, 0.20, row)) + 0.04;
    roof *= 1.0 + rows * overlap;
    let columns = 1.0 - smoothstep(0.05, 0.16, max(blur.x, blur.y));
    let column = input.facade.x / 0.26 + 0.5 * floor(course);
    let barrel = sin(column * 6.2832);
    roof *= 1.0 + columns * (select(0.10, 0.28, recorded_light()) * (hash2(floor(column), floor(course), input.style) - 0.5) + 0.12 * barrel);
    // Ridge tiles and a dark line under them, the gutter's shade.
    let aa = max(blur.y * 0.6, 0.01);
    let top = slope - s;
    roof *= 1.0 + 0.18 * (1.0 - smoothstep(0.17 - aa, 0.17 + aa, top)) - 0.26 * span(top, 0.17, 0.27, aa) * rows;
    return roof * mix(0.70, 1.02, smoothstep(0.02, 0.18 + aa, s));
}

fn map_gable(input: BuildingOut, blur: vec2f) -> vec3f {
    let rise = input.size.y;
    let p = input.facade;
    // Down to the sloping edge above.
    let edge = (rise - p.y) - abs(p.x) * rise / max(input.size.x, 0.1);
    var wall = select(input.colour, natural(input.colour), recorded_light()) * mix(0.62, 1.03, smoothstep(0.05, 0.75, edge));
    if (rise > 1.7 && tile.params.y > 0.0) {
        let aa = max(blur * 0.6, vec2f(0.006));
        let seen = 1.0 - smoothstep(0.12, 0.45, max(blur.x, blur.y));
        let window = boxed(p, vec2f(-0.38, 0.25), vec2f(0.38, min(1.15, rise * 0.5)), aa) * seen;
        let bar = 1.0 - smoothstep(0.03, 0.03 + aa.x, abs(p.x));
        wall = mix(wall, mix(map_glass(input, p.y, input.style), vec3f(0.5), bar), window);
        lamplight = map_room(vec2f(1.0, 77.0), input.style, false) * window * (1.0 - bar) * night();
    }
    return wall;
}

fn map_building(input: BuildingOut, n: vec3f, blur: vec2f) -> vec3f {
    let kind = input.material & 15u;
    let dark = night();
    var colour: vec3f;
    if (kind == MAP_TILES) {
        colour = map_tiles(input, blur);
    } else if (kind == MAP_GABLE) {
        colour = map_gable(input, blur);
    } else if (kind == MAP_DECK) {
        let stones = (grain(input.facade * 5.0) - 0.5) * (1.0 - smoothstep(0.05, 0.2, max(blur.x, blur.y)));
        colour = input.colour * (0.86 + 0.24 * cloud_noise(input.facade * 0.35) + 0.30 * stones);
    } else if (kind == 5u) {
        colour = input.colour * select(0.6, 1.0, n.y > -0.5);
        if (recorded_light()) {
            colour = natural(colour);
        }
        // Railing faces alone have dimensions. Slabs and trim stay solid.
        if (input.size.y > 0.1 && abs(n.y) < 0.5 && (recorded_light() || (tile.params.y > 0.0 && dark == 0.0))) {
            colour = balustrade(input, blur);
        }
    } else if (recorded_light()) {
        colour = street_wall(input, blur);
    } else {
        colour = map_wall(input, blur);
    }
    // Moonlight and the town's own glow keep the outlines off the sky.
    lamplight += colour * select(0.0, dark, recorded_light()) * mix(vec3f(0.035, 0.036, 0.042), vec3f(0.085, 0.105, 0.145), max(n.y, 0.0));
    return colour;
}

// What a shop window throws on the pavement.
fn map_spill(input: BuildingOut) -> vec3f {
    let along = input.facade.x;
    let out = input.facade.y;
    let ends = smoothstep(0.0, 1.6, along) * smoothstep(0.0, 1.6, input.size.x - along);
    let fall = 1.0 - smoothstep(0.0, input.size.y, out);
    return WARM * night() * 0.10 * ends * fall * fall;
}

// Recorded light from here on: sunlit European walls with regional character.

// Keep regional limestone, ochre, terracotta and alpine render luminous and warm.
fn natural(colour: vec3f) -> vec3f {
    let grey = dot(colour, vec3f(0.2126, 0.7152, 0.0722)) * vec3f(1.01, 1.0, 0.98);
    return mix(grey, colour, 0.64) * 0.74;
}

// Ornate European masonry & shuttered palazzo atlas (4 bays × 4 storeys, ground
// floor shops in the bottom quarter). Tinted by the building's regional wall
// palette so it fits Lugano, Zurich, Milan, Paris, Vienna and across Europe.
fn palazzo_facade(input: BuildingOut, wall: vec3f, x: f32, h: f32, floors: f32, storey: f32, shop: bool, blur: vec2f, s: Sight, seed: f32) -> vec3f {
    let size = input.size;
    let bays = max(2.0, round(size.x / 3.15));
    let pitch = size.x / bays;
    let bay_x = x / pitch;
    let bay_col = min(floor(bay_x), bays - 1.0);
    let level = min(floor(h / storey), floors - 1.0);
    let shift = floor(input.style * 4.0);
    let u = fract((bay_x + shift) * 0.25);
    // Bottom quarter (v: 0.75..1.0) holds storefronts; upper three quarters
    // (v: 0.0..0.75) hold three upper storeys with shutters and balconies.
    var v: f32;
    let upper = h / storey;
    if (shop) {
        if (upper < 1.0) {
            v = 1.0 - 0.25 * upper;
        } else {
            v = 0.75 * (1.0 - fract((upper - 1.0) / 3.0));
        }
    } else {
        v = 0.75 * (1.0 - fract(upper / 3.0));
    }
    let pixel = vec2f(blur.x / (pitch * 4.0), blur.y / (storey * 4.0));
    let half_px = clamp(pixel * 0.5, vec2f(0.0015), vec2f(0.06));
    let st = clamp(vec2f(u, v), half_px, 1.0 - half_px);
    let lod = clamp(log2(1024.0 * max(pixel.x, pixel.y)), 0.0, 6.0);
    let sample = textureSampleLevel(palazzo, ortho_sampler, st, lod).rgb;

    // Tint the ivory/ochre stucco toward the building's regional/OSM wall colour
    // while preserving green shutters, dark glazing, ironwork and awnings.
    let val = dot(sample, vec3f(0.2126, 0.7152, 0.0722));
    let sat = max(sample.r, max(sample.g, sample.b)) - min(sample.r, min(sample.g, sample.b));
    let warm_stucco = smoothstep(0.28, 0.62, val) * (1.0 - smoothstep(0.18, 0.36, sat));
    let wall_luma = max(dot(wall, vec3f(0.2126, 0.7152, 0.0722)), 0.08);
    let regional = wall * (val / max(0.58, wall_luma * 0.4 + 0.42));
    var colour = mix(sample * 0.92, mix(sample, regional, 0.68), warm_stucco);

    // Subtle per-storey stone cornice shadow & ground contact ambient occlusion.
    let y_in_floor = fract(upper);
    let cornice = 1.0 - smoothstep(0.02, 0.16, blur.y / storey);
    colour *= 1.0 - 0.14 * cornice * (1.0 - smoothstep(0.0, 0.07, y_in_floor));
    colour *= mix(0.62, 1.0, smoothstep(0.0, 2.2, h));

    // Glass Fresnel reflection by day, warm interior glow at night.
    let dark_glass = (1.0 - smoothstep(0.04, 0.22, val)) * (1.0 - smoothstep(0.05, 0.16, sat));
    let seen = 1.0 - smoothstep(0.24, 0.55, max(blur.x / pitch, blur.y / storey));
    let mirror = mirrored(s, size.y - h, vec2f(0.0));
    let day_glass = mirror.rgb * mirror.a * dark_glass * 0.55 * (1.0 - frame.scenery.w);
    let room = map_room(vec2f(bay_col, level), seed, false) * night() * dark_glass * seen;
    lamplight = day_glass * seen + mix(WARM * 0.03 * night(), room * 1.4, seen);
    let far_mean = mix(wall, vec3f(0.13, 0.135, 0.14), 0.30 + 0.16 * storey_band(h - level * storey, storey, blur.y));
    return mix(far_mean, colour, seen);
}

// How the eye and the sun meet a wall: the shift along it, metres right and
// up, for every metre of depth.
struct Sight {
    view: vec3f,
    normal: vec3f,
    tangent: vec3f,
    eye: vec2f,
    sun: vec2f,
    sunny: f32, // 0 where the wall faces away from it
}

fn sight_of(input: BuildingOut) -> Sight {
    var s: Sight;
    s.normal = normalize(input.normal);
    s.tangent = cross(vec3f(0.0, 1.0, 0.0), s.normal);
    s.view = normalize(frame.camera.xyz - input.world);
    s.eye = vec2f(dot(s.view, s.tangent), s.view.y) / max(dot(s.view, s.normal), 0.2);
    let toward = dot(frame.to_sun.xyz, s.normal);
    s.sun = vec2f(dot(frame.to_sun.xyz, s.tangent), frame.to_sun.y) / max(toward, 0.2);
    s.sunny = smoothstep(0.0, 0.2, toward) * (1.0 - frame.scenery.w);
    return s;
}

// What a pane mirrors, and how much of it: the sky above houses as tall as
// this one across a 22 m street, else their walls. `above` is the wall left
// over the pane, `tilt` how far the pane hangs out of true.
fn mirrored(s: Sight, above: f32, tilt: vec2f) -> vec4f {
    let n = normalize(s.normal + s.tangent * tilt.x + vec3f(0.0, tilt.y, 0.0));
    let ray = reflect(-s.view, n);
    let roofs = clamp(above / 22.0, 0.04, 1.0);
    let open = smoothstep(roofs - 0.18, roofs + 0.18, ray.y / max(length(ray.xz), 0.05));
    let street = 0.42 * (0.5 * (frame.ground.rgb + frame.sky.rgb) + 0.7 * frame.sky.w * sky_average());
    return vec4f(mix(street, heavens(ray), open), 0.17 + 0.70 * schlick(max(dot(n, s.view), 0.0)));
}

// A thin line of half width `w`. Below a pixel it pales instead of widening.
fn thin(d: f32, w: f32, aa: f32) -> f32 {
    return (1.0 - smoothstep(w - aa, w + aa, d)) * min(1.0, w / aa);
}

// Shade under something that stands out from the wall, `d` metres below it.
fn ledge_shade(d: f32, out: f32, s: Sight, aa: f32) -> f32 {
    let reach = out * clamp(s.sun.y, 0.6, 3.0);
    return step(0.0, d) * (1.0 - smoothstep(reach - aa, reach + aa, d)) * mix(0.16, 0.42, s.sunny);
}

// A row can still be legible after the individual windows merge, especially
// looking along a street. Keep just its first harmonic until even the floor
// pitch approaches two pixels. Average brightness stays unchanged.
fn storey_band(y: f32, storey: f32, blur: f32) -> f32 {
    let resolved = 1.0 - smoothstep(0.24, 0.5, blur / storey);
    return resolved * cos(2.0 * PI * (y / storey - 0.54));
}

fn street_wall(input: BuildingOut, blur: vec2f) -> vec3f {
    let size = input.size;
    let x = abs(input.facade.x);
    let h = input.facade.y;
    let kind = wall_kind(input.material);
    let bits = input.material >> 4u;
    let floors = max(1.0, f32(bits & 63u));
    let under_gable = (bits & 64u) != 0u;
    let shop = (bits & 128u) != 0u;
    let style = input.style;
    let seed = fract(style + size.x * 0.173);
    let aa = max(blur * 0.6, vec2f(0.006));
    let above = size.y - h;
    let business = kind == 3u;
    // Dressed stone and casements, or plain walls with wide windows.
    let classic = !business && kind != 4u && hash2(style, 0.43, 0.87) < 0.58;

    // Uneven plaster, dirt washed down it and splashed up from the street.
    // From afar only the windows show.
    let fine = max(blur.x, blur.y) < 0.5;
    var patches = 0.0;
    if (fine) { patches = (cloud_noise(vec2f(x * 0.45 + seed * 40.0, h * 0.30)) - 0.5) * (1.0 - smoothstep(0.30, 0.50, max(blur.x, blur.y))); }
    var runs = 0.0;
    if (blur.x < 0.20) { runs = (cloud_noise(vec2f(x * 4.3 + seed * 70.0, h * 0.22)) - 0.5) * (1.0 - smoothstep(0.06, 0.20, blur.x)); }
    let lime = mix(vec3f(0.70, 0.77, 0.83), vec3f(1.02, 0.96, 0.89), hash2(style, 0.13, 0.41));
    var wall = natural(input.colour) * lime * (1.0 + 0.14 * patches + 0.12 * runs);
    wall *= mix(vec3f(0.78, 0.75, 0.70), vec3f(1.0), smoothstep(0.0, 1.3 + patches, h + 0.5 * runs));
    // Less sky reaches the bottom of a street, the foot of a wall and the eaves.
    var open = mix(0.80, 1.0, smoothstep(0.0, 9.0, h)) * mix(0.66, 1.0, smoothstep(0.0, 0.8, h));
    if (!under_gable) {
        open *= mix(0.64, 1.0, smoothstep(0.0, 0.9, above));
    }
    if (kind == 4u) {
        return map_industrial(input, wall * open, x, h, aa, blur);
    }

    let s = sight_of(input);
    let luma = dot(wall, vec3f(0.2126, 0.7152, 0.0722));
    let stone = luma * vec3f(0.95, 0.89, 0.78);
    let storey = size.y / floors;
    let level = min(floor(h / storey), floors - 1.0);
    let y = h - level * storey;
    let lines = 1.0 - smoothstep(0.08, 0.35, blur.y);
    if (fine && classic && floors >= 3.0) {
        // A course over the ground floor or every floor, and a cornice.
        let every = fract(style * 3.9) < 0.35;
        let below = level < 0.5 || (every && level + 1.5 < floors);
        let course = level > 0.5 && (level < 1.5 || every);
        wall = mix(wall, stone * 1.12, select(0.0, lines, course) * span(y, -1.0, 0.16, aa.y));
        wall *= 1.0 - select(0.0, lines, below) * ledge_shade(storey - y, 0.07, s, aa.y);
        if (!under_gable) {
            wall = mix(wall, stone * 1.12, lines * (1.0 - smoothstep(0.34 - aa.y, 0.34 + aa.y, above)));
            wall *= 1.0 - lines * ledge_shade(above - 0.34, 0.20, s, aa.y);
        }
        // Coursed sandstone below.
        if (floors >= 4.0 && level < 0.5 && fract(style * 9.7) < 0.5) {
            let bed = abs(fract(h / 0.44) - 0.5) * 0.44;
            wall = stone * (1.0 - 0.34 * thin(0.22 - bed, 0.018, aa.y));
        }
    }
    let plinth = 0.42 + 0.4 * fract(style * 6.1);
    let block = abs(fract(x / 1.3) - 0.5) * 1.3;
    let footing = vec3f(0.235, 0.225, 0.205) * (1.0 + 0.5 * patches + 0.3 * runs - 0.3 * thin(0.65 - block, 0.008, aa.x));
    wall = mix(footing * (1.0 + 0.35 * thin(plinth - h, 0.03, aa.y)), wall, smoothstep(plinth - aa.y, plinth + aa.y, h));
    if (tile.params.y == 0.0 || size.x < 1.9 || size.y < 2.2) {
        return wall * open;
    }
    // Classic multi-storey European urban facades: full photographed palazzo
    // stucco, shutters, balconies, carved stone trim and ground-floor shops.
    if (textureDimensions(palazzo).x > 1u && classic && shuttered(input.material) && !business
        && floors >= 2.0 && size.x >= 4.2 && size.y >= 5.5 && hash2(style, 0.61, 0.29) < 0.72) {
        return palazzo_facade(input, wall, x, h, floors, storey, shop, blur, s, seed) * open;
    }
    if (shop && level < 0.5) {
        return street_shop(input, wall, x, storey, aa, blur, s, seed) * open;
    }

    // Offices have bands of windows, or single wide ones.
    let band = fract(style * 9.1) < 0.55;
    let spacing = select(select(3.0 + style, 2.6 + 0.7 * style, classic), select(2.7, 1.9, band), business);
    let count = max(1.0, round(size.x / spacing));
    let pitch = size.x / count;
    let bay = vec2f(min(floor(x / pitch), count - 1.0), level);
    let middle = (bay.x + 0.5) * pitch;
    let p = vec2f(x - middle, y);
    let pick = hash2(bay.x, bay.y, seed);
    // The same span as `Builder::balconies`.
    let reach = min(4.0, 0.36 * size.x);
    let balconies = (input.material & 15u) == MAP_BALCONIES;
    let balcony = balconies && level > 0.5 && abs(middle - 0.5 * size.x) < reach - 0.3;
    let door = !business && level < 0.5 && input.facade.x < 0.0 && count >= 2.0 && bay.x == floor(count * 0.5);
    let blank = !business && !door && !balcony && count > 2.0 && pick > 0.94;
    let tall = balcony || (kind == 2u && level > 0.5 && fract(style * 7.3) > 0.62);
    // Slabs keep the sky off the wall below them.
    if (balconies && level + 1.5 < floors) {
        let under = 1.0 - smoothstep(reach - 0.2, reach + 0.5, abs(x - 0.5 * size.x));
        open *= 1.0 - 0.45 * under * (1.0 - smoothstep(0.0, 1.5, storey - 0.17 - y));
    }

    if (blank) {
        return wall * open;
    }
    // Photographed windows, as in the photo view: casements, shutters or
    // French windows, the same all over the house.
    if (textureDimensions(facades).x > 1u && !business && !door && pitch >= 1.9 && storey >= 2.2) {
        let hung = classic && shuttered(input.material) && fract(style * 13.1) < 0.62;
        let row = select(select(0.0, 1.0, hung), 2.0, tall);
        let pixel = max(blur / vec2f(pitch, storey), vec2f(0.002));
        let seen = 1.0 - smoothstep(0.24, 0.55, max(pixel.x, pixel.y));
        let variant = furnishings(bay, seed, pick);
        // Casements vary by house. Blinds and the tint of
        // the glass vary by bay. Keep them inside the recessed opening.
        let scale = select(1., 0.94 + 0.28 * fract(style * 4.61), row == 0.);
        let uv = vec2f(p.x * scale / pitch + 0.5, y / storey);
        var finish = facade_bay(input, wall, uv, row, variant, pixel, map_room(bay, seed, false) * night() * seen);
        if (row == 0.) {
            let at = uv - s.eye * 0.032;
            let pane = boxed(at, vec2f(0.24, 0.218), vec2f(0.76, 0.827), pixel);
            let down = smoothstep(0.50, 0.94, pick) * 0.46;
            let edge = at.y - 0.855 + down;
            let covered = smoothstep(-pixel.y, pixel.y, edge) * pane;
            let slat = 1. - 0.28 * thin(abs(fract(edge * 24. + 0.5) - 0.5), 0.12, 24. * pixel.y);
            let shade = mix(vec3f(0.12, 0.14, 0.15), vec3f(0.41, 0.395, 0.37), fract(style * 3.8));
            let glass = mix(vec3f(0.087, 0.12, 0.16), vec3f(0.245, 0.278, 0.296), pick * 0.8 + 0.2 * at.y);
            finish = mix(finish, glass, pane * (0.22 + 0.37 * fract(style * 6.5)));
            finish = mix(finish, shade * slat, covered);
            lamplight *= 1. - covered;
        }
        lamplight = mix(WARM * 0.03 * night(), lamplight, seen);
        let windows = 0.32 + 0.18 * storey_band(y, storey, blur.y);
        return mix(mix(wall, vec3f(0.12, 0.125, 0.13), windows), finish, seen) * open;
    }

    // The bands of an office, and doors. From afar the wall, the dark panes
    // and what they mirror, by area.
    let half_width = select(select(0.27 * pitch, select(0.34, 0.47, band) * pitch, business), 0.62, door);
    let foot = select(0.28 * storey, 0.07, door);
    let head = select(min(0.82 * storey, 2.5), 2.25, door);
    let depth = select(0.13, 0.24, door);
    let uncovered = 1.0 - min(abs(s.eye.x) * depth / (2.0 * half_width), 0.8);
    let cover = 2.0 * half_width * (head - foot) / (pitch * storey) * uncovered * 0.75;
    let seen = 1.0 - smoothstep(0.10, 0.40, max(blur.x / pitch, blur.y / storey));
    let dark = night();
    let row = 1.0 + 0.62 * storey_band(y, storey, blur.y);
    let mean = mix(wall, vec3f(0.10), cover * row) * open;
    // The glass sits back in the wall, so its sides cover part of it.
    let lo = vec2f(-half_width, foot);
    let hi = vec2f(half_width, head);
    let at = p - s.eye * depth;
    let opening = boxed(p, lo, hi, aa);
    let glazed = opening * boxed(at, lo, hi, aa);
    // The sky costs as much as the rest of the wall, and most of it is plaster.
    var mirror = vec4f(0.0);
    if (seen <= 0.0) {
        // Low sky and the houses opposite, on average.
        mirror = vec4f(0.35 * (frame.sky.rgb + frame.ground.rgb), 0.3);
    } else if (glazed > 0.0 || seen < 1.0) {
        mirror = mirrored(s, above, (vec2f(pick, hash2(bay.x, bay.y, seed + 0.71)) - 0.5) * 0.05 * seen);
    }
    let far_light = (mirror.rgb * mirror.a + WARM * 0.09 * dark) * cover * row;
    // Slatted blinds outside the glass, down some of the way.
    let down = select(max(0.0, hash2(bay.x, bay.y, seed + 0.43) - 0.68) * 2.0, 0.0, door);
    let up = (at.y - foot) / (head - foot);
    let blind = smoothstep(1.0 - down - aa.y, 1.0 - down + aa.y, up) * step(0.001, down);
    var bars = 1.0 - boxed(vec2f(abs(at.x), at.y), vec2f(-1.0, foot + 0.07), vec2f(half_width - 0.07, head - 0.07), aa);
    var pane = mix(vec3f(0.031), mix(vec3f(0.36, 0.36, 0.35), stone, 0.4), blind);
    if (door) {
        // Two leaves with panes above a solid panel.
        let leaf = mix(vec3f(0.12, 0.072, 0.045), vec3f(0.085, 0.10, 0.095), step(0.5, style));
        let light = boxed(vec2f(abs(at.x), at.y), vec2f(0.12, 0.95), vec2f(half_width - 0.14, head - 0.2), aa);
        pane = mix(leaf * (1.0 - 0.4 * thin(abs(at.x), 0.012, aa.x)), vec3f(0.03), light);
        bars = 1.0 - light;
    } else {
        // Slim uprights and a transom break up broad office panes.
        if (business) {
            let upright = thin(abs(at.x), 0.035, aa.x);
            let transom = thin(abs(at.y - head + 0.46), 0.035, aa.y);
            bars = max(bars, max(upright, transom));
        }
        bars *= 1.0 - blind;
        pane = mix(pane, vec3f(0.10, 0.105, 0.11), bars);
    }
    // The head and the sunward side shade the pane.
    pane *= mix(1.0, mix(0.40, 1.0, boxed(at + s.sun * depth, lo, hi, aa + 0.015)), s.sunny);
    pane *= mix(0.60, 1.0, smoothstep(0.0, 0.45, head - at.y));
    let side = select(select(0.62, 0.42, at.y > head), 0.95, at.y < foot);
    let near = mix(wall, mix(wall * side, pane, glazed / max(opening, 0.001)), opening) * open;

    let clear = glazed * (1.0 - bars) * (1.0 - blind);
    var light = mirror.rgb * mirror.a * clear;
    light += map_room(bay, seed, business) * mix(0.45, 1.15, smoothstep(0.0, 0.9, up)) * clear * dark * select(1.0, 0.0, door);
    if (door && fract(style * 23.0) < 0.5) {
        // A porch lamp over some of the entrances.
        let porch = vec2f(p.x, h - 2.5);
        light += near * WARM * 0.9 * exp2(-1.3 * dot(porch, porch)) * dark;
    }
    lamplight = mix(far_light, light, seen);
    return mix(mean, near, seen);
}

// Shops of two bays between masonry piers, each with a sill, its own frames
// and a painted band above. Every third is a plain entrance to the stairs.
fn street_shop(input: BuildingOut, wall: vec3f, x: f32, storey: f32, aa: vec2f, blur: vec2f, s: Sight, seed: f32) -> vec3f {
    let h = input.facade.y;
    let count = max(1.0, round(input.size.x / 3.6));
    let pitch = 2.0 * input.size.x / count;
    let unit = floor(x / pitch);
    let width = min(pitch, input.size.x - unit * pitch);
    let p = vec2f(x - unit * pitch - 0.5 * width, h);
    let top = min(storey - 0.75, 2.75);
    let seen = 1.0 - smoothstep(0.25, 0.9, max(blur.x, blur.y));
    let on = step(hash2(unit, 5.0, seed), 0.7);
    let lamp = mix(WARM, vec3f(0.95, 0.88, 0.76), hash2(unit, 7.0, seed)) * on * mix(0.03, 0.42, night());
    let hue = hash2(unit, 1.0, seed);
    var paint = mix(vec3f(0.42, 0.41, 0.38), vec3f(0.060, 0.068, 0.075), step(0.35, hue));
    paint = mix(paint, vec3f(0.235, 0.055, 0.042), step(0.66, hue));
    paint = mix(paint, vec3f(0.045, 0.105, 0.080), step(0.83, hue));

    if (unit % 3.0 == 2.0) {
        let across = abs(p.x);
        let inside = 1.0 - smoothstep(0.62 - aa.x, 0.62 + aa.x, across);
        let wood = mix(vec3f(0.12, 0.072, 0.045), vec3f(0.085, 0.10, 0.095), step(0.5, input.style));
        let light = inside * span(h, 2.22, 2.6, aa.y);
        lamplight = WARM * 0.3 * night() * light;
        return mix(mix(wall, wood * mix(0.6, 1.0, smoothstep(0.62, 0.45, across)), inside * span(h, -1.0, 2.15, aa.y)), vec3f(0.05), light);
    }
    let half_width = 0.5 * width - mix(0.35, 0.75, hash2(unit, 4.0, seed));
    let sill = select(0.10, 0.5, hash2(unit, 6.0, seed) > 0.4);
    let lo = vec2f(-half_width, sill);
    let hi = vec2f(half_width, top);
    let at = p - s.eye * 0.22;
    let opening = boxed(p, lo, hi, aa);
    let glazed = opening * boxed(at, lo, hi, aa);
    let panes = max(1.0, round(half_width / 0.85));
    let along = (at.x / half_width * 0.5 + 0.5) * panes;
    let post = abs(fract(along + 0.5) - 0.5) * 2.0 * half_width / panes;
    let bars = max(1.0 - boxed(at, lo + 0.05, hi - 0.05, aa), max(thin(post, 0.03, aa.x), thin(abs(at.y - top + 0.5), 0.025, aa.y)));

    // A photographed room behind each pane, or a dim one.
    var goods = vec3f(0.055, 0.052, 0.048);
    if (textureDimensions(facades).x > 1u) {
        let texels = max(aa.x * 200.0 / max(half_width / panes, 0.3), aa.y * 250.0 / top);
        goods = shop_interior(vec2f(fract(along), at.y / top), floor(along), unit, seed, texels);
    }
    // The street's own light on the glass, more at a slant.
    let glance = pow(1.0 - saturate(dot(s.normal, s.view)), 3.0);
    let pane = mix(goods, paint * 0.6, bars) * mix(0.6, 1.0, smoothstep(0.0, 0.5, top - at.y));
    var colour = mix(wall, paint, span(h, top + 0.12, top + 0.56, aa.y) * span(p.x, -half_width - 0.12, half_width + 0.12, aa.x));
    colour = mix(colour, mix(wall * 0.55, pane, glazed / max(opening, 0.001)), opening);
    lamplight = mix(lamp * 0.3, (frame.sky.rgb * 0.30 * glance + lamp * (0.3 + 3.0 * goods)) * glazed * (1.0 - bars), seen);
    return mix(mix(wall, vec3f(0.08), 0.4), colour, seen);
}

// A balcony's front: upright bars, a plastered parapet or clouded glass.
fn balustrade(input: BuildingOut, blur: vec2f) -> vec3f {
    let draw = fract(input.style * 31.7);
    let aa = max(blur * 0.6, vec2f(0.004));
    let edge = min(input.facade.y, input.size.y - input.facade.y);
    if (draw < 0.5) {
        let steel = select(vec3f(0.07, 0.074, 0.078), vec3f(0.30, 0.305, 0.31), draw < 0.2);
        // The shaded balcony shows between them.
        let gap = abs(fract(input.facade.x / 0.12) - 0.5) * 0.12;
        let bars = mix(0.22, thin(gap, 0.012, aa.x), 1.0 - smoothstep(0.02, 0.05, blur.x));
        return mix(vec3f(0.17, 0.165, 0.155), steel, max(bars, thin(edge, 0.035, aa.y)));
    }
    let post = thin(min(input.facade.x, input.size.x - input.facade.x), 0.03, aa.x);
    if (draw < 0.75) {
        return vec3f(0.43, 0.42, 0.39) * mix(0.84, 1.0, smoothstep(0.0, 0.5, input.facade.y));
    }
    if (!recorded_light()) {
        let pane = map_glass(input, input.facade.y / input.size.y, draw);
        return mix(pane, input.colour, max(post, thin(edge, 0.035, aa.y)));
    }
    let mirror = mirrored(sight_of(input), 5.0, vec2f(0.0));
    lamplight = mirror.rgb * mirror.a * (1.0 - post);
    return mix(vec3f(0.15, 0.17, 0.17), vec3f(0.10), post);
}
