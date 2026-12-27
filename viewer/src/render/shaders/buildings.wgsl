// Real OSM buildings (render/layers/buildings.rs). Vertices are tile
// metres (east, north, up) placed by the tile's matrix. Parts give way to
// the driven road (buildings_fit.rs): moved aside in the vertex stage,
// faded in the fragment stage. Plaster walls
// with photographed rows of windows (Full),
// softened light, darker at the foot, the environment layers' haze.
// The 3D map's materials: buildings_map.wgsl.
// Blended: registration quality and distance fade them into the haze.

struct CoveredBay {
    foot: vec4f, // tile metres, ground height, building part
    axis: vec4f, // along, strength, freestanding canopy
    size: vec4f, // half length, headroom, half width, -
}

struct BuildingsTile {
    model: mat4x4f,
    params: vec4f, // fade, window range in metres (0 disables windows), the car's middle (z), number of openings
    bays: array<CoveredBay, 8>,
}

@group(1) @binding(8) var<uniform> tile: BuildingsTile;
@group(1) @binding(9) var parts: texture_2d<f32>;
@group(1) @binding(14) var facades: texture_2d<f32>;
@group(1) @binding(15) var palazzo: texture_2d<f32>;
@group(1) @binding(16) var bays: texture_2d<f32>;

struct BuildingIn {
    @location(0) position: vec3f,
    @location(1) wall: vec2u,
    @location(2) normal: vec4f,
    @location(3) colour: vec4f,
    @location(4) id: u32,
}

struct BuildingOut {
    @builtin(position) clip: vec4f,
    @location(0) world: vec3f,
    @location(1) normal: vec3f,
    @location(2) colour: vec3f,
    @location(3) facade: vec2f, // metres from wall origin
    @location(4) @interpolate(flat) size: vec2f,
    @location(5) @interpolate(flat) style: f32,
    @location(6) photo: vec2f,
    @location(7) @interpolate(flat) material: u32,
    @location(8) @interpolate(flat) stands: f32, // 0 gone
    @location(9) @interpolate(flat) part: u32,
    @location(10) site: vec3f, // tile metres, height above the road
}

const HIDDEN: vec4f = vec4f(2.0, 2.0, 2.0, 1.0);

// How far east and north the part stands off the map, metres, how much of
// it shows, and how high its ground lies (`Raised::texels` in hillside/raised.rs).
fn stand(packed_id: u32) -> vec4f {
    let id = packed_id & 0xfffffu;
    let width = textureDimensions(parts).x;
    let t = textureLoad(parts, vec2u(id % width, id / width), 0);
    let height = (round(t.w * 255.0) - 105.0) / 7.5;
    return vec4f((round(t.xy * 255.0) - 128.0) / 40.0, t.z, height * select(frame.hollow[0].w, frame.hills[0].w, height > 0.0));
}

// How high the slope of our road takes the part, the same for all of it
// (`feet` in hillside/raised.rs).
fn slope(packed_id: u32) -> f32 {
    let id = packed_id & 0xfffffu;
    let size = textureDimensions(parts);
    let t = round(textureLoad(parts, vec2u(id % size.x, id / size.x + size.y / 2u), 0) * 255.0);
    let foot = (t.xz * 256.0 + t.yw - 32768.0) / 16.0;
    return grade_at((tile.model * vec4f(foot, 0.0, 1.0)).xz);
}

// Minimum start distances also used by buildings_gpu.rs to batch solid walls.
const FADE_NEAR: f32 = 220.0;
const FADE_FAR: f32 = 300.0;

fn building_world(v: BuildingIn, stands: vec4f) -> vec3f {
    var world = (tile.model * vec4f(v.position.xy + stands.xy, v.position.z, 1.0)).xyz;
    // Footings reach below the ground: no gap on the valley or a slope.
    world.y += select(stands.w, min(stands.w, -sunk_at(world.xz)) - 0.3, v.position.z < 0.01);
    if (((v.id >> 20u) & 15u) == MAP_SPILL && frame.scenery.y > 0.5) {
        world.y = v.position.z + clear_of(lift_at(world.xz));
    }
    return world;
}

fn srgb_to_linear(c: vec3f) -> vec3f {
    return select(pow((c + 0.055) / 1.055, vec3f(2.4)), c / 12.92, c <= vec3f(0.04045));
}

@vertex
fn vs_buildings(v: BuildingIn) -> BuildingOut {
    let stands = stand(v.id);
    var world = building_world(v, stands);
    let spills = ((v.id >> 20u) & 15u) == MAP_SPILL && frame.scenery.y > 0.5;
    let here = grade_at(world.xz);
    let up = select(slope(v.id), here, spills);
    // The storeys are level. Below them it goes down to the lower ground.
    if (v.position.z < 0.01 && !spills) {
        world.y -= max(up - here, 0.0);
    }
    var out: BuildingOut;
    out.clip = select(HIDDEN, on_screen(vec3f(world.x, world.y + up, world.z)), stands.z > 0.0);
    out.world = world;
    out.stands = stands.z;
    out.part = v.id & 0xfffffu;
    out.site = vec3f(v.position.xy, world.y + up - here);
    // The roof keeps its own photo.
    out.photo = world.xz - (tile.model * vec4f(stands.xy, 0.0, 0.0)).xz;
    out.normal = (tile.model * vec4f(v.normal.xyz, 0.0)).xyz;
    out.colour = srgb_to_linear(v.colour.rgb);
    out.size = vec2f(v.wall) * 0.01;
    out.facade = vec2f(v.normal.w, v.colour.a) * out.size;
    if (v.normal.z > 0.5) {
        out.facade = v.position.xy;
        // Satellite parallax can put a garden or pavement on the eaves.
        if (v.wall.x != 0u) {
            let centre = (vec2f(v.wall) - vec2f(32768.0)) * 0.01;
            out.photo += (tile.model * vec4f(centre * 0.56, 0.0, 0.0)).xz;
        }
    }
    if (frame.scenery.y > 0.5) {
        out.facade = map_facade(v, out.facade);
    }
    // The windows ride up with their floors, over a taller plinth.
    if (v.position.z < 0.01 && v.normal.z < 0.5) {
        out.facade.y -= stands.w - world.y - 0.3;
    }
    out.style = fract(f32(v.id & 0xfffffu) * 0.618034 + 0.31);
    out.material = v.id >> 20u;
    return out;
}

@vertex
fn vs_buildings_shadow(v: BuildingIn) -> @builtin(position) vec4f {
    let stands = stand(v.id);
    let world = building_world(v, stands);
    let light_only = frame.scenery.y > 0.5 && ((v.id >> 20u) & 15u) == MAP_SPILL;
    // The shadow of a part that fades draws in to its foot.
    let sunk = vec3f(world.x, mix(stands.w, world.y, stands.z), world.z);
    return select(HIDDEN, frame.shadow * vec4f(sunk, 1.0), stands.z > 0.0 && !light_only);
}

// Lit rooms and what the panes mirror, set by the facades below and added
// after the daylight.
var<private> lamplight: vec3f;

// Recorded light only, as `facade_bay`. Who is home: a lamp per bay, mostly warm. Offices keep more on.
fn room_light(bay: vec2f, seed: f32, business: bool) -> vec3f {
    let home = cloud_hash(bay * 3.7 + seed * 91.);
    let tone = cloud_hash(bay * 5.3 + seed * 37.);
    let colour = mix(vec3f(1.15, 0.63, 0.25), vec3f(0.86, 0.90, 0.92), step(select(0.86, 0.45, business), tone));
    return colour * (0.30 + 0.75 * tone) * step(home, select(0.36, 0.48, business)) * frame.scenery.w;
}

// Move more than a quarter of the atlas per bay or storey, even with
// jitter. Adjacent flats never repeat the very same curtains or plants.
fn furnishings(bay: vec2f, seed: f32, jitter: f32) -> f32 {
    return fract(17.0 * seed + dot(bay, vec2f(0.38, 0.53)) + 0.11 * jitter);
}

// Four variations each of casements, shutters, French balconies and
// shopfronts. Select the finish per building and furnishings per bay.
// Derivatives of the unwrapped coordinates keep mip levels continuous
// through repeats. Feather only the plaster at the edge of each cell.
fn facade_bay(input: BuildingOut, wall: vec3f, uv: vec2f, row: f32, variant: f32, pixel: vec2f, room: vec3f) -> vec3f {
    let half_pixel = clamp(pixel * 0.5, vec2f(0.004), vec2f(0.18));
    let view = normalize(frame.camera.xyz - input.world);
    let normal = normalize(input.normal);
    let tangent = cross(vec3f(0.0, 1.0, 0.0), normal);
    let facing = abs(dot(view, normal));
    let depth = min(0.035 / max(0.1, facing), 0.115);
    let opening = 1.0 - smoothstep(0.16, 0.43, max(abs(uv.x - 0.5), abs(uv.y - 0.5)));
    let recess = depth * opening * vec2f(dot(view, tangent), view.y);
    let cell = vec2f(floor(variant * 4.0), row);
    let arrangement = fract(variant * 4.0);
    var st = clamp(vec2f(uv.x, 1.0 - uv.y) + recess * vec2f(-1.0, 1.0), half_pixel, 1.0 - half_pixel);
    if (row < 3.0 && arrangement > 0.5) { st.x = 1.0 - st.x; }
    let lod = clamp(log2(192.0 * max(pixel.x, pixel.y)), 0.0, 5.0);
    let sample = textureSampleLevel(facades, ortho_sampler, (cell + st) * 0.25, lod).rgb;
    // Replace the atlas's ivory stucco with the mapped finish. Preserve
    // glass, wood and metal colours and add a Fresnel sky reflection on panes.
    let value = dot(sample, vec3f(0.2126, 0.7152, 0.0722));
    let chroma = max(sample.r, max(sample.g, sample.b)) - min(sample.r, min(sample.g, sample.b));
    let stucco = smoothstep(0.30, 0.68, value);
    let pane_mask = (1.0 - stucco) * (1.0 - smoothstep(0.06, 0.16, chroma)) * smoothstep(0.02, 0.16, opening);
    let tint = mix(vec3f(0.72, 0.83, 0.96), vec3f(0.92, 0.96, 1.02), arrangement);
    var glass = sample * tint;
    let ray = reflect(-view, normal);
    let sky_ref = heavens(normalize(vec3f(ray.x, max(ray.y, 0.08), ray.z)));
    let fresnel = (0.10 + 0.52 * schlick(facing)) * pane_mask;
    glass = mix(glass, sky_ref * 0.45, fresnel * 0.45);
    lamplight = room * (1.0 - stucco) * (0.55 + 1.6 * value) + sky_ref * fresnel * 0.42 * (1.0 - frame.scenery.w);
    let finish = mix(glass, wall * (value / 0.76), stucco);
    let border = min(uv, 1.0 - uv);
    let feather = smoothstep(0.0, 0.06, min(border.x, select(border.y, 1.0 - uv.y, row == 3.0)));
    lamplight *= feather;
    return mix(wall, finish, feather);
}

// How `facade` changes per pixel, across then down the screen.
var<private> facade_step: vec4f;

// The fronts of the street explorer (`frontage` in src/map/street/environment.ts)
// under the car's display light: whole bays and storeys of three photographed
// atlases of 4 × 4 cells, the ground floor in the bottom row. The storeys above
// repeat every three. Mips average a front out in the distance.
const CIVIC = 0u;
const HOTEL = 1u;
const OFFICE = 2u;
const PALACE = 3u;
const CREAM = 4u;
const FLAT = 5u;

fn front_style(draw: f32, kind: u32, floors: f32) -> u32 {
    if (kind == 3u) { return select(OFFICE, CIVIC, draw < 0.12 && floors > 2.0); }
    if (floors > 6.0) { return select(FLAT, CREAM, draw < 0.25); }
    // Carved stone belongs on a town house.
    if (floors < 3.0) { return select(FLAT, CREAM, draw < 0.3); }
    if (draw < 0.32) { return FLAT; }
    if (draw < 0.58) { return CREAM; }
    if (draw < 0.76) { return CIVIC; }
    return select(PALACE, HOTEL, draw > 0.94);
}

fn street_front(input: BuildingOut, paint: vec3f, kind: u32, floors: f32, shop: bool, under_gable: bool) -> vec3f {
    let size = input.size;
    let h = input.facade.y;
    let luma = vec3f(0.2126, 0.7152, 0.0722);
    let foot = 0.42 + 0.58 * smoothstep(-0.1, 0.75, h);
    let eaves = select(mix(0.66, 1.0, smoothstep(0.0, 0.7, size.y - h)), 1.0, under_gable);
    let shade = foot * eaves;
    if (textureDimensions(bays).x < 2u || size.x < 0.4 || size.y < 2.2) {
        return paint * 0.85 * shade;
    }
    let style = front_style(fract(input.style * 7.31), kind, floors);
    let width = select(3.15, 3.74, style == OFFICE || style == CIVIC);
    // A window should not squeeze into a short return wall.
    let count = select(max(1.0, round(size.x / width)), size.x / 5.0, size.x < 1.3);
    let storey = size.y / floors;
    let open = shop || kind == 3u;
    let p = vec2f(abs(input.facade.x) / size.x * count + floor(input.style * 4.0), h / storey + select(1.0, 0.0, open));
    let level = max(0.0, floor(p.y));
    let at = vec2f(fract(p.x), fract(max(p.y, 0.0)));
    let row = select(1.0 + (level - 1.0) % 3.0, 0.0, level < 1.0);
    // Continuous derivatives, or a seam shows at every floor.
    let scale = 0.18 * vec2f(count / size.x, 1.0 / storey);
    let dx = facade_step.xy * scale;
    let dy = facade_step.zw * scale;
    // Bays shift from floor to floor, but not under a palazzo's balconies.
    let shifted = 0.25 * (p.x + (level * 3.0) % 4.0);
    let ground = level < 1.0;
    var photo: vec3f;
    if (style == PALACE) {
        photo = textureSampleGrad(palazzo, ortho_sampler, vec2f(fract(0.25 * p.x), 1.0 - 0.25 * (row + 0.014 + 0.972 * at.y)), dx, dy).rgb;
    } else if (style == FLAT || (ground && (style == OFFICE || style == CREAM))) {
        photo = textureSampleGrad(facades, ortho_sampler, vec2f(fract(shifted), 1.0 - 0.25 * (row + 0.014 + 0.972 * at.y)), dx, dy).rgb;
    } else {
        let band = select(select(1.0, f32(style) + 1.0, style != CREAM), 0.0, ground);
        photo = textureSampleGrad(bays, ortho_sampler, vec2f(fract(shifted), 1.0 - 0.25 * (band + 0.02 + 0.96 * at.y)), dx, dy).rgb;
        if (style == CREAM) { photo *= vec3f(1.07, 0.88, 0.75); }
    }
    // Neighbours differ by their mapped or regional paint.
    let value = dot(photo, luma);
    let hue = clamp(paint / max(dot(paint, luma), 0.02), vec3f(0.6), vec3f(1.5));
    let plaster = smoothstep(0.18, 0.45, value);
    var colour = photo * mix(vec3f(1.0), hue * (0.90 + 0.22 * fract(input.style * 3.7)), 0.55 * plaster);
    colour *= 1.0 + 0.16 * (cloud_noise(vec2f(input.facade.x * 0.45 + input.style * 40.0, h * 0.3)) - 0.5);
    // Cool skylight on the glass, a little different in every bay.
    let glazing = 1.0 - smoothstep(0.05, 0.20, photo.g);
    let facing = abs(dot(normalize(frame.camera.xyz - input.world), normalize(input.normal)));
    let unit = cloud_hash(vec2f(floor(p.x), level) + input.style * 31.0);
    let dark = night();
    colour += vec3f(0.033, 0.053, 0.072) * glazing * (0.32 + 0.52 * unit + pow(saturate(1.0 - facing), 3.0)) * (1.0 - dark);
    if (dark > 0.0) {
        let bay = vec2f(floor(p.x), level);
        let room = select(map_room(bay, input.style, kind == 3u), vec3f(1.0, 0.72, 0.42) * 0.5, ground);
        lamplight = room * dark * (0.55 * glazing + select(0.0, 1.4 * value, ground) * (1.0 - plaster));
    }
    return colour * shade;
}

// Fit complete bays between corners and complete storeys below the eaves.
fn wall_finish(input: BuildingOut, plaster: vec3f, blur: vec2f) -> vec3f {
    let size = input.size;
    if (!recorded_light() && tile.params.y > 0.0 && (input.material & 15u) != 4u) {
        let storeys = f32(input.material >> 4u);
        let fitted = max(1.0, round(size.y / 3.05));
        let use_kind = input.material & 15u;
        return street_front(input, plaster, use_kind, select(fitted, storeys, storeys >= 1.0 && size.y / storeys > 1.9), use_kind == 3u, false);
    }
    let h = input.facade.y;
    let edge = size.y - h;
    let aa = max(blur * 0.55, vec2f(0.008));
    let seed = input.style;
    let trim = 1.0 - smoothstep(0.16 - aa.y, 0.16 + aa.y, edge);
    let base = 1.0 - smoothstep(0.42 - aa.y, 0.42 + aa.y, h);
    var wall = plaster * (1.0 - 0.44 * base - 0.65 * trim);
    wall *= mix(0.48, 1.0, smoothstep(0.0, 1.8, h)) * mix(0.52, 1.0, smoothstep(0.12, 0.68, edge));
    if (tile.params.y == 0.0 || size.x < 2.1 || size.y < 2.3) {
        return wall;
    }

    let kind = input.material & 15u;
    let floors = f32(input.material >> 4u);
    let commercial = kind == 3u;
    let industrial = kind == 4u;
    let apartment = kind == 2u;
    let spacing = select(2.55 + seed * 1.25, 2.35, commercial);
    var count = max(vec2f(1.0), round(size / vec2f(spacing, 3.05)));
    if (floors >= 1.0 && size.y / floors > 1.9) {
        count.y = floors;
    }
    if (industrial) {
        let seam = abs(fract(input.facade.x / 0.45) - 0.5);
        let rib = 1.0 - smoothstep(0.04, 0.07 + aa.x, seam);
        let high = smoothstep(0.18, 0.25, edge / size.y) * (1.0 - smoothstep(0.40, 0.42, edge / size.y));
        let glass = vec3f(0.065, 0.09, 0.11) * (1.0 + 0.3 * cloud_hash(vec2f(floor(input.facade.x), seed)));
        return mix(wall * (1.0 - 0.18 * rib), glass, high * (1.0 - rib));
    }
    let pitch = size / count;
    let detail = 1.0 - smoothstep(0.12, 0.46, max(blur.x / pitch.x, blur.y / pitch.y));
    wall *= 1.0 + (cloud_noise(abs(input.facade) * 2.2) - 0.5) * 0.14 * detail;
    let grid = abs(input.facade) / pitch;
    let bay = floor(grid);
    let local = fract(grid) * pitch;
    let variation = cloud_hash(bay + seed * 71.0);
    let door = bay.y == 0.0 && bay.x == floor(count.x * seed) && count.x >= 3.0 && input.facade.x < 0.0;
    let shop = commercial && bay.y == 0.0;
    let balcony = apartment && bay.y > 0.0 && size.x > 7.0 && abs(abs(input.facade.x) - size.x * 0.5) < min(4.0, size.x * 0.36);
    let bottom = select(0.26 * pitch.y, 0.0, door || shop || balcony);
    let top = min(0.81 * pitch.y, 2.55);
    let width = select(min(pitch.x * (0.21 + seed * 0.11), 1.08), pitch.x * 0.45, commercial || balcony);
    if (commercial || apartment || count.y > 4.0) {
        let belt = 1.0 - smoothstep(0.10, 0.22 + aa.y, min(local.y, pitch.y - local.y));
        wall *= 1.0 - belt * 0.35 * detail;
        if (commercial) {
            wall *= vec3f(0.38, 0.43, 0.46);
        }
    }
    if (textureDimensions(facades).x > 1u && (shop || (!commercial && !door && !balcony))) {
        var row = select(0.0, 2.0, apartment || count.y >= 4.0 || seed > 0.68);
        if (!apartment && count.y < 4.0 && seed < 0.33) {
            row = 1.0;
        }
        let room = room_light(bay, seed, commercial) * detail;
        let variant = select(furnishings(bay, seed, variation), variation, shop);
        let finish = facade_bay(input, wall, fract(grid), select(row, 3.0, shop), variant, blur / pitch, room);
        return mix(wall, finish, detail);
    }
    let x = abs(local.x - pitch.x * 0.5);
    let inset = vec2f(width - x, min(top - local.y, local.y - bottom));
    // Paired shutters on wider bays of some low-rise houses.
    if ((seed < 0.45 || kind == 1u) && count.y <= 3.0 && !door && !commercial && !apartment) {
        let panel = smoothstep(-aa, aa, inset + vec2f(width * 0.72, 0.0));
        let wood = mix(vec3f(0.07, 0.115, 0.10), vec3f(0.20, 0.066, 0.037), seed * 2.0);
        wall = mix(wall, wood, panel.x * panel.y * detail);
    }
    let opening = smoothstep(-aa, aa, inset);
    let pane = smoothstep(0.10 - aa, 0.10 + aa, inset);
    let divider = smoothstep(0.035 - aa.x, 0.035 + aa.x, x);

    // Sky reflection over darker interiors, with partially drawn blinds.
    let level = (local.y - bottom) / (top - bottom);
    let view = normalize(frame.camera.xyz - input.world);
    let grazing = 1.0 - abs(dot(view, normalize(input.normal)));
    var glass = mix(vec3f(0.023, 0.031, 0.036), vec3f(0.16, 0.21, 0.25), clamp(level * 0.62 + grazing, 0.0, 1.0));
    glass *= 0.55 + variation;
    let blind = select(smoothstep(0.40 + variation - aa.y, 0.40 + variation + aa.y, level), 0.0, door);
    glass = mix(glass, plaster * 0.55, blind);
    glass *= 0.6 + 0.4 * smoothstep(0.08, 0.38, top - local.y);
    let frame_colour = plaster * select(0.72, 0.21, door || commercial || seed > 0.68);
    // Reflected horizon and a recessed top reveal.
    glass *= 0.78 + 0.32 * smoothstep(0.22, 0.36, level + view.y * 0.25);
    let recess = mix(0.48, 1.0, smoothstep(0.0, 0.2, min(inset.x, top - local.y)));
    let crossbar = smoothstep(0.032 - aa.y, 0.032 + aa.y, abs(top - local.y - 0.38));
    let panes = select(divider, divider * crossbar, commercial || apartment || seed > 0.6);
    let window = mix(frame_colour, glass * recess, pane.x * pane.y * panes);
    let sill = 1.0 - smoothstep(0.05 - aa.y, 0.05 + aa.y, abs(local.y - bottom));
    wall *= 1.0 + 0.38 * sill * opening.x * detail;
    lamplight = room_light(bay, seed, commercial) * (opening.x * opening.y * pane.x * pane.y * panes * detail * (1.0 - 0.6 * blind));
    return mix(wall, window, opening.x * opening.y * detail);
}

// Rows follow the pitch of the roof. Fade them before they alias.
fn roof_courses(input: BuildingOut, rise: f32) -> f32 {
    let row = fract(input.world.y / 0.115);
    let depth = smoothstep(0.0, 0.24, row) - 0.72;
    let noise = grain(input.facade * 3.4) - 0.5;
    return 1.0 + (depth * 0.24 + noise * 0.34) * (1.0 - smoothstep(0.025, 0.095, rise));
}

// The photo colours the roof plane under the map's own tiles and gravel
// (`detail`, about 1). Take only a very broad local colour for plaster so
// the vector windows and edges stay sharp.
fn hybrid_building(base: vec3f, detail: f32, n: vec3f, roof: vec4f, around: vec4f) -> vec3f {
    if (n.y > 0.5) {
        let sample = roof.rgb / max(roof.a, 0.001);
        let foliage = smoothstep(0.005, 0.045, sample.g - max(sample.r, sample.b));
        let strength = 0.72 * (1.0 - foliage);
        // Sunlit photos are lit already: keep them within real roof albedos.
        let colour = clamp(photo_albedo(sample), vec3f(0.03), vec3f(0.36)) * detail;
        return mix(base, colour, strength * roof.a * ortho.look.x);
    }
    let mean = around.rgb / max(around.a, 0.001);
    let luma = dot(mean, vec3f(0.2126, 0.7152, 0.0722));
    let tint = clamp(mean / max(0.04, luma), vec3f(0.72), vec3f(1.28));
    return mix(base, base * tint, 0.2 * around.a * ortho.look.y);
}

// How much of a wall one sees through: one between the camera and the car
// opens around the line of sight. A covered parking bay, on the other
// hand, has fixed posts and headroom. The roof and floors above stay.
// The second component is the trim on the jambs and lintel.
fn opened(in: BuildingOut) -> vec2f {
    let car = vec3f(0.0, 0.9, tile.params.z);
    let ray = frame.camera.xyz - car;
    let t = clamp(dot(in.world - car, ray) / dot(ray, ray), 0.0, 1.0);
    let gap = distance(in.world, car + ray * t) - mix(1.5, 1.0, t);
    // Walls beside the car hide nothing.
    let sight = (1.0 - smoothstep(0.0, 0.9, gap)) * smoothstep(0.0, 0.2, t);
    var reveal = max(sight, 1.0 - in.stands);
    var trim = 0.;
    if (abs(in.normal.y) > 0.35) { return vec2f(reveal, trim); }
    for (var i = 0u; i < u32(tile.params.w); i++) {
        let s = tile.bays[i];
        if (u32(s.foot.w) != in.part) { continue; }
        let d = in.site.xy - s.foot.xy;
        let room = s.size.xz - abs(vec2f(dot(d, s.axis.xy), dot(d, vec2f(-s.axis.y, s.axis.x))));
        // The sign marks the wall that carries the front door.
        let x = abs(in.facade.x);
        let corner = min(x, in.size.x - x) - 0.17;
        let opening = select(min(corner, min(room.x, room.y)), corner, s.axis.w > 0.5);
        let edge = min(opening, s.size.y + s.foot.z - in.site.z);
        reveal = max(reveal, s.axis.z * smoothstep(-0.04, 0.04, edge));
        trim = max(trim, s.axis.z * smoothstep(-0.18, -0.11, edge));
    }
    return vec2f(reveal, trim);
}

@fragment
fn fs_buildings(in: BuildingOut) -> @location(0) vec4f {
    return building(in, false);
}

// The plain map needs neither the roof photos nor the satellite materials.
@fragment
fn fs_map_buildings(in: BuildingOut) -> @location(0) vec4f {
    return building(in, true);
}

fn building(in: BuildingOut, map_only: bool) -> vec4f {
    // Derivatives first, in uniform control flow.
    let blur = fwidth(in.facade);
    facade_step = vec4f(dpdx(in.facade), dpdy(in.facade));
    let rise = fwidth(in.world.y);
    var around = vec4f(0.);
    var roof_photo = vec4f(0.);
    if (!map_only) {
        let near_uv = ortho_uv(ortho.near, in.photo);
        let far_uv = ortho_uv(ortho.far, in.photo);
        let near = textureSample(ortho_near, ortho_sampler, near_uv) * inside(near_uv);
        let far = textureSample(ortho_far, ortho_sampler, far_uv) * inside(far_uv);
        around = textureSampleLevel(ortho_far, ortho_sampler, far_uv, ortho.look.z) * inside(far_uv);
        // Near where it has the photo, else far (premultiplied: rgb·a).
        roof_photo = near + far * (1.0 - near.a);
    }
    let opening = opened(in);
    let radius = length(in.world.xz);
    let far = max(FADE_FAR, tile.params.y);
    let start = max(FADE_NEAR, far - 150.0);
    let alpha = tile.params.x * (1.0 - smoothstep(start, far, radius)) * (1.0 - opening.x);
    if (alpha <= 0.003) {
        discard;
    }
    let n = normalize(in.normal);
    var albedo = in.colour;
    let grey = dot(albedo, vec3f(0.2126, 0.7152, 0.0722));
    let kind = in.material & 15u;
    if (map_only || frame.scenery.y > 0.5) {
        if (kind == MAP_SPILL) {
            let spill = map_spill(in) * (1.0 - haze(in.world));
            if (spill.r < 0.004) {
                discard;
            }
            return vec4f(finish(spill) * alpha, 0.0);
        }
        albedo = map_building(in, n, blur);
        if (!map_only && frame.scenery.z > 0.0 && kind != 5u) {
            let luma = vec3f(0.2126, 0.7152, 0.0722);
            let detail = dot(albedo, luma) / max(dot(in.colour, luma), 0.01);
            albedo = mix(albedo, hybrid_building(albedo, detail, n, roof_photo, around), frame.scenery.z);
        }
    } else if (kind == 5u) {
        // Balcony slabs, railings and projecting shop canopies.
        albedo *= select(0.74, 1.0, n.y >= -0.5);
    } else if (n.y > 0.5) {
        // Slate and clay fallback when imagery is absent.
        albedo = mix(vec3f(0.105, 0.11, 0.12), vec3f(0.29, 0.115, 0.062), in.style);
        if (tile.params.y > 0.0) {
            albedo *= 0.82 + grain(in.facade * 2.0) * 0.36;
        }
        // Soften baked-in shadows and seams in the roof photography.
        let roof = photo_albedo(roof_photo.rgb / max(roof_photo.a, 0.001));
        // Avoid wrapping neighbouring lawns or roads onto a mapped roof.
        let green = smoothstep(0.012, 0.065, roof.g - max(roof.r, roof.b));
        // Flat decks read as gravel or concrete. Broad red and
        // green blotches on these are often from neighbouring roofs.
        if (n.y > 0.99) {
            albedo = mix(vec3f(0.115, 0.121, 0.13), vec3f(0.37, 0.34, 0.30), in.style);
            albedo *= 0.84 + grain(in.facade * 4.2) * 0.32;
        }
        let weight = select(0.79, 0.30, n.y > 0.99);
        if (kind == 6u) {
            albedo = mix(in.colour, roof, 0.18 * roof_photo.a * ortho.look.x);
        } else {
            albedo = mix(albedo, roof, roof_photo.a * ortho.look.x * weight * (1.0 - green));
        }
        if (tile.params.y > 0.0 && n.y < 0.99) {
            albedo *= roof_courses(in, rise);
        }
    } else if (n.y > -0.5) {
        // The photo's average colour around the building, at the palette's
        // brightness and mild saturation: soft, never a projected smear.
        let mean = around.rgb / max(around.a, 0.001);
        let hue = mean / max(dot(mean, vec3f(0.2126, 0.7152, 0.0722)), 0.02);
        let toned = mix(vec3f(grey), grey * hue, 0.45);
        albedo = mix(albedo, clamp(toned, vec3f(0.0), vec3f(1.0)), 0.6 * around.a * ortho.look.y);
        albedo = wall_finish(in, albedo, blur);
    }
    albedo = mix(albedo, vec3f(0.12, 0.13, 0.14), opening.y);
    // The cellar of a house above the road faces it in stone.
    if (in.facade.y < -0.02 && abs(n.y) < 0.5) {
        return env_out(wall(in.world, n, in.world.y - in.facade.y, 1.5, false, max(blur.x, blur.y)), in.world) * alpha;
    }
    // Under recorded light the 3D map shades its own footings, and the sun
    // may draw hard edges.
    let real = recorded_light() && (map_only || frame.scenery.y > 0.5);
    if (!real) {
        // Contact darkening at footings. Fade it above the plinth.
        albedo *= 0.62 + 0.38 * smoothstep(0.0, 0.65, in.world.y);
    }
    // Lean the walls' normals up: soft light, no harsh sun-to-shade edges.
    let soft = normalize(mix(n, vec3f(0.0, 1.0, 0.0), select(0.22, 0.08, real)));
    let lit = env_lit(albedo, soft, in.world) + lamplight;
    let mist = skyline_haze(in.world, in.site.z);
    return vec4f(finish(mix(lit, air(in.world), mist)) * alpha, alpha);
}
