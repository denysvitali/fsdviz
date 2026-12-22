// The panorama sky (daylight.ts `skyAt`/`outdoors`, skyline.ts
// `townHorizon`): the day or evening photo turned to keep the sun's
// compass bearing, lifted, graded, with the solar disk restored, the town
// skyline in built-up stretches, and the
// haze when Sky and horizon is off. Drawn at the far plane after opaque
// geometry, so depth rejection skips it under the scene.

struct SkyParams {
    a: vec4f,   // rotation, lift, warmth, scenery
    b: vec4f,   // urban, indoor, fast, photo loaded
    terrain: vec4f, // equirect u of east, grid coverage, illustrated landscape
    ridge: array<vec4f,64>,
}

@group(1) @binding(8) var<uniform> sky: SkyParams;
@group(1) @binding(9) var pano: texture_2d<f32>;
@group(1) @binding(10) var pano_sampler: sampler;

const TAU: f32 = 6.2831853;
// Equirect u, v (1 = up) of the evening photo's sun.
const DISK: vec2f = vec2f(0.616455, 0.519531);

// three.js `equirectUV`: v = 1 straight up.
fn equirect(dir: vec3f) -> vec2f {
    return vec2f(atan2(dir.z, dir.x) / TAU + 0.5, asin(clamp(dir.y, -1.0, 1.0)) / PI + 0.5);
}

fn photo(p: vec2f, level: f32) -> vec3f {
    return textureSampleLevel(pano, pano_sampler, vec2f(p.x, 1.0 - p.y), level).rgb;
}

fn ridge_height(u: f32) -> f32 {
    let bin = fract(sky.terrain.x - u) * 256.0;
    let i = u32(bin) % 256u;
    let j = (i + 1u) % 256u;
    let ridge = mix(sky.ridge[i / 4u][i % 4u], sky.ridge[j / 4u][j % 4u], fract(bin));
    return ridge;
}

fn hash1(x: f32, k: f32, m: f32) -> f32 {
    return fract(sin(x * k) * m);
}

// A Swiss-plateau horizon instead of the photographed mountains: a hazy
// roofline in front of low wooded hills, the lowest clear row of sky
// fading into haze below the peaks. Heights stand on the true horizon
// (`eye`, 0.5 = eye level) however far the photo is lifted.
fn town_horizon(p: vec2f, eye: f32, shot: vec3f, warmth: f32) -> vec3f {
    let peaks = 0.566;
    let clear = 0.585;
    let edge = 0.0004;
    let x = p.x;
    let y = p.y;
    let haze_c = mix(rgb(0xc6d3ddu), rgb(0xd9b49cu), warmth);
    // A coarse level: single clouds in that row would smear into columns.
    let above = photo(vec2f(x, clear), 7.0);
    let fill = mix(above, haze_c, (1.0 - smoothstep(0.497, clear, y)) * 0.5 + 0.2);
    let sky_c = mix(fill, shot, smoothstep(peaks, clear, y));
    // Integer frequencies keep the ridge seamless across the wrap.
    let k = x * TAU;
    let roll = sin(k * 3.0 + 1.3) * 0.5 + sin(k * 7.0 + 4.1) * 0.3 + sin(k * 19.0 + 0.7) * 0.2;
    let crowns = sin(k * 613.0) * sin(k * 1499.0 + 2.0) * 0.0003;
    let ridge = ridge_height(p.x - sky.a.x);
    let hills = mix(roll * 0.0036 + 0.5066, ridge, sky.terrain.y) + crowns;
    // Half-degree lots, grouped into quarters along the ridge.
    let lot = floor(fract(x) * 720.0);
    let a = hash1(lot, 12.9898, 43758.547);
    let b = hash1(lot, 78.233, 24634.635);
    let quarter = sin(k * 5.0 + 2.0) * 0.6 + sin(k * 11.0 + 0.4) * 0.4;
    let built = a < smoothstep(-0.4, 0.5, quarter) * 0.9;
    let middle = abs(fract(x * 720.0) - 0.5) < 0.18;
    let tower = built && b > 0.93 && middle;
    let skyline = select(0.49, b * 0.0032 + 0.5012, built) + select(0.0, 0.0045, tower);
    let roofs = mix(0.49, skyline, max(sky.b.x, 1.0 - sky.terrain.y));
    let wood = mix(mix(rgb(0x4f5f43u), rgb(0x3d4236u), warmth), haze_c, 0.48);
    let walls = mix(mix(rgb(0x9d9890u), rgb(0x8a817cu), warmth), haze_c, 0.3) * (a * 0.18 + 0.88);
    let land = mix(wood, walls, 1.0 - smoothstep(roofs - edge, roofs + edge, eye));
    let top = max(hills, roofs);
    return mix(sky_c, land, 1.0 - smoothstep(top - edge, top + edge, eye));
}

fn outdoors(uv: vec2f) -> vec3f {
    let warmth = sky.a.z;
    let scenery = sky.a.w;
    let p = uv + sky.a.xy;
    let shot = photo(p, 0.0);
    var pic = shot;
    let blend = max(sky.b.x, sky.terrain.y);
    if (blend > 0.0) {
        pic = mix(shot, town_horizon(p, uv.y, shot, warmth), blend);
    }
    // Fade the photograph below the base of the hills, where the local
    // reconstruction ends: no photographed terrain on the road.
    let backdrop = pic * 1.13;
    let lowland = mix(rgb(0x798763u), backdrop, smoothstep(0.445, 0.506, p.y));
    let clarity = smoothstep(0.494, 0.546, p.y) * 0.23 + 0.72;
    let mist = mix(rgb(0xa5b6c3u), rgb(0x9c9badu), warmth);
    if (sky.b.z > 0.5) {
        return mix(mist, lowland, scenery * clarity);
    }
    let sunset = pic * vec3f(1.25, 0.85, 0.74) * (pic * 0.62 + 0.63);
    let dusk = mix(rgb(0x6e5747u), sunset, smoothstep(0.445, 0.498, p.y));
    // Recover the solar disk lost to the exposure of the LDR panorama, in
    // angular distance so it tracks the photo through turns.
    let delta = p - DISK;
    let angle = vec2f((delta.x - round(delta.x)) * TAU, delta.y * PI);
    let r2 = dot(angle, angle);
    let halo = 0.0016 / (r2 + 0.00049);
    let glint = 0.0032 / (r2 + angle.y * angle.y * 480.0 + 0.004);
    let disk = (1.0 - smoothstep(0.000065, 0.00015, r2)) * 5.0;
    let sunlit = dusk + vec3f(1.0, 0.62, 0.23) * (halo + glint) + disk;
    let contrast = smoothstep(0.47, 0.528, p.y) * 0.3 + 0.69;
    return mix(mist, mix(lowland, sunlit, warmth), scenery * mix(clarity, contrast, warmth));
}

@fragment
fn fs_env_sky(in: SkyOut) -> @location(0) vec4f {
    let far = frame.inv_view_proj * vec4f(in.ndc, 1.0, 1.0);
    let dir = normalize(far.xyz / far.w - frame.camera.xyz);
    var c: vec3f;
    if (sky.a.w < 0.5) {
        // Continuous with the ground fog, even before any textures arrive.
        let sky_t = smoothstep(0.0, 0.35, dir.y);
        c = mix(frame.fog.rgb, rgb(0xc7cee0u), sky_t);
    } else if (sky.terrain.z < 0.5 && sky.a.z < 0.5) {
        // A quiet daylight gradient and only the surveyed skyline. Match
        // the fog at the horizon, including when no position is available.
        let uv = equirect(dir);
        let air = smoothstep(0.0, 0.32, dir.y);
        c = mix(frame.fog.rgb, rgb(0x9ab9dcu), air);
        let ridge = ridge_height(uv.x);
        let hill = smoothstep(0.0, 0.008, uv.y - 0.5) * (1.0 - smoothstep(ridge - 0.001, ridge + 0.001, uv.y));
        c = mix(c, rgb(0x9bacbcu), hill * sky.terrain.y * 0.54);
    } else if (sky.b.w > 0.5) {
        c = outdoors(equirect(dir));
    } else {
        // No photo (still loading, or the browser refused it): the gradient.
        c = mix(frame.fog.rgb, sky_color(dir), sky.a.w);
    }
    c = mix(c, rgb(0x26272au), sky.b.y);
    return vec4f(finish(c), 1.0);
}
