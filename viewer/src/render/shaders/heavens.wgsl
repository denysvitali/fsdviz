// The recorded sky's small lights over scene.wgsl's `heavens` gradient.

fn sky_hash(p: vec3f) -> f32 {
    let q = fract(p * 0.1031);
    let r = q + dot(q, q.zyx + 31.32);
    return fract((r.x + r.y) * r.z);
}

// Scene ray to east, up, north: stars and clouds keep their bearing
// while the car turns.
fn to_compass(d: vec3f) -> vec3f {
    let c = frame.compass.x;
    let s = frame.compass.y;
    return vec3f(d.x * s - d.z * c, d.y, -d.x * c - d.z * s);
}

// One star at most per cell of a sphere of cubes.
fn stars(d: vec3f, pixel: f32) -> vec3f {
    let scale = 92.;
    let p = d * scale;
    let cell = floor(p);
    let seed = sky_hash(cell);
    if (seed < 0.90) {
        return vec3f(0.);
    }
    let a = sky_hash(cell + 17.3);
    let b = sky_hash(cell + 41.7);
    let at = cell + 0.25 + 0.5 * vec3f(a, b, fract(a * 7.7 + b * 3.1));
    let r = length(cross(d, at)) / scale;
    // Magnitudes: a few bright, most faint. Below a pixel dim, don't shrink.
    let bright = pow(max(seed - 0.90, 0.) / 0.10, 6.);
    let size = max(0.0006 + 0.0007 * bright, 0.62 * pixel);
    let light = (0.13 + 1.6 * bright) * exp2(-2.2 * r * r / (size * size));
    return mix(vec3f(0.72, 0.84, 1.), vec3f(1., 0.86, 0.70), b * b) * light;
}

// Ice cloud far above the cumulus: fibres combed along the wind, in
// patches. `pixel` fades what would alias where the sheet flattens.
fn cirrus(d: vec3f, pixel: f32) -> f32 {
    if (d.y < 0.02) {
        return 0.;
    }
    let depth = 1. / (d.y + 0.16);
    let p = d.xz * depth + frame.compass.z * vec2f(0.0006, 0.0002);
    let warp = cloud_noise(p * 0.8 + 9.) - 0.5;
    let q = vec2f(p.x * 0.80 + p.y * 0.60, p.y * 0.80 - p.x * 0.60) + warp * vec2f(0.5, 0.9);
    let patches = cloud_noise(q * vec2f(0.55, 0.9) + 3.);
    let fibres = cloud_noise(q * vec2f(0.9, 4.3)) * 0.6
        + mix(0.5, cloud_noise(q * vec2f(2.1, 11.) + 5.), 1. - smoothstep(0.2, 0.5, pixel * depth * depth * 11.)) * 0.4;
    return smoothstep(0.38, 0.85, patches) * smoothstep(0.22, 0.85, fibres) * smoothstep(0.03, 0.22, d.y);
}

// Cumulus stand on one condensation level, so farther rows sit lower and
// smaller: each row halves the elevation and doubles the count around the
// compass. A cell holds one cloud at most, drawn from the side as a heap on a
// flat base, which keeps its shape down at the horizon where a flat sheet
// would smear into streaks.
const LOWEST_ROW: f32 = 0.036;
const LOWEST_CELLS: f32 = 44.;

// Billows about 0 on average, round on the outside and creased between.
fn billows(q: vec2f, fine: f32) -> f32 {
    // Each octave is turned, or the lattice shows as upright creases.
    let r = vec2f(0.8 * q.x + 0.6 * q.y, 0.8 * q.y - 0.6 * q.x);
    let broad = cloud_noise(q * 1.7) - 0.5;
    let puffs = abs(2. * cloud_noise(r * 3.9 + 7.3) - 1.) - 0.35;
    let curls = abs(2. * cloud_noise(vec2f(r.x + 0.5 * r.y, r.y - 0.5 * r.x) * 8.2 + 2.1) - 1.) - 0.35;
    return 0.85 * broad + 0.34 * puffs + 0.17 * fine * curls;
}

// Radiance and coverage of the cloud in `row` along the ray, if any. `sun`
// is the light's direction as seen facing the ray: right, up, behind us.
fn cumulus(d: vec3f, azimuth: f32, row: f32, sun: vec3f, behind: vec3f, pixel: f32) -> vec4f {
    let scale = exp2(row);
    let cells = floor(LOWEST_CELLS / scale + 0.5);
    let around = fract(azimuth / (2. * PI) + frame.compass.z * 6e-6 + row * 0.37) * cells;
    let cell = floor(around);
    let seed = vec2f(cell + 3.7, row * 19. + 11.3);
    let a = cloud_hash(seed);
    let b = cloud_hash(seed + 31.7);
    // None in a clear sky, as many as fit from a third on.
    if (a > 0.72 * smoothstep(0., 0.35, frame.weather.x)) {
        return vec4f(0.);
    }
    let size = fract(a * 13.7 + b * 3.1);
    let base = LOWEST_ROW * scale * (1. + 0.65 * b);
    // Half the width, as an angle, and the height over it.
    let wide = 2. * PI / cells * (0.10 + 0.19 * size);
    let tall = base * (0.16 + 0.22 * size + 0.14 * fract(b * 7.3));
    let x = (around - cell - 0.5 + 0.45 * (1. - size) * (fract(a * 29.3) - 0.5)) * 2. * PI / cells / wide;
    let y = (d.y - base) / tall;
    if (x * x > 2.1 || y < -0.12 || y > 1.5) {
        return vec4f(0.);
    }
    let q = vec2f(x, y * tall / wide) + 40. * vec2f(a, b);
    let aa = pixel / wide;
    let fine = 1. - smoothstep(0.03, 0.09, aa);
    let relief = billows(q, fine);
    let up = max(y, 0.);
    let body = 0.86 - x * x - up * up * (0.7 + 0.5 * up) + relief;
    // The base is level but not ruled.
    let foot = smoothstep(-0.10, 0.10 + aa * wide / tall, y + 0.16 * relief);
    let cover = smoothstep(0., 0.30 + 2. * aa, body) * foot;
    if (cover <= 0.) {
        return vec4f(0.);
    }
    // Puffs shade what lies away from the sun, the heap itself does more.
    let slope = relief - billows(q + sun.xy * 0.16, fine);
    let thick = smoothstep(0.1, 1.1, body);
    let facing = x * sun.x * 0.44 + (up - 0.32) * (0.34 + 0.38 * sun.y) + 0.34 * sun.z;
    let light = saturate(0.54 + facing + 1.30 * slope) * (1. - 0.42 * thick * saturate(-sun.z));
    let shade = frame.sky.rgb * 0.48 + frame.horizon.rgb * (0.18 + 0.18 * light) + frame.ground.rgb * 0.08 * (1. - up) + city_glow(d) * 1.4;
    // Crisp sunlit warm-white cumulus tops against cool-blue shadowed bases.
    var c = shade + frame.sun.rgb * (0.175 * light * (0.32 + 0.68 * light)) + frame.glow.rgb * (0.04 + 0.30 * light * light);
    // Light leaks through the thin rim around the sun.
    let forward = saturate(-sun.z);
    let f4 = forward * forward * forward * forward;
    c += frame.sun.rgb * (0.085 * f4 * f4 * (1. - thick));
    // Kilometres of air: keep mid-altitude cumulus bright and sculptural.
    return vec4f(mix(behind, c, smoothstep(0.012, 0.15, base) * 0.78 + 0.22), cover);
}

// A closed sheet, darker where it hangs low. It hides sun, moon and stars.
fn stratus(dir: vec3f) -> vec3f {
    let grey = heavens(dir);
    if (dir.y <= 0.) {
        return grey;
    }
    let d = to_compass(dir);
    let p = d.xz / (d.y + 0.14) + frame.compass.z * vec2f(0.0011, 0.0004);
    let sheet = dot(noise_octaves(p * 0.45), vec2f(0.7, 0.3)) + 0.4 * (cloud_noise(p * 4.1) - 0.5);
    return grey * (1. + 0.42 * (sheet - 0.5) * smoothstep(0.02, 0.3, dir.y));
}

struct Clouds {
    light: vec3f,
    cover: f32,
}

// Two rows can overlap: the nearer stands higher and in front.
fn heaps(d: vec3f, behind: vec3f, pixel: f32) -> Clouds {
    var out = Clouds(vec3f(0.), 0.);
    if (d.y < LOWEST_ROW * 0.9 || d.y > 0.8) {
        return out;
    }
    let flat = normalize(d.xz);
    let azimuth = atan2(flat.y, flat.x);
    // The sun at its drawn height, the moon once it carries the light.
    let toward = to_compass(select(frame.solar.xyz, frame.to_sun.xyz, frame.scenery.w > 0.8));
    let sun = vec3f(dot(toward.xz, vec2f(-flat.y, flat.x)), toward.y, -dot(toward, d));
    let row = floor(log2(d.y / (LOWEST_ROW * 0.95)));
    for (var i = 0; i < 2; i++) {
        let at = row - f32(i);
        if (at >= 0. && at < 4. && out.cover < 0.98) {
            let cloud = cumulus(d, azimuth, at, sun, behind, pixel);
            let seen = cloud.a * (1. - out.cover);
            out.light += cloud.rgb * seen;
            out.cover += seen;
        }
    }
    return out;
}

// The lunar disk, four times its real size: a sphere lit from the sun's
// side by the recorded phase, with the maria.
fn lunar(dir: vec3f, sky: vec3f, pixel: f32) -> vec3f {
    let m = frame.moon.xyz;
    let along = dot(dir, m);
    if (along < 0.9 || m.y < -0.02) {
        return sky;
    }
    let phase = frame.moon.w;
    let radius = 0.0185;
    let off = (dir - m * along) / radius;
    let d = length(off);
    let halo = (0.045 * exp2(-d * 0.55) + 0.020 * exp2(-d * 0.14)) * phase;
    var out = sky + vec3f(0.66, 0.78, 1.) * halo * frame.scenery.w;
    let disk = 1. - smoothstep(1. - pixel / radius, 1. + pixel / radius, d);
    if (disk > 0.) {
        let n = off - m * sqrt(max(0., 1. - d * d));
        let limb = normalize(frame.solar.xyz - m * dot(frame.solar.xyz, m) + vec3f(1e-5));
        let cos_i = 2. * phase - 1.;
        let l = limb * sqrt(max(0., 1. - cos_i * cos_i)) - m * cos_i;
        let lit = smoothstep(-0.04, 0.22, dot(n, l));
        let side = normalize(cross(m, vec3f(0., 1., 0.)));
        let at = vec2f(dot(off, side), dot(off, cross(side, m)));
        let maria = smoothstep(0.42, 0.68, cloud_noise(at * 1.9 + 3.7) * 0.7 + cloud_noise(at * 5.3) * 0.3);
        let surface = vec3f(1.12, 1.08, 0.98) * (1. - 0.34 * maria);
        // A pale daytime moon stays behind the blue.
        out = mix(out, max(out, mix(out * 1.25, surface, 0.35 + 0.65 * frame.scenery.w)), disk * lit);
    }
    return out;
}

@fragment
fn fs_heavens(in: SkyOut) -> @location(0) vec4f {
    let far = frame.inv_view_proj * vec4f(in.ndc, 1., 1.);
    let dir = normalize(far.xyz / far.w - frame.camera.xyz);
    let pixel = length(fwidth(dir));
    var c = heavens(dir);
    var heap = Clouds(vec3f(0.), 0.);
    var veil = 0.;
    if (dir.y > 0.) {
        let air = c;
        let d = to_compass(dir);
        let night = frame.scenery.w;
        veil = cirrus(d, pixel);
        heap = heaps(d, air, pixel);
        if (night > 0.02 && heap.cover < 0.98) {
            let clear = (1. - 0.75 * veil) * smoothstep(0.015, 0.16, dir.y);
            c += stars(d, pixel) * (night * night * clear);
        }
        c = lunar(dir, c, pixel);
        let t = 0.5 + 0.5 * dot(dir, frame.solar.xyz);
        let t4 = t * t * t * t;
        let ice = frame.horizon.rgb * 0.80 + frame.sky.rgb * 0.30 + frame.glow.rgb * (0.30 + 1.2 * t4 * t4);
        c = mix(c, ice, veil * mix(0.55, 0.30, night));
    }
    // The solar disk in its aureole, reddened and dimmed by the haze below.
    let s = frame.solar.xyz;
    let r = length(dir - s);
    if (s.y > -0.02 && r < 0.6) {
        let clear = smoothstep(-0.004, 0.012, dir.y) * (1. - 0.5 * veil);
        let light = normalize(frame.sun.rgb + 1e-4);
        let disk = 1. - smoothstep(0.0105 - pixel, 0.0105 + pixel, r);
        // Forward scatter falls off like one over the angle, not like a ball.
        let aureole = max(0.0085 / (r + 0.016) - 0.0138, 0.);
        c += light * clear * (7. * disk + aureole);
    }
    c = c * (1. - heap.cover) + heap.light;
    c = mix(c, stratus(dir), overcast());
    // A long gradient needs less than one 8-bit step of noise.
    let noise = cloud_hash(in.clip.xy) - 0.5;
    return vec4f(finish(c) + noise / 255., 1.);
}
