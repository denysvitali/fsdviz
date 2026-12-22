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
    let bright = pow((seed - 0.90) / 0.10, 6.);
    let size = max(0.0006 + 0.0007 * bright, 0.62 * pixel);
    let light = (0.13 + 1.6 * bright) * exp2(-2.2 * r * r / (size * size));
    return mix(vec3f(0.72, 0.84, 1.), vec3f(1., 0.86, 0.70), b * b) * light;
}

fn cirrus(d: vec3f) -> f32 {
    if (d.y < 0.02) {
        return 0.;
    }
    let p = d.xz / (d.y + 0.13) + frame.compass.z * vec2f(0.0021, 0.0008);
    let warp = cloud_noise(p * 0.9 + 9.) - 0.5;
    let q = vec2f(p.x * 0.75 + p.y * 0.35, p.y * 1.9 - p.x * 0.6) + warp * 1.3;
    let field = cloud_noise(q) * 0.6 + cloud_noise(q * 3.1 + 5.) * 0.4;
    return smoothstep(0.46, 0.86, field) * smoothstep(0.02, 0.17, d.y);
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
    if (dir.y > 0.) {
        let d = to_compass(dir);
        let night = frame.scenery.w;
        let cloud = cirrus(d);
        if (night > 0.02) {
            let clear = (1. - 0.85 * cloud) * smoothstep(0.015, 0.16, dir.y);
            c += stars(d, pixel) * (night * night * clear);
        }
        c = lunar(dir, c, pixel);
        let t = 0.5 + 0.5 * dot(dir, frame.solar.xyz);
        let lining = frame.glow.rgb * (0.25 + 1.5 * t * t * t * t * t * t);
        c = mix(c, frame.horizon.rgb * 1.04 + 0.12 * frame.sky.rgb + lining, (0.46 + 0.16 * smoothstep(0., 0.4, frame.glow.r)) * mix(0.65, 1., night) * cloud);
    }
    // The solar disk, veiled by the horizon's haze.
    let s = frame.solar.xyz;
    let r = length(dir - s);
    if (s.y > -0.02 && r < 0.5) {
        let veil = smoothstep(-0.004, 0.012, dir.y);
        let light = normalize(frame.sun.rgb + 1e-4);
        let disk = 1. - smoothstep(0.0125 - pixel, 0.0125 + pixel, r);
        c += light * veil * (7. * disk + 0.30 * exp2(-r * 34.) + 0.10 * exp2(-r * 10.));
    }
    // A long gradient needs less than one 8-bit step of noise.
    let noise = cloud_hash(in.clip.xy) - 0.5;
    return vec4f(finish(c) + noise / 255., 1.);
}
