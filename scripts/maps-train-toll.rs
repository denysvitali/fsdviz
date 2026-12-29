//! Refit the paint classifier and logistic colour model. Paste the printed
//! MODEL into crates/map-core/src/toll_photo.rs. Evaluate that copy separately.
//! mise exec -- cargo test --locked -p map-core toll_photo::training::fit -- --ignored --nocapture
//! mise exec -- cargo test --locked -p map-core toll_photo::training::held_out -- --ignored --nocapture
//!
//! Ignored tests share the production photo sampler and line finder. Both
//! use synthetic metric strips only. No downloads or training in builds.
use super::*;
use glam::DMat2;

// Fixed LCG and high 32 bits for reproducible draws.
struct Random(u64);

impl Random {
    fn draw(&mut self, low: f64, high: f64) -> f64 {
        self.0 = self.0.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
        low + (high - low) * (self.0 >> 32) as f64 / 4_294_967_296.
    }
}

#[derive(Clone, Copy, Debug)]
enum Scene {
    Solid, Dash, Oblique, Shade, Adjacent, Faint, Crisp, Haze, Boundary, Coloured, Clear,
    Gap, Blank, Car, Truck, Kerb, Shadow, Roof, Arrow, Bar, Chevron, Seam, Median, Broad,
    Joint, Fleck, Canopy, Metal,
}

const SCENES: &[Scene] = {
    use Scene::*;
    &[
        Solid, Dash, Oblique, Shade, Adjacent, Faint, Gap, Blank, Car, Truck, Kerb,
        Shadow, Roof, Arrow, Bar, Chevron, Seam, Median, Broad, Joint, Crisp, Fleck,
        Canopy, Haze, Boundary, Coloured, Clear, Metal,
    ]
};

struct Example {
    candidates: Vec<Candidate>,
    line: Option<f64>,
    yellow: bool,
}

// At most one longitudinal marking is visible at the station. Count
// wrong locations as both a miss and a false positive.
fn offset_error(line: Option<f64>, left: f64) -> Option<f64> {
    line.map(|l| (l - left).abs()).filter(|&e| e < 0.2)
}

fn example(rng: &mut Random, scene: Scene, resolution: f64) -> Example {
    use Scene::*;
    let mut draw = |a, b| rng.draw(a, b);
    let crisp = matches!(scene, Crisp | Clear);
    let along = P::from_angle(draw(0., std::f64::consts::TAU));
    let left = draw(-0.45, 0.45);
    let slope = draw(-1., 1.) * if matches!(scene, Oblique) { 0.19 } else { 0.09 };
    let curve = draw(-0.004, 0.004);
    let cast = DVec3::new(draw(-6., 11.), 0., draw(-22., 9.));
    let hazy = matches!(scene, Haze | Boundary | Coloured);
    let pavement = DVec3::splat(draw(if hazy { 135. } else { 72. }, 181.)) + cast;
    let white = DVec3::splat(draw(211., 254.)) + cast * 0.65;
    let hue = draw(0., 1.);
    let yellow = hue < 0.3;
    let blue = !yellow && (matches!(scene, Coloured) || hue < 0.48);
    let pigment = if yellow {
        DVec3::new(240., draw(180., 220.), draw(40., 140.))
    } else if blue {
        DVec3::new(draw(98., 188.), 198., 221.)
    } else { white };
    let paint = match scene {
        Crisp => pigment,
        Faint => pavement + DVec3::new(34., 32., if yellow { -10. } else { 30. }),
        _ => pavement.lerp(pigment, draw(0.5, 1.)),
    };
    // Simulate desaturation in a mosaic while retaining the luminance.
    let delta = paint - pavement;
    let fade = if crisp { 0. } else { draw(0., if blue { 0.25 } else { 0.65 }) };
    let paint = paint.lerp(pavement + (delta.x + delta.y) * 0.5, fade);
    let noise = if crisp { 0. } else { draw(0., if hazy { 3. } else { 10. }) };
    let texture = if crisp { 0. } else { draw(0., 6.) };
    let blur = match scene {
        Crisp => 0.01,
        Clear => 0.78 * resolution,
        _ if hazy => draw(1.5, 2.7) * resolution,
        _ => draw(0.65, 2.25) * resolution,
    };
    let edge = |x: f64| {
        let t = (0.5 + x / (2. * blur)).clamp(0., 1.);
        t * t * (3. - 2. * t)
    };
    let bar = |x: f64, half: f64| edge(x + half) - edge(x - half);
    let line = matches!(scene, Solid | Dash | Oblique | Shade | Faint | Adjacent |
        Crisp | Haze | Boundary | Coloured | Clear).then_some(left);
    let half = draw(0.06, if hazy { 0.20 } else { 0.17 });
    let length = draw(if matches!(scene, Dash) { 0.9 } else { 1.25 }, 2.8);
    let centre = draw(-0.75, 0.75) * length;
    let distance = draw(0.75, 2.5);
    let rib = draw(0.08, 0.2);
    let kerb = draw(0.1, 0.3);
    let sidewalk = pavement + draw(22., 70.);
    let roof = DVec3::splat(draw(120., 213.)) + cast;
    let shadow = draw(0.32, 0.65);
    let vehicle = DVec3::splat(draw(65., 249.)) + cast
        + if blue { DVec3::new(-40., 0., 60.) } else { DVec3::ZERO };
    let pitch = draw(0.8, 2.5);
    let joint = draw(4., 11.);
    let wide = draw(0.30, 0.5);
    let shadow_blue = draw(1., 17.);
    let seam = DVec3::splat(draw(45., 195.)) + DVec3::new(-6., 1., 12.);
    let neighbour = draw(0.85, 2.3);
    let direction = if draw(0., 1.) > 0.5 { 1. } else { -1. };
    let shift = match scene {
        Boundary => draw(6., 22.),
        Clear => 0.,
        _ => draw(-1., 1.).powi(3) * 13.,
    };
    let illumination = if matches!(scene, Clear) { 0. } else { draw(0., 0.14) };

    // Rasterize at the source resolution, random heading and pixel phase.
    // Approximate the sensor footprint with softened edges before sampling.
    let n = (13. / resolution).ceil() as usize;
    let origin = P::splat(n as f64 * 0.5) + P::new(draw(-0.5, 0.5), draw(-0.5, 0.5));
    let mut pixels = Vec::with_capacity(n * n);
    for j in 0..n {
        for i in 0..n {
            let p = (P::new(i as f64, j as f64) + 0.5 - origin) * resolution;
            let s = p.dot(along);
            let x = (p.dot(along.perp()) - left - s * (slope + curve * s)) * direction;
            let stripe = bar(x, half);
            let pavement = pavement + shift * (edge(x) - 0.5);
            let mut rgb = match scene {
                Solid | Oblique | Shade | Faint | Crisp | Haze | Clear => pavement.lerp(paint, stripe),
                Coloured => {
                    let ground = pavement.lerp(pigment, 0.16);
                    let q = s + 1.1 * (x.abs() - 2.5).abs();
                    let chevron = bar(q - 6. * (q / 6.).round(), 0.34) * bar(x.abs() - 2.5, 1.7);
                    ground.lerp(paint, stripe).lerp(pigment, chevron)
                }
                Boundary => {
                    let q = s + 1.25 * (x - 2.45).abs();
                    let chevron = bar(q - 5. * (q / 5.).round(), rib) * bar(x - 2.45, 1.1);
                    pavement.lerp(paint, stripe).lerp(pigment, chevron)
                }
                Adjacent => {
                    let road = pavement.lerp(paint, stripe);
                    road.lerp(vehicle, bar(s - centre, 2.2) * bar(x - neighbour - 0.8, 0.85))
                }
                Joint => pavement + joint * bar(x, rib),
                Fleck => pavement.lerp(pigment, bar(x, rib) * bar(s, length * 0.28)),
                Canopy => {
                    let cover = pavement.lerp(pavement * 0.38, edge(s - 0.1 * x));
                    cover.lerp(roof, edge(s + 0.2 * x - 0.6)).lerp(white, stripe * bar(s, rib * 3.))
                }
                Median => {
                    let shadow = bar(x + rib * 2.25, rib * 1.25);
                    pavement.lerp(pavement * 0.5, shadow).lerp(white - 15., bar(x, rib))
                }
                Broad => pavement.lerp(white, bar(x, wide)),
                Seam => {
                    let panels = seam + direction * 25. * edge(x);
                    panels.lerp(white, bar(x, kerb))
                }
                Dash => pavement.lerp(paint, stripe * bar(s - centre, length)),
                Gap => pavement.lerp(paint, stripe * (1. - bar(s, distance * 0.65))),
                Blank => pavement,
                Car | Truck => {
                    let long = matches!(scene, Truck);
                    let body = bar(x, if long { 1.15 } else { 0.9 }) * bar(s - centre, if long { 5.5 } else { 2.15 });
                    let rail = bar(x.abs() - 0.67, 0.09);
                    let hood = vehicle.lerp(white, rail);
                    let glass = if long { 0. } else { bar((s - centre).abs() - 1.2, 0.37) };
                    let road = pavement.lerp(paint, stripe);
                    road.lerp(hood.lerp(pavement * 0.5, glass), body)
                }
                Kerb => {
                    let ground = pavement.lerp(sidewalk, edge(x));
                    ground.lerp(white - 20., bar(x, kerb))
                }
                Shadow => {
                    let dark = pavement * shadow + DVec3::new(0., 2., shadow_blue);
                    dark.lerp(pavement, bar(x, rib))
                }
                Metal => {
                    let across = x - pitch * (x / pitch).round();
                    let roof = roof + DVec3::new(-12., 0., 18.);
                    roof.lerp(white - cast, bar(across, rib))
                }
                Roof => {
                    let across = x - pitch * (x / pitch).round();
                    roof.lerp(white, bar(across, rib))
                }
                Arrow => {
                    let shaft = stripe * bar(s, length);
                    let tip = bar(x, (length + 1. - s).clamp(0., 1.)) * bar(s - length - 0.4, 0.6);
                    pavement.lerp(white, shaft.max(tip))
                }
                Bar => pavement.lerp(white, bar(s - 0.2 * x, rib)),
                Chevron => {
                    let q = s + 1.3 * x.abs();
                    pavement.lerp(paint, bar(q - 3. * (q / 3.).round(), rib) * bar(x, 1.3))
                }
            };
            if matches!(scene, Shade) {
                rgb *= 1. - shadow * edge(s - 0.5 * x - centre);
            }
            rgb *= 1. + illumination * (s * 0.8 + x * 0.3).sin();
            let grain = draw(-noise, noise) + texture * (x * 2.7 + s * 1.1).sin();
            pixels.push(rgb.to_array().map(|v| (v + grain + draw(-1., 1.)).round().clamp(1., 255.) as u8));
        }
    }
    let photo = Photo::new(n, &pixels, origin, DMat2::IDENTITY / resolution, resolution, 0);
    Example { candidates: candidates(&photo, P::ZERO, along, 1.6), line, yellow }
}

impl Model {
    fn parameters(&mut self) -> impl Iterator<Item = &mut f64> {
        self.units.iter_mut().flatten().chain(&mut self.paint).chain(&mut self.yellow)
    }
}

fn add<const N: usize>(dst: &mut [f64; N], x: &[f64; N], factor: f64) {
    for (d, v) in dst.iter_mut().zip(x) { *d += factor * v; }
}

// Full-batch Adam. Cross entropy for paint on all proposals, and for
// yellow vs other paint only on correctly located lines.
fn train(data: &[(Candidate, bool, bool)]) -> Model {
    let mut rng = Random(2026);
    let mut model = Model::default();
    for p in model.parameters() { *p = rng.draw(-0.45, 0.45); }
    let mut first = Model::default();
    let mut second = Model::default();
    for step in 1..=650 {
        let mut grad = Model::default();
        for (c, line, yellow) in data {
            let h = model.hidden(c);
            let error = score(&h, &model.paint) - f64::from(*line);
            add(&mut grad.paint, &h, error);
            for (j, g) in grad.units.iter_mut().enumerate() {
                let delta = error * model.paint[j + 1] * (1. - h[j + 1].powi(2));
                add(g, &c.paint, delta);
            }
            if *line { add(&mut grad.yellow, &c.yellow, score(&c.yellow, &model.yellow) - f64::from(*yellow)); }
        }
        let rate = 0.07 * (1. - 0.99_f64.powi(step)).sqrt() / (1. - 0.9_f64.powi(step));
        for ((w, g), (m, v)) in model.parameters().zip(grad.parameters()).zip(first.parameters().zip(second.parameters())) {
            let d = *g + 0.5 * *w; // L2 penalty
            *m = 0.9 * *m + 0.1 * d;
            *v = 0.99 * *v + 0.01 * d * d;
            *w -= rate * *m / (v.sqrt() + 1e-8);
        }
    }
    for w in model.parameters() { *w = (*w * 1e5).round() / 1e5; }
    model
}

#[test]
#[ignore = "refit toll photo models"]
fn fit() {
    let mut rng = Random(725);
    let mut data = vec![];
    for &scene in SCENES {
        // Painted concrete and the dark edge of a shadow are easily
        // mistaken for stripes. Include more of those hard negatives.
        let count = if matches!(scene, Scene::Median | Scene::Shadow) { 1000 } else { 600 };
        for _ in 0..count {
            let resolution = rng.draw(0.1, 0.31);
            let Example { line, yellow, candidates } = example(&mut rng, scene, resolution);
            for c in candidates {
                let matched = offset_error(line, c.left).is_some();
                data.push((c, matched, yellow));
            }
        }
    }
    println!("{} candidates, {} lines", data.len(), data.iter().filter(|s| s.1).count());
    let model = train(&data);
    println!("const MODEL: Model = Model {{\n    units: [");
    for w in model.units { println!("        {w:?},"); }
    println!("    ],\n    paint: {:?},\n    yellow: {:?},\n}};", model.paint, model.yellow);
}

#[derive(Clone, Copy, Default, Debug)]
struct Metrics {
    hits: u32,
    misses: u32,
    false_positives: u32,
    colour_errors: u32,
    offset_error: f64,
}

impl Metrics {
    fn record(&mut self, example: &Example, found: &[Divider]) {
        let mut missed = example.line.is_some();
        for d in found {
            if let Some(error) = offset_error(example.line, d.left) {
                self.hits += 1;
                self.offset_error += error;
                self.colour_errors += u32::from(d.yellow != example.yellow);
                missed = false;
            } else {
                self.false_positives += 1;
            }
        }
        self.misses += u32::from(missed);
    }

    fn report(&self, label: &str) {
        let Self { hits, misses, false_positives, colour_errors, offset_error } = *self;
        let mae = offset_error / f64::from(hits.max(1));
        println!("{label}  TP {hits}  FP {false_positives}  missed {misses}  colour errors {colour_errors}  MAE {mae:.3} m");
    }
}

// Test the complete detector, including windows that produced no candidates.
// The fixed evaluation seed is separate from fitting and model selection.
#[test]
#[ignore = "score the checked-in model on synthetic strips"]
fn held_out() {
    let mut rng = Random(987_061);
    let mut total = Metrics::default();
    let mut by_res = [Metrics::default(); 3];
    for &scene in SCENES {
        let mut counts = Metrics::default();
        for _ in 0..250 {
            for (i, res) in [0.1, 0.2, 0.3].into_iter().enumerate() {
                let e = example(&mut rng, scene, res);
                let found = classify(&e.candidates, &MODEL);
                counts.record(&e, &found);
                by_res[i].record(&e, &found);
                total.record(&e, &found);
            }
        }
        counts.report(&format!("{scene:?}"));
    }
    for (i, counts) in by_res.iter().enumerate() {
        counts.report(&format!("{} cm", 10 * (i + 1)));
    }
    total.report("All");
    // Precision takes priority. Deliberately faint and obscured marks count
    // against recall even if the source raster preserves no paint.
    assert!(total.hits >= 50 * total.false_positives, "{total:?}");
    assert!(3 * total.hits >= 7 * total.misses, "{total:?}");
    assert!(total.offset_error < 0.035 * f64::from(total.hits), "{total:?}");
    assert!(total.hits >= 100 * total.colour_errors, "{total:?}");
}
