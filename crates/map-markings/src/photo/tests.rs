//! Synthetic photos of streets: the detectors see them through the same
//! resampling as real ones.
use super::{ridges, stop, zebra, Patch};
use crate::track::Spot;
use map_core::{Photo, P};

/// Small and good enough: xorshift.
struct Dice(u64);

impl Dice {
    fn roll(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    fn within(&mut self, from: f64, to: f64) -> f64 {
        from + (to - from) * self.roll()
    }
}

type Rgb = [f64; 3];
type Scene = fn(f64, f64) -> Rgb;

/// The photo of a scene given in road coordinates, `half` metres around.
fn photograph(half: f64, resolution: f64, heading: f64, dice: &mut Dice, scene: impl Fn(f64, f64) -> Rgb) -> (Photo, Spot) {
    let spot = Spot { at: P::new(dice.roll(), dice.roll()), along: P::from_angle(heading) };
    let n = (2. * half / resolution) as usize;
    // Samples per pixel's edge, 5 cm apart.
    let fine = (resolution / 0.05).round() as usize;
    let mut rgb: Vec<Rgb> = Vec::with_capacity(n * n);
    for i in 0..n * n {
        let mut sum = [0.; 3];
        for s in 0..fine * fine {
            let q = P::new((i % n) as f64, (i / n) as f64) + (P::new((s % fine) as f64, (s / fine) as f64) + 0.5) / fine as f64;
            let d = P::new(q.x * resolution - half, half - q.y * resolution) - spot.at;
            let c = scene(d.dot(spot.along), d.dot(spot.along.perp()));
            for k in 0..3 { sum[k] += c[k] / (fine * fine) as f64; }
        }
        rgb.push(sum);
    }
    // Compression: colour is coarser than brightness. Then the sensor's noise.
    let colour: Vec<Rgb> = (0..n * n).map(|i| {
        let (x, y) = (i % n / 2 * 2, i / n / 2 * 2);
        let block = [(x, y), (x + 1, y), (x, y + 1), (x + 1, y + 1)].map(|(x, y)| rgb[y.min(n - 1) * n + x.min(n - 1)]);
        std::array::from_fn(|k| block.iter().map(|b| b[k] - (b[0] + b[1] + b[2]) / 3.).sum::<f64>() / 4.)
    }).collect();
    let pixels: Vec<[u8; 3]> = rgb.iter().zip(&colour).map(|(c, tint)| {
        let light = c.iter().sum::<f64>() / 3. + dice.within(-5., 5.);
        std::array::from_fn(|k| (light + tint[k] + dice.within(-2., 2.)).clamp(1., 255.) as u8)
    }).collect();
    let matrix = glam::DMat2::from_diagonal(P::new(1. / resolution, -1. / resolution));
    let photo = Photo::new(n, &pixels, P::splat(n as f64 / 2.), matrix, resolution, 0);
    (photo, spot)
}

#[derive(Clone, Debug)]
struct Street {
    width: f64,
    resolution: f64,
    heading: f64,
    yellow: bool,
    count: usize,
    pitch: f64,
    along: f64,
    left: f64,
    slope: f64,
    skew: f64,
    length: f64,
    /// Bars under a car or worn off.
    missing: Vec<usize>,
    /// 1 fresh, 0 gone.
    paint: f64,
    /// Everything on that side of an oblique edge is in the shade.
    shade: Option<f64>,
    red: bool,
    car: Option<[f64; 2]>,
}

impl Default for Street {
    fn default() -> Self {
        Self {
            width: 7., resolution: 0.1, heading: 0.4, yellow: true, count: 7, pitch: 1., along: 0.6, left: 0., slope: 0., skew: 0., length: 4.,
            missing: vec![], paint: 0.8, shade: None, red: false, car: None,
        }
    }
}

impl Street {
    fn colour(&self, along: f64, left: f64) -> Rgb {
        let half = self.width / 2.;
        let mut c = if left.abs() > half + 2. { [96., 110., 78.] } else if left.abs() > half + 0.15 { [150., 148., 144.] } else if left.abs() > half { [176., 174., 170.] } else { [104., 106., 108.] };
        let y = along - self.along;
        let x = left - self.left - self.slope * y;
        let i = x / self.pitch + (self.count - 1) as f64 / 2.;
        let k = i.round();
        let within = (y - self.skew * (left - self.left)).abs() < self.length / 2.;
        if self.red && within && left.abs() < half { c = [150., 78., 70.]; }
        if within && k >= 0. && k < self.count as f64 && (i - k).abs() * self.pitch < 0.25 && !self.missing.contains(&(k as usize)) {
            let ink = if self.yellow { [226., 184., 52.] } else { [226., 226., 224.] };
            for j in 0..3 { c[j] += (ink[j] - c[j]) * self.paint; }
        }
        if let Some([a, b]) = self.car {
            if (along - a).abs() < 2.2 && (left - b).abs() < 0.9 { c = if (along - a).abs() < 1. { [40., 42., 48.] } else { [186., 30., 34.] }; }
        }
        if self.shade.is_some_and(|edge| along * 0.4 + left < edge) { c = [c[0] * 0.33, c[1] * 0.37, c[2] * 0.45]; }
        c
    }

    fn look(&self, dice: &mut Dice) -> Option<zebra::Zebra> {
        find(self.width, self.resolution, self.heading, self.yellow, dice, |a, l| self.colour(a, l))
    }

    fn random(dice: &mut Dice, resolution: f64) -> Self {
        let width = dice.within(5.5, 13.);
        let pitch = dice.within(0.95, 1.12);
        let count = ((width - 0.2) / pitch) as usize;
        let hidden = if dice.roll() < 0.25 { vec![(dice.roll() * count as f64) as usize] } else { vec![] };
        let spare = (width - 0.4 - count as f64 * pitch + pitch - 0.5).max(0.) / 2.;
        let oblique = dice.roll() < 0.3;
        Self {
            width, resolution, heading: dice.within(0., std::f64::consts::TAU), yellow: dice.roll() < 0.5, count, pitch,
            along: dice.within(-2., 2.), left: dice.within(-spare, spare),
            slope: if oblique { dice.within(-0.18, 0.18) } else { 0. }, skew: if oblique { dice.within(-0.25, 0.25) } else { 0. },
            length: dice.within(3., 5.), missing: if count > 5 { hidden } else { vec![] }, paint: dice.within(0.4, 1.),
            shade: match (dice.roll() * 10.) as u32 { 0 => Some(99.), 1..=3 => Some(dice.within(-2., 2.)), _ => None },
            red: false, car: (dice.roll() < 0.15).then(|| [dice.within(-4., 4.), dice.within(1., 2.)]),
        }
    }
}

fn find(width: f64, resolution: f64, heading: f64, yellow: bool, dice: &mut Dice, scene: impl Fn(f64, f64) -> Rgb) -> Option<zebra::Zebra> {
    let reach = [zebra::ALONG, width / 2. + zebra::BESIDE];
    let (photo, spot) = photograph(reach[0].hypot(reach[1]) + 1.5, resolution, heading, dice, scene);
    let patch = Patch::of(&photo, spot, reach);
    assert!(patch.known() > 0.99);
    if yellow { zebra::find(&patch, width / 2. + 0.48, true) } else { zebra::find_on_red(&patch, width / 2. + 0.48) }
}

/// Things that look like a zebra to a naive detector.
fn decoys() -> Vec<(&'static str, Scene)> {
    const ROAD: Rgb = [104., 106., 108.];
    fn beat(x: f64, pitch: f64) -> f64 { (x / pitch - (x / pitch).round()).abs() * pitch }
    vec![
        ("bare asphalt", |_, _| ROAD),
        ("tiled roof", |a, l| if beat(l, 1.) < 0.25 && beat(a, 0.4) < 0.17 { [198., 120., 92.] } else { [120., 66., 50.] }),
        ("ribbed roof", |_, l| if beat(l, 1.) < 0.25 { [214., 214., 210.] } else { [112., 112., 112.] }),
        ("parked cars", |a, l| if beat(l, 2.6) < 0.9 && a.abs() < 2.2 { [225., 226., 228.] } else { ROAD }),
        ("cars in a row", |a, l| if beat(a, 5.8) < 2.2 && (l - 2.4).abs() < 0.9 { [220., 222., 226.] } else { ROAD }),
        ("railing's shadow", |a, l| if a.abs() < 1.1 && beat(l, 0.13) < 0.03 || (a.abs() - 1.1).abs() < 0.05 { [44., 48., 60.] } else { ROAD }),
        ("fence posts", |a, l| if beat(l, 1.) < 0.05 && a.abs() < 1.5 { [214., 214., 210.] } else { ROAD }),
        ("lone arrow", |a, l| if l.abs() < 0.1 && a.abs() < 2.6 || (0.8..2.8).contains(&a) && l.abs() < (2.8 - a) * 0.22 { [226., 226., 224.] } else { ROAD }),
        ("white van", |a, l| if a.abs() < 2.7 && l.abs() < 1. { [240., 241., 243.] } else { ROAD }),
        ("kerbs", |_, l| if (l.abs() - 3.).abs() < 0.12 || (l.abs() - 5.).abs() < 0.1 { [190., 188., 184.] } else { ROAD }),
        ("lane lines", |a, l| if l.abs() < 0.08 && a.rem_euclid(9.) < 3. || (l.abs() - 3.).abs() < 0.08 { [226., 226., 224.] } else { ROAD }),
        ("paving", |a, l| if beat(l, 1.) < 0.05 || beat(a, 0.5) < 0.04 { [92., 88., 84.] } else { [158., 150., 142.] }),
        ("yellow leaves", |a, l| if (a * 3.1).sin() * (l * 4.3 + a).sin() > 0.4 { [180., 150., 60.] } else { ROAD }),
        ("bay lines", |a, l| if beat(l, 2.5) < 0.06 && a.abs() < 2.5 { [226., 226., 224.] } else { ROAD }),
    ]
}

#[test]
fn zebras_are_measured() {
    let mut dice = Dice(7);
    println!("resolution  recall  count  place m (90 %)");
    for resolution in [0.1, 0.15, 0.2, 0.25] {
        let (mut found, mut right, mut off) = (0, 0, vec![]);
        const N: usize = 50;
        for _ in 0..N {
            let street = Street::random(&mut dice, resolution);
            let Some(z) = street.look(&mut dice) else {
                if std::env::var_os("SHOW").is_some() { println!("missed {street:?}"); }
                continue;
            };
            found += 1;
            // Nobody can tell that a bar at the end is missing.
            let count = street.count - street.missing.iter().filter(|&&m| m == 0 || m + 1 == street.count).count();
            right += usize::from(z.count == count);
            off.push((z.along - street.along).hypot(z.middle() - street.left));
            assert!((0. ..=1.).contains(&z.confidence));
            if std::env::var_os("SHOW").is_some() && z.count != count { println!("{} for {street:?}", z.count); }
        }
        off.sort_by(f64::total_cmp);
        let worst = off[off.len() * 9 / 10];
        println!("{resolution:>10} {:>6.0}% {:>5.0}% {worst:>8.2}", 100. * found as f64 / N as f64, 100. * right as f64 / found as f64);
        assert!(found * 100 >= 80 * N && right * 100 >= 85 * found && worst < 0.65, "{resolution}: {found} {right} {worst}");
    }
}

#[test]
fn decoys_are_not_zebras() {
    let mut dice = Dice(11);
    for (name, scene) in decoys() {
        for resolution in [0.1, 0.25] {
            for (heading, width) in [(0., 7.), (0.7, 6.), (2.1, 9.)] {
                for yellow in [true, false] {
                    let z = find(width, resolution, heading, yellow, &mut dice, scene);
                    assert!(z.is_none(), "{name} at {resolution} m: {z:?}");
                }
            }
        }
    }
    let mut street = Street { yellow: false, ..Default::default() };
    assert!(find(7., 0.1, 0.4, true, &mut dice, |a, l| street.colour(a, l)).is_none(), "white isn't yellow");
    // Two bars are no crossing.
    street.missing = vec![0, 1, 2, 5, 6];
    assert!(street.look(&mut dice).is_none());
}

#[test]
fn a_zebras_details_are_read() {
    let mut dice = Dice(3);
    let z = Street { count: 8, width: 9., pitch: 1.1, slope: 0.09, skew: 0.12, ..Default::default() }.look(&mut dice).unwrap();
    assert_eq!(z.count, 8);
    for (is, should, by) in [(z.spacing, 1.1, 0.03), (z.slope, 0.09, 0.03), (z.skew, 0.12, 0.05), (z.length, 4., 0.4), (z.along, 0.6, 0.2), (z.width.unwrap(), 0.5, 0.12)] {
        assert!((is - should).abs() < by, "{is} {should} {z:?}");
    }
    let mut street = Street { yellow: false, red: true, ..Default::default() };
    assert!(street.look(&mut dice).unwrap().red);
    street.red = false;
    assert!(!street.look(&mut dice).unwrap().red);
    // More certain in the sun than worn and half in the shade.
    let clear = Street::default().look(&mut dice).unwrap().confidence;
    let worn = Street { paint: 0.35, shade: Some(0.), missing: vec![2], ..Default::default() }.look(&mut dice).map_or(0., |z| z.confidence);
    assert!(clear > 0.9 && worn < clear, "{clear} {worn}");
}

#[test]
fn stop_lines_span_a_lane() {
    let mut dice = Dice(5);
    let street = Street { along: 0., skew: 0.06, yellow: false, ..Default::default() };
    let mut see = |sign: f64, resolution: f64, line: &dyn Fn(f64, f64) -> Option<Rgb>| {
        let (photo, spot) = photograph(19., resolution, 1.1, &mut dice, |a, l| line(a, l).unwrap_or(street.colour(a, l)));
        let patch = Patch::of(&photo, spot, [stop::ALONG, 4.]);
        let before = |a: f64, l: f64| -sign * (a - 0.06 * l) - 2.;
        (stop::find(&patch, [-3.5, -0.1], &before), stop::clear(&patch, [-3.5, -0.1], &before))
    };
    const WHITE: Rgb = [222., 222., 220.];
    for resolution in [0.1, 0.2] {
        let line = |a: f64, l: f64| ((a + 8.2 - 0.08 * l).abs() < 0.25 && l < 0.).then_some(WHITE);
        let (found, _) = see(1., resolution, &line);
        let [s] = found[..] else { panic!("{found:?}") };
        assert!((s.along + 8.2).abs() < 0.12 && (s.skew - 0.08).abs() < 0.04 && (s.thickness - 0.5).abs() < 0.2 && !s.yellow, "{s:?}");
        assert!(see(-1., resolution, &line).0.is_empty());
        // One lane's own line, and a yellow one behind it.
        let (two, _) = see(1., resolution, &|a, l| if (a + 5.).abs() < 0.25 && l < -1. { Some(WHITE) } else if (a + 9.).abs() < 0.25 && l < 0. { Some([226., 184., 52.]) } else { None });
        assert!(two.len() == 2 && two.iter().filter(|s| s.yellow).count() == 1, "{two:?}");
        // An arrow's worth of paint, the edge of a shadow, a van.
        for (paint, open) in [((|a, l| ((a + 4.2).abs() < 0.25 && (-2.4..-1.4).contains(&l)).then_some(WHITE)) as fn(f64, f64) -> Option<Rgb>, true),
            (|a, _| (a < -4.).then_some([34., 38., 48.]), false), (|a, l| ((a + 6.).abs() < 2.6 && (-2.8..-0.7).contains(&l)).then_some([240., 241., 243.]), false), (|_, _| None, true)] {
            let (found, clear) = see(1., resolution, &paint);
            assert!(found.is_empty() && (clear > 0.6) == open, "{found:?} {clear}");
        }
    }
}

/// A line of a made-up road: its offset at the middle, drift per metre, paint
/// and gap.
#[derive(Clone, Copy, Debug)]
struct Stroke {
    yellow: bool,
    left: f64,
    drift: f64,
    dash: Option<[f64; 3]>,
}

impl Stroke {
    fn paints(&self, a: f64) -> bool {
        self.dash.is_none_or(|[on, off, phase]| (a - phase).rem_euclid(on + off) < on)
    }
}

/// 80 m of a wide road, as `lines` sees it from 40 m before the middle.
fn drive(strokes: &[Stroke], resolution: f64, dice: &mut Dice, over: impl Fn(f64, f64, Rgb) -> Rgb) -> (ridges::Strip, Vec<ridges::Line>) {
    let heading = dice.within(0., 6.);
    let (photo, spot) = photograph(42., resolution, heading, dice, |a, l| {
        if l.abs() > 8. { return [0.; 3]; }
        let mut c = if l.abs() > 6.2 { [150., 148., 144.] } else if l.abs() > 6. { [176., 174., 170.] } else { [104., 106., 108.] };
        for s in strokes {
            if (l - s.left - s.drift * a).abs() < 0.075 && s.paints(a) { c = if s.yellow { [212., 176., 66.] } else { [206., 206., 204.] }; }
        }
        over(a, l, c)
    });
    let strip = ridges::Strip::new(0., 80., 6.3, None, |s, l| photo.at(spot.point(s - 40., l)));
    let lines = strip.lines(&|_, _, _| false, &|_| false, &|_, _, _| false);
    (strip, lines)
}

#[test]
fn all_lines_of_a_wide_road_are_found() {
    let mut dice = Dice(21);
    println!("resolution  recall  precision, by metres of paint");
    for resolution in [0.1, 0.2] {
        let (mut there, mut met, mut drawn, mut right) = (0, 0, 0, 0);
        for round in 0..12 {
            let count = 2 + round % 4;
            let mut strokes: Vec<Stroke> = (0..count).map(|i| {
                let styles = [None, Some([3., 6.]), Some([3., 3.]), Some([1., 1.]), Some([6., 3.]), None];
                let dash = styles[(dice.roll() * 6.) as usize].map(|d| [d[0], d[1], dice.within(0., 9.)]);
                Stroke { yellow: dice.roll() < 0.4, left: -4.6 + 9.2 * (i as f64 + 0.5) / count as f64, drift: dice.within(-0.015, 0.015), dash }
            }).collect();
            // White and yellow side by side.
            if round % 3 == 0 { strokes.push(Stroke { yellow: !strokes[0].yellow, left: strokes[0].left - 0.34, dash: None, ..strokes[0] }); }
            let cars: Vec<[f64; 2]> = (0..round % 3).map(|_| [dice.within(-35., 35.), dice.within(-4., 4.)]).collect();
            let shade = (round % 4 == 1).then(|| dice.within(-3., 3.));
            let (_, lines) = drive(&strokes, resolution, &mut dice, |a, l, c| {
                let c = if cars.iter().any(|q| (a - q[0]).abs() < 2.2 && (l - q[1]).abs() < 0.9) { if (a * 0.8).sin() > 0. { [186., 30., 34.] } else { [40., 42., 48.] } } else { c };
                if shade.is_some_and(|e| a * 0.3 + l < e) { [c[0] * 0.33, c[1] * 0.37, c[2] * 0.45] } else { c }
            });
            let painted = |l: &ridges::Line, s: f64| l.pieces.iter().any(|p| p.from - 0.3 <= s && s <= p.to + 0.3);
            for s in (10..160).map(|i| f64::from(i) * 0.5 - 2.) {
                let a = s - 40.;
                for t in strokes.iter().filter(|t| t.paints(a)) {
                    if cars.iter().any(|q| (a - q[0]).abs() < 2.4 && (t.left + t.drift * a - q[1]).abs() < 1.1) { continue; }
                    there += 1;
                    met += i32::from(lines.iter().any(|l| l.yellow == t.yellow && l.covers(s) && (l.left(s) - t.left - t.drift * a).abs() < 0.16 && painted(l, s)));
                }
                for l in lines.iter().filter(|l| l.pieces.iter().any(|p| p.from + 0.3 < s && s < p.to - 0.3)) {
                    drawn += 1;
                    right += i32::from(strokes.iter().any(|t| l.yellow == t.yellow && (l.left(s) - t.left - t.drift * a).abs() < 0.16 && t.paints(a)));
                }
            }
            if std::env::var_os("SHOW").is_some() {
                println!("{round} {resolution} cars {cars:?} shade {shade:?}");
                for t in &strokes { println!("   is {t:?}"); }
                for l in &lines { println!("   got yellow {} {:.2}..{:.2} {} pieces, {:?}", l.yellow, l.left(5.), l.left(75.), l.pieces.len(), l.pieces.iter().take(3).map(|p| [p.from as i32, p.to as i32]).collect::<Vec<_>>()); }
            }
        }
        let share = |a: i32, b: i32| 100 * a / b.max(1);
        println!("{resolution:>10} {:>6}% {:>8}%", share(met, there), share(right, drawn));
        assert!(share(met, there) >= 85 && share(right, drawn) >= 93);
    }
}

#[test]
fn what_only_resembles_a_line() {
    let mut dice = Dice(31);
    type Scene = fn(f64, f64, Rgb) -> Rgb;
    let scenes: [(&str, Scene); 8] = [
        ("bare", |_, _, c| c),
        ("seam", |_, l, c| if (l - 1.).abs() < 0.06 { [70., 70., 72.] } else { c }),
        ("patch", |_, l, c| if l > 1. { [132., 133., 134.] } else { c }),
        ("kerb", |_, l, c| if (l - 4.).abs() < 0.1 { [182., 180., 176.] } else if l > 4. { [146., 144., 140.] } else { c }),
        ("queue of cars", |a, l, c| if a.rem_euclid(6.5) < 4.5 && (l - 2.).abs() < 0.9 { if (l - 2.).abs() > 0.75 { [190., 192., 196.] } else { [60., 62., 70.] } } else { c }),
        ("arrows", |a, l, c| if a.rem_euclid(24.) < 5. && l.abs() < 0.1 { [206., 206., 204.] } else { c }),
        ("lettering", |a, l, c| if (0. ..2.).contains(&a) && (l * 2.).rem_euclid(1.) < 0.25 && l.abs() < 1. { [206., 206., 204.] } else { c }),
        ("tree", |a, l, c| if (a * 2.1).sin() * (l * 3.3 + a).sin() > 0.2 { [60., 84., 44.] } else { c }),
    ];
    for (name, over) in scenes {
        for resolution in [0.1, 0.2] {
            let (strip, lines) = drive(&[], resolution, &mut dice, over);
            assert!(lines.is_empty(), "{name} at {resolution}: {lines:?}");
            if name == "bare" { assert!(strip.clear(20., 60., 0., false) > 0.95); }
            if name == "tree" { assert!(strip.clear(20., 60., 0., false) < 0.6); }
        }
    }
}

#[test]
fn sun_between_shadows_is_no_line() {
    let mut dice = Dice(31);
    for resolution in [0.1, 0.2] {
        let (_, lines) = drive(&[], resolution, &mut dice, |a, l, c| if (l - 1. - a * 0.02).abs() > 0.12 && l.abs() < 5. { c.map(|v| v * 0.36) } else { c });
        assert!(lines.is_empty(), "{resolution}: {lines:?}");
    }
}

#[test]
fn yellow_shows_in_the_shade_and_orange_is_temporary() {
    let mut dice = Dice(41);
    let line = Stroke { yellow: true, left: 1., drift: 0., dash: None };
    // At 0.2 m compression blurs the tint, and yellow in the shade reads as white.
    let (_, lines) = drive(&[line], 0.1, &mut dice, |_, l, c| if l < 5. { [c[0] * 0.33, c[1] * 0.37, c[2] * 0.45] } else { c });
    assert!(lines.len() == 1 && lines[0].yellow && !lines[0].temporary, "{lines:?}");
    for resolution in [0.1, 0.2] {
        let (_, lines) = drive(&[], resolution, &mut dice, |_, l, c| if (l - 1.).abs() < 0.09 { [236., 152., 84.] } else { c });
        assert!(lines.len() == 1 && lines[0].temporary, "{resolution}: {lines:?}");
    }
}

#[test]
fn a_solid_line_goes_on_where_it_is_hidden() {
    let mut dice = Dice(51);
    let solid = |yellow: bool, left: f64| Stroke { yellow, left, drift: 0.002, dash: None };
    let pair = [solid(false, 1.), solid(true, 0.66)];
    // The metres guessed and those left out, from 5 m to 75 m.
    let told = |lines: &[ridges::Line], yellow: bool| {
        let at = |s: f64| lines.iter().filter(|l| l.yellow == yellow).flat_map(|l| &l.pieces).find(|p| p.from <= s && s <= p.to);
        let all: Vec<_> = (10..150).map(|i| at(f64::from(i) * 0.5)).collect();
        [all.iter().flatten().filter(|p| !p.seen).count(), all.iter().filter(|p| p.is_none()).count()].map(|n| n as f64 / 2.)
    };
    for resolution in [0.1, 0.2] {
        // Two tents with some bare road between them.
        let tents = |a: f64, l: f64, c: Rgb, half: f64| if a.abs() < half { [104., 106., 108.] } else if a.abs() < 13. && (l - 0.8).abs() < 2. { [240., 241., 243.] } else { c };
        let (_, lines) = drive(&pair, resolution, &mut dice, |a, l, c| tents(a, l, c, 1.5));
        assert!([false, true].iter().all(|&y| told(&lines, y)[1] > 18.), "{resolution}: {lines:?}");
        let (_, lines) = drive(&pair, resolution, &mut dice, |a, l, c| tents(a, l, c, 0.5));
        for yellow in [false, true] {
            let [guessed, open] = told(&lines, yellow);
            assert!((20.0..32.).contains(&guessed) && open < 1., "{resolution} {yellow}: {guessed} {open} {lines:?}");
        }
        // Bare road in view, and a line that comes out elsewhere.
        const ROAD: Rgb = [104., 106., 108.];
        let (_, bare) = drive(&[solid(false, 1.)], resolution, &mut dice, |a, l, c| if a.abs() < 12. && l.abs() < 5. { ROAD } else { c });
        let (_, shifted) = drive(&[], resolution, &mut dice, |a, l, c| {
            if a.abs() < 12. && (l - 1.).abs() < 2. { [240., 241., 243.] } else if (l - if a < 0. { 1. } else { 1.6 }).abs() < 0.075 { [206., 206., 204.] } else { c }
        });
        for lines in [bare, shifted] {
            let [guessed, open] = told(&lines, false);
            assert!(guessed < 2. && open > 18., "{resolution}: {guessed} {open} {lines:?}");
        }
    }
    // Hardly a tint in deep shade. Dashes there stay dashes.
    for (dash, most) in [(None, 1.5), (Some([3., 6., 1.]), 99.)] {
        let line = Stroke { dash, ..solid(true, 1.) };
        let (_, lines) = drive(&[line], 0.1, &mut dice, |a, l, c| {
            if !(-18.0..18.).contains(&a) || l > 5. { return c; }
            let faded = [0, 1, 2].map(|k| if (l - 1.).abs() < 0.3 { [104., 106., 108.][k] * 0.55 + c[k] * 0.45 } else { c[k] });
            [faded[0] * 0.33, faded[1] * 0.37, faded[2] * 0.45]
        });
        let [_, open] = told(&lines, true);
        assert!(open <= most && (dash.is_none() || open > 35.), "{dash:?}: {open} {lines:?}");
    }
}

#[test]
fn drifting_lane_lines_are_detected() {
    let mut dice = Dice(61);
    let line = Stroke { yellow: false, left: 0., drift: 0.17, dash: None };
    let (_, lines) = drive(&[line], 0.1, &mut dice, |_, _, c| c);
    assert_eq!(lines.len(), 1, "{lines:?}");
    assert!((lines[0].left(40.) - 0.).abs() < 0.15 && (lines[0].left(60.) - 3.4).abs() < 0.35, "{:?}", lines[0].path);
}

#[test]
fn centre_line_between_differently_surfaced_lanes() {
    let strip = ridges::Strip::new(0., 40., 6., None, |_, left| {
        let v = if (left + 1.5).abs() < 0.09 { 215. } else if left < -1.5 { 104. } else { 120. };
        Some([v; 3])
    });
    let lines = |split: Option<f64>| strip.lines(&|_, l, _| split.is_some_and(|d| (l - d).abs() < 0.6), &|_| false, &|_, _, _| false);
    assert!(lines(None).is_empty());
    assert!(lines(Some(1.5)).is_empty());
    let found = lines(Some(-1.5));
    assert_eq!(found.len(), 1);
    assert!(found[0].covers(20.));
}

#[test]
fn motorway_dashes_survive_specks_and_a_concrete_median() {
    let strip = ridges::Strip::new(0., 40., 6., Some([6., 12.]), |s, left| {
        let dash = (s - 3.).rem_euclid(18.) < 6.;
        let fleck = (s - 14.).abs() < 0.8;
        let v = if left.abs() < 0.11 && (dash || fleck) || (left - 3.8).abs() < 0.11 {
            235.
        } else if (left - 4.6).abs() < 0.11 {
            205. // The rail shines against the concrete.
        } else if left > 3.8 { 165. } else { 120. };
        Some([v; 3])
    });
    let lines = strip.lines(&|_, _, _| false, &|_| false, &|_, _, _| false);
    assert_eq!(lines.len(), 2, "{lines:?}");
    let centre = lines.iter().find(|l| l.left(10.).abs() < 0.1).unwrap();
    assert_eq!(centre.pieces.len(), 2);
    for (dash, start) in centre.pieces.iter().zip([3., 21.]) {
        assert!(dash.seen && (dash.from - start).abs() < 0.4 && (dash.to - start - 6.).abs() < 0.4);
    }
    assert!(lines.iter().any(|l| (l.left(10.) - 3.8).abs() < 0.1));
}

#[test]
fn motorway_guardrail_casts_a_thin_shadow_beside_the_glint() {
    let strip = ridges::Strip::new(0., 40., 8., Some([6., 12.]), |_, left| {
        let v = if (left + 3.8).abs() < 0.11 || (left + 7.).abs() < 0.11 {
            225.
        } else if (left + 6.7).abs() < 0.08 { 52. } else { 120. };
        Some([v; 3])
    });
    let lines = strip.lines(&|_, _, _| false, &|_| false, &|_, _, _| false);
    assert_eq!(lines.len(), 1, "{lines:?}");
    assert!((lines[0].left(20.) + 3.8).abs() < 0.1);
}

#[test]
fn broken_motorway_stripes_keep_their_gaps_next_to_a_solid_line() {
    // A solid line runs alongside a broken one with a 6 m dash
    // every 18 m. Blur spreads each over about three pixels.
    for sign in [-1., 1.] {
        let strip = ridges::Strip::new(0., 82., 6., Some([6., 12.]), |s, left| {
            let x = sign * left - 1.66 - 0.002 * s;
            let white = |dx: f64| (1. - ((dx.abs() - 0.08) / 0.14).max(0.)).max(0.);
            let dash = if (s - 3.).rem_euclid(18.) < 6. { white(x - 0.38) } else { 0. };
            Some([(120. + 112. * white(x).max(dash)) as f32; 3])
        });
        let mut lines = strip.lines(&|_, _, _| false, &|_| false, &|_, _, _| false);
        lines.sort_by(|a, b| a.left(40.).abs().total_cmp(&b.left(40.).abs()));
        assert_eq!(lines.len(), 2, "{lines:?}");
        assert!((sign * lines[0].left(40.) - 1.74).abs() < 0.07);
        assert!(lines[0].pieces.iter().any(|p| p.from < 1. && p.to > 81.));
        assert!((sign * lines[1].left(40.) - 2.12).abs() < 0.07);
        assert_eq!(lines[1].pieces.len(), 5, "{lines:?}");
        for (i, dash) in lines[1].pieces.iter().enumerate() {
            assert!((dash.from - (i as f64 * 18. + 3.)).abs() < 0.5);
            assert!((dash.to - dash.from - 6.).abs() < 0.5);
        }
    }
}

#[test]
fn one_broad_stripe_with_two_slightly_brighter_edges_stays_whole() {
    let strip = ridges::Strip::new(0., 40., 6., Some([6., 12.]), |_, left| {
        let v = if (left.abs() - 0.2).abs() < 0.05 { 218. } else if left.abs() < 0.27 { 213. } else { 115. };
        Some([v; 3])
    });
    let lines = strip.lines(&|_, _, _| false, &|_| false, &|_, _, _| false);
    assert_eq!(lines.len(), 1, "{lines:?}");
}
