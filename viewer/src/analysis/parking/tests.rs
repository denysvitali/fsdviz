//! A made-up junction seen through blurred, noisy, partial scans.
use super::bars::Zebra;
use super::feed::{Feed, Folded};
use super::marks::Mark;
use super::memory::{Body, Place, Scan};
use super::tracer::{Trace, Tracer};
use super::SURFACE;
use crate::log::model::{Blob, Log, Parking, Tile, Transform};
use crate::log::DENSE_TILES;
use glam::Vec2;

const CELL: f32 = 0.0375;
/// The scans' compression towards the car (`memory::STRETCH`).
const NEARER: f32 = 1. / 1.05;
const TILE: Vec2 = Vec2::new(14.0625, 9.5625);

/// The road north of the origin, x right and z back.
#[derive(Clone, Copy, Default)]
struct Junction {
    crossing: bool,
    teeth: bool,
    /// Teeth so close that a scan merges them into a band.
    merged: bool,
    triangle: bool,
    arrow: bool,
    text: bool,
    /// Two ovals of ink that could be anything, half a metre wide.
    ovals: bool,
    /// A line this wide on the left, with a slit too narrow for the scans or without.
    side: Option<(f32, bool)>,
}

const BARS: usize = 7;
const TEETH: usize = 6;

impl Junction {
    fn ink(self, p: Vec2) -> f32 {
        let inside = |c: Vec2, half: Vec2| (p - c).abs().cmple(half).all();
        // A centre line of 3 m dashes, 6 m apart, up to the crossing.
        let dash = p.x.abs() < 0.075 && p.y > 0. && (p.y / 9.).fract() < 1. / 3.;
        let zebra = self.crossing && (0..BARS).any(|i| inside(Vec2::new(-3. + i as f32, -3.), Vec2::new(0.25, 1.5)));
        // Tips towards us, along z = -8.
        let tooth = self.teeth && (0..TEETH).any(|i| {
            let d = p - Vec2::new(-2.5 + i as f32, -8.);
            (0. ..0.7).contains(&d.y) && d.x.abs() < 0.3 * (1. - d.y / 0.7)
        });
        let band = self.merged && inside(Vec2::new(0., -7.7), Vec2::new(3., 0.28));
        let wedge = self.triangle && {
            let d = p - Vec2::new(0., -6.5);
            (0. ..3.6).contains(&d.y) && d.x.abs() < 0.7 * (1. - d.y / 3.6)
        };
        let arrow = self.arrow && {
            let d = p - Vec2::new(5., -4.);
            (0. ..3.).contains(&d.y) && d.x.abs() < 0.08 || (-1.2..0.).contains(&d.y) && d.x.abs() < 0.45 * (1. + d.y / 1.2)
        };
        let text = self.text && inside(Vec2::new(-5., -5.), Vec2::new(0.6, 1.4));
        let side = self.side.is_some_and(|(width, slit)| {
            let x = (p.x + 3.2).abs();
            p.y > -1. && x < width * 0.5 && !(slit && x < 0.05)
        });
        let oval = self.ovals && [(Vec2::new(-1.8, -3.), 1.1), (Vec2::new(4.5, -4.), 0.55)].iter().any(|&(c, long)| ((p - c) / Vec2::new(0.28, long)).length() < 1.);
        if text { 0.4 } else { f32::from(u8::from(oval || side || dash || zebra || tooth || band || wedge || arrow)) }
    }
}

/// A small, fixed random sequence, and how much of it to use.
struct Noise(u32, f32);

impl Noise {
    fn next(&mut self) -> f32 {
        self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        (self.0 >> 8) as f32 / (1 << 24) as f32 - 0.5
    }
}

/// What the car at `car` records: compressed, blurred over 10 cm, jittered
/// by 3 cm, with noise, specks and a corner missing.
fn scan(j: Junction, car: Place, noise: &mut Noise) -> Scan {
    let [w, h] = SURFACE;
    let slip = Vec2::new(noise.next(), noise.next()) * 0.06 * noise.1;
    let middle = Vec2::new(0., -1.45);
    let mut ink = vec![0f32; w * h];
    for (i, v) in ink.iter_mut().enumerate() {
        let c = Vec2::new((i % w) as f32 * CELL - TILE.y, (i / w) as f32 * CELL - TILE.x);
        *v = j.ink(car.point(middle + (c - middle) / NEARER) + slip);
    }
    for stride in [1, w] {
        for _ in 0..2 {
            let old = ink.clone();
            for i in 2 * stride..w * h - 2 * stride { ink[i] = (0..5).map(|k| old[i + k * stride - 2 * stride]).sum::<f32>() / 5.; }
        }
    }
    let hole = (noise.next() + 0.5) * w as f32;
    let mask = ink.iter().enumerate().map(|(i, v)| {
        let gone = noise.1 > 0. && ((i % w) as f32 - hole).abs() < 25. && i / w < h / 3;
        if gone { 0 } else { (20. + 200. * v + 40. * noise.1 * noise.next()).clamp(0., 255.) as u8 }
    }).collect();
    Scan { mask, plane: Scan::plane(TILE, Place::default(), car), car, bodies: vec![], colours: vec![], kerb: None }
}

/// Drive straight up to the junction, 35 cm per scan.
fn approach(j: Junction, from: f32, scans: usize, mut look: impl FnMut(usize, &Trace)) -> Trace {
    let (mut tracer, mut noise, mut last) = (Tracer::default(), Noise(7, 1.), Trace::default());
    for i in 0..scans {
        let car = Place { at: Vec2::new(1.7, from - 0.35 * i as f32), ..Place::default() };
        tracer.fold(i == 0, i as f64 * 0.1, scan(j, car, &mut noise));
        last = tracer.read();
        look(i, &last);
    }
    last
}

fn zebra(t: &Trace) -> Option<Zebra> {
    t.marks.iter().find_map(|m| if let Mark::Zebra(z) = m { Some(*z) } else { None })
}

fn road(t: &Trace, p: Vec2) -> Vec2 {
    t.place.point(p)
}

#[test]
fn noisy_partial_scans_give_the_exact_bars_within_centimetres() {
    let t = approach(Junction { crossing: true, ..Default::default() }, 6., 12, |_, _| {});
    let z = zebra(&t).expect("a crossing");
    assert_eq!(z.count, BARS);
    assert!((z.pitch - 1.).abs() < 0.02, "{z:?}");
    let mut ends = z.ends().map(|p| road(&t, p));
    ends.sort_by(|a, b| a.x.total_cmp(&b.x));
    assert!(ends[0].distance(Vec2::new(-3.25, -3.)) < 0.1 && ends[1].distance(Vec2::new(3.25, -3.)) < 0.1, "{ends:?}");
    assert!((z.half.length() - 1.5).abs() < 0.08, "{z:?}");
}

#[test]
fn perfect_scans_never_move_the_paint() {
    // Both signs of every coordinate, and a turn.
    let (mut tracer, mut noise) = (Tracer::default(), Noise(1, 0.));
    for i in 0..10 {
        let car = Place { at: Vec2::new(1.7 - 0.2 * i as f32, 2. - 0.35 * i as f32), ..Place::new(0.05 * i as f32, Vec2::ZERO) };
        tracer.fold(i == 0, f64::from(i), scan(Junction { crossing: true, arrow: true, ..Default::default() }, car, &mut noise));
        let place = tracer.read().place;
        for p in [Vec2::new(-3., -3.), Vec2::new(3., -3.)] { assert!(place.point(p).distance(p) < 0.01, "scan {i}: {:?}", place.point(p)); }
    }
}

#[test]
fn separate_teeth_are_counted_and_point_the_right_way() {
    let t = approach(Junction { teeth: true, ..Default::default() }, 1., 14, |_, _| {});
    let teeth = t.marks.iter().find_map(|m| if let Mark::Teeth(t) = m { Some(t.clone()) } else { None }).expect("teeth");
    assert_eq!(teeth.count, TEETH, "{teeth:?}");
    assert!((teeth.pitch - 1.).abs() < 0.03);
    // Tips towards the approaching car.
    assert!(t.place.dir(teeth.tip).y > 0.4, "{teeth:?}");
    let mut x: Vec<_> = teeth.triangles().map(|[a, b, _]| road(&t, (a + b) * 0.5).x).collect();
    x.sort_by(f32::total_cmp);
    for (i, x) in x.iter().enumerate() { assert!((x - (-2.5 + i as f32)).abs() < 0.08, "{i}: {x}"); }
}

#[test]
fn a_band_is_teeth_only_with_a_give_way_triangle() {
    let teeth = |t: &Trace| t.marks.iter().find_map(|m| if let Mark::Teeth(t) = m { Some(t.count) } else { None });
    let with = approach(Junction { merged: true, triangle: true, ..Default::default() }, 1., 14, |_, _| {});
    assert!(with.marks.iter().any(|m| matches!(m, Mark::Yield(_))));
    // 6 m of standard teeth: 50 cm wide, 25 cm apart.
    assert_eq!(teeth(&with), Some(8));
    let without = approach(Junction { merged: true, ..Default::default() }, 1., 14, |_, _| {});
    assert_eq!(teeth(&without), None);
    assert!(without.marks.iter().any(|m| matches!(m, Mark::Line(l, _) if l.width > 0.4 && l.painted() > 5.)));
}

#[test]
fn an_established_marking_holds_still() {
    let all = Junction { crossing: true, teeth: true, ..Default::default() };
    let mut settled: Option<Trace> = None;
    approach(all, 4., 24, |i, t| {
        if i < 14 { return; }
        let first = settled.get_or_insert_with(|| t.clone());
        assert_eq!(zebra(first), zebra(t), "crossing changed at scan {i}");
        let row = |t: &Trace| t.marks.iter().find_map(|m| if let Mark::Teeth(t) = m { Some(t.clone()) } else { None });
        assert_eq!(row(first), row(t), "teeth changed at scan {i}");
    });
    assert!(zebra(&settled.unwrap()).is_some());
}

#[test]
fn a_dash_keeps_its_length_and_a_smear_draws_nothing() {
    let t = approach(Junction { text: true, arrow: true, ..Default::default() }, 8., 16, |_, _| {});
    let line = t.marks.iter().filter_map(|m| if let Mark::Line(l, _) = m { Some(l) } else { None })
        .find(|l| road(&t, l.at(l.ink[0][0])).x.abs() < 0.2).expect("the centre line");
    let mut spans: Vec<_> = line.ink.iter().map(|i| i.map(|s| road(&t, line.at(s)).y)).map(|[a, b]| [a.min(b), a.max(b)]).collect();
    spans.sort_by(|a, b| a[0].total_cmp(&b[0]));
    let dash = spans.iter().find(|s| s[0].abs() < 0.5).expect("the first dash");
    assert!(dash[0].abs() < 0.12 && (dash[1] - 3.).abs() < 0.12, "{spans:?}");
    let near = |c: Vec2| t.marks.iter().any(|m| m.spine().iter().any(|s| road(&t, s[0]).distance(c) < 1.5));
    assert!(near(Vec2::new(5., -4.)), "the arrow stays");
    assert!(!near(Vec2::new(-5., -5.)), "unreadable text is left out");
}

#[test]
fn ovals_draw_nothing() {
    approach(Junction { ovals: true, ..Default::default() }, 6., 20, |i, t| {
        let near = |p: Vec2| (road(t, p).x + 1.8).abs() < 0.5 || (road(t, p).x - 4.5).abs() < 0.5;
        assert!(t.marks.iter().all(|m| m.spine().iter().flatten().all(|&p| !near(p)) && !m.symbol().is_some_and(near)), "scan {i}");
    });
}

#[test]
fn a_double_line_is_not_one_wide_line() {
    for (side, width) in [((0.5, true), 0.5), ((0.5, false), 0.5), ((0.16, false), 0.2)] {
        let t = approach(Junction { side: Some(side), ..Junction::default() }, 6., 25, |_, _| ());
        let line = t.marks.iter().find_map(|m| match m {
            Mark::Line(l, _) if (road(&t, l.at(1.)).x + 3.2).abs() < 0.3 => Some(l.clone()),
            _ => None,
        }).expect("the side line");
        assert_eq!(line.double, side.1, "{side:?} {}", line.width);
        assert!((line.width - width).abs() < 0.12, "{side:?} {}", line.width);
    }
}

#[test]
fn a_broken_line_with_a_narrow_strip_before_the_kerb_marks_a_cycle_lane() {
    use crate::analysis::terrain::{COL, COUNT, SCALE, WIDTH};
    let flagged = |junction: Junction, kerb: f64| {
        let (mut tracer, mut noise, mut last) = (Tracer::default(), Noise(7, 1.), Trace::default());
        for i in 0..8 {
            let car = Place { at: Vec2::new(1.7, 8. - 0.35 * i as f32), ..Place::default() };
            let area = (0..COUNT).map(|k| if ((k % WIDTH) as f64 - COL) / SCALE + 1.7 < -kerb { 200 } else { 0 }).collect();
            let s = Scan { kerb: Some((area, car)), ..scan(junction, car, &mut noise) };
            tracer.fold(i == 0, f64::from(i), s);
            last = tracer.read();
        }
        let lines: Vec<_> = last.marks.iter().filter_map(|m| if let Mark::Line(_, hue) = m { Some(hue.cycle_lane) } else { None }).collect();
        assert!(!lines.is_empty());
        lines.contains(&true)
    };
    // The broken centre line at x = 0 with the kerb 1.6 m or 4 m beyond it.
    assert!(flagged(Junction::default(), 1.6));
    assert!(!flagged(Junction::default(), 4.));
    // A solid line as close to the kerb is the edge of the road.
    assert!(!flagged(Junction { side: Some((0.16, false)), ..Junction::default() }, 4.8));
}

#[test]
fn a_car_on_the_paint_does_not_erase_it() {
    let j = Junction { crossing: true, ..Default::default() };
    let (mut tracer, mut noise) = (Tracer::default(), Noise(3, 1.));
    for i in 0..30 {
        let car = Place { at: Vec2::new(1.7, 5. - 0.1 * i as f32), ..Place::default() };
        let mut s = scan(j, car, &mut noise);
        if i >= 12 {
            // Parked across the left half, where the scan now shows nothing.
            let at = Vec2::new(-2., -3.);
            for (k, v) in s.mask.iter_mut().enumerate() {
                let p = s.plane.point(Vec2::new((k % SURFACE[0]) as f32, (k / SURFACE[0]) as f32) * CELL / NEARER);
                if (p - at).abs().cmple(Vec2::new(0.9, 2.3)).all() { *v = 0; }
            }
            s.bodies = vec![Body { at: car.inverse().point(at), along: Vec2::Y, half: Vec2::new(2.3, 0.9) }];
        }
        tracer.fold(i == 0, f64::from(i), s);
        let z = zebra(&tracer.read());
        if i > 8 { assert_eq!(z.map(|z| z.count), Some(BARS), "scan {i}"); }
    }
}

/// A drive east at 3 m/s with a new keyframe every 100 ms, sent twice.
fn drive(from: f64, to: f64, gap: Option<f64>) -> Log {
    let mut log = Log::default();
    for i in 0..1200 {
        let time = f64::from(i) * 0.02;
        if !(from..=to).contains(&time) { continue; }
        log.poses.push(crate::analysis::route::LocalPose {
            time, frame: 1, east: time * 3., north: 0., ox: 0., oy: 0., heading: 0., meters: time * 3.,
            gap: gap.is_some_and(|g| (time - g).abs() < 0.005),
        });
        if i % 5 < 2 {
            let surface = Tile { jpeg: Blob::Record { offset: i as u64 / 5, size: 1, start: 0, len: 1 }, x: 14., y: 9.5, z: 0., layers: 1, dense: false };
            log.parking.push(time, Parking { id: i as u32 / 5, pose: Transform::default(), surface, dense: [None; DENSE_TILES] });
        }
    }
    log
}

/// Everything a memory would fold at the feed's time, three at a time.
fn folded(feed: &Feed) -> Vec<f64> {
    let (mut done, mut out) = (Folded::default(), vec![]);
    loop {
        let (restart, rest) = feed.rest(done);
        assert_eq!(restart, out.is_empty());
        if rest.is_empty() { return out; }
        out.extend(rest.iter().take(3).map(|s| s.time));
        done = Folded { first: out[0], last: out[out.len() - 1], count: out.len() };
    }
}

#[test]
fn playing_seeking_and_live_windows_choose_the_same_scans() {
    let log = drive(0., 24., Some(6.));
    for end in [3., 5.99, 6.4, 15.03, 23.5] {
        let mut seek = Feed::default();
        seek.follow(&log, end, false);
        let expected = folded(&seek);
        assert!(!expected.is_empty() && *expected.last().unwrap() <= end - 0.05);
        // A pose gap starts over.
        assert_eq!(expected[0] >= 6., end > 6.1, "{end}: {expected:?}");
        let mut play = Feed::default();
        let mut t = 0.;
        while t < end { play.follow(&log, t, false); t += 0.017; }
        play.follow(&log, end, false);
        assert_eq!(folded(&play), expected);
        // Successive windows hold nothing before their start or after now.
        let mut live = Feed::default();
        let mut t = 0.;
        while t < end { live.follow(&drive((t / 9f64).floor() * 9. - 1., t, Some(6.)), t, true); t += 0.31; }
        live.follow(&drive(end - 3., end, Some(6.)), end, true);
        assert_eq!(folded(&live), expected);
        assert_eq!(live.origin(&log).unwrap().time, expected[0]);
        // Back again: the later scans are gone.
        play.follow(&log, end - 0.5, false);
        assert!(folded(&play).last().unwrap() <= &(end - 0.55));
    }
}

#[test]
fn a_standstill_and_a_long_crawl_stay_bounded() {
    let mut log = drive(0., 24., None);
    let mut feed = Feed::default();
    feed.follow(&log, 24., false);
    // 72 m, one scan per 40 cm.
    let first = folded(&feed).len();
    assert!((100..=200).contains(&first), "{first}");
    let last = *log.poses.last().unwrap();
    for i in 0..600 {
        let time = 24.1 + f64::from(i) * 0.1;
        log.poses.push(crate::analysis::route::LocalPose { time, ..last });
        let frame = *log.parking.value(0);
        log.parking.push(time, Parking { id: 5000 + i as u32, ..frame });
    }
    feed.follow(&log, 84., true);
    assert!(folded(&feed).len() <= first.max(200));
    assert!(feed.origin(&log).is_some());
}

#[test]
fn worker_batches_match_local_paint_and_detect_lost_memory() {
    use super::worker::{decode, encode, fold, Request};
    let junction = Junction { crossing: true, arrow: true, ..Default::default() };
    let mut noise = Noise(7, 1.);
    let mut worker = None;
    let mut replies = 0;
    approach(junction, 6., 12, |i, expected| {
        let car = Place { at: Vec2::new(1.7, 6. - 0.35 * i as f32), ..Place::default() };
        let mut scan = scan(junction, car, &mut noise);
        let rgba: Vec<u8> = scan.mask.drain(..).flat_map(|p| [p, p, p, 255]).collect();
        let last = i % 4 == 3;
        let request = encode(Request { restart: i == 0, last, time: i as f64 * 0.1, scan }).unwrap();
        if i == 4 {
            assert!(fold(&mut None, &request, &rgba).unwrap().is_empty());
            assert!(fold(&mut worker, &request, &[]).is_err());
        }
        let result = fold(&mut worker, &request, &rgba).unwrap();
        let reply: Option<Trace> = decode(&result).unwrap();
        assert_eq!(reply.is_some(), last);
        if let Some(trace) = reply {
            assert_eq!(trace.done, expected.done);
            assert_eq!(trace.revision, expected.revision);
            assert_eq!(trace.place, expected.place);
            assert_eq!(trace.corner, expected.corner);
            assert_eq!(trace.marks, expected.marks);
            assert_eq!(trace.seen, expected.seen);
            replies += 1;
        }
    });
    assert_eq!(replies, 3);
}
