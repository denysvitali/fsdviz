//! Park assist (`analysis::clearance`), one blended vertex buffer drawn by
//! shaders/park.wgsl. In the scene: the contour as a line on a dark
//! casing with a low gradient fence, tinted by clearance (grey dashes
//! where the car doesn't confirm it); in each closing zone a wash over
//! the space left between body and obstacle; the steering guides,
//! reddening before the first touch; a leader to the nearest return. On
//! screen: a distance chip pinned beside the closest zone, a constant
//! size whatever the camera, its text in the shared stroke font
//! (`lettering`) drawn as anti-aliased capsules.
use super::lettering;
use crate::analysis::clearance::{Arc, Clearance, Contour, Footprint, Level, Reading, Return, Sector, CAUTION, CLOSE, GUIDE, STOP};
use crate::render::light::linear;
use glam::{Vec2, Vec3, Vec4};

/// Position, linear colour and alpha, the quad's own coordinates and
/// style (`shape` in park.wgsl), then a CSS pixel offset from `position`
/// for on-screen styles.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub struct ParkVertex {
    pub position: [f32; 3],
    pub color: [f32; 4],
    pub shape: [f32; 4],
    pub screen: [f32; 2],
}

/// park.wgsl styles. Chip and Stroke are on screen.
#[derive(Clone, Copy, PartialEq, Debug)]
enum Style {
    Line = 0,
    Fence = 1,
    Dash = 2,
    Gap = 4,
    Chip = 5,
    Dot = 6,
    Casing = 7,
    Stroke = 8,
}

pub const GUIDE_COLOR: u32 = 0x3ec1ff;
const FAR: u32 = 0xf4f7fb;
const MUTED: u32 = 0xaab4c0;
const WHITE: u32 = 0xffffff;
const RED: u32 = 0xff2a14;
const ORANGE: u32 = 0xffa800;
const FENCE: f32 = 0.4;
/// Ground overlays float over road paint and parking scans (bay
/// outlines sit at 10.4 cm), stacked a few mm apart.
const DECAL: f32 = 0.11;
/// Where zone washes start off the body.
const GAP_BODY: f64 = 0.04;
/// Where chips float: off the body, above the ground.
const CHIP_OUT: f64 = 0.95;
const CHIP_Y: f32 = 0.35;

pub fn level_color(level: Level) -> u32 {
    match level {
        Level::Caution => ORANGE,
        Level::Close => 0xff5a14,
        Level::Stop => RED,
    }
}

/// The firmware's contour ramp (`colorFromRubberbandPoint`, cm stops 30,
/// 64, 88, 112, 200, 300): red, to orange, held, to white, held, then
/// fading. We keep a quarter of the alpha past 3 m so far obstacles stay
/// visible. Linear RGB and alpha.
pub fn ramp(distance: f64) -> Vec4 {
    let t = |a: f64, b: f64| ((distance - a) / (b - a)).clamp(0.0, 1.0) as f32;
    let [red, orange, white] = [RED, ORANGE, FAR].map(linear);
    let rgb = match distance {
        d if d <= STOP => red,
        d if d <= CLOSE => red.lerp(orange, t(STOP, CLOSE)),
        d if d <= 0.88 => orange,
        _ => orange.lerp(white, t(0.88, CAUTION)),
    };
    rgb.extend(1.0 - 0.75 * t(2.0, 3.0))
}

/// The fence rises over near returns only: far ones keep their line
/// without fogging pale ground.
fn fence(c: Vec4, distance: f64) -> Vec4 {
    let far = ((distance - CLOSE) / (2.0 - CLOSE)).clamp(0.0, 1.0) as f32;
    c.with_w(c.w * (1.0 - 0.8 * far))
}

fn v3(p: [f64; 2], y: f32) -> Vec3 {
    Vec3::new(p[0] as f32, y, p[1] as f32)
}

/// What park assist draws from at one moment.
#[derive(Clone, Copy, Debug)]
pub struct Moment<'a> {
    pub fp: Footprint,
    pub contour: Option<Contour<'a>>,
    /// The steering path in Drive or Reverse.
    pub arc: Option<Arc>,
    /// `analysis::clearance::presence`.
    pub presence: f32,
    /// Show uncertainty during a manoeuvre, never for a pending file read.
    pub status: bool,
    /// Reversing or still correcting after it. In ordinary traffic the
    /// contour stays away: a line around everything, or a scrap of one on
    /// the sidewalk, reads as road paint. The washes warn without it.
    pub parking: bool,
    /// The live camera sees both bumpers, including the trailing one.
    pub follow: bool,
    /// The recorded plan already shows the leading bumper.
    pub planned: bool,
}

impl Moment<'_> {
    pub fn at<R>(log: &crate::log::Log, time: f64, fp: Footprint, gear: u8, presence: f32,
        f: impl FnOnce(Moment<'_>) -> R) -> R {
        let steering = log.motion.sample(time).map_or(0., |m| m.steering);
        let arc = Arc::new(gear, steering, fp.wheelbase);
        let parking = gear != crate::log::ape::DRIVE || crate::analysis::clearance::correcting(log, time);
        Contour::with_at(log, time, |contour| {
            // An indexed, fresh record can miss the transient cache on a
            // seek. Drop the previous reading while that block loads.
            let pending = contour.is_none() && log.proximity_index_at(time)
                .is_some_and(|i| time - log.proximity_time(i) < 0.5);
            f(Moment { fp, contour, arc, presence, status: parking && !pending, parking, follow: false, planned: false })
        })
    }
}

/// A run of text at one size, CSS pixels from baseline to cap height.
type Span<'a> = (&'a str, f32);

/// The overlay's triangles in the scene and on screen, and each chip
/// row's text (top first) for tests and debugging.
#[derive(Default)]
pub struct Overlay {
    pub vertices: Vec<ParkVertex>,
    pub screen: Vec<ParkVertex>,
    pub labels: Vec<String>,
}

impl Overlay {
    fn push(&mut self, style: Style, p: [Vec3; 4], screen: [Vec2; 4], color: [Vec4; 4], uv: [[f32; 2]; 4], w: f32) {
        // Corners in strip order (a0, a1, b0, b1: 0-1-2, 2-1-3).
        let out = if matches!(style, Style::Chip | Style::Stroke) { &mut self.screen } else { &mut self.vertices };
        for i in [0, 1, 2, 2, 1, 3] {
            out.push(ParkVertex {
                position: p[i].into(),
                color: color[i].into(),
                shape: [uv[i][0], uv[i][1], style as u8 as f32, w],
                screen: screen[i].into(),
            });
        }
    }

    fn quad(&mut self, style: Style, p: [Vec3; 4], color: [Vec4; 4], uv: [[f32; 2]; 4], w: f32) {
        self.push(style, p, [Vec2::ZERO; 4], color, uv, w);
    }

    /// A ground strip from `a` to `b`, `half` wide each side; u across
    /// (−1…1), v from `v` (at `a`) to `v` + length.
    #[allow(clippy::too_many_arguments)]
    fn strip(&mut self, style: Style, a: Vec3, b: Vec3, half: f32, ca: Vec4, cb: Vec4, v: f32, w: f32) {
        let side = (b - a).cross(Vec3::Y).normalize_or_zero() * half;
        let end = v + (b - a).length();
        self.quad(style, [a - side, a + side, b - side, b + side], [ca, ca, cb, cb], [[-1., v], [1., v], [-1., end], [1., end]], w);
    }

    /// A glowing line with a core of `core` metres inside `half`.
    fn line(&mut self, a: Vec3, b: Vec3, half: f32, core: f32, ca: Vec4, cb: Vec4) {
        self.strip(Style::Line, a, b, half, ca, cb, 0.0, core / half);
    }

    /// A soft dark band under a line, for contrast on pale ground.
    fn casing(&mut self, a: Vec3, b: Vec3, half: f32, alpha: f32) {
        let dark = Vec4::new(0.0, 0.0, 0.0, alpha);
        self.strip(Style::Casing, a, b, half, dark, dark, 0.0, 0.0);
    }

    /// A marker ring on the ground; pulsing at STOP.
    fn dot(&mut self, at: Vec3, radius: f32, color: Vec4, pulse: bool) {
        let (x, z) = (Vec3::X * radius, Vec3::Z * radius);
        let uv = [[-1., -1.], [-1., 1.], [1., -1.], [1., 1.]];
        self.quad(Style::Dot, [at - x - z, at - x + z, at + x - z, at + x + z], [color; 4], uv, if pulse { -1. } else { 1. });
    }

    /// The contour: confirmed pairs get a fence and a line on a casing,
    /// each end tinted by its own clearance; unconfirmed ones grey dashes.
    pub fn wall(&mut self, fp: &Footprint, contour: Contour) {
        let lift = |y: f32| Vec3::Y * (DECAL + y);
        let uv = [[0., 0.], [0., 1.], [1., 0.], [1., 1.]];
        let (mut along, mut last) = (0.0, None);
        for (k, [a, b], confirmed) in contour.segments() {
            if last != Some(a) {
                along = 0.0;
            }
            let (ga, gb) = (v3(a, 0.0), v3(b, 0.0));
            if confirmed {
                let (da, db) = (contour.distance(fp, k, a), contour.distance(fp, k + 1, b));
                let (ca, cb) = (ramp(da), ramp(db));
                let up = Vec3::Y * FENCE;
                let (fa, fb) = (fence(ca, da), fence(cb, db));
                self.quad(Style::Fence, [ga, ga + up, gb, gb + up], [fa, fa, fb, fb], uv, 0.);
                self.casing(ga + lift(0.0), gb + lift(0.0), 0.15, 0.32 * ca.w.min(cb.w));
                self.line(ga + lift(0.004), gb + lift(0.004), 0.1, 0.04, ca, cb);
            } else {
                let grey = linear(MUTED).extend(0.7);
                self.strip(Style::Dash, ga + lift(0.002), gb + lift(0.002), 0.05, grey, grey, along as f32, 0.5);
            }
            along += dist(a, b);
            last = Some(b);
        }
    }

    /// The space left in each closing zone: a wash from the body out to
    /// the zone's nearest return, deepening towards it, in the level's
    /// colour (STOP pulses), with a crisp edge along the body. Clear zones
    /// draw nothing; the wash never crosses the obstacle.
    pub fn gaps(&mut self, fp: &Footprint, c: &Clearance) {
        let mid = outline(fp, 0.3);
        let n = mid.len();
        let sector = |i: usize| fp.sector(mid[i % n]);
        // Start on a zone boundary so no run wraps.
        let start = (0..n).find(|&i| sector(i) != sector(i + n - 1)).unwrap_or(0);
        let mut i = 0;
        while i < n {
            let s = sector(start + i);
            let mut j = i;
            while j < n && sector(start + j) == s {
                j += 1;
            }
            if let (Some(level), Some(r)) = (c.level(s), c.sectors[s as usize]) {
                let idx: Vec<usize> = (i..=j).map(|k| (start + k) % n).collect();
                self.gap(fp, &idx, r.distance.max(GAP_BODY + 0.08), level);
            }
            i = j;
        }
    }

    /// One zone's wash over a run of outline points (the last one starts
    /// the next zone), out to `depth` off the body.
    fn gap(&mut self, fp: &Footprint, idx: &[usize], depth: f64, level: Level) {
        let (inner, outer) = (outline(fp, GAP_BODY), outline(fp, depth));
        let along = outline(fp, (GAP_BODY + depth) / 2.0);
        let len: f64 = idx.windows(2).map(|w| dist(along[w[0]], along[w[1]])).sum();
        let color = linear(level_color(level)).extend(1.0);
        let w = if level == Level::Stop { -(len as f32) } else { len as f32 };
        let y = DECAL + 0.008;
        let mut v = 0.0;
        for k in idx.windows(2) {
            let next = v + dist(along[k[0]], along[k[1]]);
            let p = [v3(inner[k[0]], y), v3(outer[k[0]], y), v3(inner[k[1]], y), v3(outer[k[1]], y)];
            self.quad(Style::Gap, p, [color; 4], [[0., v as f32], [1., v as f32], [0., next as f32], [1., next as f32]], w);
            v = next;
        }
        // The body edge, short of the zone's ends.
        let edge = outline(fp, GAP_BODY + 0.03);
        let inset = |a: [f64; 2], b: [f64; 2], t: f64| [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
        let last = idx.len() - 1;
        for (m, k) in idx.windows(2).enumerate() {
            let (mut a, mut b) = (edge[k[0]], edge[k[1]]);
            let step = dist(a, b).max(1e-6);
            if m == 0 {
                a = inset(a, b, (0.06 / step).min(0.5));
            }
            if m + 1 == last {
                b = inset(b, a, (0.06 / step).min(0.5));
            }
            self.line(v3(a, y + 0.004), v3(b, y + 0.004), 0.05, 0.022, color, color);
        }
    }

    /// The steering corridor from the leading bumper corners: two edge
    /// lines with 1 m / 2 m ticks, reddening over the last stretch before
    /// the first touch, which gets a bar. No fill: on tight turns the
    /// inner corner barely moves and fill quads fold over each other.
    pub fn guides(&mut self, fp: &Footprint, arc: &Arc, impact: Option<f64>) {
        let end = impact.unwrap_or(GUIDE);
        let corners = arc.corners(fp);
        let steps = (end / 0.1).ceil().max(1.0) as usize;
        let at = |k: usize| end * k as f64 / steps as f64;
        let tone = |t: f64| {
            let base = linear(GUIDE_COLOR);
            let c = match impact {
                Some(hit) if hit - t < CAUTION => base.lerp(ramp(hit - t).truncate(), (1.0 - (hit - t) / CAUTION) as f32),
                _ => base,
            };
            c.extend(1.0 - 0.7 * (t / GUIDE) as f32)
        };
        let y = DECAL + 0.004;
        for k in 0..steps {
            let (t0, t1) = (at(k), at(k + 1));
            let [l0, r0] = corners.map(|c| v3(arc.place(t0, c), y));
            let [l1, r1] = corners.map(|c| v3(arc.place(t1, c), y));
            for (a, b) in [(l0, l1), (r0, r1)] {
                let up = Vec3::Y * 0.004;
                self.casing(a + up, b + up, 0.11, 0.4 * tone(t0).w);
                self.line(a + up * 2.0, b + up * 2.0, 0.07, 0.03, tone(t0), tone(t1));
            }
        }
        for tick in [1.0, 2.0].into_iter().filter(|&t| t < end) {
            let [l, r] = corners.map(|c| v3(arc.place(tick, c), y + 0.012));
            let inward = (r - l).normalize_or_zero() * 0.28;
            self.line(l, l + inward, 0.05, 0.022, tone(tick), tone(tick).with_w(0.0));
            self.line(r, r - inward, 0.05, 0.022, tone(tick), tone(tick).with_w(0.0));
        }
        if let Some(t) = impact {
            let [l, r] = corners.map(|c| v3(arc.place(t, c), y + 0.016));
            let red = linear(RED).extend(1.0);
            self.casing(l, r, 0.18, 0.5);
            self.line(l, r, 0.11, 0.05, red, red);
        }
    }

    /// A leader from the body to the nearest return, ringed.
    pub fn leader(&mut self, fp: &Footprint, nearest: &Return) {
        let Some(level) = Level::of(nearest.distance) else { return };
        let color = linear(level_color(level)).extend(1.0);
        let y = DECAL + 0.02;
        let (from, to) = (v3(fp.closest(nearest.at), y), v3(nearest.at, y));
        self.casing(from, to, 0.08, 0.4);
        self.line(from, to, 0.05, 0.016, color.with_w(0.85), color);
        self.dot(to, 0.22, color, level == Level::Stop);
    }

    /// A chip centred on `at` in the scene: rows of spans (top first), on
    /// a dark fill ringed in `rim`, or filled with it (pulsing) when
    /// `filled`.
    fn chip(&mut self, at: Vec3, rim: u32, filled: bool, rows: &[(&[Span], u32)]) {
        const PAD: Vec2 = Vec2::new(13.0, 9.0);
        const LEADING: f32 = 6.0;
        const SHADOW: f32 = 10.0;
        let sizes: Vec<Vec2> = rows.iter().map(|(spans, _)| Vec2::new(spans.iter().map(|&(t, h)| width(t, h)).sum(), spans.iter().map(|s| s.1).fold(0.0, f32::max))).collect();
        let inner = Vec2::new(sizes.iter().map(|s| s.x).fold(0.0, f32::max), sizes.iter().map(|s| s.y).sum::<f32>() + LEADING * (rows.len() as f32 - 1.0));
        let half = inner / 2.0 + PAD;
        let m = half + SHADOW;
        let c = linear(rim).extend(1.0);
        let corners = [Vec2::new(-m.x, -m.y), Vec2::new(-m.x, m.y), Vec2::new(m.x, -m.y), Vec2::new(m.x, m.y)];
        let ratio = half.x / half.y;
        self.push(Style::Chip, [at; 4], corners, [c; 4], corners.map(|p| [p.x / half.y, p.y / half.y]), if filled { -ratio } else { ratio });
        let mut top = inner.y / 2.0;
        for ((spans, color), size) in rows.iter().zip(&sizes) {
            let mut pen = -size.x / 2.0;
            let base = top - size.y;
            for &(text, h) in spans.iter() {
                pen = self.text(at, Vec2::new(pen, base), text, h, linear(*color).extend(1.0));
            }
            self.labels.push(spans.iter().map(|s| s.0).collect());
            top -= size.y + LEADING;
        }
    }

    /// `text` from `pen` on its baseline, `h` pixels to cap height; returns
    /// the pen after it.
    fn text(&mut self, at: Vec3, mut pen: Vec2, text: &str, h: f32, color: Vec4) -> f32 {
        let r = (h * 0.08).max(1.3);
        for ch in text.chars() {
            let Some((strokes, lo, _)) = glyph(ch) else {
                pen.x += h * SPACE;
                continue;
            };
            let to = |[x, y]: [u8; 2]| pen + Vec2::new(f32::from(x) - lo, 82.0 - f32::from(y)) * (h / 82.0);
            for line in strokes {
                for w in line.windows(2) {
                    self.capsule(at, to(w[0]), to(w[1]), r, color);
                }
            }
            pen.x += advance(ch, h);
        }
        pen.x
    }

    /// One on-screen stroke from `a` to `b` (pixels), round caps of `r`.
    fn capsule(&mut self, at: Vec3, a: Vec2, b: Vec2, r: f32, color: Vec4) {
        let len = a.distance(b);
        let t = (b - a).normalize_or(Vec2::X) * r;
        let n = t.perp();
        let l = len / r;
        let corners = [a - n - t, a + n - t, b - n + t, b + n + t];
        self.push(Style::Stroke, [at; 4], corners, [color; 4], [[-1., -1.], [1., -1.], [-1., l + 1.], [1., l + 1.]], l);
    }

    /// The distance chip beside the closest zone: "42 cm" on a dark chip
    /// ringed in the zone's colour, or "STOP" over it on red.
    pub fn distance_label(&mut self, fp: &Footprint, nearest: &Return) {
        let Some(level) = Level::of(nearest.distance) else { return };
        let cm = format!("{}", (nearest.distance * 100.0).round() as u32);
        let value: &[Span] = &[(&cm, 24.0), (" cm", 15.0)];
        let sector = fp.sector(nearest.at);
        let mut at = chip_anchor(fp, sector);
        // Leave the front return and the object just beyond it visible.
        if matches!(sector, Sector::FrontLeft | Sector::Front | Sector::FrontRight) {
            let side = if sector == Sector::FrontLeft { -1. } else { 1. };
            at.x = side * (fp.half_width as f32 + 1.45);
            at.z = fp.front as f32 - 0.45;
            let ink = linear(level_color(level)).extend(0.8);
            self.line(v3(nearest.at, DECAL + 0.02), at, 0.04, 0.013, ink, ink);
        }
        if level == Level::Stop {
            self.chip(at, RED, true, &[(&[("STOP", 13.0)], WHITE), (value, WHITE)]);
        } else {
            self.chip(at, level_color(level), false, &[(value, WHITE)]);
        }
    }

    /// Keep warnings about missing data clear of the steering guides.
    pub fn status(&mut self, fp: &Footprint, behind: bool, text: &str) {
        let at = chip_anchor(fp, if behind { Sector::Rear } else { Sector::Front });
        self.chip(at, MUTED, false, &[(&[(text, 13.0)], 0xdde3ea)]);
    }

    /// Everything for one moment. While fading out with speed, only the
    /// contour and zone washes remain.
    pub fn build(m: &Moment) -> Overlay {
        let (fp, mut o) = (&m.fp, Overlay::default());
        let full = m.presence >= 1.0;
        let reverse = m.arc.is_some_and(|a| a.direction < 0.0);
        if let Some(arc) = m.arc.filter(|_| full) {
            // Preserve a warning even if the forecast turns away from
            // where the current steering would take the car.
            let impact = m.contour.and_then(|c| arc.impact(fp, c));
            if !m.planned || impact.is_some() { o.guides(fp, &arc, impact); }
        }
        if let Some(c) = m.contour.filter(|_| m.parking) {
            o.wall(fp, c);
        }
        let behind = if m.follow { !reverse } else { reverse };
        match Reading::of(fp, m.contour) {
            Reading::NoData if full && m.status => o.status(fp, behind, "NO DATA"),
            Reading::Unconfirmed if full && m.status => o.status(fp, behind, "UNCONFIRMED"),
            Reading::Measured(c) => {
                o.gaps(fp, &c);
                if let Some(n) = c.nearest.filter(|_| full) {
                    // A side wall can be closer than the obstacle we're
                    // driving towards. Keep both when on opposite sides.
                    if let Some(bumper) = m.arc.and_then(|_| opposite_bumper(fp, &c, n, reverse)) {
                        o.leader(fp, &bumper);
                        o.distance_label(fp, &bumper);
                    }
                    o.leader(fp, &n);
                    o.distance_label(fp, &n);
                }
            }
            _ => {}
        }
        o
    }
}

fn opposite_bumper(fp: &Footprint, c: &Clearance, near: Return, reverse: bool) -> Option<Return> {
    let [x, z] = near.at;
    if !(fp.front..=fp.rear).contains(&z) { return None; }
    let sectors = if reverse {
        [Sector::RearLeft, Sector::Rear, Sector::RearRight]
    } else {
        [Sector::FrontLeft, Sector::Front, Sector::FrontRight]
    };
    let hit = sectors.iter().filter_map(|&s| c.sectors[s as usize])
        .min_by(|a, b| a.distance.total_cmp(&b.distance))?;
    let side = if fp.sector(hit.at) == Sector::Front { 1. } else { hit.at[0] };
    (hit.distance <= CAUTION && x * side < 0.).then_some(hit)
}

/// A space, in cap heights.
const SPACE: f32 = 0.34;

/// The gap between letters, in cap heights: small text sets looser.
fn tracking(h: f32) -> f32 {
    if h < 16.0 {
        0.24
    } else {
        0.14
    }
}

/// A character's strokes and its ink's left and right edge on the grid.
type Glyph = (&'static [&'static [[u8; 2]]], f32, f32);

fn glyph(c: char) -> Option<Glyph> {
    let strokes = lettering::glyph(c)?;
    let xs = strokes.iter().flat_map(|s| s.iter().map(|p| f32::from(p[0])));
    let (lo, hi) = xs.fold((f32::MAX, f32::MIN), |(lo, hi), x| (lo.min(x), hi.max(x)));
    Some((strokes, lo, hi))
}

fn advance(c: char, h: f32) -> f32 {
    glyph(c).map_or(h * SPACE, |(_, lo, hi)| h * ((hi - lo) / 82.0 + tracking(h)))
}

/// Set width of `text` at cap height `h`, without the trailing tracking.
fn width(text: &str, h: f32) -> f32 {
    let w: f32 = text.chars().map(|c| advance(c, h)).sum();
    w - if text.ends_with(' ') { 0.0 } else { h * tracking(h) }
}

fn dist(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// The body outline grown by `offset`, rounded corners, closed. The point
/// count doesn't depend on `offset`, so outlines pair up index by index.
fn outline(fp: &Footprint, offset: f64) -> Vec<[f64; 2]> {
    let (w, f, r) = (fp.half_width, fp.front, fp.rear);
    let corners = [([w, r], 0.0), ([-w, r], 90.0), ([-w, f], 180.0), ([w, f], 270.0)];
    let mut out = vec![];
    for (i, &([cx, cz], start)) in corners.iter().enumerate() {
        for k in 0..=9 {
            let a = (start + 10.0 * k as f64).to_radians();
            out.push([cx + offset * a.cos(), cz + offset * a.sin()]);
        }
        // The straight side to the next corner, in ~20 cm steps.
        let ([nx, nz], _) = corners[(i + 1) % 4];
        let a = (start + 90.0f64).to_radians();
        let (ox, oz) = (offset * a.cos(), offset * a.sin());
        let steps = ((cx - nx).hypot(cz - nz) / 0.2).ceil().max(1.0) as usize;
        out.extend((1..steps).map(|k| {
            let t = k as f64 / steps as f64;
            [cx + (nx - cx) * t + ox, cz + (nz - cz) * t + oz]
        }));
    }
    out
}

/// Where a zone's chip floats: off the middle of the zone, beyond the
/// rings. Steady while equal returns along a wall trade places as the
/// nearest.
fn chip_anchor(fp: &Footprint, s: Sector) -> Vec3 {
    let (w, f, r) = (fp.half_width, fp.front, fp.rear);
    let (ahead, behind) = ((3.0 * f + r) / 4.0, (f + 3.0 * r) / 4.0);
    let o = CHIP_OUT;
    let d = o * std::f64::consts::FRAC_1_SQRT_2;
    let p = match s {
        Sector::FrontLeft => [-w - d, f - d],
        Sector::Front => [0.0, f - o],
        Sector::FrontRight => [w + d, f - d],
        Sector::RightFront => [w + o, ahead],
        Sector::RightRear => [w + o, behind],
        Sector::RearRight => [w + d, r + d],
        Sector::Rear => [0.0, r + o],
        Sector::RearLeft => [-w - d, r + d],
        Sector::LeftRear => [-w - o, behind],
        Sector::LeftFront => [-w - o, ahead],
    };
    v3(p, CHIP_Y)
}

#[cfg(any(target_arch = "wasm32", feature = "native"))]
pub use gpu::{active, Clearance as Layer};

#[cfg(any(target_arch = "wasm32", feature = "native"))]
mod gpu {
    use super::*;
    use crate::analysis::clearance::presence;
    use crate::render::frame::{Frame, SceneLayer, Toggle};
    use crate::render::layers::env_gpu::{floats, Binding, Kit, Shader};
    use crate::render::layers::paint::{flat_pipeline, Dynamic};
    use crate::render::renderer::{Painter, Renderer};
    use std::cell::RefCell;
    use std::rc::Rc;

    const ATTRIBUTES: [wgpu::VertexAttribute; 4] = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x4, 2 => Float32x4, 3 => Float32x2];
    /// Contour, rings and corridor stay well under this; chips too.
    const CAP: usize = 60_000;
    const CHIPS: usize = 6_000;

    #[repr(C)]
    #[derive(Clone, Copy, Default, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
    struct ParkUniform {
        /// Replay seconds, presence, then 2 / the CSS viewport size.
        clock: [f32; 4],
    }

    struct ParkPainter {
        kit: Kit,
        module: Shader,
        layout: wgpu::BindGroupLayout,
        pipeline: wgpu::RenderPipeline,
        uniform: wgpu::Buffer,
        group: wgpu::BindGroup,
        overlay: Dynamic,
        screen: Dynamic,
    }

    impl ParkPainter {
        fn new(kit: Kit) -> ParkPainter {
            let module = kit.module("park", include_str!("../shaders/park.wgsl"));
            let layout = kit.layout("park", &[(8, Binding::Uniform)]);
            let pipeline = Self::build(&kit, &module, &layout);
            let uniform = kit.uniform("park", &ParkUniform::default());
            let group = kit.group("park", &layout, &[(8, uniform.as_entire_binding())]);
            ParkPainter { kit, module, layout, pipeline, uniform, group, overlay: Dynamic::new("park", CAP), screen: Dynamic::new("park chips", CHIPS) }
        }

        fn build(kit: &Kit, module: &Shader, layout: &wgpu::BindGroupLayout) -> wgpu::RenderPipeline {
            let buffers = [Some(floats(13, wgpu::VertexStepMode::Vertex, &ATTRIBUTES))];
            flat_pipeline(kit, module, layout, "park", ("vs_park", "fs_park"), &buffers)
        }
    }

    impl Painter for ParkPainter {
        #[cfg(feature = "native")]
        fn warm(&mut self, pass: &mut wgpu::RenderPass<'_>) {
            crate::render::layers::paint::warm_flat::<ParkVertex>(&self.kit, pass, &self.pipeline, &self.group);
        }

        fn blend(&self, pass: &mut wgpu::RenderPass<'_>) {
            if self.overlay.count == 0 {
                return;
            }
            pass.set_pipeline(&self.pipeline);
            pass.set_bind_group(1, &self.group, &[]);
            self.overlay.draw(pass);
        }

        fn overlay(&self, pass: &mut wgpu::RenderPass<'_>) {
            if self.screen.count == 0 {
                return;
            }
            pass.set_pipeline(&self.pipeline);
            pass.set_bind_group(1, &self.group, &[]);
            self.screen.draw(pass);
        }
    }

    /// Whether park assist is shown at `f.time` (independent of contour arrival).
    pub fn active(f: &Frame) -> bool {
        f.layers.has(Toggle::ParkAssist)
            && f.footprint.is_some()
            && presence(f.log.gear_at(f.time), f.log.speed.sample(f.time).copied()) > 0.0
    }

    type DrawnKey = (f64, u64, Option<(u32, bool, bool, bool)>);

    /// The park assist layer.
    #[derive(Default)]
    pub struct Clearance {
        painter: Option<Rc<RefCell<ParkPainter>>>,
        drawn: Option<DrawnKey>,
        uniform: ParkUniform,
    }

    impl SceneLayer for Clearance {
        fn name(&self) -> &'static str {
            "clearance"
        }

        fn reset_history(&mut self) {
            self.drawn = None;
        }

        fn update(&mut self, r: &mut Renderer, f: &Frame) {
            let painter = self
                .painter
                .get_or_insert_with(|| {
                    let p = Rc::new(RefCell::new(ParkPainter::new(Kit::new(r))));
                    r.add_painter(p.clone());
                    p
                })
                .clone();
            let mut p = painter.borrow_mut();
            if p.kit.target != r.target() {
                p.kit.target = r.target();
                p.pipeline = ParkPainter::build(&p.kit, &p.module, &p.layout);
                r.request_redraw();
            }
            let active = f.layers.has(Toggle::ParkAssist).then(|| {
                let fp = f.footprint?;
                let gear = f.log.gear_at(f.time);
                let pres = presence(gear, f.log.speed.sample(f.time).copied());
                (pres > 0.0).then_some((fp, gear, pres))
            }).flatten();
            // Chips keep their CSS size: 2 / viewport, from the drawing
            // buffer's aspect and the CSS height.
            let (w, h) = (r.draw_size.0.max(1) as f32, r.draw_size.1.max(1) as f32);
            let css = r.css_height().max(1.0);
            let uniform = ParkUniform { clock: [f.time as f32, active.map_or(0.0, |(_, _, pres)| pres), 2.0 * h / (css * w), 2.0 / css] };
            if uniform != self.uniform {
                self.uniform = uniform;
                p.kit.write(&p.uniform, &uniform);
                r.request_redraw();
            }
            let overlay = match active {
                Some((fp, gear, pres)) => Moment::at(f.log, f.time, fp, gear, pres, |mut moment| {
                    moment.follow = r.live.is_some() && f.view == crate::render::camera::View::Follow;
                    moment.planned = crate::render::layers::ribbon::Section::sweep(f, r.recorded.is_some()).is_some();
                    let key = (f.time, f.records, Some((pres.to_bits(), moment.contour.is_some(), moment.follow, moment.planned)));
                    if self.drawn == Some(key) {
                        return None;
                    }
                    self.drawn = Some(key);
                    Some(Overlay::build(&moment))
                }),
                None => {
                    let key = (f.time, f.records, None);
                    if self.drawn == Some(key) {
                        return;
                    }
                    self.drawn = Some(key);
                    Some(Overlay::default())
                }
            };
            let Some(overlay) = overlay else { return };
            let kit = p.kit.clone();
            p.overlay.write(&kit, &overlay.vertices);
            p.screen.write(&kit, &overlay.screen);
            r.request_redraw();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CAR: Footprint = Footprint { front: -3.7, rear: 1.0, half_width: 0.93, wheelbase: 2.9, mirrors: [-1.9, 1.05] };

    fn styles(o: &Overlay) -> Vec<u8> {
        o.vertices.iter().map(|v| v.shape[2] as u8).collect()
    }

    #[test]
    fn chip_text_has_glyphs_and_sets_proportionally() {
        for text in ["STOP", "NO DATA", "UNCONFIRMED", "0123456789 cm"] {
            assert!(text.chars().all(|c| c == ' ' || glyph(c).is_some()), "{text}");
        }
        // A 1 is narrower than an 8; a trailing space counts.
        assert!(width("1", 20.0) < width("8", 20.0) / 2.0);
        assert!(width("8 ", 20.0) > width("8", 20.0));
    }

    #[test]
    fn ramp_hits_the_band_colours() {
        assert_eq!(ramp(0.1), linear(RED).extend(1.0));
        assert_eq!(ramp(0.7), linear(ORANGE).extend(1.0));
        assert_eq!(ramp(1.5), linear(FAR).extend(1.0));
        assert_eq!(ramp(9.0), linear(FAR).extend(0.25));
    }

    #[test]
    fn a_zone_wash_fills_only_the_space_left_in_its_zone() {
        let mut c = Clearance::default();
        c.sectors[Sector::Rear as usize] = Some(Return { at: [0.0, 1.5], distance: 0.5 });
        let mut o = Overlay::default();
        o.gaps(&CAR, &c);
        assert!(!o.vertices.is_empty());
        // Behind the bumper, within the middle third, and never past the
        // return; Close doesn't pulse.
        assert!(o.vertices.iter().all(|v| v.position[2] > 1.0 && v.position[2] <= 1.5 + 1e-4 && v.position[0].abs() < 0.93));
        assert!(o.vertices.iter().all(|v| v.shape[3] >= 0.0));
        // Clear: nothing.
        let mut clear = Overlay::default();
        clear.gaps(&CAR, &Clearance::default());
        assert!(clear.vertices.is_empty());
    }

    #[test]
    fn outlines_pair_up_at_any_offset() {
        let (a, b) = (outline(&CAR, 0.1), outline(&CAR, 0.5));
        assert_eq!(a.len(), b.len());
        for (p, q) in a.iter().zip(&b) {
            assert!((dist(*p, *q) - 0.4).abs() < 1e-9, "{p:?} {q:?}");
        }
    }

    #[test]
    fn missing_data_says_so_and_empty_space_draws_no_zones() {
        let arc = Arc::new(crate::log::ape::REVERSE, 0.0, CAR.wheelbase);
        let empty: Vec<i16> = (0..360)
            .flat_map(|k| {
                let a = (k as f64).to_radians();
                [(145.0 + 700.0 * a.cos()) as i16, (700.0 * a.sin()) as i16]
            })
            .collect();
        let moment = |contour, arc, presence| Moment { fp: CAR, contour, arc, presence, status: true, parking: true, follow: true, planned: false };
        let o = Overlay::build(&moment(Some(Contour::new(&empty)), arc, 1.0));
        assert!(o.labels.is_empty() && o.screen.is_empty());
        assert!(!styles(&o).contains(&(Style::Gap as u8)));
        // The corridor still shows where the car will go.
        assert!(o.vertices.iter().any(|v| v.position[2] > CAR.rear as f32 + 2.0));
        let forecast = Overlay::build(&Moment { planned: true, ..moment(None, arc, 1.) });
        assert!(forecast.vertices.is_empty(), "no second path under a forecast");
        assert_eq!(forecast.labels, ["NO DATA"]);
        let reversing = Overlay::build(&moment(None, arc, 1.0));
        assert_eq!(reversing.labels, ["NO DATA"]);
        assert!(reversing.screen.iter().all(|v| v.position[2] < CAR.front as f32));
        let stopped = Overlay::build(&moment(None, None, 1.0));
        assert_eq!(stopped.labels, ["NO DATA"]);
        assert!(stopped.screen.iter().all(|v| v.position[2] > CAR.rear as f32));
        // Fading out with speed: no chips or corridor.
        let o = Overlay::build(&moment(None, arc, 0.5));
        assert!(o.labels.is_empty() && o.vertices.is_empty() && o.screen.is_empty());
    }

    #[test]
    fn ordinary_traffic_shows_no_outline_that_could_be_road_paint() {
        // Returns 60 cm beside the mirrors, then 2 m ahead, and one the car
        // doesn't confirm.
        let ring = [200, 160, 201, 160, 590, -45, 590, -50, -300, 40, -300, 50];
        let build = |parking| Overlay::build(&Moment {
            fp: CAR, contour: Some(Contour { ring: &ring, cm: Some(&[60, 60, 200, 200, -1, -1]) }),
            presence: 1., status: false, parking, follow: false, arc: None, planned: false,
        });
        let outline = |o: &Overlay| styles(o).iter().any(|&s| s == Style::Fence as u8 || s == Style::Dash as u8);
        let (driving, parking) = (build(false), build(true));
        assert!(outline(&parking) && !outline(&driving));
        // The wash and its distance still warn.
        assert!(styles(&driving).contains(&(Style::Gap as u8)));
        assert_eq!(driving.labels, ["60 cm"]);
    }

    #[test]
    fn a_closer_side_wall_does_not_hide_the_front_gap() {
        let ring = [200, 148, 201, 148, 456, -45, 456, -50];
        let contour = Contour { ring: &ring, cm: Some(&[55, 55, 86, 86]) };
        let moment = Moment {
            fp: CAR, contour: Some(contour), presence: 1., status: false, parking: false, follow: true, planned: false,
            arc: Arc::new(crate::log::ape::DRIVE, 0., CAR.wheelbase),
        };
        let o = Overlay::build(&moment);
        assert_eq!(o.labels, ["86 cm", "55 cm"]);
        let forecast = Overlay::build(&Moment { planned: true, ..moment });
        assert_eq!(forecast.labels, o.labels);
        assert_eq!(forecast.vertices, o.vertices, "keep the steering warning before impact");
        assert!(o.screen.iter().all(|v| v.position[0].abs() > 1.5));
        assert_eq!(Overlay::build(&Moment { arc: None, ..moment }).labels, ["55 cm"]);
    }

    #[test]
    fn stop_chip_reads_stop_over_centimetres_on_red() {
        let near = Return { at: [0.0, 1.25], distance: 0.25 };
        let mut o = Overlay::default();
        o.distance_label(&CAR, &near);
        assert_eq!(o.labels, ["STOP", "25 cm"]);
        assert!(o.vertices.is_empty(), "all on screen");
        let chip = o.screen.iter().find(|v| v.shape[2] as u8 == Style::Chip as u8).unwrap();
        assert!(chip.shape[3] < 0.0, "filled");
        assert_eq!(chip.color, linear(RED).extend(1.0).to_array());
        // On screen, pinned behind the car.
        assert!(o.screen.iter().all(|v| v.position[2] > 1.0 && v.position[1] == CHIP_Y));
        let mut far = Overlay::default();
        far.distance_label(&CAR, &Return { at: [0.0, 5.0], distance: 4.0 });
        assert!(far.labels.is_empty() && far.screen.is_empty());
    }

    #[test]
    fn the_corridor_stops_at_the_impact() {
        let arc = Arc::new(crate::log::ape::REVERSE, 0.0, CAR.wheelbase).unwrap();
        let mut o = Overlay::default();
        o.guides(&CAR, &arc, Some(0.5));
        let far = o.vertices.iter().map(|v| v.position[2]).fold(0.0f32, f32::max);
        assert!(far < 1.0 + 0.5 + 0.19, "{far}");
    }
}
