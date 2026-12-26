//! Park assist: clearance between the car's footprint and the 360°
//! contour (`log.proximity`), by sector, plus the steering path and where
//! it first meets a return. Scene frame: rear axle at the origin, x right,
//! z back, metres.
//!
//! The contour is the car's own occupancy estimate, not a ranging sensor.
//! A missing return never means clear, so nothing here reports "clear".
use super::parking::ring_segments;
use crate::log::ape;
use crate::log::model::{Log, Stream};

/// Bands (m from the body) at the firmware's contour colour stops
/// (2026.44.3.2 `cluster/rb_*`): red to 30 cm, orange from 64 cm, white
/// from 112 cm.
pub const CAUTION: f64 = 1.12;
pub const CLOSE: f64 = 0.64;
pub const STOP: f64 = 0.3;
/// Park assist shows fully in Reverse or at or below 8 km/h, and is gone at
/// 12. The firmware fades it until 32 (`rb_vel_fade_*_kph`), but without its
/// distances the orange wash reads as smeared road paint.
pub const FADE_KMH: [f32; 2] = [8.0, 12.0];
/// Guideline length along the path.
pub const GUIDE: f64 = 3.0;
const GUIDE_STEP: f64 = 0.05;

/// The car's outline on the ground: a body with rounded bumper corners
/// plus mirror bumps, so the rear corners aren't measured at mirror width.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Footprint {
    /// Front bumper z (negative).
    pub front: f64,
    /// Rear bumper z (positive).
    pub rear: f64,
    /// Body half width, without mirrors.
    pub half_width: f64,
    pub wheelbase: f64,
    /// Mirror centre z and half width across the mirrors.
    pub mirrors: [f64; 2],
}

/// Plan-view bumper corner radius (conservative for a Model 3 / Y).
const CORNER: f64 = 0.25;
/// Each mirror's reach past the body, and its length along it.
const MIRROR: [f64; 2] = [0.12, 0.24];

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Level {
    Caution,
    Close,
    Stop,
}

impl Level {
    pub fn of(distance: f64) -> Option<Level> {
        match distance {
            d if d <= STOP => Some(Level::Stop),
            d if d <= CLOSE => Some(Level::Close),
            d if d <= CAUTION => Some(Level::Caution),
            _ => None,
        }
    }
}

/// Ten zones, clockwise from the front left seen from above.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sector {
    FrontLeft,
    Front,
    FrontRight,
    RightFront,
    RightRear,
    RearRight,
    Rear,
    RearLeft,
    LeftRear,
    LeftFront,
}

impl Sector {
    pub const COUNT: usize = 10;
}

impl Footprint {
    /// From model bounds (mirrors included) and the wheel rig. Mirrors sit
    /// 39 % back from the front bumper.
    pub fn from_bounds(front: f64, rear: f64, half_width: f64, wheelbase: f64) -> Footprint {
        let mirror_z = front + 0.39 * (rear - front);
        Footprint { front, rear, half_width: half_width - MIRROR[0], wheelbase, mirrors: [mirror_z, half_width] }
    }

    /// Body (rounded) and mirror distances with their nearest points.
    fn parts(&self, [x, z]: [f64; 2]) -> [(f64, [f64; 2]); 2] {
        // Rounded rectangle: the rectangle shrunk by the radius, grown back.
        let r = CORNER.min(self.half_width);
        let (hw, cz, hz) = (self.half_width - r, (self.front + self.rear) / 2.0, (self.rear - self.front) / 2.0 - r);
        let inner = [x.clamp(-hw, hw), z.clamp(cz - hz, cz + hz)];
        let (dx, dz) = (x - inner[0], z - inner[1]);
        let d = dx.hypot(dz);
        let body = if d > 1e-9 { (d - r, [inner[0] + dx / d * r, inner[1] + dz / d * r]) } else { (0.0, [x, z]) };
        let [mz, mw] = self.mirrors;
        let half = MIRROR[1] / 2.0;
        let m = [x.clamp(-mw, mw), z.clamp(mz - half, mz + half)];
        let mirror = ((x - m[0]).hypot(z - m[1]), m);
        [(body.0.max(0.0), body.1), mirror]
    }

    /// Metres from the outline, 0 inside.
    pub fn distance(&self, p: [f64; 2]) -> f64 {
        let [a, b] = self.parts(p);
        a.0.min(b.0)
    }

    /// The outline point nearest `p`.
    pub fn closest(&self, p: [f64; 2]) -> [f64; 2] {
        let [a, b] = self.parts(p);
        if a.0 <= b.0 { a.1 } else { b.1 }
    }

    /// Bumpers split in thirds (corners join the outer ones), sides in halves.
    pub fn sector(&self, [x, z]: [f64; 2]) -> Sector {
        let third = self.half_width / 3.0;
        let column = |l, c, r| if x < -third { l } else if x > third { r } else { c };
        if z < self.front {
            column(Sector::FrontLeft, Sector::Front, Sector::FrontRight)
        } else if z > self.rear {
            column(Sector::RearLeft, Sector::Rear, Sector::RearRight)
        } else {
            let ahead = z < (self.front + self.rear) / 2.0;
            match (x < 0.0, ahead) {
                (true, true) => Sector::LeftFront,
                (true, false) => Sector::LeftRear,
                (false, true) => Sector::RightFront,
                (false, false) => Sector::RightRear,
            }
        }
    }
}

/// One contour packet: positions, and the car's own per-point clearances
/// when recorded (`log.proximity_cm`).
#[derive(Clone, Copy, Debug)]
pub struct Contour<'a> {
    pub ring: &'a [i16],
    pub cm: Option<&'a [i16]>,
}

impl<'a> Contour<'a> {
    pub fn at(log: &'a Log, time: f64) -> Option<Self> {
        let p = &log.proximity;
        let i = p.index_at(time).filter(|&i| time - p.time(i) < 0.5)?;
        let ring = p.value(i);
        let cm = (log.proximity_cm.len() == p.len()).then(|| log.proximity_cm.value(i).as_slice());
        Some(Self { ring, cm })
    }

    /// Reads the contour at `time` from memory or the transient file-backed cache.
    pub fn with_at<R>(log: &Log, time: f64, f: impl FnOnce(Option<Contour<'_>>) -> R) -> R {
        let mut f = Some(f);
        match log.with_proximity_sample(time, |ring, cm| f.take().unwrap()(Some(Contour { ring, cm: cm.map(|c| c.as_slice()) }))) {
            Some(out) => out,
            None => f.take().unwrap()(None),
        }
    }

    pub fn new(ring: &'a [i16]) -> Contour<'a> {
        Contour { ring, cm: None }
    }

    /// Whether the car confirms point `k` (always, without its flags).
    pub fn confirmed(&self, k: usize) -> bool {
        self.cm.is_none_or(|c| c.get(k % c.len().max(1)).is_some_and(|&d| d >= 0))
    }

    /// Adjacent returns: (index of `a`, `[a, b]`, either end confirmed).
    /// Flags flicker point by point along one obstacle.
    pub fn segments(&self) -> impl Iterator<Item = (usize, [[f64; 2]; 2], bool)> + 'a {
        let this = *self;
        ring_segments(self.ring).map(move |(k, s)| (k, s, this.confirmed(k) || this.confirmed(k + 1)))
    }

    /// Point `k` at `p`: the car's own clearance when recorded (its exact
    /// body), else ours from the footprint.
    pub fn distance(&self, fp: &Footprint, k: usize, p: [f64; 2]) -> f64 {
        match self.cm.and_then(|c| c.get(k % c.len().max(1))) {
            Some(&d) if d >= 0 => f64::from(d) / 100.0,
            _ => fp.distance(p),
        }
    }
}

/// One contour return and its clearance.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Return {
    pub at: [f64; 2],
    pub distance: f64,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Clearance {
    /// Nearest return per [`Sector`].
    pub sectors: [Option<Return>; Sector::COUNT],
    pub nearest: Option<Return>,
}

impl Clearance {
    pub fn measure(fp: &Footprint, contour: Contour) -> Clearance {
        let mut out = Clearance::default();
        // Unconfirmed points are drawn, never measured.
        for (k, [at, _], _) in contour.segments().filter(|&(k, ..)| contour.confirmed(k)) {
            let r = Return { at, distance: contour.distance(fp, k, at) };
            for slot in [&mut out.sectors[fp.sector(at) as usize], &mut out.nearest] {
                if slot.is_none_or(|s| r.distance < s.distance) {
                    *slot = Some(r);
                }
            }
        }
        out
    }

    pub fn level(&self, s: Sector) -> Option<Level> {
        self.sectors[s as usize].and_then(|r| Level::of(r.distance))
    }
}

/// What park assist can say at one moment.
#[derive(Clone, Debug, PartialEq)]
pub enum Reading {
    /// No contour within the last 0.5 s.
    NoData,
    /// A contour with every return at the horizon. Recordings show this
    /// while reversing into a bay, so nothing may call it clear.
    NoReturns,
    /// Returns the car doesn't confirm (flag clear): drawn, not measured.
    Unconfirmed,
    Measured(Box<Clearance>),
}

impl Reading {
    pub fn of(fp: &Footprint, contour: Option<Contour>) -> Reading {
        match contour {
            None => Reading::NoData,
            Some(r) => {
                let c = Clearance::measure(fp, r);
                match (c.nearest.is_some(), r.segments().next().is_some()) {
                    (true, _) => Reading::Measured(Box::new(c)),
                    (false, true) => Reading::Unconfirmed,
                    (false, false) => Reading::NoReturns,
                }
            }
        }
    }
}

/// How much of park assist shows: 1 in Reverse, slow or of unknown
/// speed, fading to 0 by 12 km/h. Labels and guidelines need 1.
pub fn presence(gear: u8, kmh: Option<f32>) -> f32 {
    let [lo, hi] = FADE_KMH;
    match kmh {
        _ if gear == ape::REVERSE => 1.0,
        None => 1.0,
        Some(v) => 1.0 - ((v.abs() - lo) / (hi - lo)).clamp(0.0, 1.0),
    }
}

/// Seconds the live camera takes to ease into or out of the park view.
pub const PARK_EASE: f64 = 0.9;
/// A short crawl following Reverse still belongs to the manoeuvre.
const CRAWL: f64 = 10.;
/// Bound the work for a recorder repeating the same timestamp.
pub(crate) const PARK_SHIFTS: usize = 16;

/// The contour and uncertainty label depend on the current reading, even
/// if the camera has already lowered and the driver slows down again.
pub fn correcting(log: &Log, t: f64) -> bool {
    let gears = &log.gears;
    let Some(i) = gears.index_at(t) else { return false };
    if i == 0 || *gears.value(i) != ape::DRIVE || *gears.value(i - 1) != ape::REVERSE { return false; }
    let elapsed = t - gears.time(i);
    elapsed < PARK_EASE || (elapsed < CRAWL + PARK_EASE && log.speed.sample(t).is_some_and(|v| v.abs() < 14.))
}

/// Live Follow camera blend. Forward corrections pan across the car
/// without dropping back down to the driving camera between shifts.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ParkView {
    pub lift: f32,
    pub forward: f32,
}

/// Lower the high view once on sustained departure. Deriving the start
/// from speed history keeps packet steps out of the pitch, even on seeks.
fn correction(speed: &Stream<f32>, shift: f64, until: f64) -> f32 {
    const LOWER: f64 = 2.25;
    const SUSTAIN: f64 = 0.15;
    if until - shift >= CRAWL + LOWER { return 0.; }
    let Some(first) = speed.index_at(shift).filter(|&i| shift - speed.time(i) < 0.5) else { return 0. };
    let mut leave = shift + CRAWL;
    let mut moving = None;
    let mut previous = shift;
    // Normally 50–60 reports/s. Bound work even for repeated timestamps.
    for i in first..speed.len().min(first + 1024) {
        let at = speed.time(i);
        if at > until || at > leave { break; }
        if at - previous > SUSTAIN { moving = None; }
        previous = at;
        if *speed.value(i) > FADE_KMH[0] {
            if at - *moving.get_or_insert(at.max(shift)) >= SUSTAIN {
                leave = at;
                break;
            }
        } else {
            moving = None;
        }
    }
    1. - super::terrain::smoothstep(until - leave, 0., LOWER) as f32
}

pub fn park_view(log: &Log, t: f64) -> ParkView {
    let gears = &log.gears;
    let Some(i) = gears.index_at(t) else { return ParkView::default() };
    let mut view = ParkView::default();
    // Integrate the gear changes over the easing interval. A second
    // change can interrupt a pan without resetting the first one.
    let mut used = 0.;
    for j in (0..=i).rev().take(PARK_SHIFTS) {
        let shift = gears.time(j);
        let weight = super::terrain::smoothstep(t - shift, 0., PARK_EASE) as f32;
        let share = weight - used;
        match *gears.value(j) {
            ape::REVERSE => view.lift += share,
            ape::DRIVE if j > 0 && *gears.value(j - 1) == ape::REVERSE => {
                let until = if j == i { t } else { gears.time(j + 1) };
                view.lift += share * correction(&log.speed, shift, until);
                view.forward += share;
            }
            _ => {}
        }
        if weight == 1. { break; }
        used = weight;
    }
    view
}

/// The bicycle-model arc the rear axle follows. Matches the wheel rig
/// (`render::wheels`): 12:1 handwheel ratio, positive curvature turns left.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Arc {
    pub curvature: f64,
    /// +1 forward (Drive), −1 backward (Reverse).
    pub direction: f64,
}

impl Arc {
    pub fn new(gear: u8, steering: f32, wheelbase: f64) -> Option<Arc> {
        let direction = match gear {
            ape::DRIVE => 1.0,
            ape::REVERSE => -1.0,
            _ => return None,
        };
        let wheel = if steering.is_finite() { (-f64::from(steering).to_radians() / 12.0).clamp(-0.7, 0.7) } else { 0.0 };
        Some(Arc { curvature: wheel.tan() / wheelbase.max(1.0), direction })
    }

    /// Rear axle position and yaw after `travel` m in this direction.
    fn pose(&self, travel: f64) -> ([f64; 2], f64) {
        let s = travel * self.direction;
        let yaw = self.curvature * s;
        if self.curvature.abs() < 1e-6 {
            return ([0.0, -s], yaw);
        }
        let r = 1.0 / self.curvature;
        ([-r * (1.0 - yaw.cos()), -r * yaw.sin()], yaw)
    }

    /// A car-frame point `local` after `travel` m.
    pub fn place(&self, travel: f64, [lx, lz]: [f64; 2]) -> [f64; 2] {
        let ([x, z], yaw) = self.pose(travel);
        let (s, c) = yaw.sin_cos();
        [x + lx * c + lz * s, z - lx * s + lz * c]
    }

    /// A scene point in the car frame after `travel` m.
    fn local(&self, travel: f64, [px, pz]: [f64; 2]) -> [f64; 2] {
        let ([x, z], yaw) = self.pose(travel);
        let (s, c) = yaw.sin_cos();
        let (dx, dz) = (px - x, pz - z);
        [dx * c - dz * s, dx * s + dz * c]
    }

    /// Travel until the footprint first touches a return, within [`GUIDE`].
    /// Returns already under the footprint are contour noise and skipped.
    pub fn impact(&self, fp: &Footprint, contour: Contour) -> Option<f64> {
        let reach = GUIDE + fp.rear.max(-fp.front) + fp.half_width;
        let near: Vec<[f64; 2]> = contour
            .segments()
            .filter(|&(k, ..)| contour.confirmed(k))
            .map(|(_, [a, _], _)| a)
            .filter(|&p| fp.distance(p) > 0.0 && p[0].hypot(p[1]) < reach)
            .collect();
        let steps = (GUIDE / GUIDE_STEP).round() as usize;
        (1..=steps).map(|i| i as f64 * GUIDE_STEP).find(|&t| near.iter().any(|&p| fp.distance(self.local(t, p)) == 0.0))
    }

    /// The leading bumper corners (left, right) in the car frame.
    pub fn corners(&self, fp: &Footprint) -> [[f64; 2]; 2] {
        let z = if self.direction > 0.0 { fp.front } else { fp.rear };
        [[-fp.half_width, z], [fp.half_width, z]]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CAR: Footprint = Footprint { front: -3.7, rear: 1.0, half_width: 1.0, wheelbase: 2.9, mirrors: [-1.9, 1.12] };

    /// A ring (forward, left cm) that sees a wall `gap` m behind the rear
    /// bumper and nothing else.
    fn wall_behind(gap: f64) -> Vec<i16> {
        let mut ring = vec![0i16; 720];
        for k in 0..360 {
            let a = (k as f64).to_radians();
            let (f, l) = (145.0 + 700.0 * a.cos(), 700.0 * a.sin());
            ring[2 * k] = f.round() as i16;
            ring[2 * k + 1] = l.round() as i16;
        }
        // Rear z = −forward: the wall sits at forward −(rear + gap).
        let wall = -(CAR.rear + gap) * 100.0;
        for (i, l) in (-150..=150).step_by(10).enumerate() {
            ring[2 * (165 + i)] = wall as i16;
            ring[2 * (165 + i) + 1] = l;
        }
        ring
    }

    #[test]
    fn levels_follow_the_bands_and_beyond_is_unknown_not_clear() {
        assert_eq!(Level::of(0.1), Some(Level::Stop));
        assert_eq!(Level::of(0.3), Some(Level::Stop));
        assert_eq!(Level::of(0.5), Some(Level::Close));
        assert_eq!(Level::of(1.0), Some(Level::Caution));
        assert_eq!(Level::of(2.0), None);
    }

    #[test]
    fn footprint_distance_and_sectors() {
        assert_eq!(CAR.distance([0.0, 0.0]), 0.0);
        assert!((CAR.distance([1.5, 0.0]) - 0.5).abs() < 1e-12);
        // Rounded corner: 25 cm radius about (0.75, 0.75).
        assert!((CAR.distance([1.3, 1.4]) - ((0.55f64).hypot(0.65) - 0.25)).abs() < 1e-12);
        // Mirrors reach 12 cm past the body.
        assert!((CAR.distance([1.5, -1.9]) - 0.38).abs() < 1e-12);
        assert_eq!(CAR.closest([1.5, -1.9]), [1.12, -1.9]);
        assert_eq!(CAR.sector([0.0, 1.5]), Sector::Rear);
        assert_eq!(CAR.sector([-2.0, 1.5]), Sector::RearLeft);
        assert_eq!(CAR.sector([0.5, -4.0]), Sector::FrontRight);
        assert_eq!(CAR.sector([-1.5, -3.0]), Sector::LeftFront);
        assert_eq!(CAR.sector([1.5, 0.5]), Sector::RightRear);
        let c = CAR.closest([3.0, 5.0]);
        assert!((CAR.distance(c)).abs() < 1e-9 && c[0] > 0.75 && c[1] > 0.75);
        let fp = Footprint::from_bounds(-3.73, 0.97, 1.05, 2.875);
        assert!((fp.half_width - 0.93).abs() < 1e-12 && fp.mirrors[1] == 1.05);
    }

    #[test]
    fn a_wall_behind_marks_the_rear_sectors_only() {
        let c = Clearance::measure(&CAR, Contour::new(&wall_behind(0.25)));
        let nearest = c.nearest.unwrap();
        assert!((nearest.distance - 0.25).abs() < 0.011, "{nearest:?}");
        assert_eq!(c.level(Sector::Rear), Some(Level::Stop));
        assert_eq!(c.level(Sector::Front), None);
        assert_eq!(c.level(Sector::LeftFront), None);
        // The horizon is skipped: no fake returns at 7 m.
        assert!(c.sectors[Sector::Front as usize].is_none());
    }

    #[test]
    fn reversing_straight_hits_the_wall_after_the_gap() {
        let arc = Arc::new(ape::REVERSE, 0.0, CAR.wheelbase).unwrap();
        let hit = arc.impact(&CAR, Contour::new(&wall_behind(1.0))).unwrap();
        assert!((hit - 1.0).abs() <= GUIDE_STEP + 1e-9, "{hit}");
        assert_eq!(Arc::new(ape::DRIVE, 0.0, CAR.wheelbase).unwrap().impact(&CAR, Contour::new(&wall_behind(1.0))), None);
        assert_eq!(Arc::new(ape::PARK, 0.0, CAR.wheelbase), None);
    }

    #[test]
    fn arcs_turn_with_the_handwheel_both_ways() {
        // Wheel left (negative), forward: the car moves left (−x).
        let left = Arc::new(ape::DRIVE, -360.0, CAR.wheelbase).unwrap();
        let [x, z] = left.place(2.0, [0.0, 0.0]);
        assert!(x < -0.1 && z < -1.9, "{x} {z}");
        // Reversing with the same wheel also backs to the left.
        let back = Arc::new(ape::REVERSE, -360.0, CAR.wheelbase).unwrap();
        let [x, z] = back.place(2.0, [0.0, 0.0]);
        assert!(x < -0.1 && z > 1.9, "{x} {z}");
        // `local` inverts `place`.
        let p = back.place(1.3, [0.4, 0.9]);
        let q = back.local(1.3, p);
        assert!((q[0] - 0.4).abs() < 1e-9 && (q[1] - 0.9).abs() < 1e-9);
    }

    #[test]
    fn the_cars_own_clearance_wins_and_unconfirmed_points_are_not_measured() {
        let ring = wall_behind(0.5);
        let mut cm = [-1i16; 360];
        cm[170..190].fill(42);
        let c = Clearance::measure(&CAR, Contour { ring: &ring, cm: Some(&cm) });
        assert_eq!(c.nearest.map(|r| r.distance), Some(0.42));
        // Only the confirmed stretch is measured; the rest is still there.
        let flagged = Contour { ring: &ring, cm: Some(&cm) };
        // 170..190 confirmed: segments starting at 169..=189 touch one.
        assert_eq!(flagged.segments().filter(|s| s.2).count(), 21);
        assert_eq!(flagged.segments().count(), Contour::new(&ring).segments().count());
    }

    #[test]
    fn an_empty_or_missing_contour_is_never_clear() {
        let empty: Vec<i16> = (0..360).flat_map(|k| {
            let a = (k as f64).to_radians();
            [(145.0 + 700.0 * a.cos()) as i16, (700.0 * a.sin()) as i16]
        }).collect();
        assert_eq!(Reading::of(&CAR, Some(Contour::new(&empty))), Reading::NoReturns);
        assert_eq!(Reading::of(&CAR, None), Reading::NoData);
        let ring = wall_behind(0.5);
        assert_eq!(Reading::of(&CAR, Some(Contour { ring: &ring, cm: Some(&[-1; 360]) })), Reading::Unconfirmed);
        assert!(matches!(Reading::of(&CAR, Some(Contour::new(&wall_behind(0.5)))), Reading::Measured(_)));
    }

    #[test]
    fn the_park_view_eases_in_and_out_of_reverse_at_any_seek() {
        let mut log = Log::default();
        log.gears.change(0.0, ape::DRIVE);
        log.gears.change(10.0, ape::REVERSE);
        log.gears.change(20.0, ape::DRIVE);
        let at = |t| park_view(&log, t).lift;
        assert_eq!([at(-1.0), at(5.0), at(10.0), at(15.0), at(20.0), at(25.0)], [0.0, 0.0, 0.0, 1.0, 1.0, 0.0]);
        assert!((at(10.0 + PARK_EASE / 2.0) - 0.5).abs() < 1e-6);
        assert!(at(20.2) > at(20.4) && at(20.4) > 0.0);
    }

    #[test]
    fn slow_shunts_pan_without_lowering_the_camera() {
        let mut log = Log::default();
        for (t, g) in [(0., ape::DRIVE), (5., ape::REVERSE), (10., ape::DRIVE), (15., ape::REVERSE), (20., ape::DRIVE)] {
            log.gears.change(t, g);
        }
        for i in 0..330 { log.speed.push(f64::from(i) * 0.1, 2.); }
        let at = |t| park_view(&log, t);
        assert_eq!(at(2.), ParkView::default());
        for t in [10., 10.45, 12., 15., 15.45, 16., 26.] {
            assert_eq!(at(t).lift, 1.);
        }
        assert!(at(10.45).forward > 0.4 && at(10.45).forward < 0.6);
        assert_eq!(at(12.).forward, 1.);
        assert_eq!(at(16.).forward, 0.);
        assert!(at(31.).lift > 0. && at(31.).lift < 1.);
        assert_eq!(at(33.).lift, 0.);
    }

    #[test]
    fn shifts_can_interrupt_a_pan_without_a_jump() {
        let mut log = Log::default();
        for (t, g) in [(0., ape::REVERSE), (2., ape::DRIVE), (2.1, ape::REVERSE), (2.2, ape::DRIVE), (2.4, ape::REVERSE)] {
            log.gears.change(t, g);
        }
        for i in 0..40 { log.speed.push(f64::from(i) * 0.1, 2.); }
        let mut prior = 0.;
        for frame in 0..120 {
            let view = park_view(&log, 2. + f64::from(frame) / 60.);
            assert!((view.lift - 1.).abs() < 1e-6);
            assert!((view.forward - prior).abs() < 0.03);
            prior = view.forward;
        }
        assert_eq!(prior, 0.);
    }

    #[test]
    fn a_departure_is_one_glide_even_if_speed_oscillates_or_drops() {
        let mut log = Log::default();
        log.gears.change(0., ape::REVERSE);
        log.gears.change(2., ape::DRIVE);
        for i in 0..=100 {
            let speed = if i == 25 || (40..=50).contains(&i) { 12. } else { 7. };
            log.speed.push(f64::from(i) / 10., speed);
        }
        let lift = |t| park_view(&log, t).lift;
        assert_eq!(lift(4.1), 1.);
        assert_eq!(lift(7.), 0.);
        assert!(correcting(&log, 7.));
        assert!(!correcting(&log, 14.));
        let mut prev = 1.;
        for frame in 0..=480 {
            let now = lift(3. + f64::from(frame) / 60.);
            assert!((0. ..0.012).contains(&(prev - now)));
            prev = now;
        }
        assert_eq!(lift(4.1), 1.);
    }

    #[test]
    fn shows_in_reverse_or_when_slow() {
        assert_eq!(presence(ape::REVERSE, Some(20.0)), 1.0);
        assert_eq!(presence(ape::DRIVE, Some(5.0)), 1.0);
        assert_eq!(presence(ape::DRIVE, None), 1.0);
        assert_eq!(presence(ape::DRIVE, Some(10.0)), 0.5);
        // Nothing to mistake for road paint at driving speed.
        assert_eq!(presence(ape::DRIVE, Some(12.1)), 0.0);
        // Recordings report reverse speed as negative.
        assert_eq!(presence(ape::PARK, Some(-3.2)), 1.0);
    }
}
