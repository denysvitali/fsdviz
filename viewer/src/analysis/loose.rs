//! Things standing on the road that the car doesn't list: newer software
//! names no cones, barriers or bins in Objects. What still tells is the
//! colour of the edge returns ([`Kind::Loose`]) on ground the drivable area
//! calls road. Three out of ten of those returns stand over a metre inside
//! the road, where walls and kerbs have next to none. Nothing says what a
//! thing is, so it has a place and a size and no name.
//!
//! What is known depends only on the packets of the last [`WINDOW`]
//! seconds, so a seek shows what playing up to it does.
use super::barriers::evidence::{Kind, BODY};
use super::forecast::current_forecast;
use super::landmark_hold::BEHIND;
use super::pose::{pose_at, through, PoseSample};
use super::terrain::{unpack_channel, RasterError, ScanChannel, COL, COUNT, HEIGHT, LAG, ROW, SCALE, SCAN_CLOSE, WIDTH};
use crate::log::{model::FORECAST_STRIDE, Log, Track};
use glam::DVec2;
use std::collections::{HashMap, VecDeque};

/// How long a return counts, seconds. Packets come 1.2 s apart.
const WINDOW: f64 = 12.;
/// Returns up to here tell that something stands there, metres. Those from
/// up to `NEAR` tell its shape: farther ones wander by more than its size
/// and would join a row of posts into a wall.
const REACH: f32 = 28.;
const NEAR: f32 = 14.;
/// Lower ones are the road or its paint, metres.
const LOW: f32 = 0.15;
/// Returns in the same or a neighbouring cell are one group, metres.
const CELL: f64 = 0.4;
/// Returns it takes.
const RETURNS: usize = 8;
/// The dense edge raster comes six times as often as packets, so it tells
/// sooner what stays. This share of the rasters has to show a thing: nearly
/// all of them if only one packet has it so far.
const SEEN: f32 = 0.25;
const SURE: f32 = 0.95;
/// From this value on, and this many cells around, a raster shows something.
const LIT: u8 = 32;
const SPREAD: usize = 2;
/// So much of a group has to stand on the road: the rest is the roadside's.
const ON_ROAD: f64 = 0.7;
/// Longer ones are fences, metres.
const LONGEST: f64 = 6.;
/// No single thing is wider than a lorry, metres.
const WIDEST: f64 = 2.6;
const HIGH: f32 = 0.4;
/// A box with fewer returns than this share of its cells is halved, so that
/// none covers ground where nothing was seen.
const FILLED: f64 = 0.5;
/// Things this close to the middle of the planned path aren't there: the car
/// is about to drive through them. Half its width, metres.
const PATH: f64 = 1.;
/// A road user counts for as long as this after its last report, seconds.
/// Some come and go every other packet.
const GONE: f64 = 1.2;

/// Something on the ground, in the pose plane or in a car frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Thing {
    /// East and north, or forward and left.
    pub centre: DVec2,
    /// Along its longer side.
    pub axis: DVec2,
    /// Length, width and height, metres.
    pub size: [f32; 3],
}

impl Thing {
    /// The middle and both ends.
    fn points(&self) -> [DVec2; 3] {
        let end = self.axis * f64::from(self.size[0]) * 0.5;
        [self.centre, self.centre + end, self.centre - end]
    }

    /// Whether `p` is no farther than `reach` metres from its box.
    pub fn near(&self, p: DVec2, reach: f64) -> bool {
        User(self.centre, self.axis, DVec2::new(self.size[0].into(), self.size[1].into()) * 0.5).within(p, reach)
    }
}

#[derive(Clone, Copy)]
struct Return {
    at: DVec2,
    height: f32,
    road: bool,
    near: bool,
    /// The share of the rasters since the packet before that show it.
    seen: f32,
    /// The number of its packet.
    packet: usize,
}

/// Where a road user is: the middle, its direction and half its size.
struct User(DVec2, DVec2, DVec2);

impl User {
    fn of(t: &Track) -> Self {
        Self(DVec2::new(t.x.into(), t.y.into()), DVec2::from_angle(t.yaw.into()), DVec2::new(t.length.into(), t.width.into()) * 0.5)
    }

    /// From the frame of a car at `pose` into the pose plane.
    fn moved(self, pose: &PoseSample) -> Self {
        Self(plane(pose, self.0), DVec2::from_angle(pose.heading).rotate(self.1), self.2)
    }

    /// Whether the thing is it, or a part of it.
    fn covers(&self, thing: &Thing) -> bool {
        let near = 0.5 * f64::from(thing.size[1]) + 0.3;
        thing.points().iter().any(|&p| self.within(p, near))
    }

    fn within(&self, p: DVec2, reach: f64) -> bool {
        let d = p - self.0;
        DVec2::new(d.dot(self.1), d.perp_dot(self.1)).abs().cmplt(self.2 + reach).all()
    }
}

/// The road users at `time`, in the pose plane.
fn users(log: &Log, time: f64) -> Vec<User> {
    let tracks = log.tracks.sample(time).map_or(&[][..], |j| log.tracks.items(j));
    let Some(pose) = pose_at(through(&log.poses, time), time).filter(|p| p.heading.is_finite()) else { return vec![] };
    tracks.iter().map(User::of).filter(|u| u.0.length() < 2. * f64::from(REACH)).map(|u| u.moved(&pose)).collect()
}

/// Where road users were in the [`GONE`] seconds up to `time`.
fn passed(log: &Log, time: f64) -> Vec<User> {
    (0..5).flat_map(|k| users(log, time - f64::from(k) * GONE / 4.)).collect()
}

/// The recording car in its own frame.
fn own() -> User {
    let [half, rear, front] = BODY.map(f64::from);
    User(DVec2::X * (front - rear) * 0.5, DVec2::X, DVec2::new(front + rear, 2. * half) * 0.5)
}

struct Packet {
    time: f64,
    returns: Vec<Return>,
    users: Vec<User>,
}

#[derive(Default)]
pub struct Loose {
    packets: VecDeque<Packet>,
    /// Packets received up to here have been looked at.
    until: Option<f64>,
    things: Vec<Thing>,
    pixels: Vec<u8>,
}

impl Loose {
    /// The things to draw at `time`, in the car frame of `now`. Not where a
    /// road user is by now, nor where the car itself is or is about to be.
    pub fn around(&mut self, log: &Log, time: f64, now: &PoseSample) -> Vec<Thing> {
        let plan = current_forecast(log, time).map_or(&[][..], |f| &f.1.data[..]);
        let turn = DVec2::from_angle(-now.heading);
        self.at(log, time);
        // After a break in the poses nothing known before can be placed.
        let from = self.until.unwrap_or(time);
        let since = || through(&log.poses, time).iter().rev().take_while(|p| p.time > from);
        if since().any(|p| p.gap) { return vec![]; }
        let users: Vec<_> = if self.things.is_empty() { vec![] } else { passed(log, time) };
        let own = |p: &PoseSample| own().moved(p);
        self.things.iter()
            .filter(|t| !own(now).covers(t) && !since().any(|p| own(&PoseSample::of(p)).covers(t)) && !users.iter().any(|u| u.covers(t)))
            .map(|t| Thing { centre: local(now, t.centre), axis: turn.rotate(t.axis), ..*t })
            .filter(|t| t.centre.x > -BEHIND)
            .filter(|t| !plan.chunks_exact(FORECAST_STRIDE).any(|p| {
                let p = DVec2::new(p[0].into(), p[1].into()) * 0.01;
                t.points().iter().any(|q| q.distance_squared(p) < PATH * PATH)
            }))
            .collect()
    }

    /// Learns what came in by `time`.
    pub fn at(&mut self, log: &Log, time: f64) {
        // A scan stays open for a moment, and so do the poses around it.
        let now = time - SCAN_CLOSE;
        if self.until.is_some_and(|t| now < t || now > t + WINDOW) { self.forget(); }
        // A new live window can start without any.
        let Some(last) = log.edges.index_at(now).filter(|&i| log.edges.time(i) > now - WINDOW) else { return };
        let latest = log.edges.time(last);
        if self.until.is_some_and(|t| latest <= t) { return; }
        let mut after = self.until.unwrap_or(f64::NEG_INFINITY).max(latest - WINDOW);
        // Nothing before a break in the poses can be placed.
        let poses = through(&log.poses, latest + SCAN_CLOSE);
        if let Some(gap) = poses.iter().rev().take_while(|p| p.time > after).find(|p| p.gap) {
            self.forget();
            after = gap.time;
        }
        let first = (0..=last).rev().take_while(|&i| log.edges.time(i) > after).last().unwrap_or(last);
        for i in first..=last {
            // Its raster can still be on its way from the file.
            let Some(packet) = self.read(log, i) else { return };
            self.until = Some(packet.time);
            self.packets.push_back(packet);
        }
        self.packets.retain(|p| p.time > latest - WINDOW);
        self.find();
        let poses = through(&log.poses, latest);
        let driven: Vec<_> = poses.iter().rev().take_while(|p| p.time > latest - WINDOW).map(|p| own().moved(&PoseSample::of(p))).collect();
        self.things.retain(|t| !driven.iter().any(|o| o.covers(t)));
    }

    fn forget(&mut self) {
        self.packets.clear();
        self.things.clear();
        self.until = None;
    }

    /// The loose returns of a packet. `None` while the raster is loading.
    fn read(&mut self, log: &Log, i: usize) -> Option<Packet> {
        let time = log.edges.time(i);
        let mut packet = Packet { time, returns: vec![], users: passed(log, time) };
        let poses = through(&log.poses, time + SCAN_CLOSE);
        let Some(pose) = pose_at(poses, time).filter(|p| p.heading.is_finite()) else { return Some(packet) };
        let near: Vec<_> = log.edges.items(i).iter()
            .filter(|p| Kind::of(p.color) == Kind::Loose && (LOW..3.).contains(&p.z) && p.x.hypot(p.y) < REACH)
            .copied().collect();
        // Older software sends no drivable area, and lists what it sees.
        let Some(scan) = log.raster.index_at(time).filter(|&j| !near.is_empty() && time - log.raster.time(j) < 1.) else { return Some(packet) };
        self.pixels.resize(COUNT, 0);
        match unpack_channel(log, scan, ScanChannel::Area, &mut self.pixels) {
            Ok(true) => {}
            Err(RasterError::Pending) => return None,
            Ok(false) | Err(RasterError::Malformed) => return Some(packet),
        }
        let Some(taken) = pose_at(poses, log.raster.time(scan) - LAG).filter(|p| p.heading.is_finite()) else { return Some(packet) };
        packet.returns.extend(near.iter().map(|p| {
            let at = plane(&pose, DVec2::new(p.x.into(), p.y.into()));
            let road = pixel(local(&taken, at)).is_some_and(|[u, v]| self.pixels[v * WIDTH + u] < 120);
            Return { at, height: p.z, road, near: p.x.hypot(p.y) < NEAR, seen: 0., packet: i }
        }));
        let mut looks = 0.;
        for j in (0..=scan).rev().take_while(|&j| log.raster.time(j) > time - GONE) {
            match unpack_channel(log, j, ScanChannel::Pixels, &mut self.pixels) {
                Ok(true) => {}
                Err(RasterError::Pending) => return None,
                Ok(false) | Err(RasterError::Malformed) => continue,
            }
            let Some(taken) = pose_at(poses, log.raster.time(j) - LAG).filter(|p| p.heading.is_finite()) else { continue };
            looks += 1.;
            for r in &mut packet.returns { r.seen += f32::from(self.lit(local(&taken, r.at))); }
        }
        for r in &mut packet.returns { r.seen /= f32::max(looks, 1.); }
        Some(packet)
    }

    /// Whether the dense edge raster shows something at `p`.
    fn lit(&self, p: DVec2) -> bool {
        let Some([u, v]) = pixel(p) else { return false };
        let columns = u.saturating_sub(SPREAD)..(u + SPREAD + 1).min(WIDTH);
        (v.saturating_sub(SPREAD)..(v + SPREAD + 1).min(HEIGHT)).any(|v| self.pixels[v * WIDTH..][columns.clone()].iter().any(|&x| x >= LIT))
    }

    /// Groups the returns so far into things.
    fn find(&mut self) {
        self.things.clear();
        for group in groups(self.packets.iter().flat_map(|p| p.returns.iter().copied())) {
            if !stands(&group) { continue; }
            let near: Vec<_> = group.iter().filter(|r| r.near).copied().collect();
            let parts = if near.len() < RETURNS { vec![group] } else { groups(near) };
            for mut part in parts { divide(&mut part, 3, &mut self.things); }
        }
        let packets = &self.packets;
        self.things.retain(|t| !packets.iter().flat_map(|p| &p.users).any(|u| u.covers(t)));
    }
}

/// Returns next to each other, in the order they came.
fn groups(returns: impl IntoIterator<Item = Return>) -> Vec<Vec<Return>> {
    let mut cells: HashMap<[i32; 2], Vec<Return>> = HashMap::new();
    let mut order = vec![];
    for r in returns {
        let c = cell(r.at);
        cells.entry(c).or_insert_with(|| { order.push(c); vec![] }).push(r);
    }
    order.into_iter().filter_map(|first| {
        let mut group = cells.remove(&first)?;
        let mut open = vec![first];
        while let Some([x, y]) = open.pop() {
            for next in (y - 1..=y + 1).flat_map(|y| (x - 1..=x + 1).map(move |x| [x, y])) {
                if let Some(more) = cells.remove(&next) {
                    group.extend(more);
                    open.push(next);
                }
            }
        }
        Some(group)
    }).collect()
}

fn plane(pose: &PoseSample, p: DVec2) -> DVec2 {
    DVec2::new(pose.east, pose.north) + DVec2::from_angle(pose.heading).rotate(p)
}

/// Forward and left of `pose`.
fn local(pose: &PoseSample, p: DVec2) -> DVec2 {
    DVec2::from_angle(-pose.heading).rotate(p - DVec2::new(pose.east, pose.north))
}

/// The column and row of a raster that has `p` metres from the car.
fn pixel(p: DVec2) -> Option<[usize; 2]> {
    let (u, v) = (COL - SCALE * p.y, ROW - SCALE * p.x);
    ((0. ..WIDTH as f64).contains(&u) && (0. ..HEIGHT as f64).contains(&v)).then_some([u as usize, v as usize])
}

fn cell(p: DVec2) -> [i32; 2] {
    (p / CELL).floor().to_array().map(|v| v as i32)
}

/// Whether returns are off something that stays, on the road.
fn stands(found: &[Return]) -> bool {
    let n = found.len();
    let road = found.iter().filter(|r| r.road).count();
    let seen: f32 = found.iter().map(|r| r.seen).sum();
    let least = if found.iter().any(|r| r.packet != found[0].packet) { SEEN } else { SURE };
    n >= RETURNS && road as f64 >= ON_ROAD * n as f64 && seen >= least * n as f32
}

/// The boxes that a group of returns fills, halved at most `times` times.
fn divide(found: &mut [Return], times: usize, things: &mut Vec<Thing>) {
    let n = found.len();
    if n < RETURNS / 2 { return; }
    let mean = found.iter().map(|f| f.at).sum::<DVec2>() / n as f64;
    let [xx, yy, xy] = found.iter().fold([0.; 3], |[a, b, c], f| {
        let d = f.at - mean;
        [a + d.x * d.x, b + d.y * d.y, c + d.x * d.y]
    });
    let axis = DVec2::from_angle(0.5 * (2. * xy).atan2(xx - yy));
    // A few strays must not blow it up.
    let mut span = |of: &dyn Fn(&Return) -> f64| {
        found.sort_unstable_by(|a, b| of(a).total_cmp(&of(b)));
        [of(&found[n / 20]), of(&found[n - 1 - n / 20])]
    };
    let [c, d] = span(&|r| axis.perp_dot(r.at - mean));
    let [_, high] = span(&|r| r.height.into());
    let [a, b] = span(&|r| axis.dot(r.at - mean));
    if b - a > LONGEST { return; }
    let mut cells: Vec<_> = found.iter().map(|f| cell(f.at)).collect();
    cells.sort_unstable();
    cells.dedup();
    let area = (b - a + CELL) * (d - c + CELL);
    if times > 0 && (d - c > WIDEST || b - a > 3. * CELL && (cells.len() as f64) * CELL * CELL < FILLED * area) {
        // Sorted along the axis by now.
        let middle = found.partition_point(|f| axis.dot(f.at - mean) < (a + b) * 0.5);
        let (left, right) = found.split_at_mut(middle);
        divide(left, times - 1, things);
        divide(right, times - 1, things);
    } else if high as f32 >= HIGH && d - c < WIDEST {
        let size = [(b - a) as f32 + 0.1, (d - c) as f32 + 0.1, high as f32];
        things.push(Thing { centre: mean + axis * (a + b) * 0.5 + axis.perp() * (c + d) * 0.5, axis, size });
    }
}

#[cfg(test)]
mod tests;
