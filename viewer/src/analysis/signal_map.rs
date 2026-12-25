//! Signal heads locked to the ground.
//! Type 3 has no stable head IDs: heads are matched by position and height,
//! repeated coordinates count once, closer observations weigh more, and a
//! confirmed head stays ~2.5 s with its last colour after it leaves the
//! packet. On rewind, discard refinements from later observations.
use super::pose::{crosses_pose_gap, pose_at, relative, PoseSample, Relative, POSE_HALF_WINDOW};
use super::route::{route_index, Pose};
use crate::log::model::{Lists, Signal};

/// How long a confirmed head stays without a report, seconds.
const FORGET: f64 = 2.5;

/// A placed head in the playhead car's frame (x forward, y left, metres).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MountedLight {
    pub x: f64,
    pub y: f64,
    pub height: f64,
    /// 0 unknown (unlit), 1 red, 2 green, 3 amber.
    pub state: u8,
    /// Facing, radians in the car frame (Three rotation about Y).
    pub yaw: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Position {
    x: f64,
    y: f64,
    height: f64,
}

impl Position {
    fn of(s: &Signal) -> Self {
        Self { x: s.x as f64, y: s.y as f64, height: s.height as f64 }
    }
}

#[derive(Clone, Copy, Debug)]
struct Landmark {
    last: Position,
    time: f64,
    range: f64,
    count: u32,
    center: Position,
    weight: f64,
    cos: f64,
    sin: f64,
    state: u8,
}

impl Landmark {
    fn confirmed(&self) -> bool {
        self.count >= 3 && self.range < 30.0
    }

    // Share a fixed location across a sighting. Favour nearby observations and
    // stop refining a live mount once enough close measurements have arrived.
    fn observe(&mut self, p: Position, range: f64, time: f64, t: &Relative) {
        self.last = p;
        self.time = time;
        self.range = range;
        self.count += 1;
        if self.weight >= 18.0 {
            return;
        }
        let w = (10.0 / range.max(10.0)).powi(3);
        self.weight += w;
        let k = w / self.weight;
        self.center.x += (p.x - self.center.x) * k;
        self.center.y += (p.y - self.center.y) * k;
        self.center.height += (p.height - self.center.height) * k;
        self.cos += w * t.c;
        self.sin += w * t.s;
    }
}

struct Frame {
    origin: PoseSample,
    /// Indices into `SignalMap::mounts`; the first N match the packet's heads.
    mounts: Vec<u32>,
    // Each mount's latest colour as of this packet, for heads it no longer lists.
    states: Vec<u8>,
}

struct Rewind {
    start: usize,
    origin: Option<PoseSample>,
    last_pose: Option<usize>,
    mounts: Vec<u32>,
    saved: Vec<Landmark>,
    arena: usize,
}

// Transform UISV forward/left coordinates through the same SE(2) transform
// used to place the terrain and paint at the playhead.
fn project(p: Position, t: &Relative) -> Position {
    Position { x: p.x * t.c - p.y * t.s - t.dz, y: p.x * t.s + p.y * t.c - t.dx, height: p.height }
}

/// Incremental head map over a growing log. Call [`SignalMap::place`] each
/// frame; it processes new packets and revisits the stream's tail when more
/// poses arrive. Call [`SignalMap::reset`] when switching recordings (a
/// shorter stream or path resets on its own).
#[derive(Default)]
pub struct SignalMap {
    mounts: Vec<Landmark>,
    frames: Vec<(usize, Frame)>,
    active: Vec<u32>,
    origin: Option<PoseSample>,
    rewind: Option<Rewind>,
    pose_count: usize,
    packet_count: usize,
    cursor: usize,
    last_pose: Option<usize>,
}

impl SignalMap {
    /// Only the latest fresh type 3 packet. An empty packet immediately
    /// clears the lamps, even when a head had a confirmed map position.
    pub fn observed(packets: &Lists<Signal>, time: f64) -> Vec<MountedLight> {
        let Some(i) = packets.sample(time) else { return vec![] };
        packets.items(i).iter().map(|l| MountedLight {
            x: l.x as f64,
            y: l.y as f64,
            height: l.height as f64,
            state: l.state,
            yaw: 0.0,
        }).collect()
    }

    pub fn new() -> Self {
        Self::default()
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }

    fn frame(&self, i: usize) -> Option<&Frame> {
        self.frames.binary_search_by_key(&i, |f| f.0).ok().map(|k| &self.frames[k].1)
    }

    // Type 3 doesn't give us a stable head ID. Match spatially, without
    // assuming packet order or using colour as identity. Depth is noisier
    // than bearing.
    fn associate(&self, points: &[Position], readings: &[Signal], t: &Relative, repeated: &[Option<u32>]) -> Vec<Option<u32>> {
        let mut used: Vec<u32> = repeated.iter().flatten().copied().collect();
        let mut candidates: Vec<(u32, usize, f64)> = vec![];
        for (index, p) in points.iter().enumerate() {
            if repeated.get(index).copied().flatten().is_some() {
                continue;
            }
            let (x, y) = (readings[index].x as f64, readings[index].y as f64);
            let range = x.hypot(y).max(1.0);
            let forward = (x * t.c - y * t.s) / range;
            let left = (x * t.s + y * t.c) / range;
            for &m in &self.active {
                if used.contains(&m) {
                    continue;
                }
                let mount = &self.mounts[m as usize];
                let (dx, dy) = (p.x - mount.last.x, p.y - mount.last.y);
                let along = dx * forward + dy * left;
                let across = dy * forward - dx * left;
                let dh = p.height - mount.last.height;
                if dh.abs() > 1.0 || along.abs() > 1.8 + range * 0.12 || across.abs() > 1.25 + 0.01 * range {
                    continue;
                }
                candidates.push((m, index, along * along * 0.2 + across * across + dh * dh));
            }
        }
        candidates.sort_by(|a, b| a.2.total_cmp(&b.2));
        let mut matches = vec![None; points.len()];
        for (m, index, _) in candidates {
            if used.contains(&m) || matches[index].is_some() {
                continue;
            }
            matches[index] = Some(m);
            used.push(m);
        }
        matches
    }

    // The MCU repeats coordinates for several pose ticks, sometimes changing
    // order or colour in between. Only the first timestamp locates a reading.
    fn repeats(lights: &[Signal], prior: &[Signal], previous: &Frame) -> Vec<Option<u32>> {
        let mut used = vec![false; prior.len()];
        lights
            .iter()
            .map(|p| {
                let i = prior
                    .iter()
                    .enumerate()
                    .position(|(i, a)| !used[i] && a.x == p.x && a.y == p.y && a.height == p.height)?;
                used[i] = true;
                previous.mounts.get(i).copied()
            })
            .collect()
    }

    fn undo(&mut self, r: Rewind) {
        while self.cursor > r.start {
            self.cursor -= 1;
            if self.frames.last().is_some_and(|f| f.0 == self.cursor) {
                self.frames.pop();
            }
        }
        // Older frames reference these same mounts.
        for (&m, saved) in r.mounts.iter().zip(&r.saved) {
            self.mounts[m as usize] = *saved;
        }
        // Mounts created since are referenced only by the dropped frames.
        self.mounts.truncate(r.arena);
        self.active = r.mounts;
        self.origin = r.origin;
        self.last_pose = r.last_pose;
    }

    /// Heads at `time`, in the frame of `pose` (the playhead pose from
    /// [`pose_at`]). Without a usable pose the current packet is returned in
    /// car coordinates with yaw 0.
    pub fn place<P: Pose>(&mut self, packets: &Lists<Signal>, path: &[P], time: f64, pose: Option<&PoseSample>) -> Vec<MountedLight> {
        let count = packets.index_at(time).map_or(0, |i| i + 1);
        if packets.len() < self.packet_count || count < self.cursor || path.len() < self.pose_count {
            self.reset();
        } else if path.len() != self.pose_count {
            if let Some(r) = self.rewind.take() {
                self.undo(r);
            }
        }
        // After a seek only the packets since the last break matter.
        if count > self.cursor + 128 {
            let start = Self::start(packets, count);
            if start > self.cursor {
                self.reset();
                self.cursor = start;
            }
        }
        self.packet_count = packets.len();
        self.pose_count = path.len();
        while self.cursor < count {
            self.step(packets, path);
            self.cursor += 1;
        }
        self.lookup(packets, path, time, pose)
    }

    /// The first packet with a head since all earlier ones were forgotten,
    /// for the packets before `end`.
    fn start(packets: &Lists<Signal>, end: usize) -> usize {
        let (mut start, mut seen) = (end, packets.time(end - 1));
        for i in (0..end).rev() {
            if seen - packets.time(i) >= FORGET { break; }
            if !packets.items(i).is_empty() { (start, seen) = (i, packets.time(i)); }
        }
        start
    }

    fn step<P: Pose>(&mut self, packets: &Lists<Signal>, path: &[P]) {
        let cursor = self.cursor;
        let (stamp, lights) = (packets.time(cursor), packets.items(cursor));
        if lights.is_empty() && self.active.is_empty() {
            return;
        }
        let index = route_index(path, stamp);
        let at = pose_at(path, stamp);
        // A partially loaded drive lacks the right half of the pose filter at
        // its leading edge. Reprocess just that tail when more poses arrive.
        if self.rewind.is_none() && at.is_some() && stamp + POSE_HALF_WINDOW > path[self.pose_count - 1].time() {
            self.rewind = Some(Rewind {
                start: cursor,
                origin: self.origin,
                last_pose: self.last_pose,
                mounts: self.active.clone(),
                saved: self.active.iter().map(|&m| self.mounts[m as usize]).collect(),
                arena: self.mounts.len(),
            });
        }
        // Bound pairwise matching on malformed or unusually dense packets.
        let Some(at) = at.filter(|_| lights.len() <= 64) else {
            self.active.clear();
            return;
        };
        if self.active.len() > 128
            || (cursor > 0 && stamp - packets.time(cursor - 1) >= 0.5)
            || crosses_pose_gap(path, self.last_pose, index)
        {
            self.active.clear();
        }
        self.last_pose = index;
        let mounts = &self.mounts;
        self.active.retain(|&m| {
            let m = &mounts[m as usize];
            stamp - m.time < if m.confirmed() { FORGET } else { 0.5 }
        });
        if self.origin.is_none() || self.active.is_empty() {
            self.origin = Some(at);
        }
        let origin = self.origin.unwrap();
        let repeated = match (!self.active.is_empty()).then(|| self.frame(cursor.wrapping_sub(1))).flatten() {
            Some(previous) => Self::repeats(lights, packets.items(cursor - 1), previous),
            None => vec![],
        };
        let t = relative(Some(&at), Some(&origin));
        let points: Vec<Position> = lights.iter().map(|l| project(Position::of(l), &t)).collect();
        let matches = self.associate(&points, lights, &t, &repeated);
        let mut frame_mounts: Vec<u32> = Vec::with_capacity(points.len());
        for (i, &p) in points.iter().enumerate() {
            let light = &lights[i];
            if let Some(repeat) = repeated.get(i).copied().flatten() {
                let m = &mut self.mounts[repeat as usize];
                m.time = stamp;
                m.state = light.state;
                frame_mounts.push(repeat);
                continue;
            }
            let m = match matches[i] {
                Some(m) => m,
                None => {
                    self.mounts.push(Landmark {
                        last: p,
                        center: p,
                        count: 0,
                        range: 0.0,
                        time: stamp,
                        weight: 0.0,
                        cos: 0.0,
                        sin: 0.0,
                        state: 0,
                    });
                    let m = (self.mounts.len() - 1) as u32;
                    self.active.push(m);
                    m
                }
            };
            let mount = &mut self.mounts[m as usize];
            mount.observe(p, (light.x as f64).hypot(light.y as f64), stamp, &t);
            mount.state = light.state;
            frame_mounts.push(m);
        }
        // Keep nearby hardware briefly as it leaves view. The first N entries
        // always correspond to this packet. Extra mounts keep the colour of
        // their last reading, so a head passed at close range never turns
        // into a dark board.
        for &m in &self.active {
            let mount = &self.mounts[m as usize];
            if mount.time < stamp && mount.confirmed() {
                frame_mounts.push(m);
            }
        }
        if !frame_mounts.is_empty() {
            let states = frame_mounts.iter().map(|&m| self.mounts[m as usize].state).collect();
            self.frames.push((cursor, Frame { origin, mounts: frame_mounts, states }));
        }
    }

    fn lookup<P: Pose>(&self, packets: &Lists<Signal>, path: &[P], time: f64, pose: Option<&PoseSample>) -> Vec<MountedLight> {
        let Some(i) = packets.index_at(time) else { return vec![] };
        let (stamp, value) = (packets.time(i), packets.items(i));
        if time - stamp >= 0.5 {
            return vec![];
        }
        if crosses_pose_gap(path, route_index(path, stamp), route_index(path, time)) {
            return vec![];
        }
        let (Some(frame), Some(pose)) = (self.frame(i), pose) else { return Self::observed(packets, time) };
        let t = relative(Some(&frame.origin), Some(pose));
        let yaw = t.s.atan2(t.c);
        let mut lights: Vec<MountedLight> = vec![];
        for (j, &m) in frame.mounts.iter().enumerate() {
            let mount = &self.mounts[m as usize];
            let p = project(mount.center, &t);
            let reading = value.get(j);
            // Two sightings can converge after a dropout. Never add an unlit
            // duplicate over a real reading or another retained fixture.
            if reading.is_none()
                && lights.iter().any(|o| (o.height - p.height).abs() < 0.8 && (o.x - p.x).hypot(o.y - p.y) < 1.25)
            {
                continue;
            }
            lights.push(MountedLight {
                x: p.x,
                y: p.y,
                height: p.height,
                yaw: yaw + mount.sin.atan2(mount.cos),
                state: reading.map_or(frame.states[j], |r| r.state),
            });
        }
        lights
    }
}

#[cfg(test)]
mod tests {
    use super::super::route::{add_pose, LocalPose};
    use super::*;

    fn light(x: f32, y: f32, state: u8, height: f32) -> Signal {
        Signal { x, y, height, state }
    }
    fn l(x: f32) -> Signal {
        light(x, 2.0, 1, 3.0)
    }
    fn packets(list: &[(f64, Vec<Signal>)]) -> Lists<Signal> {
        let mut s = Lists::default();
        for (t, v) in list {
            for &x in v {
                s.stage(x).unwrap();
            }
            s.commit(*t, ());
        }
        s
    }
    fn pose(path: &mut Vec<LocalPose>, t: f64, x: f32, y: f32, h: f32) {
        add_pose(path, t, 0, x, y, h);
    }
    fn at(map: &mut SignalMap, p: &Lists<Signal>, path: &[LocalPose], t: f64) -> Vec<MountedLight> {
        let path = crate::analysis::pose::through(path, t);
        map.place(p, path, t, pose_at(path, t).as_ref())
    }
    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 5e-3
    }

    #[test]
    fn locks_the_same_heads_to_the_ground_between_packets_and_around_a_corner() {
        let mut path = vec![];
        pose(&mut path, 0.0, 0.0, 0.0, 0.0);
        pose(&mut path, 0.1, 1.0, 0.0, 0.0);
        pose(&mut path, 0.2, 1.0, 1.0, std::f32::consts::FRAC_PI_2);
        let p = packets(&[
            (0.0, vec![l(10.0), light(10.0, -3.0, 2, 6.0)]),
            // Same coordinates, different order and state one metre later.
            (0.1, vec![light(10.0, -3.0, 3, 6.0), light(10.0, 2.0, 2, 3.0)]),
            (0.2, vec![light(1.0, -9.0, 2, 3.0), light(-4.0, -9.0, 1, 6.0)]),
        ]);
        let mut m = SignalMap::new();
        let turn = at(&mut m, &p, &path, 0.2);
        let start = at(&mut m, &p, &path, 0.0);
        assert!(close(start[0].x, 10.0));
        assert_eq!(start.iter().map(|o| o.state).collect::<Vec<_>>(), [1, 2]);
        assert!(close(at(&mut m, &p, &path, 0.05)[0].x, 10.0));
        assert_eq!(at(&mut m, &p, &path, 0.1).iter().map(|o| o.state).collect::<Vec<_>>(), [3, 2]);
        // At the second packet the turn hasn't been observed yet.
        let q = pose_at(&path[..2], 0.1).unwrap();
        let head = at(&mut m, &p, &path, 0.1)[1];
        assert!(close(q.east + head.x * q.heading.cos() - head.y * q.heading.sin(), 10.0));
        assert!(close(q.north + head.x * q.heading.sin() + head.y * q.heading.cos(), 2.0));
        assert!(close(turn[0].x, 1.0) && close(turn[0].y, -9.0));
        assert_eq!(start[0].yaw, 0.0);
        assert!(turn[0].yaw < 0.0);
        assert!(close(turn[1].x, -4.0));
        assert_eq!(at(&mut m, &p, &path, 0.2), turn);
    }

    #[test]
    fn averages_noisy_ranges_at_a_stop_and_keeps_close_heads_and_colours() {
        let mut path = vec![];
        pose(&mut path, 0.0, 0.0, 0.0, 0.0);
        pose(&mut path, 0.2, 0.0, 0.0, 0.0);
        let p = packets(&[
            (0.0, vec![l(9.0), light(9.0, 2.8, 1, 3.0)]),
            (0.2, vec![light(8.0, 2.8, 3, 3.0), light(8.0, 2.0, 2, 3.0)]),
        ]);
        let mut m = SignalMap::new();
        let heads = at(&mut m, &p, &path, 0.2);
        let (left, right) = (heads[0], heads[1]);
        assert_eq!(right.state, 2);
        assert!(close(right.x, 8.5) && close(right.y, 2.0));
        assert_eq!(left.state, 3);
        assert!(close(left.x, 8.5) && close(left.y, 2.8));
        assert_eq!(at(&mut m, &p, &path, 0.0)[0], MountedLight { x: 9.0, state: 1, ..right });
    }

    #[test]
    fn observed_lights_do_not_survive_an_empty_packet_or_gap() {
        let p = packets(&[(0., vec![l(8.)]), (0.1, vec![l(7.)]), (0.2, vec![l(6.)]), (0.3, vec![]), (0.4, vec![l(4.)])]);
        assert_eq!(SignalMap::observed(&p, 0.25)[0].x, 6.);
        assert!(SignalMap::observed(&p, 0.3).is_empty());
        assert!(SignalMap::observed(&p, 0.9).is_empty());
    }

    #[test]
    fn retains_confirmed_nearby_hardware_with_its_last_colour_and_expires_it() {
        let mut list: Vec<(f64, Vec<Signal>)> = vec![];
        let mut path = vec![];
        let mut m = SignalMap::new();
        for i in 0..=16 {
            let time = i as f64 / 5.0;
            pose(&mut path, time, 0.0, 0.0, 0.0);
            let f = i as f32 / 10.0;
            list.push((time, if i < 3 { vec![light(10.0 + f, 2.0, 2, 3.0), l(45.0 + f), light(7.0, -3.0, 1, 3.0)] } else { vec![] }));
            let p = packets(&list);
            let heads = at(&mut m, &p, &path, time);
            if i <= 2 {
                assert_eq!(heads.len(), 3);
            } else if i < 15 {
                assert_eq!(heads.len(), 1, "{i}");
                // The last reading (i = 2) stays lit. Later packets never leak back.
                assert_eq!(heads[0].state, 2);
            } else {
                assert!(heads.is_empty());
            }
        }
        let p = packets(&list);
        assert_eq!(at(&mut m, &p, &path, 0.6), at(&mut SignalMap::new(), &p, &path, 0.6));
        assert_eq!(at(&mut m, &p, &path, 0.2)[0].state, 2);
    }

    #[test]
    fn starts_fresh_after_a_pose_reset_a_silent_stream_or_switching_drives() {
        let mut path = vec![];
        // Frame 0 → 3 skips IDs: a pose reset.
        for (t, frame) in [(0.0, 0), (0.1, 3), (0.2, 3), (0.6, 3), (0.8, 3)] {
            add_pose(&mut path, t, frame, 0.0, 0.0, 0.0);
        }
        let p = packets(&[(0.0, vec![l(10.0)]), (0.2, vec![l(11.0)]), (0.8, vec![l(12.0)])]);
        let mut m = SignalMap::new();
        assert_eq!(at(&mut m, &p, &path, 0.0)[0].x, 10.0);
        assert!(at(&mut m, &p, &path, 0.1).is_empty());
        assert_eq!(at(&mut m, &p, &path, 0.2)[0].x, 11.0);
        assert!(at(&mut m, &p, &path, 0.72).is_empty());
        assert_eq!(at(&mut m, &p, &path, 0.8)[0].x, 12.0);
        let mut fresh = SignalMap::new();
        let first = PoseSample::of(&path[0]);
        fresh.place(&p, &path, 0.0, Some(&first));
        let other = packets(&[(0.0, vec![l(24.0)])]);
        assert_eq!(fresh.place(&other, &path, 0.0, Some(&first))[0].x, 24.0);
    }

    #[test]
    fn a_seek_shows_what_playing_there_would() {
        // A light every 30 m, out of view for the last 3 s before it.
        let (mut path, mut list) = (vec![], vec![]);
        for i in 0..900 {
            let time = f64::from(i) * 0.02;
            let x = 5. * time as f32;
            pose(&mut path, time, x, 0.0, 0.0);
            let ahead = 30. - x % 30.;
            list.push((time, if ahead > 15. { vec![l(ahead + (i % 7) as f32 * 0.1)] } else { vec![] }));
        }
        let p = packets(&list);
        let mut seek = SignalMap::new();
        for time in [17.0, 14.9, 9.5, 14.0, 8.0, 3.0] {
            let mut played = SignalMap::new();
            for i in 0..(time * 50.) as i32 { at(&mut played, &p, &path, f64::from(i) * 0.02); }
            let shown = at(&mut seek, &p, &path, time);
            assert!(!shown.is_empty() && seek.frames.len() < 320, "{time}");
            assert_eq!(shown, at(&mut played, &p, &path, time), "{time}");
        }
    }

    #[test]
    fn uses_fresh_raw_readings_without_a_pose() {
        let p = packets(&[(0.0, vec![l(4.0)])]);
        let path: Vec<LocalPose> = vec![];
        let mut m = SignalMap::new();
        assert_eq!(at(&mut m, &p, &path, 0.1), [MountedLight { x: 4.0, y: 2.0, height: 3.0, state: 1, yaw: 0.0 }]);
        assert!(at(&mut m, &p, &path, 0.5).is_empty());
    }

    #[test]
    fn later_poses_cannot_revise_a_past_frame() {
        let mut path = vec![];
        pose(&mut path, 0.0, 0.0, 0.0, 0.0);
        pose(&mut path, 0.1, 1.0, 0.0, 0.0);
        let p = packets(&[(0.0, vec![l(10.0)]), (0.1, vec![l(9.0)])]);
        let mut m = SignalMap::new();
        let before = at(&mut m, &p, &path, 0.0);
        pose(&mut path, 0.2, 1.0, 0.0, 0.0);
        let mut complete = SignalMap::new();
        assert_eq!(before, at(&mut complete, &p, &path, 0.0));
        assert_eq!(at(&mut m, &p, &path, 0.0), at(&mut complete, &p, &path, 0.0));
        assert_eq!(at(&mut m, &p, &path, 0.1), at(&mut complete, &p, &path, 0.1));
    }

    #[test]
    fn does_not_retain_an_unlit_duplicate_over_a_fresh_reading() {
        let mut path = vec![];
        let mut list = vec![];
        for i in 0..4 {
            let time = i as f64 * 0.1;
            pose(&mut path, time, 0.0, 0.0, 0.0);
            let x = 10.0 + i as f32 * 0.1;
            list.push((time, if i < 3 { vec![l(x), light(x, 2.5, 1, 3.0)] } else { vec![light(x, 2.5, 2, 3.0)] }));
        }
        let p = packets(&list);
        let mut m = SignalMap::new();
        assert_eq!(at(&mut m, &p, &path, 0.2).len(), 2);
        let last = at(&mut m, &p, &path, 0.31);
        assert_eq!(last.len(), 1);
        assert_eq!((last[0].state, last[0].y), (2, 2.5));
    }
}
