//! Road snap (docs/scenery.md § Road snap): GPS registration is a
//! few metres off, so the aerial photo's road sits beside the perceived
//! lanes. [`photo::estimate`] finds the lateral offset and small yaw that put the
//! photo's lane markings on our lane edges; [`Snap`] smooths the result
//! and holds it. `Scenery::geo` applies it (with the manual [`Nudge`]),
//! so imagery and buildings move together.
//!
//! Along-track offsets stay unobservable from parallel stripes (the same
//! limit as `analysis::world`): the snap leaves them to the nudge.
use crate::analysis::terrain::smoothstep;

pub mod photo;

/// Correction bounds, metres and radians (3°).
pub const MAX_LATERAL: f64 = 8.0;
pub const MAX_YAW: f64 = 0.052_36;

/// The correction that puts the photo's road on the lanes: apply as
/// `GeoFrame::corrected(right, 0, yaw)` on top of what was sampled.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Estimate {
    pub right: f64,
    pub yaw: f64,
    /// 0..1: how many bins agreed and how clearly.
    pub confidence: f64,
}

impl Estimate {
    /// A first street match on leaving a space still has some of the
    /// uncertainty of the parking lanes. Restore full weight as they settle.
    pub fn leaving(mut self, parking: f32) -> Self {
        self.confidence *= 1. - f64::from(parking.min(0.5));
        self
    }
}

/// A manual offset on top of the snap (Layers → Aerial imagery): metres
/// right and ahead, radians counterclockwise.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Nudge {
    pub right: f64,
    pub forward: f64,
    pub yaw: f64,
}

/// Manual bounds: GPS is rarely further off than this.
const NUDGE_SHIFT: f64 = 15.0;
const NUDGE_TURN: f64 = 0.087_27; // 5°

impl Nudge {
    pub fn bounded(self) -> Nudge {
        Nudge {
            right: self.right.clamp(-NUDGE_SHIFT, NUDGE_SHIFT),
            forward: self.forward.clamp(-NUDGE_SHIFT, NUDGE_SHIFT),
            yaw: self.yaw.clamp(-NUDGE_TURN, NUDGE_TURN),
        }
    }

    /// From its stored form, `right,forward,yaw`.
    pub fn parse(s: &str) -> Option<Nudge> {
        let v: Vec<f64> = s.split(',').map(|p| p.trim().parse::<f64>().ok().filter(|v| v.is_finite())).collect::<Option<_>>()?;
        let [right, forward, yaw] = v[..] else { return None };
        Some(Nudge { right, forward, yaw }.bounded())
    }
}

impl std::fmt::Display for Nudge {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{},{},{}", self.right, self.forward, self.yaw)
    }
}

/// Seconds for the snap to settle onto a new estimate (wall clock: a
/// paused frame settles too).
const SETTLE: f64 = 0.38;
/// Replay seconds to ease out what a new tile changed in a solved drive.
const REFINE: f64 = 4.;
/// Below this speed (m/s), spend the correction in proportion to
/// distance driven. A newly identified street must not slide past a
/// stopped car or travel sideways faster than a parking manoeuvre.
const FOLLOW_SPEED: f64 = 4.;
/// Without estimates the confidence fades over this many seconds and the
/// held correction over [`HOLD`].
const FADE: f64 = 5.0;
const HOLD: f64 = 30.0;
/// Metres and radians nobody sees. An exponential never quite arrives, and
/// a paused page would redraw for minutes.
const ARRIVED: f64 = 1e-6;
/// Nothing measures along the road: that part of the correction expires.
const DRIFT: f64 = 60.0;
/// Sooner while GPS recovers, since its error has changed by then.
const SETTLING: f64 = 10.;
/// A street this far off may be another lane, metres. Once it is not, twice
/// the pace brings the map back.
const LANE: f64 = 1.5;
/// A replay jump larger than this (seek, pose gap) starts over.
const JUMP: f64 = 2.0;
/// Cached tiles align within a few frames of a seek. Never leave the scene
/// empty for longer: the GPS fit is within a few metres.
const PREPARE_MS: f64 = 300.;
/// Bound cold waits even when an offline provider never replies.
const MAP_MS: f64 = 1800.;
/// A cold map can require a provider session and several tile requests.
const ACQUIRE_MS: f64 = 8000.;

/// The smoothed correction. Steps from data up to the frame: after a seek
/// it starts from none and settles within seconds.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Snap {
    pub right: f64,
    /// What is left of a correction found before a turn.
    pub forward: f64,
    pub yaw: f64,
    pub confidence: f64,
    /// 0..1: the photo recently showed lane markings along our lanes (any
    /// estimate, agreeing or not), fading like `confidence` without.
    pub seen: f64,
    /// A whole-drive solution lies underneath, so nothing here has to
    /// outlast the street that measured it.
    pub solved: bool,
    /// The receiver got lost in a garage and its error still shrinks.
    pub settling: bool,
    /// Replay time and wall clock (ms) of the last step.
    at: Option<(f64, f64)>,
    /// The car's heading that `right` and `forward` refer to.
    heading: Option<f64>,
    /// Distance at the current pose and at the last alignment step.
    metres: Option<f64>,
    applied: Option<f64>,
    /// The last estimate's absolute target: the next must agree.
    tracking: Tracking,
    motion: Motion,
    pub(super) waiting_for_map: bool,
}

/// After a paused seek, give cached tiles a short chance to align before
/// presenting the destination. A later first fix glides the map into place.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
enum Motion {
    #[default]
    Acquiring,
    Preparing(f64),
    /// Drawn by GPS, first fix pending or easing in, since this wall clock.
    Gliding(f64),
    Following,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Clock {
    Wall,
    Replay,
}

/// Consecutive estimates agree within this (metres, radians).
const AGREE: (f64, f64) = (0.75, 0.01);
/// Agreeing estimates in a row (~250 ms apart) to lock on, and to move an
/// existing lock elsewhere: neighbouring looks share most of the photo,
/// so one repeat proves little, and a lock is worth defending.
const LOCK: u32 = 4;
const SWITCH: u32 = 12;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
enum Tracking {
    /// No estimate last look; remembers the lock it interrupted, which an
    /// agreeing estimate resumes at once.
    #[default]
    Gap,
    Held(Estimate),
    Candidate(Estimate, u32),
    /// The target and a challenger with its run of agreeing estimates.
    Locked(Estimate, Option<(Estimate, u32)>),
}

fn agrees(a: Estimate, b: Estimate) -> bool {
    (a.right - b.right).abs() < AGREE.0 && (a.yaw - b.yaw).abs() < AGREE.1
}

/// `run` extended by `e`, or restarted at `e`.
fn extend(run: Option<(Estimate, u32)>, e: Estimate) -> (Estimate, u32) {
    match run {
        Some((p, n)) if agrees(e, p) => (e, n + 1),
        _ => (e, 1),
    }
}

impl Tracking {
    /// The lateral share of a ground offset changes as the car turns.
    fn shift(&mut self, right: f64) {
        match self {
            Tracking::Gap => {}
            Tracking::Held(e) | Tracking::Candidate(e, _) | Tracking::Locked(e, None) => e.right += right,
            Tracking::Locked(e, Some((next, _))) => {
                e.right += right;
                next.right += right;
            }
        }
    }

    /// A street far from the last. It was matched over 20 m and more, so a
    /// few in a row are proof enough.
    fn moved(self, e: Estimate) -> Tracking {
        match self.next(Some(e)) {
            Tracking::Locked(_, Some((e, LOCK..))) => Tracking::Locked(e, None),
            next => next,
        }
    }

    fn next(self, found: Option<Estimate>) -> Tracking {
        let Some(e) = found else {
            return match self {
                Tracking::Locked(t, _) | Tracking::Held(t) => Tracking::Held(t),
                _ => Tracking::Gap,
            };
        };
        match self {
            Tracking::Locked(t, _) | Tracking::Held(t) if agrees(e, t) => Tracking::Locked(e, None),
            Tracking::Locked(t, run) => {
                let run = extend(run, e);
                if run.1 >= SWITCH { Tracking::Locked(run.0, None) } else { Tracking::Locked(t, Some(run)) }
            }
            Tracking::Candidate(p, n) => {
                let run = extend(Some((p, n)), e);
                if run.1 >= LOCK { Tracking::Locked(run.0, None) } else { Tracking::Candidate(run.0, run.1) }
            }
            Tracking::Gap | Tracking::Held(_) => Tracking::Candidate(e, 1),
        }
    }
}

pub enum Observation {
    Between,
    Sample(Option<Estimate>),
    Street(Estimate),
}

impl Observation {
    /// A centreline supported on both sides of the car owns registration,
    /// even when the nearby photo has a slightly different offset.
    pub fn measured(paint: Option<Estimate>, street: Option<Estimate>) -> Self {
        street.map_or(Self::Sample(paint), Self::Street)
    }
}

impl Snap {
    /// Matching runs after the other layers have placed geometry. On a
    /// paused seek, draw the recorded road immediately and add geographic
    /// layers together, registered if the tiles are cached.
    pub fn begin_replay(&mut self, time: f64, now: f64, align: bool) {
        if self.at.is_none_or(|(t, _)| (time - t).abs() > JUMP) {
            *self = Self {
                at: Some((time, now)),
                heading: self.heading,
                solved: self.solved,
                motion: if align { Motion::Preparing(now) } else { Motion::Following },
                ..Self::default()
            };
        }
        if let Motion::Preparing(start) | Motion::Gliding(start) = self.motion {
            if !align || self.at.is_some_and(|(t, _)| time != t) || now - start >= ACQUIRE_MS {
                self.motion = Motion::Following;
            } else if now - start >= if self.waiting_for_map { MAP_MS } else { PREPARE_MS } {
                self.motion = Motion::Gliding(start);
            }
        }
    }

    pub fn preparing(&self) -> bool {
        matches!(self.motion, Motion::Preparing(_))
    }

    /// A paused view still wants its first fix. Keep checking for it.
    pub fn acquiring(&self) -> bool {
        matches!(self.motion, Motion::Preparing(_) | Motion::Gliding(_))
    }

    pub(super) fn advance(&mut self, heading: f64, metres: f64) {
        self.metres = Some(metres);
        self.turn(heading);
    }

    /// Takes a correction whole, while nothing shows.
    pub(super) fn place(&mut self, time: f64, e: Estimate) {
        *self = Snap {
            right: e.right, yaw: e.yaw, confidence: e.confidence, seen: 1.,
            at: Some((time, self.at.map_or(0., |(_, now)| now))), heading: self.heading, metres: self.metres, applied: self.metres,
            tracking: Tracking::Locked(e, None), motion: Motion::Following, ..Snap::default()
        };
    }

    /// GPS is off by about the same metres on the ground through a turn.
    /// Keep the correction there instead of swinging the map with the car.
    pub fn turn(&mut self, heading: f64) {
        let Some(before) = self.heading.replace(heading) else { return };
        let (s, c) = (heading - before).sin_cos();
        let right = self.right * c + self.forward * s;
        self.forward = self.forward * c - self.right * s;
        self.tracking.shift(right - self.right);
        self.right = right;
    }

    /// The registration underneath moved: keep the map where it is drawn.
    pub fn rebase(&mut self, right: f64, forward: f64, yaw: f64) {
        let (s, c) = self.yaw.sin_cos();
        // Scene axes, −z ahead (`GeoFrame::corrected`).
        let (x, z) = (c * right - s * forward, -s * right - c * forward);
        self.right += x;
        self.forward -= z;
        self.yaw += yaw;
    }

    /// Sample the uncorrected photo at low frequency. Ease toward the
    /// absolute target on every render, including between samples.
    pub fn step(&mut self, time: f64, now: f64, quality: f32, sample: Observation, clock: Clock) {
        let fresh = self.at.is_none_or(|(t, _)| (time - t).abs() > JUMP) || quality < 0.3 || !time.is_finite();
        if fresh {
            *self = Snap { at: Some((time, now)), heading: self.heading, metres: self.metres, solved: self.solved, ..Snap::default() };
            if quality < 0.3 {
                return;
            }
        }
        let dt = self.at.map_or(0.0, |(_, w)| ((now - w) / 1000.0).clamp(0.0, 0.5));
        let elapsed = match clock {
            Clock::Wall => dt,
            Clock::Replay => self.at.map_or(0., |(t, _)| (time - t).abs().min(0.5)),
        };
        // A tile that comes late in a paused replay moves the solution too.
        // Replay time stands still, so the map would keep the old place.
        let paused = self.solved && elapsed == 0. && clock == Clock::Replay;
        // A late tile can supply the first fix mid-turn. Once the
        // playhead has advanced, even that fix must ease in.
        if elapsed > 0. {
            self.motion = Motion::Following;
        }
        let distance = self.metres.zip(self.applied).map(|(now, then)| (now - then).max(0.));
        self.applied = self.metres;
        let travel = match (clock, self.solved, distance) {
            (Clock::Replay, false, Some(d)) => elapsed.min(d / FOLLOW_SPEED),
            _ => elapsed,
        };
        self.at = Some((time, now));
        self.tracking = match sample {
            Observation::Between => self.tracking,
            Observation::Sample(found) => self.tracking.next(found),
            // The street already has independent support over 20–40 m.
            // Follow gradual changes through a bend. Defend a lock
            // against abrupt shifts to another lane as for photo fixes.
            Observation::Street(e) => match self.tracking {
                Tracking::Locked(t, _) | Tracking::Held(t) if (t.right - e.right).abs() > LANE => self.tracking.moved(e),
                _ => Tracking::Locked(e, None),
            },
        };
        if matches!(self.tracking, Tracking::Gap | Tracking::Held(_)) {
            self.seen *= (-dt / FADE).exp();
        } else {
            self.seen = 1.0;
        }
        match self.tracking {
            Tracking::Locked(e, _) => {
                let k = 1.0 - (-dt / SETTLE).exp();
                self.confidence += (e.confidence - self.confidence) * k;
                let ease = if self.solved { REFINE } else { 1.2 };
                let approach = |delta: f64, speed: f64| match (clock, self.motion) {
                    _ if delta.abs() < ARRIVED => delta,
                    (Clock::Wall, _) => delta * k,
                    _ if paused => delta * if matches!(self.motion, Motion::Acquiring | Motion::Preparing(_)) { 1. } else { k },
                    (Clock::Replay, Motion::Acquiring | Motion::Preparing(_)) => delta,
                    (Clock::Replay, Motion::Gliding(_)) => delta * k,
                    (Clock::Replay, Motion::Following) => {
                        // A normal street fit carries weight 0.75.
                        let limit = speed * travel * (e.confidence / 0.75).min(1.);
                        (delta * (1. - (-elapsed / ease).exp())).clamp(-limit, limit)
                    }
                };
                self.right = (self.right + approach(e.right - self.right, 0.7 * (1. + smoothstep((e.right - self.right).abs(), LANE, 4.)))).clamp(-MAX_LATERAL, MAX_LATERAL);
                if self.solved {
                    self.forward += approach(-self.forward, 0.7);
                } else {
                    self.forward *= (-travel / if self.settling { SETTLING } else { DRIFT }).exp();
                }
                self.yaw = (self.yaw + approach(e.yaw - self.yaw, 0.009)).clamp(-MAX_YAW, MAX_YAW);
                let arrived = (e.right - self.right).abs() < 0.03 && (e.yaw - self.yaw).abs() < 5e-4;
                if (arrived || !matches!(self.motion, Motion::Gliding(_))) && !(self.preparing() && self.waiting_for_map) {
                    self.motion = Motion::Following;
                }
            }
            Tracking::Gap | Tracking::Held(_) | Tracking::Candidate(..) => {
                self.confidence *= (-dt / FADE).exp();
                let hold = if paused { (-dt / SETTLE).exp() } else { (-travel / HOLD).exp() };
                for v in [&mut self.right, &mut self.forward, &mut self.yaw] {
                    *v = if v.abs() < ARRIVED { 0. } else { *v * hold };
                }
            }
        }
    }
}

#[cfg(test)]
mod tests;
