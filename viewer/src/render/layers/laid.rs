//! The road of a recording, laid once: the driven path is cut into bands,
//! and the paint, crossings and pavement of each come from the scans taken
//! there, or from the lanes reported there in recordings without scans. A
//! point on the ground belongs to one band, so what is drawn there never
//! depends on the playhead. Live has no such future and keeps drawing its
//! newest scan.
pub mod course;
mod court;
mod cycling;
mod hatch;
mod kerb;
mod lined;
mod seams;
pub mod streets;
mod track;
pub mod trunks;
mod walks;
mod zebras;

use self::court::{Beside, Court};
use self::cycling::{bicycles, cycle_line, CycleLine};
use self::kerb::Widths;
use self::lined::Lined;
use self::seams::{cut, parallel, spur, thin};
use self::streets::Streets;
use self::track::{Place, Track};
use self::walks::Walks;
pub use self::zebras::Map;
use self::zebras::{agree, rivals, Seen, Zebras, SAME};
use super::lane_road;
use crate::analysis::crossings::{edged, framed, upright, Crossings, Stripe, Zebra};
use crate::analysis::junction_paint::GiveWay;
use crate::analysis::lane_fit::{lines, moved, turned, Curve, Look, Node};
use crate::analysis::lane_history::{Fitted, LaneHistory};
use crate::analysis::lane_strokes::{paint, Setting};
use crate::analysis::line_class::ShortDashes;
use crate::analysis::markings::{Line, Stroke, Style};
use crate::analysis::pose::{drive_poses, relative, with_poses, PoseSample};
use crate::analysis::road_paint::PaintRules;
use crate::analysis::route::{Pose, Timed};
use crate::analysis::terrain::{smoothstep, unpack_channel, Key, ScanChannel, Timeline, COL, COUNT, HEIGHT, ROW, SCALE, WIDTH};
use crate::analysis::world::{Kind, Section, World, DRIVEN_HALF_WIDTH};
use crate::log::model::Log;
use crate::scenery::snap::Nudge;
#[cfg(test)]
use crate::render::layers::street_map::walks::Side;
use std::rc::Rc;

/// Metres of path per band. Its scan is taken halfway, so every line is
/// drawn as the car saw it from a few metres away.
const BAND: f64 = 12.0;
/// Lanes are judged this far past the middle of the band: by then every
/// station in it has been seen from both sides.
const HINDSIGHT: f64 = 14.0;
/// Bands laid ahead of the car: all the road up to the haze, and what gives
/// the last of it its shape and its sidewalks. Behind it a seek lays what the camera can see.
const AHEAD: i64 = course::DRAWN + walks::SAY + 1;
const _: () = assert!(walks::SAY >= course::SHAPED);
const BEHIND: i64 = 27;
/// From this band ahead the road may still follow a map that moved.
const SETTLED: i64 = 9;
/// Those with paint, and more than there can be at once.
const PAINTED: std::ops::RangeInclusive<i64> = -BEHIND..=course::DRAWN;
pub const ROOMS: usize = 64;
/// Without these a frame would show a hole next to the car.
const NEAR: std::ops::RangeInclusive<i64> = -2..=4;
/// Two bands meet halfway between their fits, eased in over this far.
const EASE: f64 = 5.0;
/// A cycle lane is one for this far before and after its dashes were seen,
/// judged by a packet every few metres.
const KNOWN: f64 = 80.0;
const EVERY: f64 = 2.0;
/// Fits of one line this close are the same line.
const PAIR: f64 = 0.45;
/// From here on the match of single nodes fades out.
const STEADY: f64 = 0.25;
/// Two lines are rarely this close.
const NEXT: f64 = 0.9;
/// Path considered around a band: which of two passes along a street is
/// nearer. One further away in the drive only adds to the road.
const WINDOW: f64 = 200.0;
/// Fitting per piece of work in samples, about 0.7 ms on a desktop core.
/// Everything else done for a band is a piece as well, about a dozen in all.
const PIECE: usize = 2600;
/// A frame does one piece, and another for every few bands that are missing:
/// after a seek, and at speed.
const BACKLOG: usize = 3;
const MOST: usize = 6;

/// Scene metres about `at` in the pose plane.
fn to_plane(at: &PoseSample, [x, z]: [f64; 2]) -> [f64; 2] {
    let (s, c) = at.heading.sin_cos();
    [at.east - z * c + x * s, at.north - z * s - x * c]
}

/// The texel of a scan at a point of its scene.
fn texel([x, z]: [f64; 2]) -> Option<usize> {
    let (u, v) = ((COL + x * SCALE).round(), (ROW + z * SCALE).round());
    ((0.0..WIDTH as f64).contains(&u) && (0.0..HEIGHT as f64).contains(&v)).then(|| v as usize * WIDTH + u as usize)
}

/// One crossing as a band sees it.
struct Crossing {
    bars: Vec<Stripe>,
    /// Lines were traced along both its ends.
    framed: bool,
}

struct Band {
    index: i64,
    /// Never reused, so the course knows what it was drawn from.
    id: u32,
    from: Source,
    origin: PoseSample,
    track: Track,
    fit: Rc<Fitted>,
    crossings: Vec<Crossing>,
    /// Metres paved left and right of the path, every [`GRID`] of the band.
    width: Widths,
    bays: Vec<kerb::Bay>,
    beside: Beside,
    /// The map there, and the version of it last looked at.
    streets: Option<Rc<Streets>>,
    asked: Option<u64>,
    /// [`Mapped::coarse`](streets::Mapped::coarse) when it last told more.
    coarse: usize,
    /// What this band draws, once its neighbours are there to meet.
    laid: Option<Laying>,
}

struct Laying {
    /// Whether each side has a neighbour.
    joined: [bool; 2],
    /// A file-backed kerb mask that wasn't resident when we drew the lines.
    pending_area: Option<u64>,
    /// The log ended too soon to tell its cycle lanes.
    early: bool,
    /// Metres paved at least, for paint the car could reach.
    width: Widths,
    strokes: Vec<Stroke>,
    teeth: Option<GiveWay>,
    stripes: Vec<Stripe>,
    /// Bars only one scan's mask shows.
    doubtful: Vec<Stripe>,
    /// Paved ground beside the road.
    court: Option<Court>,
    /// What stands at its kerbs.
    lined: Lined,
    /// What the map said about zebras and streets here.
    zebras: Vec<Zebra>,
    streets: Option<Rc<Streets>>,
}

impl Band {
    /// Which curves are the lines of cycle lanes.
    fn cycling(&self, marked: &[CycleLine]) -> Vec<bool> {
        let close = |c: &Curve, p: [f64; 2]| c.iter().filter(|n| n.alpha > 0.4)
            .map(|n| (n.p[0] - p[0]).hypot(n.p[1] - p[1])).fold(f64::INFINITY, f64::min);
        // Its place beside the path in this band.
        let here = |c: &Curve| {
            let n = c.iter().filter(|n| n.alpha > 0.4).min_by(|a, b| a.p[1].abs().total_cmp(&b.p[1].abs())).filter(|n| n.p[1].abs() < 0.5 * BAND)?;
            Some(self.track.locate(to_plane(&self.origin, n.p)))
        };
        let curves = &self.fit.curves;
        curves.iter().map(|c| marked.iter().any(|line| {
            if close(c, self.origin.to_scene(line.at)) > 0.6 { return false; }
            // Before it parts from the centre line it is the centre line.
            !line.outer || here(c).is_some_and(|own| curves.iter().filter_map(here).any(|q| q.right == own.right && q.off < own.off - 0.2))
        })).collect()
    }

    /// The band a crossing lies in.
    fn owns(&self, c: &Crossing, owner: impl Fn(f64) -> i64) -> i64 {
        let (a, b) = (c.bars[0], c.bars[c.bars.len() - 1]);
        owner(self.track.station(to_plane(&self.origin, [(a.x + b.x) / 2.0, (a.z + b.z) / 2.0])))
    }
}

/// Poses every few metres of a stretch, however long the car stood there.
fn marks<P: Pose>(run: &[P], stretch: std::ops::Range<f64>) -> impl Iterator<Item = usize> + '_ {
    let count = ((stretch.end - stretch.start) / EVERY) as i32;
    (0..count).map(move |i| run.partition_point(|p| p.meters() < stretch.start + f64::from(i) * EVERY)).filter(|&i| i > 0 && i < run.len())
}

/// The lines seen in short dashes from a stretch of `run`.
pub(super) fn short_dashes<P: Pose>(log: &Log, run: &[P], stretch: std::ops::Range<f64>) -> ShortDashes {
    ShortDashes::new(&log.points, marks(run, stretch).filter_map(|i| log.points.packets.index_at(run[i].time())))
}

/// Poses `first..=last` without a gap.
#[derive(Clone, Copy, PartialEq, Debug)]
struct Span {
    first: usize,
    last: usize,
}

/// What a band is made from. A log that is still loading changes it for the
/// bands at its end.
#[derive(Clone, Copy, PartialEq, Debug)]
struct Source {
    /// Poses halfway and [`HINDSIGHT`] later.
    poses: [usize; 2],
    /// The first scan there, if the recording has any.
    scan: Option<u32>,
}

fn streets_of(log: &Log, index: i64, from: &Source, track: &Track, map: &Map) -> Option<Rc<Streets>> {
    let middle = all_poses!(log, route => PoseSample::of(&route[from.poses[0]]));
    (map.streets)(&middle).map(|mapped| Rc::new(Streets::new(mapped, index, &middle, track)))
}

/// Whether the masks of a scan are in memory. Asks for them if not.
fn loaded(log: &Log, raster: usize) -> bool {
    let scan = log.raster.value(raster);
    [Some(scan.value), scan.area].into_iter().flatten().filter_map(|b| b.record())
        .fold(true, |all, (offset, _)| log.raster_cache.get_or_want(offset, |_| ()).is_some() && all)
}

/// Runs `$body` with `$p` bound to all poses of a log.
macro_rules! all_poses {
    ($log:expr, $p:ident => $body:expr) => {
        with_poses!(drive_poses(&$log.poses, &$log.route), $p => $body)
    };
}
use all_poses;

#[derive(Default)]
pub struct Laid {
    timeline: Timeline,
    /// Lengths of the log's streams the timeline covers.
    known: [usize; 4],
    spans: Vec<Span>,
    span: Option<Span>,
    ends: [i64; 2],
    /// In order along the path.
    bands: Vec<Band>,
    history: LaneHistory,
    crossings: Crossings,
    zebras: Zebras,
    walks: Walks,
    world: World,
    section: Option<Section>,
    rules: PaintRules,
    scratch: Vec<u8>,
    /// Bands made so far.
    made: u32,
    /// Bumps whenever a band is laid or dropped.
    version: u32,
    /// No work left while the car stays in this band on the same log.
    settled: Option<i64>,
    deferred: bool,
    by_hand: Nudge,
}

/// The lines of a section as curves in its frame. Weak ones fade out.
fn painted(section: &Section) -> Vec<Curve> {
    lane_road::lines(section).into_iter().filter_map(|line| {
        let points: Vec<_> = line.iter().map(|&(p, l, motorway)| {
            let dash = match (l.kind, motorway) {
                (Kind::Solid | Kind::Double, _) => 0.0,
                (_, true) => 6.0,
                _ => 3.0,
            };
            let look = Look { style: Style { dash, gap: 2.0 * dash, width: 0.12 }, yellow: false };
            (p, look, smoothstep(l.confidence, 0.25, 0.45))
        }).collect();
        crate::analysis::lane_fit::follow(&points)
    }).collect()
}

impl Laid {
    fn index(&mut self, log: &Log) {
        let known = [log.raster.len(), log.poses.len() + log.route.len(), log.points.packets.len(), log.lanes.packets.len()];
        if self.known == known {
            return;
        }
        self.known = known;
        self.settled = None;
        self.timeline.update(log);
        self.spans.clear();
        all_poses!(log, route => for (i, p) in route.iter().enumerate().filter(|(_, p)| p.heading().is_finite()) {
            match self.spans.last_mut() {
                Some(span) if !p.gap() && span.last + 1 == i => span.last = i,
                _ => self.spans.push(Span { first: i, last: i }),
            }
        });
    }

    /// The stretch of poses the car is on.
    fn span_at(&self, log: &Log, pose: &PoseSample) -> Option<Span> {
        all_poses!(log, route => {
            let after = self.spans.partition_point(|s| route[s.first].time() <= pose.time);
            let span = self.spans[after.checked_sub(1)?];
            (pose.time - route[span.last].time() < 0.5).then_some(span)
        })
    }

    /// First and last band of a span. They reach on without limit.
    fn ends(log: &Log, span: Span) -> [i64; 2] {
        all_poses!(log, route => [span.first, span.last].map(|i| (route[i].meters() / BAND).floor() as i64))
    }

    fn source(&self, log: &Log, span: Span, index: i64) -> Source {
        all_poses!(log, route => {
            let middle = (index as f64 + 0.5) * BAND;
            let run = &route[span.first..=span.last];
            let poses = [0.0, HINDSIGHT].map(|d| span.first + run.partition_point(|p| p.meters() < middle + d).min(run.len() - 1));
            let time = route[poses[0]].time();
            let scans = &self.timeline.scans;
            let at = scans.partition_point(|s| s.time < time);
            let near = |s: &crate::analysis::terrain::ScanRef| {
                s.points.is_some() && s.pose.is_some() && (s.time - time).abs() < 1.0 && (run[0].time()..=run[run.len() - 1].time()).contains(&s.time)
            };
            let scan = (at..scans.len()).take(4).chain((0..at).rev().take(4)).find(|&i| near(&scans[i])).map(|i| i as u32);
            Source { poses, scan }
        })
    }

    fn key(&self, scan: u32) -> Key {
        let keys = &self.timeline.keys;
        keys[keys.partition_point(|k| k.first <= scan) - 1]
    }

    #[cfg(test)]
    pub fn advance(&mut self, log: &Log, pose: &PoseSample, rules: PaintRules) -> Option<bool> {
        self.step(log, pose, rules, true, &Map { sides: &|_| Some([Side::Town; 2]), ..Map::NONE })
    }

    /// Works on the road around `pose`. The bands next to the car are laid
    /// before this returns, which takes one long frame after a seek; the
    /// rest a little per frame. Returns whether this frame did any of that,
    /// or None where the poses have a gap.
    pub fn step(&mut self, log: &Log, pose: &PoseSample, rules: PaintRules, idle: bool, map: &Map) -> Option<bool> {
        self.index(log);
        let span = self.span_at(log, pose)?;
        if self.span != Some(span) || self.rules != rules {
            self.settled = None;
            // A log that is still loading extends its last span.
            if self.span.is_none_or(|s| s.first != span.first) || self.rules != rules {
                self.bands.clear();
                self.walks = Walks::default();
            }
            (self.span, self.rules) = (Some(span), rules);
            self.version += 1;
        }
        let ends = Self::ends(log, span);
        self.ends = ends;
        let now = ((pose.meters / BAND).floor() as i64).clamp(ends[0], ends[1]);
        if self.zebras.renew(map) { self.settled = None; }
        if self.by_hand != map.by_hand {
            self.by_hand = map.by_hand;
            self.settled = None;
            for b in &mut self.bands { b.asked = None; }
        }
        let told = self.walks.ask(log, span, (now - BEHIND - walks::SAY).max(ends[0])..=(now + course::DRAWN + walks::SAY).min(ends[1]), map);
        if self.settled == Some(now) && !told { return Some(false); }
        let before = self.version;
        self.settled = None;
        self.zebras.find(log, span, now - BEHIND - 2..=now + AHEAD + 2, map);
        let wanted = |k: i64| (ends[0]..=ends[1]).contains(&k) && (now - BEHIND..=now + AHEAD).contains(&k);
        let count = self.bands.len();
        let mut bands = std::mem::take(&mut self.bands);
        bands.retain(|b| (now - BEHIND - 1..=now + AHEAD + 1).contains(&b.index) && b.from == self.source(log, span, b.index));
        self.bands = bands;
        if self.bands.len() != count {
            self.version += 1;
        }
        let abreast = self.ask(log, now, map);
        let mut order: Vec<i64> = (now - BEHIND..=now + AHEAD).filter(|&k| wanted(k)).collect();
        // The road ahead matters most.
        order.sort_by_key(|k| (!NEAR.contains(&(k - now)), if *k < now { 2 * (now - k) } else { k - now }));
        // Avoid stacking distant road work on a surface average. At high
        // playback rates every frame can be busy, so defer at most once.
        self.deferred = !idle && !self.deferred;
        let missing = order.iter().filter(|&&k| k >= now && self.band(k).is_none_or(|b| b.laid.is_none())).count();
        let mut pieces = if self.deferred { 0 } else { (1 + missing / BACKLOG).min(MOST) };
        // What was surveyed is laid before more is, or at speed nothing is.
        let mut ready = self.lay_some(log, now, &order, &mut pieces, false);
        let mut waiting = 0;
        for &k in &order {
            if self.band(k).is_some() {
                continue;
            }
            let near = NEAR.contains(&(k - now));
            if !near && pieces == 0 {
                ready = false;
                break;
            }
            let from = self.source(log, span, k);
            let key = from.scan.map(|s| self.key(s));
            // Far ahead there is time to read all of its scan first.
            if !near && key.is_some_and(|key| !loaded(log, self.timeline.scan(&key).raster as usize)) {
                waiting += 1;
                if waiting < 6 { continue; } else { break; }
            }
            let mut fitted = |samples| key.is_none_or(|key| self.history.advance(log, &self.timeline, &key, samples));
            let mut done = fitted(if near { usize::MAX } else { 0 });
            while !done && pieces > 0 {
                pieces -= 1;
                done = fitted(PIECE);
            }
            if !done {
                ready = false;
                break;
            }
            let later = all_poses!(log, route => route[from.poses[1]].time());
            while !near && pieces > 0 && !self.world.approach(log, later, &self.section) {
                pieces -= 1;
            }
            if !near && pieces == 0 {
                ready = false;
                break;
            }
            self.world.section(log, later, &mut self.section);
            pieces = pieces.saturating_sub(1);
            let band = self.survey(log, span, k, from, map);
            self.bands.insert(self.bands.partition_point(|b| b.index < k), band);
        }
        ready &= self.lay_some(log, now, &order, &mut pieces, true);
        ready &= abreast;
        if told || self.version != before {
            let mut walks = std::mem::take(&mut self.walks);
            // Bands behind the last one laid never come.
            let kerbs = |k: i64| match self.band(k).and_then(|b| b.laid.as_ref()) {
                Some(l) => Some(l.lined.foot),
                None => (k < now - BEHIND).then_some([[0.5; walks::EACH]; 2]),
            };
            let changed = walks.settle(ends, kerbs);
            self.version += u32::from(changed);
            self.walks = walks;
        }
        if ready && waiting == 0 && !self.bands.iter().any(|b| b.laid.as_ref().is_some_and(|l| l.pending_area.is_some())) {
            self.settled = Some(now);
        }
        Some(!ready)
    }

    /// Asks a few bands at a time for their streets again after the map got
    /// more tiles or moved. What the car is near stays as it was drawn,
    /// unless no map was there or street details have come since. Returns
    /// whether all have.
    fn ask(&mut self, log: &Log, now: i64, map: &Map) -> bool {
        let mut left = 4;
        for b in &mut self.bands {
            if b.asked == Some(map.version) { continue; }
            let stays = b.asked.is_some() && b.streets.is_some() && b.index - now < SETTLED;
            if stays && (b.coarse == 0 || map.guess) {
                b.asked = Some(map.version);
                continue;
            }
            if left == 0 { return false; }
            left -= 1;
            b.asked = Some(map.version);
            let Some(new) = streets_of(log, b.index, &b.from, &b.track, map).filter(|new| !stays || new.coarse < b.coarse) else { continue };
            b.coarse = new.coarse;
            if b.streets.as_ref().is_none_or(|old| !old.agrees(&new)) { b.streets = Some(new); }
        }
        true
    }

    /// Lays the bands of `order` that can be, as far as the work for this frame
    /// goes, and changes one at most, unless one has `changed` in this frame.
    /// Returns whether that was all.
    fn lay_some(&mut self, log: &Log, now: i64, order: &[i64], pieces: &mut usize, mut changed: bool) -> bool {
        let until = all_poses!(log, route => route[self.span.unwrap().last].meters());
        let mut all = true;
        for &k in order {
            let Ok(i) = self.bands.binary_search_by_key(&k, |b| b.index) else { continue };
            let joined = [k > self.ends[0], k < self.ends[1]];
            let previous = self.bands[i].laid.as_ref().filter(|l| l.joined == joined);
            if let Some(l) = previous {
                // A read may still be queued behind other blocks. Request
                // it again without making a paused scene spin while waiting.
                let arrived = l.pending_area.is_some_and(|offset| log.raster_cache.get_or_want(offset, |_| ()).is_some());
                let longer = l.early && until >= self.bands[i].origin.meters + KNOWN;
                let mapped = l.streets.as_ref().map(Rc::as_ptr) != self.bands[i].streets.as_ref().map(Rc::as_ptr)
                    || !agree(&l.zebras, &self.zebras.near(k).copied().collect::<Vec<_>>());
                if !arrived && !longer && !mapped { continue; }
            }
            if joined[0] && self.band(k - 1).is_none() || joined[1] && self.band(k + 1).is_none() { continue; }
            let (near, again) = (NEAR.contains(&(k - now)), previous.is_some());
            if again && changed || *pieces == 0 && !near {
                all = false;
                continue;
            }
            changed |= again;
            *pieces = pieces.saturating_sub(1);
            let laying = self.lay(log, i, joined);
            if self.bands[i].laid.is_some() {
                // Pavement protects the actual dashes, which can change
                // when the kerb arrives.
                self.made += 1;
                self.bands[i].id = self.made;
            }
            self.bands[i].laid = Some(laying);
            self.version += 1;
        }
        all
    }

    fn band(&self, index: i64) -> Option<&Band> {
        self.bands.binary_search_by_key(&index, |b| b.index).ok().map(|i| &self.bands[i])
    }

    /// Everything seen at band `index`, before it is cut to size.
    fn survey(&mut self, log: &Log, span: Span, index: i64, from: Source, map: &Map) -> Band {
        self.scratch.resize(COUNT, 0);
        let (middle, track) = all_poses!(log, route => {
            let middle = PoseSample::of(&route[from.poses[0]]);
            (middle, Track::around(&route[span.first..=span.last], middle.meters, WINDOW))
        });
        let key = from.scan.map(|s| self.key(s));
        let scan = key.map(|k| *self.timeline.scan(&k));
        let origin = scan.and_then(|s| s.pose).unwrap_or(middle);
        let fit = key.and_then(|k| self.history.ready(&self.timeline, &k)).unwrap_or_else(|| {
            let curves = self.section.as_ref().map_or(vec![], |s| {
                let r = relative(Some(&s.origin), Some(&origin));
                painted(s).into_iter().map(|c| c.into_iter().map(|n| Node { p: moved(&r, n.p), dir: turned(&r, n.dir), ..n }).collect()).collect()
            });
            Rc::new(Fitted::new(curves))
        });
        let mut crossings = vec![];
        if scan.is_some_and(|s| unpack_channel(log, s.raster as usize, ScanChannel::Feature, &mut self.scratch) == Ok(true)) {
            let path: Vec<_> = track.points.iter().map(|&(p, _)| origin.to_scene(p)).filter(|p| p[0].hypot(p[1]) < 45.0).collect();
            let painted: Vec<Line> = fit.curves.iter().flat_map(lines).collect();
            let own = framed(&fit.curves, &self.scratch, &path);
            let masked = self.crossings.stripes(&self.scratch, &painted);
            crossings = masked.chunk_by(|a, b| a.c == b.c && a.s == b.s).filter_map(|bars| {
                let bars: Vec<_> = bars.iter().filter(|b| !own.iter().flatten().any(|k| k.covers(b))).copied().collect();
                if bars.is_empty() { return None; }
                let bars = upright(bars, &path);
                let framed = edged(log, scan.and_then(|s| s.points), &bars);
                Some(Crossing { bars, framed })
            }).collect();
            crossings.extend(own.into_iter().map(|bars| Crossing { bars, framed: true }));
        }
        let (width, bays) = self.widths(log, span, index, &middle, &track, (&fit, &origin));
        let beside = Beside::look(log, span, index, &middle, &track);
        let streets = streets_of(log, index, &from, &track, map);
        self.made += 1;
        Band { index, id: self.made, from, origin, track, fit, crossings, width, bays, beside, coarse: streets.as_ref().map_or(0, |s| s.coarse), streets, asked: Some(map.version), laid: None }
    }

    /// Cuts a band's lines to its own ground and meets the next ones.
    fn lay(&mut self, log: &Log, i: usize, joined: [bool; 2]) -> Laying {
        let ends = self.ends;
        let band = &self.bands[i];
        let sides = [0, 1].map(|s| {
            let other = joined[s].then(|| self.band(band.index + 2 * s as i64 - 1)).flatten()?;
            Some((other, relative(Some(&band.origin), Some(&other.origin))))
        });
        let roads = |b: &Band| b.streets.as_ref().map_or([[0.; 2]; kerb::CELLS], |s| s.width);
        let widths = [0, 1].map(|s| sides[s].as_ref().map(|(other, _)| (other.index, other.width, roads(other))));
        let owner = |at: f64| ((at / BAND).floor() as i64).clamp(ends[0], ends[1]);
        let mut curves: Vec<Curve> = band.fit.curves.iter().map(|curve| {
            let mut out = curve.clone();
            let start = band.index as f64 * BAND;
            let stations: Vec<_> = curve.iter().map(|n| band.track.station(to_plane(&band.origin, n.p))).collect();
            // One offset per seam, not a fresh match at each node (which
            // can leave little tails where a displaced stripe fades out).
            let corrections = [0, 1].map(|side| {
                let (other, r) = sides[side].as_ref()?;
                let edge = start + side as f64 * BAND;
                let (i, at) = stations.iter().enumerate()
                    .min_by(|(_, a), (_, b)| (*a - edge).abs().total_cmp(&(*b - edge).abs()))?;
                if (at - edge).abs() > 0.8 { return None; }
                let n = curve[i];
                let d = parallel(&band.fit, &other.fit, r, &n)?;
                if d.abs() < STEADY { return None; }
                // Meet halfway. A whole displaced scan leaves the edge
                // nearest the driven path where it is instead.
                if d.abs() < NEXT { return Some(0.5 * d); }
                let off = |p| band.track.locate(to_plane(&band.origin, p)).off;
                let q = [n.p[0] + n.dir[1] * d, n.p[1] - n.dir[0] * d];
                Some(if off(q) < off(n.p) { d } else { 0. })
            });
            for (n, &at) in out.iter_mut().zip(&stations) {
                let past = [at - start, start + BAND - at];
                let side = usize::from(past[1] < past[0]);
                // Lean over along the whole band: faster would show as a bend.
                let mut d: f64 = (0..2).filter_map(|s| Some(corrections[s]? * (1. - smoothstep(past[s], 0., BAND)))).sum();
                if let Some((other, r)) = sides[side].as_ref().filter(|_| corrections[side].is_none() && past[side] < EASE) {
                    match other.fit.at(moved(r, n.p), turned(r, n.dir), PAIR) {
                        Some((near, _)) => d += near * smoothstep(-past[side], -EASE, EASE),
                        None => n.alpha *= smoothstep(past[side], 0.0, 2.0),
                    }
                }
                n.p = [n.p[0] + n.dir[1] * d, n.p[1] - n.dir[0] * d];
            }
            cut(&out, &stations, [start, start + BAND], |at| owner(at) == band.index)
        }).collect();
        let cycling = self.rules.yellow_cycle_lanes;
        let mut early = cycling && self.span.is_some_and(|s| all_poses!(log, route => route[s.last].meters()) < band.origin.meters + KNOWN);
        let bikes = self.span.filter(|_| cycling).map_or(vec![], |span| all_poses!(log, route => {
            let run = &route[span.first..=span.last];
            let seen = bicycles(log, run, marks(run, band.origin.meters - KNOWN..band.origin.meters + KNOWN));
            seen.into_iter().filter_map(|p| cycle_line(log, run, &band.track, p)).collect()
        }));
        let mut cyclists = band.cycling(&bikes);
        let mut whole: Vec<&Curve> = band.fit.curves.iter().collect();
        if let [Some((left, a)), Some((right, b))] = &sides {
            let through: Vec<_> = curves.iter().filter(|c| c.iter().filter(|n| n.alpha >= 0.5).count() >= 11).collect();
            if (1..=12).contains(&through.len()) {
                let drop: Vec<_> = curves.iter().enumerate().filter_map(|(i, c)|
                    spur(c, &through, [(&left.fit, a), (&right.fit, b)]).then_some(i)
                ).collect();
                for i in drop.into_iter().rev() { curves.remove(i); cyclists.remove(i); whole.remove(i); }
            }
        }
        thin(&mut curves);
        // The map knows some crossings, by metres driven.
        let zebras: Vec<Zebra> = self.zebras.near(band.index).copied().collect();
        let known: Vec<f64> = zebras.iter().map(|z| band.track.station(z.at)).collect();
        let mapped = |bars: &[Stripe]| band.crossed(bars).is_some_and(|at| known.iter().any(|k| (k - at).abs() < SAME));
        // The crossings of either neighbour in this band's frame.
        let theirs = sides.each_ref().map(|side| side.as_ref().map_or(vec![], |(other, _)| {
            let to = relative(Some(&other.origin), Some(&band.origin));
            other.crossings.iter().map(|c| {
                let bars: Vec<_> = c.bars.iter().map(|s| s.placed(to)).collect();
                let sure = c.framed || mapped(&bars);
                (bars, other.owns(c, owner), sure)
            }).collect()
        }));
        // Who a neighbour that sees it as well thinks owns it.
        let same = |c: &Crossing, side: usize| theirs[side].iter()
            .find(|(bars, ..)| bars.iter().any(|b| c.bars.iter().any(|a| a.covers(b)))).map(|t| t.1);
        // Two scans twelve metres apart don't imagine the same crossing.
        let sure = |c: &Crossing| c.framed || (0..2).any(|side| same(c, side).is_some()) || mapped(&c.bars);
        // From a bend the same crossing can be reported metres apart. The
        // better report of the two counts.
        let report = |bars: &[Stripe], framed: bool, by: &Band| band.crossed(bars).map(|at| Seen { at, framed, off: (at - by.origin.meters).abs() });
        let reports: Vec<_> = band.crossings.iter().map(|c| (report(&c.bars, c.framed, band), sure(c)))
            .chain(sides.iter().zip(&theirs).filter_map(|(side, t)| Some((side.as_ref()?.0, t)))
                .flat_map(|(other, t)| other.crossings.iter().zip(t).map(move |(c, t)| (report(&t.0, c.framed, other), t.2)))).collect();
        let beaten: Vec<bool> = reports.iter().map(|(own, _)| own.is_some_and(|own| {
            reports.iter().filter(|other| other.1).filter_map(|other| other.0).any(|other| rivals(&other, &own))
        })).collect();
        let first = band.crossings.len();
        let next = first + theirs[0].len();
        let (mut stripes, mut doubtful) = (vec![], vec![]);
        for (c, _) in band.crossings.iter().zip(&beaten).filter(|(_, beaten)| !**beaten) {
            // One band draws it. The one before its place does if they
            // disagree on that, or if it was the only one to see it.
            let mine = match band.owns(c, owner) - band.index {
                0 => same(c, 0) != Some(band.index - 1),
                1 => same(c, 1).is_none_or(|own| own == band.index),
                _ => false,
            };
            if mine { if sure(c) { &mut stripes } else { &mut doubtful }.extend_from_slice(&c.bars); }
        }
        // Only the band after saw it: this is its place all the same.
        let covered = |bars: &[Stripe]| band.crossings.iter().map(|c| &c.bars).chain(theirs[0].iter().map(|t| &t.0))
            .any(|own| own.iter().any(|a| bars.iter().any(|b| a.covers(b))));
        for ((bars, ..), _) in theirs[1].iter().zip(&beaten[next..]).filter(|(t, beaten)| !**beaten && t.1 == band.index && t.2 && !covered(&t.0)) {
            stripes.extend_from_slice(bars);
        }
        // Lanes stop at a crossing, and the lines along its ends are its own.
        let mut bars: Vec<Stripe> = band.crossings.iter().zip(&beaten).filter(|(c, beaten)| !**beaten && sure(c)).flat_map(|(c, _)| c.bars.iter().copied())
            .chain(theirs.iter().flatten().zip(&beaten[first..]).filter(|(t, beaten)| !**beaten && t.2).flat_map(|(t, _)| t.0.iter().copied()))
            .filter(|s| s.x.hypot(s.z) < BAND + 20.0).collect();
        let raster = band.from.scan.map(|s| self.timeline.scan(&self.key(s)).raster as usize);
        let motorway = self.rules.yellow_cycle_lanes && log.speed.sample(band.origin.time).is_some_and(|&v| v >= 70.0);
        let mut pending_area = None;
        let area = raster.is_some_and(|i| {
            let result = unpack_channel(log, i, ScanChannel::Area, &mut self.scratch);
            if result.is_err() {
                if let Some((offset, _)) = log.raster.value(i).area.and_then(|a| a.record()) {
                    if log.raster_cache.get_or_want(offset, |_| ()).is_none() {
                        pending_area = Some(offset);
                    }
                }
            }
            result == Ok(true)
        });
        let area = area.then_some(&self.scratch[..]);
        let mut width = kerb::NARROW;
        if let Some(area) = area { band.reach(&curves, area, &mut width); }
        let court = area.and_then(|a| band.beside.court(&band.origin, a));
        let lined = self.span.map_or_else(Lined::default, |span| lined::look(log, span, band, |at| {
            let next = || widths[usize::from(at > (band.index as f64 + 0.5) * BAND)];
            std::iter::once((band.index, width, roads(band))).chain(next())
                .find_map(|(k, w, m)| kerb::cell(k, at).map(|c| [w[c], m[c]])).unwrap_or([kerb::NARROW[0]; 2])
        }, area));
        let seen: Vec<f64> = band.crossings.iter().map(|c| &c.bars).chain(theirs.iter().flatten().map(|t| &t.0)).filter_map(|b| band.crossed(b)).collect();
        for (zebra, &at) in zebras.iter().zip(&known).filter(|(_, at)| !seen.iter().any(|s| (s - *at).abs() < SAME)) {
            let missed = band.zebra(zebra, [&band.width, &width], &roads(band));
            if owner(at) == band.index { stripes.extend_from_slice(&missed); }
            bars.extend(missed);
        }
        let here = band.origin.meters;
        // Behind and ahead on their own: a cycle lane starts and ends.
        let dashes = area.filter(|_| cycling && !motorway).zip(self.span).map(|(_, span)| all_poses!(log, route => {
            let run = &route[span.first..=span.last];
            [here - KNOWN..here + HINDSIGHT, here - HINDSIGHT..here + KNOWN].map(|stretch| short_dashes(log, run, stretch))
        }));
        if motorway { early = false; cyclists.fill(false); }
        let setting = Setting { rules: self.rules, motorway, meters: band.origin.meters, area, dashes: dashes.as_ref().map_or(&[], |d| &d[..]), bicycles: &cyclists, whole: &whole };
        let mut strokes = paint(&curves, &setting);
        if let Some((area, span)) = area.zip(self.span) {
            let dashed = |stretch, left| all_poses!(log, route => short_dashes(log, &route[span.first..=span.last], stretch).share(left));
            strokes.extend(band.hatch(&whole, area, self.rules, |at| owner(at) == band.index, dashed));
        }
        strokes.retain(|s| !bars.iter().any(|b| b.absorbs(s.a, s.b)));
        let teeth = band.from.scan.and_then(|scan| {
            let first = self.key(scan).first as usize;
            GiveWay::observed(&log.points, &self.timeline.scans[..=first])
        });
        if let Some(row) = teeth { strokes.retain(|s| !row.overlaps(s)); }
        let teeth = teeth.filter(|row| owner(band.track.station(to_plane(&band.origin, row.centre.to_array()))) == band.index);
        Laying { joined, pending_area, early, width, strokes, teeth, stripes, doubtful, court, lined, zebras, streets: band.streets.clone() }
    }

    /// The band under the car, whose frame [`Self::paint`] uses.
    #[cfg(test)]
    fn anchor(&self, pose: &PoseSample) -> Option<&Band> {
        self.band(self.under(pose)?)
    }

    fn under(&self, pose: &PoseSample) -> Option<i64> {
        let ends = self.span.map(|_| self.ends)?;
        Some(((pose.meters / BAND).floor() as i64).clamp(ends[0], ends[1]))
    }

    /// The bands with paint around `pose` by their ids, 0 for none. Each has
    /// the same of the [`ROOMS`] for as long as it is among them.
    pub fn painted(&self, pose: &PoseSample) -> Option<[u32; ROOMS]> {
        let now = self.under(pose)?;
        let mut rooms = [0; ROOMS];
        for b in self.bands.iter().filter(|b| b.laid.is_some() && PAINTED.contains(&(b.index - now))) {
            rooms[b.index.rem_euclid(ROOMS as i64) as usize] = b.id;
        }
        Some(rooms)
    }

    /// Lines, crossing stripes and those in doubt of a band in the frame of
    /// `origin`.
    pub(super) fn ink(&self, band: u32, origin: &PoseSample) -> (Vec<Stroke>, [Vec<Stripe>; 2], Option<GiveWay>) {
        let Some((band, laid)) = self.bands.iter().find(|b| b.id == band).and_then(|b| Some((b, b.laid.as_ref()?))) else { return Default::default() };
        let r = relative(Some(&band.origin), Some(origin));
        let strokes = laid.strokes.iter().map(|s| Stroke { a: moved(&r, s.a), b: moved(&r, s.b), normals: s.normals.map(|n| turned(&r, n)), ..*s });
        let bars = [&laid.stripes, &laid.doubtful].map(|own| own.iter().map(|s| s.placed(r)).collect());
        (strokes.collect(), bars, laid.teeth.map(|row| row.placed(&r)))
    }

    /// All of it at once, in the frame of the band under the car.
    #[cfg(test)]
    pub fn paint(&self, pose: &PoseSample) -> Option<(PoseSample, Vec<Stroke>, [Vec<Stripe>; 2])> {
        let origin = self.anchor(pose)?.origin;
        let (mut strokes, mut stripes) = (vec![], [vec![], vec![]]);
        let mut bands: Vec<_> = self.painted(pose)?.into_iter().filter(|b| *b != 0).collect();
        bands.sort_by_key(|id| self.bands.iter().position(|b| b.id == *id));
        for (own, bars, _) in bands.into_iter().map(|b| self.ink(b, &origin)) {
            strokes.extend(own);
            for (all, own) in stripes.iter_mut().zip(bars) { all.extend(own); }
        }
        Some((origin, strokes, stripes))
    }
}

#[cfg(test)]
mod tests;
