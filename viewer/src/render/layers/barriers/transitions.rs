//! Match successive views of the roadside in the pose plane. The next
//! scan can arrive halfway through a change. Start it from the lines and
//! opacity actually visible, including any that were on their way out.
use super::{packet_frame, EdgePoint, Face, PoseSample, SPANS};
use crate::analysis::barriers::{memory::{EASE, REPLAY_EASE}, Run};
use crate::analysis::pose::relative;
use glam::Vec3;

struct View {
    run: Run,
    phase: f32,
}

fn full(run: Run) -> View { View { run, phase: 1. } }

struct Stretch {
    /// Empty for a new or disappearing line. Only its opacity changes.
    from: Vec<EdgePoint>,
    to: Run,
    phase: f32,
    leaving: bool,
}

impl Stretch {
    fn advance(&mut self, amount: f32) {
        let step = if self.leaving { -amount } else { amount };
        self.phase = (self.phase + step).clamp(0., 1.);
    }

    fn line(&self, u: f32) -> Vec<EdgePoint> {
        if self.from.is_empty() || u >= 1. {
            let mut line = self.to.line.clone();
            line.dedup();
            return line;
        }
        self.from.iter().zip(&self.to.line).map(|(a, b)| a.lerp(*b, u.into())).collect()
    }

    fn visible(&self, u: f32) -> Option<(Face, Vec<EdgePoint>, f32)> {
        let a = self.phase;
        (a > 0.).then(|| (self.to.face, self.line(u), a * a * (3. - 2. * a)))
    }
}

/// One metre of the outline, with land on the same side in every scan.
/// Match whole pieces one to one. Matching their endpoints independently
/// can close a driveway or let an incoming piece erase two visible ones.
#[derive(Clone, Copy)]
struct Piece<'a> {
    face: Face,
    ends: &'a [EdgePoint; 2],
    phase: f32,
}

fn pieces(view: &[View]) -> Vec<Piece<'_>> {
    view.iter().flat_map(|v| v.run.line.windows(2).map(|pair| Piece {
        face: v.run.face, ends: pair.try_into().unwrap(), phase: v.phase,
    })).collect()
}

impl Piece<'_> {
    fn joins(self, next: Self) -> bool {
        self.face == next.face && self.phase == next.phase && self.ends[1] == next.ends[0]
    }

    fn cost(self, other: Self) -> Option<f64> {
        const SAME: f64 = 0.8;
        if self.face != other.face && !matches!((self.face, other.face), (Face::Low, Face::Wall) | (Face::Wall, Face::Low)) { return None; }
        let distance = |a: EdgePoint, b: EdgePoint| (a.x - b.x).powi(2) + (a.z - b.z).powi(2);
        let [a, b] = *self.ends;
        let [p, q] = *other.ends;
        let start = distance(a, p);
        if start > SAME * SAME { return None; }
        let end = distance(b, q);
        if end > SAME * SAME || (b.x - a.x) * (q.x - p.x) + (b.z - a.z) * (q.z - p.z) <= 0. { return None; }
        // Where the old and new shapes overlap during a handover,
        // carry the more visible one on through a small resampling.
        Some(start + end + 0.25 * f64::from(1. - self.phase))
    }

    /// Rejoin uninterrupted runs for post spacing and corner clearance.
    fn append(self, out: &mut Vec<Stretch>, was: Option<Self>, leaving: bool) {
        let [a, b] = *self.ends;
        let support = a.h.max(b.h) > f64::from(SPANS);
        let phase = if leaving { self.phase } else if support { 1. } else { was.map_or(0., |p| p.phase) };
        let from = was.filter(|_| !support).map(|p| p.ends);
        if let Some(last) = out.last_mut().filter(|s| s.leaving == leaving && s.to.face == self.face && s.phase == phase
            && s.to.line.last() == Some(&a) && s.from.last() == from.map(|p| &p[0]))
        {
            last.to.line.push(b);
            if let Some(p) = from { last.from.push(p[1]); }
        } else {
            let from = from.map_or_else(Vec::new, |p| p.to_vec());
            out.push(Stretch { to: Run { face: self.face, line: vec![a, b] }, from, phase, leaving });
        }
    }
}

/// One extra sample along a known face. The matching sections on
/// either side share a single post in the coarser view. Across a real
/// opening those ends are distinct, so a new panel must still fade.
fn joint(fine: &[Piece], coarse: &[Piece], matches: &[Option<usize>], i: usize) -> Option<usize> {
    let l = matches[i.checked_sub(1)?]?;
    let r = matches.get(i + 1).copied().flatten()?;
    (r == l + 1 && fine[i - 1].joins(fine[i]) && fine[i].joins(fine[i + 1])
        && coarse[l].joins(coarse[r]) && fine[i].face == coarse[l].face).then_some(r)
}

fn transitions(old: &[View], new: &[View]) -> Vec<Stretch> {
    let (old, new) = (pieces(old), pieces(new));
    let mut pairs = vec![];
    for (i, p) in new.iter().enumerate() {
        for (j, q) in old.iter().enumerate() {
            if let Some(cost) = q.cost(*p) { pairs.push((cost, i, j)); }
        }
    }
    // Stable ordering keeps a straight run together at half a sample.
    pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut to = vec![None; old.len()];
    let mut from = vec![None; new.len()];
    for (_, i, j) in pairs {
        if to[j].is_none() && from[i].is_none() {
            from[i] = Some(j);
            to[j] = Some(i);
        }
    }
    let mut out = vec![];
    for (i, &p) in new.iter().enumerate() {
        if let Some(j) = from[i] {
            // Merge two posts at their common destination, in the same
            // stretch as their neighbours for corner clearance.
            if j > 0 && to[j - 1].is_none() && joint(&old, &new, &to, j - 1) == Some(i) {
                Piece { ends: &[p.ends[0]; 2], ..p }.append(&mut out, Some(old[j - 1]), false);
                to[j - 1] = Some(i);
            }
            p.append(&mut out, Some(old[j]), false);
        } else if let Some(j) = joint(&new, &old, &from, i) {
            let post = Piece { ends: &[old[j].ends[0]; 2], ..old[j] };
            p.append(&mut out, Some(post), false);
        } else {
            p.append(&mut out, None, false);
        }
    }
    for (p, dest) in old.into_iter().zip(to) {
        if dest.is_none() { p.append(&mut out, None, true); }
    }
    out
}

#[derive(Default)]
pub(super) struct Timeline {
    last: Option<(f64, f64)>,
    shape: f32,
    stretches: Vec<Stretch>,
}

impl Timeline {
    /// Travel, not the frame count, sets how long a new boundary takes
    /// to appear. At speed or on the live pane keep the usual scan time.
    pub fn step(&mut self, pose: PoseSample, time: f64, replay: bool) -> Option<f32> {
        let (then, metres) = self.last.replace((time, pose.meters))?;
        let (dt, moved) = (time - then, (pose.meters - metres).abs());
        if pose.gap || !(0. ..=0.4).contains(&dt) || moved > 8. { return None; }
        let rate = if replay { (dt / REPLAY_EASE).max(moved / 2.5).min(dt / EASE) } else { dt / EASE };
        Some(rate as f32)
    }

    /// On a seek the two most recent scans supply both ends. Otherwise
    /// start from what was on screen, in the coordinates of the new scan.
    pub fn change(&mut self, previous: Option<PoseSample>, fallback: impl FnOnce() -> Option<(PoseSample, Vec<Run>)>, to: PoseSample, runs: Vec<Run>) {
        let (from, mut old) = if let Some(from) = previous {
            (from, self.stretches.iter().filter(|s| s.phase > 0.).map(|s| View {
                run: Run { face: s.to.face, line: s.line(self.shape) }, phase: s.phase,
            }).collect::<Vec<_>>())
        } else if let Some((from, lines)) = fallback() {
            (from, lines.into_iter().map(full).collect())
        } else {
            (to, vec![])
        };
        let frame = packet_frame(&relative(Some(&from), Some(&to)));
        for p in old.iter_mut().flat_map(|v| &mut v.run.line) {
            let q = frame.transform_point3(Vec3::new(p.x as f32, 0., p.z as f32));
            (p.x, p.z) = (q.x.into(), q.z.into());
        }
        self.shape = 0.;
        self.stretches = transitions(&old, &runs.into_iter().map(full).collect::<Vec<_>>());
    }

    pub fn advance(&mut self, tick: Option<f32>, u: f32, replay: bool) {
        let amount = tick.unwrap_or(u);
        // A new fit (including a late map update) can already have u = 1.
        // Keep its largest step within the peak slope of the fade curve.
        // Live follows the scan directly. A seek starts at its exact weight.
        self.shape = if replay && tick.is_some() { u.min(self.shape + 1.5 * amount) } else { u };
        for s in &mut self.stretches { s.advance(amount); }
    }

    pub fn visible(&self) -> impl Iterator<Item = (Face, Vec<EdgePoint>, f32)> + '_ {
        self.stretches.iter().filter_map(|s| s.visible(self.shape))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn transitions(old: &[Run], new: &[Run]) -> Vec<Stretch> {
        let views = |runs: &[Run]| runs.iter().cloned().map(full).collect::<Vec<_>>();
        super::transitions(&views(old), &views(new))
    }

    #[test]
    fn a_new_scan_resumes_the_visible_fence_even_across_a_missed_packet() {
        let fence = |x| Run { face: Face::Fence, line: vec![EdgePoint::new(x, 1., 1.4), EdgePoint::new(x, 3., 1.4)] };
        let mut view = Timeline::default();
        let origin = PoseSample { heading: std::f64::consts::FRAC_PI_2, ..Default::default() };
        view.change(None, || None, origin, vec![fence(3.)]);
        let visible = |v: &Timeline| {
            let [run] = &v.stretches[..] else { panic!("split or missing fence") };
            let (_, line, weight) = run.visible(v.shape).unwrap();
            (line[0].x, line[0].h, weight)
        };
        view.advance(Some(0.25), 0.5, false);
        assert_eq!(visible(&view), (3., 1.4, 0.15625));
        // The origin moves a metre east, with a 20 cm change in the fit.
        let next = PoseSample { east: 1., ..origin };
        view.change(Some(origin), || None, next, vec![fence(2.2)]);
        assert_eq!(visible(&view), (2., 1.4, 0.15625));
        view.advance(Some(0.25), 0.5, false);
        view.change(Some(next), || None, next, vec![]);
        let (x, h, weight) = visible(&view);
        assert!((x - 2.1).abs() < 1e-5 && h == 1.4 && weight == 0.5);
        view.advance(Some(0.1), 1., true);
        let last = visible(&view);
        view.change(Some(next), || None, next, vec![fence(2.)]);
        assert_eq!(visible(&view), last);
        view.advance(Some(0.6), 1., true);
        assert_eq!(visible(&view).2, 1.);
    }

    #[test]
    fn fade_time_follows_travel_and_resets_on_seek() {
        for hz in [30, 60, 120] {
            let mut view = Timeline::default();
            let mut at = |t: f64, speed| view.step(PoseSample { meters: t * speed, ..Default::default() }, t, true);
            for speed in [0., 2., 25.] {
                assert!(at(0., speed).is_none());
                let step: f32 = (1..=hz / 5).map(|i| at(f64::from(i) / f64::from(hz), speed).unwrap()).sum();
                let expected = if speed > 10. { 1. } else { (EASE / REPLAY_EASE) as f32 };
                assert!((step - expected).abs() < 1e-5);
                assert_eq!(at(0.2, speed).unwrap(), 0.);
                assert!(at(4., speed).is_none());
            }
        }
    }

    #[test]
    fn a_late_fit_cannot_teleport_an_established_wall() {
        let wall = |x| Run { face: Face::Wall, line: vec![EdgePoint::new(x, 1., 1.), EdgePoint::new(x, 2., 1.)] };
        let origin = PoseSample::default();
        for hz in [30, 60, 120] {
            let mut view = Timeline::default();
            view.change(None, || None, origin, vec![wall(2.)]);
            view.advance(None, 1., true);
            assert!(view.step(origin, 0., true).is_none());
            let x = |v: &Timeline| v.visible().next().unwrap().1[0].x;
            for i in 1..=hz {
                let tick = view.step(origin, f64::from(i) / f64::from(hz), true);
                let before = x(&view);
                if i == 1 || i == hz / 10 {
                    view.change(Some(origin), || None, origin, vec![wall(2.6)]);
                    assert!((x(&view) - before).abs() < 1e-6);
                }
                view.advance(tick, 1., true);
                assert!(x(&view) - before <= 0.6 * 1.5 / (REPLAY_EASE * f64::from(hz)) + 1e-6);
            }
            assert_eq!(x(&view), 2.6);
            view.change(Some(origin), || None, origin, vec![wall(2.)]);
            view.advance(Some(0.01), 1., false);
            assert_eq!(x(&view), 2.);
        }
    }

    #[test]
    fn a_new_end_does_not_dim_the_established_wall() {
        let wall = |start: i32| Run { face: Face::Wall, line: (start..=4).map(|z| EdgePoint::new(2., z.into(), 1.)).collect() };
        let mut view = Timeline::default();
        let origin = PoseSample::default();
        view.change(None, || None, origin, vec![wall(1)]);
        view.advance(None, 1., true);
        for _ in 0..4 {
            view.change(Some(origin), || None, origin, vec![wall(0)]);
            view.advance(Some(0.1), 1., true);
            let [new, old] = &view.stretches[..] else { panic!("lost a section") };
            assert_eq!(old.phase, 1.);
            assert_eq!(old.line(1.), wall(1).line);
            assert!(new.phase < 0.5);
        }
    }

    #[test]
    fn resampling_a_joint_in_either_direction_keeps_the_wall_together() {
        let wall = |zs: &[f64]| Run { face: Face::Wall, line: zs.iter().map(|&z| EdgePoint::new(2., z, 1.)).collect() };
        let old = wall(&[-1., 0., 1.]);
        let new = wall(&[-1.45, -0.52, 0.52, 1.45]);
        for (a, b) in [(&old, &new), (&new, &old)] {
            let changes = transitions(std::slice::from_ref(a), std::slice::from_ref(b));
            let [all] = &changes[..] else { panic!("a shared post split the wall") };
            assert_eq!(all.phase, 1.);
            let mut start = all.line(0.);
            start.dedup();
            assert_eq!(start, a.line);
            assert_eq!(all.line(0.5), wall(&[-1.225, -0.26, 0.26, 1.225]).line);
            assert_eq!(all.line(1.), b.line);
        }
    }

    #[test]
    fn a_gate_between_two_known_ends_has_its_own_visibility() {
        let rail = |zs: &[f64]| Run { face: Face::Wall, line: zs.iter().map(|&z| EdgePoint::new(3., z, 0.5)).collect() };
        let open = [rail(&[0., 1., 2.]), rail(&[4., 5., 6.])];
        let closed = [rail(&[0.5, 1.5, 2.5, 3.5, 4.5, 5.5])];
        let entering = transitions(&open, &closed);
        let leaving = transitions(&closed, &open);
        for (change, before, after) in [(entering, 0., 1.), (leaving, 1., 0.)] {
            let mut gate = change.into_iter().find(|s| s.to.line[0].z < 3. && s.to.line.last().unwrap().z > 3.).unwrap();
            assert_eq!(gate.phase, before);
            assert_eq!(gate.line(0.), gate.line(1.));
            gate.advance(1.);
            assert_eq!(gate.phase, after);
        }
    }

    #[test]
    fn adjoining_and_departing_faces_keep_their_profile_and_meet_at_the_joint() {
        let wall = |from: i32, to: i32, x: f64| Run { face: Face::Wall, line: (from..to).map(|z| EdgePoint::new(x, z.into(), 1.4)).collect() };
        let [seen, both, gone] = &transitions(&[wall(0, 20, 3.)], &[wall(-6, 11, 3.05)])[..] else { panic!() };
        assert_eq!(both.line(0.), wall(0, 11, 3.).line);
        assert_eq!(both.line(1.), wall(0, 11, 3.05).line);
        assert_eq!(seen.line(0.25), wall(-6, 1, 3.05).line);
        assert_eq!(gone.line(0.25), wall(10, 20, 3.).line);
        // The same posts appear halfway along the old segments.
        let mut resampled = wall(0, 10, 3.);
        for p in &mut resampled.line { p.z += 0.5; }
        let next = transitions(&[wall(0, 11, 3.)], &[resampled.clone()]);
        // The extra section survives the first frame, then retires.
        let [moving, end] = &next[..] else { panic!("split straight") };
        assert_eq!(moving.line(0.), wall(0, 10, 3.).line);
        assert_eq!(moving.line(1.), resampled.line);
        assert_eq!(end.line(0.), wall(9, 11, 3.).line);
        assert!(end.leaving);
        // A new interpretation can't use the old one's shape or cut it off.
        let hedge = Run { face: Face::Planting, ..resampled };
        let replacement = transitions(&[wall(0, 11, 3.)], &[hedge]);
        assert_eq!(replacement.len(), 2);
        for mut w in replacement {
            w.advance(0.5);
            assert_eq!(w.visible(0.5).unwrap().2, 0.5);
        }
        let high = Run { face: Face::Solid, line: wall(0, 9, 3.).line.iter().map(|p| EdgePoint { h: 5.5, ..*p }).collect() };
        assert!(transitions(&[], &[high])[0].visible(0.).unwrap().1.iter().all(|p| p.h == 5.5));
        assert_eq!(transitions(&[wall(0, 9, 3.)], &[wall(0, 9, 4.)]).len(), 2);
    }
}
