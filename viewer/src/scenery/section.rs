//! The lanes beside the car, as limits on where the centreline of the
//! mapped road can run. The map doesn't say which lane the car is in and
//! the car may not report every lane, so this is a range, not a point.
use crate::analysis::geo::drive::Lanes;
use crate::analysis::manoeuvre::manoeuvring;
use crate::log::Log;

/// Lateral offsets, metres right of the car, at its own cross section.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Section {
    ego: [f32; 2],
    /// The ego lane and those adjoining it without a gap.
    run: [f32; 2],
}

/// Lanes further apart than this have a median or a verge between them.
const GAP: f32 = 0.9;
/// Lane edges are read within this distance along the road, metres.
const NEAR: f32 = 8.;

impl Section {
    pub fn at(log: &Log, time: f64) -> Option<Self> {
        [time, time - 0.3, time - 0.6].into_iter().find_map(|t| {
            let packet = log.lanes.packets.sample(t)?;
            Self::of(log.lanes.packets.items(packet).iter().take(16).filter_map(|lane| {
                let [_, left, right] = log.lanes.lines(lane);
                let edge = |line: &[crate::log::LanePoint]| {
                    line.iter().min_by(|a, b| a.x.abs().total_cmp(&b.x.abs())).filter(|p| p.x.abs() < NEAR).map(|p| -p.y)
                };
                Some((lane.ego, [edge(left)?, edge(right)?]))
            }))
        })
    }

    /// Both ranges for whole-drive registration. Skip guessed lanes
    /// during parking and isolated lanes far from the reported street.
    pub fn lanes(log: &Log, time: f64, half: [f64; 2]) -> Option<Lanes> {
        if manoeuvring(log, time) > 0.5 || !super::street::plausible(half) {
            return None;
        }
        let section = Self::at(log, time)?;
        // There is no held snap in a whole-drive solve. If even the
        // nearer edge would be beyond snapping distance from GPS, one
        // narrow lane alone cannot confirm the car's road assignment.
        let reach = super::snap::MAX_LATERAL + half[0].max(half[1]);
        if section.isolated(half) && log.matches.sample(time).is_some_and(|m| m.kind != 3 && f64::from(m.off) > reach) {
            return None;
        }
        Some([section.twoway(half), section.oneway()])
    }

    pub fn of(lanes: impl Iterator<Item = (bool, [f32; 2])>) -> Option<Self> {
        let mut lanes: Vec<_> = lanes.filter(|(_, [l, r])| (1.8..=6.).contains(&(r - l))).collect();
        // A lane change reports the car astride, never beyond, its lane.
        let ego = lanes.iter().filter(|(ego, [l, r])| *ego && *l < 0.5 && *r > -0.5).map(|l| l.1)
            .min_by(|a, b| (a[0] + a[1]).abs().total_cmp(&(b[0] + b[1]).abs()))?;
        lanes.sort_by(|a, b| a.1[0].total_cmp(&b.1[0]));
        let mut run = ego;
        for (_, [l, r]) in &lanes {
            if *r > run[1] && (l - run[1]).abs() < GAP {
                run[1] = *r;
            }
        }
        for (_, [l, r]) in lanes.iter().rev() {
            if *l < run[0] && (r - run[0]).abs() < GAP {
                run[0] = *l;
            }
        }
        Some(Section { ego, run })
    }

    /// A single observed lane with a plausible width. A wide, unsplit
    /// report through a junction is too ambiguous to centre a street.
    pub fn single_lane(self) -> bool {
        self.run == self.ego && (2.25..=4.75).contains(&(self.ego[1] - self.ego[0]))
    }

    /// No adjoining lane and no extra width from observed traffic.
    pub(super) fn isolated(self, half: [f64; 2]) -> bool {
        self.single_lane() && half.into_iter().all(|w| w <= 2.6)
    }

    /// The centre of a carriageway in our direction: our lane, with the
    /// adjoining lanes of either side or both.
    pub fn oneway(&self) -> [f32; 2] {
        let centres = [self.ego, self.run, [self.ego[0], self.run[1]], [self.run[0], self.ego[1]]].map(|[l, r]| (l + r) * 0.5);
        [centres.iter().copied().fold(f32::INFINITY, f32::min), centres.iter().copied().fold(f32::NEG_INFINITY, f32::max)]
    }

    /// The middle of a road with both directions: of all the lanes seen,
    /// or our left edge when some are missing or parked on.
    pub fn twoway(&self, half: [f64; 2]) -> [f32; 2] {
        let middle = (half[1] - half[0]) as f32 * 0.5;
        [middle.min(self.ego[0]), middle.max(self.ego[0])]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_median_ends_the_carriageway() {
        let lanes = [(false, [-9., -5.8]), (true, [-1.8, 1.7]), (false, [1.6, 5.2])];
        let s = Section::of(lanes.into_iter()).unwrap();
        assert_eq!(s.run, [-1.8, 5.2]);
        let [lo, hi] = s.oneway();
        assert!((lo + 0.05).abs() < 1e-3 && (hi - 1.7).abs() < 1e-3);
        assert!(Section::of([(true, [2., 5.])].into_iter()).is_none(), "beside the car");
    }

    #[test]
    fn an_isolated_lane_excludes_broad_junctions_and_neighbours() {
        let lane = (true, [-1.7, 1.8]);
        assert!(Section::of([lane].into_iter()).unwrap().single_lane());
        assert!(!Section::of([(true, [-1.5, 4.4])].into_iter()).unwrap().single_lane());
        assert!(!Section::of([lane, (false, [1.8, 5.])].into_iter()).unwrap().single_lane());
    }

    #[test]
    fn one_narrow_lane_cannot_confirm_a_distant_map_match() {
        use crate::log::{Lane, LanePoint, MapMatch};
        let mut log = Log::default();
        for y in [1.7, -1.7] {
            log.lanes.points.push(LanePoint { x: 0., y, dx: 1., dy: 0. });
        }
        log.lanes.packets.stage(Lane { ego: true, styles: [0; 2], start: 0, len: [0, 1, 1] }).unwrap();
        log.lanes.packets.commit(0., ());
        log.matches.push(0.1, MapMatch { kind: 1, off: 6., ..MapMatch::default() });
        log.matches.push(0.2, MapMatch { kind: 1, off: 14., ..MapMatch::default() });
        log.matches.push(0.3, MapMatch { kind: 3, off: 14., ..MapMatch::default() });
        assert!(Section::lanes(&log, 0., [2.25; 2]).is_some());
        assert!(Section::lanes(&log, 0.1, [2.25; 2]).is_some());
        assert!(Section::lanes(&log, 0.2, [2.25; 2]).is_none());
        assert!(Section::lanes(&log, 0.2, [5.4, 1.8]).is_some());
        assert!(Section::lanes(&log, 0.3, [2.25; 2]).is_some());
    }

    #[test]
    fn a_two_way_middle_lies_left_of_us_unless_we_drive_left() {
        let right = Section::of([(true, [-1.8, 1.7]), (false, [-4.7, -1.8])].into_iter()).unwrap();
        let [lo, hi] = right.twoway([8., 2.2]);
        assert!((lo + 2.9).abs() < 1e-3 && (hi + 1.8).abs() < 1e-3);
        let left = Section::of([(true, [-1.7, 1.8]), (false, [1.8, 4.7])].into_iter()).unwrap();
        // Lanes on our right are ours or, driving left, oncoming.
        assert_eq!(left.twoway([2.2, 4.7]), [-1.7, 1.25]);
    }
}
