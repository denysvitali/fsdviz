//! Where the car's scans found ground to drive on (raster channel 107), for
//! deciding what can't stand there. One scan proves little: the edge of a
//! far scan is off by metres, and a turn smears it. The reader counts them.
use super::pose::{pose_at, poses_at, through, with_poses, PoseSample};
use super::terrain::{unpack_channel, RasterError, ScanChannel, COL, COUNT, HEIGHT, LAG, ROW, SCALE, SCAN_CLOSE, WIDTH};
use crate::log::Log;

/// Below this the channel is certain that one can drive there.
const DRIVABLE: u8 = 60;
/// Clear ground around a point, metres.
const ROOM: f64 = 0.5;
/// Net scans that have to agree (1.6 s), and how near they are trusted,
/// metres. On recorded drives they then find nearly all trees that stand on
/// asphalt, and one scan alone errs more often than not.
pub const ENOUGH: u8 = 8;
pub const TRUSTED: f32 = 35.;
/// Scans read again after a seek: about five seconds.
const BACKLOG: usize = 25;

#[derive(Default)]
pub struct OpenRoad {
    area: Vec<u8>,
    pose: PoseSample,
    /// When the last scan read was received. Holds across live windows.
    read: Option<f64>,
}

impl OpenRoad {
    /// Starts over, reading the last few scans again.
    pub fn restart(&mut self) {
        self.read = None;
    }

    /// Shows `look` every scan complete at `time` and not seen before. The
    /// result depends on the log and the time only.
    pub fn each(&mut self, log: &Log, time: f64, mut look: impl FnMut(&Self)) {
        let count = log.raster.index_at(time - SCAN_CLOSE).map_or(0, |i| i + 1);
        let from = count.saturating_sub(BACKLOG);
        for i in from..count {
            let received = log.raster.time(i);
            if self.read.is_some_and(|t| received <= t) { continue; }
            self.area.resize(COUNT, 0);
            let found = unpack_channel(log, i, ScanChannel::Area, &mut self.area);
            // Still in the file: again once it is loaded.
            if found == Err(RasterError::Pending) { return; }
            self.read = Some(received);
            if found != Ok(true) { continue; }
            let pose = with_poses!(poses_at(&log.poses, &log.route, time), r => pose_at(through(r, received + SCAN_CLOSE), received - LAG));
            let Some(pose) = pose.filter(|p| p.heading.is_finite() && !p.gap) else { continue };
            self.pose = pose;
            look(self);
        }
    }

    fn around(&self, [east, north]: [f64; 2]) -> impl Fn(f64, f64) -> Option<bool> + '_ {
        let (e, n) = (east - self.pose.east, north - self.pose.north);
        let (s, c) = self.pose.heading.sin_cos();
        let (x, z) = (e * s - n * c, -e * c - n * s);
        move |dx: f64, dz: f64| {
            let (u, v) = ((COL + SCALE * (x + dx)).round(), (ROW + SCALE * (z + dz)).round());
            let inside = (0. ..WIDTH as f64).contains(&u) && (0. ..HEIGHT as f64).contains(&v);
            inside.then(|| self.area[v as usize * WIDTH + u as usize] < DRIVABLE)
        }
    }

    /// Whether a point of the pose plane has open road all around it in
    /// the current scan. None where that didn't look.
    pub fn at(&self, position: [f64; 2]) -> Option<bool> {
        let open = self.around(position);
        [(0., 0.), (-ROOM, 0.), (ROOM, 0.), (0., -ROOM), (0., ROOM)].iter()
            .try_fold(true, |all, &(dx, dz)| Some(all && open(dx, dz)?))
    }

    /// Extra evidence for a trunk already on open ground. Require a full
    /// lane of clearance around it, checking inside the rim as well.
    pub(crate) fn interior(&self, position: [f64; 2]) -> bool {
        let open = self.around(position);
        const D: f64 = 3. * std::f64::consts::FRAC_1_SQRT_2;
        [-1., 1.].into_iter().all(|s| {
            [(1.5, 0.), (0., 1.5), (3., 0.), (0., 3.), (D, D), (D, -D)]
                .into_iter().all(|(x, z)| open(s * x, s * z) == Some(true))
        })
    }
}

/// Counts one more scan. True once enough agree.
pub fn agreed(votes: &mut u8, open: bool) -> bool {
    *votes = if open { votes.saturating_add(1) } else { votes.saturating_sub(1) };
    *votes >= ENOUGH
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use crate::analysis::route::add_pose;
    use crate::analysis::terrain::tests::{push_raster, raster};

    /// Scans every 0.2 s while driving east at 10 m/s along north = 0.
    /// `open` says what is drivable, metres right of and ahead of the car.
    pub fn scans(seconds: f64, open: impl Fn(f64, f64) -> bool) -> Log {
        let mut log = Log::default();
        for i in 0..=(seconds * 10.) as usize {
            add_pose(&mut log.poses, i as f64 * 0.1, 0, i as f32, 0., 0.);
        }
        let mut area = raster(255, None);
        let head = area.len() - COUNT;
        for i in 0..COUNT {
            let (u, v) = ((i % WIDTH) as f64, (i / WIDTH) as f64);
            if open((u - COL) / SCALE, (ROW - v) / SCALE) { area[head + i] = 0; }
        }
        for i in 1..=(seconds * 5.) as usize {
            push_raster(&mut log, i as f64 * 0.2, &area, Some(&area));
        }
        log
    }

    #[test]
    fn the_edge_of_the_road_is_open_but_not_well_inside_it() {
        let log = scans(2., |right, _| right.abs() < 4.);
        let mut open = OpenRoad::default();
        open.each(&log, 2., |_| {});
        assert_eq!(open.at([25., 2.]), Some(true));
        assert!(open.interior([25., 0.]));
        assert!(!open.interior([25., 2.]));
        assert!(!open.interior([900., 0.]));
    }

    #[test]
    fn scans_stay_on_the_ground_and_each_counts_once() {
        let log = scans(4., |right, ahead| right.abs() < 4. && ahead > -10.);
        let mut open = OpenRoad::default();
        let mut seen = 0;
        for i in 0..=40 {
            open.each(&log, f64::from(i) * 0.1, |scan| {
                seen += 1;
                // The place holds still while the car passes it.
                assert_eq!(scan.at([30., 2.]), Some(true));
                assert_eq!([scan.at([30., 6.]), scan.at([30., 3.8])], [Some(false); 2]);
                assert_eq!(scan.at([900., 0.]), None);
            });
        }
        assert_eq!(seen, 19);
        open.each(&log, 4., |_| seen += 1);
        assert_eq!(seen, 19);
        // A seek reads what playing had read.
        open.restart();
        open.each(&log, 4., |_| seen += 1);
        assert_eq!(seen, 38);
    }
}
