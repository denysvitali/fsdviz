//! A type 23 class 13 trace spans the give-way teeth on a roundabout
//! approach. Its points tell us the extent, not the number of triangles.
//! Only use it while looking up the approach, so the tips face the driver.
use super::lane_fit::{moved, turned};
use super::markings::Stroke;
use super::pose::{relative, Relative};
use super::terrain::ScanRef;
use crate::log::model::BevPoints;
use glam::DVec2;

#[derive(Clone, Copy)]
pub(crate) struct GiveWay {
    pub centre: DVec2,
    axis: DVec2,
    width: f64,
}

impl GiveWay {
    fn detect(bev: &BevPoints, packet: usize) -> Option<Self> {
        let groups = bev.packets.items(packet);
        if !groups.iter().any(|g| g.kind == 13) { return None; }
        // Class 11 often completes the row. Never seed one from dashes alone.
        let mut samples = vec![];
        for g in groups.iter().filter(|g| matches!(g.kind, 11 | 13)) {
            for p in bev.points(g) {
                if !(150..2500).contains(&p.x) || !(-500..=500).contains(&p.y) { continue; }
                if (f64::from(p.direction) * 0.001).sin().abs() < 0.75 { continue; }
                if samples.len() == 128 { return None; }
                samples.push((DVec2::new(-f64::from(p.y), -f64::from(p.x)) * 0.01, g.kind == 13));
            }
        }
        samples.sort_unstable_by(|a, b| a.0.x.total_cmp(&b.0.x));
        samples.chunk_by(|a, b| a.0.distance(b.0) < 0.95).filter_map(|run| {
            if run.iter().filter(|p| p.1).count() < 3 { return None; }
            let (a, b) = (run.first()?.0, run.last()?.0);
            // The trace must cross our lane, not the next exit.
            if a.x > 0.6 || b.x < -0.6 { return None; }
            let width = a.distance(b);
            if !(1.45..7.).contains(&width) { return None; }
            let axis = (b - a) / width;
            if axis.x < 0.75 || run.iter().any(|p| axis.perp_dot(p.0 - a).abs() > 0.45) { return None; }
            Some(Self { centre: (a + b) * 0.5, axis, width })
        }).max_by(|a, b| a.width.total_cmp(&b.width))
    }

    pub fn placed(&self, r: &Relative) -> Self {
        let centre = DVec2::from(moved(r, self.centre.to_array()));
        let axis = DVec2::from(turned(r, self.axis.to_array()));
        Self { centre, axis, ..*self }
    }

    /// All the evidence comes from this scan and its predecessors. Use the
    /// timeline's registration, which already compensates for perception lag.
    pub fn observed(bev: &BevPoints, scans: &[ScanRef]) -> Option<Self> {
        let now = scans.last()?;
        let origin = now.pose?;
        let mut votes: Vec<Self> = vec![];
        let mut last = None;
        for scan in scans.iter().rev().take(48) {
            if now.time - scan.time > 9. { break; }
            if let (Some(i), Some(pose)) = (scan.points, scan.pose) {
                if last != Some(i) {
                    last = Some(i);
                    if let Some(row) = Self::detect(bev, i as usize) {
                        let r = relative(Some(&pose), Some(&origin));
                        votes.push(row.placed(&r));
                    }
                }
            }
            if scan.gap { break; }
        }
        // Median span beats a single overlong trace or a broken end. Pool
        // only rows at the same place, with the same approach direction.
        for reference in &votes {
            let mut agree: Vec<_> = votes.iter().filter(|v| v.centre.distance(reference.centre) < 1.
                && v.axis.dot(reference.axis) > 0.94).collect();
            if agree.len() < 3 { continue; }
            agree.sort_unstable_by(|a, b| a.width.total_cmp(&b.width));
            let centre = agree.iter().map(|v| v.centre).sum::<DVec2>() / agree.len() as f64;
            let axis = agree.iter().map(|v| v.axis).sum::<DVec2>().normalize();
            return Some(Self { centre, axis, width: agree[agree.len() / 2].width });
        }
        None
    }

    /// Remove overlapping ordinary paint, leave perpendicular dividers alone.
    pub fn overlaps(&self, line: &Stroke) -> bool {
        let (a, b) = (DVec2::from(line.a), DVec2::from(line.b));
        let offset = (a + b) * 0.5 - self.centre;
        self.axis.dot(b - a).abs() > 0.9 * a.distance(b)
            && offset.dot(self.axis).abs() <= self.width * 0.5 + 0.25
            && offset.perp_dot(self.axis).abs() < 0.5
    }

    pub fn triangles(&self) -> impl Iterator<Item = [[f64; 2]; 3]> + '_ {
        // Same illustrative pitch as parking::marks. The reported trace
        // runs through the middle of the painted strip.
        let count = (self.width / 0.75).round().max(2.);
        let step = self.axis * (self.width / count);
        let half = self.axis.perp() * 0.35;
        (0..count as usize).map(move |i| {
            let p = self.centre + step * (i as f64 - (count - 1.) * 0.5);
            [p - half - step / 3., p - half + step / 3., p + half].map(|v| v.to_array())
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::crossings::{edged, Stripe};
    use crate::analysis::markings::Paint;
    use crate::analysis::pose::test_pose;
    use crate::log::{BevPoint, Log, PointGroup};

    fn trace(bev: &mut BevPoints, kind: u8, x: i16, lateral: std::ops::RangeInclusive<i16>) {
        let start = bev.points.len() as u32;
        for i in lateral { bev.points.push(BevPoint { x, y: 30 * i, direction: 1571, score: 180 }); }
        let len = bev.points.len() as u32 - start;
        bev.packets.stage(PointGroup { kind, color: 1, start, len }).unwrap();
    }

    #[test]
    fn three_approach_views_put_one_row_on_the_ground() {
        let mut bev = BevPoints::default();
        let mut scans = vec![];
        for i in 0..4 {
            let time = f64::from(i) * 0.2;
            let pose = test_pose(time, f64::from(i), 0., 0., false);
            let x = 1000 - 100 * i as i16;
            trace(&mut bev, 11, x, -5..=-1);
            trace(&mut bev, if i == 3 { 11 } else { 13 }, x, 0..=5);
            bev.packets.commit(time, ());
            scans.push(ScanRef { time, pose: Some(pose), raster: i, points: Some(i), gap: false });
        }
        assert!(GiveWay::observed(&bev, &scans[..2]).is_none());
        assert!(GiveWay::detect(&bev, 3).is_none());
        let row = GiveWay::observed(&bev, &scans).unwrap();
        assert!(row.centre.distance(DVec2::new(0., -7.)) < 1e-6);
        assert_eq!(row.triangles().count(), 4);
        assert!(row.triangles().all(|[a, _, tip]| tip[1] > a[1]));
        let dash = Stroke {
            a: [0., -7.], b: [1., -7.], normals: [[0., 1.]; 2], width: 0.2, paint: Paint::White,
            shift: [0.; 2], fade: [0.; 2], alpha: [1.; 2],
        };
        assert!(row.overlaps(&dash));
        assert!(!row.overlaps(&Stroke { b: [0., -8.], ..dash }));
        scans[1].gap = true;
        assert!(GiveWay::observed(&bev, &scans).is_none());
        scans[1].gap = false;
        scans[2].points = Some(1);
        assert!(GiveWay::observed(&bev, &scans).is_none());
    }

    #[test]
    fn narrow_mask_requires_both_crossing_edges() {
        let mut log = Log::default();
        let bars = [-1.5, -0.5, 0.5, 1.5].map(|x| Stripe { x, z: -10., c: 1., s: 0., span: 3. });
        for far in [13, 14] {
            trace(&mut log.points, 14, 850, -4..=4);
            trace(&mut log.points, far, 1150, -4..=4);
            log.points.packets.commit(f64::from(far), ());
        }
        assert!(!edged(&log, Some(0), &bars));
        assert!(edged(&log, Some(1), &bars));
    }
}
