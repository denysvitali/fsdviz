//! Which anchor to average next. One speculative job at a time bounds memory
//! during rapid seeks; the job runs in `scan_worker` (idle time or a
//! worker) and lands in the [`ScanAverages`] caches by key id, so a late
//! result can't replace a newer streaming tail.
use super::route::route_index;
use super::terrain::average::ScanAverages;
use super::terrain::{Key, ScanChannel, Timeline};
use crate::log::Log;

/// One channel of one anchor, prepared across idle frames.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Request {
    pub key: Key,
    pub channel: ScanChannel,
}

/// The first of the next four anchors after `time` with an uncached
/// channel that its scan carries.
pub fn next_request(log: &Log, tl: &Timeline, caches: &ScanAverages, time: f64, coverage_only: bool, crossings: bool) -> Option<Request> {
    let start = route_index(&tl.anchors, time).map_or(0, |i| i + 1);
    tl.anchors.iter().skip(start).take(4).find_map(|key| {
        let scan = log.raster.value(tl.scan(key).raster as usize);
        // Car mode's surface uses the area alone when available. Laid
        // crossings have a separate cache and a different set of anchors.
        [ScanChannel::Area, ScanChannel::Pixels, ScanChannel::Feature].into_iter().find_map(|channel| {
            let needed = match channel {
                ScanChannel::Area => scan.area.is_some(),
                ScanChannel::Pixels => !coverage_only || scan.area.is_none(),
                ScanChannel::Feature => crossings && scan.feature.is_some(),
            };
            (needed && !caches.has(channel, key)).then_some(Request { key: *key, channel })
        })
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::terrain::tests::recording;
    use crate::analysis::terrain::COUNT;

    #[test]
    fn picks_the_next_uncached_anchor_ahead() {
        let log = recording(&[0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
        let tl = Timeline::new(&log);
        let mut caches = ScanAverages::new(false);
        let r = next_request(&log, &tl, &caches, 0.2, false, true).unwrap();
        assert_eq!(r.key.id, tl.anchors[1].id);
        assert_eq!(r.channel, ScanChannel::Pixels);
        caches.read(ScanChannel::Pixels, &log, &tl, &tl.anchors[1], &mut vec![0; COUNT]).unwrap();
        assert_eq!(next_request(&log, &tl, &caches, 0.2, false, true).unwrap().key.id, tl.anchors[2].id);
        assert!(next_request(&log, &tl, &caches, 10.0, false, true).is_none());
    }

    #[test]
    fn prepare_only_the_channels_the_view_will_use() {
        let mut log = recording(&[0., 1., 2., 3., 4.]);
        for (t, scan) in std::mem::take(&mut log.raster).iter() {
            log.raster.push(t, crate::log::Scan { area: Some(scan.value), feature: Some(scan.value), ..*scan });
        }
        let tl = Timeline::new(&log);
        let mut caches = ScanAverages::new(false);
        let next = |cache: &ScanAverages, coverage, crossings| next_request(&log, &tl, cache, 0.2, coverage, crossings).unwrap();
        let r = next(&caches, true, false);
        assert_eq!(r.channel, ScanChannel::Area);
        let mut scratch = vec![];
        for _ in 0..2 {
            crate::analysis::scan_worker::run(&log, &tl, &mut caches, &r, &mut scratch);
        }
        assert_eq!(next(&caches, true, false).key, tl.anchors[2]);
        assert_eq!(next(&caches, true, true).channel, ScanChannel::Feature);
        assert_eq!(next(&caches, false, true).channel, ScanChannel::Pixels);
    }
}
