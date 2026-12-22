//! Which anchor to average next. One speculative job at a time bounds memory
//! during rapid seeks; the job runs in `scan_worker` (idle time or a
//! worker) and lands in the [`ScanAverages`] caches by key id, so a late
//! result can't replace a newer streaming tail.
use super::route::route_index;
use super::terrain::{Key, ScanAverages, ScanChannel, Timeline};
use crate::log::Log;

/// An anchor and the channels it still needs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Request {
    pub key: Key,
    pub channels: [bool; 3],
}

/// The first of the next four anchors after `time` with an uncached
/// channel that its scan carries.
pub fn next_request(log: &Log, tl: &Timeline, caches: &ScanAverages, time: f64) -> Option<Request> {
    let start = route_index(&tl.anchors, time).map_or(0, |i| i + 1);
    tl.anchors.iter().skip(start).take(4).find_map(|key| {
        let scan = log.raster.value(tl.scan(key).raster as usize);
        let channels = ScanChannel::ALL.map(|c| c.blob(scan).is_some() && !caches.has(c, key));
        channels.contains(&true).then_some(Request { key: *key, channels })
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
        let r = next_request(&log, &tl, &caches, 0.2).unwrap();
        assert_eq!(r.key.id, tl.anchors[1].id);
        assert_eq!(r.channels, [true, false, false]);
        caches.read(ScanChannel::Pixels, &log, &tl, &tl.anchors[1], &mut vec![0; COUNT]).unwrap();
        assert_eq!(next_request(&log, &tl, &caches, 0.2).unwrap().key.id, tl.anchors[2].id);
        assert!(next_request(&log, &tl, &caches, 10.0).is_none());
    }
}
