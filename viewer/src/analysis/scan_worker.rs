//! Read ahead between frames, a few scans of one anchor at a time.
use super::read_ahead::Request;
use super::terrain::average::ScanAverages;
use super::terrain::{Timeline, COUNT};
use crate::log::Log;

/// Advances `request`. Malformed channels are skipped and
/// left to the normal on-demand error handling.
pub fn run(log: &Log, tl: &Timeline, caches: &mut ScanAverages, request: &Request, scratch: &mut Vec<u8>) {
    scratch.resize(COUNT, 0);
    caches.prepare(request.channel, log, tl, &request.key, scratch, 3);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::terrain::ScanChannel;
    use crate::analysis::read_ahead::next_request;
    use crate::analysis::terrain::tests::recording;

    #[test]
    fn prefetched_averages_match_on_demand_ones() {
        let log = recording(&[0.0, 1.0, 2.0, 3.0, 4.0]);
        let tl = Timeline::new(&log);
        let mut caches = ScanAverages::new(false);
        let request = next_request(&log, &tl, &caches, 0.2, false, true).unwrap();
        let mut scratch = vec![];
        run(&log, &tl, &mut caches, &request, &mut scratch);
        assert!(!caches.has(ScanChannel::Pixels, &request.key));
        run(&log, &tl, &mut caches, &request, &mut scratch);
        assert!(caches.has(ScanChannel::Pixels, &request.key));
        let (mut a, mut b) = (vec![0; COUNT], vec![0; COUNT]);
        caches.read(ScanChannel::Pixels, &log, &tl, &request.key, &mut a).unwrap();
        ScanAverages::new(false).read(ScanChannel::Pixels, &log, &tl, &request.key, &mut b).unwrap();
        assert_eq!(a, b);

        // A seek into the unfinished window must publish the full result.
        let mut interrupted = ScanAverages::new(false);
        run(&log, &tl, &mut interrupted, &request, &mut scratch);
        interrupted.read(ScanChannel::Pixels, &log, &tl, &request.key, &mut scratch).unwrap();
        assert_eq!(scratch, b);
    }
}
