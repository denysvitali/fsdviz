//! The read-ahead job: averages the
//! requested channels of one anchor and stores them in the caches.
//! WebAssembly runs it synchronously, e.g. between frames when idle.
use super::read_ahead::Request;
use super::terrain::{ScanAverages, ScanChannel, Timeline, COUNT};
use crate::log::Log;

/// Fills the caches for `request`. Malformed channels are skipped and
/// left to the normal on-demand error handling.
pub fn run(log: &Log, tl: &Timeline, caches: &mut ScanAverages, request: &Request, scratch: &mut Vec<u8>) {
    scratch.resize(COUNT, 0);
    for channel in ScanChannel::ALL {
        if request.channels[channel as usize] {
            let _ = caches.read(channel, log, tl, &request.key, scratch);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::read_ahead::next_request;
    use crate::analysis::terrain::tests::recording;

    #[test]
    fn prefetched_averages_match_on_demand_ones() {
        let log = recording(&[0.0, 1.0, 2.0, 3.0, 4.0]);
        let tl = Timeline::new(&log);
        let mut caches = ScanAverages::new(false);
        let request = next_request(&log, &tl, &caches, 0.2).unwrap();
        run(&log, &tl, &mut caches, &request, &mut vec![]);
        assert!(caches.has(ScanChannel::Pixels, &request.key));
        let (mut a, mut b) = (vec![0; COUNT], vec![0; COUNT]);
        caches.read(ScanChannel::Pixels, &log, &tl, &request.key, &mut a).unwrap();
        ScanAverages::new(false).read(ScanChannel::Pixels, &log, &tl, &request.key, &mut b).unwrap();
        assert_eq!(a, b);
    }
}
