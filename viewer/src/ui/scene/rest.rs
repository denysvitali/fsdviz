//! When a paused replay may skip its frames.
use super::Frame;
use crate::scenery::snap::Nudge;

/// Once the layers stop drawing, recheck them periodically for late
/// assets. Every input to the paused picture still wakes it immediately.
#[derive(Default)]
pub(super) struct Rest {
    pub image: Option<(Frame, u16, Nudge)>,
    since: f64,
    checked: f64,
}

impl Rest {
    pub fn wait(&mut self, now: f64, frame: Frame, state: u16, nudge: Nudge) -> bool {
        let image = Some((frame, state, nudge));
        if self.image != image || now < self.checked {
            self.image = image;
            self.since = now;
        } else if now - self.since >= 250. && now - self.checked < 100. {
            return true;
        }
        self.checked = now;
        false
    }
}

#[test]
fn a_resting_replay_checks_for_assets_and_wakes_on_input() {
    let frame = Frame { playing: false, live_edge: false, ..Frame::live(&crate::ui::model::Drive::new(), 4.) };
    let nudge = Nudge::default();
    let mut rest = Rest::default();
    for t in (0..250).step_by(10) {
        assert!(!rest.wait(f64::from(t), frame, 0, nudge));
    }
    assert!(rest.wait(250., frame, 0, nudge));
    assert!(rest.wait(330., frame, 0, nudge));
    assert!(!rest.wait(340., frame, 0, nudge));
    assert!(!rest.wait(350., frame, 1, nudge));
    for next in [
        Frame { time: 4.1, ..frame },
        Frame { records: 2, ..frame },
        Frame { selection: Some(4), ..frame },
        Frame { follow: Some(4), ..frame },
        Frame { cursor: Some(1), ..frame },
        Frame { lights_override: Some(crate::ui::lights::FRONT_FOG), ..frame },
        Frame { layers: frame.layers.next_light(), ..frame },
        Frame { layers: frame.layers.with_outside(crate::ui::layers::Outside::Rain), ..frame },
    ] {
        rest.wait(0., frame, 0, nudge);
        rest.wait(300., frame, 0, nudge);
        assert!(rest.wait(310., frame, 0, nudge));
        assert!(!rest.wait(320., next, 0, nudge));
    }
    rest.wait(0., frame, 0, nudge);
    rest.wait(300., frame, 0, nudge);
    assert!(!rest.wait(310., frame, 0, Nudge { right: 1., ..nudge }));
}
