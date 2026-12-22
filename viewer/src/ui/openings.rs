//! Body openings the replay's Car controls toggle. A mask uses the
//! `Scene.state` layout of the car's AP pane (`Rig::articulate` in render/wheels.rs): bits 0-6
//! are LF, RF, LR, RR doors, hood, hatch and charge port; the high byte is
//! hatch travel. Park (bit 7) comes from the gear, never from here.

/// Bits an openings mask may carry: everything but Park.
pub const MASK: u16 = !(1 << 7);
const HATCH: usize = 5;

/// Toggle order and labels, indexed by state bit.
pub const OPENINGS: [&str; 7] = [
    "Front left door",
    "Front right door",
    "Rear left door",
    "Rear right door",
    "Frunk",
    "Trunk",
    "Charge port",
];

/// The label for bit `i`: Model Y calls the hatch a liftgate.
pub fn label(i: usize, model: &str) -> &'static str {
    if i == HATCH && model.starts_with("Model Y") {
        "Liftgate"
    } else {
        OPENINGS[i]
    }
}

/// Bit `i` of `mask` is open (the hatch also by travel alone).
pub fn is_open(mask: u16, i: usize) -> bool {
    mask & (1 << i) != 0 || (i == HATCH && mask >> 8 != 0)
}

/// Flips bit `i`. Recorded hatch travel would override the bit in
/// `articulate`, so a toggled hatch drops it and swings fully.
pub fn toggle(mask: u16, i: usize) -> u16 {
    let open = is_open(mask, i);
    let mask = if i == HATCH { mask & 0xff } else { mask };
    (if open { mask & !(1 << i) } else { mask | 1 << i }) & MASK
}

/// The openings to draw: the user's choice, else the recording's.
pub fn effective(chosen: Option<u16>, recorded: u16) -> u16 {
    chosen.unwrap_or(recorded) & MASK
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn toggles_one_opening_and_never_park() {
        let m = toggle(0, 0);
        assert_eq!(m, 1);
        assert!(is_open(m, 0) && !is_open(m, 1));
        assert_eq!(toggle(m, 0), 0);
        assert_eq!(toggle(1 << 7, 6), 1 << 6);
        for i in 0..OPENINGS.len() {
            assert_eq!(toggle(toggle(0, i), i), 0);
        }
    }

    #[test]
    fn hatch_travel_counts_as_open_and_toggling_clears_it() {
        let half = 128 << 8;
        assert!(is_open(half, HATCH));
        assert_eq!(toggle(half | 1, HATCH), 1);
        assert_eq!(toggle(1 << 6, HATCH), 1 << 6 | 1 << HATCH);
    }

    #[test]
    fn choice_overrides_recording_without_park() {
        assert_eq!(effective(None, 3 | 1 << 7), 3);
        assert_eq!(effective(Some(0), 3), 0);
        assert_eq!(effective(Some(1 << 4), 3), 1 << 4);
    }

    #[test]
    fn model_y_names_the_hatch_a_liftgate() {
        assert_eq!(label(HATCH, "Model 3 · Highland"), "Trunk");
        assert_eq!(label(HATCH, "Model Y · Juniper"), "Liftgate");
        assert_eq!(label(4, "Model Y"), "Frunk");
    }
}
