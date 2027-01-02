//! Exterior car lights: recorded from `;lights=<u8>` source tokens
//! (docs/format.md § Source tokens) or overridden in the replay's Car panel.
//! Bits 0–5 match the low six bits of `Instance::lamps[3]` (`BRAKE` = 0x80,
//! `REVERSE` = 0x40).

pub const DRL: u8 = 1 << 0;
pub const TAIL: u8 = 1 << 1;
pub const LOW_BEAM: u8 = 1 << 2;
pub const HIGH_BEAM: u8 = 1 << 3;
pub const FRONT_FOG: u8 = 1 << 4;
pub const REAR_FOG: u8 = 1 << 5;

/// Bits carried by `;lights=` and the Car panel (below REVERSE and BRAKE).
pub const MASK: u8 = DRL | TAIL | LOW_BEAM | HIGH_BEAM | FRONT_FOG | REAR_FOG;

/// Fallback for recordings and controllers without `;lights=`.
pub const DEFAULT: u8 = DRL | TAIL | LOW_BEAM;

/// Toggle order and labels, indexed by bit.
pub const LIGHTS: [&str; 6] = [
    "Daytime running lights",
    "Parking & tail lights",
    "Low beams",
    "High beams",
    "Front fog lights",
    "Rear fog lights",
];

const SHORT: [&str; 6] = ["DRL", "Tail", "Low beam", "High beam", "Front fog", "Rear fog"];

/// Bit `i` of `mask` is on.
pub fn is_on(mask: u8, i: usize) -> bool {
    mask & (1 << i) != 0
}

/// Flips bit `i`.
pub fn toggle(mask: u8, i: usize) -> u8 {
    (mask ^ (1 << i)) & MASK
}

/// The lights to draw: off when the layer toggle is off, else the user's
/// choice, else the recording's, else the illustrative default.
pub fn effective(chosen: Option<u8>, recorded: Option<u8>, enabled: bool) -> u8 {
    if !enabled {
        0
    } else {
        chosen.or(recorded).unwrap_or(DEFAULT) & MASK
    }
}

/// Short telemetry summary of `mask`, for the expanded Instruments readout.
pub fn describe(mask: u8) -> String {
    let active: Vec<&str> = SHORT.iter().enumerate()
        .filter(|&(i, _)| is_on(mask, i))
        .map(|(_, &name)| name)
        .collect();
    if active.is_empty() {
        "Off".into()
    } else {
        active.join(" · ")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn toggles_each_light_independently_and_stays_below_rear_bits() {
        assert_eq!(MASK, 0x3f);
        assert_eq!(MASK & 0xc0, 0);
        for i in 0..LIGHTS.len() {
            let m = toggle(0, i);
            assert!(is_on(m, i));
            assert_eq!(toggle(m, i), 0);
        }
        let fogs = toggle(toggle(0, 4), 5);
        assert_eq!(fogs, FRONT_FOG | REAR_FOG);
        assert_eq!(describe(fogs), "Front fog · Rear fog");
        assert_eq!(describe(0), "Off");
    }

    #[test]
    fn effective_follows_override_then_recording_then_default() {
        assert_eq!(effective(None, None, true), DEFAULT);
        assert_eq!(effective(None, None, false), 0);
        assert_eq!(effective(None, Some(0), true), 0);
        assert_eq!(effective(None, Some(FRONT_FOG | REAR_FOG), true), FRONT_FOG | REAR_FOG);
        assert_eq!(effective(None, Some(0xff), true), MASK);
        assert_eq!(effective(Some(HIGH_BEAM), Some(DRL), true), HIGH_BEAM);
        assert_eq!(effective(Some(HIGH_BEAM), Some(DRL), false), 0);
    }
}
