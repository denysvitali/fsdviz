//! Track yaw to scene rotation.
//!
//! UISV track yaw increases clockwise. The firmware meshes face -Z, and a
//! positive rotation around Y turns their noses to the left. Set the whole
//! rotation from this angle every frame (never compose with a previous
//! one: past 90° Euler decompositions flip X and Z by half turns).

/// Rotation around scene Y (radians) for a track yaw.
pub fn track_rotation(yaw: f64) -> f64 {
    -yaw
}

/// The scene direction (x, z) a track with this yaw faces.
pub fn track_forward(yaw: f64) -> [f64; 2] {
    let r = track_rotation(yaw);
    [-r.sin(), -r.cos()]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keeps_a_following_car_aligned_after_crossing_traffic() {
        assert!(track_forward(-1.69)[0] < -0.99);
        assert!(track_forward(-0.035)[1] < -0.99);
        assert!((track_forward(std::f64::consts::FRAC_PI_2)[0] - 1.0).abs() < 1e-9);
    }
}
