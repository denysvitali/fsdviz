//! The traffic shell samples the same lossless nose and tail atlas as
//! trafficFascia.ts. Left and right halves are mirrored on each car.
//! Three car rows and a tractor row, selected per instance in scene.wgsl.

pub const ATLAS: &[u8] = include_bytes!("../../../../assets/traffic-fascia.webp");

#[cfg(all(test, feature = "native"))]
mod tests {
    use super::*;

    #[test]
    fn atlas_has_a_nose_and_tail_for_every_style() {
        let image = image::load_from_memory(ATLAS).unwrap().into_rgba8();
        assert_eq!(image.dimensions(), (1024, 1024));
        for y in (0..1024).step_by(256) {
            for x in [0, 512] {
                let region = image::imageops::crop_imm(&image, x, y, 512, 256).to_image();
                assert!(region.pixels().any(|p| p.0[3] == 255));
                assert!(region.pixels().any(|p| p.0[3] == 0));
            }
        }
    }
}
