//! The photographs the renderer looks things up in.
use map_render::{Picture, Pictures, PICTURES};
use std::io::Cursor;

/// The files of [`PICTURES`] in their order.
pub fn decode<B: AsRef<[u8]>>(files: &[B]) -> Result<Pictures, String> {
    let all: Vec<Picture> = files.iter().zip(PICTURES).map(|(f, name)| picture(f.as_ref()).map_err(|e| format!("{name}: {e}"))).collect::<Result<_, _>>()?;
    all.try_into().map_err(|a: Vec<_>| format!("{} pictures instead of {}", a.len(), PICTURES.len()))
}

fn picture(file: &[u8]) -> Result<Picture, image_webp::DecodingError> {
    let mut decoder = image_webp::WebPDecoder::new(Cursor::new(file))?;
    let (width, height) = decoder.dimensions();
    let mut bytes = vec![0; decoder.output_buffer_size().unwrap_or_default()];
    decoder.read_image(&mut bytes)?;
    let rgba = if decoder.has_alpha() { bytes } else { bytes.chunks_exact(3).flat_map(|c| [c[0], c[1], c[2], 255]).collect() };
    Ok(Picture { size: [width, height], rgba })
}

/// From the checkout this was built in.
#[cfg(not(target_arch = "wasm32"))]
pub fn local() -> Result<Pictures, String> {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let files: Vec<Vec<u8>> = PICTURES.iter().map(|p| std::fs::read(root.join(p)).map_err(|e| format!("{p}: {e}"))).collect::<Result<_, _>>()?;
    decode(&files)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_checkout_has_every_picture() {
        let all = local().unwrap();
        assert!(all.iter().all(|p| p.rgba.len() as u32 == p.size[0] * p.size[1] * 4));
        assert!(all[0].rgba.chunks(4).any(|c| c[3] == 0));
        assert!(decode(&[[0u8; 4]]).is_err());
    }
}
