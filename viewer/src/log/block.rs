//! FSDLOG v2 (docs/format.md). Records keep virtual record
//! offsets. The index maps those offsets back to physical blocks for seeks.
use super::frame;
use std::{cell::RefCell, io::Read, rc::Rc};

pub const MAGIC: &[u8; 8] = b"FSDLOG\0\x02";
pub const HEADER: usize = 12;
pub type Index = Rc<RefCell<Vec<Block>>>;

#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug)]
pub struct Block {
    pub physical: u64,
    pub logical: u64,
    pub stored: usize,
    pub size: usize,
    checksum: u32,
}

/// Reuse Zstd tables and the bounded window across blocks. Raw blocks and
/// the live packet path never allocate a decompressor.
#[derive(Default)]
pub(crate) struct Decoder(Option<Box<ruzstd::decoding::FrameDecoder>>);

impl Block {
    pub fn parse(h: &[u8], physical: u64, logical: u64) -> Result<Self, &'static str> {
        let word = |i| u32::from_le_bytes(h[i..i + 4].try_into().unwrap());
        let (stored, size) = (word(0) as usize, word(4) as usize);
        if stored == 0 || stored > size || !(18..=frame::MAX_PAYLOAD + 273).contains(&size) || (stored < size && size > 4 << 20) {
            return Err("Invalid block size");
        }
        Ok(Self {
            physical,
            logical,
            stored,
            size,
            checksum: word(8),
        })
    }

    pub fn expand(&self, data: &[u8]) -> Result<Vec<u8>, &'static str> {
        self.expand_with(data, &mut Decoder::default())
    }

    pub(crate) fn expand_with(&self, data: &[u8], state: &mut Decoder) -> Result<Vec<u8>, &'static str> {
        // read_to_end probes one more byte to detect overlong frames.
        let mut result = Vec::new();
        result.try_reserve_exact(self.size + 1).map_err(|_| "Browser memory limit reached")?;
        if self.stored == self.size {
            result.extend_from_slice(data);
        } else {
            // Require a single segment with the expected content size before
            // letting the decoder allocate its window.
            let invalid = "Invalid Zstd block";
            if data.len() < 9 || data[..4] != [0x28, 0xb5, 0x2f, 0xfd] {
                return Err(invalid);
            }
            let size = match data[4] {
                0x20 => data[5] as usize,
                0x60 => 256 + u16::from_le_bytes([data[5], data[6]]) as usize,
                0xa0 => u32::from_le_bytes(data[5..9].try_into().unwrap()) as usize,
                _ => return Err(invalid),
            };
            if size != self.size {
                return Err(invalid);
            }
            let window = state.0.get_or_insert_with(Box::default);
            let decoder = ruzstd::decoding::StreamingDecoder::new_with_decoder(data, window.as_mut()).map_err(|_| invalid)?;
            decoder
                .take(self.size as u64 + 1)
                .read_to_end(&mut result)
                .map_err(|_| invalid)?;
        }
        if result.len() != self.size || frame::crc32(&result) != self.checksum {
            return Err("Block checksum mismatch");
        }
        Ok(result)
    }

    pub fn record<'a>(&self, data: &'a [u8], offset: u64, len: usize) -> Result<&'a [u8], &'static str> {
        let start = (offset - self.logical) as usize;
        data.get(start..start + len).ok_or("Record outside block")
    }
}

pub fn lookup(index: &Index, offset: u64) -> Option<Block> {
    let blocks = index.borrow();
    let i = blocks.partition_point(|b| b.logical <= offset);
    Some(blocks[i.checked_sub(1)?])
}
