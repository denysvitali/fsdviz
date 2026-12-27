//! Content-addressed objects: a message, compressed, named by its hash.
//! Reading treats the bytes as hostile.
use crate::proto::Object;
use prost::Message;
use sha2::{Digest, Sha256};
use std::io::Read;

/// The most one object may take, stored and decompressed. Protobuf can grow a
/// few bytes into a struct, so this bounds memory only within a factor. The
/// hash is what vouches for the content.
pub const MAX_SIZE: u32 = 16 << 20;
pub const MAX_RAW: u32 = 64 << 20;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Larger than it claims to be or than any object may be.
    Size,
    Hash,
    Compression,
    Protobuf,
    /// Decoded, but its contents contradict themselves.
    Content(&'static str),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        match self {
            Self::Size => write!(f, "wrong size"),
            Self::Hash => write!(f, "wrong hash"),
            Self::Compression => write!(f, "broken compression"),
            Self::Protobuf => write!(f, "broken protobuf"),
            Self::Content(what) => write!(f, "invalid {what}"),
        }
    }
}

impl std::error::Error for Error {}

pub fn hash(bytes: &[u8]) -> [u8; 32] {
    Sha256::digest(bytes).into()
}

pub fn hex(hash: &[u8]) -> String {
    hash.iter().map(|b| format!("{b:02x}")).collect()
}

impl Object {
    /// Relative to the root of the map store.
    pub fn path(&self) -> String {
        let name = hex(&self.sha256);
        format!("objects/{}/{name}", name.get(..2).unwrap_or_default())
    }

    pub fn valid(&self) -> bool {
        self.sha256.len() == 32 && (1..=MAX_SIZE).contains(&self.size) && self.raw <= MAX_RAW
    }

    /// Checks the bytes against this reference and decodes them.
    pub fn open<M: Message + Default>(&self, bytes: &[u8]) -> Result<M, Error> {
        M::decode(&self.unpack(bytes)?[..]).map_err(|_| Error::Protobuf)
    }

    /// The first half of [`Self::open`], and most of its work.
    pub fn unpack(&self, bytes: &[u8]) -> Result<Vec<u8>, Error> {
        if !self.valid() || bytes.len() != self.size as usize {
            return Err(Error::Size);
        }
        if hash(bytes)[..] != self.sha256[..] {
            return Err(Error::Hash);
        }
        let mut raw = Vec::with_capacity(self.raw as usize + 1);
        let decoder = ruzstd::decoding::StreamingDecoder::new(bytes).map_err(|_| Error::Compression)?;
        decoder.take(u64::from(self.raw) + 1).read_to_end(&mut raw).map_err(|_| Error::Compression)?;
        if raw.len() != self.raw as usize {
            return Err(Error::Size);
        }
        Ok(raw)
    }
}

/// Compresses a message. The same message always gives the same bytes.
#[cfg(any(feature = "write", test))]
pub fn seal(message: &impl Message) -> (Object, Vec<u8>) {
    let raw = message.encode_to_vec();
    let bytes = zstd::bulk::compress(&raw, 19).expect("compressing memory");
    assert!(raw.len() <= MAX_RAW as usize && bytes.len() <= MAX_SIZE as usize, "object too large: {} bytes", raw.len());
    (Object { sha256: hash(&bytes).to_vec(), size: bytes.len() as u32, raw: raw.len() as u32 }, bytes)
}

/// The name of a snapshot: a prefix of its hash.
pub fn snapshot_id(bytes: &[u8]) -> String {
    hex(&hash(bytes)[..10])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::proto::{RenderTile, TileIndex};

    #[test]
    fn rejects_whatever_does_not_match_the_reference() {
        let tile = RenderTile { z: 16, x: 34397, y: 23314, base_cm: 27_200, ..Default::default() };
        let (object, bytes) = seal(&tile);
        assert_eq!(object.open::<RenderTile>(&bytes), Ok(tile.clone()));
        assert_eq!(seal(&tile), (object.clone(), bytes.clone()));
        let mut bad = bytes.clone();
        bad[5] ^= 1;
        assert_eq!(object.open::<RenderTile>(&bad), Err(Error::Hash));
        assert_eq!(object.open::<RenderTile>(&bytes[1..]), Err(Error::Size));
        let lying = Object { raw: object.raw - 1, ..object.clone() };
        assert_eq!(lying.open::<RenderTile>(&bytes), Err(Error::Size));
        let huge = Object { raw: MAX_RAW + 1, ..object };
        assert_eq!(huge.open::<RenderTile>(&bytes), Err(Error::Size));
        let junk = Object { sha256: Sha256::digest(b"junk").to_vec(), size: 4, raw: 9 };
        assert_eq!(junk.open::<TileIndex>(b"junk"), Err(Error::Compression));
    }
}
