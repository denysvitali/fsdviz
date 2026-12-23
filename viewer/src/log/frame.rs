//! Expanded v2 blocks contain complete little-endian records. Each has an
//! i64 Unix ns, u16 source length, u32 payload length and u32 IEEE CRC-32
//! over the first 14 bytes + source + payload.
const HEAD: usize = 18;
/// Matches the recorder's limits: sources are short, payloads under 16 MiB.
pub const MAX_SOURCE: usize = 255;
pub const MAX_PAYLOAD: usize = 16 * 1024 * 1024;

// Eight lookup tables advance the reflected IEEE CRC by a word pair.
static TABLE: [[u32; 256]; 8] = {
    let mut table = [[0; 256]; 8];
    let mut i = 0;
    while i < 256 {
        let mut c = i as u32;
        let mut k = 0;
        while k < 64 {
            c = (c >> 1) ^ if c & 1 != 0 { 0xedb8_8320 } else { 0 };
            if k % 8 == 7 {
                table[k / 8][i] = c;
            }
            k += 1;
        }
        i += 1;
    }
    table
};

fn crc(mut c: u32, data: &[u8]) -> u32 {
    // Native feeds large JPEG and raster packets through this path every tick.
    #[cfg(feature = "native")]
    if data.len() >= 128 {
        let mut h = crc32fast::Hasher::new_with_initial(!c);
        h.update(data);
        return !h.finalize();
    }
    let mut blocks = data.chunks_exact(8);
    for b in &mut blocks {
        let a = (c ^ u32::from_le_bytes([b[0], b[1], b[2], b[3]])).to_le_bytes();
        c = TABLE[7][a[0] as usize]
            ^ TABLE[6][a[1] as usize]
            ^ TABLE[5][a[2] as usize]
            ^ TABLE[4][a[3] as usize]
            ^ TABLE[3][b[4] as usize]
            ^ TABLE[2][b[5] as usize]
            ^ TABLE[1][b[6] as usize]
            ^ TABLE[0][b[7] as usize];
    }
    for &b in blocks.remainder() {
        c = (c >> 8) ^ TABLE[0][(c as u8 ^ b) as usize];
    }
    c
}

/// IEEE CRC-32 of `data` (for tests and writers).
pub fn crc32(data: &[u8]) -> u32 {
    !crc(!0, data)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Record<'a> {
    /// File offset of the record's header.
    pub offset: u64,
    pub time_ns: i64,
    pub source: &'a [u8],
    pub payload: &'a [u8],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A record header announces sizes beyond the recorder's limits.
    Size { offset: u64 },
    /// The record's checksum doesn't match; replay stops before it.
    Checksum { offset: u64 },
}

/// Incremental framer: `push` chunks as they arrive, then drain `next`.
/// It keeps at most one incomplete record plus the latest chunk. After an
/// error it yields nothing more, like the TypeScript reader.
#[derive(Default)]
pub struct Framer {
    buf: Vec<u8>,
    pos: usize,
    failed: bool,
    /// File offset of `buf[0]`.
    base: u64,
}

impl Framer {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn push(&mut self, bytes: &[u8]) {
        if self.pos > 0 && self.pos * 2 >= self.buf.len() {
            self.buf.drain(..self.pos);
            self.base += self.pos as u64;
            self.pos = 0;
        }
        self.buf.extend_from_slice(bytes);
    }

    /// Buffered bytes not yet framed (an incomplete record).
    pub fn pending(&self) -> usize {
        self.buf.len() - self.pos
    }

    /// Bytes consumed so far (for progress).
    pub fn offset(&self) -> u64 {
        self.base + self.pos as u64
    }

    /// Borrow complete live records directly. Only buffer a split record
    /// and the batch completing it. Drain until None before the next batch.
    #[cfg(any(test, feature = "native", target_arch = "wasm32"))]
    pub(crate) fn next_in<'a, 'b: 'a>(&'a mut self, bytes: &mut &'b [u8]) -> Option<Result<Record<'a>, Error>> {
        if self.failed { return None; }
        if self.pending() != 0 {
            if !bytes.is_empty() { self.push(std::mem::take(bytes)); }
            return self.next();
        }
        let Some(result) = parse(bytes, self.offset()) else {
            if !bytes.is_empty() { self.push(std::mem::take(bytes)); }
            return None;
        };
        match &result {
            Ok(r) => {
                self.base += r.size() as u64;
                *bytes = &bytes[r.size()..];
            }
            Err(_) => self.failed = true,
        }
        Some(result)
    }

    #[allow(clippy::should_implement_trait)] // borrows self per item: not an Iterator
    pub fn next(&mut self) -> Option<Result<Record<'_>, Error>> {
        if self.failed {
            return None;
        }
        let result = parse(&self.buf[self.pos..], self.base + self.pos as u64)?;
        match &result {
            Ok(r) => self.pos += r.size(),
            Err(_) => self.failed = true,
        }
        Some(result)
    }
}

impl Record<'_> {
    pub fn size(&self) -> usize {
        HEAD + self.source.len() + self.payload.len()
    }
}

/// Borrow and verify the next record of a live buffer or a re-read file.
pub(super) fn parse(rest: &[u8], offset: u64) -> Option<Result<Record<'_>, Error>> {
    let r = match parse_in_block(rest, offset)? {
        Ok(r) => r,
        Err(e) => return Some(Err(e)),
    };
    let sum = u32::from_le_bytes(rest[14..HEAD].try_into().unwrap());
    if !crc(crc(!0, &rest[..14]), &rest[HEAD..r.size()]) != sum {
        return Some(Err(Error::Checksum { offset }));
    }
    Some(Ok(r))
}

/// Borrow the next record of an expanded block. The block CRC already covers
/// these bytes, and checking them again took a quarter of the decode time.
pub(crate) fn parse_in_block(rest: &[u8], offset: u64) -> Option<Result<Record<'_>, Error>> {
    if rest.len() < HEAD {
        return None;
    }
    let time_ns = i64::from_le_bytes(rest[0..8].try_into().unwrap());
    let source = u16::from_le_bytes([rest[8], rest[9]]) as usize;
    let payload = u32::from_le_bytes(rest[10..14].try_into().unwrap()) as usize;
    if source > MAX_SOURCE || payload > MAX_PAYLOAD {
        return Some(Err(Error::Size { offset }));
    }
    let end = HEAD + source + payload;
    if rest.len() < end {
        return None;
    }
    Some(Ok(Record { offset, time_ns, source: &rest[HEAD..HEAD + source], payload: &rest[HEAD + source..end] }))
}

#[cfg(test)]
pub(crate) fn encode(out: &mut Vec<u8>, time_ns: i64, source: &[u8], payload: &[u8]) {
    let mut head = Vec::with_capacity(14);
    head.extend_from_slice(&time_ns.to_le_bytes());
    head.extend_from_slice(&(source.len() as u16).to_le_bytes());
    head.extend_from_slice(&(payload.len() as u32).to_le_bytes());
    let sum = !crc(crc(crc(!0, &head), source), payload);
    out.extend_from_slice(&head);
    out.extend_from_slice(&sum.to_le_bytes());
    out.extend_from_slice(source);
    out.extend_from_slice(payload);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_matches_the_ieee_check_value() {
        assert_eq!(crc32(b"123456789"), 0xcbf4_3926);
    }

    #[test]
    fn frames_records_split_across_chunks() {
        let mut file = Vec::new();
        encode(&mut file, 5, b"10.0.0.1:1", b"hello");
        encode(&mut file, 9, b"", &[7; 3000]);
        let mut f = Framer::new();
        let mut got = vec![];
        for chunk in file.chunks(7) {
            f.push(chunk);
            while let Some(r) = f.next() {
                let r = r.unwrap();
                got.push((r.time_ns, r.source.to_vec(), r.payload.len()));
            }
        }
        assert_eq!(got, vec![(5, b"10.0.0.1:1".to_vec(), 5), (9, vec![], 3000)]);
        assert_eq!(f.offset(), file.len() as u64);
    }

    #[test]
    fn live_batches_borrow_whole_frames_and_resume_after_splits() {
        let mut packet = vec![];
        encode(&mut packet, 123, b"sender", &[42; 512]);
        let mut f = Framer::new();
        let mut input = packet.as_slice();
        let first = f.next_in(&mut input).unwrap().unwrap();
        assert_eq!(first.payload.as_ptr(), packet[HEAD + 6..].as_ptr());
        assert!(input.is_empty());
        for split in 1..packet.len() {
            let start = f.offset();
            let mut head = &packet[..split];
            assert!(f.next_in(&mut head).is_none());
            let tail = [&packet[split..], &packet].concat();
            let mut input = tail.as_slice();
            for offset in [start, start + packet.len() as u64] {
                assert_eq!(f.next_in(&mut input).unwrap().unwrap().offset, offset);
            }
            assert!(f.next_in(&mut input).is_none());
            assert_eq!(f.pending(), 0);
        }
        packet[HEAD] ^= 1;
        assert!(f.next_in(&mut packet.as_slice()).unwrap().is_err());
        assert!(f.next_in(&mut packet.as_slice()).is_none());
    }

    #[test]
    fn stops_at_a_bad_checksum_after_the_valid_prefix() {
        let mut file = Vec::new();
        encode(&mut file, 1, b"", b"ok");
        let bad = file.len();
        encode(&mut file, 2, b"", b"no");
        file[bad + 19] ^= 1; // last payload byte
        let mut f = Framer::new();
        f.push(&file);
        assert!(matches!(f.next(), Some(Ok(_))));
        assert_eq!(f.next(), Some(Err(Error::Checksum { offset: bad as u64 })));
        assert_eq!(f.next(), None);
    }
}
