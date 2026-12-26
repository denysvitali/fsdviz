//! Protobuf wire format, for map tiles and the car's map service.
//! Untrusted input: every length is checked and nothing panics.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Malformed(pub &'static str);

type Result<T> = std::result::Result<T, Malformed>;

pub struct Reader<'a> {
    b: &'a [u8],
    pos: usize,
}

impl<'a> Reader<'a> {
    pub fn new(b: &'a [u8]) -> Self {
        Reader { b, pos: 0 }
    }

    pub fn done(&self) -> bool {
        self.pos >= self.b.len()
    }

    pub fn varint(&mut self) -> Result<u64> {
        let mut v = 0u64;
        for shift in (0..64).step_by(7) {
            let byte = *self.b.get(self.pos).ok_or(Malformed("truncated varint"))?;
            self.pos += 1;
            v |= u64::from(byte & 0x7f) << shift;
            if byte & 0x80 == 0 {
                return Ok(v);
            }
        }
        Err(Malformed("varint too long"))
    }

    pub fn take(&mut self, n: usize) -> Result<&'a [u8]> {
        let end = self.pos.checked_add(n).filter(|&e| e <= self.b.len()).ok_or(Malformed("truncated field"))?;
        let s = &self.b[self.pos..end];
        self.pos = end;
        Ok(s)
    }

    /// The bytes of a fixed-width value.
    pub fn fixed<const N: usize>(&mut self) -> Result<[u8; N]> {
        Ok(self.take(N)?.try_into().unwrap_or([0; N]))
    }

    /// The next (field, wire type).
    pub fn key(&mut self) -> Result<(u64, u8)> {
        let k = self.varint()?;
        Ok((k >> 3, (k & 7) as u8))
    }

    pub fn bytes(&mut self) -> Result<&'a [u8]> {
        let n = usize::try_from(self.varint()?).map_err(|_| Malformed("length"))?;
        self.take(n)
    }

    pub fn skip(&mut self, wire: u8) -> Result<()> {
        match wire {
            0 => self.varint().map(drop),
            1 => self.take(8).map(drop),
            2 => self.bytes().map(drop),
            5 => self.take(4).map(drop),
            _ => Err(Malformed("wire type")),
        }
    }

    /// A packed repeated varint field, visited lazily.
    pub fn packed(b: &'a [u8]) -> impl Iterator<Item = Result<u64>> + 'a {
        let mut r = Reader::new(b);
        std::iter::from_fn(move || (!r.done()).then(|| r.varint()))
    }
}

#[cfg(test)]
pub mod build {
    //! Encoders for tests.
    pub fn varint(mut v: u64) -> Vec<u8> {
        let mut out = vec![];
        while v > 0x7f {
            out.push(v as u8 | 0x80);
            v >>= 7;
        }
        out.push(v as u8);
        out
    }

    /// A length-delimited field: text, bytes or a message.
    pub fn nested(field: u64, body: &[u8]) -> Vec<u8> {
        [varint(field << 3 | 2), varint(body.len() as u64), body.to_vec()].concat()
    }
}
