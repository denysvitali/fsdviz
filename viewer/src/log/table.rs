//! Minimal FlatBuffers table reader for UISV messages (port of table.ts).
//! Every accessor is bounds-checked and returns `None` on malformed input.

#[derive(Clone, Copy)]
pub struct Table<'a> {
    pub d: &'a [u8],
    pub p: usize,
}

fn u16_at(d: &[u8], p: usize) -> Option<u16> {
    Some(u16::from_le_bytes(d.get(p..p + 2)?.try_into().ok()?))
}
fn u32_at(d: &[u8], p: usize) -> Option<u32> {
    Some(u32::from_le_bytes(d.get(p..p + 4)?.try_into().ok()?))
}

impl<'a> Table<'a> {
    /// The root table of a FlatBuffer.
    pub fn root(d: &'a [u8]) -> Option<Self> {
        let p = u32_at(d, 0)? as usize;
        (p < d.len()).then_some(Table { d, p })
    }

    fn vtable(&self) -> Option<usize> {
        let soff = i32::from_le_bytes(self.d.get(self.p..self.p + 4)?.try_into().ok()?);
        usize::try_from(self.p as i64 - soff as i64).ok()
    }

    /// Absolute position of field `j`, or `None` when absent (default value).
    pub fn field(&self, j: usize) -> Option<usize> {
        let v = self.vtable()?;
        let off = 4 + j * 2;
        if off >= u16_at(self.d, v)? as usize {
            return None;
        }
        match u16_at(self.d, v + off)? {
            0 => None,
            delta => Some(self.p + delta as usize),
        }
    }

    pub fn has(&self, j: usize) -> bool {
        self.field(j).is_some()
    }

    fn deref(&self, p: usize) -> Option<usize> {
        let target = p.checked_add(u32_at(self.d, p)? as usize)?;
        (target < self.d.len()).then_some(target)
    }

    pub fn u8(&self, j: usize) -> u8 {
        self.field(j).and_then(|p| self.d.get(p).copied()).unwrap_or(0)
    }
    pub fn u16(&self, j: usize) -> u16 {
        self.field(j).and_then(|p| u16_at(self.d, p)).unwrap_or(0)
    }
    pub fn u32(&self, j: usize) -> u32 {
        self.field(j).and_then(|p| u32_at(self.d, p)).unwrap_or(0)
    }
    pub fn i32(&self, j: usize) -> i32 {
        self.u32(j) as i32
    }
    pub fn u64(&self, j: usize) -> Option<u64> {
        let p = self.field(j)?;
        Some(u64::from_le_bytes(self.d.get(p..p + 8)?.try_into().ok()?))
    }

    /// A float32 at an absolute position; rejects non-finite or > 1e6 values
    /// like the TypeScript reader's coordinate check.
    pub fn f32_at(&self, p: usize) -> Option<f32> {
        let n = f32::from_le_bytes(self.d.get(p..p + 4)?.try_into().ok()?);
        (n.is_finite() && n.abs() <= 1e6).then_some(n)
    }
    pub fn f64_at(&self, p: usize) -> Option<f64> {
        Some(f64::from_le_bytes(self.d.get(p..p + 8)?.try_into().ok()?))
    }
    pub fn i16_at(&self, p: usize) -> Option<i16> {
        Some(i16::from_le_bytes(self.d.get(p..p + 2)?.try_into().ok()?))
    }
    pub fn u16_at(&self, p: usize) -> Option<u16> {
        u16_at(self.d, p)
    }
    pub fn u32_at(&self, p: usize) -> Option<u32> {
        u32_at(self.d, p)
    }
    /// A float32 without the coordinate check (TypeScript `getFloat32`).
    pub fn f32_raw_at(&self, p: usize) -> Option<f32> {
        Some(f32::from_le_bytes(self.d.get(p..p + 4)?.try_into().ok()?))
    }
    pub fn i32_at(&self, p: usize) -> Option<i32> {
        Some(self.u32_at(p)? as i32)
    }
    pub fn u64_at(&self, p: usize) -> Option<u64> {
        Some(u64::from_le_bytes(self.d.get(p..p + 8)?.try_into().ok()?))
    }
    /// A big-endian u32 (packed RGBA colours).
    pub fn u32_be_at(&self, p: usize) -> Option<u32> {
        Some(u32::from_be_bytes(self.d.get(p..p + 4)?.try_into().ok()?))
    }
    /// The table's inline size from its vtable (bytes from `p`).
    pub fn inline_size(&self) -> Option<usize> {
        Some(u16_at(self.d, self.vtable()? + 2)? as usize)
    }
    /// Field `j` as float32 (0 when absent, `None` when invalid).
    pub fn f32(&self, j: usize) -> Option<f32> {
        match self.field(j) {
            Some(p) => self.f32_at(p),
            None => Some(0.0),
        }
    }

    /// A vector field: (first element position, count). Rejects counts above
    /// `limit` and vectors running past the buffer.
    pub fn vector(&self, j: usize, stride: usize, limit: usize) -> Option<(usize, usize)> {
        let p = self.deref(self.field(j)?)?;
        let count = u32_at(self.d, p)? as usize;
        (count <= limit && p + 4 + stride * count <= self.d.len()).then_some((p + 4, count))
    }

    pub fn bytes(&self, j: usize, limit: usize) -> Option<&'a [u8]> {
        let (start, count) = self.vector(j, 1, limit)?;
        self.d.get(start..start + count)
    }

    pub fn str(&self, j: usize) -> Option<&'a str> {
        core::str::from_utf8(self.bytes(j, 4096)?).ok()
    }

    pub fn child(&self, j: usize) -> Option<Table<'a>> {
        Some(Table { d: self.d, p: self.deref(self.field(j)?)? })
    }

    /// Tables in a vector of tables (empty when absent; at most 512).
    pub fn children(&self, j: usize) -> impl Iterator<Item = Table<'a>> + 'a {
        let d = self.d;
        let (start, count) = self.vector(j, 4, 512).unwrap_or((0, 0));
        (0..count).filter_map(move |i| {
            let p = start + 4 * i;
            Some(Table { d, p: p.checked_add(u32_at(d, p)? as usize)?.min(d.len()) })
        })
    }

    /// Like [`Table::children`], but a present field holding an invalid
    /// vector is an error instead of an empty list (TypeScript `children`).
    pub fn try_children(&self, j: usize) -> Option<impl Iterator<Item = Table<'a>> + 'a> {
        let d = self.d;
        let (start, count) = if self.has(j) { self.vector(j, 4, 512)? } else { (0, 0) };
        // The vector check keeps every offset slot readable.
        Some((0..count).map(move |i| {
            let p = start + 4 * i;
            Table { d, p: p.saturating_add(u32_at(d, p).unwrap_or(0) as usize).min(d.len()) }
        }))
    }

    /// A field that, when present, must be an empty vector.
    pub fn empty_vector(&self, j: usize) -> Option<()> {
        if self.has(j) {
            self.vector(j, 1, 0)?;
        }
        Some(())
    }

    /// A short name (at most 128 bytes), decoded leniently like `TextDecoder`.
    pub fn name(&self, j: usize) -> Option<std::borrow::Cow<'a, str>> {
        let (start, count) = self.vector(j, 1, 128)?;
        let bytes = &self.d[start..start + count];
        Some(String::from_utf8_lossy(bytes.strip_prefix(b"\xef\xbb\xbf").unwrap_or(bytes)))
    }

    /// Present fields as a set, without allocating; `None` for a malformed
    /// vtable (the same check as [`Table::fields`]).
    pub fn field_set(&self) -> Option<FieldSet> {
        let v = self.vtable()?;
        let bytes = u16_at(self.d, v)? as usize;
        if bytes < 4 || bytes % 2 == 1 || v + bytes > self.d.len() {
            return None;
        }
        let mut set = FieldSet::default();
        for j in 0..(bytes - 4) / 2 {
            if u16_at(self.d, v + 4 + 2 * j)? != 0 {
                set.insert(j);
            }
        }
        Some(set)
    }

    /// Indices of present fields; `None` for a malformed vtable.
    pub fn fields(&self) -> Option<Vec<usize>> {
        let v = self.vtable()?;
        let bytes = u16_at(self.d, v)? as usize;
        if bytes < 4 || bytes % 2 == 1 || v + bytes > self.d.len() {
            return None;
        }
        Some((0..(bytes - 4) / 2).filter(|&j| self.has(j)).collect())
    }
}

/// Field indices 0–255 as a bit set; any higher field only sets `high`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FieldSet {
    bits: [u64; 4],
    pub high: bool,
}

impl FieldSet {
    pub fn insert(&mut self, j: usize) {
        match self.bits.get_mut(j / 64) {
            Some(w) => *w |= 1 << (j % 64),
            None => self.high = true,
        }
    }
    pub fn has(&self, j: usize) -> bool {
        self.bits.get(j / 64).is_some_and(|w| w >> (j % 64) & 1 == 1)
    }
    pub fn is_empty(&self) -> bool {
        !self.high && self.bits.iter().all(|&w| w == 0)
    }
    /// Whether any of `ids` is present.
    pub fn any(&self, ids: &[usize]) -> bool {
        ids.iter().any(|&j| self.has(j))
    }
    /// Reject unknown extension fields even when their index exceeds the bit set.
    pub fn only(&self, ids: &[usize]) -> bool {
        let mut rest = *self;
        for &id in ids {
            if let Some(word) = rest.bits.get_mut(id / 64) { *word &= !(1 << (id % 64)); }
        }
        rest.is_empty()
    }
}

#[cfg(test)]
pub(crate) mod build {
    //! A tiny FlatBuffer writer for tests: one table with scalar fields.
    pub fn table(fields: &[(usize, &[u8])]) -> Vec<u8> {
        let slots = fields.iter().map(|f| f.0 + 1).max().unwrap_or(0);
        let vt_len = 4 + 2 * slots;
        let mut body = vec![0u8; 4];
        let mut offsets = vec![0u16; slots];
        for (j, bytes) in fields {
            offsets[*j] = body.len() as u16;
            body.extend_from_slice(bytes);
        }
        let mut out = vec![0u8; 4]; // root offset
        let vt = out.len();
        out.extend_from_slice(&(vt_len as u16).to_le_bytes());
        out.extend_from_slice(&(body.len() as u16).to_le_bytes());
        for o in offsets {
            out.extend_from_slice(&o.to_le_bytes());
        }
        let p = out.len();
        out[0..4].copy_from_slice(&(p as u32).to_le_bytes());
        body[0..4].copy_from_slice(&((p - vt) as i32).to_le_bytes());
        out.extend_from_slice(&body);
        out
    }

    /// A field value for [`Tab`]: inline bytes (scalars, structs) or an
    /// offset to a child written after the table.
    pub enum F {
        Inline(Vec<u8>),
        Table(Tab),
        /// A vector: element count and the packed little-endian elements.
        Vector(usize, Vec<u8>),
        Tables(Vec<Tab>),
    }

    /// A table under construction: `(field index, value)` pairs.
    #[derive(Default)]
    pub struct Tab(pub Vec<(usize, F)>);

    impl Tab {
        pub fn new() -> Self {
            Self::default()
        }
        pub fn raw(mut self, j: usize, bytes: &[u8]) -> Self {
            self.0.push((j, F::Inline(bytes.to_vec())));
            self
        }
        pub fn u8(self, j: usize, v: u8) -> Self {
            self.raw(j, &[v])
        }
        pub fn u16(self, j: usize, v: u16) -> Self {
            self.raw(j, &v.to_le_bytes())
        }
        pub fn u32(self, j: usize, v: u32) -> Self {
            self.raw(j, &v.to_le_bytes())
        }
        pub fn u64(self, j: usize, v: u64) -> Self {
            self.raw(j, &v.to_le_bytes())
        }
        pub fn f32(self, j: usize, v: f32) -> Self {
            self.raw(j, &v.to_le_bytes())
        }
        /// An inline struct of float32s.
        pub fn f32s(self, j: usize, v: &[f32]) -> Self {
            let b: Vec<u8> = v.iter().flat_map(|x| x.to_le_bytes()).collect();
            self.raw(j, &b)
        }
        pub fn f64s(self, j: usize, v: &[f64]) -> Self {
            let b: Vec<u8> = v.iter().flat_map(|x| x.to_le_bytes()).collect();
            self.raw(j, &b)
        }
        pub fn table(mut self, j: usize, t: Tab) -> Self {
            self.0.push((j, F::Table(t)));
            self
        }
        pub fn tables(mut self, j: usize, t: Vec<Tab>) -> Self {
            self.0.push((j, F::Tables(t)));
            self
        }
        /// A vector of `count` elements packed in `bytes`.
        pub fn vector(mut self, j: usize, count: usize, bytes: Vec<u8>) -> Self {
            self.0.push((j, F::Vector(count, bytes)));
            self
        }
        pub fn str(self, j: usize, s: &str) -> Self {
            let n = s.len();
            self.vector(j, n, s.as_bytes().to_vec())
        }
    }

    /// Writes `t` at the end of `out`, returning its position. Children
    /// follow their parent, so every uoffset points forward.
    fn write(out: &mut Vec<u8>, t: &Tab) -> usize {
        let slots = t.0.iter().map(|f| f.0 + 1).max().unwrap_or(0);
        let mut body = vec![0u8; 4];
        let mut offsets = vec![0u16; slots];
        for (j, f) in &t.0 {
            offsets[*j] = body.len() as u16;
            match f {
                F::Inline(b) => body.extend_from_slice(b),
                _ => body.extend_from_slice(&[0; 4]),
            }
        }
        let vt = out.len();
        out.extend_from_slice(&((4 + 2 * slots) as u16).to_le_bytes());
        out.extend_from_slice(&(body.len() as u16).to_le_bytes());
        for o in &offsets {
            out.extend_from_slice(&o.to_le_bytes());
        }
        let p = out.len();
        body[0..4].copy_from_slice(&((p - vt) as i32).to_le_bytes());
        out.extend_from_slice(&body);
        for (j, f) in &t.0 {
            let slot = p + offsets[*j] as usize;
            let target = match f {
                F::Inline(_) => continue,
                F::Table(c) => write(out, c),
                F::Vector(n, b) => {
                    let v = out.len();
                    out.extend_from_slice(&(*n as u32).to_le_bytes());
                    out.extend_from_slice(b);
                    v
                }
                F::Tables(list) => {
                    let v = out.len();
                    out.extend_from_slice(&(list.len() as u32).to_le_bytes());
                    out.resize(v + 4 + 4 * list.len(), 0);
                    for (i, c) in list.iter().enumerate() {
                        let at = write(out, c);
                        let s = v + 4 + 4 * i;
                        out[s..s + 4].copy_from_slice(&((at - s) as u32).to_le_bytes());
                    }
                    v
                }
            };
            out[slot..slot + 4].copy_from_slice(&((target - slot) as u32).to_le_bytes());
        }
        p
    }

    /// A finished buffer with `t` as root and an optional file identifier.
    pub fn finish(t: &Tab, ident: Option<&[u8; 4]>) -> Vec<u8> {
        let mut out = vec![0u8; 4];
        if let Some(id) = ident {
            out.extend_from_slice(id);
        }
        let p = write(&mut out, t);
        out[0..4].copy_from_slice(&(p as u32).to_le_bytes());
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_present_and_default_fields() {
        let b = build::table(&[(1, &[42]), (3, &7u32.to_le_bytes()), (4, &1.5f32.to_le_bytes())]);
        let t = Table::root(&b).unwrap();
        assert_eq!(t.u8(1), 42);
        assert_eq!(t.u8(0), 0);
        assert_eq!(t.u32(3), 7);
        assert_eq!(t.f32(4), Some(1.5));
        assert_eq!(t.fields(), Some(vec![1, 3, 4]));
        assert_eq!(t.field(9), None);
    }

    #[test]
    fn allowed_fields_reject_unlisted_and_high_extensions() {
        let mut f = FieldSet::default();
        f.insert(27);
        assert!(f.only(&[25, 27, 28]));
        assert!(!f.only(&[25, 28]));
        f.insert(256);
        assert!(!f.only(&[25, 27, 28]));
    }

    #[test]
    fn malformed_buffers_yield_none() {
        assert!(Table::root(&[1, 2]).is_none());
        let t = Table { d: &[0; 8], p: 6 };
        assert_eq!(t.field(0), None);
        assert_eq!(t.fields(), None);
    }
}
