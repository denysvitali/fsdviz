//! Files inside the Swiss registers. The federal cadastre bundles all
//! topics in several languages. Read just its directory and one layer.
use crate::cache::Store;
use crate::Error;
use std::io::{Cursor, Read};

fn short(data: &[u8], at: usize) -> Option<usize> {
    Some(usize::from(u16::from_le_bytes(data.get(at..at + 2)?.try_into().ok()?)))
}

fn long(data: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(data.get(at..at + 4)?.try_into().ok()?))
}

struct Entry {
    offset: usize,
    compressed: usize,
    method: usize,
    crc: u32,
}

impl Entry {
    /// The directory is at the end, before a comment. Offsets in it are
    /// absolute, even when only the last part of the ZIP is here.
    fn find(tail: &[u8], name: &str) -> Option<Self> {
        let end = (0..tail.len().saturating_sub(21)).rev().take(1 << 16).find(|&i| tail[i..].starts_with(b"PK\x05\x06"))?;
        let mut at = end.checked_sub(long(tail, end + 12)? as usize)?;
        for _ in 0..short(tail, end + 10)? {
            if tail.get(at..at + 4)? != b"PK\x01\x02" { return None; }
            let length = short(tail, at + 28)?;
            if tail.get(at + 46..at + 46 + length)? == name.as_bytes() {
                return Some(Self {
                    offset: long(tail, at + 42)? as usize, compressed: long(tail, at + 20)? as usize,
                    method: short(tail, at + 10)?, crc: long(tail, at + 16)?,
                });
            }
            at += 46 + length + short(tail, at + 30)? + short(tail, at + 32)?;
        }
        None
    }

    fn open<'a>(&self, bytes: &'a [u8]) -> Option<Box<dyn Read + 'a>> {
        if !bytes.starts_with(b"PK\x03\x04") { return None; }
        let data = 30 + short(bytes, 26)? + short(bytes, 28)?;
        let data = bytes.get(data..data + self.compressed)?;
        match self.method {
            0 => Some(Box::new(data)),
            8 => Some(Box::new(flate2::read::DeflateDecoder::new(data))),
            _ => None,
        }
    }

    fn read(&self, bytes: &[u8]) -> Option<Cursor<Vec<u8>>> {
        let mut data = Vec::new();
        self.open(bytes)?.read_to_end(&mut data).ok()?;
        let mut crc = flate2::Crc::new();
        crc.update(&data);
        (crc.sum() == self.crc).then(|| Cursor::new(data))
    }
}

pub(super) fn unzip<'a>(zip: &'a [u8], name: &str) -> Option<Box<dyn Read + 'a>> {
    let entry = Entry::find(zip, name)?;
    entry.open(zip.get(entry.offset..)?)
}

pub(super) fn layer(store: &Store, url: &str, base: &str) -> Result<[Cursor<Vec<u8>>; 2], Error> {
    let tail = store.range(url, "bytes=-262144")?;
    let find = |ext| {
        let name = format!("{base}.{ext}");
        Entry::find(&tail, &name).ok_or_else(|| Error(format!("{url}: missing {name}")))
    };
    let (shape, fields) = (find("shp")?, find("dbf")?);
    // The local headers have a 16-bit filename length and extra field length.
    let start = shape.offset.min(fields.offset);
    let end = (shape.offset + shape.compressed).max(fields.offset + fields.compressed) + 30 + 2 * usize::from(u16::MAX);
    let bytes = store.range(url, &format!("bytes={start}-{end}"))?;
    let read = |entry: Entry| {
        bytes.get(entry.offset - start..).and_then(|slice| entry.read(slice)).ok_or_else(|| Error(format!("{url}: corrupt {base}")))
    };
    Ok([read(shape)?, read(fields)?])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_a_file_in_an_archive() {
        // Two stored files, with the first before the byte range we read.
        let entry = |name: &str, data: &str, at: u32| {
            let (n, d) = (name.len() as u16, data.len() as u32);
            let local = [b"PK\x03\x04", &[0; 14][..], &d.to_le_bytes(), &d.to_le_bytes(), &n.to_le_bytes(), &[0; 2], name.as_bytes(), data.as_bytes()].concat();
            let mut crc = flate2::Crc::new();
            crc.update(data.as_bytes());
            let central = [b"PK\x01\x02", &[0; 12][..], &crc.sum().to_le_bytes(), &d.to_le_bytes(), &d.to_le_bytes(), &n.to_le_bytes(), &[0; 12], &at.to_le_bytes(), name.as_bytes()].concat();
            (local, central)
        };
        let (a, ca) = entry("a", "xx", 0);
        let (b, cb) = entry("b.csv", "hello", a.len() as u32);
        let start = (a.len() + b.len()) as u32;
        let size = (ca.len() as u32 + cb.len() as u32).to_le_bytes();
        let zip = [a, b, ca, cb, b"PK\x05\x06".to_vec(), vec![0; 4], vec![2, 0, 2, 0], size.to_vec(), start.to_le_bytes().to_vec(), vec![0; 2]].concat();
        let mut text = String::new();
        unzip(&zip, "b.csv").unwrap().read_to_string(&mut text).unwrap();
        assert_eq!(text, "hello");
        assert!(unzip(&zip, "c").is_none());

        let entry = Entry::find(&zip[start as usize..], "b.csv").unwrap();
        let mut bytes = zip[entry.offset..start as usize].to_vec();
        assert_eq!(entry.read(&bytes).unwrap().into_inner(), b"hello");
        *bytes.last_mut().unwrap() ^= 1;
        assert!(entry.read(&bytes).is_none());
        assert!(entry.read(&bytes[..8]).is_none());
        assert!(Entry::find(&zip[start as usize + 1..], "b.csv").is_none());
    }
}
