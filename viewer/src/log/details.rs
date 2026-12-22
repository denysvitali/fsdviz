//! APE inspector packet details, decoded on demand (the TypeScript
//! `Details` records). The payload readers in `decode` and `ape` write into
//! a [`Sink`]: while loading it is [`Skip`], which compiles the labels and
//! values away and keeps only the checks that decide a packet's status.
use std::borrow::Cow;

use super::decode;
use super::model::{Log, Status};

#[derive(Clone, Debug, PartialEq)]
pub enum Value {
    Num(f64),
    Text(String),
    Nums(Vec<f64>),
    /// Signed samples such as the trajectory (`ape::forecast` layout).
    I16(Vec<i16>),
    /// Scores and offsets the TypeScript reader kept as Float32Array.
    F32(Vec<f32>),
    U8(Vec<u8>),
    U16(Vec<u16>),
}

/// Ordered (label, value) pairs.
pub type Details = Vec<(Cow<'static, str>, Value)>;

/// Where payload readers put details.
pub trait Sink {
    /// False for [`Skip`]: callers build labels and values only when true.
    const ON: bool;
    fn put(&mut self, label: Cow<'static, str>, value: Value);
}

/// Discards details (loading).
pub struct Skip;

impl Sink for Skip {
    const ON: bool = false;
    fn put(&mut self, _: Cow<'static, str>, _: Value) {}
}

impl Sink for Details {
    const ON: bool = true;
    fn put(&mut self, label: Cow<'static, str>, value: Value) {
        self.push((label, value));
    }
}

/// Typed helpers: every argument is already computed (and its fallible
/// reads done), so skipping costs nothing beyond the reads themselves.
pub(crate) trait Put: Sink {
    fn num(&mut self, label: &'static str, v: impl Into<f64>) {
        if Self::ON {
            self.put(label.into(), Value::Num(v.into()));
        }
    }
    fn text(&mut self, label: &'static str, v: &str) {
        if Self::ON {
            self.put(label.into(), Value::Text(v.to_owned()));
        }
    }
    fn text_with(&mut self, label: &'static str, v: impl FnOnce() -> String) {
        if Self::ON {
            self.put(label.into(), Value::Text(v()));
        }
    }
    fn nums(&mut self, label: &'static str, v: &[f64]) {
        if Self::ON {
            self.put(label.into(), Value::Nums(v.to_vec()));
        }
    }
    fn nums_with(&mut self, label: &'static str, v: impl FnOnce() -> Vec<f64>) {
        if Self::ON {
            self.put(label.into(), Value::Nums(v()));
        }
    }
    fn value_with(&mut self, label: impl FnOnce() -> String, v: impl FnOnce() -> Value) {
        if Self::ON {
            self.put(label().into(), v());
        }
    }
    fn value(&mut self, label: &'static str, v: impl FnOnce() -> Value) {
        if Self::ON {
            self.put(label.into(), v());
        }
    }
}

impl<S: Sink> Put for S {}

/// One packet as the inspector shows it.
#[derive(Clone, Debug, PartialEq)]
pub struct Inspection {
    pub time: f64,
    pub status: Status,
    /// Envelope fields 0 and 3 (µs ticks), when present.
    pub sequence: Option<u64>,
    pub ticks: Option<u64>,
    pub details: Details,
}

impl Log {
    /// Decodes packet `index` of message type `id` from its record bytes
    /// (`record.len() == packet.size()`, read at `packet.offset()`).
    pub fn inspect(&self, id: u8, index: usize, record: &[u8]) -> Result<Inspection, String> {
        let channel = self.channel(id).ok_or("No such message type")?;
        let packet = channel.packets.get(index).ok_or("No such packet")?;
        if record.len() != packet.size() {
            return Err("Record size mismatch".into());
        }
        let mut scratch = vec![];
        let b = decode::record_payload(record, &mut scratch)?;
        let (sequence, ticks) = decode::envelope(b);
        let details = match packet.status() {
            Status::Empty => vec![("Payload".into(), Value::Text("No fields present".into()))],
            Status::Unsupported => vec![("Payload".into(), Value::Text("Unsupported layout".into()))],
            Status::Read => {
                let pose = self
                    .park_poses
                    .binary_search_by_key(&(index as u32), |p| p.0)
                    .ok()
                    .map(|i| self.park_poses[i].1);
                decode::details(b, packet.time, pose)
                    .unwrap_or_else(|| vec![("Payload".into(), Value::Text("Unsupported layout".into()))])
            }
        };
        Ok(Inspection { time: packet.time, status: packet.status(), sequence, ticks, details })
    }

    /// [`Log::inspect`] for a file held in memory.
    pub fn inspect_file(&self, file: &[u8], id: u8, index: usize) -> Result<Inspection, String> {
        let p = self.channel(id).and_then(|c| c.packets.get(index)).ok_or("No such packet")?;
        let b = super::block::lookup(&self.blocks, p.offset()).ok_or("Unknown block")?;
        let start = b.physical as usize;
        let data = b.expand(file.get(start..start + b.stored).ok_or("Block outside the file")?)?;
        self.inspect(id, index, b.record(&data, p.offset(), p.size())?)
    }
}

/// JavaScript number formatting used in detail texts.
pub mod js {
    /// Decimal digits and exponent of |x| rounded to `digits` significant
    /// digits, ties away from zero like `toPrecision`.
    fn significant(x: f64, digits: usize) -> (Vec<u8>, i32) {
        // f32-derived values have short exact expansions; 80 digits cover them.
        let s = format!("{:.80e}", x.abs());
        let (mantissa, exp) = s.split_once('e').unwrap();
        let mut exp: i32 = exp.parse().unwrap();
        let all: Vec<u8> = mantissa.bytes().filter(u8::is_ascii_digit).map(|b| b - b'0').collect();
        let mut d = all[..digits].to_vec();
        if all[digits] >= 5 {
            let mut i = digits;
            loop {
                if i == 0 {
                    d.insert(0, 1);
                    d.pop();
                    exp += 1;
                    break;
                }
                i -= 1;
                if d[i] == 9 {
                    d[i] = 0;
                } else {
                    d[i] += 1;
                    break;
                }
            }
        }
        (d, exp)
    }

    fn sign(x: f64) -> &'static str {
        if x < 0.0 {
            "-"
        } else {
            ""
        }
    }

    /// `Number.prototype.toPrecision(p)` for finite numbers.
    pub fn to_precision(x: f64, p: usize) -> String {
        if !x.is_finite() {
            return format!("{x}");
        }
        if x == 0.0 {
            return if p > 1 { format!("0.{}", "0".repeat(p - 1)) } else { "0".into() };
        }
        let (d, e) = significant(x, p);
        let digits: String = d.iter().map(|&c| (c + b'0') as char).collect();
        if e < -6 || e >= p as i32 {
            let tail = if p > 1 { format!(".{}", &digits[1..]) } else { String::new() };
            return format!("{}{}{tail}e{}{}", sign(x), &digits[..1], if e < 0 { "-" } else { "+" }, e.abs());
        }
        if e >= 0 {
            let int = e as usize + 1;
            if int == p {
                format!("{}{digits}", sign(x))
            } else {
                format!("{}{}.{}", sign(x), &digits[..int], &digits[int..])
            }
        } else {
            format!("{}0.{}{digits}", sign(x), "0".repeat((-e - 1) as usize))
        }
    }

    /// `Number.prototype.toFixed(n)` for |x| < 1e21.
    pub fn to_fixed(x: f64, n: usize) -> String {
        let s = format!("{:.80}", x.abs());
        let (int, frac) = s.split_once('.').unwrap();
        let mut d: Vec<u8> = int.bytes().chain(frac.bytes().take(n)).map(|b| b - b'0').collect();
        if frac.as_bytes()[n] >= b'5' {
            let mut i = d.len();
            loop {
                if i == 0 {
                    d.insert(0, 1);
                    break;
                }
                i -= 1;
                if d[i] == 9 {
                    d[i] = 0;
                } else {
                    d[i] += 1;
                    break;
                }
            }
        }
        let digits: String = d.iter().map(|&c| (c + b'0') as char).collect();
        let (i, f) = digits.split_at(digits.len() - n);
        // JavaScript keeps the sign of negatives that round to zero ("-0.0").
        let s = sign(x);
        if n == 0 {
            format!("{s}{i}")
        } else {
            format!("{s}{i}.{f}")
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        #[test]
        fn matches_javascript() {
            assert_eq!(to_precision(0.123456, 5), "0.12346");
            assert_eq!(to_precision(1.03125, 5), "1.0313");
            assert_eq!(to_precision(123456.0, 5), "1.2346e+5");
            assert_eq!(to_precision(12345.0, 5), "12345");
            assert_eq!(to_precision(-0.0000012345, 5), "-0.0000012345");
            assert_eq!(to_precision(1.0e-7, 5), "1.0000e-7");
            assert_eq!(to_precision(99999.9, 5), "1.0000e+5");
            assert_eq!(to_precision(0.0, 5), "0.0000");
            assert_eq!(to_fixed(0.25, 1), "0.3");
            assert_eq!(to_fixed(-0.25, 1), "-0.3");
            assert_eq!(to_fixed(-0.01, 1), "-0.0");
            assert_eq!(to_fixed(9.96, 1), "10.0");
            assert_eq!(to_fixed(3.0, 1), "3.0");
        }
    }
}
