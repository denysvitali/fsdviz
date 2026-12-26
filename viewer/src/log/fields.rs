//! On-demand field listing, including structures the renderer filters out.
//! Numbers are wire
//! values, with field names only where the interpretation is known.
use super::{decode, table::Table};
use std::{collections::HashMap, fmt::Write, sync::LazyLock};

type Schema = HashMap<String, HashMap<usize, String>>;
static SCHEMA: LazyLock<Schema> = LazyLock::new(|| {
    serde_json::from_str(include_str!("../../../assets/uisv.json")).expect("UISV layouts")
});
// Firmware enum tables and UI conversions, see docs/signals.md.
static ENUMS: LazyLock<HashMap<String, Vec<String>>> = LazyLock::new(|| {
    serde_json::from_str(include_str!("../../../assets/uisv-enums.json")).expect("UISV enums")
});

pub(crate) fn label(name: &str, j: usize, code: u16) -> Option<&'static str> {
    use super::ape::{BIRDSEYE, GEARS, OBJECTS};
    let i = code as usize;
    let (name, j) = match (name, j) {
        ("42", 1 | 10) => ("Selection", 0),
        ("42", 2 | 11) => ("Selection", 1),
        ("42", 4) => ("42", 3),
        ("57", 0 | 1) => ("57", 3),
        _ => (name, j),
    };
    match (name, j) {
        ("Track", 0) => OBJECTS.get(i).copied(),
        ("1", 0) => GEARS.get(i).copied(),
        ("21", 3) => BIRDSEYE.get(i).copied(),
        ("Static", 0) | ("9", 1 | 2 | 18 | 63) | ("Selection", 0 | 1) | ("42", 3 | 5) | ("57", 3) => ENUMS
            .get(&format!("{name}.{j}"))?
            .get(i)
            .filter(|s| !s.is_empty())
            .map(String::as_str),
        _ => None,
    }
}

const LIMIT: usize = 1 << 20;

pub fn packet_fields(record: &[u8]) -> Result<String, String> {
    let mut scratch = Vec::new();
    let data = decode::record_payload(record, &mut scratch)?;
    let (_, payload, id) = decode::root(data)?;
    let ns = i64::from_le_bytes(record[..8].try_into().unwrap());
    let n = u16::from_le_bytes([record[8], record[9]]) as usize;
    let source = String::from_utf8_lossy(&record[18..18 + n]);
    let mut out = format!("From {source} · {ns} ns\n");
    let name = id.to_string();
    if table(&mut out, payload, &name, &name).is_none() {
        out.push_str(if out.len() >= LIMIT {
            "Field display limit reached"
        } else {
            "Invalid table or field"
        });
    } else if !SCHEMA.contains_key(&name) && payload.fields().is_some_and(|v| !v.is_empty()) {
        out.push_str("Unknown layout · complete UISV bytes\n");
        if raw(&mut out, data).is_none() {
            out.push_str("Field display limit reached");
        }
    }
    Ok(out)
}

fn raw(out: &mut String, data: &[u8]) -> Option<()> {
    for chunk in data.chunks(32) {
        if out.len() >= LIMIT {
            return None;
        }
        out.push(' ');
        for byte in chunk {
            write!(out, " {byte:02x}").ok()?;
        }
        out.push('\n');
    }
    Some(())
}

fn tuple(spec: &str) -> Option<Vec<&str>> {
    // Packed tuples such as i16*3,u16 mean three signed words and one
    // unsigned word. Only the bundled schema supplies types and repeats.
    let mut types = Vec::new();
    for part in spec.split(',') {
        let (kind, repeat) = part.split_once('*').unwrap_or((part, "1"));
        types.extend(std::iter::repeat_n(kind, repeat.parse().ok()?));
    }
    Some(types)
}

fn values(out: &mut String, spec: &str, mut data: &[u8], count: usize) -> Option<()> {
    let types = tuple(spec)?;
    for i in 0..count {
        if out.len() >= LIMIT {
            return None;
        }
        if count > 1 {
            write!(out, "  [{i}]").ok()?;
        }
        for &kind in &types {
            macro_rules! read {
                ($ty:ty) => {{
                    let bytes = data.split_off(..size_of::<$ty>())?.try_into().ok()?;
                    write!(out, "  {}", <$ty>::from_le_bytes(bytes)).ok()?;
                }};
            }
            match kind {
                "u8" => read!(u8),
                "u16" => read!(u16),
                "i16" => read!(i16),
                "u32" => read!(u32),
                "i32" => read!(i32),
                "u64" => read!(u64),
                "i64" => read!(i64),
                "f32" => read!(f32),
                "f64" => read!(f64),
                _ => return None,
            }
        }
        out.push('\n');
    }
    Some(())
}

fn table(out: &mut String, t: Table<'_>, name: &str, path: &str) -> Option<()> {
    let fields = t.fields()?;
    let end = t.p.checked_add(t.inline_size()?)?;
    if fields.len() > 512 || end > t.d.len() || end < t.p + 4 {
        return None;
    }
    if fields.is_empty() {
        writeln!(out, "{path} · empty table").ok()?;
    }
    let mut offsets: Vec<_> = fields.iter().filter_map(|&j| t.field(j)).collect();
    offsets.sort_unstable();
    let slots = SCHEMA.get(name);
    for j in fields {
        if out.len() >= LIMIT {
            return None;
        }
        let p = t.field(j)?;
        if p < t.p + 4 || p >= end {
            return None;
        }
        let next = offsets.partition_point(|&x| x <= p);
        let limit = offsets.get(next).copied().unwrap_or(end);
        let inline = t.d.get(p..limit)?;
        let key = format!("{path}.{j}");
        let spec = slots
            .and_then(|s| s.get(&j))
            .map_or("unknown", String::as_str);
        let (kind, label) = spec.split_once(' ').unwrap_or((spec, ""));
        write!(out, "{key} · ").ok()?;
        if !label.is_empty() {
            write!(out, "{label} · ").ok()?;
        }
        let code = if kind == "u16" {
            t.u16(j)
        } else {
            t.u8(j) as u16
        };
        if let Some(text) = self::label(name, j, code).filter(|_| !kind.starts_with("[]")) {
            writeln!(out, "{kind} · {text}").ok()?;
        } else {
            writeln!(out, "{kind}").ok()?;
        }
        match kind {
            "unknown" => raw(out, inline)?,
            "str" => writeln!(out, "  {:?}", t.str(j)?).ok()?,
            "bytes" => raw(out, t.bytes(j, LIMIT)?)?,
            "empty" if t.empty_vector(j).is_none() => {
                let (_, count) = t.vector(j, 1, LIMIT)?;
                writeln!(out, "  Unknown layout · {count} entries").ok()?;
            }
            "empty" => out.push_str("  []\n"),
            _ if kind.starts_with("[]") => {
                let (start, count) = t.vector(j, 1, LIMIT)?;
                if count == 0 {
                    out.push_str("  []\n");
                } else if matches!(name, "42" | "57") && kind == "[]u8" {
                    for (i, &code) in t.d.get(start..start + count)?.iter().enumerate() {
                        if out.len() >= LIMIT { return None; }
                        let text = self::label(name, j, code.into()).unwrap_or("Unknown");
                        writeln!(out, "  [{i}]  {code} · {text}").ok()?;
                    }
                } else if let Some(child) = kind.strip_prefix("[]@") {
                    for (i, entry) in t.try_children(j)?.enumerate() {
                        table(out, entry, child, &format!("{key}[{i}]"))?;
                    }
                } else {
                    values(out, &kind[2..], t.d.get(start..)?, count)?;
                }
            }
            _ if kind.starts_with('@') => table(out, t.child(j)?, &kind[1..], &key)?,
            _ => values(out, kind, inline, 1)?,
        }
    }
    if name == "Rubberband" && matches!(end - t.p, 16 | 20) && t.u32_at(end) == Some(360) {
        writeln!(
            out,
            "{path} · Contour · word / X / Y / word / color code / byte"
        )
        .ok()?;
        values(out, "u32,i16*2,u16,u8*2", t.d.get(end + 4..)?, 360)?;
    }
    Some(())
}

#[cfg(any(test, target_arch = "wasm32"))]
pub mod plot;
