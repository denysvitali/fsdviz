//! Compile numeric paths once per channel. Sampling never formats a packet
//! or materializes the rest of a large point cloud.
use super::{decode, Table, SCHEMA, LIMIT};

#[derive(Clone, Debug, PartialEq)]
pub struct Field {
    pub title: String,
    pub indices: usize,
    steps: Vec<Step>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Step {
    Child(usize, bool),
    Count(usize),
    Number(usize, usize, usize, &'static str),
    Envelope(usize),
}

impl Field {
    pub fn sample(&self, record: &[u8], indices: &[usize], scratch: &mut Vec<u8>) -> Option<f64> {
        let data = decode::record_payload(record, scratch).ok()?;
        let (root, mut table, _) = decode::root(data).ok()?;
        let mut indices = indices.iter();
        for &step in &self.steps {
            match step {
                Step::Envelope(j) => return Some(root.u64(j)? as f64),
                Step::Count(j) => return Some(table.vector(j, 1, LIMIT)?.1 as f64),
                Step::Child(j, false) => table = table.child(j)?,
                Step::Child(j, true) => table = table.try_children(j)?.nth(*indices.next()?)?,
                Step::Number(j, stride, offset, kind) => {
                    let p = if stride == 0 {
                        let p = table.field(j)?;
                        if p.checked_add(offset + width(kind))? > table.p.checked_add(table.inline_size()?)? {
                            return None;
                        }
                        p
                    } else {
                        let (p, count) = table.vector(j, stride, LIMIT)?;
                        let i = *indices.next()?;
                        if i >= count { return None; }
                        p + stride * i
                    };
                    return number(table, p + offset, kind).filter(|v| v.is_finite());
                }
            }
        }
        None
    }
}

fn width(kind: &str) -> usize {
    match kind {
        "u8" => 1,
        "i16" | "u16" => 2,
        "i32" | "u32" | "f32" => 4,
        "i64" | "u64" | "f64" => 8,
        _ => panic!("Unknown UISV scalar {kind}"),
    }
}

fn number(t: Table<'_>, p: usize, kind: &str) -> Option<f64> {
    Some(match kind {
        "u8" => *t.d.get(p)? as f64,
        "u16" => t.u16_at(p)? as f64,
        "i16" => t.i16_at(p)? as f64,
        "u32" => t.u32_at(p)? as f64,
        "i32" => t.i32_at(p)? as f64,
        "u64" => t.u64_at(p)? as f64,
        "i64" => t.u64_at(p)? as i64 as f64,
        "f32" => t.f32_raw_at(p)? as f64,
        "f64" => t.f64_at(p)?,
        _ => return None,
    })
}

pub fn fields(id: u8) -> Vec<Field> {
    let mut out = vec![];
    visit(&mut out, &id.to_string(), &id.to_string(), "", &[]);
    for (j, title) in [(0, "Sequence"), (3, "Source clock µs")] {
        out.push(Field { title: title.into(), indices: 0, steps: vec![Step::Envelope(j)] });
    }
    out
}

fn visit(out: &mut Vec<Field>, name: &str, path: &str, prefix: &str, parents: &[Step]) {
    let Some(slots) = SCHEMA.get(name) else { return };
    let mut slots: Vec<_> = slots.iter().collect();
    slots.sort_by_key(|(&j, _)| j);
    for (&j, spec) in slots {
        let (kind, label) = spec.split_once(' ').unwrap_or((spec, ""));
        let path = format!("{path}.{j}");
        let label = format!("{prefix}{label}");
        let push = |out: &mut Vec<Field>, title: String, step: Step, vector: bool| {
            let indices = parents.iter().filter(|s| matches!(s, Step::Child(_, true))).count() + usize::from(vector);
            let mut steps = parents.to_vec();
            steps.push(step);
            out.push(Field { title, indices, steps });
        };
        if kind.starts_with("[]") || matches!(kind, "bytes" | "str" | "empty") {
            push(out, format!("{path} · {label} count"), Step::Count(j), false);
        }
        let vector = kind.starts_with("[]");
        let scalar = kind.strip_prefix("[]").unwrap_or(kind);
        if let Some(child) = scalar.strip_prefix('@') {
            let mut steps = parents.to_vec();
            steps.push(Step::Child(j, vector));
            visit(out, child, &format!("{path}{}", if vector { "[]" } else { "" }), &format!("{label} / "), &steps);
        } else if !matches!(kind, "empty" | "str" | "bytes" | "unknown") {
            let types = super::tuple(scalar).expect("UISV scalar types");
            let stride = if vector { types.iter().map(|k| width(k)).sum() } else { 0 };
            let mut offset = 0;
            for (c, &k) in types.iter().enumerate() {
                let suffix = if types.len() > 1 { format!(" #{c}") } else { String::new() };
                let title = format!("{path}{} · {label}{suffix} ({k})", if vector { "[]" } else { "" });
                push(out, title, Step::Number(j, stride, offset, k), vector);
                offset += width(k);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn catalog() {
        for id in 0..=255 { fields(id); }
        assert!(fields(42).iter().any(|f| f.title.starts_with("42.0.0 · Selected / Primary")));
        assert!(fields(4).iter().any(|f| f.indices == 2));
    }
}
