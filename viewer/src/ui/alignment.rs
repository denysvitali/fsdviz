//! Time Machine footage alignment: TeslaCam
//! minutes placed on the log clock. Generic over the media handle so the
//! browser keeps `File`s and tests use names.

/// One camera of a minute.
#[derive(Clone, Debug, PartialEq)]
pub struct Angle<M> {
    pub camera: String,
    pub media: M,
}

/// One TeslaCam minute, `at` seconds from the first log record.
#[derive(Clone, Debug, PartialEq)]
pub struct Minute<M> {
    pub at: f64,
    pub angles: Vec<Angle<M>>,
}

/// Most local files accepted at once.
pub const MAX_FILES: usize = 512;

/// Local wall-clock fields of a TeslaCam name like
/// `2026-01-01_12-00-00-front.mp4`, and the camera.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ClipName {
    pub year: u32,
    pub month: u32,
    pub day: u32,
    pub hour: u32,
    pub minute: u32,
    pub second: u32,
    pub camera: String,
}

pub fn parse_name(name: &str) -> Option<ClipName> {
    let lower = name.to_ascii_lowercase();
    let stem = lower.strip_suffix(".mp4").map(|s| &name[..s.len()])?;
    let b = stem.as_bytes();
    let num = |r: std::ops::Range<usize>| -> Option<u32> {
        let s = stem.get(r)?;
        s.bytes()
            .all(|c| c.is_ascii_digit())
            .then(|| s.parse().ok())?
    };
    if b.len() < 21
        || b[4] != b'-'
        || b[7] != b'-'
        || b[10] != b'_'
        || b[13] != b'-'
        || b[16] != b'-'
        || b[19] != b'-'
    {
        return None;
    }
    let camera = &stem[20..];
    if !camera
        .bytes()
        .all(|c| c.is_ascii_alphanumeric() || c == b'_' || c == b'-')
    {
        return None;
    }
    Some(ClipName {
        year: num(0..4)?,
        month: num(5..7)?,
        day: num(8..10)?,
        hour: num(11..13)?,
        minute: num(14..16)?,
        second: num(17..19)?,
        camera: camera.to_string(),
    })
}

/// Groups files into minutes; `local_ms` turns a name's local date into
/// Unix ms (the browser's time zone), `None` for an invalid date.
pub fn local_minutes<M>(
    files: impl IntoIterator<Item = (String, M)>,
    start_ms: f64,
    local_ms: impl Fn(&ClipName) -> Option<f64>,
) -> Result<Vec<Minute<M>>, &'static str> {
    let mut minutes: Vec<Minute<M>> = Vec::new();
    for (count, (name, media)) in files.into_iter().enumerate() {
        if count >= MAX_FILES {
            return Err("Select at most 512 files.");
        }
        let clip = parse_name(&name)
            .ok_or("Use original TeslaCam files like 2026-01-01_12-00-00-front.mp4.")?;
        let at = (local_ms(&clip).ok_or("Invalid clip date.")? - start_ms) / 1000.0;
        let minute = match minutes.iter_mut().position(|m| m.at == at) {
            Some(i) => &mut minutes[i],
            None => {
                minutes.push(Minute {
                    at,
                    angles: Vec::new(),
                });
                minutes.last_mut().expect("just pushed")
            }
        };
        if !minute.angles.iter().any(|a| a.camera == clip.camera) {
            minute.angles.push(Angle {
                camera: clip.camera,
                media,
            });
        }
    }
    minutes.sort_by(|a, b| a.at.total_cmp(&b.at));
    Ok(minutes)
}

/// The minute covering `t`, but never holding the last frame over a
/// missing minute.
pub fn minute_at<M>(minutes: &[Minute<M>], t: f64) -> Option<&Minute<M>> {
    let i = minutes.partition_point(|m| m.at <= t).checked_sub(1)?;
    let m = &minutes[i];
    (t - m.at < 60.0).then_some(m)
}

/// Distinct cameras in order of appearance.
pub fn cameras<M>(minutes: &[Minute<M>]) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    for a in minutes.iter().flat_map(|m| &m.angles) {
        if !out.contains(&a.camera) {
            out.push(a.camera.clone());
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    // Treat the name's fields as seconds of the day (UTC-free test clock).
    fn ms(c: &ClipName) -> Option<f64> {
        Some(f64::from(c.hour * 3600 + c.minute * 60 + c.second) * 1000.0)
    }

    #[test]
    fn groups_local_angles_and_leaves_missing_minutes_blank() {
        let files = ["12-00-59-front", "12-00-00-left_repeater", "12-00-00-front"]
            .map(|n| (format!("2026-02-01_{n}.mp4"), n.to_string()));
        let start = 11.0 * 3600e3 + 59.0 * 60e3 + 59e3;
        let minutes = local_minutes(files, start, ms).unwrap();
        assert!(minute_at(&minutes, 0.0).is_none());
        let cams: Vec<_> = minute_at(&minutes, 1.0)
            .unwrap()
            .angles
            .iter()
            .map(|a| a.camera.as_str())
            .collect();
        assert_eq!(cams, ["left_repeater", "front"]);
        assert_eq!(
            minute_at(&minutes, 60.0).unwrap().angles[0].media,
            "12-00-59-front"
        );
        assert!(minute_at(&minutes, 121.0).is_none());
        assert_eq!(cameras(&minutes), ["left_repeater", "front"]);
        let bad = local_minutes([("untimed.mp4".to_string(), ())], 0.0, ms);
        assert!(bad.unwrap_err().contains("TeslaCam"));
    }

    #[test]
    fn parses_names() {
        let c = parse_name("2026-01-01_12-34-56-back.MP4").unwrap();
        assert_eq!(
            (c.year, c.month, c.second, c.camera.as_str()),
            (2026, 1, 56, "back")
        );
        assert!(parse_name("2026-01-01_12-34-56-.mp4").is_none());
        assert!(parse_name("2026-01-01 12-34-56-front.mp4").is_none());
    }
}
