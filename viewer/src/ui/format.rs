//! Text the UI shows: clocks, readings and the build badge, matching the
//! TypeScript viewer's strings.

/// Keep availability separate from an active maneuver and the ego turn signals.
pub fn maneuver(nav: crate::log::NavState) -> String {
    let label = |field, code: u8| {
        crate::log::fields::label("9", field, code.into())
            .map(|v| v.replace('_', " ").to_lowercase())
            .unwrap_or_else(|| format!("unknown ({code})"))
    };
    let lane = match nav.lane_change {
        8 => "← left available".into(),
        9 => "right available →".into(),
        10 => "← both available →".into(),
        25 => "← changing left".into(),
        26 => "changing right →".into(),
        code => label(18, code),
    };
    if nav.behavior == 0 && nav.status == 0
        || matches!((nav.behavior, nav.lane_change, nav.status), (1, 25, 0) | (2, 26, 0))
    {
        lane
    } else {
        format!("{} · {}\n{lane}", label(1, nav.behavior), label(2, nav.status))
    }
}

/// Read the recorder's UTC timestamp. Custom filenames remain verbatim.
pub fn recording(name: &str) -> String {
    let Some(stamp) = name.strip_suffix("Z.fsdv2").and_then(|s| s.split_once('.')) else { return name.into() };
    let (date, sub) = stamp;
    let digits = |v: &str| v.bytes().all(|c| c.is_ascii_digit());
    if date.len() != 15 || date.as_bytes()[8] != b'T' || !digits(&date[..8]) || !digits(&date[9..])
        || sub.len() != 9 || !digits(sub) {
        return name.into();
    }
    format!("{}-{}-{}  ·  {}:{}:{} UTC", &date[..4], &date[4..6], &date[6..8], &date[9..11], &date[11..13], &date[13..])
}

/// "1:02.345" (`clock` in Replay.tsx).
pub fn clock(t: f64) -> String {
    let ms = (t * 1000.0).round().max(0.0) as u64;
    format!("{}:{:02}.{:03}", ms / 60000, ms / 1000 % 60, ms % 1000)
}

/// "1:02" (`stamp` in RouteMap.tsx).
pub fn stamp(t: f64) -> String {
    let t = t.max(0.0);
    format!("{}:{:02}", (t / 60.0).floor(), (t % 60.0).floor())
}

/// "+1.2", "-0.4", "0.0" near zero.
pub fn signed(v: f64) -> String {
    if v.abs() < 0.05 {
        "0.0".into()
    } else if v > 0.0 {
        format!("+{v:.1}")
    } else {
        format!("{v:.1}")
    }
}

/// An inspector number: integers as is, else six significant digits.
pub fn reading(n: f64) -> String {
    if !n.is_finite() {
        return "—".into();
    }
    if n.fract() == 0.0 && n.abs() < 1e21 {
        return format!("{n:.0}");
    }
    let rounded: f64 = format!("{n:.5e}").parse().unwrap_or(n);
    format!("{rounded}")
}

/// "12,345" (`toLocaleString` in en).
pub fn thousands(n: usize) -> String {
    let digits = n.to_string();
    let mut out = String::with_capacity(digits.len() + digits.len() / 3);
    for (i, c) in digits.chars().enumerate() {
        if i > 0 && (digits.len() - i).is_multiple_of(3) {
            out.push(',');
        }
        out.push(c);
    }
    out
}

/// "275° W" from a course in degrees.
pub fn heading(course: f64) -> String {
    const DIRS: [&str; 8] = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"];
    let dir = DIRS[((course / 45.0).round().rem_euclid(8.0)) as usize];
    format!("{}° {dir}", course.round().rem_euclid(360.0))
}

/// "12° L", "0°" from a wheel angle in degrees (positive right).
pub fn steering(degrees: f64) -> String {
    // JavaScript Math.round: halves round up (-10.5 → -10).
    let s = (degrees + 0.5).floor();
    let side = if s < 0.0 {
        " L"
    } else if s > 0.0 {
        " R"
    } else {
        ""
    };
    format!("{}°{side}", s.abs())
}

/// The commit and CI run the UI was built from (src/buildInfo.ts).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct BuildInfo {
    pub sha: String,
    pub run: String,
    pub workflow: String,
    pub repo: String,
    pub dirty: bool,
}

impl BuildInfo {
    /// "#57 · 1a2b3c4", "1a2b3c4-dirty" locally, "dev" without git.
    pub fn label(&self) -> String {
        let sha = if self.sha.is_empty() {
            "dev".to_string()
        } else {
            let short: String = self.sha.chars().take(7).collect();
            if self.dirty {
                short + "-dirty"
            } else {
                short
            }
        };
        if self.run.is_empty() {
            sha
        } else {
            format!("#{} · {sha}", self.run)
        }
    }

    pub fn title(&self) -> String {
        if self.sha.is_empty() {
            return "Development build without git metadata".into();
        }
        let by = if self.run.is_empty() {
            " locally".to_string()
        } else {
            let wf = if self.workflow.is_empty() {
                "CI"
            } else {
                &self.workflow
            };
            format!(" by {wf} run #{}", self.run)
        };
        let dirty = if self.dirty {
            " with uncommitted changes"
        } else {
            ""
        };
        format!("Built from {}{dirty}{by}", self.sha)
    }

    /// Only clean builds link: a dirty tree isn't on GitHub.
    pub fn url(&self) -> Option<String> {
        (!self.repo.is_empty() && !self.sha.is_empty() && !self.dirty)
            .then(|| format!("{}/commit/{}", self.repo, self.sha))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn maneuver_keeps_abort_and_unknown_codes() {
        use crate::log::NavState;
        let mut nav = NavState { lane_change: 10, ..Default::default() };
        assert_eq!(maneuver(nav), "← both available →");
        nav.behavior = 2;
        nav.lane_change = 26;
        assert_eq!(maneuver(nav), "changing right →");
        nav.lane_change = 23;
        assert_eq!(maneuver(nav), "lane change right · active\naborting behavior changed");
        nav.lane_change = 255;
        assert!(maneuver(nav).contains("unknown (255)"));
    }

    #[test]
    fn recording_titles_preserve_custom_names() {
        assert_eq!(recording("20260615T083000.000000000Z.fsdv2"), "2026-06-15  ·  08:30:00 UTC");
        for name in ["evening.fsdv2", "🚗 route.fsdv2", "invalidT20261221.123456789Z.fsdv2"] {
            assert_eq!(recording(name), name);
        }
    }

    #[test]
    fn clocks() {
        assert_eq!(clock(62.3456), "1:02.346");
        assert_eq!(clock(0.0), "0:00.000");
        assert_eq!(stamp(125.9), "2:05");
    }

    #[test]
    fn readings() {
        assert_eq!(signed(0.04), "0.0");
        assert_eq!(signed(1.25), "+1.2");
        assert_eq!(signed(-3.0), "-3.0");
        assert_eq!(reading(42.0), "42");
        assert_eq!(reading(1.0 / 3.0), "0.333333");
        assert_eq!(reading(f64::NAN), "—");
        assert_eq!(thousands(1234567), "1,234,567");
        assert_eq!(thousands(999), "999");
        assert_eq!(heading(359.6), "0° N");
        assert_eq!(heading(272.0), "272° W");
        assert_eq!(steering(-12.4), "12° L");
        assert_eq!(steering(0.3), "0°");
        assert_eq!(steering(-10.5), "10° L");
    }

    #[test]
    fn build_badge() {
        let mut b = BuildInfo::default();
        assert_eq!((b.label(), b.url()), ("dev".into(), None));
        b.sha = "1a2b3c4d5e".into();
        b.repo = "https://github.com/o/r".into();
        b.run = "57".into();
        assert_eq!(b.label(), "#57 · 1a2b3c4");
        assert_eq!(b.title(), "Built from 1a2b3c4d5e by CI run #57");
        assert_eq!(b.url().unwrap(), "https://github.com/o/r/commit/1a2b3c4d5e");
        b.dirty = true;
        assert_eq!((b.label().as_str(), b.url()), ("#57 · 1a2b3c4-dirty", None));
    }
}
