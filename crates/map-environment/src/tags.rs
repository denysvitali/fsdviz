//! Values as people write them in OpenStreetMap.
use map_core::Feature;

/// A length in metres: "3", "3,5 m", "12 ft", "6'2\"".
pub fn metres(value: &str) -> Option<f64> {
    let value = value.trim().replace(',', ".");
    let end = value.find(|c: char| !c.is_ascii_digit() && c != '.').unwrap_or(value.len());
    let n: f64 = value[..end].parse().ok()?;
    match value[end..].trim() {
        "" | "m" | "metres" | "meters" => Some(n),
        "cm" => Some(n / 100.),
        "ft" | "feet" => Some(n * 0.3048),
        rest => {
            let inches = rest.strip_prefix('\'')?.trim_end_matches('"').trim();
            Some((n + if inches.is_empty() { 0. } else { inches.parse::<f64>().ok()? / 12. }) * 0.3048)
        }
    }
}

pub fn length(f: &Feature, key: &str) -> Option<f64> {
    f.tag(key).and_then(metres).filter(|v| v.is_finite() && *v > 0.)
}

pub fn one_of(f: &Feature, key: &str, values: &[&str]) -> bool {
    f.tag(key).is_some_and(|v| values.contains(&v))
}

pub fn yes(f: &Feature, key: &str) -> bool {
    f.tag(key).is_some_and(|v| v != "no")
}

/// Under the ground or inside a building.
pub fn hidden(f: &Feature) -> bool {
    one_of(f, "location", &["underground", "indoor", "underwater"]) || yes(f, "indoor")
        || f.tag("tunnel").is_some_and(|v| v != "no" && v != "building_passage")
        || f.tag("level").and_then(|l| l.parse::<f64>().ok()).is_some_and(|l| l != 0.)
}

/// Radians clockwise from north, from degrees or a compass point.
pub fn direction(value: &str) -> Option<f64> {
    const POINTS: [&str; 16] = ["N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE", "S", "SSW", "SW", "WSW", "W", "WNW", "NW", "NNW"];
    let degrees = match value.trim().parse::<f64>() {
        Ok(d) => d,
        Err(_) => POINTS.iter().position(|p| p.eq_ignore_ascii_case(value.trim()))? as f64 * 22.5,
    };
    degrees.is_finite().then(|| degrees.rem_euclid(360.).to_radians())
}

/// The first and last year of "1931", "1919..1945", "..1918", "C19" or "~1890".
/// 0 where it is open.
pub fn years(value: &str) -> [u32; 2] {
    let one = |v: &str| {
        let v = v.trim().trim_start_matches(['~', '<', '>']).trim_start_matches("before ").trim_start_matches("after ");
        if let Some(century) = v.strip_prefix('C').and_then(|c| c.parse::<u32>().ok()) { return [(century.max(1) - 1) * 100 + 1, century * 100]; }
        let year = v.get(..4).and_then(|y| y.parse::<u32>().ok()).unwrap_or(0);
        if v.ends_with("0s") { [year, year + 9] } else { [year; 2] }
    };
    match value.split_once("..") {
        Some((a, b)) => [one(a)[0], one(b)[1]],
        None if value.starts_with(['<', 'b']) => [0, one(value)[1]],
        None if value.starts_with(['>', 'a']) => [one(value)[0], 0],
        None => one(value),
    }
}

/// One for them all, if any is known.
pub fn year(value: &str) -> Option<i32> {
    let [a, b] = years(value);
    [(a + b) / 2, a.max(b)][usize::from(a == 0 || b == 0)].try_into().ok().filter(|y| *y > 0)
}

/// 0xRRGGBB from a hex value or a name.
pub fn colour(value: &str) -> Option<u32> {
    let value = value.split(';').next()?.trim().to_lowercase();
    if let Some(hex) = value.strip_prefix('#') {
        let n = u32::from_str_radix(hex, 16).ok()?;
        return match hex.len() {
            6 => Some(n),
            3 => Some(((n >> 8) * 0x11_0000) + ((n >> 4 & 15) * 0x1100) + (n & 15) * 0x11),
            _ => None,
        };
    }
    let (light, name) = match (value.strip_prefix("light"), value.strip_prefix("dark")) {
        (Some(rest), _) => (0.35, rest),
        (_, Some(rest)) => (-0.35, rest),
        _ => (0., value.as_str()),
    };
    // Paint and render, not the pure colours of the same name in CSS.
    let rgb = match name.trim_matches([' ', '_', '-']) {
        "white" => 0xf0eee8,
        "gray" | "grey" => 0x92928f,
        "silver" => 0xb8babc,
        "black" => 0x36363a,
        "red" => 0xa8483a,
        "maroon" => 0x743530,
        "brown" => 0x7c5a42,
        "orange" => 0xc9824a,
        "yellow" => 0xe2cb86,
        "gold" => 0xc9a75a,
        "beige" => 0xe0d4b8,
        "cream" | "ivory" => 0xefe6cf,
        "tan" | "sand" | "ochre" => 0xcfb287,
        "pink" | "salmon" => 0xdba99a,
        "green" => 0x708a68,
        "olive" => 0x85845a,
        "blue" | "teal" | "cyan" => 0x6f8ca6,
        "purple" | "violet" => 0x84708f,
        _ => return None,
    };
    Some(mix(rgb, if light < 0. { 0x181818 } else { 0xf4f4f0 }, f64::abs(light)))
}

pub fn channels(rgb: u32) -> [f64; 3] {
    [16, 8, 0].map(|s| f64::from(rgb >> s & 255))
}

pub fn pack(c: [f64; 3]) -> u32 {
    c.iter().fold(0, |n, v| n << 8 | v.round().clamp(0., 255.) as u32)
}

pub fn mix(a: u32, b: u32, t: f64) -> u32 {
    let (a, b) = (channels(a), channels(b));
    pack(std::array::from_fn(|i| a[i] + (b[i] - a[i]) * t))
}

/// Limits a colour to what outdoor surfaces have.
pub fn plausible(rgb: u32) -> u32 {
    let c = channels(rgb);
    let mean = c.iter().sum::<f64>() / 3.;
    let spread = c.iter().map(|v| (v - mean).abs()).fold(0., f64::max);
    let calm = if spread > 58. { 58. / spread } else { 1. };
    let level = mean.clamp(56., 236.);
    pack(c.map(|v| level + (v - mean) * calm))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_lengths_colours_and_directions() {
        assert_eq!([metres("3,5 m"), metres("10"), metres("tall"), metres("")], [Some(3.5), Some(10.), None, None]);
        assert!((metres("6'6\"").unwrap() - 1.9812).abs() < 1e-9 && (metres("10 ft").unwrap() - 3.048).abs() < 1e-9);
        assert_eq!([colour("#d8c8b0"), colour("#fa0"), colour("#12"), colour("plaid")], [Some(0xd8c8b0), Some(0xffaa00), None, None]);
        assert_eq!(colour("light_grey"), colour("lightgray"));
        assert!(channels(colour("darkred").unwrap())[0] < channels(colour("red").unwrap())[0]);
        assert_eq!(direction("90"), direction("E"));
        assert_eq!(direction("up"), None);
        assert_eq!(["1931", "1919..1945", "..1918", "2016..", "C19", "1890s", "before 1900", "old"].map(years),
            [[1931, 1931], [1919, 1945], [0, 1918], [2016, 0], [1801, 1900], [1890, 1899], [0, 1900], [0, 0]]);
        assert_eq!([year("..1918"), year("1919..1945"), year("old")], [Some(1918), Some(1932), None]);
        let c = channels(plausible(0xff0000));
        assert!(c[0] - c[1] < 100.);
    }
}
