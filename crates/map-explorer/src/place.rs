//! Places in links and as people type them.

/// Where the camera is: degrees, and metres above sea level.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Place {
    pub lat: f64,
    pub lon: f64,
    pub height: f64,
    /// Clockwise from north, and up from the horizon.
    pub heading: f64,
    pub pitch: f64,
}

impl Place {
    /// `#46.0008000,8.9525000,284.1,120.5,-4.0`
    pub fn link(&self) -> String {
        format!("#{:.7},{:.7},{:.1},{:.1},{:.1}", self.lat, self.lon, self.height, self.heading.rem_euclid(360.), self.pitch)
    }

    /// Everything after latitude and longitude may be missing. Without a
    /// height, or "-" for it, the second result says that it is still to be
    /// found: on the street.
    pub fn parse(text: &str) -> Option<(Self, bool)> {
        let text = text.trim().trim_start_matches('#').replace("%2C", ",");
        let parts: Vec<&str> = text.split([',', ';', ' ']).map(str::trim).filter(|p| !p.is_empty()).collect();
        if !(2..=5).contains(&parts.len()) { return None; }
        let mut n = [0., 0., 0., 0., -2.];
        let drop = parts.get(2).is_none_or(|h| *h == "-");
        for (_, (n, part)) in n.iter_mut().zip(&parts).enumerate().filter(|(i, _)| *i != 2 || !drop) {
            *n = part.trim_end_matches(['°', 'm']).parse().ok().filter(|v: &f64| v.is_finite())?;
        }
        let [lat, lon, height, heading, pitch] = n;
        let ok = lat.abs() <= 85. && lon.abs() <= 180. && (-500. ..=60_000.).contains(&height);
        ok.then_some((Self { lat, lon, height, heading: heading.rem_euclid(360.), pitch: pitch.clamp(-90., 90.) }, drop))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn links_round_trip() {
        let p = Place { lat: 46.0008, lon: 8.9525, height: 284.1, heading: 120.5, pitch: -4. };
        assert_eq!(p.link(), "#46.0008000,8.9525000,284.1,120.5,-4.0");
        assert_eq!(Place::parse(&p.link()), Some((p, false)));
        assert_eq!(Place::parse("#-33.9,151.2,5,-90,-120").unwrap().0, Place { lat: -33.9, lon: 151.2, height: 5., heading: 270., pitch: -90. });
    }

    #[test]
    fn reads_what_people_paste() {
        for text in ["46.0008, 8.9525", " 46.0008 8.9525 ", "46.0008°, 8.9525°", "46.0008,8.9525"] {
            let (p, open) = Place::parse(text).unwrap();
            assert_eq!((p.lat, p.lon, open), (46.0008, 8.9525, true), "{text}");
        }
        let (p, open) = Place::parse("#46.0008,8.9525,-,60").unwrap();
        assert!(open && p.heading == 60.);
        for text in ["", "46", "Lugano", "91,8", "46,8,9,NaN", "46,181", "1,2,3,4,5,6", "#333"] {
            assert_eq!(Place::parse(text), None, "{text}");
        }
    }
}
