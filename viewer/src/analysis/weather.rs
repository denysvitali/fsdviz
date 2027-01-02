//! The weather over a drive, from a tag of the car's host or from hourly
//! observations (scenery/forecast.rs), as the renderer shows it.

/// What a station reads, or a weather model says.
#[derive(bincode::Encode, bincode::Decode, Clone, Copy, Debug, Default, PartialEq)]
pub struct Reading {
    /// Share of the sky, 0 to 1.
    pub cloud: f32,
    /// Millimetres of rain an hour.
    pub rain: f32,
    /// Centimetres of fresh snow an hour, and how deep it lies.
    pub snow: f32,
    pub depth: f32,
    /// How far one sees, metres.
    pub sight: Option<f32>,
}

/// All from 0 to 1 but [`Self::mist`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Weather {
    pub cloud: f32,
    pub rain: f32,
    pub snow: f32,
    /// How wet the streets are, and how much of the ground is white.
    pub wet: f32,
    pub cover: f32,
    /// What a metre of air takes away of what lies behind it.
    pub mist: f32,
}

/// When nothing tells: a few clouds in the sky, and none before the sun.
impl Default for Weather {
    fn default() -> Self {
        Self { cloud: 0.35, rain: 0., snow: 0., wet: 0., cover: 0., mist: 0. }
    }
}

/// Less than this in an hour (mm, cm) is noise of the model.
const TRACE: f32 = 0.05;
/// Hours until a street has dried.
const DRIES: usize = 3;

fn smoothstep(a: f32, b: f32, x: f32) -> f32 {
    let t = ((x - a) / (b - a)).clamp(0., 1.);
    t * t * (3. - 2. * t)
}

/// Drizzle shows, and a downpour isn't a wall.
fn intensity(amount: f32, most: f32) -> f32 {
    if amount < TRACE { 0. } else { (amount / most).min(1.).powf(0.4) }
}

impl Reading {
    /// `;weather=cloud/rain/snow/depth` (docs/format.md): percent, mm/h, cm/h, cm.
    pub fn parse(tag: &str) -> Option<Self> {
        let mut parts = tag.split('/').map(|p| {
            let plain = !p.is_empty() && p.bytes().all(|b| b.is_ascii_digit() || b == b'.');
            p.parse::<f32>().ok().filter(|v| plain && v.is_finite())
        });
        let mut next = || parts.next().flatten();
        let reading = Self { cloud: next()? / 100., rain: next()?, snow: next()?, depth: next()?, sight: None };
        (parts.next().is_none() && reading.cloud <= 1.).then_some(reading)
    }

    fn soaks(&self) -> f32 {
        smoothstep(0., 0.25, self.rain)
    }

    /// `wet`: what rain before this left on the streets.
    pub fn weather(&self, wet: f32) -> Weather {
        let (rain, snow) = (intensity(self.rain, 10.), intensity(self.snow, 3.));
        let cover = smoothstep(0., 4., self.depth);
        // An eye loses a dark thing at one part in fifty.
        let seen = self.sight.map_or(0., |s| 3.9 / s.max(120.));
        Weather {
            // Nothing falls from a blue sky.
            cloud: self.cloud.clamp(0., 1.).max(0.95 * (5. * rain.max(snow)).min(1.)),
            rain,
            snow,
            // Salted streets are wet beside snow.
            wet: wet.max(self.soaks()).max(0.6 * cover).max(0.5 * f32::from(snow > 0.)),
            cover,
            mist: seen.max(0.0022 * rain).max(0.0060 * snow),
        }
    }
}

impl Weather {
    pub const SUN: Reading = Reading { cloud: 0.12, rain: 0., snow: 0., depth: 0., sight: None };
    pub const RAIN: Reading = Reading { cloud: 1., rain: 4., snow: 0., depth: 0., sight: None };
    pub const SNOW: Reading = Reading { cloud: 1., rain: 0., snow: 1.5, depth: 6., sight: None };

    pub fn mix(&self, to: &Self, t: f32) -> Self {
        let m = |a: f32, b: f32| a + (b - a) * t;
        Self {
            cloud: m(self.cloud, to.cloud), rain: m(self.rain, to.rain), snow: m(self.snow, to.snow),
            wet: m(self.wet, to.wet), cover: m(self.cover, to.cover), mist: m(self.mist, to.mist),
        }
    }

    /// How much of the sun is gone. A few clouds leave it alone. `overcast` in
    /// scene.wgsl is the same.
    pub fn overcast(&self) -> f32 {
        smoothstep(0.45, 1., self.cloud)
    }

    pub fn falling(&self) -> bool {
        self.rain > 0. || self.snow > 0.
    }

    fn near(&self, other: &Self) -> bool {
        [self.cloud - other.cloud, self.rain - other.rain, self.snow - other.snow, self.wet - other.wet, self.cover - other.cover, 50. * (self.mist - other.mist)]
            .iter().all(|d| d.abs() < 0.004)
    }
}

/// Lets the weather change over a few seconds: a shower that the service
/// reports late, or one from the Layers panel. Then it rests.
#[derive(Clone, Copy, Debug, Default)]
pub struct Turn {
    shown: Option<Weather>,
    at: f64,
}

impl Turn {
    pub fn toward(&mut self, target: Weather, now: f64) -> Weather {
        let dt = ((now - self.at) / 1000.).clamp(0., 0.25) as f32;
        self.at = now;
        let next = match self.shown {
            Some(shown) if !shown.near(&target) => shown.mix(&target, 1. - (-dt / 0.7).exp()),
            _ => target,
        };
        self.shown = Some(next);
        next
    }
}

/// Hour after hour at one place.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Hours {
    /// Unix seconds of the first.
    start: i64,
    hours: Vec<Reading>,
}

#[derive(serde::Deserialize)]
struct Answer {
    hourly: Hourly,
}

/// Open-Meteo's. What fell is the sum of the hour before, the rest holds then.
#[derive(serde::Deserialize)]
struct Hourly {
    time: Vec<i64>,
    precipitation: Vec<Option<f32>>,
    snowfall: Vec<Option<f32>>,
    snow_depth: Vec<Option<f32>>,
    cloud_cover: Vec<Option<f32>>,
    visibility: Vec<Option<f32>>,
}

impl Hours {
    /// What [`Hourly`] asks for.
    pub const FIELDS: &str = "precipitation,snowfall,snow_depth,cloud_cover,visibility";

    pub fn parse(json: &[u8]) -> Option<Self> {
        let Hourly { time, precipitation, snowfall, snow_depth, cloud_cover, visibility } = serde_json::from_slice::<Answer>(json).ok()?.hourly;
        let n = time.len();
        if [&precipitation, &snowfall, &snow_depth, &cloud_cover, &visibility].iter().any(|v| v.len() != n) || time.windows(2).any(|w| w[1] - w[0] != 3600) {
            return None;
        }
        // A day that has only begun may end in gaps.
        let hours: Vec<_> = (0..n).map_while(|i| {
            let snow = snowfall[i]?.max(0.);
            Some(Reading {
                cloud: cloud_cover[i]? / 100.,
                // Seven centimetres of snow melt to one of water.
                rain: (precipitation[i]? - snow / 0.7).max(0.),
                snow,
                depth: snow_depth[i].unwrap_or(0.).max(0.) * 100.,
                sight: visibility[i],
            })
        }).collect();
        (!hours.is_empty()).then(|| Self { start: time[0], hours })
    }

    /// The reading that holds between two hours. None outside.
    pub fn at(&self, unix_ms: f64) -> Option<Weather> {
        let hour = (unix_ms / 1000. - self.start as f64) / 3600.;
        let last = self.hours.len() - 1;
        if !(0. ..=last as f64 + 1.).contains(&hour) { return None; }
        let between = |hour: f64| {
            let hour = hour.clamp(0., last as f64);
            (hour as usize, (hour as usize + 1).min(last), hour.fract() as f32)
        };
        let lerp = |a: f32, b: f32, t: f32| a + (b - a) * t;
        let (i, j, t) = between(hour);
        let [now, next] = [i, j].map(|i| self.hours[i]);
        // A sum stands for the middle of its hour.
        let (i, j, s) = between(hour + 0.5);
        let [fell, falls] = [i, j].map(|i| self.hours[i]);
        let reading = Reading {
            cloud: lerp(now.cloud, next.cloud, t),
            rain: lerp(fell.rain, falls.rain, s),
            snow: lerp(fell.snow, falls.snow, s),
            depth: lerp(now.depth, next.depth, t),
            sight: now.sight.zip(next.sight).map(|(a, b)| lerp(a, b, t)),
        };
        let left = |i: usize| (0..DRIES.min(i + 1)).map(|k| self.hours[i - k].soaks() * (1. - k as f32 / DRIES as f32)).fold(0., f32::max);
        Some(reading.weather(lerp(left(i), left(j), s)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn json(rain: &[f32], snow: &[f32]) -> String {
        let n = rain.len();
        let list = |v: &[f32]| format!("{v:?}");
        let all = |v: f32| list(&vec![v; n]);
        let time: Vec<_> = (0..n).map(|i| 3600 * i).collect();
        format!(r#"{{"hourly":{{"time":{time:?},"precipitation":{},"snowfall":{},"snow_depth":{},"cloud_cover":{},"visibility":{}}}}}"#,
            list(rain), list(snow), all(0.02), all(50.), all(20_000.))
    }

    const HOUR: f64 = 3_600_000.;

    #[test]
    fn a_shower_falls_within_its_hour_and_the_street_dries_after_it() {
        let hours = Hours::parse(json(&[0., 0., 2.5, 0., 0., 0., 0., 0.], &[0.; 8]).as_bytes()).unwrap();
        let at = |h: f64| hours.at(h * HOUR).unwrap();
        // The sum at two o'clock fell since one.
        assert!((at(1.5).rain - 0.574).abs() < 0.01 && at(1.5).wet == 1. && at(1.5).cloud > 0.9);
        assert_eq!((at(0.4).rain, at(2.6).rain), (0., 0.));
        assert!(at(2.6).wet > 0.5 && at(3.4).wet < at(2.6).wet);
        // What the snow beside it keeps wet.
        assert!((at(6.).wet - 0.6 * at(6.).cover).abs() < 1e-6);
        assert!(hours.at(-1.).is_none() && hours.at(8.1 * HOUR).is_none());
        // It never jumps, or a paused and a played drive would differ.
        let mut last = at(0.);
        for i in 1..=8 * 60 {
            let now = at(f64::from(i) / 60.);
            assert!((now.wet - last.wet).abs() < 0.3 && (now.cloud - last.cloud).abs() < 0.4, "{i}");
            last = now;
        }
    }

    #[test]
    fn snow_is_not_counted_as_rain_too() {
        let hours = Hours::parse(json(&[1., 1.], &[0.7, 0.7]).as_bytes()).unwrap();
        let w = hours.at(HOUR).unwrap();
        assert_eq!(w.rain, 0.);
        assert!(w.snow > 0.4 && w.cover == 0.5 && w.wet == 0.5);
    }

    #[test]
    fn answers_with_gaps_or_of_another_shape_are_safe() {
        let good = json(&[0., 0.], &[0., 0.]);
        assert!(Hours::parse(good.replace("[0, 3600]", "[0, 7200]").as_bytes()).is_none());
        assert!(Hours::parse(good.replace("[0, 3600]", "[0]").as_bytes()).is_none());
        assert!(Hours::parse(br#"{"error":true,"reason":"out of range"}"#).is_none());
        let late = Hours::parse(good.replace("[50.0, 50.0]", "[50.0, null]").as_bytes()).unwrap();
        assert!(late.at(0.5 * HOUR).is_some() && late.at(1.5 * HOUR).is_none());
        assert!(Hours::parse(good.replace("[50.0, 50.0]", "[null, null]").as_bytes()).is_none());
    }

    #[test]
    fn tags_are_strict() {
        assert_eq!(Reading::parse("80/1.2/0/3"), Some(Reading { cloud: 0.8, rain: 1.2, snow: 0., depth: 3., sight: None }));
        for bad in ["", "80", "80/1/0", "80/1/0/3/4", "101/0/0/0", "-1/0/0/0", "80/NaN/0/0", "80/1e9/0/0", "80//0/0"] {
            assert_eq!(Reading::parse(bad), None, "{bad}");
        }
    }

    #[test]
    fn a_fair_day_changes_nothing_and_a_change_comes_to_rest() {
        let fair = Weather::default();
        assert_eq!((fair.overcast(), fair.falling(), fair.mist), (0., false, 0.));
        assert_eq!(Weather::SUN.weather(0.).overcast(), 0.);
        let rain = Weather::RAIN.weather(0.);
        let mut turn = Turn::default();
        assert_eq!(turn.toward(fair, 0.), fair);
        let first = turn.toward(rain, 16.);
        assert!(first.rain > 0. && first.rain < 0.1);
        for i in 2..600 { turn.toward(rain, f64::from(i) * 16.); }
        assert_eq!(turn.toward(rain, 9700.), rain);
    }
}
