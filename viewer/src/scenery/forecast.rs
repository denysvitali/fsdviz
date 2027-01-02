//! The weather a recording was driven in, hour by hour from Open-Meteo
//! (docs/scenery.md § Weather). It learns a place to about ten kilometres and
//! the date. Live views never ask: their host tells (`;weather=`).
use crate::analysis::route::iso_time;
use crate::analysis::weather::{Hours, Weather};
use std::cell::RefCell;
use std::collections::HashMap;
use std::rc::Rc;

/// CC BY 4.0.
pub const CREDIT: &str = "Weather data by Open-Meteo.com";
pub const SOURCE: &str = "https://open-meteo.com/";
const HOST: &str = "https://historical-forecast-api.open-meteo.com/v1/forecast";
/// An answer has 48 hours.
#[cfg(target_arch = "wasm32")]
const MAX_BYTES: usize = 64 << 10;
const DAY_MS: i64 = 86_400_000;
const RETRY_MS: f64 = 60_000.;
/// Places and days kept. A long drive has a dozen.
const KEPT: usize = 64;

/// Tenths of a degree, and days since 1970.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Cell {
    lat: i32,
    lon: i32,
    day: i64,
}

impl Cell {
    /// Around a place in radians.
    pub fn at((lat, lon): (f64, f64), unix_ms: f64) -> Self {
        let tenth = |v: f64| (v.to_degrees() * 10.).round() as i32;
        Self { lat: tenth(lat), lon: tenth(lon), day: unix_ms.div_euclid(DAY_MS as f64) as i64 }
    }

    /// With the day before, as streets stay wet over midnight.
    pub fn url(self) -> String {
        let date = |day: i64| iso_time(day * DAY_MS)[..10].to_owned();
        format!(
            "{HOST}?latitude={:.1}&longitude={:.1}&start_date={}&end_date={}&hourly={}&timeformat=unixtime",
            f64::from(self.lat) / 10., f64::from(self.lon) / 10., date(self.day - 1), date(self.day), Hours::FIELDS,
        )
    }
}

enum State {
    Asked,
    Known(Hours),
    Failed { until: f64 },
}

#[derive(Clone, Default)]
pub struct Forecast(Rc<RefCell<HashMap<Cell, State>>>);

impl Forecast {
    /// None until it is known. Asks for it with `fetch`.
    pub fn at(&self, place: (f64, f64), unix_ms: f64, now: f64, fetch: impl FnOnce(Self, Cell)) -> Option<Weather> {
        let cell = Cell::at(place, unix_ms);
        let mut cells = self.0.borrow_mut();
        match cells.get(&cell) {
            Some(State::Known(hours)) => return hours.at(unix_ms),
            Some(State::Asked) => return None,
            Some(State::Failed { until }) if now < *until => return None,
            _ => {}
        }
        if cells.len() >= KEPT { cells.retain(|_, s| matches!(s, State::Asked)); }
        cells.insert(cell, State::Asked);
        drop(cells);
        fetch(self.clone(), cell);
        None
    }

    pub fn answer(&self, cell: Cell, json: Option<&[u8]>, now: f64) {
        let state = json.and_then(Hours::parse).map_or(State::Failed { until: now + RETRY_MS }, State::Known);
        self.0.borrow_mut().insert(cell, state);
    }

    #[cfg(target_arch = "wasm32")]
    pub fn fetch(self, cell: Cell) {
        wasm_bindgen_futures::spawn_local(async move {
            let json = super::web::get(&cell.url(), MAX_BYTES).await.ok().filter(|(status, _)| *status == 200).map(|a| a.1);
            self.answer(cell, json.as_deref(), crate::render::now_ms());
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ZURICH: (f64, f64) = (0.826_878, 0.149_051);
    const NOON: f64 = 1_797_854_400_000.; // 2026-12-21

    #[test]
    fn it_asks_for_a_rounded_place_and_whole_days() {
        let url = Cell::at(ZURICH, NOON).url();
        assert!(url.contains("latitude=47.4&longitude=8.5&start_date=2026-12-20&end_date=2026-12-21&"), "{url}");
        let south = Cell::at((-0.5921, -1.2211), NOON).url();
        assert!(south.contains("latitude=-33.9&longitude=-70.0&"), "{south}");
    }

    #[test]
    fn a_place_is_asked_for_once_and_again_a_minute_after_a_failure() {
        let forecast = Forecast::default();
        let asked = std::cell::Cell::new(0);
        let at = |now: f64| forecast.at(ZURICH, NOON, now, |_, _| asked.set(asked.get() + 1));
        for now in [0., 16., 32.] { assert!(at(now).is_none()); }
        assert_eq!(asked.get(), 1);
        let cell = Cell::at(ZURICH, NOON);
        forecast.answer(cell, None, 100.);
        at(50_000.);
        assert_eq!(asked.get(), 1);
        at(60_200.);
        assert_eq!(asked.get(), 2);
        let start = (cell.day - 1) * 86_400;
        let time: Vec<_> = (0..48).map(|h| start + h * 3600).collect();
        let (none, grey) = (vec![0; 48], vec![100; 48]);
        let json = format!(r#"{{"hourly":{{"time":{time:?},"precipitation":{none:?},"snowfall":{none:?},"snow_depth":{none:?},"cloud_cover":{grey:?},"visibility":{}}}}}"#,
            format!("{:?}", vec!["null"; 48]).replace('"', ""));
        forecast.answer(cell, Some(json.as_bytes()), 60_300.);
        assert_eq!(at(60_400.).unwrap().cloud, 1.);
        assert_eq!(asked.get(), 2);
    }
}
