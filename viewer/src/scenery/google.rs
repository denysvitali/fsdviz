//! Google Map Tiles API imagery with the user's own key
//! (docs/scenery.md § Google): the browser's settings, daily usage
//! and session state. Pure and tested natively; `web.rs` does the I/O.
//! The AP pane's key never reaches the renderer: the Go controller holds
//! it and answers Google tiles itself.
use super::cache::Fetched;
use super::tile::{google_key_ok, google_token_ok, Google};
use std::cell::RefCell;

/// Tiles requested per day (UTC) before falling back to the free sources.
pub const DEFAULT_CAP: u32 = 5000;
/// Refresh the session this long before it expires (tokens last 2 weeks).
const REFRESH_MS: f64 = 3_600_000.0;
/// A rejected key (401/403) waits this long; changing the key retries now.
const REJECTED_MS: f64 = 15.0 * 60_000.0;
/// Rate limits (429) and unreachable sessions back off 1 min doubling to 30.
const BACKOFF_MS: f64 = 60_000.0;
const BACKOFF_MAX_MS: f64 = 30.0 * 60_000.0;
/// Longest session token accepted.
pub const MAX_TOKEN: usize = 2048;

/// Whose key is in use.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Origin {
    Yours,
    BuiltIn,
}

impl Origin {
    pub fn label(self) -> &'static str {
        match self {
            Origin::Yours => "your key",
            Origin::BuiltIn => "built-in key",
        }
    }
}

/// The Layers panel's Google settings (browser local storage only).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Settings {
    /// The user's own key; "" uses `builtin`.
    pub key: String,
    pub cap: u32,
    /// The host's key ([`storage::host_key`]), "" on the website.
    pub builtin: String,
}

impl Default for Settings {
    fn default() -> Self {
        Settings { key: String::new(), cap: DEFAULT_CAP, builtin: storage::host_key() }
    }
}

impl Settings {
    /// The key in use: the user's over the built-in one.
    pub fn active(&self) -> Option<(&str, Origin)> {
        if !self.key.is_empty() {
            Some((&self.key, Origin::Yours))
        } else if !self.builtin.is_empty() {
            Some((&self.builtin, Origin::BuiltIn))
        } else {
            None
        }
    }

    /// Google whenever the key in use looks valid.
    pub fn wanted(&self) -> Google {
        if self.active().is_some_and(|(k, _)| google_key_ok(k)) {
            Google::On
        } else {
            Google::Off
        }
    }
}

/// "…abcd": the most of a key ever shown.
pub fn last4(key: &str) -> String {
    let tail: String = key.chars().rev().take(4).collect::<Vec<_>>().into_iter().rev().collect();
    format!("…{tail}")
}

/// Tiles requested today. `day` counts UTC days since 1970.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Usage {
    pub day: u32,
    pub tiles: u32,
}

impl Usage {
    /// Counts one tile unless today's cap is reached.
    pub fn take(&mut self, day: u32, cap: u32) -> bool {
        if day != self.day {
            *self = Usage { day, tiles: 0 };
        }
        if self.tiles >= cap {
            return false;
        }
        self.tiles += 1;
        true
    }

    pub fn today(&self, day: u32) -> u32 {
        if day == self.day {
            self.tiles
        } else {
            0
        }
    }
}

pub fn utc_day(now_ms: f64) -> u32 {
    (now_ms / 86_400_000.0).floor().max(0.0) as u32
}

/// One session per key: a single typed state.
#[derive(Clone, Debug, PartialEq)]
pub enum Session {
    Idle,
    Creating,
    Ready { token: String, expiry_ms: f64 },
    Refused { until: f64, reason: String },
}

/// What to do with a Google tile request.
#[derive(Clone, Debug, PartialEq)]
pub enum Admit {
    /// Fetch with this session token (counted in today's usage).
    Go(String),
    /// Create a session first; the tile waits.
    Create,
    /// A session is being created; the tile waits.
    Wait,
    /// Unavailable: answer Refused, imagery uses the free sources.
    Refuse,
}

/// The browser's Google client: the key it was set up for, its session
/// and today's usage.
#[derive(Clone, Debug)]
pub struct Client {
    key: String,
    pub session: Session,
    pub usage: Usage,
    /// Refusals since the last tile Google served: the backoff doubles.
    strikes: u32,
}

impl Default for Client {
    fn default() -> Self {
        Client { key: String::new(), session: Session::Idle, usage: Usage::default(), strikes: 0 }
    }
}

impl Client {
    /// Starts with today's usage carried over (browser local storage).
    pub fn with_usage(usage: Usage) -> Self {
        Client { usage, ..Client::default() }
    }

    /// A new key (or none) starts over: a fresh session, no refusal.
    fn follow(&mut self, settings: &Settings) {
        let key = settings.active().map_or("", |a| a.0);
        if self.key != key {
            self.key = key.to_string();
            self.session = Session::Idle;
            self.strikes = 0;
        }
    }

    /// Routing right now, and why Google is off when a key is set.
    pub fn mode(&mut self, settings: &Settings, now: f64) -> (Google, Option<String>) {
        self.follow(settings);
        let wanted = settings.wanted();
        if wanted == Google::Off {
            let why = settings.active().is_some().then(|| "the key doesn't look like a Google API key".to_string());
            return (Google::Off, why);
        }
        if self.usage.today(utc_day(now)) >= settings.cap {
            return (Google::Off, Some(format!("daily cap of {} tiles reached", settings.cap)));
        }
        match &self.session {
            Session::Refused { until, reason, .. } if now < *until => (Google::Off, Some(reason.clone())),
            _ => (wanted, None),
        }
    }

    pub fn admit(&mut self, settings: &Settings, now: f64) -> Admit {
        if self.mode(settings, now).0 == Google::Off {
            return Admit::Refuse;
        }
        match &self.session {
            Session::Creating => Admit::Wait,
            Session::Ready { token, expiry_ms } if expiry_ms - now > REFRESH_MS => {
                let token = token.clone();
                if self.usage.take(utc_day(now), settings.cap) {
                    Admit::Go(token)
                } else {
                    Admit::Refuse
                }
            }
            _ => {
                self.session = Session::Creating;
                Admit::Create
            }
        }
    }

    /// A createSession reply: (HTTP status, body), status 0 when unreachable.
    pub fn session_created(&mut self, now: f64, status: u16, body: &[u8]) {
        self.session = match (status, parse_session(body, now)) {
            (200, Some((token, expiry_ms))) => Session::Ready { token, expiry_ms },
            (200, None) => self.refusal(now, BACKOFF_MS, "unexpected createSession reply".into()),
            _ => self.refused_by(now, status, body),
        };
    }

    /// A tile reply: what the cache gets. Refusals switch Google off for
    /// a while; a 400 drops the session (expired or revoked token).
    pub fn tile_answered(&mut self, now: f64, status: u16, body: &[u8]) -> Fetched {
        if matches!(status, 200 | 204 | 404) {
            self.strikes = 0;
        }
        match status {
            200 if !body.is_empty() => Fetched::Ok(body.to_vec()),
            200 | 204 | 404 => Fetched::Missing,
            400 => {
                if matches!(self.session, Session::Ready { .. }) {
                    self.session = Session::Idle;
                }
                Fetched::Failed
            }
            401 | 403 | 429 => {
                self.session = self.refused_by(now, status, body);
                Fetched::Refused
            }
            _ => Fetched::Failed,
        }
    }

    fn refused_by(&mut self, now: f64, status: u16, body: &[u8]) -> Session {
        let detail = error_status(body).map(|s| format!(" {s}")).unwrap_or_default();
        match status {
            401 | 403 => self.refusal(now, REJECTED_MS, format!("key rejected ({status}{detail}): check the Map Tiles API and key restrictions")),
            429 => self.refusal(now, BACKOFF_MS, format!("rate limited or out of quota (429{detail})")),
            0 => self.refusal(now, BACKOFF_MS, "can't reach Google".into()),
            _ => self.refusal(now, BACKOFF_MS, format!("createSession failed ({status}{detail})")),
        }
    }

    /// Backs off, doubling with each refusal in a row.
    fn refusal(&mut self, now: f64, base: f64, reason: String) -> Session {
        let wait = if base == REJECTED_MS { base } else { (base * f64::from(1u32 << self.strikes.min(5))).min(BACKOFF_MAX_MS) };
        self.strikes += 1;
        Session::Refused { until: now + wait, reason }
    }
}

/// The createSession body for satellite JPEG tiles.
pub fn session_request(language: &str, region: &str) -> String {
    serde_json::json!({ "mapType": "satellite", "language": language, "region": region, "imageFormat": "jpeg" }).to_string()
}

/// A BCP 47 tag like `de-CH` and its region (`CH`), else `en-US`/`US`.
pub fn locale(tag: &str) -> (String, String) {
    let parts: Vec<&str> = tag.split('-').collect();
    let ok = tag.len() <= 35
        && parts.first().is_some_and(|l| (2..=3).contains(&l.len()) && l.bytes().all(|b| b.is_ascii_alphabetic()))
        && parts.iter().all(|p| (1..=8).contains(&p.len()) && p.bytes().all(|b| b.is_ascii_alphanumeric()));
    let region = parts.iter().skip(1).find(|p| p.len() == 2 && p.bytes().all(|b| b.is_ascii_alphabetic()));
    match (ok, region) {
        (true, Some(r)) => (tag.to_string(), r.to_ascii_uppercase()),
        (true, None) => (tag.to_string(), "US".into()),
        _ => ("en-US".into(), "US".into()),
    }
}

/// (token, expiry in ms) from a createSession reply. `expiry` is epoch
/// seconds, as a string or a number.
pub fn parse_session(body: &[u8], now: f64) -> Option<(String, f64)> {
    #[derive(serde::Deserialize)]
    struct Reply {
        session: String,
        expiry: serde_json::Value,
    }
    let r: Reply = serde_json::from_slice(body).ok()?;
    let seconds = match &r.expiry {
        serde_json::Value::String(s) => s.parse::<f64>().ok()?,
        serde_json::Value::Number(n) => n.as_f64()?,
        _ => return None,
    };
    let expiry_ms = seconds * 1000.0;
    (google_token_ok(&r.session, MAX_TOKEN) && expiry_ms > now).then_some((r.session, expiry_ms))
}

/// Google's error enum (`PERMISSION_DENIED`, `RESOURCE_EXHAUSTED`), never
/// its message: shown to the user, it must not echo anything else.
fn error_status(body: &[u8]) -> Option<String> {
    let v: serde_json::Value = serde_json::from_slice(body).ok()?;
    let s = v.get("error")?.get("status")?.as_str()?;
    (s.len() <= 40 && !s.is_empty() && s.bytes().all(|b| b.is_ascii_uppercase() || b == b'_')).then(|| s.to_string())
}

/// What the Layers panel shows, written by the browser's source and the
/// aerial layer on the renderer's thread.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Status {
    pub mode: Google,
    /// Why Google is off although a key is set.
    pub reason: Option<String>,
    pub today: u32,
}

thread_local! {
    static SETTINGS: RefCell<Option<Settings>> = const { RefCell::new(None) };
    static STATUS: RefCell<Status> = RefCell::new(Status::default());
}

/// The settings in effect (browser: loaded from local storage once).
pub fn settings() -> Settings {
    SETTINGS.with(|s| s.borrow_mut().get_or_insert_with(storage::load).clone())
}

/// Applies and stores new settings.
pub fn set_settings(new: Settings) {
    storage::save(&new);
    SETTINGS.with(|s| *s.borrow_mut() = Some(new));
}

pub fn status() -> Status {
    STATUS.with(|s| s.borrow().clone())
}

pub fn update_status(f: impl FnOnce(&mut Status)) {
    STATUS.with(|s| f(&mut s.borrow_mut()));
}

#[cfg(target_arch = "wasm32")]
pub mod storage {
    //! Local storage only: never the Cache API, never a server.
    use super::{Settings, Usage, DEFAULT_CAP};
    const SETTINGS: &str = "tc-google-tiles";
    const USAGE: &str = "tc-google-usage";

    /// A key the page around the viewer supplies, as the car's dashboard
    /// does. None is ever compiled in: the bundle is public.
    pub fn host_key() -> String {
        js_sys::Reflect::get(&js_sys::global(), &"__FSDVIZ_GOOGLE_KEY__".into()).ok().and_then(|v| v.as_string()).unwrap_or_default()
    }

    fn store() -> Option<web_sys::Storage> {
        web_sys::window()?.local_storage().ok().flatten()
    }

    pub fn load() -> Settings {
        #[derive(serde::Deserialize)]
        struct Saved {
            #[serde(default)]
            key: String,
            #[serde(default)]
            cap: u32,
        }
        store()
            .and_then(|s| s.get_item(SETTINGS).ok().flatten())
            .and_then(|j| serde_json::from_str::<Saved>(&j).ok())
            .map_or_else(Settings::default, |s| Settings {
                key: s.key,
                cap: if s.cap == 0 { DEFAULT_CAP } else { s.cap },
                ..Settings::default()
            })
    }

    /// The user's choices only, never the built-in key.
    pub fn save(s: &Settings) {
        let Some(store) = store() else { return };
        let _ = if s == &Settings::default() {
            store.remove_item(SETTINGS)
        } else {
            store.set_item(SETTINGS, &serde_json::json!({ "key": s.key, "cap": s.cap }).to_string())
        };
    }

    pub fn usage() -> Usage {
        let text = store().and_then(|s| s.get_item(USAGE).ok().flatten()).unwrap_or_default();
        let mut parts = text.split(':').map(|p| p.parse::<u32>().ok());
        match (parts.next().flatten(), parts.next().flatten()) {
            (Some(day), Some(tiles)) => Usage { day, tiles },
            _ => Usage::default(),
        }
    }

    pub fn save_usage(u: Usage) {
        if let Some(store) = store() {
            let _ = store.set_item(USAGE, &format!("{}:{}", u.day, u.tiles));
        }
    }
}

#[cfg(not(target_arch = "wasm32"))]
pub mod storage {
    //! The AP pane has no settings: the controller holds the key.
    use super::Settings;
    pub fn host_key() -> String {
        String::new()
    }
    pub fn load() -> Settings {
        Settings::default()
    }
    pub fn save(_: &Settings) {}
}

#[cfg(test)]
mod tests {
    use super::*;

    const KEY: &str = "TEST_PLACEHOLDER_KEY_000000000000000000";
    const DAY: f64 = 86_400_000.0;

    fn on() -> Settings {
        Settings { key: KEY.into(), cap: 3, builtin: String::new() }
    }

    fn session(token: &str, expiry_ms: f64) -> Vec<u8> {
        format!(r#"{{"session":"{token}","expiry":"{}","tileWidth":256,"imageFormat":"jpeg"}}"#, expiry_ms / 1000.0).into_bytes()
    }

    #[test]
    fn no_key_means_no_google() {
        let mut c = Client::default();
        let none = Settings { builtin: String::new(), ..Settings::default() };
        assert_eq!(c.mode(&none, 0.0), (Google::Off, None));
        assert_eq!(c.admit(&none, 0.0), Admit::Refuse);
        let bad = Settings { key: "nope".into(), ..on() };
        assert_eq!(c.mode(&bad, 0.0).0, Google::Off);
        assert!(c.mode(&bad, 0.0).1.is_some());
        assert_eq!(c.mode(&on(), 0.0), (Google::On, None));
    }

    #[test]
    fn your_key_beats_the_built_in_one() {
        let builtin = "TEST_BUILTIN_PLACEHOLDER_0000000000000";
        let baked = Settings { key: String::new(), builtin: builtin.into(), ..on() };
        assert_eq!(baked.active(), Some((builtin, Origin::BuiltIn)));
        assert_eq!(baked.wanted(), Google::On);
        let yours = Settings { key: KEY.into(), ..baked.clone() };
        assert_eq!(yours.active(), Some((KEY, Origin::Yours)));
        assert_eq!(last4(builtin), "…0000");
        // Switching keys starts a new session.
        let mut c = Client::default();
        c.admit(&baked, 0.0);
        c.session_created(0.0, 200, &session("baked", 14.0 * DAY));
        assert_eq!(c.admit(&baked, 1.0), Admit::Go("baked".into()));
        assert_eq!(c.admit(&yours, 2.0), Admit::Create);
    }

    #[test]
    fn sessions_are_created_once_reused_and_refreshed_before_expiry() {
        let mut c = Client::default();
        let s = Settings { cap: 100, ..on() };
        assert_eq!(c.admit(&s, 0.0), Admit::Create);
        assert_eq!(c.admit(&s, 1.0), Admit::Wait, "one createSession at a time");
        c.session_created(10.0, 200, &session("tok-1", 14.0 * DAY));
        assert_eq!(c.admit(&s, 20.0), Admit::Go("tok-1".into()));
        assert_eq!(c.admit(&s, 13.0 * DAY), Admit::Go("tok-1".into()));
        // Within the last hour: a new session before the old one lapses.
        assert_eq!(c.admit(&s, 14.0 * DAY - 1_800_000.0), Admit::Create);
        c.session_created(14.0 * DAY, 200, &session("tok-2", 28.0 * DAY));
        assert_eq!(c.admit(&s, 14.0 * DAY + 1.0), Admit::Go("tok-2".into()));
        // A 400 drops the session (revoked token); the next tile renews it.
        assert_eq!(c.tile_answered(14.0 * DAY + 2.0, 400, b""), Fetched::Failed);
        assert_eq!(c.admit(&s, 14.0 * DAY + 3.0), Admit::Create);
        // A new key starts over.
        c.session_created(0.0, 200, &session("tok-3", 28.0 * DAY));
        let other = Settings { key: "TEST_PLACEHOLDER_KEY_111111111111111111".into(), ..s };
        assert_eq!(c.admit(&other, 15.0 * DAY), Admit::Create);
        // Expired, malformed or unsafe tokens are refused.
        assert_eq!(parse_session(&session("tok", 1000.0), 2000.0), None);
        assert_eq!(parse_session(&session("a&key=x", 9e12), 0.0), None);
        assert_eq!(parse_session(br#"{"session":"t","expiry":1700000000}"#, 0.0), Some(("t".into(), 1.7e12)));
        assert_eq!(parse_session(b"<html>", 0.0), None);
    }

    #[test]
    fn rejections_and_rate_limits_fall_back_and_back_off() {
        let mut c = Client::default();
        let s = Settings { cap: 100, ..on() };
        c.admit(&s, 0.0);
        c.session_created(0.0, 200, &session("tok", 14.0 * DAY));
        let body = br#"{"error":{"code":403,"message":"API key TEST_PLACEHOLDER_KEY_000000000000000000 not valid","status":"PERMISSION_DENIED"}}"#;
        assert_eq!(c.tile_answered(1.0, 403, body), Fetched::Refused);
        let (mode, why) = c.mode(&s, 2.0);
        let why = why.unwrap();
        assert_eq!(mode, Google::Off);
        assert!(why.contains("403 PERMISSION_DENIED") && !why.contains(KEY), "{why}");
        assert_eq!(c.admit(&s, 60_000.0), Admit::Refuse);
        // After 15 minutes it tries again with a new session.
        assert_eq!(c.admit(&s, 15.0 * 60_000.0 + 2.0), Admit::Create);
        c.session_created(15.0 * 60_000.0 + 3.0, 200, &session("tok", 14.0 * DAY));
        assert_eq!(c.tile_answered(15.0 * 60_000.0 + 4.0, 200, b"j"), Fetched::Ok(b"j".to_vec()), "a served tile resets the backoff");
        // 429s back off 1, 2, 4 minutes.
        let mut t = 16.0 * 60_000.0;
        for wait in [60_000.0, 120_000.0, 240_000.0] {
            assert!(matches!(c.admit(&s, t), Admit::Go(_) | Admit::Create));
            if matches!(c.session, Session::Creating) {
                c.session_created(t, 200, &session("tok", 14.0 * DAY));
                c.admit(&s, t);
            }
            assert_eq!(c.tile_answered(t, 429, br#"{"error":{"status":"RESOURCE_EXHAUSTED"}}"#), Fetched::Refused);
            assert!(matches!(&c.session, Session::Refused { until, reason, .. } if *until == t + wait && reason.contains("429 RESOURCE_EXHAUSTED")), "{:?}", c.session);
            t += wait;
        }
        // An unreachable createSession backs off too; other statuses map plainly.
        let mut c = Client::default();
        c.admit(&s, 0.0);
        c.session_created(0.0, 0, b"");
        assert_eq!(c.mode(&s, 1.0).1.as_deref(), Some("can't reach Google"));
        assert_eq!(c.tile_answered(1.0, 404, b""), Fetched::Missing);
        assert_eq!(c.tile_answered(1.0, 503, b""), Fetched::Failed);
        assert_eq!(c.tile_answered(1.0, 200, b"jpeg"), Fetched::Ok(b"jpeg".to_vec()));
    }

    #[test]
    fn the_daily_cap_falls_back_until_the_next_utc_day() {
        let mut c = Client::default();
        let s = on(); // cap 3
        c.admit(&s, 0.0);
        c.session_created(0.0, 200, &session("tok", 14.0 * DAY));
        for _ in 0..3 {
            assert_eq!(c.admit(&s, 1000.0), Admit::Go("tok".into()));
        }
        assert_eq!(c.admit(&s, 2000.0), Admit::Refuse);
        let (mode, why) = c.mode(&s, 2000.0);
        assert_eq!((mode, why.as_deref()), (Google::Off, Some("daily cap of 3 tiles reached")));
        assert_eq!(c.usage.today(utc_day(2000.0)), 3);
        assert_eq!(c.admit(&s, DAY + 1.0), Admit::Go("tok".into()));
        assert_eq!(c.usage, Usage { day: 1, tiles: 1 });
    }

    #[test]
    fn locales_and_requests_are_sanitised() {
        assert_eq!(locale("de-CH"), ("de-CH".into(), "CH".into()));
        assert_eq!(locale("fr"), ("fr".into(), "US".into()));
        assert_eq!(locale("\"},{\"x\":1"), ("en-US".into(), "US".into()));
        let req: serde_json::Value = serde_json::from_str(&session_request("de-CH", "CH")).unwrap();
        assert_eq!(req["mapType"], "satellite");
        assert_eq!(req["imageFormat"], "jpeg");
        assert_eq!(req["region"], "CH");
        assert_eq!(error_status(br#"{"error":{"status":"bad status; drop"}}"#), None);
    }
}
