//! A store on a web server, natively. Only a path and possibly a byte range:
//! no position, no identifier, no cookie.
use super::packs::{Packs, Span};
use std::collections::HashMap;
use std::io::Read;
use std::ops::Range;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Mutex, PoisonError};
use std::time::{Duration, Instant};
use ureq::ResponseExt;

const CONNECT: Duration = Duration::from_secs(8);
/// A connection that says nothing for so long is dead.
const SILENCE: Duration = Duration::from_secs(6);
/// Just under what a [`crate::Map`] waits.
const BODY: Duration = Duration::from_secs(50);
/// Between two attempts of a client that is offline.
const PAUSE: [Duration; 2] = [Duration::from_secs(1), Duration::from_secs(16)];

#[derive(Clone, Debug, PartialEq)]
pub enum Answer {
    Bytes(Vec<u8>),
    Missing,
    /// Larger than allowed, or an answer that makes no sense.
    Wrong,
    /// No connection, or a server in trouble. Not asked at all while it is
    /// known to be down.
    Down,
    Stopped,
}

/// When the connection may be tried again.
#[derive(Default)]
struct Gate {
    failures: u32,
    /// While set, one request at a time goes out to try.
    closed: Option<Instant>,
    returns: u64,
}

/// Aggregate goodput over busy time. A park between requests doesn't count,
/// and four connections sharing one link don't make it four times slower.
#[derive(Default)]
struct Meter {
    active: usize,
    since: Option<Instant>,
    elapsed: Duration,
    bytes: u64,
    rate: Option<u32>,
}

impl Meter {
    fn start(&mut self, now: Instant) {
        self.active += 1;
        self.since.get_or_insert(now);
    }

    fn finish(&mut self, now: Instant, bytes: u64) {
        self.active -= 1;
        self.elapsed += now.saturating_duration_since(self.since.take().unwrap_or(now));
        self.since = (self.active > 0).then_some(now);
        self.bytes += bytes;
        if self.bytes >= 512 << 10 || self.bytes >= 32 << 10 && self.elapsed >= Duration::from_millis(500) {
            let sample = self.bytes as f64 / self.elapsed.as_secs_f64();
            self.rate = Some(self.rate.map_or(sample, |old| (f64::from(old) + sample) / 2.) as u32);
            self.elapsed = Duration::ZERO;
            self.bytes = 0;
        }
    }
}

pub struct Net {
    base: String,
    agent: ureq::Agent,
    gate: Mutex<Gate>,
    meter: Mutex<Meter>,
    pub packs: Option<Packs>,
    // A release asset redirects to a temporary URL. Keep it in memory only.
    redirects: Mutex<HashMap<String, (Instant, String)>>,
}

impl Net {
    /// `base` is the store's address. Plain HTTP only suits this machine.
    pub fn new(base: &str, connections: usize) -> Result<Self, String> {
        let (base, packs) = match base.strip_suffix(".fsdmap") {
            Some(url) => {
                let (base, channel) = url.rsplit_once('/').ok_or("missing release URL")?;
                if channel.is_empty() || !channel.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'-') {
                    return Err("invalid map channel".into());
                }
                (base, Some(Packs::new(channel)))
            }
            None => (base, None),
        };
        let base = format!("{}/", base.trim_end_matches('/'));
        let host = base.strip_prefix("http://").map(|rest| rest.split(['/', ':']).next().unwrap_or_default());
        if !base.starts_with("https://") && !matches!(host, Some("localhost" | "127.0.0.1")) {
            return Err(format!("{base} is not an https:// address"));
        }
        let agent = agent(connections, base.starts_with("https://"));
        Ok(Self { base, agent, gate: Mutex::default(), meter: Mutex::default(), packs, redirects: Mutex::default() })
    }

    fn meter(&self) -> std::sync::MutexGuard<'_, Meter> {
        self.meter.lock().unwrap_or_else(PoisonError::into_inner)
    }

    pub fn rate(&self) -> Option<u32> {
        self.meter().rate
    }

    // About a second of data, or a single frame on slow connections.
    pub fn batch_limit(&self) -> u32 {
        match self.rate() {
            Some(rate) if rate < 256 << 10 => 0,
            Some(rate) => rate.min(2 << 20),
            None => 256 << 10,
        }
    }

    /// Whether the last attempts got through.
    pub fn up(&self) -> bool {
        self.gate().closed.is_none()
    }

    /// How often it came back.
    pub fn returns(&self) -> u64 {
        self.gate().returns
    }

    fn gate(&self) -> std::sync::MutexGuard<'_, Gate> {
        self.gate.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn enter(&self) -> bool {
        let mut gate = self.gate();
        let now = Instant::now();
        match gate.closed {
            Some(until) if now < until => false,
            // The others wait for how this one fares.
            Some(_) => {
                gate.closed = Some(now + CONNECT + SILENCE);
                true
            }
            None => true,
        }
    }

    fn leave(&self, up: bool, tried: bool) {
        let mut gate = self.gate();
        if up {
            *gate = Gate { returns: gate.returns + u64::from(gate.closed.is_some()), ..Default::default() };
        } else if tried || gate.closed.is_none() {
            gate.failures += 1;
            // One lost connection says little.
            if gate.failures > 1 {
                gate.closed = Some(Instant::now() + (PAUSE[0] * 2u32.pow((gate.failures - 2).min(6))).min(PAUSE[1]));
            }
        }
    }

    /// Blocks. `stop` ends it early.
    pub fn get(&self, path: &str, max: u32, stop: &AtomicBool) -> Answer {
        let file;
        let path = if let Some(packs) = &self.packs {
            let Some(name) = packs.metadata(path) else { return Answer::Missing };
            file = name;
            &file
        } else { path };
        self.fetch(path, max, None, || stop.load(Ordering::Relaxed))
    }

    pub fn range(&self, span: &Span, stop: impl Fn() -> bool) -> Answer {
        self.fetch(&span.asset, span.bytes.end - span.bytes.start, Some(span.bytes.clone()), stop)
    }

    fn fetch(&self, path: &str, max: u32, range: Option<Range<u32>>, stop: impl Fn() -> bool) -> Answer {
        let tried = !self.up();
        if !self.enter() {
            return Answer::Down;
        }
        self.meter().start(Instant::now());
        let answer = self.ask(path, max, range, stop);
        let bytes = match &answer { Answer::Bytes(b) => b.len() as u64, _ => 0 };
        self.meter().finish(Instant::now(), bytes);
        match answer {
            Answer::Stopped if !tried => {}
            // Nobody learnt anything: let the next one try at once.
            Answer::Stopped => self.gate().closed = Some(Instant::now()),
            _ => self.leave(answer != Answer::Down, tried),
        }
        answer
    }

    fn ask(&self, path: &str, max: u32, mut range: Option<Range<u32>>, stop: impl Fn() -> bool) -> Answer {
        let url = format!("{}{path}", self.base);
        let redirects = || self.redirects.lock().unwrap_or_else(PoisonError::into_inner);
        let mut direct = range.as_ref().and_then(|_| {
            redirects().get(path).filter(|(at, _)| at.elapsed() < Duration::from_secs(600)).map(|(_, url)| url.clone())
        });
        let mut bytes = Vec::new();
        let mut resumed = false;
        loop {
            if stop() { return Answer::Stopped; }
            let mut request = self.agent.get(direct.as_ref().unwrap_or(&url));
            if let Some(r) = &range {
                request = request.header("Accept-Encoding", "identity").header("Range", format!("bytes={}-{}", r.start, r.end - 1));
            }
            let Ok(mut response) = request.call() else { return Answer::Down };
            match response.status().as_u16() {
                200 if range.is_none() => {}
                206 if range.as_ref().is_some_and(|r| partial(&response, r)) => {
                    let target = response.get_uri();
                    if direct.is_none() && target != url.as_str() && target.scheme_str() == Some("https") {
                        let mut cache = redirects();
                        cache.retain(|_, (at, _)| at.elapsed() < Duration::from_secs(600));
                        cache.insert(path.into(), (Instant::now(), target.to_string()));
                    }
                }
                // Signed URLs expire. Try the original address once.
                401 | 403 | 404 | 410 | 618 if direct.is_some() => {
                    redirects().remove(path);
                    direct = None;
                    continue;
                }
                403 | 404 | 410 => return Answer::Missing,
                408 | 429 | 500.. => return Answer::Down,
                // An ignored Range might send hundreds of megabytes.
                _ => return Answer::Wrong,
            }
            let left = u64::from(max) - bytes.len() as u64;
            let length = response.body().content_length();
            if length.is_some_and(|l| l > left || range.is_some() && l != left) {
                return Answer::Wrong;
            }
            bytes.reserve(length.unwrap_or(0) as usize);
            let mut body = response.body_mut().as_reader().take(left + 1);
            let mut part = [0; 16 << 10];
            loop {
                if stop() { return Answer::Stopped; }
                match body.read(&mut part) {
                    Ok(0) if range.is_none() || bytes.len() == max as usize => return Answer::Bytes(bytes),
                    Ok(0) | Err(_) => break,
                    Ok(n) if bytes.len() + n > max as usize => return Answer::Wrong,
                    Ok(n) => bytes.extend_from_slice(&part[..n]),
                }
            }
            // Only immutable packs can be resumed. The combined answer must
            // still pass the original hashes before any frame is cached.
            let Some(r) = range.as_mut().filter(|_| !resumed && !bytes.is_empty() && bytes.len() < max as usize) else { return Answer::Down };
            r.start += bytes.len() as u32;
            resumed = true;
        }
    }
}

fn partial(response: &ureq::http::Response<ureq::Body>, expected: &Range<u32>) -> bool {
    let headers = response.headers();
    if headers.get("content-encoding").is_some_and(|h| h != "identity") { return false; }
    let mut fields = headers.get_all("content-range").iter();
    let Some((bounds, size)) = fields.next().and_then(|h| h.to_str().ok()).and_then(|s| s.split_once('/')) else { return false };
    fields.next().is_none() && bounds == format!("bytes {}-{}", expected.start, expected.end - 1)
        && size.parse::<u32>().is_ok_and(|n| n >= expected.end && n <= map_format::pack::PART)
}

fn agent(connections: usize, https: bool) -> ureq::Agent {
    ureq::Agent::config_builder()
        .https_only(https)
        .user_agent("fsdviz-map")
        .http_status_as_error(false)
        .max_redirects(3)
        .max_idle_connections(connections)
        .max_idle_connections_per_host(connections)
        .timeout_resolve(Some(CONNECT))
        .timeout_connect(Some(CONNECT))
        .timeout_recv_response(Some(SILENCE))
        .timeout_per_read(Some(SILENCE))
        .timeout_recv_body(Some(BODY))
        .build().into()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shared_rate_ignores_idle_time_and_adjusts_range_size() {
        let net = Net::new("https://example.org/rolling.fsdmap", 4).unwrap();
        let now = Instant::now();
        let second = Duration::from_secs(1);
        assert_eq!(net.batch_limit(), 256 << 10);
        // Two downloads taking one second together, one slow line.
        let mut meter = net.meter();
        meter.start(now);
        meter.start(now);
        meter.finish(now + second / 4, 30_000);
        meter.finish(now + second, 95_000);
        drop(meter);
        assert_eq!(net.rate(), Some(125_000));
        assert_eq!(net.batch_limit(), 0);
        // The next burst, after a minute of driving on cached data.
        net.meter().start(now + second * 61);
        net.meter().finish(now + second * 62, 1_875_000);
        assert_eq!(net.batch_limit(), 1_000_000);
        net.meter().start(now + second * 62);
        net.meter().finish(now + second * 63, 10_000_000);
        assert_eq!(net.batch_limit(), 2 << 20);
    }
}
