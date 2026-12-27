//! A store on a web server, natively. Requests carry a path and nothing else:
//! no position, no identifier, no cookie.
use std::io::Read;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Mutex, PoisonError};
use std::time::{Duration, Instant};

const CONNECT: Duration = Duration::from_secs(8);
/// A connection that says nothing for so long is dead.
const SILENCE: Duration = Duration::from_secs(6);
/// Just under what a [`crate::Map`] waits.
const BODY: Duration = Duration::from_secs(50);
/// Between two attempts of a client that is offline.
const PAUSE: [Duration; 2] = [Duration::from_secs(1), Duration::from_secs(16)];

#[derive(Debug, PartialEq)]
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

pub struct Net {
    base: String,
    agent: ureq::Agent,
    gate: Mutex<Gate>,
}

impl Net {
    /// `base` is the store's address. Plain HTTP only suits this machine.
    pub fn new(base: &str, connections: usize) -> Result<Self, String> {
        let base = format!("{}/", base.trim_end_matches('/'));
        let host = base.strip_prefix("http://").map(|rest| rest.split(['/', ':']).next().unwrap_or_default());
        if !base.starts_with("https://") && !matches!(host, Some("localhost" | "127.0.0.1")) {
            return Err(format!("{base} is not an https:// address"));
        }
        Ok(Self { base, agent: agent(connections), gate: Mutex::default() })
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
        let tried = !self.up();
        if !self.enter() {
            return Answer::Down;
        }
        let answer = self.ask(path, max, stop);
        match answer {
            Answer::Stopped if !tried => {}
            // Nobody learnt anything: let the next one try at once.
            Answer::Stopped => self.gate().closed = Some(Instant::now()),
            _ => self.leave(answer != Answer::Down, tried),
        }
        answer
    }

    fn ask(&self, path: &str, max: u32, stop: &AtomicBool) -> Answer {
        let Ok(mut response) = self.agent.get(format!("{}{path}", self.base)).call() else { return Answer::Down };
        match response.status().as_u16() {
            200 => {}
            // Object stores answer 403 to whoever may not list them.
            403 | 404 | 410 => return Answer::Missing,
            408 | 429 | 500.. => return Answer::Down,
            _ => return Answer::Wrong,
        }
        let length = response.body().content_length();
        if length.is_some_and(|l| l > u64::from(max)) {
            return Answer::Wrong;
        }
        let mut bytes = Vec::with_capacity(length.unwrap_or(0) as usize);
        let mut body = response.body_mut().as_reader().take(u64::from(max) + 1);
        let mut part = [0; 16 << 10];
        loop {
            if stop.load(Ordering::Relaxed) {
                return Answer::Stopped;
            }
            match body.read(&mut part) {
                Ok(0) if bytes.len() > max as usize => return Answer::Wrong,
                Ok(0) => return Answer::Bytes(bytes),
                Ok(n) => bytes.extend_from_slice(&part[..n]),
                Err(_) => return Answer::Down,
            }
        }
    }
}

fn agent(connections: usize) -> ureq::Agent {
    ureq::Agent::config_builder()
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
