//! A web server on this machine that misbehaves as told.
use std::collections::{HashMap, HashSet};
use std::io::{BufRead, BufReader, Write};
use std::net::{TcpListener, TcpStream};
use std::ops::Range;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant};

#[derive(Default)]
pub struct Script {
    pub latency: Duration,
    /// Bytes per second for all connections together.
    pub rate: Option<f64>,
    /// Every so many requests the connection breaks instead.
    pub lose: Option<u32>,
    /// Connections open, and then nothing comes.
    pub hung: bool,
    /// Connections break at once.
    pub offline: bool,
    pub missing: HashSet<String>,
    pub truncated: HashSet<String>,
    pub cut_once: HashSet<String>,
    pub ignore_range: bool,
    pub shift_range: bool,
    pub ranges: Vec<(String, Range<usize>)>,
    pub redirect: HashMap<String, String>,
    pub tampered: HashSet<String>,
    /// Requests by path, answered or not.
    pub asked: HashMap<String, u32>,
    pub connections: u32,
    pub sent: u64,
    /// Of the last request, as it came.
    pub request: String,
    free: Option<Instant>,
}

type Files = dyn Fn(&str) -> Option<Arc<[u8]>> + Send + Sync;

pub struct Server {
    pub url: String,
    script: Arc<Mutex<Script>>,
}

impl Server {
    pub fn new(files: impl Fn(&str) -> Option<Vec<u8>> + Send + Sync + 'static) -> Self {
        Self::shared(move |path| files(path).map(Arc::from))
    }

    pub fn shared(files: impl Fn(&str) -> Option<Arc<[u8]>> + Send + Sync + 'static) -> Self {
        let listener = TcpListener::bind("127.0.0.1:0").expect("a port");
        let url = format!("http://{}/maps", listener.local_addr().expect("an address"));
        let script = Arc::<Mutex<Script>>::default();
        let (files, shared): (Arc<Files>, _) = (Arc::new(files), Arc::downgrade(&script));
        // Both end with the server, at the next connection.
        std::thread::spawn(move || {
            for stream in listener.incoming().flatten() {
                let Some(script) = shared.upgrade() else { return };
                let files = files.clone();
                std::thread::spawn(move || serve(stream, &script, &*files));
            }
        });
        Self { url, script }
    }

    pub fn script(&self) -> MutexGuard<'_, Script> {
        lock(&self.script)
    }
}

fn lock(script: &Mutex<Script>) -> MutexGuard<'_, Script> {
    script.lock().unwrap_or_else(PoisonError::into_inner)
}

fn serve(mut stream: TcpStream, script: &Mutex<Script>, files: &Files) -> Option<()> {
    stream.set_nodelay(true).ok()?;
    lock(script).connections += 1;
    let mut input = BufReader::new(stream.try_clone().ok()?);
    loop {
        let mut request = String::new();
        while !request.ends_with("\r\n\r\n") {
            if input.read_line(&mut request).ok()? == 0 {
                return None;
            }
        }
        let path = request.split(' ').nth(1)?.strip_prefix("/maps/")?.to_owned();
        let range = request.lines().find_map(|l| {
            let (name, value) = l.split_once(": ")?;
            if !name.eq_ignore_ascii_case("Range") { return None; }
            let (a, b) = value.strip_prefix("bytes=")?.split_once('-')?;
            Some(a.parse::<usize>().ok()?..b.parse::<usize>().ok()?.checked_add(1)?)
        });
        let (latency, lost) = {
            let mut s = lock(script);
            s.request = request;
            *s.asked.entry(path.clone()).or_default() += 1;
            let count: u32 = s.asked.values().sum();
            (s.latency, s.offline || s.lose.is_some_and(|n| count.is_multiple_of(n)))
        };
        std::thread::sleep(latency);
        while lock(script).hung {
            std::thread::sleep(Duration::from_millis(20));
        }
        if lost {
            return None;
        }
        let (missing, truncated, tampered, range, shift) = {
            let mut s = lock(script);
            if let Some(to) = s.redirect.get(&path) {
                stream.write_all(format!("HTTP/1.1 302 Found\r\nLocation: {to}\r\nContent-Length: 0\r\n\r\n").as_bytes()).ok()?;
                continue;
            }
            if let Some(r) = &range { s.ranges.push((path.clone(), r.clone())); }
            (s.missing.contains(&path), s.truncated.contains(&path) || s.cut_once.remove(&path), s.tampered.contains(&path),
             range.filter(|_| !s.ignore_range), usize::from(s.shift_range))
        };
        let Some(file) = files(&path).filter(|_| !missing) else {
            stream.write_all(b"HTTP/1.1 404 Not Found\r\nContent-Length: 4\r\n\r\nnone").ok()?;
            continue;
        };
        let (status, mut body) = match range {
            Some(r) => (format!("206 Partial Content\r\nContent-Range: bytes {}-{}/{}", r.start + shift, r.end - 1, file.len()), file.get(r)?.to_vec()),
            None => ("200 OK".into(), file.to_vec()),
        };
        if tampered {
            *body.last_mut()? ^= 1;
        }
        stream.write_all(format!("HTTP/1.1 {status}\r\nContent-Length: {}\r\n\r\n", body.len()).as_bytes()).ok()?;
        for part in body[..if truncated { body.len() / 2 } else { body.len() }].chunks(8 << 10) {
            // All share one line.
            let until = {
                let mut s = lock(script);
                if s.offline {
                    return None;
                }
                s.sent += part.len() as u64;
                let now = Instant::now();
                let until = s.free.map_or(now, |f| f.max(now)) + Duration::from_secs_f64(s.rate.map_or(0., |r| part.len() as f64 / r));
                s.free = Some(until);
                until
            };
            std::thread::sleep(until.saturating_duration_since(Instant::now()));
            stream.write_all(part).ok()?;
        }
        if truncated {
            return None;
        }
    }
}
