//! A web server on this machine that misbehaves as told.
use std::collections::{HashMap, HashSet};
use std::io::{BufRead, BufReader, Write};
use std::net::{TcpListener, TcpStream};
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
    pub tampered: HashSet<String>,
    /// Requests by path, answered or not.
    pub asked: HashMap<String, u32>,
    pub connections: u32,
    pub sent: u64,
    /// Of the last request, as it came.
    pub request: String,
    free: Option<Instant>,
}

type Files = dyn Fn(&str) -> Option<Vec<u8>> + Send + Sync;

pub struct Server {
    pub url: String,
    script: Arc<Mutex<Script>>,
}

impl Server {
    pub fn new(files: impl Fn(&str) -> Option<Vec<u8>> + Send + Sync + 'static) -> Self {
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
        let (missing, truncated, tampered) = {
            let s = lock(script);
            (s.missing.contains(&path), s.truncated.contains(&path), s.tampered.contains(&path))
        };
        let Some(mut body) = files(&path).filter(|_| !missing) else {
            stream.write_all(b"HTTP/1.1 404 Not Found\r\nContent-Length: 4\r\n\r\nnone").ok()?;
            continue;
        };
        if tampered {
            *body.last_mut()? ^= 1;
        }
        stream.write_all(format!("HTTP/1.1 200 OK\r\nContent-Length: {}\r\n\r\n", body.len()).as_bytes()).ok()?;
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
