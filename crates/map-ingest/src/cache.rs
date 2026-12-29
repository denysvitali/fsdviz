//! Downloaded files, each verified and written whole or not at all, and the
//! lock that pins them.
use crate::{Error, SourceInfo};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, BTreeSet};
use std::fs::File;
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::sync::Mutex;
use std::time::Duration;

/// How often to ask a server that is down, with twice the pause each time.
const TRIES: u32 = 6;
const PAUSE: Duration = Duration::from_millis(if cfg!(test) { 1 } else { 1000 });

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Entry {
    pub sha256: String,
    pub bytes: u64,
    /// Empty for what was made here.
    pub url: String,
}

/// The exact inputs of a region. Fetching again changes nothing while the
/// region stays the same. Delete the file to look for newer data.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Lock {
    /// Of the region's settings and this crate's formats.
    pub config: String,
    pub sources: Vec<SourceInfo>,
    /// By path within the cache.
    pub files: BTreeMap<String, Entry>,
    /// Optional sources that didn't answer. The next fetch asks again.
    pub missing: Vec<String>,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub catalogue: crate::stac::Catalogue,
}

impl Lock {
    pub fn path(cache: &Path, region: &str) -> PathBuf {
        cache.join("regions").join(region).join("lock.json")
    }

    pub fn read(path: &Path) -> Result<Self, Error> {
        serde_json::from_slice(&std::fs::read(path).map_err(Error::at(path))?).map_err(Error::at(path))
    }

    pub fn write(&self, path: &Path) -> Result<(), Error> {
        write(path, &serde_json::to_vec_pretty(self).map_err(Error::at(path))?)
    }
}

/// A file to be renamed into place once it is complete.
struct Pending(PathBuf);

impl Pending {
    fn new(target: &Path) -> Result<(Self, File), Error> {
        static NEXT: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        let n = NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let mut name = target.file_name().unwrap_or_default().to_owned();
        name.push(format!(".{}-{n}.part", std::process::id()));
        let path = target.with_file_name(name);
        std::fs::create_dir_all(path.parent().unwrap_or(target)).map_err(Error::at(target))?;
        let file = File::create(&path).map_err(Error::at(&path))?;
        Ok((Self(path), file))
    }
}

impl Drop for Pending {
    fn drop(&mut self) {
        // Gone already if it was renamed.
        let _ = std::fs::remove_file(&self.0);
    }
}

pub fn write(path: &Path, bytes: &[u8]) -> Result<(), Error> {
    let (pending, mut file) = Pending::new(path)?;
    file.write_all(bytes).and_then(|()| file.sync_all()).and_then(|()| std::fs::rename(&pending.0, path)).map_err(Error::at(path))
}

pub fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

/// The digest in hexadecimal, and the size.
pub fn hash<D: Digest>(path: &Path) -> std::io::Result<(String, u64)> {
    copy::<D>(&mut File::open(path)?, &mut std::io::sink())
}

fn copy<D: Digest>(from: &mut dyn Read, to: &mut dyn Write) -> std::io::Result<(String, u64)> {
    let (mut digest, mut bytes, mut buffer) = (D::new(), 0, vec![0; 1 << 18]);
    loop {
        let n = match from.read(&mut buffer) {
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
            n => n?,
        };
        if n == 0 { break; }
        digest.update(&buffer[..n]);
        to.write_all(&buffer[..n])?;
        bytes += n as u64;
    }
    Ok((hex(&digest.finalize()), bytes))
}

/// What a download must be, or it is an error page.
#[derive(Clone, Copy, Debug)]
pub enum Check<'a> {
    Starts(&'a [u8]),
    Sha256(&'a str),
}

pub enum Attempts { Once, Retry }

enum Request<'a> {
    File,
    Range(&'a str),
    Head,
    Json(Attempts),
}

pub fn sha256_hex(s: &str) -> Option<String> {
    (s.len() == 64 && s.bytes().all(|c| c.is_ascii_hexdigit())).then(|| s.to_ascii_lowercase())
}

/// The cache while fetching. Collects what the lock will list.
pub struct Store {
    pub root: PathBuf,
    agent: ureq::Agent,
    files: Mutex<BTreeMap<String, Entry>>,
    /// Asked for in this run and not there.
    absent: Mutex<BTreeSet<String>>,
}

impl Store {
    pub fn new(root: &Path) -> Self {
        let agent = ureq::Agent::config_builder()
            .user_agent("fsdviz-map-builder")
            .http_status_as_error(false)
            .timeout_connect(Some(Duration::from_secs(20)))
            .timeout_recv_response(Some(Duration::from_secs(120)))
            .timeout_recv_body(Some(Duration::from_secs(1800)))
            .build().into();
        Self { root: root.into(), agent, files: Mutex::default(), absent: Mutex::default() }
    }

    pub fn files(self) -> BTreeMap<String, Entry> {
        self.files.into_inner().unwrap()
    }

    pub fn snapshot(&self) -> BTreeMap<String, Entry> {
        self.files.lock().unwrap().clone()
    }

    pub fn list(&self, path: &str, entry: Entry) {
        self.files.lock().unwrap().insert(path.into(), entry);
    }

    /// Lists a file made here.
    pub fn made(&self, path: &str) -> Result<(), Error> {
        let full = self.root.join(path);
        let (sha256, bytes) = hash::<Sha256>(&full).map_err(Error::at(&full))?;
        self.list(path, Entry { sha256, bytes, url: String::new() });
        Ok(())
    }

    /// Makes sure of a file. False if the server says there is none.
    pub fn get(&self, path: &str, url: &str, check: Check) -> Result<bool, Error> {
        if self.files.lock().unwrap().contains_key(path) { return Ok(true); }
        if self.absent.lock().unwrap().contains(path) { return Ok(false); }
        let full = self.root.join(path);
        let mut found = hash::<Sha256>(&full).ok().filter(|(sha, _)| !matches!(check, Check::Sha256(want) if want != sha));
        if found.is_none() {
            found = self.download::<Sha256>(&full, url, check)?;
        }
        let Some((sha256, bytes)) = found else {
            self.absent.lock().unwrap().insert(path.into());
            return Ok(false);
        };
        self.list(path, Entry { sha256, bytes, url: url.into() });
        Ok(true)
    }

    /// Without listing it.
    pub fn download<D: Digest>(&self, full: &Path, url: &str, check: Check) -> Result<Option<(String, u64)>, Error> {
        self.request(url, Request::File, |response| {
            let (pending, mut file) = Pending::new(full)?;
            let (digest, bytes) = copy::<D>(&mut response.into_body().into_reader(), &mut file).map_err(Error::at(url))?;
            match check {
                Check::Sha256(want) if want != digest => return Err(Error(format!("{url}: SHA-256 is {digest} instead of {want}"))),
                Check::Starts(want) => {
                    let mut start = vec![0; want.len()];
                    File::open(&pending.0).and_then(|mut f| f.read_exact(&mut start)).map_err(Error::at(url))?;
                    if start != want { return Err(Error(format!("{url}: unexpected content"))); }
                }
                Check::Sha256(_) => {}
            }
            file.sync_all().and_then(|()| std::fs::rename(&pending.0, full)).map_err(Error::at(full))?;
            Ok((digest, bytes))
        })
    }

    pub fn json(&self, url: &str, attempts: Attempts) -> Result<serde_json::Value, Error> {
        self.request(url, Request::Json(attempts), |response| serde_json::from_reader(response.into_body().into_reader()).map_err(Error::at(url)))?
            .ok_or_else(|| Error(format!("{url}: not found")))
    }

    /// The digest swisstopo publishes on the object itself. Do not use
    /// an ETag, which can identify a multipart upload instead of its bytes.
    pub fn published_sha256(&self, url: &str) -> Result<Option<String>, Error> {
        self.request(url, Request::Head, |response| {
            response.headers().get("x-amz-meta-sha256").and_then(|h| h.to_str().ok())
                .and_then(sha256_hex).ok_or_else(|| Error(format!("{url}: invalid or missing SHA-256")))
        })
    }

    /// A slice of a large published archive. Never read the whole file
    /// into memory if the server ignores the Range header.
    pub fn range(&self, url: &str, range: &str) -> Result<Vec<u8>, Error> {
        self.request(url, Request::Range(range), |response| {
            let mut bytes = Vec::new();
            response.into_body().into_reader().read_to_end(&mut bytes).map_err(Error::at(url))?;
            Ok(bytes)
        })?.ok_or_else(|| Error(format!("{url}: not found")))
    }

    /// None for a 404. Outages and broken transfers are tried again.
    fn request<T>(&self, url: &str, method: Request<'_>, mut read: impl FnMut(ureq::http::Response<ureq::Body>) -> Result<T, Error>) -> Result<Option<T>, Error> {
        let expected = if matches!(method, Request::Range(_)) { 206 } else { 200 };
        let tries = if matches!(method, Request::Json(Attempts::Once)) { 1 } else { TRIES };
        let mut last = Error(String::new());
        for attempt in 0..tries {
            if attempt > 0 { std::thread::sleep(PAUSE * (1 << (attempt - 1))); }
            let request = match method {
                Request::Head => self.agent.head(url),
                Request::Range(range) => self.agent.get(url).header("Range", range),
                _ => self.agent.get(url),
            };
            match request.call() {
                Err(e) => last = Error(format!("{url}: {e}")),
                Ok(response) => match response.status().as_u16() {
                    code if code == expected => match read(response) {
                        Ok(value) => return Ok(Some(value)),
                        Err(e) => last = e,
                    },
                    404 | 410 => return Ok(None),
                    status => {
                        last = Error(format!("{url}: status {status}"));
                        if status < 500 && status != 429 && status != 408 { break; }
                    }
                },
            }
        }
        Err(last)
    }
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use std::io::{BufRead, BufReader};

    /// A folder that goes away.
    pub struct Temp(pub PathBuf);

    impl Temp {
        pub fn new(name: &str) -> Self {
            let path = std::env::temp_dir().join(format!("map-ingest-{name}-{}", std::process::id()));
            let _ = std::fs::remove_dir_all(&path);
            std::fs::create_dir_all(&path).unwrap();
            Self(path)
        }
    }

    impl Drop for Temp {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    /// Answers one request with each of these, then stops.
    fn serve(answers: Vec<&'static str>) -> String {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let url = format!("http://{}/file", listener.local_addr().unwrap());
        std::thread::spawn(move || for answer in answers {
            let (mut stream, _) = listener.accept().unwrap();
            let request: Vec<_> = BufReader::new(&stream).lines().map_while(Result::ok).take_while(|l| !l.is_empty()).collect();
            assert!(request.iter().any(|l| l.eq_ignore_ascii_case("user-agent: fsdviz-map-builder")), "{request:?}");
            stream.write_all(answer.as_bytes()).unwrap();
        });
        url
    }

    #[test]
    fn object_metadata_needs_a_complete_digest() {
        let temp = Temp::new("digest");
        let store = Store::new(&temp.0);
        let valid = "HTTP/1.1 200 OK\r\nConnection: close\r\nx-amz-meta-sha256: 0123456789ABCDEF0123456789ABCDEF0123456789ABCDEF0123456789ABCDEF\r\nContent-Length: 12345678\r\n\r\n";
        assert_eq!(store.published_sha256(&serve(vec![valid])).unwrap(), Some("0123456789abcdef".repeat(4)));
        let short = "HTTP/1.1 200 OK\r\nConnection: close\r\nx-amz-meta-sha256: 1234\r\nContent-Length: 0\r\n\r\n";
        assert!(store.published_sha256(&serve(vec![short; TRIES as usize])).is_err());
    }

    #[test]
    fn retries_verifies_and_reuses() {
        let temp = Temp::new("store");
        const OK: &str = "HTTP/1.1 200 OK\r\nConnection: close\r\nContent-Length: 4\r\n\r\ndata";
        const DOWN: &str = "HTTP/1.1 503 Down\r\nConnection: close\r\nContent-Length: 0\r\n\r\n";
        const CUT: &str = "HTTP/1.1 200 OK\r\nConnection: close\r\nContent-Length: 9\r\n\r\ndata";
        const NONE: &str = "HTTP/1.1 404 None\r\nConnection: close\r\nContent-Length: 0\r\n\r\n";
        let store = Store::new(&temp.0);
        assert!(store.get("a/b", &serve(vec![DOWN, CUT, OK]), Check::Starts(b"da")).unwrap());
        assert_eq!(std::fs::read(temp.0.join("a/b")).unwrap(), b"data");
        // From the disk, without a server.
        assert!(Store::new(&temp.0).get("a/b", "http://127.0.0.1:1/", Check::Starts(b"da")).unwrap());
        assert!(!store.get("a/c", &serve(vec![NONE]), Check::Starts(b"")).unwrap());
        assert!(store.get("a/d", &serve(vec![OK; TRIES as usize]), Check::Sha256("00")).is_err());
        assert_eq!(std::fs::read_dir(temp.0.join("a")).unwrap().count(), 1);
        let files = store.files();
        assert_eq!(files.len(), 1);
        assert_eq!(files["a/b"].sha256, "3a6eb0790f39ac87c94f3856b2dd2c5d110e6811602261a9a923d3bb23adc8b7");
    }
}
