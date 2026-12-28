use super::folder::read;
use super::Fetched;
use map_format::object::{hash, hex, snapshot_id};
use map_format::proto::Channel;
use map_format::Message;
use std::io::{ErrorKind, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Mutex;
use std::time::{Duration, SystemTime};
use std::{fs, io};

const DAY: Duration = Duration::from_secs(24 * 3600);
/// Marks the directory as ours, and tells backups to skip it.
const TAG: &str = "CACHEDIR.TAG";
/// Directories on their way out.
const GONE: &str = "gone-";
const SIGNATURE: &[u8] = b"Signature: 8a477f597d28d172789f06886806bc55\n# Map tiles, see docs/hosting.md. Safe to delete at any time.\n";

/// Whether the bytes are what their path says. A channel has no hash, so it
/// only has to name a snapshot.
pub fn genuine(path: &str, bytes: &[u8]) -> bool {
    match path.split_once('/') {
        Some(("objects", rest)) => rest.get(3..).is_some_and(|name| name == hex(&hash(bytes))),
        Some(("snapshots", name)) => name.strip_suffix(".pb").is_some_and(|id| id == snapshot_id(bytes)),
        Some(("channels", _)) => Channel::decode(bytes).is_ok_and(|c| super::is_id(&c.snapshot)),
        _ => false,
    }
}

/// A store on disk that forgets what was used least recently. Processes may
/// share it: files appear whole by renaming and nothing else is ever trusted.
/// A power cut can leave a file empty or damaged. Its hash gives that away
/// when it is read, so only the few files a start depends on are synced.
pub struct Cache {
    root: PathBuf,
    budget: u64,
    /// Bytes since the last trim.
    written: AtomicU64,
    trimming: Mutex<()>,
}

impl Cache {
    /// Refuses a directory with a store that somebody else put there: it
    /// would be thinned out.
    pub fn new(root: PathBuf, budget: u64) -> Result<Self, String> {
        if root.join("objects").exists() && !root.join(TAG).exists() {
            return Err(format!("{} holds a map store, not a cache", root.display()));
        }
        // The first write looks at what is there.
        Ok(Self { root, budget, written: AtomicU64::new(budget), trimming: Mutex::default() })
    }

    pub fn read(&self, path: &str, max: u32) -> Option<Vec<u8>> {
        match read(&self.root, path, max) {
            Fetched::Bytes(bytes) if genuine(path, &bytes) => {
                self.touch(path);
                Some(bytes)
            }
            Fetched::Missing => None,
            _ => {
                let _ = fs::remove_file(self.root.join(path));
                None
            }
        }
    }

    /// Whether an object is there in full, without reading it.
    pub fn has(&self, path: &str, size: u32) -> bool {
        let there = fs::symlink_metadata(self.root.join(path)).is_ok_and(|m| m.is_file() && m.len() == u64::from(size));
        if there {
            self.touch(path);
        }
        there
    }

    /// Time since it was written or last used, to a day.
    pub fn age(&self, path: &str) -> Option<Duration> {
        let then = fs::symlink_metadata(self.root.join(path)).ok()?.modified().ok()?;
        // A time to come is from a clock that was wrong.
        Some(SystemTime::now().duration_since(then).unwrap_or(Duration::MAX))
    }

    /// At most one write a day to a file that is only read. A channel's time
    /// says when it was checked.
    fn touch(&self, path: &str) {
        if !path.starts_with("channels/") && self.age(path).is_some_and(|a| a > DAY) {
            let _ = fs::File::open(self.root.join(path)).and_then(|f| f.set_modified(SystemTime::now()));
        }
    }

    /// `durable` survives a power cut from here on. Slow on flash.
    pub fn put(&self, path: &str, bytes: &[u8], durable: bool) -> io::Result<()> {
        let done = self.write(path, bytes, durable);
        if done.as_ref().is_err_and(|e| e.kind() == ErrorKind::StorageFull) {
            self.trim(true);
        } else if self.written.fetch_add(bytes.len() as u64, Ordering::Relaxed) >= self.budget / 50 {
            self.trim(false);
        }
        done
    }

    fn write(&self, path: &str, bytes: &[u8], durable: bool) -> io::Result<()> {
        static NEXT: AtomicU64 = AtomicU64::new(0);
        let (dir, _) = path.rsplit_once('/').ok_or(ErrorKind::InvalidInput)?;
        self.directory("tmp")?;
        // Before there is anything that could pass for a store.
        if !self.root.join(TAG).exists() {
            fs::write(self.root.join(TAG), SIGNATURE)?;
        }
        self.directory(dir)?;
        let since = SystemTime::UNIX_EPOCH.elapsed().unwrap_or_default().as_nanos();
        let stage = self.root.join(format!("tmp/{}-{since:x}-{}", std::process::id(), NEXT.fetch_add(1, Ordering::Relaxed)));
        let write = || {
            let mut file = fs::OpenOptions::new().write(true).create_new(true).open(&stage)?;
            file.write_all(bytes)?;
            if durable {
                file.sync_all()?;
            }
            fs::rename(&stage, self.root.join(path))
        };
        write().inspect_err(|_| {
            let _ = fs::remove_file(&stage);
        })
    }

    /// Makes a directory below the root, never through a symbolic link.
    /// Nobody else may look: it tells where the car has been.
    fn directory(&self, path: &str) -> io::Result<()> {
        let mut builder = fs::DirBuilder::new();
        #[cfg(unix)]
        std::os::unix::fs::DirBuilderExt::mode(&mut builder, 0o700);
        if !self.root.exists() {
            builder.recursive(true).create(&self.root)?;
            builder.recursive(false);
        }
        let mut at = self.root.clone();
        for part in path.split('/') {
            at.push(part);
            match builder.create(&at) {
                Err(e) if e.kind() != ErrorKind::AlreadyExists => return Err(e),
                Err(_) if !fs::symlink_metadata(&at)?.is_dir() => return Err(ErrorKind::NotADirectory.into()),
                _ => {}
            }
        }
        Ok(())
    }

    /// Our files, whatever else lies around.
    fn files(&self) -> Vec<(SystemTime, u64, PathBuf)> {
        let hex = |name: &str, n: usize| name.len() == n && name.bytes().all(|b| b.is_ascii_hexdigit());
        let mut dirs: Vec<_> = list(&self.root.join("objects")).filter(|(name, m, _)| m.is_dir() && hex(name, 2)).map(|d| (d.2, 64)).collect();
        dirs.push((self.root.join("snapshots"), 20));
        dirs.iter().flat_map(|(dir, n)| list(dir).filter(|(name, m, _)| m.is_file() && hex(name.trim_end_matches(".pb"), *n)))
            .map(|(_, m, path)| (m.modified().unwrap_or(SystemTime::UNIX_EPOCH), m.len(), path)).collect()
    }

    /// Deletes the least recently used down to 85 % of the budget, or of what
    /// there is on a `full` disk. Four processes that each write 2 % more
    /// before they look again stay within it.
    fn trim(&self, full: bool) {
        let Ok(_alone) = self.trimming.try_lock() else { return };
        self.written.store(0, Ordering::Relaxed);
        let now = SystemTime::now();
        for (_, m, path) in list(&self.root.join("tmp")) {
            // Whoever wrote it was cut off.
            if m.modified().is_ok_and(|t| now.duration_since(t).map_or(true, |age| age > Duration::from_secs(3600))) {
                let _ = fs::remove_file(path);
            }
        }
        let _ = self.bury();
        let mut files = self.files();
        let mut total: u64 = files.iter().map(|f| f.1).sum();
        let most = if full { self.budget.min(total) } else { self.budget };
        if total <= most && !full {
            return;
        }
        // Starting without a network needs the snapshots.
        let pinned: Vec<_> = list(&self.root.join("channels")).filter_map(|c| Channel::decode(&fs::read(c.2).ok()?[..]).ok())
            .flat_map(|c| std::iter::once(c.snapshot).chain(c.previous.into_iter().take(1))).map(|id| self.root.join(format!("snapshots/{id}.pb"))).collect();
        files.sort_by_key(|f| if f.0 > now + DAY { SystemTime::UNIX_EPOCH } else { f.0 });
        for (_, size, path) in files.iter().filter(|f| !pinned.contains(&f.2)) {
            if total <= most / 20 * 17 {
                break;
            }
            if fs::remove_file(path).is_ok() {
                total -= size;
            }
        }
    }

    /// Forgets everything, and with it where the car has been.
    pub fn clear(&self) -> io::Result<()> {
        let since = SystemTime::UNIX_EPOCH.elapsed().unwrap_or_default().as_nanos();
        for dir in ["channels", "snapshots", "objects", "tmp"] {
            // Moved away first: others may be writing there.
            match fs::rename(self.root.join(dir), self.root.join(format!("{GONE}{dir}-{since:x}"))) {
                Err(e) if e.kind() != ErrorKind::NotFound => return Err(e),
                _ => {}
            }
        }
        self.bury()
    }

    /// Also what a cut-off [`Self::clear`] left.
    fn bury(&self) -> io::Result<()> {
        list(&self.root).filter(|f| f.0.starts_with(GONE)).try_for_each(|f| match fs::remove_dir_all(f.2) {
            Err(e) if e.kind() != ErrorKind::NotFound => Err(e),
            _ => Ok(()),
        })
    }
}

fn list(dir: &Path) -> impl Iterator<Item = (String, fs::Metadata, PathBuf)> {
    // The metadata is of a link itself.
    fs::read_dir(dir).into_iter().flatten().flatten().filter_map(|e| Some((e.file_name().into_string().ok()?, e.metadata().ok()?, e.path())))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fixture::Temp;

    fn object(seed: u32, size: usize) -> (String, Vec<u8>) {
        let bytes: Vec<u8> = seed.to_le_bytes().into_iter().cycle().take(size).collect();
        let name = hex(&hash(&bytes));
        (format!("objects/{}/{name}", &name[..2]), bytes)
    }

    fn aged(cache: &Cache, path: &str, days: u32) {
        fs::File::open(cache.root.join(path)).unwrap().set_modified(SystemTime::now() - DAY * days).unwrap();
    }

    #[test]
    fn the_least_recently_used_go_first() {
        let dir = Temp::new("lru");
        let cache = Cache::new(dir.0.join("cache"), 100_000).unwrap();
        let all: Vec<_> = (0..10).map(|i| object(i, 9_000)).collect();
        for (i, (path, bytes)) in all.iter().enumerate() {
            cache.put(path, bytes, false).unwrap();
            aged(&cache, path, 20 - i as u32);
        }
        // Used again, so the oldest is now the second.
        assert_eq!(cache.read(&all[0].0, 9_000).as_ref(), Some(&all[0].1));
        assert!(cache.age(&all[0].0).unwrap() < DAY);
        for i in 10..13 {
            let (path, bytes) = object(i, 9_000);
            cache.put(&path, &bytes, false).unwrap();
        }
        let left: u64 = cache.files().iter().map(|f| f.1).sum();
        assert!((60_000..=100_000).contains(&left), "{left}");
        assert!(cache.has(&all[0].0, 9_000) && !cache.has(&all[1].0, 9_000) && cache.has(&all[9].0, 9_000));
    }

    #[test]
    fn a_power_cut_costs_only_the_damaged_files() {
        let dir = Temp::new("power");
        let root = dir.0.join("cache");
        let cache = Cache::new(root.clone(), 1 << 20).unwrap();
        let all: Vec<_> = (0..4).map(|i| object(i, 5_000)).collect();
        for (path, bytes) in &all {
            cache.put(path, bytes, false).unwrap();
        }
        // Renamed, but the content never reached the disk: empty, cut, zeros.
        fs::write(root.join(&all[0].0), b"").unwrap();
        fs::write(root.join(&all[1].0), &all[1].1[..99]).unwrap();
        fs::write(root.join(&all[2].0), vec![0; 5_000]).unwrap();
        fs::write(root.join("tmp/1-2-3"), b"half").unwrap();
        fs::File::open(root.join("tmp/1-2-3")).unwrap().set_modified(SystemTime::now() - DAY).unwrap();
        fs::create_dir_all(root.join("channels")).unwrap();
        fs::write(root.join("channels/stable.pb"), b"").unwrap();
        let cache = Cache::new(root.clone(), 1 << 20).unwrap();
        for (path, _) in &all[..3] {
            assert_eq!(cache.read(path, 5_000), None);
            assert!(!root.join(path).exists(), "dropped");
        }
        assert_eq!(cache.read("channels/stable.pb", 99), None);
        assert_eq!(cache.read(&all[3].0, 5_000).as_ref(), Some(&all[3].1));
        cache.put(&all[0].0, &all[0].1, false).unwrap();
        assert!(cache.has(&all[0].0, 5_000) && !root.join("tmp/1-2-3").exists());
    }

    #[test]
    fn several_writers_share_it_and_clearing_is_survived() {
        let dir = Temp::new("shared");
        let root = dir.0.join("cache");
        std::thread::scope(|s| {
            for t in 0..4 {
                let root = root.clone();
                s.spawn(move || {
                    let cache = Cache::new(root, 400_000).unwrap();
                    for i in 0..300 {
                        let (path, bytes) = object((i * (t + 1)) % 300, 2_000);
                        // Clearing removes directories at any moment.
                        let _ = cache.put(&path, &bytes, false);
                        assert!(cache.read(&path, 2_000).is_none_or(|b| b == bytes));
                        if t == 0 && i == 60 {
                            cache.clear().unwrap();
                        }
                    }
                });
            }
        });
        let cache = Cache::new(root, 400_000).unwrap();
        let left = cache.files().iter().map(|f| f.1).sum::<u64>();
        assert!(left <= 400_000, "{left}");
    }

    #[test]
    #[cfg(unix)]
    fn never_touches_other_peoples_files() {
        let dir = Temp::new("foreign");
        let store = dir.0.join("store");
        fs::create_dir_all(store.join("objects")).unwrap();
        assert!(Cache::new(store.clone(), 1).is_err());
        let root = dir.0.join("cache");
        let cache = Cache::new(root.clone(), 10).unwrap();
        let (path, bytes) = object(1, 100);
        fs::create_dir_all(root.join("objects")).unwrap();
        std::os::unix::fs::symlink(&store, root.join(&path[..10])).unwrap();
        assert!(cache.put(&path, &bytes, false).is_err());
        assert_eq!((cache.read(&path, 100), fs::read_dir(store.join("objects")).unwrap().count()), (None, 0));
    }
}
