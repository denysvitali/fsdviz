//! One map store out of three places: a folder that somebody installed, a
//! cache on disk, and a web server (docs/hosting.md). All that asks for tiles
//! in a process shares one of these, so nothing is fetched twice and what is
//! needed now goes before what may be needed later.
use crate::source::cache::{genuine, Cache};
use crate::source::net::{Answer, Net};
use crate::source::packs::Span;
use crate::source::{is_id, read_folder};
use crate::{Fetched, MapSource, RequestId};
use map_format::object::MAX_SIZE;
use map_format::proto::{Channel, Object, Snapshot};
use map_format::{Message, TileId, FORMAT, SHARD};
use std::collections::{HashMap, VecDeque};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{mpsc, Arc, Condvar, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant};

const MAX_CHANNEL: u32 = 64 << 10;
const DISK_THREADS: usize = 2;
const CONNECTIONS: usize = 4;
/// Of the connections, those that may fetch what isn't needed yet.
const AHEAD: usize = 2;
/// A path whose content was wrong so often is left alone for a while.
const WRONG: u32 = 3;
const QUARANTINE: Duration = Duration::from_secs(600);
/// Look for a newer map so often, and after a failure.
const CHECK: Duration = Duration::from_secs(24 * 3600);
const RETRY: Duration = Duration::from_secs(1800);

#[derive(Clone, Debug)]
pub struct Config {
    /// A store that is only read.
    pub folder: Option<PathBuf>,
    /// Without one, whatever comes from the network is fetched each time.
    pub cache: Option<PathBuf>,
    /// The cache's size.
    pub bytes: u64,
    /// An HTTPS store root or the full URL of a `<channel>.fsdmap` asset.
    pub url: Option<String>,
}

impl Default for Config {
    fn default() -> Self {
        Self { folder: None, cache: None, bytes: 10_000_000_000, url: None }
    }
}

impl Config {
    /// `FSDVIZ_MAPS`, `FSDVIZ_MAPS_CACHE`, `FSDVIZ_MAPS_CACHE_MB` and
    /// `FSDVIZ_MAPS_URL`.
    pub fn from_env() -> Self {
        let get = |name| std::env::var_os(name).filter(|v| !v.is_empty());
        let megabytes = get("FSDVIZ_MAPS_CACHE_MB").and_then(|v| v.to_str()?.parse::<u64>().ok());
        Self {
            folder: get("FSDVIZ_MAPS").map(PathBuf::from),
            cache: get("FSDVIZ_MAPS_CACHE").map(PathBuf::from),
            bytes: megabytes.map_or(Self::default().bytes, |m| m.saturating_mul(1_000_000)),
            url: get("FSDVIZ_MAPS_URL").and_then(|v| v.into_string().ok()),
        }
    }
}

/// Since the start.
#[derive(Clone, Copy, Debug, Default)]
pub struct Traffic {
    /// Objects that were at hand, and those that came from the network.
    pub hits: u64,
    pub fetched: u64,
    /// Downloaded, also what was damaged.
    pub bytes: u64,
}

struct Waiter {
    ticket: u64,
    request: RequestId,
    max: u32,
    done: mpsc::Sender<(RequestId, Fetched)>,
}

#[derive(Default)]
struct Job {
    max: u32,
    waiters: Vec<Waiter>,
    /// Those that only want it at hand.
    warming: Vec<Waiter>,
    running: bool,
    stage: Stage,
    span: Option<Span>,
    stop: Arc<AtomicBool>,
}

#[derive(Clone, Copy, PartialEq, Default)]
enum Stage {
    #[default]
    Disk,
    Net,
}

struct Task {
    path: String,
    max: u32,
    wanted: bool,
    stop: Arc<AtomicBool>,
    span: Option<Span>,
}

enum Work {
    Disk(Task),
    Rejected(Task),
    Download(Task),
    Range(Span, Vec<Task>),
}

impl Job {
    /// 0 for what is needed now.
    fn rank(&self) -> usize {
        usize::from(self.waiters.is_empty())
    }

    fn take(&mut self, path: String) -> Task {
        self.running = true;
        Task { path, max: self.max, wanted: self.rank() == 0, stop: self.stop.clone(), span: self.span.clone() }
    }
}

#[derive(Default)]
struct Queue {
    jobs: HashMap<String, Job>,
    /// By stage, then rank. May name jobs that are gone or have moved.
    lanes: [[VecDeque<String>; 2]; 2],
    ahead: usize,
    wrong: HashMap<String, (u32, Instant)>,
    /// When to look for a newer map.
    check: Option<Instant>,
    closed: bool,
}

impl Queue {
    fn quarantined(&self, path: &str) -> bool {
        self.wrong.get(path).is_some_and(|w| w.0 >= WRONG && Instant::now() < w.1)
    }

    /// Only join neighbours already missing from disk, with the same
    /// priority. Never wait for a neighbour or buy bytes between two tiles.
    fn neighbours(&mut self, span: &mut Span, wanted: bool, limit: u32) -> Vec<Task> {
        let rank = usize::from(!wanted);
        let mut group = Vec::new();
        while span.bytes.len() < limit as usize && (wanted || self.ahead < AHEAD) {
            let lane = &self.lanes[Stage::Net as usize][rank];
            let Some(i) = lane.iter().position(|path| {
                let Some(job) = self.jobs.get(path).filter(|j| j.stage == Stage::Net && !j.running && j.rank() == rank) else { return false };
                let Some(other) = &job.span else { return false };
                other.bytes.len() <= job.max as usize && span.asset == other.asset && (span.bytes.end == other.bytes.start || span.bytes.start == other.bytes.end)
                    && span.bytes.len() + other.bytes.len() <= limit as usize && !self.quarantined(path)
            }) else { break };
            let path = self.lanes[Stage::Net as usize][rank].remove(i).unwrap();
            let task = self.jobs.get_mut(&path).unwrap().take(path);
            let other = &task.span.as_ref().unwrap().bytes;
            span.bytes = span.bytes.start.min(other.start)..span.bytes.end.max(other.end);
            self.ahead += rank;
            group.push(task);
        }
        group
    }
}

struct Shared {
    folder: Option<PathBuf>,
    cache: Option<Cache>,
    net: Option<Net>,
    cached_only: AtomicBool,
    queue: Mutex<Queue>,
    wake: Condvar,
    hits: AtomicU64,
    fetched: AtomicU64,
    bytes: AtomicU64,
}

/// Stops the threads with the last handle.
struct Handle(Arc<Shared>);

impl Drop for Handle {
    fn drop(&mut self) {
        let mut queue = self.0.lock();
        queue.closed = true;
        // Whoever still waits hears that nothing comes.
        queue.jobs.drain().for_each(|(_, j)| j.stop.store(true, Ordering::Relaxed));
        self.0.wake.notify_all();
    }
}

#[derive(Clone)]
pub struct Depot(Arc<Handle>);

impl Depot {
    /// Fails only on a configuration that can't work. A disk or a network
    /// that doesn't is one more reason to use the other places.
    pub fn open(config: Config) -> Result<Self, String> {
        let same = |a: &PathBuf, b: &PathBuf| a == b || a.canonicalize().is_ok_and(|a| b.canonicalize().is_ok_and(|b| a == b));
        let cache = config.cache.filter(|c| !config.folder.as_ref().is_some_and(|f| same(f, c)));
        let net = config.url.map(|url| Net::new(&url, CONNECTIONS)).transpose()?;
        let shared = Arc::new(Shared {
            folder: config.folder,
            cache: cache.map(|root| Cache::new(root, config.bytes)).transpose()?,
            net,
            cached_only: AtomicBool::new(false),
            queue: Mutex::default(),
            wake: Condvar::new(),
            hits: AtomicU64::new(0),
            fetched: AtomicU64::new(0),
            bytes: AtomicU64::new(0),
        });
        let threads = [(Stage::Disk, DISK_THREADS), (Stage::Net, if shared.networked() { CONNECTIONS } else { 0 })];
        for stage in threads.into_iter().flat_map(|(stage, n)| std::iter::repeat_n(stage, n)) {
            let shared = shared.clone();
            std::thread::Builder::new().name("maps".into()).spawn(move || shared.work(stage)).map_err(|e| e.to_string())?;
        }
        Ok(Self(Arc::new(Handle(shared))))
    }

    /// For a [`crate::Map`] or an [`crate::Ahead`].
    pub fn source(&self) -> Counter {
        let (send, done) = mpsc::channel();
        Counter { depot: self.clone(), send, done, running: HashMap::new(), returns: self.0 .0.returns() }
    }

    /// Blocks, up to a minute or two on a bad connection. Not for a thread
    /// that draws. For packs, read the snapshot and local index before
    /// the objects they reference, even if the index is already on disk.
    pub fn get(&self, path: &str, max: u32) -> Fetched {
        self.0 .0.get(path, max)
    }

    /// Blocking bulk reads for offline installation. Queue nearby frames
    /// together so workers can combine them, bounding answers waiting in RAM.
    /// Dropping the iterator cancels the unfinished requests.
    pub fn get_many<'a>(&self, objects: &[&'a Object], connections: usize) -> impl Iterator<Item = (&'a Object, Fetched)> {
        let mut order = objects.to_vec();
        if let Some(packs) = self.0 .0.net.as_ref().and_then(|net| net.packs.as_ref()) {
            order.sort_by_cached_key(|o| packs.span(&o.path()).map(|s| (s.asset, s.bytes.start)));
        }
        let window = if connections < CONNECTIONS { connections.max(1) } else { 32 };
        let mut source = self.source();
        let mut next = 0;
        let mut pending = 0u64;
        std::iter::from_fn(move || {
            while next < order.len() && source.running.len() < window && pending < 16 << 20 {
                let o = order[next];
                source.start(next as u64, &o.path(), o.size);
                pending += u64::from(o.size);
                next += 1;
            }
            if source.running.is_empty() { return None; }
            let (request, answer) = source.done.recv().ok()?;
            source.running.remove(&request);
            let object = order[request as usize];
            pending -= u64::from(object.size);
            Some((object, answer))
        })
    }

    /// For roaming: asks the network for nothing, whatever is missing.
    pub fn cached_only(&self, on: bool) {
        self.0 .0.cached_only.store(on, Ordering::Relaxed);
    }

    /// Whether the network was there when last asked.
    pub fn online(&self) -> bool {
        self.0 .0.net.as_ref().is_some_and(Net::up)
    }

    pub fn traffic(&self) -> Traffic {
        let s = &self.0 .0;
        Traffic { hits: s.hits.load(Ordering::Relaxed), fetched: s.fetched.load(Ordering::Relaxed), bytes: s.bytes.load(Ordering::Relaxed) }
    }

    /// Deletes the cache, and with it the traces of where one has been.
    pub fn clear(&self) -> std::io::Result<()> {
        self.0 .0.cache.as_ref().map_or(Ok(()), Cache::clear)
    }

    /// Looks for a newer map if that wasn't done today, or `now`. Call it as
    /// often as you like. The next start gets the new one, once its snapshot
    /// and its index around `place` (radians) are in the cache: what runs has
    /// pinned the old one, and a start without a network finds a whole one.
    pub fn refresh(&self, channel: &str, place: (f64, f64), now: bool) {
        let shared = &self.0 .0;
        let path = format!("channels/{channel}.pb");
        let Some(cache) = shared.cache.as_ref().filter(|_| shared.networked() && !shared.cached_only.load(Ordering::Relaxed)) else { return };
        {
            let mut queue = shared.lock();
            if !now && queue.check.is_some_and(|at| Instant::now() < at) {
                return;
            }
            let left = cache.age(&path).map_or(Duration::ZERO, |age| CHECK.saturating_sub(age));
            queue.check = Some(Instant::now() + if left.is_zero() { RETRY } else { left });
            if !now && !left.is_zero() {
                return;
            }
        }
        let shared = Arc::downgrade(shared);
        // At most a few a day, each for a handful of small files.
        let _ = std::thread::Builder::new().name("maps".into()).spawn(move || shared.upgrade().map(|s| s.update(&path, place)));
    }
}

impl Shared {
    fn lock(&self) -> MutexGuard<'_, Queue> {
        self.queue.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn networked(&self) -> bool {
        self.net.is_some()
    }

    fn returns(&self) -> u64 {
        self.net.as_ref().map_or(0, Net::returns)
    }

    fn push(&self, path: &str, waiter: Waiter, warm: bool) {
        let mut queue = self.lock();
        if queue.closed {
            return;
        }
        let queue = &mut *queue;
        let job = queue.jobs.entry(path.to_owned()).or_default();
        let (new, before) = (job.waiters.is_empty() && job.warming.is_empty() && !job.running, job.rank());
        job.max = job.max.max(waiter.max);
        if warm { job.warming.push(waiter) } else { job.waiters.push(waiter) }
        // A promotion keeps its place in the pipeline.
        if new || !job.running && job.rank() < before {
            queue.lanes[job.stage as usize][job.rank()].push_back(path.to_owned());
            self.wake.notify_all();
        }
    }

    fn cancel(&self, path: &str, ticket: u64) {
        let mut queue = self.lock();
        let queue = &mut *queue;
        let Some(job) = queue.jobs.get_mut(path) else { return };
        let before = job.rank();
        job.waiters.retain(|w| w.ticket != ticket);
        job.warming.retain(|w| w.ticket != ticket);
        if job.waiters.is_empty() && job.warming.is_empty() {
            job.stop.store(true, Ordering::Relaxed);
            if !job.running {
                queue.jobs.remove(path);
            }
        } else if !job.running && job.rank() != before {
            queue.lanes[job.stage as usize][job.rank()].push_back(path.to_owned());
            self.wake.notify_all();
        }
    }

    /// Claim a whole range under the queue lock. If a worker took just
    /// the first frame, a second one could take its neighbour before the
    /// first got back to the queue, splitting an already contiguous run.
    fn next(&self, stage: Stage) -> Option<Work> {
        let mut queue = self.lock();
        loop {
            if queue.closed {
                return None;
            }
            for rank in 0..2 {
                if rank == 1 && stage == Stage::Net && queue.ahead >= AHEAD {
                    continue;
                }
                while let Some(path) = queue.lanes[stage as usize][rank].pop_front() {
                    let Some(job) = queue.jobs.get_mut(&path).filter(|j| j.stage == stage && !j.running && j.rank() == rank) else { continue };
                    let task = job.take(path);
                    if stage == Stage::Disk { return Some(Work::Disk(task)); }
                    queue.ahead += rank;
                    if self.cached_only.load(Ordering::Relaxed) || queue.quarantined(&task.path)
                        || task.span.as_ref().is_some_and(|span| span.bytes.len() > task.max as usize) {
                        return Some(Work::Rejected(task));
                    }
                    let Some(mut span) = task.span.clone() else { return Some(Work::Download(task)) };
                    let limit = self.net.as_ref().expect("network worker").batch_limit();
                    let mut group = queue.neighbours(&mut span, task.wanted, limit);
                    group.push(task);
                    return Some(Work::Range(span, group));
                }
            }
            queue = self.wake.wait(queue).unwrap_or_else(PoisonError::into_inner);
        }
    }

    fn work(&self, stage: Stage) {
        while let Some(work) = self.next(stage) {
            match work {
                Work::Disk(task) => {
                    let fetched = self.on_disk(&task.path, task.max, task.wanted);
                    self.finish(stage, task, fetched);
                }
                Work::Rejected(task) => self.finish(stage, task, Some(Fetched::Failed)),
                Work::Download(task) => {
                    let net = self.net.as_ref().expect("network worker");
                    let answer = net.get(&task.path, task.max, &task.stop);
                    let result = self.accept(&task.path, answer);
                    self.finish(stage, task, Some(result));
                }
                Work::Range(span, group) => self.download(span, group),
            }
        }
    }

    fn finish(&self, stage: Stage, task: Task, fetched: Option<Fetched>) {
        let Task { ref path, wanted, stop, .. } = task;
        let packs = self.net.as_ref().and_then(|n| n.packs.as_ref());
        if let (Some(packs), Some(Fetched::Bytes(bytes))) = (packs, &fetched) {
            if !bytes.is_empty() { packs.observe(path, bytes); }
        }
        let span = if fetched.is_none() { packs.and_then(|p| p.span(path)) } else { task.span };
        let mut queue = self.lock();
        let queue = &mut *queue;
        queue.ahead -= usize::from(stage == Stage::Net && !wanted);
        // Another connection may take what waits.
        self.wake.notify_all();
        let Some(job) = queue.jobs.get_mut(path) else { return };
        job.running = false;
        if job.waiters.is_empty() && job.warming.is_empty() {
            queue.jobs.remove(path);
            return;
        }
        // Somebody asked again after the last one gave up, or wants the
        // bytes of what was only to be at hand.
        let again = stop.swap(false, Ordering::Relaxed) && stage == Stage::Net && matches!(fetched, Some(Fetched::Failed));
        let empty = !job.waiters.is_empty() && fetched.as_ref().is_some_and(|f| matches!(f, Fetched::Bytes(b) if b.is_empty()));
        let Some(fetched) = fetched.filter(|_| !again && !empty) else {
            job.stage = if empty { Stage::Disk } else { Stage::Net };
            job.span = span;
            queue.lanes[job.stage as usize][job.rank()].push_back(path.to_owned());
            return;
        };
        let job = queue.jobs.remove(path).unwrap_or_default();
        for w in job.warming.into_iter().chain(job.waiters) {
            let fits = !matches!(&fetched, Fetched::Bytes(b) if b.len() > w.max as usize);
            let _ = w.done.send((w.request, if fits { fetched.clone() } else { Fetched::Failed }));
        }
    }

    /// None if the network has to be asked.
    fn on_disk(&self, path: &str, max: u32, wanted: bool) -> Option<Fetched> {
        let found = |bytes| {
            self.hits.fetch_add(1, Ordering::Relaxed);
            Some(Fetched::Bytes(bytes))
        };
        if !wanted && path.starts_with("objects/") {
            let installed = self.folder.as_ref().is_some_and(|root| std::fs::symlink_metadata(root.join(path)).is_ok_and(|m| m.len() == u64::from(max)));
            if installed || self.cache.as_ref().is_some_and(|c| c.has(path, max)) {
                return found(vec![]);
            }
        } else {
            // The cache first: its channel is newer than what was installed.
            if let Some(bytes) = self.cache.as_ref().filter(|_| self.networked()).and_then(|c| c.read(path, max)) {
                return found(bytes);
            }
            if let Some(Fetched::Bytes(bytes)) = self.folder.as_ref().map(|root| read_folder(root, path, max)).filter(|f| matches!(f, Fetched::Bytes(b) if genuine(path, b))) {
                return found(bytes);
            }
        }
        if !self.networked() {
            return Some(self.cache.as_ref().and_then(|c| c.read(path, max)).map_or(Fetched::Missing, Fetched::Bytes));
        }
        // Missing would be for good.
        self.cached_only.load(Ordering::Relaxed).then_some(Fetched::Failed)
    }

    /// Fetch outside the queue lock and verify each frame independently.
    fn download(&self, span: Span, mut group: Vec<Task>) {
        let net = self.net.as_ref().expect("network worker");
        let answer = net.range(&span, || self.cached_only.load(Ordering::Relaxed) || group.iter().all(|t| t.stop.load(Ordering::Relaxed)));
        if group.len() == 1 {
            let task = group.pop().unwrap();
            let result = self.accept(&task.path, answer);
            return self.finish(Stage::Net, task, Some(result));
        }
        for task in group {
            let frame = match &answer {
                Answer::Bytes(bytes) => {
                    let bounds = &task.span.as_ref().unwrap().bytes;
                    let relative = |at: u32| (at - span.bytes.start) as usize;
                    Answer::Bytes(bytes[relative(bounds.start)..relative(bounds.end)].to_vec())
                }
                _ => answer.clone(),
            };
            let result = self.accept(&task.path, frame);
            self.finish(Stage::Net, task, Some(result));
        }
    }

    fn accept(&self, path: &str, answer: Answer) -> Fetched {
        let now = Instant::now();
        if let Answer::Bytes(bytes) = &answer {
            self.bytes.fetch_add(bytes.len() as u64, Ordering::Relaxed);
        }
        match answer {
            Answer::Bytes(bytes) if genuine(path, &bytes) => {
                self.fetched.fetch_add(1, Ordering::Relaxed);
                if let Some(cache) = &self.cache {
                    // Without a disk it still can be drawn.
                    let _ = cache.put(path, &bytes, !path.starts_with("objects/"));
                }
                Fetched::Bytes(bytes)
            }
            Answer::Missing => Fetched::Missing,
            Answer::Bytes(_) | Answer::Wrong => {
                let mut queue = self.lock();
                queue.wrong.retain(|_, w| now < w.1);
                let entry = queue.wrong.entry(path.to_owned()).or_insert((0, now));
                *entry = (entry.0 + 1, now + QUARANTINE);
                Fetched::Failed
            }
            Answer::Down | Answer::Stopped => Fetched::Failed,
        }
    }

    fn get(&self, path: &str, max: u32) -> Fetched {
        let (done, answer) = mpsc::channel();
        self.push(path, Waiter { ticket: ticket(), request: 0, max, done }, false);
        answer.recv().map_or(Fetched::Failed, |a| a.1)
    }

    /// The channel moves last, as when a store is published.
    fn update(&self, path: &str, place: (f64, f64)) -> Option<()> {
        let Answer::Bytes(bytes) = self.net.as_ref()?.get(path, MAX_CHANNEL, &AtomicBool::new(false)) else { return None };
        let id = Channel::decode(&bytes[..]).ok()?.snapshot;
        if !is_id(&id) {
            return None;
        }
        let Fetched::Bytes(snapshot) = self.get(&format!("snapshots/{id}.pb"), MAX_SIZE) else { return None };
        // A viewer too old for it keeps the one it can read.
        let snapshot = Snapshot::decode(&snapshot[..]).ok().filter(|s| s.format == FORMAT)?;
        let here = TileId::containing(place.0, place.1, SHARD);
        for object in snapshot.shards.iter().filter(|s| s.x.abs_diff(here.x) <= 1 && s.y.abs_diff(here.y) <= 1).filter_map(|s| s.index.as_ref()) {
            let Fetched::Bytes(_) = self.get(&object.path(), object.size) else { return None };
        }
        self.cache.as_ref()?.put(path, &bytes, true).ok()?;
        self.lock().check = Some(Instant::now() + CHECK);
        Some(())
    }
}

fn ticket() -> u64 {
    static NEXT: AtomicU64 = AtomicU64::new(0);
    NEXT.fetch_add(1, Ordering::Relaxed)
}

/// Where one part of the program hands in its requests.
pub struct Counter {
    depot: Depot,
    send: mpsc::Sender<(RequestId, Fetched)>,
    done: mpsc::Receiver<(RequestId, Fetched)>,
    running: HashMap<RequestId, (u64, String)>,
    returns: u64,
}

impl Counter {
    fn ask(&mut self, request: RequestId, path: &str, max: u32, warm: bool) {
        let ticket = ticket();
        self.running.insert(request, (ticket, path.to_owned()));
        self.depot.0 .0.push(path, Waiter { ticket, request, max, done: self.send.clone() }, warm);
    }
}

impl MapSource for Counter {
    fn start(&mut self, request: RequestId, path: &str, max: u32) {
        self.ask(request, path, max, false);
    }

    fn warm(&mut self, request: RequestId, path: &str, max: u32) {
        self.ask(request, path, max, true);
    }

    fn cancel(&mut self, request: RequestId) {
        if let Some((ticket, path)) = self.running.remove(&request) {
            self.depot.0 .0.cancel(&path, ticket);
        }
    }

    fn poll(&mut self, done: &mut Vec<(RequestId, Fetched)>) {
        for result in self.done.try_iter() {
            self.running.remove(&result.0);
            done.push(result);
        }
    }

    fn rate(&self) -> Option<u32> {
        let shared = &self.depot.0 .0;
        // Warming a tile without anywhere to keep it would just fetch it twice.
        if shared.cache.is_none() || shared.cached_only.load(Ordering::Relaxed) {
            return Some(0);
        }
        shared.net.as_ref().and_then(Net::rate)
    }

    fn returned(&mut self) -> bool {
        let before = std::mem::replace(&mut self.returns, self.depot.0 .0.returns());
        before != self.returns
    }
}

impl Drop for Counter {
    fn drop(&mut self) {
        for (_, (ticket, path)) in self.running.drain() {
            self.depot.0 .0.cancel(&path, ticket);
        }
    }
}

#[cfg(test)]
mod tests;
