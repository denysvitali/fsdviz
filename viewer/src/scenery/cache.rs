//! Bounded tile cache: LRU by count and bytes, in-flight dedupe, a cap
//! on concurrent fetches, per-tile backoff and a global pause while
//! offline. Time is injected (milliseconds), so it is tested natively.
use super::tile::{Google, Source, TileId};
use std::collections::HashMap;
use std::rc::Rc;

/// Tile bytes, shared with the layers that decode them.
pub type Bytes = Rc<[u8]>;

/// Largest tile accepted from any source (a dense z14 vector tile in
/// central Paris is 1.2 MiB). Also the native wire cap.
pub const MAX_TILE_BYTES: usize = 4 << 20;
/// A fetch without an answer after this long counts as failed.
pub const TIMEOUT_MS: f64 = 30_000.0;
/// Wanted tiles kept per frame; later wants wait for the next frame.
const QUEUE: usize = 64;
/// Consecutive failures before every fetch pauses.
const STREAK: u32 = 4;
/// Bookkeeping charged per entry on top of its bytes.
const OVERHEAD: usize = 64;
/// Retry delay for a tile its provider declined (Google: no key, daily
/// cap, 403/429). The source routes imagery elsewhere meanwhile.
const REFUSED_MS: f64 = 60_000.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct TileKey {
    pub source: Source,
    pub tile: TileId,
}

/// How a fetch ended, as a source reports it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Fetched {
    /// The body (an empty body means no data).
    Ok(Vec<u8>),
    /// The provider has no data there (404, out of bounds, empty tile).
    /// Never refetched while cached.
    Missing,
    /// Network, server or policy failure: retried with backoff.
    Failed,
    /// The provider declined (Google: no key, daily cap, 403, 429):
    /// retried after a minute without pausing the other providers.
    Refused,
}

/// What a layer sees for a tile.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum TileState {
    Ready(Bytes),
    /// No data exists: nothing to draw (buildings: an empty area).
    Missing,
    /// Queued or in flight.
    Pending,
    /// Last fetch failed; retried later.
    Failed,
}

/// Fetches tiles. The cache dedupes and bounds calls: at most
/// `Limits::in_flight` keys are outstanding, each fetched once until it
/// completes or times out.
pub trait TileSource {
    /// Starts fetching `key`. Must not block.
    fn fetch(&mut self, key: TileKey);
    /// Moves finished fetches into `done`.
    fn poll(&mut self, done: &mut Vec<(TileKey, Fetched)>);

    /// How imagery may use Google right now: Off without a key, over the
    /// daily cap or while Google declines. Default: never.
    fn google(&self) -> Google {
        Google::Off
    }

}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    pub tiles: usize,
    pub bytes: usize,
    pub in_flight: usize,
}

impl Limits {
    pub const BROWSER: Limits = Limits { tiles: 384, bytes: 64 << 20, in_flight: 6 };
    /// The AP pane shares the MCU with QtCar.
    pub const NATIVE: Limits = Limits { tiles: 192, bytes: 32 << 20, in_flight: 4 };
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CacheStats {
    pub tiles: usize,
    pub bytes: usize,
    pub in_flight: usize,
    pub failed: usize,
    pub paused: bool,
}

#[derive(Clone, Debug)]
enum Entry {
    Ready(Bytes),
    Missing,
    Pending { since: f64 },
    Failed { retry: f64 },
}

#[derive(Clone, Debug)]
struct Slot {
    entry: Entry,
    used: u64,
    attempts: u32,
    /// When the entry last settled (Source::max_age_ms).
    since: f64,
}

impl Slot {
    fn cost(&self) -> usize {
        OVERHEAD + if let Entry::Ready(b) = &self.entry { b.len() } else { 0 }
    }

    fn state(&self) -> TileState {
        match &self.entry {
            Entry::Ready(b) => TileState::Ready(b.clone()),
            Entry::Missing => TileState::Missing,
            Entry::Pending { .. } => TileState::Pending,
            Entry::Failed { .. } => TileState::Failed,
        }
    }
}

pub struct TileCache {
    limits: Limits,
    slots: HashMap<TileKey, Slot>,
    queue: Vec<TileKey>,
    in_flight: usize,
    bytes: usize,
    tick: u64,
    now: f64,
    streak: u32,
    paused_until: f64,
    generation: u64,
    done: Vec<(TileKey, Fetched)>,
}

/// Per-tile retry delay after `attempts` failures: 2 s doubling to 5 min.
fn backoff(attempts: u32) -> f64 {
    2000.0 * f64::from(1u32 << attempts.clamp(1, 8).saturating_sub(1)).min(150.0)
}

impl TileCache {
    pub fn new(limits: Limits) -> Self {
        TileCache {
            limits,
            slots: HashMap::new(),
            queue: Vec::new(),
            in_flight: 0,
            bytes: 0,
            tick: 1,
            now: 0.0,
            streak: 0,
            paused_until: f64::NEG_INFINITY,
            generation: 0,
            done: Vec::new(),
        }
    }

    /// Changes whenever a tile became ready or missing.
    pub fn generation(&self) -> u64 {
        self.generation
    }

    pub fn stats(&self) -> CacheStats {
        CacheStats {
            tiles: self.slots.len(),
            bytes: self.bytes,
            in_flight: self.in_flight,
            failed: self.slots.values().filter(|s| matches!(s.entry, Entry::Failed { .. })).count(),
            paused: self.now < self.paused_until,
        }
    }

    /// The state without asking for the tile.
    pub fn peek(&self, key: TileKey) -> Option<TileState> {
        self.slots.get(&key).map(Slot::state)
    }

    /// The state of `key`, asking for it when absent or due for a retry.
    /// Ask every frame for every tile still wanted, nearest first.
    pub fn state(&mut self, key: TileKey) -> TileState {
        let mut state = TileState::Pending;
        if let Some(slot) = self.slots.get_mut(&key) {
            if matches!(slot.entry, Entry::Ready(_)) && key.source.max_age_ms().is_some_and(|age| self.now - slot.since > age) {
                self.bytes -= slot.cost();
                self.slots.remove(&key);
            } else {
                slot.used = self.tick;
                // `pump` checks the retry time.
                if !matches!(slot.entry, Entry::Failed { .. }) {
                    return slot.state();
                }
                state = TileState::Failed;
            }
        }
        if self.queue.len() < QUEUE && !self.queue.contains(&key) {
            self.queue.push(key);
        }
        state
    }

    fn settle(&mut self, key: TileKey, entry: Entry) {
        let tick = self.tick;
        let old = self.slots.get(&key).map_or(0, Slot::cost);
        let slot = self.slots.entry(key).or_insert(Slot { entry: Entry::Missing, used: tick, attempts: 0, since: self.now });
        slot.entry = entry;
        slot.since = self.now;
        self.bytes = self.bytes - old + slot.cost();
    }

    /// `alone`: extra detail with a fallback, so a run of failures says
    /// nothing about the other providers and pauses none of them.
    fn fail(&mut self, key: TileKey, alone: bool) {
        self.streak += u32::from(!alone);
        if !alone && self.streak >= STREAK {
            let pause = (5000.0 * f64::from(1u32 << (self.streak - STREAK).min(5))).min(120_000.0);
            self.paused_until = self.now + pause;
        }
        let attempts = self.slots.get(&key).map_or(0, |s| s.attempts) + 1;
        self.settle(key, Entry::Failed { retry: self.now + backoff(attempts) });
        if let Some(slot) = self.slots.get_mut(&key) {
            slot.attempts = attempts;
        }
    }

    fn receive(&mut self, key: TileKey, fetched: Fetched) -> bool {
        let pending = matches!(self.slots.get(&key).map(|s| &s.entry), Some(Entry::Pending { .. }));
        if pending {
            self.in_flight -= 1;
        }
        // A late answer after a timeout or eviction still counts if useful.
        let settled = matches!(self.slots.get(&key).map(|s| &s.entry), Some(Entry::Ready(_) | Entry::Missing));
        if settled || (!pending && !matches!(fetched, Fetched::Ok(_))) {
            return false;
        }
        let entry = match fetched {
            Fetched::Failed => {
                self.fail(key, key.source.optional());
                return false;
            }
            Fetched::Refused => {
                self.settle(key, Entry::Failed { retry: self.now + REFUSED_MS });
                return false;
            }
            Fetched::Ok(b) if !b.is_empty() && b.len() <= MAX_TILE_BYTES && !key.source.placeholder(&b) => Entry::Ready(b.into()),
            Fetched::Ok(_) | Fetched::Missing => Entry::Missing,
        };
        self.streak = 0;
        self.settle(key, entry);
        if let Some(slot) = self.slots.get_mut(&key) {
            slot.attempts = 0;
        }
        self.generation += 1;
        true
    }

    /// Evicts least recently used settled entries until `extra` more
    /// bytes and one more entry fit. Never evicts what this frame asked
    /// for (a visible set larger than the cache must not thrash).
    fn make_room(&mut self, extra: usize) -> bool {
        while self.slots.len() + 1 > self.limits.tiles || self.bytes + extra > self.limits.bytes {
            let victim = self
                .slots
                .iter()
                .filter(|(_, s)| !matches!(s.entry, Entry::Pending { .. }) && s.used < self.tick)
                .min_by_key(|(k, s)| (s.used, **k))
                .map(|(k, _)| *k);
            let Some(key) = victim else { return false };
            if let Some(slot) = self.slots.remove(&key) {
                self.bytes -= slot.cost();
            }
        }
        true
    }

    /// Collects finished fetches, expires stalled ones and starts the
    /// tiles asked for since the last pump. Returns whether any tile
    /// became ready or missing.
    pub fn pump(&mut self, source: &mut dyn TileSource, now: f64) -> bool {
        self.now = now;
        let mut done = std::mem::take(&mut self.done);
        source.poll(&mut done);
        let mut arrived = false;
        for (key, fetched) in done.drain(..) {
            arrived |= self.receive(key, fetched);
        }
        self.done = done;
        let stalled: Vec<TileKey> = self
            .slots
            .iter()
            .filter(|(_, s)| matches!(s.entry, Entry::Pending { since } if now - since >= TIMEOUT_MS))
            .map(|(k, _)| *k)
            .collect();
        for key in stalled {
            self.in_flight -= 1;
            self.fail(key, key.source.optional());
        }
        // Settled entries may push the cache over its limits.
        self.make_room(0);
        let queue = std::mem::take(&mut self.queue);
        if now >= self.paused_until {
            for &key in &queue {
                if self.in_flight >= self.limits.in_flight {
                    break;
                }
                let due = match self.slots.get(&key).map(|s| &s.entry) {
                    None => true,
                    Some(Entry::Failed { retry }) => *retry <= now,
                    Some(_) => false,
                };
                if !due || (!self.slots.contains_key(&key) && !self.make_room(OVERHEAD)) {
                    continue;
                }
                self.settle(key, Entry::Pending { since: now });
                self.in_flight += 1;
                source.fetch(key);
            }
        }
        self.queue = queue;
        self.queue.clear();
        self.tick += 1;
        arrived
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// Records fetches; the test answers them.
    #[derive(Default)]
    pub(crate) struct Fake {
        pub asked: Vec<TileKey>,
        pub answers: Vec<(TileKey, Fetched)>,
    }

    impl TileSource for Fake {
        fn fetch(&mut self, key: TileKey) {
            self.asked.push(key);
        }
        fn poll(&mut self, done: &mut Vec<(TileKey, Fetched)>) {
            done.append(&mut self.answers);
        }
    }

    pub(crate) fn key(x: u32) -> TileKey {
        TileKey { source: Source::Esri, tile: TileId { z: 17, x, y: 7 } }
    }

    #[test]
    fn dedupes_and_bounds_concurrent_fetches() {
        let mut cache = TileCache::new(Limits { tiles: 100, bytes: 1 << 20, in_flight: 2 });
        let mut src = Fake::default();
        for _ in 0..3 {
            for x in 0..5 {
                assert_eq!(cache.state(key(x)), TileState::Pending);
            }
            cache.pump(&mut src, 0.0);
        }
        assert_eq!(src.asked, vec![key(0), key(1)]);
        src.answers.push((key(0), Fetched::Ok(vec![1, 2, 3])));
        for x in 0..5 {
            cache.state(key(x));
        }
        assert!(cache.pump(&mut src, 10.0));
        assert_eq!(src.asked, vec![key(0), key(1), key(2)]);
        assert_eq!(cache.state(key(0)), TileState::Ready(vec![1, 2, 3].into()));
        assert_eq!(cache.stats().in_flight, 2);
    }

    #[test]
    fn missing_tiles_are_never_refetched_and_placeholders_count_as_missing() {
        let mut cache = TileCache::new(Limits::BROWSER);
        let mut src = Fake::default();
        cache.state(key(1));
        cache.state(key(2));
        cache.state(key(3));
        cache.pump(&mut src, 0.0);
        src.answers.extend([(key(1), Fetched::Missing), (key(2), Fetched::Ok(vec![])), (key(3), Fetched::Ok(vec![0; MAX_TILE_BYTES + 1]))]);
        cache.pump(&mut src, 1.0);
        for t in 0..20 {
            for x in 1..=3 {
                assert_eq!(cache.state(key(x)), TileState::Missing);
            }
            cache.pump(&mut src, 1e6 * f64::from(t));
        }
        assert_eq!(src.asked.len(), 3);
    }

    #[test]
    fn failures_back_off_per_tile_and_pause_everything_when_offline() {
        let mut cache = TileCache::new(Limits { tiles: 100, bytes: 1 << 20, in_flight: 8 });
        let mut src = Fake::default();
        cache.state(key(1));
        cache.pump(&mut src, 0.0);
        src.answers.push((key(1), Fetched::Failed));
        cache.pump(&mut src, 100.0);
        // Asked every frame (16 ms) for 1.9 s: no retry before 2 s.
        let mut t = 100.0;
        while t < 2000.0 {
            assert_eq!(cache.state(key(1)), TileState::Failed);
            cache.pump(&mut src, t);
            t += 16.0;
        }
        assert_eq!(src.asked.len(), 1);
        cache.state(key(1));
        cache.pump(&mut src, 2200.0);
        assert_eq!(src.asked.len(), 2);
        // Second failure: 4 s.
        src.answers.push((key(1), Fetched::Failed));
        cache.pump(&mut src, 2300.0);
        cache.state(key(1));
        cache.pump(&mut src, 6000.0);
        assert_eq!(src.asked.len(), 2);
        // Four failures in a row anywhere pause all fetches.
        for x in 10..12 {
            cache.state(key(x));
        }
        cache.pump(&mut src, 6400.0);
        src.answers.extend([(key(10), Fetched::Failed), (key(11), Fetched::Failed)]);
        cache.pump(&mut src, 6500.0);
        assert!(cache.stats().paused);
        let before = src.asked.len();
        for x in 20..30 {
            cache.state(key(x));
        }
        cache.pump(&mut src, 10_000.0);
        assert_eq!(src.asked.len(), before);
        for x in 20..30 {
            cache.state(key(x));
        }
        cache.pump(&mut src, 11_600.0);
        assert!(src.asked.len() > before);
    }

    #[test]
    fn extra_detail_retries_soon_and_pauses_nothing() {
        let mut cache = TileCache::new(Limits { tiles: 100, bytes: 1 << 20, in_flight: 8 });
        let mut src = Fake::default();
        cache.pump(&mut src, 0.0);
        // As many failures in a row as pause everything elsewhere.
        (0..STREAK + 2).for_each(|x| cache.fail(key(x), true));
        assert!(!cache.stats().paused);
        for (now, asked) in [(1900.0, 0), (2100.0, 1)] {
            cache.state(key(1));
            cache.pump(&mut src, now);
            assert_eq!(src.asked.len(), asked, "at {now} ms");
        }
        // One lost answer elsewhere isn't a streak either.
        cache.fail(key(50), false);
        assert!(!cache.stats().paused);
    }

    #[test]
    fn stalled_fetches_time_out_and_late_answers_still_land() {
        let mut cache = TileCache::new(Limits { tiles: 10, bytes: 1 << 20, in_flight: 1 });
        let mut src = Fake::default();
        cache.state(key(1));
        cache.pump(&mut src, 0.0);
        cache.state(key(2));
        cache.pump(&mut src, 1000.0);
        assert_eq!(src.asked, vec![key(1)]);
        cache.state(key(2));
        cache.pump(&mut src, TIMEOUT_MS);
        assert_eq!(cache.peek(key(1)), Some(TileState::Failed));
        cache.state(key(2));
        cache.pump(&mut src, TIMEOUT_MS + 1.0);
        assert_eq!(src.asked, vec![key(1), key(2)]);
        src.answers.push((key(1), Fetched::Ok(vec![9])));
        assert!(cache.pump(&mut src, TIMEOUT_MS + 2.0));
        assert_eq!(cache.peek(key(1)), Some(TileState::Ready(vec![9].into())));
        assert_eq!(cache.stats().in_flight, 1);
        // An unsolicited failure changes nothing.
        src.answers.push((key(5), Fetched::Failed));
        cache.pump(&mut src, TIMEOUT_MS + 3.0);
        assert_eq!(cache.peek(key(5)), None);
    }

    #[test]
    fn evicts_least_recently_used_by_count_and_bytes_but_not_this_frames_tiles() {
        let mut cache = TileCache::new(Limits { tiles: 4, bytes: 4 * OVERHEAD + 150, in_flight: 8 });
        let mut src = Fake::default();
        let fill = |cache: &mut TileCache, src: &mut Fake, xs: &[u32], t: f64| {
            for &x in xs {
                cache.state(key(x));
            }
            cache.pump(src, t);
            src.answers.extend(xs.iter().map(|&x| (key(x), Fetched::Ok(vec![0; 100]))));
            cache.pump(src, t + 1.0);
        };
        fill(&mut cache, &mut src, &[1, 2], 0.0);
        cache.state(key(1)); // 2 is now the oldest
        cache.pump(&mut src, 3.0);
        fill(&mut cache, &mut src, &[3], 4.0);
        assert!(cache.stats().bytes <= 4 * OVERHEAD + 150);
        assert_eq!(cache.peek(key(2)), None);
        assert!(cache.peek(key(1)).is_some() && cache.peek(key(3)).is_some());
        // Six tiles wanted in one frame: only what fits is fetched.
        for x in 10..16 {
            cache.state(key(x));
        }
        cache.pump(&mut src, 10.0);
        assert!(cache.stats().tiles <= 4);
    }

    #[test]
    fn refusals_retry_later_without_pausing_and_google_tiles_expire() {
        let mut cache = TileCache::new(Limits { tiles: 100, bytes: 1 << 20, in_flight: 8 });
        let mut src = Fake::default();
        let google = |x| TileKey { source: Source::Google, tile: TileId { z: 17, x, y: 7 } };
        for x in 0..6 {
            cache.state(google(x));
        }
        cache.pump(&mut src, 0.0);
        src.answers.extend((0..6).map(|x| (google(x), Fetched::Refused)));
        cache.pump(&mut src, 10.0);
        assert!(!cache.stats().paused, "refusals never pause the free providers");
        assert_eq!(cache.state(google(0)), TileState::Failed);
        cache.state(key(1));
        cache.pump(&mut src, 20.0);
        assert_eq!(src.asked.last(), Some(&key(1)), "other providers still fetch");
        let asked = src.asked.len();
        cache.state(google(0));
        cache.pump(&mut src, 30_000.0);
        assert_eq!(src.asked.len(), asked, "not before a minute");
        cache.state(google(0));
        cache.pump(&mut src, 61_000.0);
        assert_eq!(src.asked.last(), Some(&google(0)));
        src.answers.push((google(0), Fetched::Ok(vec![1])));
        cache.pump(&mut src, 62_000.0);
        assert!(matches!(cache.state(google(0)), TileState::Ready(_)));
        // Memory only, and only for an hour (max-age).
        cache.pump(&mut src, 62_000.0 + 3_600_001.0);
        assert_eq!(cache.state(google(0)), TileState::Pending);
    }
}
