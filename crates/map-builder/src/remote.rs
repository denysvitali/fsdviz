//! Stores on the web: copying a part of one here, and putting one on any
//! host that speaks S3 (docs/hosting.md).
use crate::store::{objects, tile, write, Result, Store};
use map_format::object::{hash, hex, snapshot_id, MAX_SIZE};
use map_format::proto::{Channel, Object, Snapshot, TileIndex};
use map_format::{Message, TileId, FORMAT, SHARD};
use map_runtime::{Config, Depot, Fetched};
use rayon::prelude::*;
use std::collections::{BTreeSet, HashMap};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Duration;

mod s3;
#[cfg(test)]
mod tests;

const TRIES: u32 = 5;

/// Degrees.
pub enum Area {
    /// West, south, east, north.
    Box([f64; 4]),
    /// Latitude, longitude and kilometres.
    Around([f64; 3]),
}

impl Area {
    pub fn parse(kind: &str, value: &str) -> Result<Self> {
        let n: Vec<f64> = value.split(',').map(|v| v.trim().parse()).collect::<std::result::Result<_, _>>()?;
        let earth = |lat: f64, lon: f64| lat.abs() <= 85. && lon.abs() <= 180.;
        match (kind, &n[..]) {
            ("--area", &[w, s, e, n]) if w < e && s < n && earth(s, w) && earth(n, e) => Ok(Self::Box([w, s, e, n])),
            ("--around", &[lat, lon, km]) if earth(lat, lon) && km > 0. => Ok(Self::Around([lat, lon, km])),
            ("--area", _) => Err("--area needs WEST,SOUTH,EAST,NORTH in degrees".into()),
            _ => Err("--around needs LAT,LON,KM".into()),
        }
    }

    fn touches(&self, id: TileId) -> bool {
        let at = |lat: f64, lon: f64| id.fraction(lat.to_radians(), lon.to_radians());
        match *self {
            Self::Box([w, s, e, n]) => {
                let ([left, top], [right, bottom]) = (at(n, w), at(s, e));
                left < 1. && right > 0. && top < 1. && bottom > 0.
            }
            Self::Around([lat, lon, km]) => {
                let [x, y] = at(lat, lon).map(|v| (v - 1.).max(-v).max(0.));
                x.hypot(y) * id.metres() <= km * 1000.
            }
        }
    }
}

fn agent(jobs: usize) -> ureq::Agent {
    ureq::Agent::config_builder()
        .user_agent("fsdviz-map")
        .http_status_as_error(false)
        .max_idle_connections(jobs)
        .max_idle_connections_per_host(jobs)
        .timeout_connect(Some(Duration::from_secs(20)))
        .timeout_recv_response(Some(Duration::from_secs(60)))
        .timeout_per_read(Some(Duration::from_secs(30)))
        .build().into()
}

/// Tries again what may only be a bad moment.
fn retry<T>(what: &str, mut ask: impl FnMut() -> std::result::Result<T, (bool, String)>) -> Result<T> {
    let mut tries = 0;
    loop {
        match ask() {
            Ok(value) => return Ok(value),
            Err((again, _)) if again && tries < TRIES => {
                std::thread::sleep(Duration::from_millis(300 << tries));
                tries += 1;
            }
            Err((_, e)) => return Err(format!("{what}: {e}").into()),
        }
    }
}

/// An error from an answer, with whether another try may help.
fn refused(status: u16, body: &str) -> (bool, String) {
    (matches!(status, 408 | 429 | 500..), format!("HTTP {status} {}", body.chars().take(300).collect::<String>()).trim_end().to_owned())
}

fn get(agent: &ureq::Agent, base: &str, path: &str) -> Result<Vec<u8>> {
    retry(path, || {
        let mut response = agent.get(format!("{base}/{path}")).call().map_err(|e| (true, e.to_string()))?;
        match response.status().as_u16() {
            200 => response.body_mut().with_config().limit(MAX_SIZE.into()).read_to_vec().map_err(|e| (true, e.to_string())),
            status => Err(refused(status, "")),
        }
    })
}

/// Does something with each object on several connections, and says how far
/// it is. Stops at the first error: the next run goes on from there.
fn each<'a>(jobs: usize, all: &[&'a Object], work: impl Fn(&'a Object) -> Result<()> + Sync) -> Result<()> {
    let total = all.iter().map(|o| u64::from(o.size)).sum::<u64>();
    let done = AtomicU64::new(0);
    let step = (total / 20).max(1);
    rayon::ThreadPoolBuilder::new().num_threads(jobs).build()?.install(|| all.par_iter().try_for_each(|o| {
        work(o)?;
        let before = done.fetch_add(o.size.into(), Ordering::Relaxed);
        let now = before + u64::from(o.size);
        if before / step != now / step { println!("{:.1} of {:.1} MB", now as f64 / 1e6, total as f64 / 1e6); }
        Ok(())
    }))
}

/// Copies what the areas touch into a store that `FSDVIZ_MAPS` can name. It
/// has the whole snapshot but not all its objects, so it is no use for
/// `merge` or `prune`. What is there already stays and isn't loaded again.
pub fn pull(url: &str, to: &Store, channel: &str, areas: &[Area], jobs: usize, dry: bool) -> Result<()> {
    if areas.is_empty() { return Err("which part? --area or --around, also several".into()); }
    let (base, agent) = (url.trim_end_matches('/'), agent(jobs));
    // Always ask the host for today's channel, even when the destination
    // already contains one. Read cached indices through the depot so their
    // offsets are known after an interruption.
    let (depot, head) = if base.ends_with(".fsdmap") {
        let parent = base.strip_suffix(&format!("/{channel}.fsdmap")).ok_or("URL doesn't match --channel")?;
        let depot = Depot::open(Config { folder: Some(to.root.clone()), url: Some(base.into()), ..Default::default() })?;
        (Some(depot), get(&agent, parent, &format!("{channel}.fsdmap"))?)
    } else {
        (None, get(&agent, base, &format!("channels/{channel}.pb"))?)
    };
    let read = |path: &str, max| match &depot {
        None => get(&agent, base, path),
        Some(depot) => retry(path, || match depot.get(path, max) {
            Fetched::Bytes(bytes) => Ok(bytes),
            Fetched::Missing => Err((false, "not found".into())),
            Fetched::Failed => Err((true, "failed to fetch packed object".into())),
        }),
    };
    let id = Channel::decode(&head[..])?.snapshot;
    let bytes = read(&format!("snapshots/{id}.pb"), MAX_SIZE)?;
    if snapshot_id(&bytes) != id { return Err(format!("snapshot {id} is damaged").into()); }
    let snapshot = Snapshot::decode(&bytes[..])?;
    if snapshot.format != FORMAT { return Err(format!("the store has format {}, not {FORMAT}", snapshot.format).into()); }
    let load = |object: &Object| -> Result<()> {
        if depot.is_none() && to.has(object) { return Ok(()); }
        if !object.valid() { return Err("invalid object".into()); }
        let bytes = read(&object.path(), object.size)?;
        if hash(&bytes)[..] != object.sha256[..] { return Err(format!("{} arrived damaged", object.path()).into()); }
        Ok(write(&to.root.join(object.path()), &bytes)?)
    };
    let touches = |id: TileId| areas.iter().any(|a| a.touches(id));
    let mut wanted = BTreeSet::new();
    for shard in &snapshot.shards {
        let Some(index) = shard.index.as_ref().filter(|_| TileId::new(SHARD, shard.x, shard.y).is_some_and(touches)) else { continue };
        load(index)?;
        for mut entry in to.get::<TileIndex>(index)?.tiles {
            // The inspector's part is of no use to a car.
            entry.debug = None;
            // Each fine tile replaces its own sixteenth independently.
            if tile(&entry).is_some_and(touches) { wanted.extend(objects(&entry).cloned()); }
        }
    }
    if wanted.is_empty() { return Err("the store has nothing there".into()); }
    let missing: Vec<&Object> = wanted.iter().filter(|o| !to.has(o)).collect();
    println!("{id}: {} objects there, {} to load, {:.1} MB", wanted.len(), missing.len(), size(&missing));
    if dry { return Ok(()); }
    if let Some(depot) = &depot {
        for (object, fetched) in depot.get_many(&missing, jobs) {
            // The depot checked each frame separately. Retry failures on
            // their own so a damaged neighbour never costs a second copy.
            match fetched {
                Fetched::Bytes(bytes) => write(&to.root.join(object.path()), &bytes)?,
                _ => load(object)?,
            }
        }
    } else {
        each(jobs, &missing, load)?;
    }
    write(&to.root.join(format!("snapshots/{id}.pb")), &bytes)?;
    // The one before only helps if this one is damaged.
    let old = to.channel(channel)?.map(|c| c.snapshot).filter(|old| *old != id);
    write(&to.root.join(format!("channels/{channel}.pb")), &Channel { snapshot: id, previous: old.into_iter().collect() }.encode_to_vec())?;
    Ok(())
}

fn size(objects: &[&Object]) -> f64 {
    objects.iter().map(|o| u64::from(o.size)).sum::<u64>() as f64 / 1e6
}

const FOREVER: &str = "public, max-age=31536000, immutable";
const CHECKED: &str = "no-cache";

/// Puts a channel's snapshot into `BUCKET` or `BUCKET/PREFIX`: the objects
/// that aren't there, then the snapshot, then the channel. So whoever reads
/// meanwhile has the old map or the new one, and an upload that was cut off
/// goes on where it stopped.
pub fn upload(store: &Store, channel: &str, target: &str, jobs: usize, dry: bool) -> Result<()> {
    let bucket = s3::Bucket::from_env(target, agent(jobs))?;
    send(store, channel, &bucket, jobs, dry)
}

fn send(store: &Store, channel: &str, bucket: &s3::Bucket, jobs: usize, dry: bool) -> Result<()> {
    let id = store.channel(channel)?.ok_or_else(|| format!("no channel {channel} in {}", store.root.display()))?.snapshot;
    let all = store.reachable(&store.snapshot(&id)?)?;
    if let Some(o) = all.iter().find(|o| !store.has(o)) { return Err(format!("the store lacks {}", o.path()).into()); }
    let pool = rayon::ThreadPoolBuilder::new().num_threads(jobs).build()?;
    // By first digit, on several connections.
    let digits: Vec<String> = (0..16).map(|d| format!("objects/{d:x}")).collect();
    let there: HashMap<String, u64> = pool.install(|| digits.par_iter().map(|p| bucket.list(p)).collect::<Result<Vec<_>>>())?.into_iter().flatten().collect();
    let missing: Vec<&Object> = all.iter().filter(|o| there.get(&o.path()) != Some(&u64::from(o.size))).collect();
    println!("{id}: {} objects there, {} to send, {:.1} MB", all.len() - missing.len(), missing.len(), size(&missing));
    if dry { return Ok(()); }
    each(jobs, &missing, |object| {
        let bytes = std::fs::read(store.root.join(object.path()))?;
        if hash(&bytes)[..] != object.sha256[..] { return Err(format!("{} is damaged", object.path()).into()); }
        bucket.put(&object.path(), &bytes, FOREVER)
    })?;
    let path = format!("snapshots/{id}.pb");
    bucket.put(&path, &std::fs::read(store.root.join(&path))?, FOREVER)?;
    // Earlier ones as the host knows them. It may not have ours.
    let path = format!("channels/{channel}.pb");
    let old = bucket.get(&path)?.map(|b| Channel::decode(&b[..])).transpose()?.unwrap_or_default();
    let mut seen = BTreeSet::from([id.clone(), String::new()]);
    let previous = std::iter::once(old.snapshot).chain(old.previous).filter(|p| seen.insert(p.clone())).take(8).collect();
    bucket.put(&path, &Channel { snapshot: id.clone(), previous }.encode_to_vec(), CHECKED)?;
    println!("{channel} → {id}");
    Ok(())
}
