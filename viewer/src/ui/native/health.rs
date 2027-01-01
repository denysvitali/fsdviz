//! Renderer-side counters for the controller's metrics journal. Every five
//! seconds stdout carries one tagged JSON record between frame replies:
//! a zero byte (frame replies start with the target rate), a little-endian
//! u16 length and the JSON body.
use super::super::live::Window;
use super::super::scene::Scene;
use std::time::{Duration, Instant};

pub(super) const TAG: u8 = 0;
const EVERY: Duration = Duration::from_secs(5);

pub(super) struct Health {
    since: Instant,
    ticks: u32,
    rolls: u32,
    input: usize,
    decode_max: f64,
    // Cumulative across intervals: the host may sample a record twice
    // or skip one. Hold the last map result through Park and Satellite.
    map_frames: u64,
    map_shown: u64,
    map_state: &'static str,
}

impl Health {
    pub fn new() -> Self {
        Self { since: Instant::now(), ticks: 0, rolls: 0, input: 0, decode_max: 0., map_frames: 0, map_shown: 0, map_state: "" }
    }

    pub fn tick(&mut self, input: usize, decode_ms: f64, rolled: bool) {
        self.ticks += 1;
        self.input += input;
        self.decode_max = self.decode_max.max(decode_ms);
        self.rolls += u32::from(rolled);
    }

    pub fn submitted(&mut self, scene: &Scene) {
        let r = scene.renderer();
        if !r.display_mode.uses_map() || r.parked.is_some() { return; }
        self.map_frames += 1;
        self.map_shown += u64::from(r.mapped());
        self.map_state = if r.quality() == crate::render::quality::Quality::Fast {
            "software rendering"
        } else if let Some(world) = &r.world {
            world.map_state()
        } else {
            "no map store"
        };
    }

    /// The tagged record once per interval, then a fresh interval.
    pub fn take(&mut self, scene: &Scene, live: &Window) -> Option<Vec<u8>> {
        if self.since.elapsed() < EVERY {
            return None;
        }
        let log = live.drive.log();
        let heap: usize = log.heap().iter().map(|(_, n)| n).sum();
        let records = log.records;
        drop(log);
        let live_bytes = live.drive.reading(|b| b.live_bytes());
        let c = scene.renderer().gpu.device.get_internal_counters().hal;
        let tiles = scene.renderer().scenery.stats();
        let renderer = scene.renderer();
        let map = renderer.world.as_ref().map(|w| w.map_stats());
        let body = serde_json::json!({
            "map_frames": self.map_frames, "map_shown": self.map_shown, "map_state": self.map_state,
            "map_failed": map.map_or(0, |s| s.failed), "map_corrupt": map.map_or(0, |s| s.corrupt),
            "map_bytes": map.map_or(0, |s| s.downloaded_bytes),
            "ticks": self.ticks, "rolls": self.rolls, "input": self.input,
            "decode_max": round(self.decode_max),
            "records": records, "live_bytes": live_bytes, "heap": heap,
            "buffers": c.buffers.read(), "textures": c.textures.read(), "views": c.texture_views.read(),
            "bind_groups": c.bind_groups.read(), "samplers": c.samplers.read(),
            "encoders": c.command_encoders.read(), "fences": c.fences.read(),
            "buffer_bytes": c.buffer_memory.read(), "texture_bytes": c.texture_memory.read(),
            "tiles": tiles.tiles, "tile_bytes": tiles.bytes, "tile_fetches": tiles.in_flight, "tile_failed": tiles.failed,
        })
        .to_string()
        .into_bytes();
        *self = Self { map_frames: self.map_frames, map_shown: self.map_shown, map_state: self.map_state, ..Self::new() };
        let mut out = vec![TAG];
        out.extend((body.len().min(u16::MAX as usize) as u16).to_le_bytes());
        out.extend(body);
        Some(out)
    }
}

fn round(ms: f64) -> f64 {
    (ms * 10.).round() / 10.
}
