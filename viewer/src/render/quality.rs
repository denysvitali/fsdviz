//! Fast and Full rendering budgets. Pure, tested natively.

/// The browser can afford extra scenery and effects. A local car capture
/// uses the AP pane's settings even though Chromium supplies its GPU.
pub(crate) const BROWSER_DETAIL: bool = cfg!(all(target_arch = "wasm32", not(feature = "capture")));

/// The replay's rendering switch: Full detail, or Fast for weak and
/// software renderers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Quality {
    Fast,
    Full,
}

impl Quality {
    pub fn parse(name: &str) -> Option<Quality> {
        match name.to_ascii_lowercase().as_str() {
            "fast" => Some(Quality::Fast),
            "full" => Some(Quality::Full),
            _ => None,
        }
    }

    /// Full unless the adapter positively identifies a software renderer
    /// (privacy settings can hide the name, so the UI keeps a switch).
    pub fn for_adapter(description: &str) -> Quality {
        if software_renderer(description) {
            Quality::Fast
        } else {
            Quality::Full
        }
    }

    pub fn budget(self) -> Budget {
        match self {
            Quality::Fast => Budget { msaa: 1, shadow_map: 0, tone_map: false, max_texture: 1024 },
            Quality::Full => Budget { msaa: 4, shadow_map: 2048, tone_map: true, max_texture: 2048 },
        }
    }

    /// Real scenery in a replay. Slow frames never change it: softer
    /// pixels are fine to watch, a world that comes and goes is not.
    pub fn scenery(self) -> SceneryDetail {
        match self {
            Quality::Fast => SceneryDetail::Near,
            Quality::Full => SceneryDetail::Full,
        }
    }
}

/// What a quality level may spend.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Budget {
    /// Samples per pixel (`antialias: !fast`), lowered to 1 where the
    /// surface format can't multisample.
    pub msaa: u32,
    /// Sun shadow map edge in texels, 0 = no shadows.
    pub shadow_map: u32,
    /// Neutral tone mapping (Full) or none (Fast), as in scene.ts.
    pub tone_map: bool,
    /// Largest texture edge kept on the GPU; bigger images are scaled
    /// down by the browser while decoding.
    pub max_texture: u32,
}

/// quality.ts `softwareRenderer`'s name test.
pub fn software_renderer(description: &str) -> bool {
    let d = description.to_ascii_lowercase();
    ["swiftshader", "llvmpipe", "softpipe", "software rasterizer", "microsoft basic render"]
        .iter()
        .any(|s| d.contains(s))
}

/// Device pixel ratio for a `width` × `height` CSS-pixel canvas
/// (quality.ts `pixelRatio`): Fast caps shaded pixels (fewer while
/// playing, fewer still once frames run slow), Full allows up to 2×.
pub fn pixel_ratio(width: f64, height: f64, device: f64, quality: Quality, moving: bool, level: usize) -> f64 {
    match quality {
        Quality::Full => device.min(2.0),
        Quality::Fast => {
            let pixels = if !moving {
                1_048_576.0
            } else {
                [320_000., 180_000., 96_000., 60_000.][level.min(3)]
            };
            // Fast has no MSAA. On a small paused canvas, take a full
            // 2 × 2 sample grid per CSS pixel if it fits the same budget.
            let cap = (pixels / (width * height).max(1.0)).sqrt();
            if !moving && cap >= 2.0 {
                2.0
            } else {
                device.min(if moving { 1.0 } else { 2.0 }).min(cap)
            }
        }
    }
}

/// Low bits of native submission byte 13. Keep in sync with apviz/renderer.go.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum LiveLighting {
    Fast = 0,
    Unshadowed = 1,
    Compact = 2,
    Full = 3,
}

/// How much real scenery (OSM buildings, aerial imagery) a frame may
/// draw. Live gives it up before anything else, except on the 3D map,
/// where it is the road and the ground: that keeps `Near`. A replay never
/// gives it up.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum SceneryDetail {
    Off,
    Near,
    Full,
}

impl SceneryDetail {
    /// Tiles are wanted within this many metres of the car. Past the
    /// opened haze (render/haze.rs) only the full replay skyline extends
    /// farther (buildings.rs).
    pub fn radius(self) -> f64 {
        match self {
            SceneryDetail::Off => 0.,
            SceneryDetail::Near => 300.,
            SceneryDetail::Full => crate::render::haze::HAZE_END,
        }
    }
}

/// Live keeps the model, camera and antialiasing at the adapter's original
/// quality. Scale the sun pass before reducing either screen axis. The
/// largest stock pane fits at native resolution, including in wide mode.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LiveDetail {
    pub lighting: LiveLighting,
    pub scale: f64,
    /// A recording in car mode: its scenery stays ([`Quality::scenery`]).
    pub replay: bool,
}

impl LiveDetail {
    pub fn unshadowed(self) -> bool {
        matches!(self.lighting, LiveLighting::Unshadowed | LiveLighting::Fast)
    }

    /// The first step down (compact shadows) halves scenery; the next
    /// drops it before any resolution step, unless it is the `map`. Fast
    /// never starts with it, so there is nothing to lose while driving.
    pub fn scenery(self, map: bool) -> SceneryDetail {
        match self.lighting {
            LiveLighting::Fast if self.replay => Quality::Fast.scenery(),
            _ if self.replay => Quality::Full.scenery(),
            LiveLighting::Full => SceneryDetail::Full,
            LiveLighting::Compact => SceneryDetail::Near,
            LiveLighting::Unshadowed if map => SceneryDetail::Near,
            _ => SceneryDetail::Off,
        }
    }

    pub fn ratio(self, width: f64, height: f64, dpr: f64) -> f64 {
        let cap = (2_304_000. / (width * height).max(1.)).sqrt();
        dpr.min(2.).min(cap) * self.scale
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Pace {
    Live,
    Drive,
    Replay,
}

/// Adjust live rendering without rebuilding pipelines. Samples are active
/// browser callbacks or time spent drawing and presenting on native EGL.
pub struct LiveBudget {
    pace: Pace,
    top: usize,
    /// Nothing above this level while the computer is hot.
    held: usize,
    pixels: f64,
    level: usize,
    // Costs of the most recent downward sweep. A slow GPU and an
    // overloaded CPU don't respond to a resolution change the same way.
    cost: [f64; Self::SCALES.len()],
    settled: Option<Settled>,
    samples: usize,
    draws: [f64; 24],
    waits: [f64; 24],
    healthy: u32,
    quick: u32,
    // The last window of a replay missed the target.
    missed: bool,
    probe: bool,
    // A successful trial at one size says nothing about a more expensive
    // size that failed earlier in the same scene.
    retry: [Retry; Self::SCALES.len()],
}

#[derive(Clone, Copy, Default)]
struct Retry {
    before_probe: f64,
    backoff: u32,
    // One frame at the higher setting exhausted the whole second's
    // headroom. Wait for a lighter scene before trying it again.
    costly: bool,
}

#[derive(Clone, Copy)]
struct Settled {
    cost: f64,
    ceiling: f64,
    // A startup sweep can coincide with shader compilation and QtCar's
    // handoff. Recheck its decision once with a warm renderer.
    recheck: bool,
}

impl LiveBudget {
    pub const TARGET_HZ: u8 = 60;
    const MIN_HZ: f64 = 50.;
    pub(crate) const FRAME_MS: f64 = 1000. / Self::MIN_HZ;
    // A 50 FPS floor leaves 20 ms including scheduling and input work.
    const MAX_DRAW_MS: f64 = 19.5;
    // Allow half a millisecond for scheduling jitter around display refresh.
    const REFRESH_MS: f64 = 1000. / Self::TARGET_HZ as f64 + 0.5;
    const MIN_PIXELS: f64 = 800. * 600.;
    const COST_MARGIN: f64 = 1.04;
    // Half size on a wide pane still holds at least an 800×600 image's
    // worth of detail. Avoid that last step on small panes and phones.
    const SCALES: [f64; 7] = [1., 1., 1., 0.875, 0.75, 0.625, 0.5];

    /// The same steps for a recording at Full. Only the resolution gives:
    /// light or shadows that change with every probe blink, softer pixels
    /// hardly show.
    const REPLAY: [f64; 7] = [1., 0.94, 0.875, 0.8, 0.75, 0.625, 0.5];

    pub fn new(quality: Quality) -> Self {
        Self::starting(quality, Pace::Live)
    }

    /// Native Drive measures through presentation. On hardware aim for
    /// refresh, keeping the 50 Hz floor for software and the Park studio.
    #[cfg(any(test, feature = "native"))]
    pub fn driving(quality: Quality) -> Self {
        Self::starting(quality, if quality == Quality::Full { Pace::Drive } else { Pace::Live })
    }

    /// Car mode in a replay.
    #[cfg(any(test, target_arch = "wasm32"))]
    pub fn replay(quality: Quality) -> Self {
        Self::starting(quality, Pace::Replay)
    }

    fn starting(quality: Quality, pace: Pace) -> Self {
        let top = if quality == Quality::Full { 0 } else { 2 };
        Self {
            pace,
            top,
            held: 0,
            pixels: 0.,
            level: top,
            cost: [f64::INFINITY; Self::SCALES.len()],
            settled: None,
            samples: 0,
            draws: [0.; 24],
            waits: [0.; 24],
            healthy: 0,
            quick: 0,
            missed: false,
            probe: false,
            retry: [Retry::default(); Self::SCALES.len()],
        }
    }

    /// Go without the first `steps` of detail for now.
    #[cfg(any(test, feature = "native"))]
    pub fn hold(&mut self, steps: usize) {
        self.held = steps;
        if self.level < steps {
            (self.level, self.samples, self.settled, self.probe) = (steps, 0, None, false);
        }
    }

    pub fn detail(&self) -> LiveDetail {
        if self.pace == Pace::Replay && self.top == 0 {
            return LiveDetail { lighting: LiveLighting::Full, scale: Self::REPLAY[self.level], replay: true };
        }
        let lighting = match self.level {
            0 => LiveLighting::Full,
            1 => LiveLighting::Compact,
            _ if self.top == 0 => LiveLighting::Unshadowed,
            _ => LiveLighting::Fast,
        };
        LiveDetail { lighting, scale: Self::SCALES[self.level], replay: self.pace == Pace::Replay }
    }

    /// Learn the effective panel area from the last draw. A window change
    /// can invalidate every measured cost. Ignore rounding at different
    /// scales and small layout changes such as a collapsing browser bar.
    pub fn drawn(&mut self, (width, height): (u32, u32)) {
        let scale = self.detail().scale;
        let pixels = f64::from(width) * f64::from(height) / (scale * scale);
        if self.pixels == 0. {
            self.pixels = pixels;
        } else if !(0.75..=1.25).contains(&(pixels / self.pixels)) {
            *self = Self::starting(if self.top == 0 { Quality::Full } else { Quality::Fast }, self.pace);
            self.pixels = pixels;
        }
    }

    // Additional time we can spend in one second relative to the last
    // sustainable setting. Deliberate pacing puts a floor on its cost.
    fn probe_budget(&self) -> (f64, f64) {
        let base = self.retry[self.level].before_probe.max(1000. / f64::from(Self::TARGET_HZ));
        (base, (1000. - Self::MIN_HZ * base).max(0.))
    }

    fn limit(&self) -> f64 {
        if self.pace == Pace::Live { Self::MAX_DRAW_MS } else { Self::REFRESH_MS }
    }

    pub fn observe(&mut self, ms: f64) {
        self.observe_paced(ms, 0.);
    }

    pub(crate) fn observe_paced(&mut self, ms: f64, slot_ms: f64) {
        if !ms.is_finite() || ms <= 0. {
            return;
        }
        // A severely overloaded renderer can spend more than half a
        // second on every frame. Never discard its only measurements.
        self.draws[self.samples] = ms.min(500.);
        self.waits[self.samples] = (slot_ms - ms).max(0.);
        self.samples += 1;
        // Probing a higher setting shouldn't cost a whole second of
        // smooth motion. At 60 Hz we can spend up to 167 ms extra per
        // second and still reach 50 frames. Reserve half for jitter.
        if self.probe && self.settled.is_none() && self.samples <= 8 {
            let (base, spare) = self.probe_budget();
            let elapsed = self.draws[..self.samples].iter().sum::<f64>();
            let count = self.samples as f64;
            if elapsed - count * base > 0.5 * spare && elapsed > count * Self::FRAME_MS {
                self.samples = 0;
                self.adapt(elapsed / count);
                return;
            }
        }
        if self.samples != 3 && !self.samples.is_multiple_of(8) {
            return;
        }
        // An easy stretch at the start of a window can hide a run of
        // missed deadlines. Check each group of eight independently.
        // Ignore a single shader compile, history swap or scheduling hitch.
        let cost = |draws: &[f64]| {
            let worst = draws.iter().copied().fold(0., f64::max);
            let count = (draws.len() - 1) as f64;
            let mean = (draws.iter().sum::<f64>() - worst) / count;
            // Fast draws cannot repay a missed slot. Count idle time
            // when checking throughput, but keep the measured headroom
            // for upgrades. A draw over budget has no idle time, so
            // dropping the worst draw also drops its entire interval.
            if worst > Self::FRAME_MS {
                let wait = self.waits[self.samples - draws.len()..self.samples].iter().sum::<f64>();
                let paced = mean + wait / count;
                if paced > self.limit() {
                    return paced;
                }
            }
            mean
        };
        // Two 25 ms frames and a third over budget already put the
        // first second behind pace. A trial has its own delay limit.
        let group = &self.draws[self.samples.saturating_sub(8)..self.samples];
        let overloaded = self.samples == 3 && !self.probe && self.pace != Pace::Replay
            && group.iter().all(|&t| t > Self::MAX_DRAW_MS)
            && group.iter().filter(|&&t| t >= 1.25 * Self::FRAME_MS).count() >= 2;
        let recent = cost(group);
        let limit = if self.samples == 3 || self.pace == Pace::Replay { 2. * Self::FRAME_MS } else { Self::FRAME_MS };
        let adapting = self.settled.is_none_or(|stable| self.probe && recent > stable.ceiling);
        let mean = if adapting && (overloaded || recent > limit) {
            recent
        } else if self.samples == self.draws.len() {
            cost(&self.draws)
        } else {
            return;
        };
        let wide_start = self.settled.is_none() && !self.probe && mean > Self::FRAME_MS
            && self.level == self.top && self.detail().lighting == LiveLighting::Fast;
        self.samples = 0;
        self.adapt(mean);
        // On a wide software surface the traffic geometry and final
        // panel copy still cost as much after scaling. Estimating time
        // from pixel count repeatedly overshoots. Use the linear scale
        // for the first reduction, then rely on measured times.
        if wide_start && self.pixels * 0.5 * 0.5 >= Self::MIN_PIXELS {
            let target = 1000. / f64::from(Self::TARGET_HZ);
            while self.detail().scale > 0.625 && mean * self.detail().scale > target {
                self.level += 1;
            }
        }
    }

    fn adapt(&mut self, mean: f64) {
        let limit = self.limit();
        // A map shadow upgrade reallocates the atlas. Wait for sustained
        // spare draw time instead of probing from a barely steady 60 Hz.
        let quick = match self.pace {
            Pace::Drive => 15.,
            Pace::Replay => 17.,
            Pace::Live => 18.,
        };
        // A new street or photo takes a replay a few slow frames to load.
        // Unless it crawls, wait for a second slow window in a row.
        let again = std::mem::replace(&mut self.missed, mean > limit);
        if self.pace == Pace::Replay && !self.probe && self.missed && !again && mean < 2. * Self::FRAME_MS {
            (self.healthy, self.quick) = (0, 0);
            return;
        }
        if let Some(mut stable) = self.settled {
            if self.probe {
                self.probe = false;
                if mean > stable.ceiling {
                    self.level += 1;
                    stable.recheck = false;
                    self.settled = Some(stable);
                    return;
                }
                stable.cost = mean;
                self.settled = Some(stable);
            }
            // A lighter scene may still miss 50 Hz. An immediate trial
            // would have zero spare time and reverse after a single draw.
            if mean < 0.8 * stable.cost && mean > limit {
                self.healthy = 0;
                self.settled = Some(Settled { cost: mean, ceiling: mean * Self::COST_MARGIN, recheck: true });
                return;
            }
            // Stay at the measured compromise until load changes. Allow
            // small timing fluctuations without reallocating attachments.
            if mean >= quick && (0.8 * stable.cost..=1.15 * stable.cost).contains(&mean) {
                if stable.recheck && self.level > self.top.max(self.held) && mean < stable.ceiling {
                    self.healthy += 1;
                    if self.healthy >= 8 {
                        self.healthy = 0;
                        self.level -= 1;
                        self.probe = true;
                    }
                }
                return;
            }
            self.settled = None;
            self.healthy = 0;
            if mean >= quick && mean < stable.cost && self.level > self.top.max(self.held) {
                self.level -= 1;
                self.retry[self.level].before_probe = mean;
                self.probe = true;
                return;
            }
        }
        if self.probe && mean <= limit {
            self.retry[self.level] = Retry::default();
        }
        if mean > limit {
            self.healthy = 0;
            self.quick = 0;
            // Failed trials can last just one draw. Don't let that sample
            // immediately win a new comparison against the fallback.
            if self.probe {
                let (base, spare) = self.probe_budget();
                let retry = &mut self.retry[self.level];
                retry.costly = retry.backoff != 0 && mean - base >= spare;
                // In a replay each trial shows as a change in sharpness.
                retry.backoff = if self.pace == Pace::Replay { (2 * retry.backoff).clamp(16, 128) } else { (retry.backoff + 8).min(24) };
            } else {
                self.cost[self.level] = mean;
            }
            // Both ladders reach their smallest scale on the same step.
            let next = Self::SCALES.get(self.level + 1);
            if next.is_some_and(|&scale| scale > 0.5 || self.pixels * scale * scale >= Self::MIN_PIXELS) {
                self.level += 1;
            } else {
                // A CPU bottleneck can make scaling useless. Stay within
                // measurement noise of the fastest result. Clock::spent
                // then spaces out draws that remain over budget.
                let best = self.cost.iter().copied().fold(f64::INFINITY, f64::min);
                let ceiling = best * Self::COST_MARGIN;
                self.level = self.cost.iter().position(|&cost| cost <= ceiling).unwrap_or(self.level);
                self.settled = Some(Settled { cost: self.cost[self.level], ceiling, recheck: true });
                self.cost.fill(f64::INFINITY);
            }
        } else if self.level > self.top.max(self.held) {
            self.cost.fill(f64::INFINITY);
            self.healthy += 1;
            self.quick = if mean < quick { self.quick + 1 } else { 0 };
            // A transient load can leave us one step down near 50 Hz.
            // Try the higher setting once after a longer stable stretch.
            // If it misses, require actual headroom before probing again.
            let retry = &mut self.retry[self.level - 1];
            let lighter = mean <= 0.75 * retry.before_probe;
            let spare = mean < 13. && (retry.backoff == 0 || lighter);
            let wait = match self.pace {
                Pace::Drive => 5 + retry.backoff,
                Pace::Replay => retry.backoff.max(8),
                Pace::Live => 2 + retry.backoff,
            };
            let ready = self.quick >= wait || (self.pace != Pace::Drive && retry.backoff == 0 && self.healthy >= 8);
            if spare || (ready && (!retry.costly || lighter)) {
                retry.before_probe = mean;
                self.level -= 1;
                self.healthy = 0;
                self.quick = 0;
                self.probe = true;
                return;
            }
        } else {
            self.healthy = 0;
            self.quick = 0;
        }
        self.probe = false;
    }
}

/// Quantized resolution control. Keep textures and pipelines resident.
/// Recover only after three good windows to avoid cycling at a threshold,
/// and after twice as many each time that fails. Every step shows: it
/// changes the sharpness, and at Full the first one drops the bloom.
#[derive(Clone, Debug, Default)]
pub struct FrameBudget {
    last: f64,
    frames: u32,
    elapsed: f64,
    good: u32,
    level: usize,
    /// The window under way is the first after a step up.
    trial: bool,
    /// Good windows before the next step up, at least three.
    wait: u32,
}

impl FrameBudget {
    /// Scale extra geometry down along with playback resolution.
    pub fn constrained(&self) -> bool {
        self.level > 0
    }

    pub fn ratio(&self, width: f64, height: f64, dpr: f64, quality: Quality, moving: bool) -> f64 {
        let base = pixel_ratio(width, height, dpr, quality, moving, self.level);
        if quality == Quality::Fast || !moving {
            return base;
        }
        // Start at native 1080p on dense displays. Inspect at up to 2x
        // when paused. Further steps scale both axes together.
        let cap = (2_073_600.0 / (width * height).max(1.0)).sqrt();
        base.min(cap) * [1.0, 0.85, 0.70, 0.55][self.level]
    }

    /// Returns true when render targets need resizing.
    pub fn adapt(&mut self, now: f64, quality: Quality) -> bool {
        let gap = now - self.last;
        let first = self.last == 0.0;
        self.last = now;
        if first || gap <= 0.0 || gap > 1000.0 {
            self.frames = 0;
            self.elapsed = 0.0;
            self.good = 0;
            return false;
        }
        self.elapsed += gap.min(66.0);
        self.frames += 1;
        // A couple of cheap startup frames shouldn't mask sustained
        // overload until frame 32. Require at least eight samples at
        // each resolution and keep normal recovery windows intact.
        let overloaded = quality == Quality::Fast && self.level < 3
            && self.frames >= 8 && self.elapsed > f64::from(self.frames) * 55.;
        if self.frames < 32 && !overloaded {
            return false;
        }
        let mean = self.elapsed / f64::from(self.frames);
        self.frames = 0;
        self.elapsed = 0.0;
        let before = self.level;
        let trial = std::mem::take(&mut self.trial);
        let (slow, fast, max) = match quality {
            Quality::Full => (24.0, 18.0, 3),
            Quality::Fast => (38.0, 25.0, 3),
        };
        if trial {
            self.wait = if mean > slow { (2 * self.wait).clamp(6, 96) } else { 0 };
        }
        if mean > slow {
            self.level = (self.level + 1).min(max);
            self.good = 0;
        } else if mean < fast && self.level > 0 {
            self.good += 1;
            if self.good >= self.wait.max(3) {
                self.level -= 1;
                self.good = 0;
                self.trial = true;
            }
        } else {
            self.good = 0;
        }
        self.level != before
    }
}

/// quality.ts `frameRate`: completed frames per wall second over the last
/// four samples.
#[derive(Clone, Debug)]
pub struct FrameRate {
    count: u64,
    history: std::collections::VecDeque<(f64, u64)>,
}

impl FrameRate {
    pub fn new(start: f64) -> FrameRate {
        FrameRate { count: 0, history: [(start, 0)].into() }
    }

    pub fn complete(&mut self) {
        self.count += 1;
    }

    pub fn read(&mut self, time: f64) -> f64 {
        let (t0, c0) = self.history[0];
        self.history.push_back((time, self.count));
        if self.history.len() > 4 {
            self.history.pop_front();
        }
        1000.0 * (self.count - c0) as f64 / (time - t0)
    }
}

#[cfg(test)]
mod tests;
