//! Keeps a hot computer from throttling. At about 92 °C the car's chip
//! cuts its clocks, and frames go from 55 to 30 a second until it has cooled.
//! Giving up some light and scenery before that holds a steady rate.
use std::path::PathBuf;
use std::sync::{atomic::{AtomicU32, Ordering}, Arc};
use std::time::Duration;

/// °C from which each step is taken, and under which one is taken back.
const HOT: f32 = 88.;
/// It throttles about here: take every step at once. A drive can start this hot.
const THROTTLES: f32 = 91.;
const COOL: f32 = 80.;
/// Milliseconds for a step to show on the sensors, and to stay cool.
const SETTLE: f64 = 30_000.;
const STAY: f64 = 60_000.;
/// Compact shadows, then none. Never the resolution.
const STEPS: usize = 2;

#[derive(Default)]
struct Governor {
    steps: usize,
    /// When the last step was taken, or it was last too warm to go back.
    since: f64,
}

impl Governor {
    fn follow(&mut self, celsius: f32, now: f64) -> usize {
        if celsius >= THROTTLES {
            (self.steps, self.since) = (STEPS, now);
        } else if celsius >= HOT {
            if self.steps == 0 || self.steps < STEPS && now - self.since >= SETTLE {
                (self.steps, self.since) = (self.steps + 1, now);
            }
        } else if celsius >= COOL {
            // Between the two it stays as it is.
            self.since = self.since.max(now - SETTLE);
        } else if self.steps > 0 && now - self.since >= STAY {
            (self.steps, self.since) = (self.steps - 1, now);
        }
        self.steps
    }
}

pub(super) struct Heat {
    /// Thousandths of a degree, 0 while unknown.
    hottest: Arc<AtomicU32>,
    governor: Governor,
}

impl Heat {
    /// A driver can take a while to answer: never ask on the drawing thread.
    pub fn watch() -> Self {
        let hottest = Arc::new(AtomicU32::new(0));
        let out = Arc::downgrade(&hottest);
        let _ = std::thread::Builder::new().name("heat".into()).spawn(move || {
            let sensors = sensors();
            while let Some(out) = out.upgrade().filter(|_| !sensors.is_empty()) {
                let all = sensors.iter().filter_map(|p| std::fs::read_to_string(p).ok()?.trim().parse::<u32>().ok());
                out.store(all.filter(|t| (1_000..125_000).contains(t)).max().unwrap_or(0), Ordering::Relaxed);
                drop(out);
                std::thread::sleep(Duration::from_secs(2));
            }
        });
        Self { hottest, governor: Governor::default() }
    }

    pub fn celsius(&self) -> Option<f32> {
        Some(self.hottest.load(Ordering::Relaxed)).filter(|&t| t > 0).map(|t| t as f32 / 1000.)
    }

    /// Steps of detail to go without at `now`, in ms.
    pub fn steps(&mut self, now: f64) -> usize {
        self.celsius().map_or(0, |t| self.governor.follow(t, now))
    }
}

fn sensors() -> Vec<PathBuf> {
    let list = |dir: &str| std::fs::read_dir(dir).into_iter().flatten().flatten().map(|e| e.path()).collect::<Vec<_>>();
    let zones = list("/sys/class/thermal").into_iter().map(|p| p.join("temp"));
    let inputs = list("/sys/class/hwmon").into_iter().flat_map(|p| std::fs::read_dir(p).into_iter().flatten().flatten().map(|e| e.path()))
        .filter(|p| p.file_name().and_then(|n| n.to_str()).is_some_and(|n| n.starts_with("temp") && n.ends_with("_input")));
    zones.chain(inputs).filter(|p| p.is_file()).collect()
}

#[test]
fn heat_takes_detail_in_steps_and_gives_it_back_once_it_stays_cool() {
    let mut g = Governor::default();
    let mut at = |celsius, seconds: f64| g.follow(celsius, seconds * 1000.);
    assert_eq!([at(87., 0.), at(88., 1.), at(90., 20.), at(90., 31.), at(97., 300.)], [0, 1, 1, 2, 2]);
    // Warm is no reason to go back, nor is a short dip.
    assert_eq!([at(81., 400.), at(79., 420.), at(79., 429.)], [2, 2, 2]);
    assert_eq!([at(79., 431.), at(70., 480.), at(70., 492.), at(70., 900.)], [1, 1, 0, 0]);
    // No waiting where it throttles already.
    assert_eq!(Governor::default().follow(94., 0.), 2);
}
