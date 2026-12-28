//! How well a whole drive stands on the map, in numbers without a place, a name
//! or a date (docs/viewer.md § How the map lies).
use super::*;
use crate::render::world::{survey::Survey, World};
use glam::DVec2;
use std::time::{Duration, Instant};

/// Frames per second of the drive.
const RATE: u32 = 4;
/// How many places are sought again out of the blue.
const JUMPS: usize = 20;

pub(super) struct Ride {
    pub(super) stage: Stage,
    /// It had to wait for tiles since last asked.
    late: bool,
}

impl Ride {
    pub(super) fn new(log: Log, depot: &map_runtime::Depot) -> Self {
        let mut stage = Stage::new(log, looks()[0]);
        // The others say nothing of where the car stands, and take their time.
        stage.scene.layers.retain(|l| ["map", "buildings", "aerial"].contains(&l.name()));
        let world = World::made_up(&stage.scene.renderer(), depot.source(), 4);
        stage.scene.renderer.borrow_mut().set_world(world);
        Self { stage, late: false }
    }

    /// `all` waits for everything around, else only for what the map needs to
    /// show: tiles from a network come when they come.
    pub(super) fn frame(&mut self, time: f64, playing: bool, all: bool) {
        self.stage.frame(time, playing);
        let start = Instant::now();
        while self.stage.scene.renderer().world.as_ref().is_some_and(|w| { let [busy, needed] = w.lacks(); busy && (all || needed) }) {
            assert!(start.elapsed() < Duration::from_secs(60), "the tiles don't come: {}", self.stage.scene.renderer().world.as_ref().unwrap().status());
            self.late |= start.elapsed() > Duration::from_millis(500);
            std::thread::sleep(Duration::from_millis(2));
            self.stage.frame(time, false);
        }
    }

    fn survey(&self, time: f64) -> Option<Survey> {
        let log = self.stage.drive.log();
        let pose = crate::analysis::pose::pose_at(&log.poses, time)?;
        let mut r = self.stage.scene.renderer.borrow_mut();
        let geo = r.scenery.geo(&log.route, crate::analysis::pose::Poses::Local(&log.poses), Some(&pose), time)?;
        let astray = r.scenery.astray();
        Some(r.world.as_ref()?.survey(&geo, astray, &log, &pose))
    }
}

/// `FSDVIZ_FSDLOG=drive.fsdv2 FSDVIZ_MAPS=DIR cargo test --features native
/// how_the_map_lies -- --ignored --nocapture`
#[test]
#[ignore]
fn how_the_map_lies() {
    let log = std::env::var_os("FSDVIZ_FSDLOG").map_or_else(demo, |path| {
        let mut b = crate::log::LogBuilder::new();
        b.push(&std::fs::read(path).expect("FSDVIZ_FSDLOG"));
        b.finish().unwrap()
    });
    let end = log.duration as usize;
    let depot = map_runtime::Depot::open(map_runtime::Config::from_env()).expect("FSDVIZ_MAPS, or FSDVIZ_MAPS_URL and FSDVIZ_MAPS_CACHE");
    let mut d = Ride::new(log, &depot);

    println!("   s  look   storey  below  aside  lines  sure  moved r/a    others off wall  buried");
    let mut all: Vec<Option<Survey>> = vec![];
    let mut first = None;
    let mut late = 0;
    for second in 0..end {
        for i in 0..RATE { d.frame(second as f64 + f64::from(i) / f64::from(RATE), true, second == 0); }
        late += usize::from(std::mem::take(&mut d.late));
        let s = d.survey(second as f64 + f64::from(RATE - 1) / f64::from(RATE));
        if let Some(s) = s.filter(|s| s.covered) {
            // Heights count from the first, which says nothing of where.
            let level = s.level.map(|l| l - *first.get_or_insert(l));
            let some = |v: Option<f64>| v.map_or("    -".into(), |v| format!("{v:5.1}"));
            let moved = s.moved.map_or("    -     -".into(), |m| format!("{:5.1} {:5.1}", m.x, m.y));
            println!("{second:4}  {:5} {:>7}  {:5.2}  {}  {}  {:4.2}  {moved}  {:6} {:3} {:4}  {:6.1}", if s.shown { "map" } else if s.lost { "lost" } else { "older" },
                some(level), s.enclosed, some(s.aside), some(s.gap.map(f64::from)), s.sure, s.others[0], s.others[1], s.others[2], s.buried);
        }
        all.push(s);
    }

    // The same places again from nowhere, the last first.
    let (mut sought, mut differ) = (0, [0; 3]);
    for second in (0..end).rev().step_by((end / JUMPS).max(1)) {
        let time = second as f64 + f64::from(RATE - 1) / f64::from(RATE);
        for _ in 0..12 { d.frame(time, false, true); }
        let (Some(a), Some(b)) = (all[second].filter(|s| s.covered), d.survey(time)) else { continue };
        sought += 1;
        if a.shown != b.shown || a.level.zip(b.level).is_some_and(|(a, b)| (a - b).abs() > 1.5) {
            let of = |s: Survey| if s.shown { "map" } else if s.lost { "lost" } else { "older" };
            println!("{second:4}  {} after a jump, not {}, {:.1} m higher", of(b), of(a), b.level.zip(a.level).map_or(0., |(b, a)| b - a));
        }
        differ[0] += usize::from(a.shown != b.shown);
        let (Some(m), Some(n)) = (a.moved, b.moved) else { continue };
        differ[1] += usize::from((m.x - n.x).abs() > 0.5);
        differ[2] += usize::from(a.level.zip(b.level).is_some_and(|(a, b)| (a - b).abs() > 1.5));
    }

    let on: Vec<Survey> = all.iter().flatten().filter(|s| s.covered).copied().collect();
    let shown: Vec<&Survey> = on.iter().filter(|s| s.shown).collect();
    let part = |n: usize, of: usize| format!("{:5.1} % of {of}", 100. * n as f64 / of.max(1) as f64);
    let spread = |v: Vec<f64>| {
        let mut v: Vec<f64> = v.into_iter().map(f64::abs).collect();
        v.sort_by(f64::total_cmp);
        let at = |p: f64| v.get((v.len().saturating_sub(1) as f64 * p) as usize).copied().unwrap_or(f64::NAN);
        format!("median {:.2} m, nine in ten {:.2} m, over 1 m {}", at(0.5), at(0.9), part(v.iter().filter(|v| **v > 1.).count(), v.len()))
    };
    let jumps = all.windows(2).filter_map(|w| Some((w[0]?.moved?, w[1]?.moved?))).map(|(a, b): (DVec2, DVec2)| (a.x - b.x).abs()).collect::<Vec<_>>();
    println!("seconds with streets    {}", part(on.len(), end));
    println!("  waited for tiles      {}", part(late, end));
    println!("  it shows              {}", part(shown.len(), on.len()));
    println!("  it lacks the road     {}", part(on.iter().filter(|s| s.lost).count(), on.len()));
    println!("off the lane's middle   {}", spread(shown.iter().filter_map(|s| s.aside).collect()));
    println!("off the lines seen      {}", spread(shown.iter().filter_map(|s| s.gap.map(f64::from)).collect()));
    println!("sideways over 0.5 m/s   {}", part(jumps.iter().filter(|j| **j > 0.5).count(), jumps.len()));
    let others = shown.iter().fold([0; 3], |a, s| [0, 1, 2].map(|k| a[k] + s.others[k]));
    println!("vehicles off the road   {}", part(others[1], others[0]));
    println!("vehicles inside a wall  {}", part(others[2], others[0]));
    println!("ground before the car   {}", part(shown.iter().filter(|s| s.buried > 1.).count(), shown.len()));
    println!("a jump there differs    look {}, sideways {}, storey {}", part(differ[0], sought), part(differ[1], sought), part(differ[2], sought));
}
