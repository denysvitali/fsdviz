//! Where the CPU time of a frame goes, by stage: a [`span`] per layer and
//! per part of the renderer. Off (the default), a span costs one branch.
//! The playback overlay, the benchmarks and the browser's profiler read it
//! (docs/performance.md).
use std::cell::{Cell, RefCell};

/// One stage over the frames since the last [`take`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stage {
    pub name: &'static str,
    /// Own time: nested spans count for themselves, so stages add up.
    pub ms: f64,
    /// Its longest frame.
    pub worst: f64,
    now: f64,
}

/// A frame and the stage that took most of it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Slowest {
    pub ms: f64,
    pub stage: &'static str,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Report {
    pub frames: u32,
    pub stages: Vec<Stage>,
}

/// Who wants the spans. Each reads its own part: neither misses what the
/// other took.
#[derive(Clone, Copy)]
pub enum Reader {
    /// The playback overlay: [`slowest`].
    Overlay = 1,
    /// The console and the benchmarks: [`take`] and the profiler.
    Page = 2,
}

#[derive(Default)]
struct Trace {
    report: Report,
    slowest: Option<Slowest>,
    /// Time spent in the children of each open span.
    open: Vec<f64>,
}

thread_local! {
    /// The bits of its readers.
    static ON: Cell<u8> = const { Cell::new(0) };
    static TRACE: RefCell<Trace> = RefCell::default();
}

impl Trace {
    /// Closes the innermost span, `ms` long.
    fn close(&mut self, name: &'static str, ms: f64) {
        // Tracing began inside this span.
        let Some(children) = self.open.pop() else { return };
        if let Some(parent) = self.open.last_mut() { *parent += ms; }
        let own = (ms - children).max(0.);
        match self.report.stages.iter_mut().find(|s| s.name == name) {
            Some(stage) => stage.now += own,
            None => self.report.stages.push(Stage { name, ms: 0., worst: 0., now: own }),
        }
    }

    fn end_frame(&mut self) {
        let r = &mut self.report;
        let total: f64 = r.stages.iter().map(|s| s.now).sum();
        if let Some(top) = r.stages.iter().max_by(|a, b| a.now.total_cmp(&b.now)) {
            if self.slowest.is_none_or(|s| total > s.ms) {
                self.slowest = Some(Slowest { ms: total, stage: top.name });
            }
        }
        for s in &mut r.stages {
            s.ms += s.now;
            s.worst = s.worst.max(s.now);
            s.now = 0.;
        }
        r.frames += 1;
    }
}

/// Traces while anyone reads it. The first starts from nothing.
pub fn enable(reader: Reader, on: bool) {
    let before = ON.get();
    ON.set(if on { before | reader as u8 } else { before & !(reader as u8) });
    if before == 0 { TRACE.take(); }
}

/// Reads `clock` (a function returning ms) instead of `performance.now`,
/// which the benchmark holds still between frames.
#[cfg(target_arch = "wasm32")]
pub fn set_clock(clock: Option<js_sys::Function>) {
    clock::OTHER.set(clock);
}

/// Counts the spans since the last call as one frame.
pub fn end_frame() {
    if ON.get() != 0 { TRACE.with_borrow_mut(Trace::end_frame); }
}

/// The longest frame since the last call.
pub fn slowest() -> Option<Slowest> {
    TRACE.with_borrow_mut(|t| t.slowest.take())
}

/// The frames ended since the last call. The current one stays for the next.
pub fn take() -> Report {
    TRACE.with_borrow_mut(|t| {
        let current = t.report.stages.iter().map(|s| Stage { ms: 0., worst: 0., ..*s }).collect();
        std::mem::replace(&mut t.report, Report { frames: 0, stages: current })
    })
}

/// The open spans of the drawing thread, for another one to read.
#[cfg(feature = "native")]
static OPEN: std::sync::Mutex<Vec<&'static str>> = std::sync::Mutex::new(vec![]);
#[cfg(feature = "native")]
thread_local! {
    static FOLLOWED: Cell<bool> = const { Cell::new(false) };
}

/// Lets other threads see where this one is, while anyone reads its trace.
#[cfg(feature = "native")]
pub fn follow() {
    FOLLOWED.set(true);
}

/// The spans the followed thread is in, outermost first.
#[cfg(feature = "native")]
pub fn stuck_in() -> String {
    let open = OPEN.lock().unwrap_or_else(|e| e.into_inner());
    if open.is_empty() { "the main loop".into() } else { open.join(" > ") }
}

#[cfg(feature = "native")]
pub fn now_ms() -> f64 {
    clock::now()
}

#[cfg(feature = "native")]
fn note(change: impl FnOnce(&mut Vec<&'static str>)) {
    if FOLLOWED.get() { change(&mut OPEN.lock().unwrap_or_else(|e| e.into_inner())); }
}

/// Measures until dropped.
#[must_use]
pub struct Span(Option<(&'static str, f64)>);

/// Whether anyone reads it.
#[cfg(target_arch = "wasm32")]
pub fn on() -> bool {
    ON.get() != 0
}

pub fn span(name: &'static str) -> Span {
    if ON.get() == 0 { return Span(None); }
    TRACE.with_borrow_mut(|t| t.open.push(0.));
    #[cfg(feature = "native")]
    note(|open| open.push(name));
    Span(Some((name, clock::now())))
}

impl Drop for Span {
    fn drop(&mut self) {
        let Some((name, start)) = self.0.filter(|_| ON.get() != 0) else { return };
        let end = clock::now();
        #[cfg(feature = "native")]
        note(|open| { open.pop(); });
        TRACE.with_borrow_mut(|t| t.close(name, end - start));
        #[cfg(target_arch = "wasm32")]
        if ON.get() & Reader::Page as u8 != 0 { clock::show(name, start, end); }
    }
}

#[cfg(target_arch = "wasm32")]
mod clock {
    use wasm_bindgen::prelude::*;

    #[wasm_bindgen]
    extern "C" {
        #[wasm_bindgen(js_namespace = performance, js_name = now)]
        fn performance_now() -> f64;
        /// Draws the span in a track of Chromium's performance panel. Unlike
        /// `performance.measure` it leaves nothing behind to clear.
        #[wasm_bindgen(js_namespace = console, js_name = timeStamp)]
        fn time_stamp(label: &str, start: f64, end: f64, track: &str);
    }

    thread_local! {
        pub static OTHER: std::cell::RefCell<Option<js_sys::Function>> = const { std::cell::RefCell::new(None) };
    }

    pub fn now() -> f64 {
        OTHER.with_borrow(|other| other.as_ref()?.call0(&JsValue::NULL).ok()?.as_f64()).unwrap_or_else(performance_now)
    }

    pub fn show(name: &str, start: f64, end: f64) {
        time_stamp(name, start, end, "fsdviz");
    }
}

#[cfg(not(target_arch = "wasm32"))]
mod clock {
    pub fn now() -> f64 {
        static START: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
        START.get_or_init(std::time::Instant::now).elapsed().as_secs_f64() * 1000.
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nested_stages_add_up_to_the_frame_and_name_the_slowest() {
        let mut t = Trace::default();
        for (road, whole) in [(2., 5.), (9., 11.)] {
            t.open.extend([0., 0.]);
            t.close("road", road);
            t.close("frame", whole);
            t.end_frame();
        }
        assert_eq!(t.slowest, Some(Slowest { ms: 11., stage: "road" }));
        let r = t.report;
        let of = |name| r.stages.iter().find(|s| s.name == name).map(|s| (s.ms, s.worst)).unwrap();
        assert_eq!((r.frames, of("road"), of("frame")), (2, (11., 9.), (5., 3.)));
    }

    #[test]
    fn spans_measure_only_while_enabled() {
        drop(span("off"));
        end_frame();
        assert_eq!(take(), Report::default());
        // Switched on halfway: the open span started without a clock.
        let early = span("early");
        enable(Reader::Page, true);
        drop(early);
        drop(span("on"));
        end_frame();
        drop(span("next"));
        let r = take();
        assert_eq!((r.frames, r.stages[0].name), (1, "on"));
        // The frame it was taken in counts in full.
        end_frame();
        assert_eq!(take().frames, 1);
        enable(Reader::Page, false);
    }

    #[test]
    fn the_overlay_leaves_the_pages_trace_alone() {
        enable(Reader::Overlay, true);
        enable(Reader::Page, true);
        for _ in 0..3 {
            drop(span("road"));
            end_frame();
            assert_eq!(slowest().map(|s| s.stage), Some("road"));
        }
        enable(Reader::Overlay, false);
        drop(span("road"));
        end_frame();
        assert_eq!(take().frames, 4);
        enable(Reader::Page, false);
    }
}
