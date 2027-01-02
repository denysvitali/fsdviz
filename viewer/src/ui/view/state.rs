//! Player state shared by the stage, footer and panels (copyable signals).
use leptos::prelude::*;

use super::Shared;
use crate::render::frame::RecordFile;
use crate::ui::car::Camera;
use crate::ui::layers::Layers;
use crate::ui::timeline;

#[derive(Clone, Copy)]
pub struct State {
    /// The drive; notified (not replaced) as records stream in.
    pub drive: RwSignal<Shared, LocalStorage>,
    /// The opened file, for records re-read on demand (inspector, scans).
    pub file: StoredValue<RecordFile, LocalStorage>,
    pub time: RwSignal<f64>,
    /// `time` for the stage overlays. It holds once they have faded.
    pub hud: Memo<f64>,
    pub playing: RwSignal<bool>,
    pub first_frame: StoredValue<bool>,
    pub rate: RwSignal<f64>,
    /// Records are still arriving.
    pub streaming: Signal<bool>,
    /// Following a growing recording (shows Latest).
    pub following: Signal<bool>,
    pub layers: RwSignal<Layers>,
    /// Car mode or a replay preset (ui/car.rs).
    pub camera: RwSignal<Camera>,
    /// Picked track and whether the camera follows it.
    pub selection: RwSignal<Option<u32>>,
    pub lock: RwSignal<bool>,
    /// Controls hidden (H).
    pub clean: RwSignal<bool>,
    /// Layers panel open (L).
    pub panel: RwSignal<bool>,
    /// The panel shows the APE inspector instead of the layers.
    pub inspect: RwSignal<bool>,
    /// Time Machine open, and its share of the width in percent.
    pub machine: RwSignal<bool>,
    pub split: RwSignal<f64>,
    /// Forecast sample under the cursor (expanded forecast panel).
    pub cursor: RwSignal<Option<usize>>,
    /// Route map expanded (Escape closes it first).
    pub map_large: RwSignal<bool>,
    /// Openings mask chosen in the Car group (ui/openings.rs); None follows
    /// the recording.
    pub openings_override: RwSignal<Option<u16>>,
    /// Exterior lights mask chosen in the Car group (ui/lights.rs); None
    /// follows `;lights=` or the illustrative default.
    pub lights_override: RwSignal<Option<u8>>,
}

impl State {
    pub fn duration(&self) -> f64 {
        self.drive.with(|d| d.duration())
    }

    /// Waiting at the end of the loaded data for more records.
    pub fn buffering(&self) -> bool {
        self.playing.get() && self.streaming.get() && self.time.get() >= self.duration()
    }

    pub fn seek(&self, t: f64) {
        if (t - self.time.get_untracked()).abs() > 0.5 {
            self.selection.set(None);
        }
        self.playing.set(false);
        let d = self.drive.with_untracked(|d| d.duration());
        self.time.set(t.clamp(0.0, d));
    }

    pub fn play(&self) {
        if self.playing.get_untracked() {
            self.playing.set(false);
            return;
        }
        let t = self.time.get_untracked();
        let finished = !self.streaming.get_untracked() && t >= self.drive.with_untracked(|d| d.duration());
        self.play_from(if finished { 0.0 } else { t });
    }

    /// A pause, seek and restart can all land between animation callbacks.
    /// Draw the chosen frame before advancing the playback clock.
    pub fn play_from(&self, time: f64) {
        self.first_frame.set_value(true);
        self.time.set(time);
        self.playing.set(true);
    }

    pub fn step(&self, direction: f64) {
        let t = self.time.get_untracked();
        let next = self
            .drive
            .with_untracked(|d| timeline::step(&d.speed(), t, direction));
        self.seek(next);
    }
}
