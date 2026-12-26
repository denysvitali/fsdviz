use leptos::prelude::*;

use super::state::State;
use super::{aria as pressed, Icon};
use crate::log::model::Indicator;
use crate::ui::icons;
use crate::ui::model::TrackInfo;

/// The selected road user (`.rp-inspect`).
#[component]
pub fn TrackPanel(s: State, selected: Memo<Option<TrackInfo>>) -> impl IntoView {
    let row = move |f: fn(&TrackInfo) -> Option<(String, String)>| {
        move || {
            selected.get().as_ref().and_then(f).map(|(k, v)| {
                view! {
                    <dt>{k}</dt>
                    <dd>{v}</dd>
                }
            })
        }
    };
    view! {
        <aside class="rp-inspect">
            <div>
                <b>{move || selected.get().map(|t| format!("Track #{}", t.id))}</b>
                <button title="Clear selection" on:click=move |_| s.selection.set(None)>
                    <Icon icon=icons::X size=16 />
                </button>
            </div>
            <dl>
                {row(|t| t.status.map(|label| ("APE".into(), label.into())))}
                {row(|t| t.warning_duration.map(|v| ("Warning".into(), format!("{v:.2} s"))))}
                {row(|t| t.lead.then(|| ("In path".into(), "Closest".into())))}
                {row(|t| (t.lamp_flags != 0).then(|| ("Lamp flags".into(), format!("0x{:02X}", t.lamp_flags))))}
                {row(|t| t.speed.map(|v| ("Est. speed".into(), format!("{v:.1} km/h"))))}
                {row(|t| t.closing.map(|c| ((if c < 0.0 { "Opening" } else { "Closing" }).into(), format!("{:.1} km/h", c.abs()))))}
                {row(|t| Some(("Class".into(), t.class.clone())))}
                {row(|t| {
                    t.indicator
                        .map(|i| {
                            (
                                "Turn signal".into(),
                                if i == Indicator::Both { "Hazards".into() } else { i.as_str().into() },
                            )
                        })
                })}
                {row(|t| Some(("Range".into(), format!("{:.1} m", t.x.hypot(t.y)))))}
                {row(|t| Some(((if t.x >= 0.0 { "Ahead" } else { "Behind" }).into(), format!("{:.1} m", t.x.abs()))))}
                {row(|t| Some(((if t.y >= 0.0 { "Left" } else { "Right" }).into(), format!("{:.1} m", t.y.abs()))))}
                {row(|t| Some(("Yaw".into(), format!("{:.1}°", t.yaw.to_degrees()))))}
                {row(|t| Some(("Length".into(), format!("{:.2} m", t.length))))}
                {row(|t| Some(("Width".into(), format!("{:.2} m", t.width))))}
                {row(|t| Some(("Height".into(), format!("{:.2} m", t.height))))}
            </dl>
            <button class="rp-lock" aria-pressed=move || pressed(s.lock.get()) on:click=move |_| s.lock.update(|l| *l = !*l)>
                <Icon icon=icons::FOCUS_CENTERED size=15 />
                {move || if s.lock.get() { "Release camera" } else { "Follow track" }}
            </button>
        </aside>
    }
}
