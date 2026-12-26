use leptos::prelude::*;

use super::forecast_panel::ForecastPanel;
use super::player::Controls;
use super::state::State;
use super::{aria as pressed, Icon};
use crate::ui::forecast::shown_speed;
use crate::ui::icons;
use crate::ui::layers::Layer;
use crate::ui::model::Counts;

/// Speed, gear, FSD and warnings (`.rp-speed`), with the forecast below.
#[component]
pub fn Readout(s: State, hidden: RwSignal<bool>, wall_overlap: RwSignal<bool>, counts: Memo<Counts>) -> impl IntoView {
    let has = move |l: Layer| s.layers.get().has(l);
    // The driving readout stays on screen when the controls fade.
    // Slow the routine numbers, never a warning or a change of state.
    let speed_text = Memo::new(move |_| {
        let (t, playing) = (s.time.get(), s.playing.get());
        s.drive
            .with(|d| shown_speed(&d.log(), t, playing))
            .map_or("—".to_string(), |v| format!("{:.1}", v.abs()))
    });
    let gear = Memo::new(move |_| {
        let t = s.time.get();
        s.drive.with(|d| d.gear_at(t))
    });
    let unknown = Memo::new(move |_| {
        let t = s.time.get();
        s.layers.get().has(Layer::ParkAssist) && s.drive.with(|d| d.clearance_unknown(t))
    });
    let traffic_warning = Memo::new(move |_| {
        let t = s.time.get();
        s.drive.with(|d| d.traffic_warning(t))
    });
    let limit = Memo::new(move |_| {
        let t = s.time.get();
        s.drive.with(|d| d.log().map_edge(t).map(|e| e.limit)).filter(|&l| l > 0)
    });
    let intent = Memo::new(move |_| {
        let t = s.time.get();
        s.drive.with(|d| d.intent_at(t))
    });
    let planned = Memo::new(move |_| intent.get().next.map(|v| {
        let now = s.drive.with_untracked(|d| d.speed_at(s.time.get_untracked())).map_or(0., |v| f64::from(v).abs());
        (if v < now { "down" } else { "up" }, format!("{v:.0}"))
    }));
    let gap = Memo::new(move |_| intent.get().gap.map(|(meters, seconds)| {
        if meters < 1. { return "<1 m".to_owned(); }
        format!("≈{meters:.0} m{}", seconds.map_or(String::new(), |s| format!(" · {s:.1} s")))
    }));
    // FSD pill: engaged, a takeover within 5 s, or manual (ready: FSD is
    // available, which only tints the wheel).
    let fsd = Memo::new(move |_| {
        let t = s.time.get();
        s.drive.with(|d| {
            let ap = d.autopilot();
            if ap.engaged_at(t) {
                ("on", "FSD".to_string())
            } else if let Some(e) = ap.takeover_at(t) {
                ("off", e.describe())
            } else if d.available_at(t) {
                ("ready", "Manual".into())
            } else {
                ("manual", "Manual".into())
            }
        })
    });
    let surface = Memo::new(move |_| {
        if has(Layer::SignalsOnly) {
            "Signals only"
        } else if has(Layer::Contours) && !has(Layer::Raster) && !has(Layer::Area)
            && !has(Layer::Feature) && !counts.get().has_raster && counts.get().lanes.is_some()
        {
            "Estimated road"
        } else {
            s.layers.get().mode().label()
        }
    });

    view! {
        <div class="rp-speed">
            <div class="rp-reading">
                <strong>{move || speed_text.get()}</strong>
                " km/h"
                <Show when=move || gear.get().is_some()>
                    <span class="rp-gear" data-gear=move || gear.get() title="Selected gear">{move || gear.get()}</span>
                </Show>
                <Show when=move || limit.get().is_some()>
                    <span class="rp-limit" title="Speed limit on the car's map">{move || limit.get()}</span>
                </Show>
                <Show when=move || planned.with(Option::is_some)>
                    <span class="rp-planned" data-way=move || planned.get().map(|p| p.0) title="Speed at the end of the recorded forecast">
                        {move || planned.get().map(|p| p.1)}
                    </span>
                </Show>
            </div>
            <Show when=move || s.drive.with(|d| d.reports_engagement(s.time.get()))>
                <span class="rp-fsd" data-state=move || fsd.get().0 aria-live="polite"
                    title=move || match fsd.get().0 {
                        "ready" => "FSD is available",
                        "manual" => "FSD is not available",
                        _ => "",
                    }>
                    <Icon icon=icons::STEERING_WHEEL size=14 />
                    " "
                    {move || fsd.get().1}
                </span>
            </Show>
            <Show when=move || gap.with(Option::is_some)>
                <span class="rp-gap" title="Estimated bumper gap straight ahead and time to travel it at the current speed">
                    <Icon icon=icons::CAR size=14 />
                    {move || gap.get()}
                </span>
            </Show>
            <Show when=move || intent.get().braking>
                <span class="rp-braking">"Braking"</span>
            </Show>
            <Show when=move || traffic_warning.get().is_some()>
                <span class="rp-braking" role="status">{move || traffic_warning.get()}</span>
            </Show>
            <Show when=move || wall_overlap.get() && traffic_warning.get().is_none()>
                <span class="rp-uncertain rp-mismatch" title="The recorded plan overlaps a wall in the reconstruction. Real clearance cannot be inferred from this.">"Plan crosses estimated wall"</span>
            </Show>
            <Show when=move || unknown.get() && !wall_overlap.get() && traffic_warning.get().is_none()>
                <span class="rp-uncertain" title="The roadside is estimated. The recording has no confirmed proximity returns here.">"Clearance unknown"</span>
            </Show>
            <div class="rp-guidance">
                <Show when=move || {
                    has(Layer::Route) && s.drive.with(|d| d.has_forecasts()) && !s.machine.get()
                }>
                    <ForecastPanel s />
                </Show>
                <Controls hidden>
                    <button class="rp-surface" data-signals=move || pressed(has(Layer::SignalsOnly))
                            title=move || match surface.get() {
                                "Signals only" => "Return to scene (M)",
                                "Estimated road" => "Estimated from lane curves, vehicle motion and nearby traffic. Switch to Signals only (M)",
                                _ => "Switch to Signals only (M)",
                            }
                            aria-label=move || if has(Layer::SignalsOnly) { "Return to scene" } else { "Switch to Signals only" }
                            on:click=move |_| s.layers.update(|l| *l = l.toggle(Layer::SignalsOnly))>
                            <Icon icon=icons::STACK_2 size=14 />
                            {move || surface.get()}
                        </button>
                </Controls>
            </div>
        </div>
    }
}
