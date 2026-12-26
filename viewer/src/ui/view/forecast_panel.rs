//! APE trajectory panel (ForecastPanel.tsx): the plan's length, and when
//! expanded its speed against the recorded speed with a sample cursor.
use leptos::prelude::*;

use super::state::State;
use super::{aria, Icon};
use crate::ui::forecast::{apart, moving, readout, Chart, LAST};
use crate::ui::icons;

#[component]
pub fn ForecastPanel(s: State) -> impl IntoView {
    let expanded = move || s.cursor.get().is_some();
    let plan = Memo::new(move |_| {
        if !expanded() { return None; }
        let t = s.time.get();
        s.drive.with(|d| d.forecast_at(t, true))
    });
    let index = move || s.cursor.get().unwrap_or(LAST);
    let summary = Memo::new(move |_| {
        let (t, moving) = (s.time.get(), s.playing.get() && !expanded());
        s.drive.with(|d| readout(&d.log(), t, moving))
    });
    let has_point = Memo::new(move |_| {
        let i = index();
        plan.with(|p| {
            p.as_ref()
                .is_some_and(|p| moving(&p.path).is_some() && i < p.path.len())
        })
    });
    let chart = move || {
        plan.with(|p| {
            p.as_ref()
                .map(|p| Chart::new(&p.path, &p.recorded))
                .unwrap_or(Chart::new(&[], &[]))
        })
    };
    let point = move || {
        plan.with(|p| p.as_ref().and_then(|p| p.path.get(index()).copied()))
            .unwrap_or_default()
    };
    let reached = move || plan.with(|p| p.as_ref().and_then(|p| p.recorded.get(index()).copied()));
    view! {
        <aside class="rp-forecast">
            <button
                aria-label="Compare APE trajectory"
                aria-expanded=move || aria(expanded())
                on:click=move |_| s.cursor.set(if expanded() { None } else { Some(LAST) })
            >
                <Icon icon=icons::ROUTE size=16 />
                <b title="Distance and time refer to the vehicle’s forecast. Pause or open for the current packet.">
                    {move || summary.with(|r| r.as_ref().map(|v| v.label))}
                </b>
                {move || summary.with(|r| r.as_ref().map_or_else(|| "No forecast".to_owned(), |v| v.distance.clone()))}
                <Show when=move || summary.with(|r| r.as_ref().is_some_and(|v| v.horizon.is_some()))>
                    <span>"·"</span>
                    {move || summary.get().and_then(|v| v.horizon)}
                </Show>
                <Icon icon=icons::CHEVRON_DOWN size=13 />
            </button>
            <Show when=expanded>
                <section>
                    <Show
                        when=move || has_point.get()
                        fallback=move || {
                            if plan.with(|p| p.as_ref().and_then(|p| p.path.first()).is_some_and(|e| e.seconds < 0.0)) {
                                "APE sent a path without timing. A timed comparison is unavailable."
                            } else if plan.with(|p| p.as_ref().is_some_and(|p| !p.path.is_empty())) {
                                "No movement in this forecast."
                            } else {
                                "Waiting for a trajectory."
                            }
                        }
                    >
                        <div class="fc-values">
                            <div>
                                <span>"Forecast"</span>
                                <b>{move || format!("{:.1}", point().speed)}</b>
                                " km/h"
                            </div>
                            <div>
                                <span>"Replay only"</span>
                                <b>{move || reached().and_then(|r| r.speed).map_or("—".into(), |v| format!("{v:.1}"))}</b>
                                " km/h"
                            </div>
                        </div>
                        <svg viewBox="-18 0 254 68" aria-label="Forecast and recorded speed over the forecast period">
                            <g font-size="10" fill="#506783">
                                <text x="0" y="11" text-anchor="end">{move || chart().high}</text>
                                <text x="0" y="63" text-anchor="end">{move || chart().low}</text>
                            </g>
                            {[8, 34, 60].map(|v| view! { <path d=format!("M6 {v}h224") stroke="#dae3ed"></path> })}
                            <path
                                d=move || plan.with(|p| p.as_ref().map(|p| chart().line(p.path.iter().map(|v| (v.seconds, Some(v.speed))))))
                                fill="none"
                                stroke="#1463ec"
                                stroke-width="2.4"
                            ></path>
                            <path
                                d=move || plan.with(|p| p.as_ref().map(|p| chart().line(p.recorded.iter().map(|v| (v.seconds, v.speed)))))
                                fill="none"
                                stroke="#cc710a"
                                stroke-width="2.1"
                                stroke-dasharray="4 3"
                            ></path>
                            <path d=move || format!("M{} 3v61", chart().x(point().seconds)) stroke="#647389"></path>
                            <circle cx=move || chart().x(point().seconds) cy=move || chart().y(point().speed) r="4" stroke="white" fill="#1463ec"></circle>
                            {move || {
                                reached().and_then(|r| r.speed).map(|v| {
                                    view! {
                                        <circle cx=chart().x(point().seconds) cy=chart().y(v) r="3" stroke="white" fill="#cf7000"></circle>
                                    }
                                })
                            }}
                        </svg>
                        <input
                            type="range"
                            min="0"
                            max=LAST
                            prop:value=index
                            aria-label="Forecast sample"
                            aria-valuetext=move || format!("{:.2} seconds ahead", point().seconds)
                            on:input=move |e| {
                                if let Ok(i) = event_target_value(&e).parse() {
                                    s.cursor.set(Some(i));
                                }
                            }
                        />
                        <div class="fc-time">
                            <b>{move || format!("+{:.2} s · {:.1} m", point().seconds, point().meters)}</b>
                            {move || apart(&point(), reached().as_ref()).map_or("No matching pose".into(), |e| format!("{e:.2} m apart"))}
                        </div>
                    </Show>
                </section>
            </Show>
        </aside>
    }
}
