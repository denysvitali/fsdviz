//! Footer (Replay.tsx): transport, build badge, Time Machine toggle, model
//! and rate pickers, and the timeline with the speed chart, FSD bands,
//! takeovers and traffic-light approaches.
use leptos::ev;
use leptos::prelude::*;

use super::state::State;
use super::{aria, BuildLink, Icon};
use crate::ui::format::clock;
use crate::ui::icons;
use crate::ui::events::Kind;
use crate::render::assets::{self, Asset};
use crate::ui::layers::{Layer, RATES};
use crate::analysis::autopilot::EngagementKind;
use crate::ui::timeline::{percent, playhead};

#[component]
pub fn Footer(s: State, model: RwSignal<Asset>, custom: RwSignal<Option<String>>) -> impl IntoView {
    // Always mounted: the saved imagery nudge applies with Layers closed.
    super::imagery_nudge::restore(s);
    let hover = RwSignal::new(None::<f64>);
    let graph = Memo::new(move |_| s.drive.with(|d| d.speed_graph()));
    let played = Memo::new(move |shown: Option<&f64>| playhead(shown.copied(), s.time.get(), s.duration(), s.playing.get()));
    let preview = move || {
        let h = hover.get()?;
        let d = s.duration();
        let v = s.drive.with(|dr| dr.speed_at(h * d));
        Some(format!(
            "{} · {} km/h",
            clock(h * d),
            v.map_or("—".into(), |v| format!("{:.1}", v.abs()))
        ))
    };
    let models = move || {
        if assets::firmware() {
            Asset::FIRMWARE.to_vec()
        } else {
            [Some(Asset::Generic), custom.with(Option::is_some).then_some(Asset::Custom)].into_iter().flatten().collect()
        }
    };
    view! {
        <footer>
            <div class="rp-row">
                <div class="rp-transport">
                    <button title="Previous update" on:click=move |_| s.step(-1.0)>
                        <Icon icon=icons::PLAYER_SKIP_BACK />
                    </button>
                    <button class="rp-play" title=move || if s.playing.get() { "Pause" } else { "Play" } on:click=move |_| s.play()>
                        {move || {
                            let icon = if s.playing.get() { icons::PLAYER_PAUSE_FILLED } else { icons::PLAYER_PLAY_FILLED };
                            view! { <Icon icon /> }
                        }}
                    </button>
                    <button title="Next update" on:click=move |_| s.step(1.0)>
                        <Icon icon=icons::PLAYER_SKIP_FORWARD />
                    </button>
                    <output>
                        {move || clock(s.time.get())}
                        <span>{move || clock(s.duration())}</span>
                    </output>
                    <Show when=move || s.following.get()>
                        <button
                            class="rp-edge"
                            title="Play from two seconds behind the newest data"
                            on:click=move |_| {
                                s.rate.set(1.0);
                                s.play_from((s.drive.with_untracked(|d| d.duration()) - 2.0).max(0.0));
                            }
                        >
                            "Latest"
                        </button>
                    </Show>
                </div>
                <BuildLink class="rp-build" />
                <button class="tm-toggle" title="Time Machine" aria-label="Time Machine" aria-pressed=move || aria(s.machine.get()) on:click=move |_| s.machine.update(|m| *m = !*m)>
                    <Icon icon=icons::CAMERA size=16 />
                    <span>"Time Machine"</span>
                </button>
                <div class="rp-model" title=move || model.get().label()>
                    <Icon icon=icons::CAR size=18 />
                    <select
                        aria-label="Vehicle model"
                        on:change=move |e| {
                            let v = event_target_value(&e);
                            if let Some(m) = models().into_iter().find(|m| m.label() == v) {
                                model.set(m);
                            }
                        }
                    >
                        {move || models().into_iter().map(|m| view! { <option prop:selected=move || model.get() == m>{m.label()}</option> }).collect_view()}
                    </select>
                </div>
                <select
                    aria-label="Playback rate"
                    on:change=move |e| {
                        if let Ok(r) = event_target_value(&e).parse() {
                            s.rate.set(r);
                        }
                    }
                >
                    {RATES.map(|(r, label)| view! { <option value=r.to_string() prop:selected=move || s.rate.get() == r>{label}</option> }).collect_view()}
                </select>
            </div>
            <div
                class="rp-chart"
                on:pointermove=move |e: ev::PointerEvent| {
                    if e.pointer_type() == "touch" {
                        return;
                    }
                    let Some(el) = e.current_target().and_then(|t| wasm_bindgen::JsCast::dyn_into::<web_sys::Element>(t).ok()) else {
                        return;
                    };
                    let r = el.get_bounding_client_rect();
                    hover.set(Some(((f64::from(e.client_x()) - r.left()) / r.width()).clamp(0.0, 1.0)));
                }
                on:pointerdown=move |_| hover.set(None)
                on:pointerleave=move |_| hover.set(None)
            >
                <Show when=move || hover.with(Option::is_some)>
                    <div class="rp-hover" style:left=move || format!("{}%", hover.get().unwrap_or(0.0) * 100.0)>
                        <span style:transform=move || format!("translateX({}%)", -100.0 * hover.get().unwrap_or(0.0))>
                            {preview}
                        </span>
                    </div>
                </Show>
                <div class="rp-playhead" style:left=move || format!("{}%", percent(played.get(), s.duration()))></div>
                <svg viewBox="0 0 799 40" preserveAspectRatio="none" aria-label="Speed over time">
                    <defs>
                        <linearGradient id="velocity" x1="0" x2="0" y1="0" y2="1">
                            <stop stop-color="#53b2ff" stop-opacity=".4"></stop>
                            <stop offset="1" stop-color="#53b2ff" stop-opacity=".04"></stop>
                        </linearGradient>
                    </defs>
                    <clipPath id="played">
                        <rect width=move || 7.99 * percent(played.get(), s.duration()) height="40"></rect>
                    </clipPath>
                    <polygon points=move || format!("0,40 {} 799,40", graph.get()) fill="url(#velocity)" clip-path="url(#played)"></polygon>
                    <polyline points=move || graph.get() fill="none" stroke="#7a90aa" stroke-width="1.3" vector-effect="non-scaling-stroke"></polyline>
                    <polyline points=move || graph.get() fill="none" stroke="#54b2ff" stroke-width="1.7" vector-effect="non-scaling-stroke" clip-path="url(#played)"></polyline>
                </svg>
                <input
                    aria-label="Replay time"
                    type="range"
                    min="0"
                    max=move || s.duration()
                    step="any"
                    prop:value=move || played.get()
                    on:input=move |e| {
                        if let Ok(t) = event_target_value(&e).parse() {
                            s.seek(t);
                        }
                    }
                />
                {move || {
                    s.drive.with(|d| {
                        let duration = d.duration();
                        let ap = d.autopilot();
                        let spans = ap.spans.iter().map(|sp| {
                            view! {
                                <span
                                    class="rp-engaged"
                                    title=format!("FSD engaged {} – {}", clock(sp.start), clock(sp.end))
                                    style:left=format!("{}%", percent(sp.start, duration))
                                    style:width=format!("{}%", percent(sp.end - sp.start, duration))
                                ></span>
                            }
                        });
                        let events = ap.events.iter().filter(|e| e.kind != EngagementKind::Engaged).map(|e| {
                            let time = e.time;
                            view! {
                                <button
                                    class="rp-takeover"
                                    data-kind=e.kind.as_str()
                                    title=format!("{} at {}", e.describe(), clock(time))
                                    style:left=format!("{}%", percent(time, duration))
                                    on:click=move |_| s.seek((time - 3.0).max(0.0))
                                ></button>
                            }
                        });
                        let markers = d.markers();
                        let recorded = markers.iter().map(|&m| {
                            let kind = m.kind;
                            let start = m.start;
                            let title = format!("{} at {}", m.title(&d.log()), clock(start));
                            view! {
                                <button
                                    class="rp-recorded"
                                    data-kind=kind.key()
                                    aria-label=title.clone()
                                    title=title
                                    style:left=format!("{}%", percent(start, duration))
                                    style:width=format!("{}%", percent(m.end - start, duration))
                                    on:click=move |_| {
                                        s.seek(start);
                                        if let Kind::Warning { id, .. } = kind {
                                            s.layers.update(|l| *l = l.with(Layer::Tracks, true));
                                            s.selection.set(Some(u32::from(id)));
                                        }
                                    }
                                ></button>
                            }
                        });
                        let light_spans = d.lights();
                        let lights = light_spans.iter().map(|o| {
                            let start = o.start;
                            view! {
                                <button
                                    title=format!("Traffic lights at {}", clock(start))
                                    class="rp-event"
                                    style:left=format!("{}%", percent(start, duration))
                                    style:width=format!("{}%", percent(o.end - start, duration))
                                    on:click=move |_| s.seek(start)
                                >
                                    <Icon icon=icons::TRAFFIC_LIGHTS size=13 />
                                </button>
                            }
                        });
                        (spans.collect_view(), events.collect_view(), lights.collect_view(), recorded.collect_view())
                    })
                }}
            </div>
        </footer>
    }
}
