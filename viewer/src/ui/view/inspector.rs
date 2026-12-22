//! APE message inspector (ApeInspector.tsx): coverage, a message type, the
//! packet at the playhead with stepping, and its decoded fields.
use leptos::prelude::*;

use super::state::State;
use super::{BuildLink, Icon};
use crate::ui::format::{clock, reading, thousands};
use crate::ui::icons;
use crate::log::details::{Inspection, Value};
use crate::log::model::{Status, FORECAST_STRIDE};
use leptos::task::spawn_local;

fn value(label: &str, data: Value) -> AnyView {
    let list: Vec<f64> = match data {
        Value::Num(n) => return reading(n).into_any(),
        Value::Text(t) => return t.into_any(),
        Value::I16(v) if !v.is_empty() && label == "Trajectory" => {
            return view! {
                <div class="ape-trajectory">
                    <table aria-label="Trajectory samples">
                        <thead>
                            <tr>
                                {["ms", "Fwd cm", "Left cm", "Path cm", "cm/s", "mrad", "cm/s²"].map(|u| view! { <th>{u}</th> })}
                            </tr>
                        </thead>
                        <tbody>
                            {v.chunks_exact(FORECAST_STRIDE)
                                .map(|row| view! { <tr>{[4, 0, 1, 2, 3, 5, 6].map(|j| view! { <td>{if j >= 4 && row[4] < 0 { "—".into() } else { row[j].to_string() }}</td> })}</tr> })
                                .collect_view()}
                        </tbody>
                    </table>
                </div>
            }
            .into_any()
        }
        Value::F32(v) if !v.is_empty() && label.starts_with("Scores ") => {
            let size = v.len() / 7;
            return view! {
                <div class="ape-scores" style:grid-template-columns=format!("repeat({size}, 1fr)")>
                    {v.iter()
                        .map(|&s| {
                            let background = format!("rgba(28,105,222,{})", 0.06 + 0.78 * f64::from(s));
                            let color = if s > 0.55 { "white" } else { "#263b52" };
                            view! {
                                <span title=reading(f64::from(s)) style:background-color=background style:color=color>
                                    {format!("{:.1}%", 100.0 * s)}
                                </span>
                            }
                        })
                        .collect_view()}
                </div>
            }
            .into_any();
        }
        Value::Nums(v) => v,
        Value::I16(v) => v.into_iter().map(f64::from).collect(),
        Value::F32(v) => v.into_iter().map(f64::from).collect(),
        Value::U8(v) => v.into_iter().map(f64::from).collect(),
        Value::U16(v) => v.into_iter().map(f64::from).collect(),
    };
    if list.is_empty() {
        return "None".into_any();
    }
    let head = list.iter().take(24).map(|&n| reading(n)).collect::<Vec<_>>().join(" · ");
    let more = if list.len() > 24 { format!(" … ({} values)", list.len()) } else { String::new() };
    (head + &more).into_any()
}

#[component]
pub fn ApeInspector(s: State, backend: RwSignal<String>) -> impl IntoView {
    let channels = Memo::new(move |_| s.drive.with(|d| d.channels()));
    let id = RwSignal::new(channels.with_untracked(|c| {
        if c.iter().any(|c| c.id == 31) {
            31
        } else {
            c.first().map_or(0, |c| c.id)
        }
    }));
    let channel = move || channels.with(|c| c.iter().find(|c| c.id == id.get()).cloned());
    let total = move || channel().map_or(0, |c| c.packets);
    let index = Memo::new(move |_| {
        let t = s.time.get();
        s.drive.with(|d| d.packet_index(id.get(), t))
    });
    // Time of the packet at the playhead (its location is in the log).
    let entry = Memo::new(move |_| {
        let i = index.get()?;
        s.drive.with(|d| d.packet(id.get(), i)).map(|p| p.time)
    });
    // Details decode from the record re-read from the file.
    let packet = RwSignal::new(None::<Inspection>);
    let all = RwSignal::new(false);
    let fields = RwSignal::new(String::new());
    Effect::new(move |_| {
        let (k, i, expanded) = (id.get(), index.get(), all.get());
        fields.set(String::new());
        let Some((i, loc)) = i.and_then(|i| Some((i, s.drive.with_untracked(|d| d.packet(k, i))?))) else {
            packet.set(None);
            return;
        };
        let file = s.file.get_value();
        spawn_local(async move {
            let record = file.read(loc.offset(), loc.size()).await;
            if id.try_get_untracked() != Some(k) || index.try_get_untracked() != Some(Some(i)) || all.try_get_untracked() != Some(expanded) {
                return;
            }
            let details = record.as_ref().map_err(Clone::clone)
                .and_then(|r| s.drive.with_untracked(|d| d.log().inspect(k, i, r)));
            if expanded {
                fields.set(record.and_then(|r| crate::log::fields::packet_fields(&r)).unwrap_or_else(|e| e));
            }
            packet.set(Some(details.unwrap_or_else(|e| Inspection {
                time: loc.time,
                status: Status::Read,
                sequence: None,
                ticks: None,
                details: vec![("Payload".into(), Value::Text(e))],
            })));
        });
    });
    let seek_packet = move |i: usize| {
        if let Some(p) = s.drive.with_untracked(|d| d.packet(id.get_untracked(), i)) {
            s.seek(p.time);
        }
    };
    let jump = move || {
        if id.get() == 31 {
            s.drive.with(|d| d.first_counter_change())
        } else {
            None
        }
    };
    let unsupported = move || {
        let c = channel()?;
        (c.unsupported > 0).then(|| (c.unsupported, s.drive.with(|d| d.first_unsupported(c.id))))
    };
    view! {
        <aside class="rp-layers rp-ape" aria-label="APE messages">
            <div>
                <b>"APE messages"</b>
                <button on:click=move |_| s.inspect.set(false)>"Layers"</button>
            </div>
            <section class="ape-summary">
                {move || {
                    channels.with(|c| {
                        let count: usize = c.iter().map(|c| c.packets).sum();
                        let missed: usize = c.iter().map(|c| c.unsupported).sum();
                        let blank: usize = c.iter().map(|c| c.empty).sum();
                        view! {
                            <strong>{format!("{} / {}", thousands(count - missed), thousands(count))}</strong>
                            " packets handled"
                            <small>{format!("{} types · {} empty tables · {} unsupported", c.len(), thousands(blank), thousands(missed))}</small>
                        }
                    })
                }}
            </section>
            <DataSources s backend />
            <select
                aria-label="Message type"
                on:change=move |e| {
                    if let Ok(v) = event_target_value(&e).parse() {
                        id.set(v);
                    }
                }
            >
                {move || {
                    channels.with(|c| {
                        c.iter()
                            .map(|c| {
                                let k = c.id;
                                view! { <option value=k.to_string() prop:selected=move || id.get() == k>{format!("{} · {} ({})", c.id, c.name, thousands(c.packets))}</option> }
                            })
                            .collect_view()
                    })
                }}
            </select>
            <div class="ape-step">
                <button
                    aria-label="Previous packet"
                    disabled=move || index.get().is_none_or(|i| i < 1)
                    on:click=move |_| {
                        if let Some(i) = index.get_untracked().filter(|&i| i > 0) {
                            seek_packet(i - 1);
                        }
                    }
                >
                    <Icon icon=icons::CHEVRON_LEFT size=18 />
                </button>
                {move || format!("{} / {}", index.get().map_or(0, |i| i + 1), thousands(total()))}
                <button
                    aria-label="Next packet"
                    disabled=move || { index.get().map_or(0, |i| i + 1) >= total() }
                    on:click=move |_| seek_packet(index.get_untracked().map_or(0, |i| i + 1))
                >
                    <Icon icon=icons::CHEVRON_RIGHT size=18 />
                </button>
                <small>{move || entry.get().map_or("No packet yet".into(), clock)}</small>
            </div>
            {move || {
                packet.get().and_then(|p| {
                    let seq = p.sequence?;
                    Some(view! { <small>{format!("Sequence {seq}{}", p.ticks.map_or(String::new(), |t| format!(" · {t} µs")))}</small> })
                })
            }}
            {move || {
                unsupported().map(|(n, at)| {
                    view! {
                        <button on:click=move |_| {
                            if let Some(t) = at {
                                s.seek(t);
                            }
                        }>{format!("First unsupported packet ({n})")}</button>
                    }
                })
            }}
            {move || jump().map(|t| view! { <button on:click=move |_| s.seek(t)>{format!("First counter change · {}", clock(t))}</button> })}
            <button aria-pressed=move || all.get().to_string() on:click=move |_| all.update(|v| *v = !*v)>
                {move || if all.get() { "Show summary" } else { "All fields" }}
            </button>
            <Show when=move || all.get()>
                <pre class="ape-fields">{move || fields.get()}</pre>
            </Show>
            {move || {
                packet.get().filter(|_| !all.get()).map(|p| {
                    view! {
                        <dl>
                            {p.details
                                .into_iter()
                                .map(|(label, data)| {
                                    let label = label.into_owned();
                                    let v = value(&label, data);
                                    view! {
                                        <div>
                                            <dt>{label}</dt>
                                            <dd>{v}</dd>
                                        </div>
                                    }
                                })
                                .collect_view()}
                        </dl>
                    }
                })
            }}
            <small>
                {move || {
                    if channel().is_some_and(|c| c.empty == c.packets) {
                        "Only empty tables in this stream."
                    } else if all.get() {
                        "Numbers identify field slots. Unconfirmed meanings stay numeric."
                    } else {
                        "Summary of the latest packet."
                    }
                }}
            </small>
        </aside>
    }
}

#[component]
fn DataSources(s: State, backend: RwSignal<String>) -> impl IntoView {
    let age = move || {
        let t = s.time.get();
        s.drive.with(|d| {
            let log = d.log();
            let age = |at: Option<f64>| match at {
                None => "none".to_string(),
                Some(at) if t - at < 0.5 => "current".into(),
                Some(at) => format!("{:.1}s old", t - at),
            };
            let points = &log.points.packets;
            let raster = &log.raster;
            let lanes = &log.lanes.packets;
            format!("Raster {} · BEV lines {} · lanes {} · forecast {}",
                age(raster.index_at(t).map(|i| raster.time(i))),
                age(points.index_at(t).map(|i| points.time(i))),
                age(lanes.index_at(t).map(|i| lanes.time(i))),
                age(log.forecasts.index_at(t).map(|i| log.forecasts.time(i))))
        })
    };
    let gaps = move || s.drive.with(|d| {
        let log = d.log();
        let seq = &log.sequence;
        format!("{} missing sequence IDs · {} discontinuities · {} without counter",
            seq.missing, seq.discontinuities, seq.absent)
    });
    let first_gap = Memo::new(move |_| s.drive.with(|d| {
        let log = d.log();
        let mut end = 0.0;
        for (t, _) in log.raster.iter() {
            if t - end > 1.0 { return Some(end + 0.5); }
            end = t;
        }
        (log.duration - end > 1.0 && end > 0.0).then_some(end + 0.5)
    }));
    view! {
        <details class="ape-sources">
            <summary>"Data sources"</summary>
            <small>{gaps}</small>
            <small>{age}</small>
            {move || first_gap.get().map(|at| view! {
                <button on:click=move |_| s.seek(at)>{format!("First raster gap · {}", clock(at))}</button>
            })}
            <small>{move || backend.get()}" · Build " <BuildLink /></small>
        </details>
    }
}
