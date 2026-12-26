//! Website packet explorer. The timeline, plots and scene share the replay clock.
mod plots;
use plots::{Plots, Timeline};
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
    let query = RwSignal::new(String::new());
    let visible = Memo::new(move |_| {
        let q = query.get();
        channels.with(|c| c.iter().filter(|c| c.name.to_lowercase().contains(&q) || c.id.to_string().contains(&q)).cloned().collect::<Vec<_>>())
    });
    let compact = RwSignal::new(false);
    let status = RwSignal::new(None::<Status>);
    let matches = Memo::new(move |_| {
        let filter = status.get()?;
        s.drive.with(|d| {
            let log = d.log();
            Some(log.channel(id.get())?.packets.iter().enumerate()
                .filter_map(|(i, p)| (p.status() == filter).then_some(i)).collect::<Vec<_>>())
        })
    });
    let total = move || matches.with(|m| m.as_ref().map_or_else(|| channel().map_or(0, |c| c.packets), Vec::len));
    // Multiple packets may arrive on the same clock tick. Retain an exact
    // step until the clock, filter or message type changes.
    let stepped = RwSignal::new(None);
    let index = Memo::new(move |_| {
        let t = s.time.get();
        if let Some((k, filter, at, i)) = stepped.get() {
            if (k, filter, at) == (id.get(), status.get(), t) {
                return Some(i);
            }
        }
        let i = s.drive.with(|d| d.packet_index(id.get(), t))?;
        matches.with(|m| match m {
            None => Some(i),
            Some(v) => v.partition_point(|&n| n <= i).checked_sub(1),
        })
    });
    let source_index = move |i| matches.with(|m| match m {
        Some(v) => v.get(i).copied(),
        None => Some(i),
    });
    let selected = Memo::new(move |_| source_index(index.get()?));
    // Time of the packet at the playhead (its location is in the log).
    let entry = Memo::new(move |_| {
        let i = selected.get()?;
        s.drive.with(|d| d.packet(id.get(), i)).map(|p| p.time)
    });
    // Details decode from the record re-read from the file.
    let packet = RwSignal::new(None::<Inspection>);
    let all = RwSignal::new(false);
    let fields = RwSignal::new(String::new());
    let find = RwSignal::new(String::new());
    Effect::new(move |_| {
        let (k, i, expanded) = (id.get(), selected.get(), all.get());
        fields.set(String::new());
        let Some((i, loc)) = i.and_then(|i| Some((i, s.drive.with_untracked(|d| d.packet(k, i))?))) else {
            packet.set(None);
            return;
        };
        packet.set(None);
        if compact.get() { return; }
        let file = s.file.get_value();
        spawn_local(async move {
            let record = file.read(loc.offset(), loc.size()).await;
            if id.try_get_untracked() != Some(k) || selected.try_get_untracked() != Some(Some(i)) || all.try_get_untracked() != Some(expanded) {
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
        if let Some(p) = source_index(i).and_then(|n| s.drive.with_untracked(|d| d.packet(id.get_untracked(), n))) {
            stepped.set(Some((id.get_untracked(), status.get_untracked(), p.time, i)));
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
        <aside class="rp-layers rp-ape" class:ape-compact=move || compact.get() class:ape-no-results=move || visible.with(Vec::is_empty) aria-label="APE messages">
            <div>
                <b>"APE messages"</b>
                <button on:click=move |_| s.inspect.set(false)>"Layers"</button>
            </div>
            <section class="ape-summary">
                {move || {
                    channels.with(|c| {
                        let map = c.iter().find(|c| c.id == crate::log::ape::MAP_REPLY);
                        let other = map.map(|c| format!("Recorder · {} map replies · {} unsupported", thousands(c.packets), c.unsupported));
                        let ape = c.iter().filter(|c| c.id != crate::log::ape::MAP_REPLY);
                        let count: usize = ape.clone().map(|c| c.packets).sum();
                        let missed: usize = ape.clone().map(|c| c.unsupported).sum();
                        let blank: usize = ape.clone().map(|c| c.empty).sum();
                        view! {
                            <strong>{format!("{} / {}", thousands(count - missed), thousands(count))}</strong>
                            " APE packets handled"
                            <small>{format!("{} types · {} empty tables · {} unsupported", ape.count(), thousands(blank), thousands(missed))}</small>
                            {other.map(|text| view! { <small>{text}</small> })}
                        }
                    })
                }}
            </section>
            <DataSources s backend />
            <input type="search" class="ape-search" aria-label="Filter message types" placeholder="Find type by name or ID"
                on:input=move |e| {
                    let q = event_target_value(&e).to_lowercase();
                    query.set(q);
                    visible.with_untracked(|c| {
                        if !c.iter().any(|c| c.id == id.get_untracked()) {
                            if let Some(first) = c.first() { id.set(first.id); }
                        }
                    });
                } />
            <small class="ape-none">"No matching message types"</small>
            <select
                aria-label="Message type"
                on:change=move |e| {
                    if let Ok(v) = event_target_value(&e).parse() {
                        id.set(v);
                    }
                }
            >
                {move || {
                    visible.with(|c| {
                        c.iter()
                            .map(|c| {
                                let k = c.id;
                                view! { <option value=k.to_string() prop:selected=move || id.get() == k>{format!("{} · {} ({})", c.id, c.name, thousands(c.packets))}</option> }
                            })
                            .collect_view()
                    })
                }}
            </select>
            <Timeline s id status />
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
            <Plots s id compact />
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
                <input type="search" class="ape-search" aria-label="Filter decoded fields" placeholder="Find field, path or value"
                    prop:value=move || find.get() on:input=move |e| find.set(event_target_value(&e)) />
                <pre class="ape-fields">{move || fields.with(|text| filter_fields(text, &find.get()))}</pre>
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

// Keep each matching value with its slot, including multiline vectors.
fn filter_fields(text: &str, query: &str) -> String {
    let needle = query.trim().to_lowercase();
    if needle.is_empty() { return text.into(); }
    let mut out = String::new();
    let mut heading = "";
    let mut include = false;
    for line in text.lines() {
        if !line.starts_with(' ') {
            heading = line;
            include = line.to_lowercase().contains(&needle);
        }
        if include || line.to_lowercase().contains(&needle) {
            if !include && !heading.is_empty() {
                out.push_str(heading);
                out.push('\n');
                heading = "";
            }
            out.push_str(line);
            out.push('\n');
        }
    }
    if out.is_empty() { "No matching fields".into() } else { out }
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
