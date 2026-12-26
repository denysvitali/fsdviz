//! One on-demand pass per plot. Keep only times and values, never the blocks.
use super::State;
use crate::ui::format::{clock, reading, thousands};
use crate::log::Status;
use leptos::{prelude::*, task::spawn_local};
use crate::log::fields::plot::{fields, Field};
use std::{fmt::Write, sync::Arc};

type Points = Vec<(f64, Option<f64>)>;

#[derive(Clone)]
struct Series {
    key: usize,
    title: String,
    points: Arc<Points>,
}

#[component]
pub fn Plots(s: State, id: RwSignal<u8>, compact: RwSignal<bool>) -> impl IntoView {
    let series = RwSignal::new(Vec::<Series>::new());
    let generation = RwSignal::new(0usize);
    let progress = RwSignal::new(None::<usize>);
    let message = RwSignal::new(String::new());
    let cancel = move || {
        generation.update(|g| *g += 1);
        progress.set(None);
    };
    let start = move |(field, indices): (Field, Vec<usize>)| {
        cancel();
        let key = generation.get_untracked();
        let channel = id.get_untracked();
        let file = s.file.get_value();
        let count = s.drive.with_untracked(|d| d.log().channel(channel).map_or(0, |c| c.packets.len()));
        message.set(String::new());
        progress.set(Some(0));
        spawn_local(async move {
            let mut title = field.title.clone();
            for i in &indices { title = title.replacen("[]", &format!("[{i}]"), 1); }
            let kind = crate::log::ape::message_name(channel).unwrap_or("Unknown");
            let title = format!("{kind} · {title}");
            if series.with_untracked(|plots| plots.iter().any(|p| p.title == title)) {
                progress.set(None);
                message.set("Already plotted".into());
                return;
            }
            let mut points = Vec::with_capacity(count);
            let mut scratch = vec![];
            let active = || generation.try_get_untracked() == Some(key);
            while points.len() < count && active() {
                let first = points.len();
                let Some(p) = s.drive.with_untracked(|d| d.packet(channel, first)) else { break };
                let result = file.read_block(p.offset()).await;
                if !active() { return; }
                let Ok((block, data)) = result else {
                    message.set("Could not read recording block".into());
                    progress.set(None);
                    return;
                };
                s.drive.with_untracked(|d| {
                    let log = d.log();
                    let Some(c) = log.channel(channel) else { return };
                    for i in first..count {
                        let Some(p) = c.packets.get(i) else { break };
                        let Ok(record) = block.record(&data, p.offset(), p.size()) else { break };
                        points.push((p.time, field.sample(record, &indices, &mut scratch)));
                    }
                });
                if points.len() == first { break; }
                progress.set(Some(points.len() * 100 / count));
            }
            if !active() { return; }
            progress.set(None);
            if points.len() != count {
                message.set("Incomplete recording".into());
            } else if points.iter().all(|p| p.1.is_none()) {
                message.set(format!("No values for {title}"));
            } else {
                series.update(|plots| plots.push(Series {key, title, points: Arc::new(points)}));
            }
        });
    };
    view! {
        <section class="ape-plots">
            <section class="ape-controls">
                {move || {
                    let channel = id.get();
                    view! { <Picker channel start=Callback::new(start) /> }
                }}
                {move || progress.get().map(|n| view! {
                    <button on:click=move |_| cancel()>{format!("Reading {n}% · Cancel")}</button>
                })}
                <small role="status">{move || message.get()}</small>
            </section>
            <For each=move || series.get() key=|v| v.key children=move |v| {
                let key = v.key;
                let remove = move |_| {
                    series.update(|v| v.retain(|p| p.key != key));
                    if series.with_untracked(Vec::is_empty) { compact.set(false); }
                };
                view! {
                    <section class="ape-series">
                        <div class="ape-caption"><strong>{v.title}</strong><button aria-label="Remove plot" on:click=remove>"×"</button></div>
                        <Chart s points=v.points />
                    </section>
                }
            } />
            {move || (!series.with(Vec::is_empty)).then(|| view! {
                <button on:click=move |_| compact.update(|v| *v = !*v)>
                    {move || if compact.get() { "Expand inspector" } else { "Plots only" }}
                </button>
            })}
        </section>
    }
}

#[component]
fn Picker(channel: u8, start: Callback<(Field, Vec<usize>)>) -> impl IntoView {
    let choices = fields(channel);
    let options = choices.iter().enumerate().map(|(i,f)| view! {
        <option value=i.to_string()>{f.title.clone()}</option>
    }).collect_view();
    let choices = StoredValue::new(choices);
    let selected = RwSignal::new(0usize);
    let indices = RwSignal::new(Vec::<usize>::new());
    let current = move || choices.with_value(|v| v[selected.get()].clone());
    view! {
        <div class="ape-picker">
            <select aria-label="Plot field" on:change=move |e| {
                if let Ok(i) = event_target_value(&e).parse() {
                    selected.set(i);
                    indices.set(vec![0; current().indices]);
                }
            }>{options}</select>
            <button on:click=move |_| start.run((current(), indices.get_untracked()))>"+ Plot"</button>
        </div>
        {move || (0..current().indices).map(|i| view! {
            <label>{format!("Index {} ", i+1)}<input type="number" min="0" value="0" on:input=move |e| {
                let n = event_target_value(&e).parse().unwrap_or(0);
                indices.update(|v| v[i] = n);
            } /></label>
        }).collect_view()}
    }
}

// Min/max per pixel column preserves short spikes. Break the trace at missing values.
fn trace(points: &Points, duration: f64) -> (String, String) {
    let mut min = f64::INFINITY;
    let mut max = f64::NEG_INFINITY;
    let mut count = 0;
    for v in points.iter().filter_map(|p| p.1) {
        min = min.min(v);
        max = max.max(v);
        count += 1;
    }
    let mut path = String::new();
    let mut pen = 'M';
    let mut rest = points.as_slice();
    while let Some(&(time, _)) = rest.first() {
        let x = (time / duration * 320.).floor();
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        let mut gap = false;
        while let Some(&(t, v)) = rest.first() {
            if (t / duration * 320.).floor() != x { break; }
            if let Some(v) = v { lo = lo.min(v); hi = hi.max(v); } else { gap = true; }
            rest = &rest[1..];
        }
        if gap { pen = 'M'; }
        if lo <= hi {
            let y = |v| if min == max { 30. } else { 56. - (v - min) / (max - min) * 52. };
            let _ = write!(path, "{pen}{x} {:.1}V{:.1}", y(lo), y(hi));
            if !gap { pen = 'L'; }
        }
    }
    (path, format!("{} … {} · {} samples", reading(min), reading(max), thousands(count)))
}

#[component]
fn Chart(s: State, points: Arc<Points>) -> impl IntoView {
    let points = StoredValue::new(points);
    let bounds = RwSignal::new([String::new(), String::new()]);
    let filtered = Memo::new(move |_| {
        let [lo, hi] = bounds.get().map(|v| v.parse::<f64>().ok());
        points.with_value(|points| points.iter().filter_map(|&(t,v)| {
            v.filter(|&x| lo.is_none_or(|l| x >= l) && hi.is_none_or(|h| x <= h)).map(|_| t)
        }).collect::<Vec<_>>())
    });
    let current = move || {
        let t = s.time.get();
        points.with_value(|v| v.partition_point(|p| p.0 <= t).checked_sub(1).and_then(|i| v[i].1))
    };
    let jump = move |next| {
        let t = s.time.get();
        filtered.with(|v| {
            let i = if next { v.partition_point(|x| *x <= t) } else { v.partition_point(|x| *x < t).checked_sub(1)? };
            v.get(i).copied()
        })
    };
    let (path, range) = points.with_value(|v| trace(v, s.duration().max(0.001)));
    view! {
        <div class="ape-caption"><small>{range}</small><b>{move || current().map_or("—".into(), reading)}</b></div>
        <Scrubber s path />
        <section class="ape-controls ape-bounds">
            {["Min", "Max"].into_iter().enumerate().map(|(i,title)| view! {
                <input type="number" aria-label=title placeholder=title on:input=move |e| bounds.update(|v| v[i] = event_target_value(&e)) />
            }).collect_view()}
            <button aria-label="Previous match" disabled=move || jump(false).is_none() on:click=move |_| { if let Some(t) = jump(false) { s.seek(t); } }>"‹"</button>
            <small>{move || thousands(filtered.with(Vec::len))}</small>
            <button aria-label="Next match" disabled=move || jump(true).is_none() on:click=move |_| { if let Some(t) = jump(true) { s.seek(t); } }>"›"</button>
        </section>
    }
}

#[component]
fn Scrubber(s: State, path: String) -> impl IntoView {
    view! {
        <section class="ape-chart">
            <svg viewBox="0 0 320 60" preserveAspectRatio="none" aria-hidden="true">
                <path d=path fill="none" stroke="currentColor" stroke-width="1.6" stroke-linecap="round" />
            </svg>
            <i style:left=move || format!("{}%", 100. * s.time.get() / s.duration().max(0.001))></i>
            <input type="range" aria-label="Seek recording" min="0" max=move || s.duration() step="any" prop:value=move || s.time.get().to_string()
                on:input=move |e| { if let Ok(t) = event_target_value(&e).parse() { s.seek(t); } } />
        </section>
    }
}

#[component]
pub fn Timeline(s: State, id: RwSignal<u8>, status: RwSignal<Option<Status>>) -> impl IntoView {
    view! {
        <section class="ape-timeline">
            <div class="ape-caption">
                <select aria-label="Packet status" on:change=move |e| status.set(match event_target_value(&e).as_str() {
                    "Read" => Some(Status::Read), "Empty" => Some(Status::Empty), "Unsupported" => Some(Status::Unsupported), _ => None,
                })>
                    <option>"All packets"</option><option>"Read"</option><option>"Empty"</option><option>"Unsupported"</option>
                </select>
                <small>{move || clock(s.time.get())}" / "{move || clock(s.duration())}</small>
            </div>
            {move || {
                let mut bins = [0usize; 160];
                let filter = status.get();
                let duration = s.duration().max(0.001);
                s.drive.with(|d| {
                    if let Some(c) = d.log().channel(id.get()) {
                        for p in c.packets.iter().filter(|p| filter.is_none_or(|st| p.status() == st)) {
                            bins[((p.time / duration * 160.) as usize).min(159)] += 1;
                        }
                    }
                });
                let peak = *bins.iter().max().unwrap();
                let mut path = String::new();
                for (i, &n) in bins.iter().enumerate().filter(|(_, n)| **n != 0) {
                    let _ = write!(path, "M{} 60V{}", 2*i+1, 56 - n * 54 / peak);
                }
                view! { <Scrubber s path /> }
            }}
        </section>
    }
}
