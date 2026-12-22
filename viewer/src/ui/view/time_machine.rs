//! Time Machine aligns TeslaCam MP4s or dashboard USB events with the replay.
use leptos::ev;
use leptos::prelude::*;
use wasm_bindgen::{JsCast, JsValue};

use super::state::State;
use crate::ui::alignment::{cameras, local_minutes, minute_at, Angle, ClipName, Minute, MAX_FILES};

#[derive(Clone)]
enum Media {
    File(web_sys::File),
    Url(String),
}

type Minutes = Vec<Minute<Media>>;

fn usb_hook() -> Option<js_sys::Function> {
    js_sys::Reflect::get(&js_sys::global(), &"__FSDVIZ_USB__".into()).ok()?.dyn_into().ok()
}

fn field(item: &JsValue, key: &str) -> JsValue {
    js_sys::Reflect::get(item, &key.into()).unwrap_or(JsValue::UNDEFINED)
}

async fn usb(query: &str, start_ms: f64) -> Result<js_sys::Array, String> {
    use super::load::js;
    let hook = usb_hook().ok_or("USB is available in the dashboard")?;
    let task = hook.call2(&JsValue::NULL, &query.into(), &start_ms.into()).map_err(js)?;
    let value = wasm_bindgen_futures::JsFuture::from(js_sys::Promise::resolve(&task)).await.map_err(js)?;
    value.dyn_into().map_err(js)
}

fn from_usb(items: js_sys::Array) -> Minutes {
    items.iter().filter_map(|item| {
        let at = field(&item, "at").as_f64()?;
        let angles = field(&item, "angles").dyn_into::<js_sys::Array>().ok()?.iter().filter_map(|a| {
            Some(Angle {
                camera: field(&a, "camera").as_string()?,
                media: Media::Url(field(&a, "media").as_string()?),
            })
        }).collect();
        Some(Minute { at, angles })
    }).collect()
}

fn local_ms(c: &ClipName) -> Option<f64> {
    let d = js_sys::Date::new_with_year_month_day_hr_min_sec(
        c.year,
        c.month as i32 - 1,
        c.day as i32,
        c.hour as i32,
        c.minute as i32,
        c.second as i32,
    );
    Some(d.get_time()).filter(|t| t.is_finite())
}

fn local_string(ms: f64) -> String {
    js_sys::Date::new(&ms.into())
        .to_locale_string("default", &JsValue::UNDEFINED)
        .into()
}

/// One camera's video, seeking to `time` (seconds into its minute).
#[component]
fn Camera(
    angle: Angle<Media>,
    time: Signal<f64>,
    playing: Signal<bool>,
    #[prop(into)] rate: Signal<f64>,
) -> impl IntoView {
    let video = NodeRef::<leptos::html::Video>::new();
    let duration = RwSignal::new(None::<f64>);
    let error = RwSignal::new(false);
    let url = match angle.media {
        Media::Url(url) => url,
        Media::File(file) => {
            let url = web_sys::Url::create_object_url_with_blob(&file).unwrap_or_default();
            let revoke = url.clone();
            on_cleanup(move || drop(web_sys::Url::revoke_object_url(&revoke)));
            url
        }
    };
    let gap = move || duration.get().is_some_and(|d| time.get() >= d);
    Effect::new(move |_| {
        let Some(v) = video.get() else { return };
        let (t, playing, rate) = (time.get(), playing.get(), rate.get());
        if duration.get().is_none() || error.get() {
            return;
        }
        let gap = gap();
        if gap || !playing {
            let _ = v.pause();
        }
        if gap {
            return;
        }
        if (!playing || !v.seeking())
            && (v.current_time() - t).abs() > if playing { 0.2 } else { 0.01 }
        {
            v.set_current_time(t);
        }
        if playing {
            if v.playback_rate() != rate {
                v.set_playback_rate(rate);
            }
            if v.paused() && !v.ended() {
                if let Ok(p) = v.play() {
                    leptos::task::spawn_local(async move {
                        if let Err(e) = wasm_bindgen_futures::JsFuture::from(p).await {
                            let name = js_sys::Reflect::get(&e, &"name".into())
                                .ok()
                                .and_then(|n| n.as_string());
                            if name.as_deref() != Some("AbortError") {
                                let _ = error.try_set(true);
                            }
                        }
                    });
                }
            }
        }
    });
    let camera = angle.camera.clone();
    view! {
        <div class="tm-camera">
            <video
                muted
                playsinline
                node_ref=video
                src=url
                aria-label=angle.camera
                hidden=move || gap() || error.get()
                on:loadedmetadata=move |e: ev::Event| {
                    if let Some(v) = e.target().and_then(|t| t.dyn_into::<web_sys::HtmlVideoElement>().ok()) {
                        duration.set(Some(v.duration()));
                    }
                }
                on:error=move |_| error.set(true)
            ></video>
            <b>{camera.replace('_', " ")}</b>
            {move || {
                if error.get() {
                    Some("Video unavailable")
                } else if gap() {
                    Some("Clip ended")
                } else if duration.get().is_none() {
                    Some("Loading…")
                } else {
                    None
                }
            }}
        </div>
    }
}

#[component]
pub fn TimeMachine(s: State) -> impl IntoView {
    let input = NodeRef::<leptos::html::Input>::new();
    let minutes = RwSignal::<Minutes, _>::new_local(Vec::new());
    let offset_text = RwSignal::new(String::from("0"));
    let offset = move || {
        offset_text
            .with(|t| t.parse::<f64>().unwrap_or(0.0))
            .clamp(-86400.0, 86400.0)
    };
    let view = RwSignal::new(String::from("grid"));
    let message = RwSignal::new(String::new());
    let start_ms = move || s.drive.with(|d| d.start_ms());
    let playing = Signal::derive(move || s.playing.get() && !s.buffering() && !s.clean.get());
    let t = move || s.time.get() + offset();
    let segment_at = Memo::new(move |_| {
        let t = t();
        minutes.with(|m| minute_at(m, t).map(|m| m.at))
    });
    let first = move || {
        let (off, duration, v) = (offset(), s.duration(), view.get());
        minutes.with(|ms| {
            ms.iter()
                .find(|m| {
                    m.at - off < duration
                        && m.at - off > -60.0
                        && (v == "grid" || m.angles.iter().any(|a| a.camera == v))
                })
                .map(|m| m.at)
        })
    };
    let events = RwSignal::new(Vec::<(String, String)>::new());
    let request = StoredValue::new(0u64);
    let open_usb = move |query: String| {
        request.update_value(|id| *id += 1);
        let id = request.get_value();
        let start = s.drive.with_untracked(|d| d.start_ms());
        if query.is_empty() {
            events.set(Vec::new());
        }
        minutes.set(Vec::new());
        message.set("Reading USB…".into());
        view.set("grid".into());
        offset_text.set("0".into());
        leptos::task::spawn_local(async move {
            let result = usb(&query, start).await;
            if request.try_get_value() != Some(id) {
                return;
            }
            message.set(String::new());
            match result {
                Err(e) => message.set(e),
                Ok(items) if query.is_empty() => events.set(items.iter().filter_map(|v| {
                    Some((field(&v, "query").as_string()?, field(&v, "label").as_string()?))
                }).collect()),
                Ok(items) => {
                    let found = from_usb(items);
                    if found.is_empty() {
                        message.set("No timed clips in this event.".into());
                    }
                    minutes.set(found);
                }
            }
        });
    };
    let open = move |files: web_sys::FileList| {
        request.update_value(|id| *id += 1);
        events.set(Vec::new());
        let list = (0..files.length().min(MAX_FILES as u32 + 1))
            .filter_map(|i| files.get(i))
            .map(|f| (f.name(), Media::File(f)));
        view.set("grid".into());
        offset_text.set("0".into());
        message.set(String::new());
        match local_minutes(list, start_ms(), local_ms) {
            Ok(m) => minutes.set(m),
            Err(e) => {
                minutes.set(Vec::new());
                message.set(e.into());
            }
        }
    };
    let resize = move |v: f64| s.split.set(v.clamp(25.0, 75.0).round());

    view! {
        <button
            class="tm-grip"
            aria-label="Resize camera panel"
            title="Drag or use arrow keys to resize"
            on:pointerdown=move |e: ev::PointerEvent| {
                if let Some(el) = e.current_target().and_then(|t| t.dyn_into::<web_sys::Element>().ok()) {
                    let _ = el.set_pointer_capture(e.pointer_id());
                }
            }
            on:pointermove=move |e: ev::PointerEvent| {
                let Some(el) = e.current_target().and_then(|t| t.dyn_into::<web_sys::Element>().ok()) else { return };
                if !el.has_pointer_capture(e.pointer_id()) {
                    return;
                }
                let Some(the_box) = el.parent_element() else { return };
                let r = the_box.get_bounding_client_rect();
                let column = window()
                    .get_computed_style(&the_box)
                    .ok()
                    .flatten()
                    .and_then(|st| st.get_property_value("flex-direction").ok())
                    .is_some_and(|d| d == "column");
                let f = if column {
                    (r.bottom() - f64::from(e.client_y())) / r.height()
                } else {
                    (r.right() - f64::from(e.client_x())) / r.width()
                };
                resize(f * 100.0);
            }
            on:keydown=move |e: ev::KeyboardEvent| {
                let key = e.key();
                if !["ArrowRight", "ArrowLeft", "ArrowUp", "ArrowDown"].contains(&key.as_str()) {
                    return;
                }
                e.prevent_default();
                let grow = key == "ArrowLeft" || key == "ArrowUp";
                resize(s.split.get_untracked() + if grow { 5.0 } else { -5.0 });
            }
            on:dblclick=move |_| resize(50.0)
        ></button>
        <aside class="tm" aria-label="Time Machine" style:flex-basis=move || format!("{}%", s.split.get())>
            <div class="tm-bar">
                <input
                    hidden
                    type="file"
                    multiple
                    accept=".mp4"
                    node_ref=input
                    on:change=move |_| {
                        let Some(el) = input.get() else { return };
                        if let Some(files) = el.files().filter(|f| f.length() > 0) {
                            open(files);
                        }
                        el.set_value("");
                    }
                />
                <button on:click=move |_| {
                    if let Some(i) = input.get() {
                        i.click();
                    }
                }>"Local MP4s"</button>
                {usb_hook().is_some().then(|| view! {
                    <button on:click=move |_| open_usb(String::new())>"Car USB"</button>
                    <Show when=move || !events.with(Vec::is_empty)>
                        <select aria-label="USB recording" on:change=move |e| open_usb(event_target_value(&e))>
                            <option value="">"Choose USB event"</option>
                            {move || events.get().into_iter().map(|(query, label)| view! {
                                <option value=query>{label}</option>
                            }).collect_view()}
                        </select>
                    </Show>
                })}
            </div>
            <Show when=move || minutes.with(|m| !m.is_empty())>
                <div class="tm-bar">
                    <select aria-label="Camera view" on:change=move |e| view.set(event_target_value(&e))>
                        <option value="grid" prop:selected=move || view.get() == "grid">"Grid"</option>
                        {move || {
                            minutes
                                .with(|m| cameras(m))
                                .into_iter()
                                .map(|c| {
                                    let label = c.replace('_', " ");
                                    let key = c.clone();
                                    view! { <option value=c prop:selected=move || view.get() == key>{label}</option> }
                                })
                                .collect_view()
                        }}
                    </select>
                    <label>
                        "Offset (s)"
                        <input
                            type="number"
                            step="0.1"
                            min="-86400"
                            max="86400"
                            prop:value=move || offset_text.get()
                            on:input=move |e| offset_text.set(event_target_value(&e))
                            on:blur=move |_| offset_text.set(offset().to_string())
                        />
                    </label>
                    {move || {
                        first().map(|at| view! { <button on:click=move |_| s.seek(at - offset())>"First overlap"</button> })
                    }}
                </div>
            </Show>
            <Show when=move || !message.with(String::is_empty)>
                <div role="status">{move || message.get()}</div>
            </Show>
            <div
                class="tm-grid"
                data-multi=move || {
                    let (at, v) = (segment_at.get(), view.get());
                    let n = minutes.with(|ms| ms.iter().find(|m| Some(m.at) == at).map_or(0, |m| m.angles.iter().filter(|a| v == "grid" || a.camera == v).take(8).count()));
                    if n > 1 { "true" } else { "false" }
                }
            >
                <Show when=move || minutes.with(Vec::is_empty) && message.with(String::is_empty)>
                    <p>"Choose TeslaCam recordings to compare with this drive. Local filenames use your browser’s time zone."</p>
                </Show>
                {move || {
                    let (at, v) = (segment_at.get(), view.get());
                    let angles: Vec<_> = minutes.with(|ms| {
                        ms.iter()
                            .find(|m| Some(m.at) == at)
                            .map(|m| m.angles.iter().filter(|a| v == "grid" || a.camera == v).take(8).cloned().collect())
                            .unwrap_or_default()
                    });
                    match at {
                        Some(at) if !angles.is_empty() => {
                            let time = Signal::derive(move || t() - at);
                            angles
                                .into_iter()
                                .map(|a| view! { <Camera angle=a time playing rate=s.rate /> })
                                .collect_view()
                                .into_any()
                        }
                        _ => {
                            let first = minutes.with(|ms| ms.first().map(|m| m.at));
                            first
                                .map(|first| {
                                    let text = move || {
                                        let start = start_ms();
                                        format!(
                                            "No footage here · replay {} · first clip {}",
                                            local_string(start + s.time.get() * 1000.0),
                                            local_string(start + first * 1000.0),
                                        )
                                    };
                                    view! { <p>{text}</p> }
                                })
                                .into_any()
                        }
                    }
                }}
            </div>
        </aside>
    }
}
