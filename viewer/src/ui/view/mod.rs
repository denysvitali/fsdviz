//! Leptos components. Markup, class names, aria labels and titles are
//! what src/replay.css and scripts/replay-frames.mjs select by.
mod cache;
mod camera_picker;
mod footer;
mod forecast_panel;
mod google_imagery;
mod imagery_nudge;
mod inspector;
mod instruments;
mod layers_panel;
mod load;
mod openings_panel;
mod player;
mod clip;
pub(super) mod overlay;
mod readout;
mod remote;
mod route_map;
mod live;
mod state;
mod time_machine;
mod track_panel;

use std::rc::Rc;

use leptos::prelude::*;
use leptos::task::spawn_local;
use wasm_bindgen::JsValue;

use super::format::BuildInfo;
use super::icons::{self, Icon as IconData};
use super::model::Drive;
use crate::render::frame::RecordFile;
use crate::render::now_ms;
pub use remote::{Api, Remote};

/// The drive the player reads (single-threaded: wasm32).
pub type Shared = Rc<Drive>;

/// The drive on show, and how many the page opened.
#[derive(Clone, Copy)]
struct Shown {
    drive: RwSignal<Option<Shared>, LocalStorage>,
    opened: RwSignal<u32>,
}

impl Shown {
    /// Puts `d` on show, or tells the player that it grew.
    fn show(self, d: &Shared) {
        if self.drive.with_untracked(Option::is_none) {
            self.opened.update(|o| *o += 1);
            self.drive.set(Some(d.clone()));
        } else {
            self.drive.update(|_| ());
        }
    }
}

/// `aria-pressed`/`aria-expanded` value: React writes "false", Leptos would
/// drop a `false` attribute.
pub fn aria(b: bool) -> &'static str {
    if b {
        "true"
    } else {
        "false"
    }
}

/// A Tabler icon with the classes and attributes @tabler/icons-react renders.
#[component]
pub fn Icon(
    icon: IconData,
    #[prop(default = 24)] size: u32,
    #[prop(optional)] stroke: Option<f64>,
    #[prop(optional)] color: Option<&'static str>,
) -> impl IntoView {
    let color = color.unwrap_or("currentColor");
    let (fill, line, width) = if icon.filled {
        (color, "none", None)
    } else {
        ("none", color, Some(stroke.unwrap_or(2.0).to_string()))
    };
    let round = (!icon.filled).then_some("round");
    view! {
        <svg
            xmlns="http://www.w3.org/2000/svg"
            width=size
            height=size
            viewBox="0 0 24 24"
            fill=fill
            stroke=line
            stroke-width=width
            stroke-linecap=round
            stroke-linejoin=round
            class=format!("tabler-icon tabler-icon-{}", icon.name)
            inner_html=icon.body
        ></svg>
    }
}

/// The UI build the entry script exposes as `globalThis.__FSDVIZ_UI_BUILD__`
/// (scripts/viewer-entry.ts, from src/buildInfo.ts).
fn build_info() -> BuildInfo {
    let info = js_sys::Reflect::get(&js_sys::global(), &"__FSDVIZ_UI_BUILD__".into())
        .unwrap_or(JsValue::UNDEFINED);
    let text = |k: &str| {
        js_sys::Reflect::get(&info, &k.into())
            .ok()
            .and_then(|v| v.as_string())
            .unwrap_or_default()
    };
    if info.is_undefined() || info.is_null() {
        return BuildInfo::default();
    }
    BuildInfo {
        sha: text("sha"),
        run: text("run"),
        workflow: text("workflow"),
        repo: text("repo"),
        dirty: js_sys::Reflect::get(&info, &"dirty".into())
            .ok()
            .and_then(|v| v.as_bool())
            .unwrap_or(false),
    }
}

/// "#57 · 1a2b3c4", linked to the commit on clean builds (BuildLink.tsx).
#[component]
pub fn BuildLink(#[prop(optional)] class: Option<&'static str>) -> impl IntoView {
    let b = build_info();
    let (label, title) = (b.label(), b.title());
    match b.url() {
        Some(url) => view! { <a class=class href=url target="_blank" rel="noreferrer" title=title>{label}</a> }.into_any(),
        None => view! { <span class=class title=title>{label}</span> }.into_any(),
    }
}

/// What to open: a dropped or picked file, or a remote recording.
enum Source {
    File(web_sys::File),
    Remote(Remote),
}

/// The replay page (Replay.tsx `Replay`): header, drop target, and the
/// player once a drive is loaded. `remote` opens on mount (the dashboard's
/// `?fsd-replay=<name>[&follow]`); `api` reaches the car's API for it.
#[component]
pub fn App(#[prop(default = None)] remote: Option<Remote>, #[prop(default = Api::default())] api: Api, #[prop(default = None)] example: Option<String>) -> impl IntoView {
    let example = StoredValue::new(example);
    let drive = RwSignal::<Option<Shared>, LocalStorage>::new_local(None);
    let file = StoredValue::new_local(RecordFile::none());
    let name = RwSignal::new(String::new());
    let status = RwSignal::new(String::new());
    let busy = RwSignal::new(false);
    let following = RwSignal::new(false);
    // Bumped per opened file (the TypeScript `key={name}`).
    let opened = RwSignal::new(0u32);
    let shown = Shown { drive, opened };
    // Bumped per load; Stop sets `stopped`. A load runs while current.
    let load = StoredValue::new(0u32);
    let stopped = StoredValue::new(false);
    let heartbeat = StoredValue::new(0.0f64);
    let active_drive = StoredValue::new_local(None::<Shared>);
    if let Ok(timer) = set_interval_with_handle(
        move || {
            if !busy.get_untracked() || following.get_untracked() {
                return;
            }
            if document().hidden() {
                heartbeat.set_value(now_ms());
                return;
            }
            if now_ms() - heartbeat.get_value() < 45_000.0 {
                return;
            }
            // Loader stalled or trapped: recover cleanly and keep the decoded prefix.
            load.update_value(|g| *g += 1);
            if let Some(d) = active_drive.get_value() {
                if d.try_finish().is_ok() && d.records() > 0 {
                    shown.show(&d);
                }
            }
            active_drive.set_value(None);
            busy.set(false);
            following.set(false);
            status.set("Loading stopped · read timed out".into());
        },
        std::time::Duration::from_secs(2),
    ) {
        on_cleanup(move || timer.clear());
    }
    let input = NodeRef::<leptos::html::Input>::new();
    let api = StoredValue::new(api);
    const PREF: &str = "fsdv2-cache";
    let storage = || window().local_storage().ok().flatten();
    let enabled = RwSignal::new(storage().and_then(|s| s.get_item(PREF).ok().flatten()).as_deref() == Some("1"));
    let clearing = RwSignal::new(false);
    let cache_status = RwSignal::new(String::new());
    let toggle_cache = move |_| {
        let on = !enabled.get_untracked();
        enabled.set(on);
        if let Some(s) = storage() {
            let _ = s.set_item(PREF, if on { "1" } else { "0" });
        }
        if on {
            cache_status.set("From next log".into());
        } else {
            clearing.set(true);
            cache_status.set("Clearing…".into());
            spawn_local(async move {
                cache_status.set(cache::clear().await.err().unwrap_or_default());
                clearing.set(false);
            });
        }
    };

    let open = move |source: Source| {
        load.update_value(|g| *g += 1);
        stopped.set_value(false);
        let id = load.get_value();
        drive.set(None);
        let reading = Rc::new(Drive::file_backed());
        active_drive.set_value(Some(reading.clone()));
        heartbeat.set_value(now_ms());
        let mut recording = match &source {
            Source::File(f) => RecordFile::new(f.clone().into()),
            Source::Remote(r) => remote::record_file(r, &api.get_value()),
        };
        recording.blocks = reading.log().blocks.clone();
        file.set_value(recording);
        cache_status.set(String::new());
        let use_cache = enabled.get_untracked() && !clearing.get_untracked();
        busy.set(true);
        following.set(false);
        name.set(match &source {
            Source::File(f) => f.name(),
            Source::Remote(r) => r.label(),
        });
        status.set("Reading…".into());
        spawn_local(async move {
            let mine = move || load.try_get_value() == Some(id);
            let current = move || mine() && stopped.try_get_value() == Some(false);
            let mut loader = load::Loader::new(reading, shown, status, following, heartbeat, current, use_cache);
            let result = match &source {
                Source::File(f) => load::read_file(f, &mut loader).await,
                Source::Remote(r) => remote::read(r, &api.get_value(), &mut loader).await,
            };
            if !mine() {
                return; // another file replaced this one
            }
            // Stop and read errors keep the decoded prefix.
            let stop = !current();
            let d = loader.drive.clone();
            match d.finish() {
                Ok(()) => {
                    shown.show(&d);
                    if !stop && use_cache && result == Ok(load::Fed::End) && loader.drive.warning().is_none() {
                        status.set("Preparing replay cache…".into());
                        let message = loader.save().await;
                        if !current() {
                            return;
                        }
                        cache_status.set(message);
                    }
                    if !stop {
                        status.set(result.err().map(|e| format!("Could not read recording · {e}")).unwrap_or_default());
                    }
                }
                Err(e) if !stop => status.set(format!("Could not read recording · {}", result.err().unwrap_or(e))),
                Err(_) => {}
            }
            if !stop {
                active_drive.set_value(None);
                busy.set(false);
                following.set(false);
            }
        });
    };
    if let Some(r) = remote {
        open(Source::Remote(r));
    }
    let stop = move |_| {
        stopped.set_value(true);
        active_drive.set_value(None);
        status.set("Stream stopped".into());
        following.set(false);
        busy.set(false);
    };
    // Recreate the player per file, not per streamed batch or Stop.
    let player = Memo::new(move |_| drive.with(|d| d.is_some()).then(|| opened.get()));

    view! {
        <main
            class=move || if drive.with(|d| d.is_some()) { "rp rp-active" } else { "rp" }
            on:dragover=|e: web_sys::DragEvent| e.prevent_default()
            on:drop=move |e: web_sys::DragEvent| {
                e.prevent_default();
                if let Some(f) = e.data_transfer().and_then(|d| d.files()).and_then(|f| f.get(0)) {
                    open(Source::File(f));
                }
            }
        >
            <header>
                <Icon icon=icons::ROAD size=25 />
                <div class="rp-title">
                    <b>"FSD Replay"</b>
                    <span class="rp-filename" title=move || name.get()>{move || name.with(|n| super::format::recording(n))}</span>
                </div>
                <Show when=move || drive.with(|d| d.is_none())>
                    <BuildLink class="rp-build" />
                </Show>
                <Show when=move || busy.get()>
                    <button class="rp-stop" on:click=stop title="Stop streaming and keep the loaded replay">
                        {move || status.get()}
                        " · Stop"
                    </button>
                </Show>
                <Show when=move || !busy.get() && drive.with(|d| d.is_some()) && !status.with(String::is_empty)>
                    <span>{move || status.get()}</span>
                </Show>
                <label class="rp-cache" title="Keep decoded drive data including locations in this browser for quicker reopening. Uncheck to delete saved drives.">
                    <input type="checkbox" aria-label="Cache locally" prop:checked=move || enabled.get()
                        disabled=move || busy.get() || clearing.get() on:change=toggle_cache />
                    <div>
                        "Cache locally"
                        <Show when=move || !cache_status.with(String::is_empty)>
                            <small class="rp-cache-status" role="status" title=move || cache_status.get()>
                                {move || cache_status.get()}
                            </small>
                        </Show>
                    </div>
                </label>
                <input
                    type="file"
                    hidden
                    node_ref=input
                    accept=".fsdv2"
                    on:change=move |_| {
                        let Some(el) = input.get() else { return };
                        if let Some(f) = el.files().and_then(|f| f.get(0)) {
                            open(Source::File(f));
                        }
                        el.set_value("");
                    }
                />
                <button class="rp-open-log" aria-label="Open log" title="Open log" on:click=move |_| {
                    if let Some(i) = input.get() {
                        i.click();
                    }
                }>
                    <Icon icon=icons::FOLDER_OPEN size=18 />
                    " Open log"
                </button>
            </header>
            {move || match player.get() {
                Some(_) => {
                    let initial = drive.get_untracked().expect("player shown with a drive");
                    let file = file.get_value();
                    view! { <player::Player initial drive file streaming=busy following /> }.into_any()
                }
                None => view! {
                    <section class="rp-empty">
                        <div class="rp-emblem"><Icon icon=icons::ROAD size=40 stroke=1.6 /></div>
                        <h1>{move || { let s = status.get(); if s.is_empty() { "Replay a drive".into() } else { s } }}</h1>
                        <p>"Drop a .fsdv2 recording here or choose a file."</p>
                        <button disabled=move || busy.get() on:click=move |_| {
                            if let Some(i) = input.get() { i.click(); }
                        }>
                            <Icon icon=icons::FOLDER_OPEN size=19 />
                            "Open recording"
                        </button>
                        {example.get_value().map(|url| view! {
                            <a class="rp-explore" href="?explore">
                                <Icon icon=icons::BOX size=19 />
                                "Explore the 3D map"
                            </a>
                            <div class="rp-demos" role="group" aria-label="Demo drives">
                                <strong>"Demo drives"</strong>
                                {[
                                    ("Real", "Stop-and-go", "2:41", "./examples/real-1.fsdv2".to_owned()),
                                    ("Real", "Continuous drive", "2:44", "./examples/real-2.fsdv2".to_owned()),
                                    ("Simulated", "Zurich", "3:15", url),
                                ].into_iter().map(|(kind, label, duration, path)| view! {
                                    <button class="rp-example" disabled=move || busy.get()
                                        on:click=move |_| open(Source::Remote(Remote::Url(path.clone())))>
                                        <span class:rp-real={kind == "Real"}>{kind}</span>
                                        {label}
                                        <time>{duration}</time>
                                    </button>
                                }).collect_view()}
                            </div>
                        })}
                        <small>"Your file stays in this browser. Map services see which area it covers."</small>
                    </section>
                }.into_any(),
            }}
        </main>
    }
}
