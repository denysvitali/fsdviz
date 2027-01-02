//! The player (Replay.tsx `Player`): stage overlays, camera buttons, tools,
//! panels, the animation loop and keyboard shortcuts.
use leptos::ev;
use leptos::prelude::*;
use leptos::task::spawn_local;

use super::footer::Footer;
use super::camera_picker::CameraPicker;
use super::inspector::ApeInspector;
use super::instruments::Instruments;
use super::layers_panel::LayersPanel;
use super::readout::Readout;
use super::route_map::RouteMap;
use super::clip::{self, Clip};
use crate::ui::scene::{Frame, Scene};
use crate::render::frame::Status;
use super::state::State;
use super::time_machine::TimeMachine;
use super::track_panel::TrackPanel;
use super::{aria as pressed, Icon, Shared};
use crate::ui::icons;
use crate::render::now_ms;
use crate::render::frame::RecordFile;
use crate::render::touch::{Gesture, Tap};
use crate::analysis::ride::driving;
use crate::ui::car::{self, Camera};
use crate::ui::chrome::Chrome;
use crate::render::{assets::{self, Asset}, garage};
use crate::ui::layers::{Layer, Layers};
use crate::ui::live::Clock;
use crate::render::trace;
use crate::ui::pacing::{FpsMeter, FrameCosts, Graphics, Playback};
use crate::ui::timeline::FileUpdates;
use wasm_bindgen::{closure::Closure, JsCast};

/// `?pin-detail` (scripts/replay-frames.mjs): car mode keeps its top
/// detail on slow software renderers.
fn pin_detail() -> bool {
    window().location().search().is_ok_and(|q| q.split(['?', '&']).any(|p| p == "pin-detail"))
}

fn reduced_motion() -> bool {
    window().match_media("(prefers-reduced-motion: reduce)").ok().flatten().is_some_and(|q| q.matches())
}

/// Sets a signal only if that changes it: the loop runs every frame.
fn show<T: PartialEq + Send + Sync + 'static>(signal: RwSignal<T>, value: T) {
    if signal.with_untracked(|v| *v != value) {
        signal.set(value);
    }
}

/// Keyboard focus is on a stage control: its overlays stay.
fn keyboard_inside(stage: NodeRef<leptos::html::Section>) -> bool {
    let (Some(stage), Some(active)) = (stage.get_untracked(), document().active_element()) else { return false };
    stage.contains(Some(&active)) && active.matches(":focus-visible").unwrap_or(false)
}

#[component]
pub fn Player(
    initial: Shared,
    drive: RwSignal<Option<Shared>, LocalStorage>,
    file: RecordFile,
    streaming: RwSignal<bool>,
    following: RwSignal<bool>,
) -> impl IntoView {
    let first = initial.first_time();
    let pinned = pin_detail();
    let reduced = reduced_motion();
    let current = RwSignal::new_local(initial);
    // New batches extend the drive without resetting the player.
    Effect::new(move |_| {
        if let Some(d) = drive.get() {
            current.set(d);
        }
    });
    let file = StoredValue::new_local(file);
    // Car mode's overlays fade while playing (ui/chrome.rs).
    let hidden = RwSignal::new(false);
    let faded = RwSignal::new(false);
    let time = RwSignal::new(first);
    let s = State {
        drive: current,
        file,
        time,
        hud: Memo::new(move |held: Option<&f64>| match held {
            Some(&t) if hidden.get() && faded.get() => t,
            _ => time.get(),
        }),
        playing: RwSignal::new(false),
        first_frame: StoredValue::new(false),
        rate: RwSignal::new(1.0),
        streaming: streaming.into(),
        following: following.into(),
        layers: RwSignal::new(Layers::replay()),
        camera: RwSignal::new(Camera::Car),
        selection: RwSignal::new(None),
        lock: RwSignal::new(false),
        clean: RwSignal::new(false),
        panel: RwSignal::new(false),
        inspect: RwSignal::new(false),
        machine: RwSignal::new(false),
        split: RwSignal::new(50.0),
        cursor: RwSignal::new(None),
        map_large: RwSignal::new(false),
        openings_override: RwSignal::new(None),
        lights_override: RwSignal::new(None),
    };
    let model = RwSignal::new(if assets::firmware() { Asset::Model3 } else { Asset::Generic });
    // The visitor's own model comes back on the next visit.
    let custom = RwSignal::new(None::<String>);
    if !assets::firmware() {
        spawn_local(async move {
            if let Some(name) = garage::name().await {
                custom.try_set(Some(name));
                model.try_set(Asset::Custom);
            }
        });
    }
    let fast = RwSignal::new(false);
    let loading = RwSignal::new(true);
    let error = RwSignal::new(String::new());
    let backend = RwSignal::new(String::from("Starting GPU…"));
    let stats = RwSignal::new(None::<String>);
    Effect::new(move |_| {
        s.selection.track();
        s.lock.set(false);
    });

    // GPU and scene. The renderer owns the canvas once started.
    // A WebGPU canvas can't be rebound to a WebGL2 context.
    let graphics = RwSignal::new(Graphics::default());
    let waiting = RwSignal::new(false);
    let canvas = NodeRef::<leptos::html::Canvas>::new();
    let overlay = NodeRef::<leptos::html::Canvas>::new();
    let stage = NodeRef::<leptos::html::Section>::new();
    // Scene taps are classified like the car input's, so double taps never count.
    let chrome = StoredValue::new(Chrome::default());
    let taps = StoredValue::new(Gesture::default());
    let views_open = RwSignal::new(false);
    // Asset state polled from the layers (Layers panel, warning).
    let status = RwSignal::new(Status::default());
    // Clip recording.
    let clip = StoredValue::new_local(None::<Clip>);
    let recording = RwSignal::new(false);
    let clip_error = RwSignal::new(String::new());
    let scene = StoredValue::new_local(None::<Scene>);
    let ready = RwSignal::new(false);
    let model_error = RwSignal::new(String::new());
    // The camera the loop last applied.
    let applied = StoredValue::new(None::<Camera>);
    // Drop the scene and start over on a fresh canvas, or give up. The
    // drive, position, playback rate and controls stay intact.
    let restart = move |next: Option<Graphics>, reason: &str| {
        // The recorder holds the old canvas. Save what it has.
        if let Some(c) = clip.get_value() {
            c.stop(false);
        }
        ready.set(false);
        waiting.set(false);
        stats.set(None);
        scene.set_value(None);
        applied.set_value(None);
        s.first_frame.set_value(true);
        loading.set(next.is_some());
        if let Some(next) = next {
            backend.set(if next.webgl { "Switching to WebGL2…" } else { "Restarting graphics…" }.into());
            graphics.set(next);
        } else {
            error.set(format!("3D graphics stopped and could not restart. Reload the page · {reason}"));
            s.playing.set(false);
        }
    };
    // Runs again when `graphics` mounts a new canvas.
    Effect::new(move |_| {
        let (Some(c), Some(o)) = (canvas.get(), overlay.get()) else { return };
        let Graphics { restarts, webgl, .. } = graphics.get_untracked();
        let source = s.file.get_value();
        spawn_local(async move {
            let result = if webgl {
                Scene::webgl(c, o, source).await
            } else {
                Scene::new(c, o, source).await
            };
            if ready.try_get_untracked().is_none() {
                return;
            }
            match result {
                Ok(mut sc) => {
                    if restarts == 0 {
                        if !pinned && !reduced {
                            sc.glide_in();
                        }
                    } else if fast.get_untracked() {
                        sc.set_fast(true);
                    }
                    fast.set(sc.fast());
                    backend.set(sc.backend().into());
                    if scene.try_set_value(Some(sc)).is_none() {
                        ready.set(true);
                    }
                }
                Err(e) if restarts > 0 => restart(graphics.get_untracked().lost(now_ms()), &e),
                Err(e) => {
                    error.set(format!("Could not start 3D replay · {e}"));
                    s.playing.set(false);
                    loading.set(false);
                }
            }
        });
    });
    // Car mode's frame clock (live pacing and detail budget) while it is on.
    let car_clock = StoredValue::new_local(None::<Clock>);
    // Fast switches quality in place and resets the camera to its preset
    // (car mode also restarts its budget for the new quality).
    Effect::new(move |previous: Option<bool>| {
        let f = fast.get();
        if previous.is_some_and(|p| p != f) {
            scene.update_value(|sc| {
                if let Some(sc) = sc {
                    sc.set_fast(f);
                }
            });
            applied.set_value(None);
        }
        f
    });
    // The recording car: shows "Loading <model>…" until it is on the GPU.
    // Its file is fetched while the GPU starts.
    let early = StoredValue::new_local(None::<(Asset, assets::Request)>);
    Effect::new(move |_| {
        let m = model.get();
        if !ready.get() {
            if m != Asset::Custom && early.with_value(|e| e.as_ref().is_none_or(|e| e.0 != m)) {
                early.set_value(Some((m, assets::request(m))));
            }
            return;
        }
        let request = early.try_update_value(Option::take).flatten().filter(|e| e.0 == m).map(|e| e.1);
        let Some(load) = scene.with_value(|sc| sc.as_ref().map(|sc| sc.set_model(m, request))) else { return };
        loading.set(true);
        model_error.set(String::new());
        let on = graphics.get_untracked();
        spawn_local(async move {
            let result = load.await;
            if model.try_get_untracked() != Some(m) || graphics.try_get_untracked() != Some(on) {
                return;
            }
            if let Err(e) = result {
                model_error.set(format!("Could not load {} · {e}", m.label()));
            }
            loading.set(false);
        });
    });

    // Animation loop: advance the clock while playing and draw. While
    // waiting at the edge of streamed data, elapsed wall time is dropped.
    let mut meter: Option<(FpsMeter, FrameCosts)> = None;
    let playback = StoredValue::new(Playback::default());
    let visible_since = StoredValue::new(now_ms());
    let visibility = window_event_listener(ev::visibilitychange, move |_| {
        visible_since.set_value(now_ms());
        s.first_frame.set_value(true);
        playback.update_value(Playback::reset);
    });
    on_cleanup(move || visibility.remove());
    let active = move || s.playing.get_untracked() && !loading.get_untracked() && !document().hidden()
        && (!s.streaming.get_untracked() || s.time.get_untracked() < s.drive.with_untracked(|d| d.duration()));
    let adapt = move |t, drew| {
        if pinned || fast.get_untracked() || !active() {
            playback.update_value(Playback::reset);
        } else if playback.try_update_value(|p| if drew { p.drawn(t) } else { p.check(t) }) == Some(true) {
            fast.set(true);
        }
    };
    let lost = move || scene.with_value(|sc| sc.as_ref().is_some_and(Scene::lost));
    // Keep this independent of both requestAnimationFrame and the HUD.
    let watch = move || {
        let t = now_ms();
        adapt(t, false);
        if document().hidden() {
            return;
        }
        if lost() {
            restart(graphics.get_untracked().lost(t), "The browser lost the GPU");
            return;
        }
        if pinned {
            return;
        }
        let drawing = scene.with_value(|sc| sc.as_ref().and_then(|sc| sc.in_flight().since()));
        let wait = drawing.map_or(0., |start| t - start.max(visible_since.get_value()));
        if let Some(next) = graphics.get_untracked().stalled(wait) {
            restart(Some(next), "");
        } else {
            show(waiting, wait >= 2000.);
        }
    };
    if let Ok(timer) = set_interval_with_handle(watch, std::time::Duration::from_millis(500)) {
        on_cleanup(move || timer.clear());
    }
    let mut previous = now_ms();
    // The browser's own time for a frame is even. When its callback runs
    // depends on what else the page is doing, which would show as judder.
    fn schedule(mut frame: impl FnMut(f64) -> bool + 'static) {
        let next = Closure::once_into_js(move |t: f64| {
            if frame(t) {
                schedule(frame);
            }
        });
        let _ = window().request_animation_frame(next.unchecked_ref());
    }
    let ego_lamps = RwSignal::new(None);
    let wall_overlap = RwSignal::new(false);
    let mut caption = crate::ui::forecast::OverlapCaption::default();
    let mut polled = 0.0;
    let mut held = None;
    let mut preview_at = None;
    let mut file_updates = FileUpdates::default();
    schedule(move |t| {
        trace::end_frame();
        let _span = trace::span("player");
        let began = now_ms();
        // Stop once the player is gone.
        let Some(playing) = s.playing.try_get_untracked() else {
            return false;
        };
        // Skip the whole update, including uploads, while enough waits for
        // the GPU. Preserve elapsed playback time across skipped callbacks.
        // A lost scene waits for `watch` to replace it.
        let room = scene.with_value(|sc| sc.as_ref().is_none_or(|sc| sc.in_flight().room()));
        if !room || lost() || (graphics.get_untracked().restarts > 0 && loading.get_untracked()) {
            return true;
        }
        show(waiting, false);
        let mut seconds = Playback::elapsed(t - previous);
        previous = t;
        if playing && s.first_frame.get_value() {
            playback.update_value(Playback::reset);
            s.first_frame.set_value(false);
            seconds = 0.0;
        }
        // A drive starts on its map, if that comes within a moment.
        const MOMENT: f64 = 4000.;
        if playing && s.time.get_untracked() < 0.05 {
            let since = *held.get_or_insert(t);
            if t - since < MOMENT && scene.with_value(|sc| sc.as_ref().is_some_and(|sc| sc.status().awaits_map)) { seconds = 0.; }
        } else {
            held = None;
        }
        if t - polled >= 500.0 {
            polled = t;
            if let Some(st) = scene.with_value(|sc| sc.as_ref().map(Scene::status)) {
                show(status, st);
            }
        }
        if !error.get_untracked().is_empty() {
            return true;
        }
        let (time, rate, streaming, following) = (
            s.time.get_untracked(),
            s.rate.get_untracked(),
            s.streaming.get_untracked(),
            s.following.get_untracked(),
        );
        let d = s.drive.get_untracked();
        let duration = d.duration();
        let next = if playing {
            duration.min(time + seconds * rate)
        } else {
            time
        };
        let layers = s.layers.get_untracked();
        if let Some(id) = s.selection.get_untracked() {
            if !layers.has(Layer::Tracks) || d.track(next, id).is_none() {
                s.selection.set(None);
            }
        }
        let selection = s.selection.get_untracked();
        let ahead = if streaming && !following && !playing { duration - next } else { 0. };
        let frame = Frame {
            time: next,
            records: file_updates.revision(t, d.records(), ahead),
            ego_lamps: crate::render::layers::indicators::active_lamps(d.turn_signal(next), playing),
            lights_override: s.lights_override.get_untracked(),
            layers,
            selection: selection.filter(|_| !s.clean.get_untracked()),
            follow: selection.filter(|_| s.lock.get_untracked()),
            cursor: s.cursor.get_untracked().filter(|_| !s.machine.get_untracked()),
            playing,
            // The live look keeps its own budget, paused or not.
            moving: playing || (streaming && !following) || s.camera.get_untracked() == Camera::Car,
            live_edge: false,
            reduced_motion: reduced,
        };
        let state = car::state(&d.log(), next, s.openings_override.get_untracked());
        let visible_playback = active();
        let measuring = visible_playback && layers.has(Layer::Fps) && !s.clean.get_untracked();
        let mut gpu_ms = None;
        let mut drew = false;
        scene.update_value(|sc| {
            let Some(sc) = sc else { return };
            if measuring {
                gpu_ms = sc.sample_gpu(t);
            }
            let camera = s.camera.get_untracked();
            if applied.get_value() != Some(camera) {
                applied.set_value(Some(camera));
                let clock = match camera {
                    Camera::Car => {
                        let mut clock = Clock::for_replay(sc.quality());
                        if pinned {
                            clock.pin();
                        }
                        Some(clock)
                    }
                    Camera::Preset(v) => {
                        sc.leave_car(v);
                        None
                    }
                };
                sc.state = state;
                if let Some(clock) = &clock {
                    sc.enter_car(clock);
                }
                car_clock.set_value(clock);
            }
            // An empty scene can fill the GPU queue just before the first
            // car textures arrive. Start the layers together and leave room
            // for the car. Still show a preview on a slow connection.
            if loading.get_untracked() && !playing && preview_at.is_none_or(|at| t < at)
                && sc.prepare_opening(&frame, &d, t)
            {
                preview_at.get_or_insert_with(|| now_ms() + 500.);
                return;
            }
            car_clock.update_value(|clock| match clock {
                Some(clock) => {
                    sc.set_car_state(state, clock);
                    // A held or easing camera needs frames while paused.
                    let interacting = sc.step_input(t, !reduced && seconds > 0. && driving(&d.log(), next));
                    let behind = sc.behind();
                    let still = clock.parked && (!playing && !interacting || sc.rests(t));
                    let due = if still {
                        clock.redraw();
                        clock.still(t)
                    } else {
                        clock.replay(t, visible_playback && seconds > 0., behind)
                    };
                    if due.is_some() {
                        drew = sc.draw_live(&frame, &d, t, clock, still);
                    }
                }
                None => {
                    sc.state = state;
                    drew = sc.draw(&frame, &d, t);
                }
            });
            if drew || !playing {
                show(wall_overlap, caption.update(next, playing, sc.plan_overlaps_wall()));
            }
        });
        show(ego_lamps, frame.ego_lamps);
        if drew {
            clip.with_value(|c| {
                if let Some(c) = c {
                    c.draw(t, &d, &frame, wall_overlap.get_untracked());
                }
            });
            adapt(t, true);
        }
        if measuring {
            let (frames, costs) = meter.get_or_insert_with(|| {
                trace::enable(trace::Reader::Overlay, true);
                (FpsMeter::start(t), FrameCosts::default())
            });
            costs.record(t, drew.then(|| now_ms() - began), gpu_ms);
            if let Some(rate) = frames.frame(t, drew) {
                stats.set(Some(costs.label(t, rate, crate::web::wasm_memory(), trace::slowest())));
            }
        } else if meter.take().is_some() {
            trace::enable(trace::Reader::Overlay, false);
            stats.set(None);
        }
        let auto = playing
            && s.camera.get_untracked() == Camera::Car
            && !s.clean.get_untracked()
            && !s.panel.get_untracked()
            && !s.map_large.get_untracked()
            && !views_open.get_untracked()
            && s.cursor.get_untracked().is_none()
            && s.selection.get_untracked().is_none()
            && !keyboard_inside(stage);
        show(hidden, chrome.try_update_value(|c| c.tick(t, auto)).unwrap_or(false));
        show(faded, chrome.with_value(|c| c.faded(t)));
        if playing {
            if next != time {
                s.time.set(next);
            }
            if !streaming && next >= duration {
                s.playing.set(false);
            }
        }
        true
    });

    let dismiss = window_event_listener(ev::pointerdown, move |e| {
        if views_open.get_untracked() {
            let target = e.target().and_then(|t| t.dyn_into::<web_sys::Element>().ok());
            if target.and_then(|t| t.closest(".rp-view-toggle, .rp-views").ok().flatten()).is_none() {
                views_open.set(false);
            }
        }
    });
    on_cleanup(move || dismiss.remove());

    let toggle_panel = move || {
        s.inspect.set(false);
        s.panel.update(|p| *p = !*p);
    };
    // Shortcuts: H hides the controls, L the layers, T turns the light, Space plays, arrows
    // step, Escape closes what's open (the expanded map first).
    let keys = window_event_listener(ev::keydown, move |e| {
        // Any key shows hidden overlays first: Tab must reach them.
        chrome.update_value(|c| c.wake(now_ms()));
        hidden.set(false);
        let code = e.code();
        let target = e
            .target()
            .and_then(|t| t.dyn_into::<web_sys::Element>().ok());
        if code != "Escape" && target.as_ref().is_some_and(|t| matches!(t.tag_name().as_str(), "INPUT" | "SELECT")) {
            return;
        }
        let bare = !e.repeat() && !e.alt_key() && !e.ctrl_key() && !e.meta_key();
        if code == "KeyM" && bare {
            s.layers.update(|l| *l = l.toggle(Layer::SignalsOnly));
            return;
        }
        if code == "KeyT" && bare {
            s.layers.update(|l| *l = l.next_light());
            return;
        }
        if code == "KeyH" && !e.ctrl_key() && !e.meta_key() {
            views_open.set(false);
            s.clean.update(|c| *c = !*c);
            s.panel.set(false);
            return;
        }
        if code == "Escape" && views_open.get_untracked() {
            views_open.set(false);
            return;
        }
        if code == "Escape" {
            if s.map_large.get_untracked() {
                s.map_large.set(false);
                return;
            }
            s.clean.set(false);
            s.panel.set(false);
            s.selection.set(None);
            return;
        }
        if target.is_some_and(|t| matches!(t.tag_name().as_str(), "BUTTON" | "SUMMARY")) {
            return;
        }
        match code.as_str() {
            "KeyL" => toggle_panel(),
            "Space" => s.play(),
            "ArrowLeft" => s.step(-1.0),
            "ArrowRight" => s.step(1.0),
            _ => return,
        }
        e.prevent_default();
    });
    on_cleanup(move || keys.remove());

    let fullscreen = RwSignal::new(document().fullscreen_element().is_some());
    let fs = window_event_listener(
        ev::Custom::<ev::Event>::new("fullscreenchange"),
        move |_| {
            fullscreen.set(document().fullscreen_element().is_some());
        },
    );
    on_cleanup(move || fs.remove());

    let counts = Memo::new(move |_| {
        let t = s.time.get();
        s.drive.with(|d| d.counts_at(t))
    });
    let selected = Memo::new(move |_| {
        let (id, t) = (s.selection.get()?, s.time.get());
        s.drive.with(|d| d.track(t, id))
    });
    let autopark = Memo::new(move |_| {
        if !s.layers.get().has(Layer::Autopark) {
            return None;
        }
        let t = s.hud.get();
        s.drive.with(|d| d.autopark_at(t))
    });
    // Recording plays from the playhead until paused or 60 s pass.
    let record = move || {
        if let Some(c) = clip.get_value() {
            c.stop(false);
            return;
        }
        let Some((c, o)) = scene.with_value(|sc| sc.as_ref().and_then(|sc| Some((sc.canvas().clone(), sc.overlay()?.clone())))) else {
            return;
        };
        clip_error.set(String::new());
        let (t, d) = (s.time.get_untracked(), s.duration());
        let start = if t >= d { 0.0 } else { t };
        let done = move |message: Option<String>| {
            let _ = clip.try_set_value(None);
            let _ = recording.try_set(false);
            if let Some(m) = message {
                let _ = clip_error.try_set(m);
            }
        };
        match Clip::start(&c, &o, start, done) {
            Ok(c) => {
                clip.set_value(Some(c));
                recording.set(true);
                s.play_from(start);
            }
            Err(_) => clip_error.set("Video recording is unavailable in this browser".into()),
        }
    };
    Effect::new(move |_| {
        if !s.playing.get() && recording.get() {
            clip.with_value(|c| {
                if let Some(c) = c {
                    c.stop(false);
                }
            });
        }
    });
    on_cleanup(move || {
        if let Some(Some(c)) = clip.try_get_value() {
            c.stop(true);
        }
    });
    let notice = Memo::new(move |_| {
        let t = s.time.get();
        s.drive.with(|d| d.log().notices.sample(t).cloned().unwrap_or_default())
    });
    let warning = Memo::new(move |_| {
        let e = error.get();
        if !e.is_empty() {
            return e;
        }
        let c = clip_error.get();
        if !c.is_empty() {
            return c;
        }
        let missing = status.with(|st| st.missing.join(", "));
        s.drive.with(|d| d.warning()).unwrap_or_else(|| {
            let m = model_error.get();
            if m.is_empty() && !missing.is_empty() {
                format!("Unavailable traffic assets · {missing}")
            } else {
                m
            }
        })
    });
    let down = StoredValue::new(None::<(i32, i32)>);
    let has = move |l: Layer| s.layers.get().has(l);

    let scene_canvas = move || view! {
        <canvas
            node_ref=canvas
            aria-label="Recorded driving scene"
            on:pointerdown=move |e: ev::PointerEvent| {
                taps.update_value(|g| g.down(e.pointer_id(), e.client_x() as f32, e.client_y() as f32, e.time_stamp()));
                down.set_value(e.is_primary().then(|| (e.client_x(), e.client_y())));
            }
            on:pointermove=move |e: ev::PointerEvent| {
                taps.update_value(|g| {
                    g.moved(e.pointer_id(), e.client_x() as f32, e.client_y() as f32);
                });
            }
            on:pointercancel=move |e: ev::PointerEvent| taps.update_value(|g| g.cancel(e.pointer_id()))
            on:pointerup=move |e: ev::PointerEvent| {
                let tap = taps.try_update_value(|g| g.up(e.pointer_id(), e.time_stamp())).unwrap_or(Tap::None);
                let for_chrome = chrome.try_update_value(|c| match tap {
                    Tap::Single => c.tap(e.time_stamp()),
                    Tap::Double => {
                        c.double_tap();
                        c.hidden()
                    }
                    Tap::None => c.hidden(),
                });
                let Some((x, y)) = down.get_value() else { return };
                down.set_value(None);
                if for_chrome == Some(true) {
                    return;
                }
                let moved = f64::from(x - e.client_x()).hypot(f64::from(y - e.client_y()));
                if s.clean.get_untracked() || moved > 5.0 {
                    return;
                }
                let id = scene.with_value(|sc| sc.as_ref().and_then(|sc| sc.pick(e.client_x().into(), e.client_y().into())));
                s.selection.set(id);
                if id.is_some() {
                    s.panel.set(false);
                    s.playing.set(false);
                }
            }
        ></canvas>
    };

    view! {
        <div class=move || if s.machine.get() && !s.clean.get() { "rp-comparison" } else { "rp-workspace" }>
            <section
                node_ref=stage
                on:pointermove=move |e: ev::PointerEvent| {
                    // Desktop: moving the mouse shows them, dragging doesn't.
                    if e.pointer_type() == "mouse" && e.buttons() == 0 {
                        chrome.update_value(|c| c.wake(now_ms()));
                    }
                }
                on:focusin=move |_| chrome.update_value(|c| c.wake(now_ms()))
                class=move || {
                let mut c = String::from("rp-stage");
                if s.clean.get() {
                    c += " rp-clean";
                }
                if fast.get() && s.playing.get() {
                    c += " rp-moving";
                }
                if s.camera.get() == Camera::Car {
                    c += " rp-car";
                }
                c
            }>
                <button class="rp-restore" title="Show controls (H)" on:click=move |_| s.clean.set(false)>
                    <Icon icon=icons::EYE size=18 />
                </button>
                <For each=move || [graphics.get().restarts] key=|n| *n children=move |_| scene_canvas() />
                <canvas node_ref=overlay aria-hidden="true" class="rp-overlay"></canvas>
                <Show when=move || stats.with(Option::is_some)>
                    <span class="rp-fps">{move || stats.get()}</span>
                </Show>
                <Readout s hidden wall_overlap counts />
                <Controls hidden>
                    <Show when=move || autopark.with(Option::is_some) && !s.panel.get() && selected.with(Option::is_none)>
                        <aside class="rp-parking">
                            <b>
                                {move || {
                                    let n = autopark.get().map_or(0, |p| p.bays);
                                    format!("Recorded Autopark · {n} {}", if n == 1 { "bay" } else { "bays" })
                                }}
                            </b>
                            {move || autopark.get().and_then(|p| p.status).map(|st| view! { <div>{st}</div> })}
                        </aside>
                    </Show>
                    <Show when=move || has(Layer::Instruments)>
                        <Instruments s ego_lamps />
                    </Show>
                    <CameraPicker s open=views_open applied />
                    <Show when=move || has(Layer::Map)>
                        <RouteMap s />
                    </Show>
                    <div class="rp-tools">
                        <Show when=clip::supported>
                            <button
                                class=move || if recording.get() { "rp-video rp-recording" } else { "rp-video" }
                                disabled=move || loading.get() || !error.with(String::is_empty)
                                aria-label=move || if recording.get() { "Save clip" } else { "Record clip" }
                                title=move || if recording.get() { "Stop and download video" } else if has(Layer::Instruments) {
                                    "Record the scene with telemetry for up to 60 seconds. Turn off Telemetry in Layers for a clean clip."
                                } else { "Record the scene for up to 60 seconds" }
                                on:click=move |_| record()
                            >
                                {move || {
                                    if recording.get() {
                                        view! {
                                            <Icon icon=icons::PLAYER_STOP_FILLED size=16 />
                                            <span>"Save clip"</span>
                                        }
                                            .into_any()
                                    } else {
                                        view! { <Icon icon=icons::VIDEO size=19 /> }.into_any()
                                    }
                                }}
                            </button>
                        </Show>
                        <button title="Hide controls (H)" on:click=move |_| {
                            s.clean.set(true);
                            s.panel.set(false);
                        }>
                            <Icon icon=icons::EYE_OFF size=18 />
                        </button>
                        <button
                            title="Toggle layers (L)"
                            aria-expanded=move || pressed(s.panel.get())
                            on:click=move |_| toggle_panel()
                        >
                            <Icon icon=icons::STACK_2 size=18 />
                            "Layers "
                            {move || {
                                let n = s.layers.get().debug_count();
                                (n > 0).then(|| view! { <b>{n}</b> })
                            }}
                            <Icon icon=icons::CHEVRON_DOWN size=14 />
                        </button>
                        <Show when=|| document().fullscreen_enabled()>
                            <button
                                title=move || if fullscreen.get() { "Exit fullscreen" } else { "Fullscreen" }
                                on:click=move |_| {
                                    if fullscreen.get_untracked() {
                                        document().exit_fullscreen();
                                    } else if let Some(main) = stage.get_untracked().and_then(|c| c.closest("main").ok().flatten()) {
                                        let _ = main.request_fullscreen();
                                    }
                                }
                            >
                                {move || {
                                    view! { <Icon icon=if fullscreen.get() { icons::MINIMIZE } else { icons::MAXIMIZE } size=17 /> }
                                }}
                            </button>
                        </Show>
                    </div>
                </Controls>
                <Show when=move || loading.get() && error.with(String::is_empty)>
                    <span class="rp-loading">{move || format!("Loading {}…", model.get().label())}</span>
                </Show>
                <Show when=move || waiting.get() && !loading.get()>
                    <span class="rp-loading">"Waiting for graphics…"</span>
                </Show>
                <Show when=move || s.buffering() && !loading.get() && !waiting.get()>
                    <span class="rp-loading">"Waiting for more data…"</span>
                </Show>
                <Show when=move || s.panel.get() && s.inspect.get()>
                    <ApeInspector s backend />
                </Show>
                <Show when=move || s.panel.get() && !s.inspect.get()>
                    <LayersPanel s fast loading recording status model custom counts />
                </Show>
                <Show when=move || selected.with(Option::is_some) && !s.panel.get()>
                    <TrackPanel s selected />
                </Show>
                <Show when=move || !s.panel.get() && !notice.with(String::is_empty)>
                    <div class="rp-notice"><small>"Recorded message"</small>{move || notice.get()}</div>
                </Show>
                <Credits s status=status.read_only() />
                <Show when=move || !warning.with(String::is_empty)>
                    <div class="rp-warning" role="alert">
                        {move || warning.get()}
                    </div>
                </Show>
            </section>
            <Show when=move || s.machine.get()>
                <TimeMachine s />
            </Show>
        </div>
        <Footer s model custom />
    }
}

/// What fades while Car mode plays (ui/chrome.rs), then out of the tab order
/// and the accessibility tree.
#[component]
pub fn Controls(hidden: RwSignal<bool>, children: Children) -> impl IntoView {
    view! {
        <div class="rp-chrome" class:rp-hidden=move || hidden.get() inert=move || hidden.get()
            aria-hidden=move || hidden.get().then_some("true")>
            {children()}
        </div>
    }
}

/// The map sources in view. Their licences ask for it on the map itself,
/// so it stays when the controls are hidden.
#[component]
fn Credits(s: State, status: ReadSignal<Status>) -> impl IntoView {
    let line = move || {
        let layers = s.layers.get();
        let google = layers.photos() && crate::scenery::google::settings().active().is_some();
        let st = status.get();
        if st.mapped {
            if let Some(credits) = st.map_credits {
                let mut parts = vec![format!("Map data: {credits}")];
                if layers.photos() {
                    parts.push("© swisstopo · Esri, Vantor, Earthstar Geographics".into());
                }
                if google {
                    parts.push("© Google".into());
                }
                return parts.join(" · ");
            }
        }
        [
            (layers.has(Layer::RealBuildings), "© OpenStreetMap · OpenMapTiles · OpenFreeMap · Overture"),
            (layers.has(Layer::RealBuildings) && layers.mode().uses_map(), "Meta, WRI (CC BY)"),
            (layers.has(Layer::RealBuildings) && layers.has(Layer::Hills), crate::scenery::TERRAIN_CREDIT),
            (layers.photos(), "© swisstopo · Esri, Vantor, Earthstar Geographics"),
            (google, "© Google"),
        ].into_iter().filter_map(|(on, text)| on.then_some(text)).collect::<Vec<_>>().join(" · ")
    };
    view! { <small class="rp-credits">{line}</small> }
}
