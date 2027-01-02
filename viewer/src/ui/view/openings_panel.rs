//! The Layers panel's Car group: open or close doors, frunk, hatch and
//! charge port (ui/openings.rs), toggle exterior lights (ui/lights.rs), and
//! bring your own 3D model (render/garage.rs).
use leptos::prelude::*;
use leptos::task::spawn_local;

use super::state::State;
use super::Icon;
use crate::render::{assets::{self, Asset}, garage};
use crate::ui::icons;
use crate::ui::layers::Layer;
use crate::ui::lights::{self, LIGHTS};
use crate::ui::openings::{self, OPENINGS};

#[component]
pub fn CarOpenings(s: State, model: RwSignal<Asset>, custom: RwSignal<Option<String>>) -> impl IntoView {
    let recorded = Memo::new(move |_| {
        let t = s.time.get();
        s.drive.with(|d| d.log().openings.sample(t).copied().unwrap_or(0))
    });
    let has_data = Memo::new(move |_| s.drive.with(|d| !d.log().openings.is_empty()));
    let shown = Memo::new(move |_| openings::effective(s.openings_override.get(), recorded.get()));

    let recorded_lights = Memo::new(move |_| {
        let t = s.time.get();
        s.drive.with(|d| d.log().lights.sample(t).copied())
    });
    let has_light_data = Memo::new(move |_| s.drive.with(|d| !d.log().lights.is_empty()));
    let shown_lights = Memo::new(move |_| {
        lights::effective(s.lights_override.get(), recorded_lights.get(), s.layers.get().has(Layer::VehicleLights))
    });

    let open = move || {
        let n = (0..OPENINGS.len()).filter(|&i| openings::is_open(shown.get(), i)).count();
        (n > 0).then(|| view! { <span class="rp-overlay-count">{n}</span> })
    };
    let row = move |i: usize| {
        view! {
            <label>
                {move || openings::label(i, model.get().label())}
                <input
                    type="checkbox"
                    prop:checked=move || openings::is_open(shown.get(), i)
                    on:change=move |_| s.openings_override.set(Some(openings::toggle(shown.get_untracked(), i)))
                />
            </label>
        }
    };
    let light_row = move |i: usize| {
        view! {
            <label>
                {LIGHTS[i]}
                <input
                    type="checkbox"
                    prop:checked=move || lights::is_on(shown_lights.get(), i)
                    on:change=move |_| {
                        if !s.layers.get_untracked().has(Layer::VehicleLights) {
                            s.layers.update(|l| *l = l.with(Layer::VehicleLights, true));
                        }
                        s.lights_override.set(Some(lights::toggle(shown_lights.get_untracked(), i)));
                    }
                />
            </label>
        }
    };
    view! {
        <details name="replay-layers">
            <summary>
                <Icon icon=icons::CAR size=18 />
                "Car"
                {open}
                <Icon icon=icons::CHEVRON_DOWN size=16 />
            </summary>
            {(0..OPENINGS.len()).map(row).collect_view()}
            <small>
                {move || if has_data.get() {
                    "Openings follow the recording until you change one."
                } else {
                    "This recording has no door data. Openings are illustrative."
                }}
            </small>
            <button
                disabled=move || s.openings_override.get().is_none()
                on:click=move |_| s.openings_override.set(None)
            >
                {move || if has_data.get() { "Follow recording" } else { "Close all" }}
            </button>
            {(0..LIGHTS.len()).map(light_row).collect_view()}
            <small>
                {move || if has_light_data.get() {
                    "Lights follow the recording until you change one."
                } else {
                    "This recording has no light data. Toggle lights to preview."
                }}
            </small>
            <button
                disabled=move || s.lights_override.get().is_none()
                on:click=move |_| s.lights_override.set(None)
            >
                {move || if has_light_data.get() { "Follow recording" } else { "Reset lights" }}
            </button>
            {(!assets::firmware()).then(|| view! { <OwnModel model custom /> })}
        </details>
    }
}

/// Picks, turns or removes the visitor's own car model.
#[component]
fn OwnModel(model: RwSignal<Asset>, custom: RwSignal<Option<String>>) -> impl IntoView {
    let input = NodeRef::<leptos::html::Input>::new();
    let message = RwSignal::new(String::new());
    let pick = move |_| {
        let Some(el) = input.get() else { return };
        let file = el.files().and_then(|f| f.get(0));
        el.set_value("");
        let Some(file) = file else { return };
        message.set("Reading model…".into());
        spawn_local(async move {
            match garage::save(&file).await {
                Ok(()) => {
                    message.try_set(String::new());
                    custom.try_set(Some(file.name()));
                    model.try_set(Asset::Custom);
                }
                Err(e) => { message.try_set(format!("Could not use {} · {e}", file.name())); }
            }
        });
    };
    let turn = move |_| spawn_local(async move {
        match garage::turn().await {
            Ok(()) => { model.try_set(Asset::Custom); }
            Err(e) => { message.try_set(e); }
        }
    });
    let remove = move |_| spawn_local(async move {
        match garage::remove().await {
            Ok(()) => {
                custom.try_set(None);
                model.try_set(Asset::Generic);
            }
            Err(e) => { message.try_set(e); }
        }
    });
    view! {
        <input type="file" hidden node_ref=input accept=".glb" aria-label="Car model file" on:change=pick />
        <button on:click=move |_| if let Some(i) = input.get() { i.click(); }>"Use my own 3D model (.glb)"</button>
        <Show when=move || custom.with(Option::is_some)>
            <button on:click=turn title="For a model that faces backwards">"Turn my model around"</button>
            <button on:click=remove>"Remove my model"</button>
        </Show>
        <small role="status">
            {move || {
                let m = message.get();
                if !m.is_empty() { m } else {
                    custom.get().map_or_else(|| "The file stays in this browser.".into(), |name| format!("{name} · saved in this browser only"))
                }
            }}
        </small>
    }
}
