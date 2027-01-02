//! Quick scene controls, grouped overlays, the Car openings and the APE
//! inspector entry.
use leptos::prelude::*;

use super::openings_panel::CarOpenings;
use super::state::State;
use super::{aria, Icon};
use crate::render::assets::Asset;
use crate::render::camera::View;
use crate::ui::car::Camera;
use crate::render::frame::Status;
use crate::ui::format::clock;
use crate::ui::icons;
use crate::ui::layers::{DisplayMode, Layer, Layers, Light, Outside, GROUPS, QUICK};

#[component]
pub fn LayersPanel(
    s: State,
    fast: RwSignal<bool>,
    loading: RwSignal<bool>,
    recording: RwSignal<bool>,
    status: RwSignal<Status>,
    model: RwSignal<Asset>,
    custom: RwSignal<Option<String>>,
    counts: Memo<crate::ui::model::Counts>,
) -> impl IntoView {
    let dash = |n: Option<usize>| n.map_or("—".to_string(), |n| n.to_string());
    let sunset = move || status.with(|st| st.scenery.contains(&"sunset"));
    let has = move |l: Layer| s.layers.get().has(l);
    let signals = move || has(Layer::SignalsOnly);
    let row = move |&k: &Layer| {
        let hidden = move || {
            if signals() && k.realism_only() {
                return true;
            }
            match k {
                Layer::Golden => fast.get() || !has(Layer::Scenery) || sunset(),
                Layer::Buildings => !has(Layer::Scenery) || !has(Layer::Contours),
                Layer::Surroundings => fast.get() || !has(Layer::Contours),
                _ => false,
            }
        };
        view! {
            <label hidden=hidden title=(k == Layer::VehicleLights).then_some("Exterior vehicle lights (recorded when available). Turn signals come from the recording.")>
                {k.label()}
                <input
                    type="checkbox"
                    prop:checked=move || has(k)
                    on:change=move |_| s.layers.update(|l| *l = l.toggle(k))
                />
            </label>
        }
    };
    view! {
        <aside class="rp-layers rp-controls" aria-label="Layers">
            <div class="rp-layer-title">
                <b>"Layers"</b>
                <button on:click=move |_| {
                    s.layers.set(Layers::replay());
                    s.cursor.set(None);
                }>"Reset"</button>
                <button title="Close layers" aria-label="Close layers" on:click=move |_| s.panel.set(false)>
                    <Icon icon=icons::X size=18 />
                </button>
            </div>
            <div class="rp-mode" role="group" aria-label="Display mode" title="Switch display mode (M)">
                {DisplayMode::ALL.into_iter().map(|mode| view! {
                    <button aria-pressed=move || aria(s.layers.get().mode() == mode)
                        on:click=move |_| s.layers.update(|l| *l = l.show(mode))>
                        {mode.label()}
                    </button>
                }).collect_view()}
            </div>
            <div class="rp-mode rp-light" role="group" aria-label="Light" title="Switch the light (T)">
                {Light::CHOICES.into_iter().map(|light| view! {
                    <button aria-pressed=move || aria(s.layers.get().light() == light)
                        disabled=move || s.layers.get().render_light() == Light::Display
                        title=(light == Light::Recorded).then_some("The sun and moon as they stood during the drive")
                        on:click=move |_| s.layers.update(|l| *l = l.with_light(light))>
                        {light.label()}
                    </button>
                }).collect_view()}
            </div>
            <div class="rp-mode rp-light" role="group" aria-label="Weather">
                {Outside::CHOICES.into_iter().map(|outside| view! {
                    <button aria-pressed=move || aria(s.layers.get().outside() == outside)
                        disabled=move || s.layers.get().render_light() == Light::Display
                        title=(outside == Outside::Real).then_some("The weather at the place and hour of the drive. Asks Open-Meteo with the date and a position rounded to about 10 km.")
                        on:click=move |_| s.layers.update(|l| *l = l.with_outside(outside))>
                        {outside.label()}
                    </button>
                }).collect_view()}
            </div>
            <Show when=move || s.layers.get().asks_weather()>
                <small><a href=crate::scenery::forecast::SOURCE target="_blank" rel="noreferrer">{crate::scenery::forecast::CREDIT}</a>" (CC BY 4.0)"</small>
            </Show>
            <Show when=move || s.layers.get().mode() == DisplayMode::Hybrid>
                <div class="rp-imagery-mix">
                    <label for="rp-imagery">
                        "Satellite imagery"
                        <output for="rp-imagery">{move || format!("{}%", s.layers.get().satellite_percent())}</output>
                    </label>
                    <input id="rp-imagery" type="range" min="0" max="100" step="1"
                        aria-label="Satellite imagery"
                        prop:value=move || s.layers.get().satellite_percent().to_string()
                        disabled=move || !has(Layer::Aerial)
                        on:input=move |e| {
                            if let Ok(value) = event_target_value(&e).parse::<u8>() {
                                s.layers.update(|l| *l = l.with_satellite_percent(value));
                            }
                        }
                    />
                </div>
                <small>{move || if !has(Layer::Aerial) {
                    "Enable Aerial imagery in Road & scenery to see satellite detail."
                } else if fast.get() {
                    "Satellite detail on land. Turn off Fast rendering for roofs."
                } else {
                    "Blends land and roofs. Streets stay in 3D."
                }}</small>
            </Show>
            <div class="rp-count" aria-label="Track, lane and signal counts">
                <Icon icon=icons::CAR size=16 />
                {move || dash(counts.get().tracks)} " tracks"
                <Icon icon=icons::ROAD size=16 />
                {move || dash(counts.get().lanes)} " lanes"
                <Icon icon=icons::TRAFFIC_LIGHTS size=16 />
                {move || dash(counts.get().signals)} " signals"
            </div>
            <section class="rp-quick">{QUICK.iter().map(row).collect_view()}</section>
            {GROUPS.iter().map(|group| {
                let active = move || {
                    let layers = s.layers.get();
                    let count = group.overlays.iter().filter(|&&k| layers.has(k)).count();
                    (count > 0).then(|| view! { <span class="rp-overlay-count">{count}</span> })
                };
                view! {
                    <details name="replay-layers" on:toggle=move |e| {
                        // A group near the bottom can otherwise open entirely below the fold.
                        let el = event_target::<web_sys::Element>(&e);
                        if el.has_attribute("open") {
                            el.scroll_into_view_with_bool(true);
                        }
                    }>
                        <summary>
                            <Icon icon=group.icon size=18 />
                            {group.title}
                            {active}
                            <Icon icon=icons::CHEVRON_DOWN size=16 />
                        </summary>
                        {group.scene.contains(&Layer::Fps).then(|| view! {
                            <label title="Lower resolution and less detail during playback">
                                "Fast rendering"
                                <input type="checkbox" prop:checked=move || fast.get()
                                    disabled=move || loading.get() || recording.get()
                                    on:change=move |_| {
                                        s.playing.set(false);
                                        fast.update(|f| *f = !*f);
                                    }
                                />
                            </label>
                        })}
                        {group.scene.iter().map(row).collect_view()}
                        {group.scene.contains(&Layer::Scenery).then(|| view! {
                            <Show when=move || s.camera.get() == Camera::Car>
                                <small>"Select a camera preset to show the optional sky, illustrative buildings and grass."</small>
                            </Show>
                            <Show when=move || has(Layer::Scenery)>
                                <small>"Horizon and road colours · DHM25 and swissBOUNDARIES3D © swisstopo"</small>
                            </Show>
                            <Show when=move || has(Layer::RealBuildings)>
                                <small>{crate::scenery::BUILDINGS_CREDIT}</small>
                                <small>
                                    "Street surfaces · © "
                                    <a href="https://www4.ti.ch/dfe/de/ucr/prodotti-servizi/reperibilita-dati-mu" target="_blank" rel="noreferrer">"Misurazione ufficiale, Cantone Ticino"</a>
                                    " · © "
                                    <a href="https://www.openstreetmap.org/copyright" target="_blank" rel="noreferrer">"OpenStreetMap contributors (ODbL)"</a>
                                </small>
                                <small>
                                    <a href="https://github.com/denysvitali/fsdviz/blob/main/docs/surfaces.md#regional-data-credits" target="_blank" rel="noreferrer">
                                        "Regional sources and licences"
                                    </a>
                                    " · Amtliche Vermessung © GIS-ZH · Amtliche Vermessung vereinfacht © Amt für Geoinformation des Kantons Bern · swisstopo · FSO GWR · WSL / FOEN · Ville de Paris (ODbL) · Geoportal Berlin · Regione Lombardia DBGT 2.0 (CC BY 4.0) · Datenquelle: Stadt Wien – data.wien.gv.at (CC BY 4.0) · LGL-BW (2026) Datenlizenz Deutschland - Namensnennung - Version 2.0, www.lgl-bw.de"
                                </small>
                                <small>
                                    "Trees on the map · "
                                    <a href=crate::scenery::CANOPY_SOURCE target="_blank" rel="noreferrer">{crate::scenery::CANOPY_CREDIT}</a>
                                    ", placed one by one from its canopy heights"
                                </small>
                            </Show>
                            <Show when=move || has(Layer::Hills)>
                                <Show when=move || !has(Layer::RealBuildings)>
                                    <small>"Real ground height needs Real buildings & bridges."</small>
                                </Show>
                                <small>
                                    "Terrain · "
                                    <a href=crate::scenery::TERRAIN_SURVEYS target="_blank" rel="noreferrer">{crate::scenery::TERRAIN_CREDIT}</a>
                                    " · only where a fine survey exists"
                                </small>
                            </Show>
                            <Show when=move || has(Layer::Aerial)>
                                <Show when=move || s.layers.get().mode() == DisplayMode::Map>
                                    <small>"3D map uses no aerial photos. Hybrid and Satellite do."</small>
                                </Show>
                                <super::imagery_nudge::ImageryNudge s />
                                <super::google_imagery::GoogleImagery />
                                <small>{crate::scenery::IMAGERY_CREDIT}</small>
                            </Show>
                        })}
                        {group.overlays.iter().map(row).collect_view()}
                        {group.overlays.contains(&Layer::Parking).then(|| view! { <ParkingJump s /> })}
                    </details>
                }
            }).collect_view()}
            <CarOpenings s model custom />
            {use_context::<crate::ui::Explorer>().is_some_and(|e| e.0).then(|| view! {
            <button class="rp-messages" on:click=move |_| s.inspect.set(true)>
                <Icon icon=icons::STACK_2 size=18 />
                "APE messages"
                <span>{move || s.drive.with(|d| format!("{} types", d.log().channels.len()))}</span>
                <Icon icon=icons::CHEVRON_RIGHT size=16 />
            </button>
            })}
            {move || {
                let missing = status.with(|st| st.scenery.join(", "));
                (!missing.is_empty())
                    .then(|| view! { <small role="status">{format!("Could not load {missing}. Using simplified scenery.")}</small> })
            }}
            {move || status.with(|st| st.without_map).map(|why| view! { <small role="status">{why}</small> })}
        </aside>
    }
}

#[component]
fn ParkingJump(s: State) -> impl IntoView {
    move || s.drive.with(|d| d.parking()).map(|first| {
        view! {
            <button on:click=move |_| {
                s.seek(first);
                s.selection.set(None);
                s.layers.update(|l| *l = l.parking());
                s.camera.set(Camera::Preset(View::Wide));
                s.panel.set(false);
            }>{format!("Jump to parking scans · {}", clock(first))}</button>
        }
    })
}
