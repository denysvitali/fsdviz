use leptos::prelude::*;

use super::state::State;
use super::{aria as pressed, Icon};
use crate::render::camera::View;
use crate::ui::car::{Camera, CAMERAS};
use crate::ui::icons;

fn icon_for(c: Camera) -> icons::Icon {
    let Camera::Preset(v) = c else { return icons::DEVICE_TABLET };
    match v {
        View::Director => icons::CAMERA,
        View::Follow => icons::CAR,
        View::Chase => icons::ROAD,
        View::Driver => icons::STEERING_WHEEL,
        View::Wide => icons::ARROWS_DIAGONAL,
        View::Overhead => icons::DRONE,
        View::Orbit => icons::ROTATE_360,
        View::Detail => icons::FOCUS_2,
        View::Roadside => icons::ROAD_SIGN,
    }
}

/// The camera button and its list. `applied` is the camera the loop last
/// applied.
#[component]
pub fn CameraPicker(s: State, open: RwSignal<bool>, applied: StoredValue<Option<Camera>>) -> impl IntoView {
    view! {
        <button class="rp-view-toggle" aria-label="Camera view" aria-controls="rp-view-list"
            aria-expanded=move || pressed(open.get())
            on:click=move |_| {
                s.panel.set(false);
                open.update(|open| *open = !*open);
            }
        >
            {move || view! { <Icon icon=icon_for(s.camera.get()) size=18 /> }}
            {move || if s.lock.get() { "Tracking" } else { s.camera.get().name() }}
            <Icon icon=icons::CHEVRON_DOWN size=14 />
        </button>
        <div class="rp-views" id="rp-view-list" class:rp-open=move || open.get()>
            {CAMERAS
                .into_iter()
                .map(|v| {
                    view! {
                        <button
                            title=match v {
                                Camera::Car => "Car: the AP pane's camera and look",
                                Camera::Preset(p) => p.name(),
                            }
                            aria-label=v.name()
                            aria-pressed=move || pressed(!s.lock.get() && s.camera.get() == v)
                            on:click=move |_| {
                                s.lock.set(false);
                                s.camera.set(v);
                                // Picking the current camera again resets it.
                                applied.set_value(None);
                                open.set(false);
                            }
                        >
                            <Icon icon=icon_for(v) size=17 />
                            <span>{v.name()}</span>
                        </button>
                    }
                })
                .collect_view()}
        </div>
    }
}
