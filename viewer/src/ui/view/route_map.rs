//! Drive route (RouteMap.tsx): north-up trace with progress; expanded, the
//! route coloured by speed or acceleration, the highlights list and GPX.
use leptos::ev;
use leptos::prelude::*;
use wasm_bindgen::JsCast;

use super::state::State;
use super::{aria, Icon};
use crate::ui::format::stamp;
use crate::ui::icons;
use crate::analysis::journey::ChapterKind;
use crate::analysis::route::{route_index, Fix};
use crate::ui::routemap::{position, rotation, svg_point, Mode, RouteShape};

fn chapter_icon(k: ChapterKind) -> icons::Icon {
    match k {
        ChapterKind::Peak => icons::GAUGE,
        ChapterKind::Left => icons::ARROW_BEAR_LEFT,
        ChapterKind::Right => icons::ARROW_BEAR_RIGHT,
        ChapterKind::Stop => icons::PLAYER_PAUSE,
        ChapterKind::Lights => icons::TRAFFIC_LIGHTS,
        ChapterKind::Takeover => icons::STEERING_WHEEL,
    }
}

/// Downloads the route as `drive-YYYY-MM-DD.gpx`.
fn save(gpx: String, start_ms: f64) {
    let parts = js_sys::Array::of1(&gpx.into());
    let bag = web_sys::BlobPropertyBag::new();
    bag.set_type("application/gpx+xml");
    let Ok(blob) = web_sys::Blob::new_with_str_sequence_and_options(&parts, &bag) else {
        return;
    };
    let Ok(url) = web_sys::Url::create_object_url_with_blob(&blob) else {
        return;
    };
    let date: String = js_sys::Date::new(&start_ms.into())
        .to_iso_string()
        .as_string()
        .unwrap_or_default()
        .chars()
        .take(10)
        .collect();
    if let Some(a) = document()
        .create_element("a")
        .ok()
        .and_then(|a| a.dyn_into::<web_sys::HtmlAnchorElement>().ok())
    {
        a.set_href(&url);
        a.set_download(&format!("drive-{date}.gpx"));
        a.click();
    }
    set_timeout(
        move || drop(web_sys::Url::revoke_object_url(&url)),
        std::time::Duration::from_secs(10),
    );
}

#[component]
pub fn RouteMap(s: State) -> impl IntoView {
    let mode = RwSignal::new(Mode::Speed);
    let large = s.map_large;
    let hover = RwSignal::new(None::<usize>);
    let preview = RwSignal::new(None::<usize>);
    // Only the expanded replay inspector can show the complete route.
    // Fit the compact map to received fixes, including its scale and bounds.
    let count = Memo::new(move |_| {
        let through = if large.get() { f64::INFINITY } else { s.time.get() };
        s.drive.with(|d| d.route().partition_point(|p| p.time <= through))
    });
    let shape = Memo::new_owning(move |shown: Option<RouteShape>| {
        let n = count.get();
        s.drive.with(|d| {
            let route = &d.route()[..n];
            match shown.filter(|sh| sh.shows(route)) {
                Some(same) => (same, false),
                None => (RouteShape::new(route), true),
            }
        })
    });
    let end = Memo::new(move |_| {
        let n = count.get();
        s.drive.with(|d| d.route()[..n].last().copied())
    });
    let toggle = move || {
        hover.set(None);
        preview.set(None);
        large.update(|l| *l = !*l);
    };
    let route = move |i: usize| {
        s.drive
            .with(|d| d.route().get(i).copied())
            .unwrap_or_default()
    };
    let at = Memo::new(move |_| {
        let t = s.time.get();
        s.drive
            .with(|d| position(&d.route(), t).copied())
            .unwrap_or_default()
    });
    // The highlighted spot: a previewed highlight or the hovered point.
    let spot = Memo::new(move |_| {
        if let Some(c) = preview.get() {
            return s.drive.with(|d| {
                let t = d.chapters().get(c)?.time;
                let r = d.route();
                r.get(route_index(&r, t)?).copied()
            });
        }
        hover.get().map(route)
    });
    let focus_time = move || spot.get().map_or_else(|| s.time.get(), |p| p.time);
    let x = move |p: &Fix| shape.with(|sh| sh.projection.x(p.east));
    let y = move |p: &Fix| shape.with(|sh| sh.projection.y(p.north));
    let max = Memo::new(move |_| {
        let m = mode.get();
        s.drive.with(|d| {
            let peak = match m {
                Mode::Speed => d.speed().iter().fold(0f32, |a, (_, v)| a.max(v.abs())),
                Mode::Longitudinal => d.motion_peak().0,
                Mode::Lateral => d.motion_peak().1,
            };
            m.max(f64::from(peak))
        })
    });
    let metric = move |t: f64| -> Option<f64> {
        let m = mode.get();
        s.drive.with(|d| match m {
            Mode::Speed => d.speed_at(t).map(|v| f64::from(v.abs())),
            Mode::Longitudinal => d.motion_at(t).map(|v| f64::from(v.longitudinal)),
            Mode::Lateral => d.motion_at(t).map(|v| f64::from(v.lateral)),
        })
    };
    let nearest = move |e: &ev::MouseEvent| {
        let el: web_sys::Element = e.current_target()?.dyn_into().ok()?;
        let r = el.get_bounding_client_rect();
        let (px, py) = svg_point(
            (r.left(), r.top(), r.width(), r.height()),
            (e.client_x().into(), e.client_y().into()),
        );
        s.drive
            .with(|d| shape.with(|sh| sh.nearest(&d.route(), px, py)))
    };
    let active = Memo::new(move |_| {
        let t = s.time.get();
        s.drive.with(|d| {
            d.chapters()
                .iter()
                .rposition(|c| t >= c.time && t <= (c.time + 2.0).max(c.end))
        })
    });
    let target = Memo::new(move |_| {
        if !large.get() {
            return None;
        }
        let t = focus_time();
        s.drive.with(|d| d.target_at(t)).map(|(east, north)| Fix {
            east,
            north,
            ..Default::default()
        })
    });
    let remaining = move || {
        let t = focus_time();
        s.drive.with(|d| d.remaining_at(t))
    };
    let range = move || {
        let (tg, f) = (target.get()?, spot.get().unwrap_or_else(|| at.get()));
        Some((tg.east - f.east).hypot(tg.north - f.north))
    };

    view! {
        <Show when=move || end.get().is_some_and(|e| e.meters >= 1.0)>
            <aside class=move || if large.get() { "rp-route rp-expanded" } else { "rp-route" }>
                <button class="rp-route-title" aria-expanded=move || aria(large.get()) on:click=move |_| toggle()>
                    <Icon icon=icons::ROUTE size=17 />
                    "Drive route"
                    <span>{move || format!("{:.2} km", end.get().unwrap_or_default().meters / 1000.0)}</span>
                    {move || view! { <Icon icon=if large.get() { icons::MINIMIZE } else { icons::MAXIMIZE } size=16 /> }}
                </button>
                <div class="rp-map-layout">
                    <div class="rp-map-board">
                        <svg
                            class="rp-map"
                            viewBox="0 0 320 232"
                            aria-label="Recorded route, north up. Select a point to seek."
                            on:mousemove=move |e| hover.set(nearest(&e))
                            on:mouseleave=move |_| hover.set(None)
                            on:click=move |e| {
                                if let Some(i) = nearest(&e) {
                                    s.seek(route(i).time);
                                }
                            }
                        >
                            <Show
                                when=move || large.get()
                                fallback=move || {
                                    view! {
                                        <path d=move || shape.with(|sh| sh.path.clone()) stroke="#1363ed" fill="none" stroke-width="5" stroke-linecap="round" stroke-linejoin="round"></path>
                                    }
                                }
                            >
                                <g fill="none" stroke-width="3.8" stroke-linecap="round">
                                    <path d=move || shape.with(|sh| sh.path.clone()) stroke="white" stroke-width="6.5"></path>
                                    {move || {
                                        let (m, mx) = (mode.get(), max.get());
                                        s.drive
                                            .with(|d| shape.with(|sh| sh.trace(&d.route(), m, mx, metric)))
                                            .into_iter()
                                            .map(|(color, d)| view! { <path stroke=color d=d></path> })
                                            .collect_view()
                                    }}
                                </g>
                                {move || {
                                    s.drive.with(|d| {
                                        let r = d.route();
                                        d.chapters()
                                            .iter()
                                            .filter_map(|c| {
                                                let p = r.get(route_index(&r, c.time)?)?;
                                                if c.time - p.time > 0.5 {
                                                    return None;
                                                }
                                                let (time, title) = (c.time, format!("{} · {}", stamp(c.time), c.label));
                                                Some(view! {
                                                    <circle
                                                        cx=x(p)
                                                        cy=y(p)
                                                        r="3.5"
                                                        stroke="white"
                                                        stroke-width="1.3"
                                                        fill="#1c3355"
                                                        on:click=move |e| {
                                                            e.stop_propagation();
                                                            s.seek(time);
                                                        }
                                                    >
                                                        <title>{title}</title>
                                                    </circle>
                                                })
                                            })
                                            .collect_view()
                                    })
                                }}
                            </Show>
                            <text x="12" y="17" fill="#6f8196" font-size=move || if large.get() { "8" } else { "11" }>
                                "N ↑"
                            </text>
                            <circle cx=move || x(&route(0)) cy=move || y(&route(0)) r="5" stroke="white" stroke-width="2" fill="#0d1928"></circle>
                            <rect
                                display=move || if large.get() { "inline" } else { "none" }
                                x=move || x(&end.get().unwrap_or_default()) - 5.0
                                y=move || y(&end.get().unwrap_or_default()) - 5.0
                                width="10"
                                height="10"
                                fill="#182733"
                                stroke="#0d1928"
                                stroke-width="2"
                            ></rect>
                            <g transform=move || {
                                let a = at.get();
                                let t = s.time.get();
                                let course = s.drive.with(|d| d.compass_at(t));
                                format!(
                                    "translate({} {}) scale({}) rotate({})",
                                    x(&a),
                                    y(&a),
                                    if large.get() { 0.73 } else { 1.0 },
                                    rotation(course, f64::from(a.heading)),
                                )
                            }>
                                <circle r="12" fill="#176af6" stroke="#1363ed" stroke-width="1.5"></circle>
                                <path d="M8 0L-6 -6L-3 0L-6 6Z" fill="white"></path>
                            </g>
                            <Show when=move || target.get().is_some_and(|tg| { let (tx, ty) = (x(&tg), y(&tg)); tx > 8.0 && tx < 312.0 && ty > 8.0 && ty < 224.0 })>
                                <g pointer-events="none">
                                    <circle
                                        cx=move || x(&target.get().unwrap_or_default())
                                        cy=move || y(&target.get().unwrap_or_default())
                                        r="10"
                                        fill="none"
                                        stroke="#ca5605"
                                        stroke-width="2"
                                        stroke-dasharray="4 2"
                                    ></circle>
                                </g>
                            </Show>
                            <Show when=move || spot.with(Option::is_some)>
                                <g pointer-events="none">
                                    <circle cx=move || x(&spot.get().unwrap_or_default()) cy=move || y(&spot.get().unwrap_or_default()) r="15" fill="#176af630"></circle>
                                    <circle
                                        cx=move || x(&spot.get().unwrap_or_default())
                                        cy=move || y(&spot.get().unwrap_or_default())
                                        r="5"
                                        fill="white"
                                        stroke="#183454"
                                        stroke-width="2"
                                    ></circle>
                                </g>
                            </Show>
                        </svg>
                        <Show when=move || large.get()>
                            <Show when=move || s.drive.with(|d| d.has_motion())>
                                <div class="rp-map-modes">
                                    {Mode::ALL
                                        .map(|m| {
                                            view! {
                                                <button aria-pressed=move || aria(mode.get() == m) on:click=move |_| mode.set(m)>
                                                    {m.label()}
                                                </button>
                                            }
                                        })
                                        .collect_view()}
                                </div>
                            </Show>
                            <div class="rp-map-scale" data-mode=move || mode.get().key()>
                                <span>{move || mode.get().scale(max.get()).0}</span>
                                <i></i>
                                <span>{move || mode.get().scale(max.get()).1}</span>
                            </div>
                            <div class="rp-map-readout">
                                <b>{move || stamp(focus_time())}</b>
                                <span>{move || format!("{:.2} km", spot.get().unwrap_or_else(|| at.get()).meters / 1000.0)}</span>
                                <b>{move || mode.get().reading(metric(focus_time()))}</b>
                            </div>
                        </Show>
                    </div>
                    <Show when=move || large.get()>
                        <div class="rp-moments">
                            <div class="rp-moment-title">
                                "Drive highlights "
                                <span>{move || s.drive.with(|d| d.chapters().len())}</span>
                            </div>
                            <Show when=move || range().is_some() || remaining().is_some()>
                                <div class="rp-target">
                                    {move || remaining().map(|r| view! { <div>{format!("Est. route remaining · {} m", r.round())}</div> })}
                                    {move || range().map(|r| view! { <div>{format!("Inferred target · {} m straight-line", r.round())}</div> })}
                                </div>
                            </Show>
                            <Show when=move || s.drive.with(|d| d.chapters().is_empty())>
                                <p>"Click the route to seek."</p>
                            </Show>
                            {move || {
                                s.drive.with(|d| {
                                    d.chapters()
                                        .iter()
                                        .enumerate()
                                        .map(|(i, c)| {
                                            let peak = (c.kind == ChapterKind::Peak).then(|| d.speed_at(c.time)).flatten();
                                            let label = match peak {
                                                Some(v) => format!("{} · {:.0} km/h", c.label, v.abs()),
                                                None => c.label.clone(),
                                            };
                                            let time = c.time;
                                            view! {
                                                <button
                                                    aria-current=move || (active.get() == Some(i)).then_some("time")
                                                    on:mouseenter=move |_| preview.set(Some(i))
                                                    on:mouseleave=move |_| preview.set(None)
                                                    on:focus=move |_| preview.set(Some(i))
                                                    on:blur=move |_| preview.set(None)
                                                    on:click=move |_| {
                                                        preview.set(None);
                                                        s.seek(time);
                                                    }
                                                >
                                                    <Icon icon=chapter_icon(c.kind) size=16 />
                                                    <b>{label}</b>
                                                    <span>{stamp(time)}</span>
                                                </button>
                                            }
                                        })
                                        .collect_view()
                                })
                            }}
                        </div>
                    </Show>
                </div>
                <div class="rp-map-actions">
                    <button on:click=move |_| s.seek(0.0)>"Start"</button>
                    <span>
                        {move || {
                            if large.get() {
                                "Pick a highlight or click the route".to_string()
                            } else if let Some(h) = hover.get() {
                                format!("Jump to {}", stamp(route(h).time))
                            } else {
                                format!("{:.2} km driven", at.get().meters / 1000.0)
                            }
                        }}
                    </span>
                    <button on:click=move |_| s.seek(s.drive.with_untracked(|d| d.duration()))>"End"</button>
                    <Show when=move || large.get()>
                        <button class="rp-view-3d" on:click=move |_| toggle()>
                            <Icon icon=icons::BOX size=16 />
                            "Show in 3D"
                        </button>
                        <button
                            on:click=move |_| s.drive.with_untracked(|d| save(d.gpx(), d.start_ms()))
                            title="Includes GPS coordinates and timestamps"
                        >
                            <Icon icon=icons::DOWNLOAD size=16 />
                            "Save GPX"
                        </button>
                    </Show>
                </div>
            </aside>
        </Show>
    }
}
