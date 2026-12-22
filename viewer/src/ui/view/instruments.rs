//! Motion telemetry (Instruments.tsx): steering wheel, indicators and the
//! g-g plot with a 1.7 s trail; expands to the readings.
use leptos::prelude::*;

use super::state::State;
use super::{aria, Icon};
use crate::ui::format::{heading, signed, steering};
use crate::ui::icons;
use crate::log::model::Indicator;

/// Acceleration as a fraction of the plot radius (half a g).
fn clamp(g: f32) -> f64 {
    (f64::from(g) / 4.905).clamp(-1.0, 1.0)
}

#[component]
pub fn Instruments(s: State, ego_lamps: RwSignal<Option<Indicator>>) -> impl IntoView {
    let arrow = move |side: Indicator, icon| {
        view! {
            <span class="rp-lamp" role="img"
                aria-label=format!("{} turn signal", side.as_str())
                data-lit=move || aria(crate::analysis::traffic_body::lamp_lit(ego_lamps.get(), side))
            >
                <Icon icon size=22 />
            </span>
        }
    };
    let expanded = RwSignal::new(false);
    let motion = Memo::new(move |_| {
        let t = s.time.get();
        s.drive.with(|d| d.motion_at(t))
    });
    let nav = Memo::new(move |_| {
        let t = s.time.get();
        s.drive.with(|d| d.log().nav_states.sample(t).copied())
    });
    let m = move || motion.get().unwrap_or_default();
    // 24 fixed dots updated in place, hidden where motion is missing.
    let trail = Memo::new(move |_| {
        let t = s.time.get();
        s.drive.with(|d| {
            (0..24)
                .map(|i| {
                    d.motion_at(t - f64::from(23 - i) * 0.075)
                        .map(|v| (-23.0 * clamp(v.lateral), -23.0 * clamp(v.longitudinal)))
                })
                .collect::<Vec<_>>()
        })
    });
    let dots = move || {
        (0..24usize)
            .map(|i| {
                let at = move || trail.with(|tr| tr[i]);
                view! {
                    <circle
                        cx=move || at().map_or(0.0, |p| p.0)
                        cy=move || at().map_or(0.0, |p| p.1)
                        r=if i == 23 { "3.6" } else { "1.9" }
                        fill="#1366ee"
                        opacity=(i + 1) as f64 / 24.0
                        display=move || at().is_none().then_some("none")
                    ></circle>
                }
            })
            .collect_view()
    };
    let course = Memo::new(move |_| {
        let t = s.time.get();
        s.drive.with(|d| d.compass_at(t))
    });
    view! {
        <Show when=move || motion.with(Option::is_some) || nav.with(Option::is_some)>
            <div class="rp-inst">
                <Show when=move || motion.with(Option::is_some)>
                <button
                    class="rp-inst-summary"
                    aria-expanded=move || aria(expanded.get())
                    aria-label="Motion telemetry"
                    on:click=move |_| expanded.update(|e| *e = !*e)
                >
                    <div class="rp-steer">
                        <div class="rp-wheel">
                            {arrow(Indicator::Left, icons::ARROW_BIG_LEFT_FILLED)}
                            <Icon icon=icons::STEERING_WHEEL size=31 stroke=1.7 {..} style=move || format!("transform: rotate({}deg);", m().steering) />
                            {arrow(Indicator::Right, icons::ARROW_BIG_RIGHT_FILLED)}
                        </div>
                        <b>{move || steering(f64::from(m().steering))}</b>
                    </div>
                    <div class="rp-load">
                        <svg width="52" height="52" viewBox="-26 -26 52 52" fill="none" aria-label="Acceleration, half a g per radius">
                            <g stroke="#ccd9ea" stroke-width=".9">
                                <circle r="23"></circle>
                                <circle r="12"></circle>
                                <path d="M-26 0H26M0 -26V26"></path>
                            </g>
                            {dots()}
                        </svg>
                        <b>{move || format!("{:.2} g", f64::from(m().longitudinal).hypot(f64::from(m().lateral)) / 9.81)}</b>
                    </div>
                    <Icon icon=icons::CHEVRON_DOWN size=13 />
                </button>
                </Show>
                // Keep active manoeuvres, aborts and unknowns visible.
                // Routine availability belongs in the expanded readings.
                <Show when=move || nav.get().is_some_and(|n| expanded.get() || motion.get().is_none()
                    || n.behavior != 0 || n.status != 0 || n.lane_change > 10)>
                    <div class="rp-maneuver" title="Recorded APE state · 9.1 / 9.2 / 9.18">
                        <b>"Lane change"</b>
                        {move || nav.get().map(crate::ui::format::maneuver)}
                    </div>
                </Show>
                <Show when=move || expanded.get() && motion.with(Option::is_some)>
                    <dl>
                        <dt>"Longitudinal"</dt>
                        <dd>{move || format!("{} m/s²", signed(f64::from(m().longitudinal)))}</dd>
                        <dt>"Lateral"</dt>
                        <dd>{move || format!("{} m/s²", signed(f64::from(m().lateral)))}</dd>
                        <dt>"Yaw rate"</dt>
                        <dd>{move || format!("{}°/s", signed(f64::from(m().yaw_rate).to_degrees()))}</dd>
                        <Show when=move || course.with(Option::is_some)>
                            <dt>"Heading"</dt>
                            <dd>{move || course.get().map(|c| heading(f64::from(c)))}</dd>
                        </Show>
                        <dt>"Turn signal"</dt>
                        <dd>{move || m().indicator.map_or("off", Indicator::as_str)}</dd>
                    </dl>
                    <SignalJumps s traffic=false />
                    <SignalJumps s traffic=true />
                </Show>
            </div>
        </Show>
    }
}

#[component]
fn SignalJumps(s: State, traffic: bool) -> impl IntoView {
    let (label, target) = if traffic { ("Traffic", "traffic turn signal") } else { ("Your car", "turn signal") };
    let jumps = Memo::new(move |_| {
        let t = s.time.get();
        s.drive.with(|d| if traffic { d.traffic_turns().adjacent(t) } else { d.adjacent_signals(t) })
    });
    let button = move |i: usize, action: &'static str, icon| {
        let title = format!("{action} {target}");
        view! {
            <button aria-label=title.clone() title=title
                disabled=move || jumps.get()[i].is_none()
                on:click=move |_| {
                    if let Some(at) = jumps.get_untracked()[i] { s.seek(at); }
                }
            >
                <Icon icon=icon size=16 />
            </button>
        }
    };
    view! {
        <Show when=move || jumps.get() != [None; 2]>
            <div class="rp-turn-jumps" data-traffic=aria(traffic)>
                {button(0, "Previous", icons::CHEVRON_LEFT)}
                {label}
                {button(1, "Next", icons::CHEVRON_RIGHT)}
            </div>
        </Show>
    }
}
