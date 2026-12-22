//! Layers → Aerial imagery: nudge the photo onto the road by hand, on
//! top of the automatic road snap (docs/scenery.md § Road snap).
//! Kept per recording in local storage.
use leptos::prelude::*;

use super::state::State;
use crate::scenery::snap::Nudge;

const STEP: f64 = 0.25;
const TURN: f64 = 0.25_f64 * std::f64::consts::PI / 180.0;

fn key(start_ms: f64) -> String {
    format!("tc-imagery-nudge:{}", start_ms as i64)
}

fn storage() -> Option<web_sys::Storage> {
    window().local_storage().ok().flatten()
}

/// Applies the opened recording's saved nudge, whether or not the
/// Layers panel is open. Mount once per player.
pub fn restore(s: State) {
    Effect::new(move |_| {
        let k = key(s.drive.with(|d| d.start_ms()));
        let saved = storage().and_then(|st| st.get_item(&k).ok().flatten()).and_then(|v| Nudge::parse(&v));
        crate::scenery::set_nudge(saved.unwrap_or_default());
    });
}

#[component]
pub fn ImageryNudge(s: State) -> impl IntoView {
    let nudge = RwSignal::new(crate::scenery::nudge());
    let apply = move |n: Nudge| {
        nudge.set(n);
        crate::scenery::set_nudge(n);
        if let Some(st) = storage() {
            let k = key(s.drive.with_untracked(|d| d.start_ms()));
            let _ = if n == Nudge::default() { st.remove_item(&k) } else { st.set_item(&k, &n.to_string()) };
        }
    };
    let auto = RwSignal::new(crate::scenery::auto_snap());
    if let Ok(handle) = set_interval_with_handle(move || auto.set(crate::scenery::auto_snap()), std::time::Duration::from_millis(500)) {
        on_cleanup(move || handle.clear());
    }
    let step = move |right: f64, forward: f64, yaw: f64| {
        move |_| {
            let n = nudge.get_untracked();
            apply(Nudge { right: n.right + right, forward: n.forward + forward, yaw: n.yaw + yaw }.bounded());
        }
    };
    let row = "display:flex;flex-wrap:wrap;align-items:center;gap:2px";
    view! {
        <div role="group" aria-label="Imagery offset" style=row>
            <small>"Offset"</small>
            <button title="Move imagery left" aria-label="Move imagery left" on:click=step(-STEP, 0.0, 0.0)>"←"</button>
            <button title="Move imagery right" aria-label="Move imagery right" on:click=step(STEP, 0.0, 0.0)>"→"</button>
            <button title="Move imagery forward" aria-label="Move imagery forward" on:click=step(0.0, STEP, 0.0)>"↑"</button>
            <button title="Move imagery back" aria-label="Move imagery back" on:click=step(0.0, -STEP, 0.0)>"↓"</button>
            <button title="Turn imagery left" aria-label="Turn imagery left" on:click=step(0.0, 0.0, TURN)>"↺"</button>
            <button title="Turn imagery right" aria-label="Turn imagery right" on:click=step(0.0, 0.0, -TURN)>"↻"</button>
            <button title="Reset imagery offset" on:click=move |_| apply(Nudge::default())>"Reset"</button>
        </div>
        <small>
            {move || {
                let n = nudge.get();
                (n != Nudge::default()).then(|| format!("Manual {:+.2} m right · {:+.2} m ahead · {:+.2}° · ", n.right, n.forward, n.yaw.to_degrees()))
            }}
            {move || {
                let a = auto.get();
                if a.confidence < 0.05 && a.right == 0.0 {
                    "Auto snap: no clear road".to_string()
                } else {
                    format!("Auto snap {:+.2} m right · {:+.2}° · {:.0} %", a.right, a.yaw.to_degrees(), a.confidence * 100.0)
                }
            }}
        </small>
    }
}
