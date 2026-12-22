//! Layers → Aerial imagery → Google (docs/scenery.md § Google): your
//! own Map Tiles API key over the built-in one, the daily cap and today's
//! usage. Google is the imagery whenever a key works. Local storage only; the
//! key is never shown again, only its last four characters.
use leptos::prelude::*;

use crate::scenery::google::{self, last4, Settings};

#[component]
pub fn GoogleImagery() -> impl IntoView {
    let settings = RwSignal::new(google::settings());
    let status = RwSignal::new(google::status());
    if let Ok(handle) = set_interval_with_handle(move || status.set(google::status()), std::time::Duration::from_millis(500)) {
        on_cleanup(move || handle.clear());
    }
    let draft = RwSignal::new(String::new());
    let apply = move |f: &dyn Fn(&mut Settings)| {
        let mut s = settings.get_untracked();
        f(&mut s);
        google::set_settings(s.clone());
        settings.set(s);
    };
    let save_key = move |_| {
        let key = draft.get_untracked().trim().to_string();
        draft.set(String::new());
        if !key.is_empty() {
            apply(&|s| s.key.clone_from(&key));
        }
    };
    let row = "display:flex;flex-wrap:wrap;align-items:center;gap:4px";
    let in_use = move || {
        settings.with(|s| match s.active() {
            Some((key, origin)) => format!("{} {}", origin.label(), last4(key)),
            None => "no key".to_string(),
        })
    };
    let line = move || {
        let st = status.get();
        let cap = settings.with(|s| s.cap);
        match (settings.with(|s| s.active().is_none()), st.reason) {
            (true, _) => "No Google key: SWISSIMAGE and Esri".to_string(),
            (false, Some(why)) => format!("Google off: {why}. Using SWISSIMAGE and Esri."),
            (false, None) => format!("Google: {} / {cap} tiles today", st.today),
        }
    };
    view! {
        <div role="group" aria-label="Google API key" style=row>
            <input type="password" autocomplete="off" spellcheck="false" aria-label="Google API key"
                placeholder=move || format!("Google API key ({})", in_use())
                prop:value=move || draft.get()
                on:input=move |e| draft.set(event_target_value(&e)) />
            <button on:click=save_key disabled=move || draft.with(|d| d.trim().is_empty())>"Save"</button>
            <Show when=move || settings.with(|s| !s.key.is_empty())>
                <button title="Forget your key (the built-in one, if any, takes over)"
                    on:click=move |_| apply(&|s| s.key.clear())>"Clear"</button>
            </Show>
        </div>
        <div role="group" aria-label="Google daily cap" style=row>
            <label title="Tiles per day (UTC); beyond, the free sources until tomorrow">
                "Daily cap"
                <input type="number" min="1" max="1000000" step="100" style="width:7em"
                    prop:value=move || settings.with(|s| s.cap.to_string())
                    on:change=move |e| {
                        if let Ok(cap) = event_target_value(&e).trim().parse::<u32>() {
                            apply(&|s| s.cap = cap.clamp(1, 1_000_000));
                        }
                    } />
            </label>
        </div>
        <small role="status">{line} " · " {in_use}</small>
    }
}
