//! Pointer input on the canvas. Listeners are removed when the handle drops.
//!
//! - [`attach_car`]: the car's AP pane gestures. One finger or the mouse
//!   rotates, a pinch or the wheel zooms, a double tap restores the live
//!   framing, no pan. After release in Park, [`CarInput::step`] eases back to the preset.
//!   Single taps are the replay player's (ui/chrome.rs, its own `Gesture`).
//! - [`attach`]: three.js OrbitControls for the replay presets. Left drag
//!   or one finger turns, right/shift drag or two fingers pan, the wheel
//!   or a pinch zooms.
//!
//! Gesture state and limits live in `render/touch.rs` (natively tested).
use crate::render::renderer::Renderer;
use crate::render::touch::{Gesture, ParkSettle, Tap};
use std::cell::RefCell;
use std::rc::Rc;
use wasm_bindgen::prelude::*;
use wasm_bindgen::JsCast;
use web_sys::{HtmlCanvasElement, PointerEvent, WheelEvent};

type Listener = Closure<dyn FnMut(web_sys::Event)>;

/// Registered canvas listeners, removed on drop.
struct Listeners {
    canvas: HtmlCanvasElement,
    listeners: Vec<(&'static str, Listener)>,
}

impl Listeners {
    fn add(canvas: &HtmlCanvasElement, mut listeners: Vec<(&'static str, Listener)>) -> Self {
        // The page must not scroll, zoom or open a menu under the gestures.
        let _ = canvas.style().set_property("touch-action", "none");
        listeners.push(("contextmenu", Closure::new(|e: web_sys::Event| e.prevent_default())));
        let options = web_sys::AddEventListenerOptions::new();
        options.set_passive(false);
        for (name, listener) in &listeners {
            let _ = canvas.add_event_listener_with_callback_and_add_event_listener_options(
                name,
                listener.as_ref().unchecked_ref(),
                &options,
            );
        }
        Self { canvas: canvas.clone(), listeners }
    }
}

impl Drop for Listeners {
    fn drop(&mut self) {
        for (name, listener) in &self.listeners {
            let _ = self.canvas.remove_event_listener_with_callback(name, listener.as_ref().unchecked_ref());
        }
    }
}

fn pointer(e: web_sys::Event) -> PointerEvent {
    e.unchecked_into()
}

/// Wheel delta in pixels (Firefox reports lines or pages).
fn wheel_pixels(e: &WheelEvent) -> f32 {
    let scale = match e.delta_mode() {
        1 => 16.0,
        2 => 400.0,
        _ => 1.0,
    };
    (e.delta_y() * scale) as f32
}

/// Pointer down with capture, shared by both input styles.
fn press(canvas: &HtmlCanvasElement, gesture: &mut Gesture, e: &PointerEvent) {
    let _ = canvas.set_pointer_capture(e.pointer_id());
    gesture.down(e.pointer_id(), e.offset_x() as f32, e.offset_y() as f32, e.time_stamp());
}

pub struct OrbitInput {
    _listeners: Listeners,
}

/// Feeds pointer and wheel input on `canvas` to the renderer's orbit.
pub fn attach(canvas: &HtmlCanvasElement, renderer: Rc<RefCell<Renderer>>) -> OrbitInput {
    let gesture = Rc::new(RefCell::new(Gesture::default()));
    let mut listeners: Vec<(&'static str, Listener)> = Vec::new();

    let g = gesture.clone();
    let target = canvas.clone();
    listeners.push((
        "pointerdown",
        Closure::new(move |e: web_sys::Event| {
            let e = pointer(e);
            let mut g = g.borrow_mut();
            press(&target, &mut g, &e);
            g.pan = e.button() == 2 || e.shift_key() || e.ctrl_key() || e.meta_key();
        }),
    ));

    let g = gesture.clone();
    let r = renderer.clone();
    listeners.push((
        "pointermove",
        Closure::new(move |e: web_sys::Event| {
            let e = pointer(e);
            let mut g = g.borrow_mut();
            let Some(m) = g.moved(e.pointer_id(), e.offset_x() as f32, e.offset_y() as f32) else { return };
            let pan = g.pan;
            let Ok(mut r) = r.try_borrow_mut() else { return };
            r.orbit(|orbit, lens, height| {
                if m.fingers >= 2 {
                    let (spread, new_spread) = m.spread;
                    if spread > 0.0 && new_spread > 0.0 {
                        orbit.dolly(spread / new_spread);
                    }
                    orbit.pan(m.dx, m.dy, height, lens.fov_y());
                } else if pan {
                    orbit.pan(m.dx, m.dy, height, lens.fov_y());
                } else {
                    orbit.rotate(m.dx, m.dy, height);
                }
            });
        }),
    ));

    for name in ["pointerup", "pointercancel"] {
        let g = gesture.clone();
        listeners.push((name, Closure::new(move |e: web_sys::Event| g.borrow_mut().cancel(pointer(e).pointer_id()))));
    }

    listeners.push((
        "wheel",
        Closure::new(move |e: web_sys::Event| {
            let e: WheelEvent = e.unchecked_into();
            e.prevent_default();
            let dy = wheel_pixels(&e);
            if let Ok(mut r) = renderer.try_borrow_mut() {
                r.orbit(|orbit, _, _| orbit.wheel(dy));
            }
        }),
    ));
    OrbitInput { _listeners: Listeners::add(canvas, listeners) }
}

#[derive(Default)]
struct Car {
    gesture: Gesture,
    settle: ParkSettle,
}

/// The car's touch controls. Call [`CarInput::step`] once per animation frame.
pub struct CarInput {
    _listeners: Listeners,
    car: Rc<RefCell<Car>>,
    renderer: Rc<RefCell<Renderer>>,
}

impl CarInput {
    /// Advances the Park ease-back to `now` (performance.now() ms, the
    /// pointer events' clock). Returns whether this frame needs drawing:
    /// a finger is down or the return was pending or running. The frame
    /// after the return ends is the first to answer false.
    pub fn step(&self, now: f64) -> bool {
        let Ok(mut car) = self.car.try_borrow_mut() else { return true };
        let Ok(mut r) = self.renderer.try_borrow_mut() else { return true };
        let Car { gesture, settle } = &mut *car;
        let active = gesture.held() || settle.returning();
        r.settle_park(settle, now);
        active
    }
}

/// Feeds the car's gestures on `canvas` to the renderer's live camera,
/// as the native AP pane does with the panel's touches.
pub fn attach_car(canvas: &HtmlCanvasElement, renderer: Rc<RefCell<Renderer>>) -> CarInput {
    let car = Rc::new(RefCell::new(Car::default()));
    let mut listeners: Vec<(&'static str, Listener)> = Vec::new();

    let c = car.clone();
    let target = canvas.clone();
    listeners.push((
        "pointerdown",
        Closure::new(move |e: web_sys::Event| {
            let mut c = c.borrow_mut();
            press(&target, &mut c.gesture, &pointer(e));
            c.settle.hold();
        }),
    ));

    let c = car.clone();
    let r = renderer.clone();
    listeners.push((
        "pointermove",
        Closure::new(move |e: web_sys::Event| {
            let e = pointer(e);
            let Some(m) = c.borrow_mut().gesture.moved(e.pointer_id(), e.offset_x() as f32, e.offset_y() as f32) else {
                return;
            };
            let Ok(mut r) = r.try_borrow_mut() else { return };
            r.orbit(|orbit, _, height| {
                if m.fingers >= 2 {
                    if let Some(factor) = m.pinch() {
                        orbit.dolly(factor);
                    }
                } else {
                    // Same scale as the native pane's panel-pixel drags.
                    orbit.rotate(m.dx, m.dy, height);
                }
            });
        }),
    ));

    for name in ["pointerup", "pointercancel"] {
        let c = car.clone();
        let r = renderer.clone();
        listeners.push((
            name,
            Closure::new(move |e: web_sys::Event| {
                let e = pointer(e);
                let mut c = c.borrow_mut();
                let reset = if name == "pointerup" {
                    c.gesture.up(e.pointer_id(), e.time_stamp()) == Tap::Double
                } else {
                    c.gesture.cancel(e.pointer_id());
                    false
                };
                if reset {
                    c.settle.cancel();
                    if let Ok(mut r) = r.try_borrow_mut() {
                        let view = r.camera.view();
                        r.reset_live(view);
                    }
                } else if !c.gesture.held() {
                    c.settle.release(e.time_stamp());
                }
            }),
        ));
    }

    let c = car.clone();
    let r = renderer.clone();
    listeners.push((
        "wheel",
        Closure::new(move |e: web_sys::Event| {
            let e: WheelEvent = e.unchecked_into();
            e.prevent_default();
            let dy = wheel_pixels(&e);
            if let Ok(mut r) = r.try_borrow_mut() {
                r.orbit(|orbit, _, _| orbit.wheel(dy));
            }
            // Each notch is a short hold: Park returns after the last one.
            let mut c = c.borrow_mut();
            if !c.gesture.held() {
                c.settle.hold();
                c.settle.release(e.time_stamp());
            }
        }),
    ));
    CarInput { _listeners: Listeners::add(canvas, listeners), car, renderer }
}
