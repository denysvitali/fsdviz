//! EGL uses the default X display. The controller retains the offscreen
//! window and waits for this process to exit before destroying its XID.
use raw_window_handle::{
    DisplayHandle, HandleError, HasDisplayHandle, HasWindowHandle, WindowHandle, XlibDisplayHandle, XlibWindowHandle,
};

#[derive(Clone, Copy, Debug)]
pub struct Window {
    pub xid: u32,
    pub width: u32,
    pub height: u32,
}

impl HasDisplayHandle for Window {
    fn display_handle(&self) -> Result<DisplayHandle<'_>, HandleError> {
        // SAFETY: None selects EGL_DEFAULT_DISPLAY. No borrowed Xlib pointer.
        Ok(unsafe { DisplayHandle::borrow_raw(XlibDisplayHandle::new(None, 0).into()) })
    }
}

impl HasWindowHandle for Window {
    fn window_handle(&self) -> Result<WindowHandle<'_>, HandleError> {
        // SAFETY: the parent owns this XID on DISPLAY for our lifetime.
        Ok(unsafe { WindowHandle::borrow_raw(XlibWindowHandle::new(self.xid.into()).into()) })
    }
}

// QtCar re-discovers the stock window by name. The controller normally
// resets the title in its handoff defer. Keep an independent connection
// for the small interval in which the controller could die mid-handoff.
use std::sync::{Arc, Once};
use x11rb::{
    connection::Connection,
    protocol::{
        xproto::{AtomEnum, ChangeWindowAttributesAux, ConnectionExt, EventMask, PropMode},
        Event,
    },
    rust_connection::RustConnection,
    wrapper::ConnectionExt as _,
};

pub struct Guard {
    display: RustConnection,
    stock: u32,
    standby: String,
    title: String,
    once: Once,
}

impl Guard {
    pub fn arm(window: Window, stock: u32, standby: String, title: String) -> Result<Arc<Self>, String> {
        let (display, _) = x11rb::connect(None).map_err(|e| e.to_string())?;
        let events = ChangeWindowAttributesAux::new().event_mask(EventMask::STRUCTURE_NOTIFY);
        display
            .change_window_attributes(window.xid, &events)
            .map_err(|e| e.to_string())?
            .check()
            .map_err(|e| e.to_string())?;
        let guard = Arc::new(Self { display, stock, standby, title, once: Once::new() });
        let watcher = guard.clone();
        std::thread::spawn(move || {
            while let Ok(ev) = watcher.display.wait_for_event() {
                if matches!(ev, Event::DestroyNotify(e) if e.window == window.xid) {
                    break;
                }
            }
            watcher.restore();
            std::process::exit(1);
        });
        Ok(guard)
    }

    // The input pipe can close before the X11 destroy event arrives.
    pub fn restore(&self) {
        self.once.call_once(|| {
            if let Err(e) = self.recover() {
                eprintln!("Stock window recovery: {e}");
            }
        });
    }

    fn recover(&self) -> Result<(), Box<dyn std::error::Error>> {
        let d = &self.display;
        let w = self.stock;
        let prop = d.get_property(false, w, AtomEnum::WM_NAME, AtomEnum::ANY, 0, 128)?.reply()?;
        if prop.bytes_after != 0 || prop.format != 8 || prop.value != self.standby.as_bytes() {
            return Ok(());
        }
        d.change_property8(PropMode::REPLACE, w, AtomEnum::WM_NAME, AtomEnum::STRING, self.title.as_bytes())?.check()?;
        let g = d.get_geometry(w)?.reply()?;
        d.reparent_window(w, g.root, g.x, g.y)?.check()?;
        Ok(())
    }
}
