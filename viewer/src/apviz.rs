//! Private subprocess of the controller. No launcher, HTTP server or input devices.
use fsd_viewer::{render::x11::{Guard, Window}, scenery::Google, ui::native};

fn main() -> Result<(), String> {
    let mut args = std::env::args().skip(1);
    let mut number = || args.next().and_then(|s| s.parse::<u32>().ok()).filter(|&n| n > 0).ok_or("Missing window geometry");
    let window = Window { xid: number()?, width: number()?, height: number()? };
    let model = args.next().ok_or("Missing model")?;
    let finish = args.next().ok_or("Missing finish")?;
    let mode = args.next().ok_or("Missing mode")?;
    if matches!(mode.as_str(), "--benchmark-day" | "--benchmark-night") {
        // There is no stock XID or window title in benchmark mode.
        let start = args.next().map(|v| v.parse::<i64>()).transpose().map_err(|_| "Invalid recording offset")?;
        if start.is_some_and(|ns| ns < 0) || args.next().is_some() {
            return Err("Invalid benchmark arguments".into());
        }
        return native::benchmark(window, &model, &finish, mode == "--benchmark-night", start);
    }
    let stock = mode.parse().map_err(|_| "Invalid stock window")?;
    let standby = args.next().ok_or("Missing standby title")?;
    let title = args.next().ok_or("Missing stock title")?;
    // The controller passes --scenery once it answers tile requests, and
    // --google when it holds a usable Google key.
    let scenery = match args.next().as_deref() {
        None => None,
        Some("--scenery") => Some(match args.next().as_deref() {
            None => Google::Off,
            Some("--google") => Google::On,
            Some(_) => return Err("Invalid arguments".into()),
        }),
        Some(_) => return Err("Invalid arguments".into()),
    };
    if args.next().is_some() {
        return Err("Invalid arguments".into());
    }
    let guard = Guard::arm(window, stock, standby, title)?;
    let result = native::run(window, &model, &finish, scenery);
    guard.restore();
    result
}
