use super::*;

pub(super) fn gps<S: Sink>(log: &mut Log, time: f64, b: &[u8], t: &Table, s: &mut S) -> Option<()> {
    let nav = NavState {
        behavior: t.u8(1),
        status: t.u8(2),
        lane_change: t.u8(18),
        reason: t.u8(63),
        counter: t.u32(55),
    };
    log.nav_states.push(time, nav);
    if S::ON && t.has(18) {
        match crate::log::fields::label("9", 18, nav.lane_change as u16) {
            Some(name) => s.text("Auto lane change", name),
            None => s.num("Auto lane change", nav.lane_change),
        }
    }
    // QtCar's intervention counter also increases without disengaging FSD.
    const REASONS: [&str; 6] = ["NONE", "STALK", "BRAKE", "STEERING", "ACCELERATOR", "AUTOPILOT_STACK_SWITCH"];
    s.num("Intervention count", nav.counter);
    let reason = nav.reason;
    match REASONS.get(reason as usize) {
        Some(name) => s.text("Last intervention", name),
        None => s.num("Last intervention", reason),
    }
    if t.has(47) {
        s.num("Raw state 9.47", t.u8(47));
    }
    let n52 = t.str(52).filter(|v| !v.is_empty());
    let n53 = t.str(53).filter(|v| !v.is_empty());
    let present = n52.is_some() || n53.is_some();
    if present || log.notices.last().is_some_and(|(_, last)| !last.is_empty()) {
        let notice = match (n52, n53) {
            (Some(a), Some(b)) => format!("{a}\n{b}"),
            (Some(a), None) | (None, Some(a)) => a.to_string(),
            (None, None) => String::new(),
        };
        if present {
            s.text("Notice", &notice);
        }
        log.notices.push(time, notice);
    }
    let Some(p) = t.field(26).filter(|&p| p + 16 <= b.len()) else {
        return (present || [1, 2, 18, 47, 55, 63].iter().any(|&i| t.has(i))).then_some(());
    };
    let h = t.field(27);
    let (lat, lon) = (t.f64_at(p)?, t.f64_at(p + 8)?);
    let heading = match h {
        Some(h) => t.f32_raw_at(h)?,
        None => f32::NAN,
    };
    let remaining = match t.field(5) {
        Some(q) => Some(t.f32_raw_at(q)?),
        None => None,
    };
    let mut events = vec![];
    if t.has(19) {
        let (start, count) = t.vector(19, 8, 512)?;
        for j in 0..count {
            let (code, value) = (t.u32_at(start + 8 * j)?, t.f32_raw_at(start + 8 * j + 4)?);
            if S::ON {
                events.extend([code as f64, value as f64]);
            }
        }
    }
    let mode = if t.has(54) { t.name(54)? } else { Default::default() };
    let stamp = if t.has(14) { t.name(14)? } else { Default::default() };
    add_fix(&mut log.route, time, lat, lon, heading);
    if let Some(r) = remaining.filter(|r| *r >= 0.0 && r.is_finite()) {
        log.remaining.push(time, r);
    }
    let f20 = t.or_zero(20, Table::i32_at)?;
    s.nums("Position (rad)", &[lat, lon]);
    if h.is_some() {
        s.num("Heading (rad)", heading);
    }
    if let Some(r) = remaining {
        s.num("Est. route remaining (m)", r);
    }
    if !mode.is_empty() {
        s.text("Mode", &mode);
    }
    if !stamp.is_empty() {
        s.text("Clock", &stamp);
    }
    s.nums("Field 19 · code / value", &events);
    s.nums("Codes 17 / 18 / 20", &[t.u8(17) as f64, t.u8(18) as f64, f20 as f64]);
    s.nums_with("Codes 30–34", || (30..=34).map(|j| t.u8(j) as f64).collect());
    s.nums("Codes 64 / 65", &[t.u8(64) as f64, t.u8(65) as f64]);
    Some(())
}

pub(super) fn destination<S: Sink>(log: &mut Log, time: f64, t: &Table, s: &mut S) -> Option<()> {
    // QtCar reads two independent poses. Agreement is a map heuristic.
    let pose = |j| {
        let Some(p) = t.field(j) else { return Some(None) };
        if p + 20 > t.p + t.inline_size()? {
            return None;
        }
        let (lat, lon) = (t.f64_at(p)?, t.f64_at(p + 8)?);
        if !(lat.abs() <= 90.0 && lon.abs() <= 180.0 && (lat != 0.0 || lon != 0.0)) {
            return None;
        }
        Some(Some([lat, lon, t.f32_at(p + 16)? as f64]))
    };
    let (pin, preferred) = (pose(9)?, pose(13)?);
    if pin.is_none() && preferred.is_none() {
        return None;
    }
    if let Some(v) = pin {
        s.nums("Parking pin (°, °, ENU rad)", &v);
    }
    if let Some(v) = preferred {
        s.nums("Preferred parking (°, °, ENU rad)", &v);
    }
    if t.has(0) {
        let selected = t.child(0)?;
        s.nums("Selected primary / secondary", &[selected.u8(0) as f64, selected.u8(1) as f64]);
    }
    s.nums("Selection reasons / UI state", &[t.u8(3) as f64, t.u8(4) as f64, t.u8(5) as f64]);
    let mut requests = [0.0; 3];
    for (j, value) in (6..=8).zip(&mut requests) {
        if t.has(j) {
            *value = t.child(j)?.u8(0) as f64;
        }
    }
    s.nums("History write requests · general / behavior / pose", &requests);
    if t.has(12) {
        s.num("Show all supported types", t.u8(12));
    }
    for (j, label) in [
        (1, "Available primary"),
        (2, "Available secondary"),
        (10, "Supported primary"),
        (11, "Supported secondary"),
    ] {
        if t.has(j) {
            let codes = t.bytes(j, 256)?;
            s.value(label, || Value::U8(codes.to_vec()));
        }
    }
    if let Some([lat, lon, _]) = pin {
        let target = LatLon { lat: lat.to_radians(), lon: lon.to_radians() };
        // A pin can persist after navigation ends. Only use a lone pin
        // while a recent route estimate could actually reach it.
        let plausible = match preferred {
            Some([x, y, _]) => lat == x && lon == y,
            None => log.route.last().zip(log.remaining.sample(time)).is_some_and(|(fix, &remaining)| {
                let (e, n) = crate::analysis::route::local_position((fix.lat, fix.lon), (target.lat, target.lon));
                time - fix.time < 0.5 && remaining > 0. && e.hypot(n) <= f64::from(remaining) + 30.
            }),
        };
        if plausible {
            log.targets.push(time, target);
        }
    }
    Some(())
}
