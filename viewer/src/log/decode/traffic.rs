use super::*;

/// Type 1 field 2/4/7/8/14 motion; `Some(None)` when none is present.
fn motion(t: &Table) -> Option<Option<Motion>> {
    if ![2, 4, 7, 8, 14].iter().any(|&j| t.has(j)) {
        return Some(None);
    }
    let lateral = t.f32(8)?;
    Some(Some(Motion {
        steering: t.f32(2)?,
        indicator: indicator(t.u8(4)),
        longitudinal: t.f32(7)?,
        // Field 8 increases to the right.
        lateral: if lateral == 0.0 { 0.0 } else { -lateral },
        yaw_rate: t.f32(14)?,
    }))
}

fn indicator(bits: u8) -> Option<Indicator> {
    match bits {
        1 => Some(Indicator::Left),
        2 => Some(Indicator::Right),
        3 => Some(Indicator::Both),
        _ => None,
    }
}

pub(crate) fn vehicle_pose(t: &Table, j: usize) -> Option<(u32, f32, f32, f32)> {
    let p = t.field(j).filter(|&p| p + 16 <= t.d.len())?;
    Some((t.u32_at(p)?, t.f32_raw_at(p + 4)?, t.f32_raw_at(p + 8)?, t.f32_raw_at(p + 12)?))
}

pub(super) fn vehicle<S: Sink>(log: &mut Log, time: f64, t: &Table, f: &FieldSet, s: &mut S) -> Option<()> {
    if !f.any(&[0, 1, 2, 4, 5, 6, 7, 8, 11, 12, 13, 14]) {
        return None;
    }
    let speed = t.f32(1)?;
    let dynamics = motion(t)?;
    let mut poses = [None; 3];
    for (k, j) in [11, 12, 13].into_iter().enumerate() {
        let Some((frame, x, y, angle)) = vehicle_pose(t, j) else { continue };
        poses[k] = Some([frame as f64, x as f64, y as f64, angle as f64]);
        if j == 11 {
            add_pose(&mut log.poses, time, frame, x, y, angle);
        }
    }
    log.speed.push(time, speed);
    log.engaged.change(time, t.u8(5) as u32);
    if let Some(m) = dynamics {
        log.motion.push(time, m);
    }
    let field6 = match t.field(6) {
        Some(p) => t.u16_at(p)?,
        None => 0,
    };
    let gear = t.u8(0);
    log.gears.change(time, gear);
    s.num("Speed (km/h)", speed);
    match GEARS.get(gear as usize) {
        Some(g) => s.text("Gear", g),
        None => s.num("Gear", gear),
    }
    s.num("Vehicle flag 5", t.u8(5));
    s.num("Field 6", field6);
    for (k, p) in poses.iter().enumerate() {
        if let Some(p) = p {
            s.value_with(|| format!("Frame {} · ID / X / Y / angle", 11 + k), || Value::Nums(p.to_vec()));
        }
    }
    if let Some(m) = dynamics {
        s.num("Steering (°)", m.steering);
        s.text("Indicator", m.indicator.map_or("Off", Indicator::as_str));
        s.num("Yaw rate (rad/s)", m.yaw_rate);
        s.nums("Acceleration (m/s²)", &f64s([m.longitudinal, m.lateral]));
    }
    Some(())
}

pub(super) fn objects<S: Sink>(log: &mut Log, time: f64, t: &Table, s: &mut S) -> Option<()> {
    if !t.has(0) && !t.has(1) {
        return None;
    }
    let staged = ape::landmarks(t, |l| log.landmarks.stage(l)).and_then(|_| tracks(log, t));
    if staged.is_none() {
        log.landmarks.rollback();
        log.tracks.rollback();
        return None;
    }
    log.tracks.commit(time, ());
    log.landmarks.commit(time, ());
    let n = log.tracks.last().unwrap();
    let tracks = log.tracks.items(n);
    s.num("Tracks", tracks.len() as f64);
    if S::ON {
        for track in tracks {
            if track.alert.lead {
                s.num("Closest in-path track", track.id);
            }
            if track.alert.lamp_flags & 1 != 0 {
                s.num("Track.12 bit 0 · track", track.id);
            }
            match track.alert.state {
                4 => s.num("Collision warning · track", track.id),
                7 => s.num("Minor warning candidate · track", track.id),
                _ => {}
            }
            if track.alert.headway != 0 {
                s.num("Headway tint · track", track.id);
                s.num("Headway level", t.f32(4)?);
            }
        }
    }
    let fixed = log.landmarks.items(log.landmarks.last().unwrap());
    s.text_with("Static objects · forward / left / height (m)", || {
        let lines: Vec<String> = fixed
            .iter()
            .map(|o| {
                let v = [o.x, o.y, o.height].map(|v| crate::log::details::js::to_fixed(v as f64, 1));
                format!("{}   {}", o.label(), v.join(" / "))
            })
            .collect();
        if lines.is_empty() {
            "None".into()
        } else {
            lines.join("\n")
        }
    });
    s.num("Field 4", t.f32(4)?);
    s.num("Field 5", t.u32(5));
    Some(())
}

/// Type 2 field 0 tracks into the staged list.
fn tracks(log: &mut Log, t: &Table) -> Option<()> {
    // FlatBuffers omits an index of zero. A negative level or 65535 index
    // occurs with no target. Invalid levels must not hide a collision warning.
    let target = match t.field(5) {
        Some(p) => t.u32_at(p).unwrap_or(u32::MAX) as usize,
        None => 0,
    };
    let level = t.f32(4).filter(|&v| v >= 0.);
    let has_target = (t.has(4) || t.has(5)) && level.is_some() && target < 65535;
    let level = level.unwrap_or_default().min(1.);
    for (index, c) in t.try_children(0)?.enumerate() {
        let (p, sz) = (c.field(2)?, c.field(3)?);
        let (vx, vy) = rates(&c).unwrap_or((f32::NAN, 0.0));
        let id = match c.field(5) {
            Some(q) => c.u16_at(q)?,
            None => 0,
        };
        // DynamicObject lights: bits 1 and 2 are the left and right lamps.
        let lamp_flags = c.u8(12);
        let lead = has_target && index == target;
        let track = Track {
            alert: ObjectAlert {
                state: c.u8(1),
                lead,
                lamp_flags,
                headway: if lead { (level * 255.).round() as u8 } else { 0 },
            },
            kind: c.u8(0),
            indicator: match lamp_flags & 6 {
                2 => Some(Indicator::Left),
                4 => Some(Indicator::Right),
                6 => Some(Indicator::Both),
                _ => None,
            },
            x: c.f32_at(p)?,
            y: c.f32_at(p + 4)?,
            id,
            yaw: c.f32_at(p + 20)?,
            width: c.f32_at(sz)?,
            height: c.f32_at(sz + 4)?,
            length: c.f32_at(sz + 8)?,
            vx,
            vy,
        };
        log.tracks.stage(track)?;
    }
    Some(())
}

/// Type 2 field 4: a 24-byte struct whose first floats are forward and
/// left displacement rates. Missing or implausible data yields `None`.
fn rates(c: &Table) -> Option<(f32, f32)> {
    let start = c.field(4)?;
    let end = c.p + c.inline_size()?;
    if start + 24 > end || end > c.d.len() {
        return None;
    }
    let (vx, vy) = (c.f32_raw_at(start)?, c.f32_raw_at(start + 4)?);
    let (vx64, vy64) = (vx as f64, vy as f64);
    (vx64 * vx64 + vy64 * vy64 <= 200.0 * 200.0).then_some((vx, vy))
}

pub(super) fn lights<S: Sink>(log: &mut Log, time: f64, b: &[u8], t: &Table, s: &mut S) -> Option<()> {
    if !t.has(0) {
        return None;
    }
    let ok = (|| {
        for c in t.try_children(0)? {
            let class = c.u8(0);
            let Some(p) = c.field(11).filter(|&p| matches!(class, 1 | 5 | 23) && p + 12 <= b.len()) else { continue };
            let [x, y, height] = [p, p + 4, p + 8].map(|q| t.f32_raw_at(q).unwrap());
            let (x64, y64) = (x as f64, y as f64);
            if !(x64 * x64 + y64 * y64 < 300.0 * 300.0 && height.abs() < 20.0) {
                continue;
            }
            if class != 1 {
                log.furniture.stage(ObsPoint { x, y, z: height, color: class.into() })?;
            } else if height > 0.0 {
                log.objects.stage(Object { x, y, height })?;
            }
        }
        Some(())
    })();
    if ok.is_none() {
        log.objects.rollback();
        log.furniture.rollback();
        return None;
    }
    log.objects.commit(time, ());
    log.furniture.commit(time, ());
    let ok = (|| {
        for c in t.try_children(0)? {
            let Some(p) = c.field(11).filter(|_| c.u8(0) == 3) else { continue };
            let (x, y, height) = (c.f32_at(p)?, c.f32_at(p + 4)?, c.f32_at(p + 8)?);
            if height > 0.0 && height <= 20.0 {
                log.signals.stage(Signal { x, y, height, state: c.u8(1) })?;
            }
        }
        Some(())
    })();
    if ok.is_none() {
        log.signals.rollback();
        return None;
    }
    log.signals.commit(time, ());
    let signals = log.signals.items(log.signals.last().unwrap());
    s.nums_with("Light states", || signals.iter().map(|o| o.state as f64).collect());
    s.num("Class 1", log.objects.items(log.objects.last().unwrap()).len() as f64);
    Some(())
}
