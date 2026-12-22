use super::*;

pub(crate) const CONTOUR_BYTES: usize = 4 + 360 * 12;

/// Parses the 360-point Type 15 contour payload starting at the sample count.
pub(crate) fn parse_contour(bytes: &[u8]) -> Option<ContourData> {
    if bytes.len() < CONTOUR_BYTES || u32::from_le_bytes(bytes[..4].try_into().ok()?) != 360 {
        return None;
    }
    // Points: u32, i16 forward, i16 left, i16 clearance cm, u8 valid.
    let (mut ring, mut cm) = ([0i16; 720], [-1i16; 360]);
    for i in 0..360 {
        let j = 8 + 12 * i;
        ring[2 * i] = i16::from_le_bytes([bytes[j], bytes[j + 1]]);
        ring[2 * i + 1] = i16::from_le_bytes([bytes[j + 2], bytes[j + 3]]);
        if bytes[j + 6] != 0 {
            cm[i] = i16::from_le_bytes([bytes[j + 4], bytes[j + 5]]).max(0);
        }
    }
    Some((ring, cm))
}

pub(super) fn contour<S: Sink>(log: &mut Log, mode: &Mode, time: f64, b: &[u8], t: &Table, s: &mut S) -> Option<()> {
    // In these captures the contour follows RubberbandHealth's inline body.
    let health = t.child(6)?;
    let size = health.inline_size()?;
    if !matches!(size, 16 | 20) {
        return None;
    }
    let p = health.p + size;
    let slice = b.get(p..p + CONTOUR_BYTES)?;
    if u32::from_le_bytes(slice[..4].try_into().ok()?) != 360 {
        return None;
    }
    if let Mode::Load { frames, record: (offset, rec_size), .. } = mode {
        if frames.file_backed {
            if log.contour_cache.has_room() {
                if let Some(parsed) = parse_contour(slice) {
                    log.contour_cache.warm(*offset, parsed);
                }
            }
            log.proximity_records.push(
                time,
                Blob::Record { offset: *offset, size: *rec_size, start: p as u32, len: CONTOUR_BYTES as u32 },
            );
            return Some(());
        }
    }
    let (ring, cm) = parse_contour(slice)?;
    if S::ON {
        let hits = ring.chunks(2).filter(|c| ((c[0] as f64) - 145.0).hypot(c[1] as f64) < 695.0).count();
        s.num("Contour samples", 360);
        s.num("Inside horizon", hits as f64);
    }
    log.proximity.push(time, ring);
    log.proximity_cm.push(time, cm);
    Some(())
}

pub(super) fn autopark<S: Sink>(log: &mut Log, time: f64, t: &Table, s: &mut S) -> Option<()> {
    let mut status = String::new();
    if t.has(6) {
        let text = t.child(6)?;
        for j in [0, 1] {
            let part = if text.has(j) { text.name(j)? } else { Default::default() };
            if !part.is_empty() {
                if !status.is_empty() {
                    status.push_str(" · ");
                }
                status.push_str(&part);
            }
        }
    }
    let ok = (|| {
        if !t.has(2) {
            return Some(());
        }
        for c in t.try_children(2)? {
            let (Some(p), Some(v), Some(l), Some(w)) = (c.field(4), c.field(5), c.field(6), c.field(7)) else { continue };
            let (x, y, dx, dy) = (c.f32_at(p)?, c.f32_at(p + 4)?, c.f32_at(v)?, c.f32_at(v + 4)?);
            let (length, width) = (c.f32_at(l)?, c.f32_at(w)?);
            let (x64, y64, dx64, dy64) = (x as f64, y as f64, dx as f64, dy as f64);
            if x64.hypot(y64) > 80.0
                || (dx64.hypot(dy64) - 1.0).abs() > 0.05
                || length <= 0.0
                || length > 20.0
                || width <= 0.0
                || width > 10.0
            {
                continue;
            }
            log.autopark.stage(Bay { x, y, dx, dy, length, width })?;
        }
        Some(())
    })();
    if ok.is_none() {
        log.autopark.rollback();
        return None;
    }
    let bays = log.autopark.staged().len();
    let text = log.intern(status);
    log.autopark.commit(time, text);
    s.num("Parking bays", bays as f64);
    let status = log.text(text);
    s.text("Status", if status.is_empty() { "—" } else { status });
    s.nums("Codes 0 / 3", &[t.u8(0) as f64, t.u8(3) as f64]);
    Some(())
}

/// `origin_N` / `keyframe_N` with 1–3 digits.
fn is_frame(name: &str) -> bool {
    let digits = name.strip_prefix("origin_").or_else(|| name.strip_prefix("keyframe_"));
    digits.is_some_and(|d| (1..=3).contains(&d.len()) && d.bytes().all(|b| b.is_ascii_digit()))
}

/// `dense_part_NNNN` → NNNN.
fn dense_index(name: &str) -> Option<usize> {
    let d = name.strip_prefix("dense_part_")?;
    (d.len() == 4 && d.bytes().all(|b| b.is_ascii_digit())).then(|| d.parse().unwrap())
}

/// Type 29 scene layer parts. Named local frames resolve before a tile is
/// accepted; repeated keyframes retransmit the same JPEG stack as the car
/// moves, so a keyframe's tiles are stored once.
pub(super) fn tile<S: Sink>(log: &mut Log, mode: &mut Mode, time: f64, b: &[u8], t: &Table, s: &mut S) -> Option<()> {
    let name = t.name(4)?;
    if !t.has(7) {
        if name == "surface_part_0000" && !t.has(9) {
            s.text("Part", &name);
            s.num("Keyframe", t.u32(1));
            s.text("Content", "No tile");
            s.num("Code", t.u8(8));
            return Some(());
        }
        return None;
    }
    let link = t.child(7)?;
    let parent = link.name(0)?;
    let p = link.field(1)?;
    let (a, x, b16, y) = (t.f32_at(p)?, t.f32_at(p + 12)?, t.f32_at(p + 16)?, t.f32_at(p + 28)?);
    let matrix = Transform { x: x as f64, y: y as f64, angle: (b16 as f64).atan2(a as f64) };
    let frame = is_frame(&name);
    let missing = |s: &mut S| {
        s.text("Part", &name);
        s.text("Parent", &parent);
        s.num("Frame", t.u32(2));
        s.nums("Local X / Y / angle", &[matrix.x, matrix.y, matrix.angle]);
        s.text("Registration", "Missing current parent");
    };
    let registered = |s: &mut S, pose: [f64; 3]| {
        s.text("Part", &name);
        s.text("Parent", &parent);
        s.num("Frame", t.u32(2));
        s.nums("Pose · X / Y / angle", &pose);
    };
    let mut detached = false;
    let pose = match mode {
        Mode::Inspect { pose } => {
            if frame {
                match pose {
                    Some(p) => registered(s, *p),
                    None => missing(s),
                }
                return Some(());
            }
            Transform::default()
        }
        Mode::Load { frames, index, .. } => {
            let base = frames.poses.get(parent.as_ref()).copied();
            let fresh = base.filter(|b| time - b.0 <= 0.1);
            if parent != "ego" && fresh.is_none() {
                // A local transform is useful before its parent appears, but
                // never promote it to world coordinates or keep an older pose.
                frames.poses.remove(name.as_ref());
                if frame {
                    missing(s);
                    return Some(());
                }
                detached = true;
            }
            let pose = if parent == "ego" || detached { matrix } else { compose(fresh.unwrap().1, matrix) };
            if frame {
                if let Some(entry) = frames.poses.get_mut(name.as_ref()) {
                    *entry = (time, pose);
                } else {
                    frames.poses.insert(name.to_string(), (time, pose));
                }
                log.park_poses.push((*index, [pose.x, pose.y, pose.angle]));
                registered(s, [pose.x, pose.y, pose.angle]);
                return Some(());
            }
            pose
        }
    };
    let dense = dense_index(&name);
    if !t.has(9) || (dense.is_none() && name != "surface_part_0000") {
        return None;
    }
    // An absent field reads position 0 like the TypeScript reader.
    let id = t.u32_at(t.field(1).unwrap_or(0))?;
    let load = matches!(mode, Mode::Load { .. });
    if let Some(i) = dense {
        let batch = log.parking.last();
        if i >= DENSE_TILES {
            return None;
        }
        // Validate orphan JPEGs as usual but never attach them to another keyframe.
        detached |= load && batch.is_none_or(|(at, p)| p.id != id || time - at > 0.1);
    }
    let data = t.child(9)?;
    let img = data.child(if dense.is_some() { 0 } else { 1 })?;
    let (shape, n) = img.vector(0, 2, 3)?;
    if n != if dense.is_some() { 3 } else { 2 } {
        return None;
    }
    let dim = |i: usize| t.u16_at(shape + 2 * i);
    let layers = if dense.is_some() { dim(0)? } else { 1 };
    let bad = if dense.is_some() {
        !(1..=3).contains(&layers) || dim(1)? != 311 || dim(2)? != 255
    } else {
        dim(0)? != 622 || dim(1)? != 510
    };
    if bad {
        return None;
    }
    let (start, count) = img.vector(4, 1, 512_000)?;
    if b.get(start) != Some(&255) || b.get(start + 1) != Some(&216) {
        return None;
    }
    let corner = t.field(5)?;
    if let Mode::Load { frames, record: (offset, size), .. } = mode {
        // Live draws only the surface mask. Never cache a dangling file
        // offset or charge the discarded height slices to the rolling log.
        if frames.live && dense.is_some() {
            frames.discarded += u64::from(*size);
            return Some(());
        }
        if !detached {
            let (x, y, z) = (t.f32_at(t.field(6).unwrap_or(0))?, t.f32_at(corner + 4)?, t.f32_at(corner + 8)?);
            let bytes = &b[start..start + count];
            let jpeg = image(&mut frames.tiles, bytes, || {
                if frames.live {
                    log.blobs.add(bytes)
                } else {
                    Blob::Record { offset: *offset, size: *size, start: start as u32, len: count as u32 }
                }
            });
            let tile = Tile { jpeg, x, y, z, layers: layers as u8, dense: dense.is_some() };
            match dense {
                Some(i) => log.parking.last_mut().unwrap().1.dense[i] = Some(tile),
                None => log.parking.push(time, Parking { id, pose, surface: tile, dense: [None; DENSE_TILES] }),
            }
        }
    }
    s.text("Part", &name);
    s.num("Keyframe", id);
    s.num("Layers", layers);
    s.num("JPEG bytes", count as f64);
    Some(())
}
