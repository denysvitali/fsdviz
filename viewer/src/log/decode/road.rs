use super::*;

pub(super) fn lanes<S: Sink>(log: &mut Log, time: f64, t: &Table, s: &mut S) -> Option<()> {
    if !t.has(0) {
        return None;
    }
    let points = log.lanes.points.len();
    if stage_lanes(&mut log.lanes, t).is_none() {
        log.lanes.points.truncate(points);
        log.lanes.packets.rollback();
        return None;
    }
    log.lanes.packets.commit(time, ());
    let p = &log.lanes.packets;
    s.num("Lanes", p.items(p.last().unwrap()).len() as f64);
    Some(())
}

fn stage_lanes(lanes: &mut Lanes, t: &Table) -> Option<()> {
    for c in t.try_children(0)? {
        let mut start = lanes.points.len();
        let mut len = [0u8; 3];
        for (k, j) in [3, 4, 5].into_iter().enumerate() {
            let (at, count) = c.vector(j, 28, 64)?;
            for i in 0..count {
                let p = at + i * 28;
                let point = LanePoint {
                    x: c.f32_at(p)?,
                    dx: c.f32_at(p + 4)?,
                    y: c.f32_at(p + 8)?,
                    dy: c.f32_at(p + 12)?,
                };
                lanes.points.push_group(&mut start, point)?;
            }
            len[k] = count as u8;
        }
        lanes.packets.stage(Lane { ego: c.u8(6) != 0, start: start as u32, len, styles: [c.u8(9), c.u8(10)] })?;
    }
    Some(())
}

/// An area or crossing layer that beat its pixels. Keep at most one of
/// each until the next scan. Orphans never enter the log's byte arena.
pub(super) struct Early {
    frame: u16,
    time: f64,
    record: Option<Blob>,
    bytes: Vec<u8>,
}

pub(super) fn birdseye<S: Sink>(log: &mut Log, mode: &mut Mode, time: f64, b: &[u8], t: &Table, s: &mut S) -> Option<()> {
    let color = t.u8(10);
    // Field 3 is the layer enum; older captures only have the colour byte.
    let kind: i32 = if t.has(3) {
        t.u8(3) as i32
    } else {
        match color {
            107 => 4,
            255 => 9,
            0 | 38 => 0,
            _ => -1,
        }
    };
    // An absent field reads position 0 like the TypeScript reader.
    if ![0, 4, 9].contains(&kind)
        || t.u32_at(t.field(1).unwrap_or(0))? != 255
        || t.u32_at(t.field(2).unwrap_or(0))? != 384
    {
        return None;
    }
    let (start, count) = t.vector(5, 1, 1_000_000)?;
    let frame = t.or_zero(6, Table::u16_at)?;
    if let Mode::Load { frames, record: (offset, size), .. } = mode {
        let bytes = &b[start..start + count];
        // Keep tiny crosswalk masks in memory for settlement scans. File
        // handles always refer to the channel's own record, in either order.
        let record = (frames.file_backed && kind != 9).then(|| {
            log.raster_cache.warm(*offset, bytes);
            Blob::Record { offset: *offset, size: *size, start: start as u32, len: count as u32 }
        });
        let mut save = |record: Option<Blob>, bytes: &[u8]| {
            record.unwrap_or_else(|| image(&mut frames.rasters, bytes, || log.blobs.add(bytes)))
        };
        let matches = |id, at| frame == id && (0. ..crate::analysis::terrain::SCAN_CLOSE).contains(&(time - at));
        if kind == 0 {
            let mut scan = Scan { frame, value: save(record, bytes), area: None, feature: None };
            for (pending, slot) in frames.early.iter_mut().zip([&mut scan.area, &mut scan.feature]) {
                if let Some(p) = pending.take().filter(|p| matches(p.frame, p.time)) {
                    *slot = Some(save(p.record, &p.bytes));
                }
            }
            log.raster.push(time, scan);
        } else if let Some((_, scan)) = log.raster.last_mut().filter(|(at, scan)| matches(scan.frame, *at)) {
            let slot = if kind == 4 { &mut scan.area } else { &mut scan.feature };
            *slot = Some(save(record, bytes));
        } else {
            frames.early[usize::from(kind == 9)] = Some(Early {
                frame, time, record, bytes: if record.is_some() { vec![] } else { bytes.to_vec() },
            });
        }
    }
    let mut extent = [0.0; 3];
    for (k, j) in [7, 8, 9].into_iter().enumerate() {
        if let Some(p) = t.field(j) {
            extent[k] = t.u16_at(p)? as f64;
        }
    }
    s.text("Layer", BIRDSEYE[kind as usize]);
    s.nums("Extent (m) / origin row", &extent);
    s.num("Field 10", color);
    s.num("Frame", frame);
    s.num("Compressed bytes", count as f64);
    Some(())
}

// Without a frame ID, compare the decoded groups, ignoring storage offsets.
fn repeated_points(bev: &BevPoints) -> bool {
    let Some(last) = bev.packets.last() else { return false };
    let old = bev.packets.items(last);
    let new = bev.packets.staged();
    old.len() == new.len() && old.iter().zip(new).all(|(a, b)| {
        a.kind == b.kind && a.color == b.color && bev.points(a) == bev.points(b)
    })
}

pub(super) fn bev_points<S: Sink>(log: &mut Log, time: f64, t: &Table, s: &mut S) -> Option<()> {
    let points = log.points.points.len();
    let ok = (|| {
        let mut total = 0;
        for c in t.try_children(0)? {
            let (start, count) = c.vector(4, 8, 65536)?;
            total += count;
            if total > 65536 {
                return None;
            }
            let mut at = log.points.points.len();
            for i in 0..count {
                let p = start + i * 8;
                let point = BevPoint {
                    x: c.i16_at(p)?,
                    y: c.i16_at(p + 2)?,
                    direction: c.i16_at(p + 4)?,
                    score: c.u16_at(p + 6)?,
                };
                log.points.points.push_group(&mut at, point)?;
            }
            log.points.packets.stage(PointGroup { kind: c.u8(0), color: c.u8(2), start: at as u32, len: count as u32 })?;
        }
        Some(())
    })();
    // A repeated paint frame can carry a new forecast. Keep its original
    // observation time so frozen markings expire even during live traffic.
    let frame = t.field(3).and_then(|p| t.u16_at(p)).unwrap_or_default();
    let repeated = if frame == 0 { repeated_points(&log.points) } else { log.points.frame == frame };
    if ok.is_none() || !t.has(0) || repeated {
        log.points.points.truncate(points);
        log.points.packets.rollback();
        ok?;
    } else {
        log.points.frame = frame;
        log.points.packets.commit(time, ());
    }
    let plan = ape::forecast(t).ok()?;
    if let Some((duration, data)) = plan {
        log.forecasts.push(time, Forecast { duration, data });
    }
    if !t.has(0) && plan.is_none() {
        return None;
    }
    let groups: &[PointGroup] = if t.has(0) { log.points.packets.items(log.points.packets.last().unwrap()) } else { &[] };
    s.nums_with("Group codes", || groups.iter().map(|g| g.kind as f64).collect());
    s.nums_with("Line color codes", || groups.iter().map(|g| g.color as f64).collect());
    s.num("Points", groups.iter().map(|g| g.len as f64).sum::<f64>());
    if let Some((_, data)) = plan {
        let frame = t.or_zero(3, Table::u16_at)?;
        let f5 = t.or_zero(5, Table::i16_at)?;
        let peak = t.or_zero(6, Table::i16_at)? as f64 * 0.036;
        let length = t.or_zero(7, Table::u16_at)? as f64 / 100.0;
        let n = data.len();
        if data[4] < 0 {
            s.text("Forecast span (s)", "Timing unavailable");
        } else {
            s.num("Forecast span (s)", (data[n - 3] as f64 - data[4] as f64) / 1000.0);
        }
        s.num("Frame", frame);
        s.num("Field 5", f5);
        s.num("Peak speed (km/h, signed)", peak);
        s.num("Full path length (m)", length);
        s.num("Forecast distance (m)", (data[n - 5] as f64 - data[2] as f64) / 100.0);
        s.num("Final speed (km/h)", data[n - 4] as f64 * 0.036);
        s.value("Trajectory", || Value::I16(data.to_vec()));
    }
    Some(())
}

/// A malformed observation packet must leave the previous one intact.
fn stage_points<T>(stream: &mut Lists<T>, t: &Table, field: usize, stride: usize, read: impl Fn(usize) -> Option<T>) -> Option<usize> {
    let (start, count) = t.vector(field, stride, 10000)?;
    for i in 0..count {
        if read(start + i * stride).and_then(|p| stream.stage(p)).is_none() {
            stream.rollback();
            return None;
        }
    }
    Some(count)
}

pub(super) fn observations<S: Sink>(log: &mut Log, time: f64, t: &Table, s: &mut S, edges_only: bool) -> Option<()> {
    let name = t.name(0)?;
    if edges_only && name != "BevAgg Edges (Bev3D)" {
        return None;
    }
    let report = |s: &mut S, count: usize| {
        s.text("Layer", &name);
        s.num("Points", count as f64);
    };
    let planar = match name.as_ref() {
        "Auto Park Planner" => Some(&mut log.planner),
        "BevAgg Lines" => Some(&mut log.line_points),
        "LAGU" => Some(&mut log.lagu),
        _ => None,
    };
    if let Some(stream) = planar {
        let count = stage_points(stream, t, 13, 10, |p| Some(PlanarPoint {
            x_cm: t.i16_at(p)?,
            y_cm: t.i16_at(p + 2)?,
            color: t.u32_be_at(p + 4)? >> 8,
        }))?;
        report(s, count);
        if name == "Auto Park Planner" {
            s.value("Forward / left (cm)", || Value::I16(stream.staged().iter().flat_map(|p| [p.x_cm, p.y_cm]).collect()));
        }
        stream.commit(time, ());
        return Some(());
    }
    let stream = match name.as_ref() {
        "Destination" => &mut log.destination,
        "BevAgg Edges (Bev3D)" => &mut log.edges,
        "BevAgg Edges" | "BevAgg Edges (image-space)" | "Nav Clog" => {
            for i in [3, 4, 5, 6, 7, 8, 10, 13] {
                t.empty_vector(i)?;
            }
            report(s, 0);
            return Some(());
        }
        _ => return None,
    };
    let count = stage_points(stream, t, 7, 20, |p| Some(ObsPoint {
        x: t.f32_at(p)?,
        y: t.f32_at(p + 4)?,
        z: t.f32_at(p + 8)?,
        color: t.u32_be_at(p + 12)? >> 8,
    }))?;
    report(s, count);
    if name == "Destination" {
        if let Some(v) = stream.staged().first() {
            s.nums("XYZ", &f64s([v.x, v.y, v.z]));
        }
    }
    stream.commit(time, ());
    Some(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::log::table::build::{finish, Tab};

    #[test]
    fn planner_and_destination_keep_separate_coordinates() {
        let mut log = Log::default();
        let mut details = Details::new();
        let xy = vec![0xfa, 0, 0x9c, 0xff, 0xff, 0x55, 0, 0, 0, 0];
        let mut xyz = vec![0; 20];
        xyz[..4].copy_from_slice(&4.5f32.to_le_bytes());
        for (name, field, bytes) in [
            ("Destination", 7, xyz),
            ("Auto Park Planner", 13, xy),
        ] {
            let data = finish(&Tab::new().str(0, name).vector(field, 1, bytes), None);
            let table = Table::root(&data).unwrap();
            observations(&mut log, 0., &table, &mut details, false).unwrap();
        }
        assert_eq!(details.last().unwrap().1, Value::I16(vec![250, -100]));
        assert_eq!(size_of::<PlanarPoint>(), 8);
        assert_eq!(log.planner.items(0), &[PlanarPoint { x_cm: 250, y_cm: -100, color: 0xff5500 }]);
        assert_eq!(ObsPoint::from(log.planner.items(0)[0]), ObsPoint { x: 2.5, y: -1., z: 0., color: 0xff5500 });
        assert_eq!(log.destination.items(0)[0].x, 4.5);
    }

    #[test]
    fn an_invalid_return_does_not_leak_points_into_the_next_packet() {
        let mut log = Log::default();
        let mut bytes = vec![0; 40];
        bytes[20..24].copy_from_slice(&f32::NAN.to_le_bytes());
        let data = |n, points| finish(&Tab::new().str(0, "BevAgg Edges (Bev3D)").vector(7, n, points), None);
        let bad = data(2, bytes);
        let good = data(1, vec![0; 20]);
        assert!(observations(&mut log, 0., &Table::root(&bad).unwrap(), &mut Skip, false).is_none());
        observations(&mut log, 1., &Table::root(&good).unwrap(), &mut Skip, false).unwrap();
        assert_eq!(log.edges.len(), 1);
        assert_eq!(log.edges.items(0).len(), 1);
    }
}
