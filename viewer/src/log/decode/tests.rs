mod replay_cases;

use super::super::frame::encode;
use super::super::block::MAGIC;
use super::super::table::build::{finish, Tab};
use super::*;

fn uisv(id: u8, payload: Tab) -> Vec<u8> {
    finish(&Tab::new().u64(0, 7).u8(1, id).table(2, payload).u64(3, 99), Some(b"UISV"))
}

fn file(records: &[(f64, Vec<u8>)]) -> Vec<u8> {
    let mut out = MAGIC.to_vec();
    for (t, p) in records {
        let mut body = vec![];
        encode(&mut body, 1_700_000_000_000_000_000 + (t * 1e9) as i64, b"192.168.90.100:5424", p);
        out.extend((body.len() as u32).to_le_bytes().repeat(2));
        out.extend(frame::crc32(&body).to_le_bytes());
        out.extend(body);
    }
    out
}

/// A literal-only LZ4 block in a `compdat\0` payload.
fn compressed(raw: &[u8]) -> Vec<u8> {
    let mut out = b"compdat\0".to_vec();
    let n = raw.len();
    out.push((n.min(15) as u8) << 4);
    if n >= 15 {
        let mut rest = n - 15;
        while rest >= 255 {
            out.push(255);
            rest -= 255;
        }
        out.push(rest as u8);
    }
    out.extend_from_slice(raw);
    out
}

fn values<T: Clone>(s: &Stream<T>) -> Vec<T> {
    s.iter().map(|(_, v)| v.clone()).collect()
}

fn read(bytes: &[u8]) -> Log {
    let mut b = LogBuilder::new();
    b.push(bytes);
    b.finish().unwrap()
}

fn vehicle(signal: u8, engaged: u8) -> Vec<u8> {
    let mut pose = 441u32.to_le_bytes().to_vec();
    for v in [19.25f32, -7.5, 1.125] {
        pose.extend(v.to_le_bytes());
    }
    let mut t = Tab::new().u8(0, 3).f32(1, 22.0).f32(2, 110.0).u8(5, engaged).f32(7, -0.75).f32(8, 2.25);
    t = t.raw(11, &pose).f32(14, -0.375);
    if signal > 0 {
        t = t.u8(4, signal);
    }
    uisv(1, t)
}

fn get<'a>(d: &'a Details, label: &str) -> &'a Value {
    &d.iter().find(|(l, _)| l == label).unwrap_or_else(|| panic!("no {label} in {d:?}")).1
}

#[test]
fn decodes_vehicle_state_motion_and_poses() {
    let records: Vec<_> = [(2, 0), (3, 1), (1, 1), (0, 0)]
        .iter()
        .enumerate()
        .map(|(i, &(s, e))| (i as f64 * 0.1, vehicle(s, e)))
        .collect();
    let bytes = file(&records);
    let log = read(&bytes);
    assert_eq!(log.warning, "");
    assert_eq!(log.records, 4);
    assert_eq!(log.start_ms, 1_700_000_000_000);
    assert_eq!(values(&log.speed), vec![22.0; 4]);
    let m = *log.motion.value(0);
    assert_eq!((m.steering, m.longitudinal, m.lateral, m.yaw_rate), (110.0, -0.75, -2.25, -0.375));
    let signals: Vec<_> = values(&log.motion).iter().map(|m| m.indicator).collect();
    assert_eq!(signals, [Some(Indicator::Right), Some(Indicator::Both), Some(Indicator::Left), None]);
    assert_eq!((log.poses[0].frame, log.poses[0].east, log.poses[0].north), (441, 19.25, -7.5));
    assert_eq!(values(&log.engaged), vec![0, 1, 0]);
    assert!(log.motion.sample(0.85).is_none());

    let c = log.channel(1).unwrap();
    assert_eq!((c.packets.len(), c.empty, c.unsupported), (4, 0, 0));
    let i = log.inspect_file(&bytes, 1, 1).unwrap();
    assert_eq!((i.sequence, i.ticks, i.status), (Some(7), Some(99), Status::Read));
    assert_eq!(get(&i.details, "Gear"), &Value::Text("Drive".into()));
    assert_eq!(get(&i.details, "Indicator"), &Value::Text("both".into()));
    assert_eq!(get(&i.details, "Frame 11 · ID / X / Y / angle"), &Value::Nums(vec![441.0, 19.25, -7.5, 1.125]));
    assert_eq!(get(&i.details, "Acceleration (m/s²)"), &Value::Nums(vec![-0.75, -2.25]));
    assert!(log.inspect(1, 1, &bytes[..10]).is_err());
}

#[test]
fn keeps_the_validated_prefix_after_damage() {
    let one = file(&[(0.0, vehicle(0, 0))]);
    let two = file(&[(0.0, vehicle(0, 0)), (0.1, vehicle(0, 0))]);
    let mut damaged = two.clone();
    *damaged.last_mut().unwrap() ^= 1;
    for (bytes, reason) in [
        (two.clone(), ""),
        (damaged, "Block checksum mismatch"),
        (two[..one.len() + 10].to_vec(), "Incomplete FSDLOG block"),
        (two[..two.len() - 3].to_vec(), "Incomplete FSDLOG block"),
    ] {
        let log = read(&bytes);
        assert_eq!(log.speed.len(), if reason.is_empty() { 2 } else { 1 });
        assert!(log.warning.starts_with(reason), "{} vs {reason}", log.warning);
        if !reason.is_empty() {
            assert!(log.warning.contains(&format!("at byte {}", one.len())), "{}", log.warning);
        }
    }
    let mut b = LogBuilder::new();
    b.push(b"FSDLOG\0\x03");
    assert!(b.finish().unwrap_err().starts_with("Expected an .fsdv2 file"));
    let mut b = LogBuilder::new();
    b.push(MAGIC);
    assert_eq!(b.finish().unwrap_err(), "No UISV messages");
    // A non-UISV payload stops the replay after the prefix.
    let log = read(&file(&[(0.0, vehicle(0, 0)), (0.1, b"not uisv".to_vec())]));
    assert!(log.warning.starts_with("Expected UISV payload"));
}

#[test]
fn streams_byte_by_byte_like_one_push() {
    let bytes = file(&[(0.0, vehicle(1, 0)), (0.2, compressed(&vehicle(2, 1)))]);
    let mut b = LogBuilder::new();
    let mut seen = vec![];
    for byte in &bytes {
        b.push(std::slice::from_ref(byte));
        seen.push(b.log().records);
    }
    // The first record is published before the second arrives.
    assert!(seen.contains(&1));
    let log = b.finish().unwrap();
    assert_eq!(log.records, 2);
    assert_eq!(log.motion.value(1).indicator, Some(Indicator::Right));
    assert!((log.duration - 0.2).abs() < 1e-6);
    // The inspector expands compressed records too.
    let i = log.inspect_file(&bytes, 1, 1).unwrap();
    assert_eq!(get(&i.details, "Vehicle flag 5"), &Value::Num(1.0));
}

fn f32s(v: &[f32]) -> Vec<u8> {
    v.iter().flat_map(|x| x.to_le_bytes()).collect()
}

#[test]
fn furniture_only_recognizes_the_observed_right_arrow_code() {
    let lights = [0, 1, 2, 3].into_iter()
        .map(|code| Tab::new().u8(0, 3).u8(1, 2).u8(10, code).f32s(11, &[10., 2., 3.]))
        .collect();
    let log = read(&file(&[(0., uisv(3, Tab::new().tables(0, lights)))]));
    let flags: Vec<_> = log.signals.items(0).iter().map(|s| s.right_arrow).collect();
    assert_eq!(flags, [false, false, true, false]);
}

#[test]
fn decodes_tracks_rates_lights_and_landmarks() {
    let rates = f32s(&[3.0, -1.0, 0., 0., 0., -0.25]);
    let car = Tab::new()
        .u8(0, 1)
        .f32s(2, &[10.0, 2.0, 0.0, 0.0, 0.0, 0.5])
        .f32s(3, &[1.8, 1.5, 4.5])
        .raw(4, &rates)
        .u16(5, 42)
        .u8(12, 2);
    let bike = Tab::new().u8(0, 6).f32s(2, &[5.0, -1.0, 0.0, 0.0, 0.0, 0.0]).f32s(3, &[0.5, 1.7, 1.8]);
    let light = Tab::new().u8(0, 3 + 5 + 2).f32s(2, &[30.0, 1.0, 5.0, 0.0, 0.0, 3.1]).u32(6, 0);
    let sign = Tab::new().u8(0, 68).f32s(2, &[20.0, -4.0, 2.25, 0.0, 0.0, 0.0]).u32(6, 50);
    let p = Tab::new().tables(0, vec![car, bike]).tables(1, vec![light, sign]).f32(4, 0.5).u32(5, 3);
    let bytes = file(&[(0.0, uisv(2, p))]);
    let log = read(&bytes);
    let t = log.tracks.items(0);
    assert_eq!(t.len(), 2);
    assert_eq!((t[0].id, t[0].kind, t[0].indicator, t[0].rates()), (42, 1, Some(Indicator::Left), Some((3.0, -1.0))));
    assert_eq!((t[0].yaw_rate, t[1].yaw_rate), (-0.25, 0.));
    assert_eq!((t[0].yaw, t[0].length, t[1].rates()), (0.5, 4.5, None));
    let l = log.landmarks.items(0);
    assert_eq!(l[0].label(), "Green light · straight");
    assert_eq!((l[0].direction(), l[0].state()), (Some("straight"), 2));
    assert_eq!(l[1].label(), "Speed sign · 50");
    let i = log.inspect_file(&bytes, 2, 0).unwrap();
    assert_eq!(get(&i.details, "Tracks"), &Value::Num(2.0));
    assert_eq!(
        get(&i.details, "Static objects · forward / left / height (m)"),
        &Value::Text("Green light · straight   30.0 / 1.0 / 5.0\nSpeed sign · 50   20.0 / -4.0 / 2.3".into())
    );
}

#[test]
fn keeps_rasters_compressed_and_attaches_layers_to_their_scan() {
    let layer = |kind: u8, frame: u16, data: &[u8]| {
        Tab::new().u8(3, kind).u32(1, 255).u32(2, 384).vector(5, data.len(), data.to_vec()).u16(6, frame).u16(7, 40)
    };
    let bytes = file(&[
        (0.0, compressed(&uisv(21, layer(0, 5, &[1, 2, 3])))),
        (0.05, uisv(21, layer(4, 5, &[4, 5]))),
        (0.06, uisv(21, layer(9, 6, &[6]))),
        (0.07, uisv(21, layer(1, 5, &[7]))),
    ]);
    let log = read(&bytes);
    assert_eq!(log.raster.len(), 1);
    let scan = *log.raster.value(0);
    assert_eq!(scan.frame, 5);
    assert_eq!(log.blob(scan.value), Some(&[1u8, 2, 3][..]));
    assert_eq!(scan.area.and_then(|b| log.blob(b)), Some(&[4u8, 5][..]));
    assert_eq!(scan.feature, None);
    let c = log.channel(21).unwrap();
    assert_eq!(c.unsupported, 1);
    let i = log.inspect_file(&bytes, 21, 1).unwrap();
    assert_eq!(get(&i.details, "Layer"), &Value::Text("DenseInverseDrivableSpaces".into()));
    assert_eq!(get(&i.details, "Extent (m) / origin row"), &Value::Nums(vec![40.0, 0.0, 0.0]));
    assert_eq!(log.inspect_file(&bytes, 21, 3).unwrap().details[0].1, Value::Text("Unsupported layout".into()));
}

#[test]
fn raster_channels_can_precede_pixels_without_leaking_across_frames_or_gaps() {
    let layer = |kind, frame, value| uisv(21,
        Tab::new().u8(3, kind).u32(1, 255).u32(2, 384).vector(5, 1, vec![value]).u16(6, frame));
    let bytes = file(&[
        (0., compressed(&layer(9, 12, 91))),
        (0.03, layer(4, 12, 41)),
        (0.07, layer(0, 12, 1)),
        (0.18, layer(9, 13, 92)),
        (0.19, layer(0, 14, 2)), // no matching crossing
        (0.20, layer(4, 14, 42)),
        (0.21, layer(0, 13, 3)), // don't carry a mask past another frame
        (0.40, layer(4, 15, 43)),
        (0.51, layer(0, 15, 4)), // matching ID but too late
        (0.62, layer(9, 15, 93)),
    ]);
    for mut builder in [LogBuilder::new(), LogBuilder::file_backed()] {
        for chunk in bytes.chunks(71) { builder.push(chunk); }
        let log = builder.finish().unwrap();
        let value = |b: Blob| log.with_blob(b, |bytes| bytes[0]);
        assert_eq!(log.raster.len(), 4);
        let scan = log.raster.value(0);
        assert_eq!(value(scan.value), Some(1));
        assert_eq!(scan.area.and_then(value), Some(41));
        assert_eq!(scan.feature.and_then(value), Some(91));
        assert_eq!(scan.area.unwrap().record().is_some(), scan.value.record().is_some());
        assert!(scan.feature.unwrap().record().is_none());
        assert_eq!(log.raster.value(1).area.and_then(value), Some(42));
        assert!(log.raster.iter().skip(1).all(|(_, s)| s.feature.is_none()));
        assert!(log.raster.iter().skip(2).all(|(_, s)| s.area.is_none()));
    }
}

#[test]
fn repeated_paint_expires_without_losing_inspector_packets() {
    let packet = |x: i16| {
        let pts = [x, -50, 7, 0].into_iter().flat_map(i16::to_le_bytes).collect();
        uisv(23, Tab::new().tables(0, vec![Tab::new().u8(0, 12).vector(4, 1, pts)]))
    };
    let bytes = file(&[(0.0, packet(100)), (0.3, packet(100)), (0.6, packet(100)), (0.8, packet(101))]);
    let log = read(&bytes);
    let packets = &log.points.packets;
    assert_eq!(packets.sample(0.499), Some(0));
    assert_eq!(packets.sample(0.5), None);
    assert_eq!(packets.sample(0.6), None);
    assert_eq!(packets.sample(0.8), Some(1));
    assert_eq!(log.points.points(&packets.items(1)[0])[0].x, 101);
    assert_eq!(log.channel(23).unwrap().packets.len(), 4);
    assert_eq!(get(&log.inspect_file(&bytes, 23, 2).unwrap().details, "Points"), &Value::Num(1.0));
}

#[test]
fn decodes_points_and_forecasts() {
    let pts: Vec<u8> = [[100i16, -50, 7, 0], [200, 25, -3, 245]].iter().flatten().flat_map(|v| v.to_le_bytes()).collect();
    let group = Tab::new().u8(0, 2).u8(2, 1).vector(4, 2, pts);
    let (mut path, mut motion) = (vec![], vec![]);
    for i in 0..40i16 {
        for v in [i * 10, i, i * 25, 500, 0] {
            path.extend(v.to_le_bytes());
        }
        for v in [i * 50, 1571, -20] {
            motion.extend(v.to_le_bytes());
        }
    }
    let p = Tab::new().tables(0, vec![group]).u16(3, 9).vector(4, 40, path).vector(14, 40, motion);
    let packet = uisv(23, p);
    let bytes = file(&[(0.0, packet.clone()), (0.6, packet)]);
    let log = read(&bytes);
    assert_eq!(log.points.packets.sample(0.6), None);
    assert_eq!(log.forecasts.time(1), 0.6);
    let g = log.points.packets.items(0);
    assert_eq!((g.len(), g[0].kind, g[0].color), (1, 2, 1));
    assert_eq!(log.points.points(&g[0])[1], BevPoint { x: 200, y: 25, direction: -3, score: 245 });
    let f = log.forecasts.value(0);
    assert_eq!((f.duration, f.data[FORECAST_STRIDE + 4]), (1.95, 50));
    let i = log.inspect_file(&bytes, 23, 0).unwrap();
    assert_eq!(get(&i.details, "Forecast distance (m)"), &Value::Num(9.75));
    assert_eq!(get(&i.details, "Frame"), &Value::Num(9.0));
    assert!(matches!(get(&i.details, "Trajectory"), Value::I16(v) if v.len() == 280));
}

#[test]
fn counts_empty_unknown_and_autopilot_changes() {
    let bytes = file(&[
        (0.0, uisv(31, Tab::new().u32(0, 4).u32(1, 1))),
        (0.1, uisv(31, Tab::new().u32(0, 4))),
        (0.2, uisv(31, Tab::new().u32(0, 5))),
        (0.3, uisv(59, Tab::new())),
        (0.4, uisv(200, Tab::new().u8(0, 1))),
        (0.5, uisv(41, Tab::new().u8(0, 1))),
    ]);
    let log = read(&bytes);
    assert_eq!(values(&log.interventions), vec![4, 5]);
    assert_eq!(values(&log.available), vec![1]);
    assert_eq!(log.channel(59).unwrap().empty, 1);
    assert_eq!(log.channel(200).unwrap().unsupported, 1);
    let ids: Vec<u8> = log.channels.iter().map(|c| c.id).collect();
    assert_eq!(ids, [31, 41, 59, 200]);
    let i = log.inspect_file(&bytes, 59, 0).unwrap();
    assert_eq!((i.status, &i.details[0].1), (Status::Empty, &Value::Text("No fields present".into())));
    let i = log.inspect_file(&bytes, 31, 0).unwrap();
    assert_eq!(get(&i.details, "Counter 1"), &Value::Num(1.0));
    let i = log.inspect_file(&bytes, 41, 0).unwrap();
    assert_eq!(get(&i.details, "Code 0"), &Value::Num(1.0));
}

fn jpeg(n: usize) -> Vec<u8> {
    let mut v = vec![255, 216];
    v.resize(n, 9);
    v
}

fn part(name: &str, parent: Option<(&str, [f32; 4])>, image: Option<(bool, u16, Vec<u8>)>) -> Tab {
    let mut t = Tab::new().u32(1, 77).u32(2, 3).str(4, name);
    if let Some((parent, [x, y, c, s])) = parent {
        let mut raw = [0u8; 32];
        for (at, v) in [(0, c), (12, x), (16, s), (28, y)] {
            raw[at..at + 4].copy_from_slice(&v.to_le_bytes());
        }
        t = t.table(7, Tab::new().str(0, parent).raw(1, &raw));
    }
    if let Some((dense, layers, data)) = image {
        let shape: Vec<u8> = if dense { [layers, 311, 255].to_vec() } else { [622, 510].to_vec() }
            .iter()
            .flat_map(|v: &u16| v.to_le_bytes())
            .collect();
        let n = data.len();
        let img = Tab::new().vector(0, shape.len() / 2, shape).vector(4, n, data);
        let holder = if dense { Tab::new().table(0, img) } else { Tab::new().table(0, Tab::new().u8(0, 1)).table(1, img) };
        t = t.table(9, holder).f32s(5, &[0.0, 2.0, 3.0]).f32(6, 1.0);
    }
    t
}

#[test]
fn registers_parking_frames_and_keeps_one_copy_of_each_tile() {
    let bytes = file(&[
        (0.0, uisv(29, part("keyframe_1", Some(("ego", [4.0, 1.0, 1.0, 0.0])), None))),
        (0.01, uisv(29, part("surface_part_0000", Some(("keyframe_1", [0.0, 0.0, 1.0, 0.0])), Some((false, 1, jpeg(64)))))),
        (0.02, uisv(29, part("dense_part_0002", Some(("keyframe_1", [0.0, 0.0, 1.0, 0.0])), Some((true, 2, jpeg(32)))))),
        (0.03, uisv(29, part("surface_part_0000", Some(("keyframe_1", [1.0, 0.0, 1.0, 0.0])), Some((false, 1, jpeg(64)))))),
        (0.5, uisv(29, part("origin_2", Some(("keyframe_1", [0.0, 0.0, 1.0, 0.0])), None))),
    ]);
    let log = read(&bytes);
    assert_eq!(log.parking.len(), 2);
    let (a, b) = (*log.parking.value(0), *log.parking.value(1));
    assert_eq!((a.id, a.pose.x, a.pose.y), (77, 4.0, 1.0));
    assert_eq!((b.pose.x, a.surface.jpeg, b.surface.jpeg), (5.0, a.surface.jpeg, a.surface.jpeg));
    assert_eq!((a.surface.x, a.surface.y, a.surface.z, a.surface.step()), (1.0, 2.0, 3.0, 0.0375));
    let d = a.dense[2].unwrap();
    assert_eq!((d.layers, d.jpeg.len(), b.dense[2], log.blob(d.jpeg)), (2, 32, None, None));
    // JPEGs stay in the file: re-read the record to get them.
    let (offset, size) = d.jpeg.record().unwrap();
    let block = block::lookup(&log.blocks, offset).unwrap();
    let start = block.physical as usize;
    let data = block.expand(&bytes[start..start + block.stored]).unwrap();
    let record = block.record(&data, offset, size).unwrap();
    assert_eq!(extract(d.jpeg, record).unwrap(), jpeg(32));
    assert!(extract(d.jpeg, &record[1..]).is_err());
    let c = log.channel(29).unwrap();
    assert_eq!((c.packets.len(), c.unsupported), (5, 0));
    let i = log.inspect_file(&bytes, 29, 0).unwrap();
    assert_eq!(get(&i.details, "Pose · X / Y / angle"), &Value::Nums(vec![4.0, 1.0, 0.0]));
    let i = log.inspect_file(&bytes, 29, 4).unwrap();
    assert_eq!(get(&i.details, "Registration"), &Value::Text("Missing current parent".into()));
    let i = log.inspect_file(&bytes, 29, 2).unwrap();
    assert_eq!((get(&i.details, "Layers"), get(&i.details, "JPEG bytes")), (&Value::Num(2.0), &Value::Num(32.0)));
}

#[test]
fn survives_corrupted_payloads() {
    let mut payloads = vec![vehicle(1, 1)];
    let car = Tab::new().u8(0, 1).f32s(2, &[1.0; 6]).f32s(3, &[1.0; 3]).raw(4, &[0; 24]);
    payloads.push(uisv(2, Tab::new().tables(0, vec![car]).tables(1, vec![Tab::new().f32s(2, &[1.0; 6])])));
    payloads.push(uisv(21, Tab::new().u8(3, 0).u32(1, 255).u32(2, 384).vector(5, 3, vec![1, 2, 3])));
    payloads.push(uisv(29, part("surface_part_0000", Some(("ego", [0.0, 0.0, 1.0, 0.0])), Some((false, 1, jpeg(8))))));
    payloads.push(uisv(23, Tab::new().tables(0, vec![Tab::new().vector(4, 1, vec![0; 8])])));
    payloads.push(uisv(9, Tab::new().f64s(26, &[0.8, 0.1]).str(54, "nav").vector(19, 1, vec![0; 8])));
    for p in payloads {
        for i in 0..p.len() {
            for flip in [0x01, 0x80, 0xff] {
                let mut q = p.clone();
                q[i] ^= flip;
                let bytes = file(&[(0.0, q)]);
                let mut b = LogBuilder::new();
                b.push(&bytes);
                if let Ok(log) = b.finish() {
                    for c in &log.channels {
                        for k in 0..c.packets.len() {
                            let _ = log.inspect_file(&bytes, c.id, k);
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn rejects_conflicting_or_unsupported_parking_pins() {
    // Pose heading is inline after the doubles.
    let pose = |lon: f64| [45.0f64.to_le_bytes().as_slice(), &lon.to_le_bytes(), &0.25f32.to_le_bytes()].concat();
    let pin = Tab::new().raw(9, &pose(-90.0));
    let bytes = file(&[
        (0.0, uisv(42, pin)),
        (0.1, uisv(42, Tab::new().raw(9, &pose(-90.0)).raw(13, &pose(-91.0)))),
        (0.2, uisv(42, Tab::new().raw(9, &pose(-90.0)).raw(13, &pose(-90.0)))),
        (0.3, uisv(42, Tab::new().raw(9, &pose(181.0)))),
        (0.4, uisv(42, Tab::new().f64s(9, &[45.0, -90.0]))),
    ]);
    let log = read(&bytes);
    assert_eq!(log.channel(42).unwrap().unsupported, 2);
    assert_eq!(log.targets.len(), 1);
    assert_eq!(log.targets.time(0), 0.2);
    let pin = log.inspect_file(&bytes, 42, 0).unwrap();
    assert_eq!(get(&pin.details, "Parking pin (°, °, ENU rad)"), &Value::Nums(vec![45.0, -90.0, 0.25]));
}

#[test]
fn contour_follows_the_inline_rubberband_table() {
    let ring = |size: usize| {
        let mut b = uisv(15, Tab::new().table(6, Tab::new().raw(1, &vec![0; size - 4])));
        b.extend(360u32.to_le_bytes());
        for _ in 0..360 {
            b.extend([0u8; 4]);
            b.extend((-354i16).to_le_bytes());
            b.extend(280i16.to_le_bytes());
            b.extend([0u8; 4]);
        }
        b
    };
    let mut short = ring(20);
    short.pop();
    let log = read(&file(&[(0.0, ring(16)), (0.1, ring(20)), (0.2, ring(24)), (0.3, short)]));
    assert_eq!(log.channel(15).unwrap().unsupported, 2);
    assert_eq!(log.proximity.len(), 2);
    assert_eq!(log.proximity.value(0), log.proximity.value(1));
    assert_eq!(&log.proximity.value(1)[718..], &[-354, 280]);
    // Flag byte clear: the car doesn't confirm these points.
    assert_eq!(log.proximity_cm.value(1), &[-1; 360]);
}

#[test]
fn nav_intervention_reason_keeps_unknown_codes() {
    let nav = |reason| uisv(9, Tab::new().f64s(26, &[0.1, 0.2]).u32(55, 19).u8(63, reason));
    let bytes = file(&[(0.0, nav(4)), (0.1, nav(99))]);
    let log = read(&bytes);
    let first = log.inspect_file(&bytes, 9, 0).unwrap();
    assert_eq!(get(&first.details, "Intervention count"), &Value::Num(19.0));
    assert_eq!(get(&first.details, "Last intervention"), &Value::Text("ACCELERATOR".into()));
    let second = log.inspect_file(&bytes, 9, 1).unwrap();
    assert_eq!(get(&second.details, "Last intervention"), &Value::Num(99.0));
}

#[test]
fn v2_streaming_and_inspection_use_the_same_virtual_offsets() {
    // Two synthetic speed messages, compressed together by the Go writer.
    let bytes = include_bytes!("../../../testdata/speed.fsdv2");
    let mut file = bytes.to_vec();
    file.extend_from_slice(&bytes[8..]);
    let mut builder = LogBuilder::new();
    for byte in &file {
        builder.push(&[*byte]);
    }
    assert_eq!(builder.received(), file.len() as u64);
    let log = builder.finish().unwrap();
    assert_eq!(log.warning, "");
    assert_eq!(values(&log.speed), vec![42.0; 4]);
    assert_eq!(log.inspect_file(&file, 1, 3).unwrap().status, Status::Read);
    file[bytes.len() + 12] ^= 1;
    assert!(log.inspect_file(&file, 1, 3).is_err());
    file[bytes.len() + 12] ^= 1;
    file[bytes.len() + 8] ^= 1;
    let prefix = read(&file);
    assert_eq!(prefix.records, 2);
    assert!(prefix.warning.contains("checksum"));
    file.pop();
    assert!(read(&file).warning.contains("Incomplete"));
}

#[test]
fn fields_keep_nested_values_and_driver_notices_without_a_fix() {
    let nav = Tab::new().str(52, "Notice").str(53, "Detail").u8(18, 10);
    let bytes = file(&[(0.0, uisv(9, nav))]);
    let log = read(&bytes);
    assert_eq!(log.notices.value(0), "Notice\nDetail");
    assert!(log.notices.sample(0.5).is_none());
    let fields = crate::log::fields::packet_fields(&bytes[20..]).unwrap();
    assert!(fields.contains("AVAILABLE_BOTH"));
    assert!(fields.contains("9.53 · Notice detail"));

    let pts = [420u16, 155, 3141, 65432].into_iter().flat_map(u16::to_le_bytes).collect();
    let group = Tab::new().vector(4, 1, pts);
    let bytes = file(&[(0.0, compressed(&uisv(23, Tab::new().tables(0, vec![group]))))]);
    let fields = crate::log::fields::packet_fields(&bytes[20..]).unwrap();
    assert!(fields.contains("23.0[0].4"));
    assert!(fields.contains("420  155  3141  65432"));

    let bytes = file(&[(0.0, uisv(222, Tab::new().u32(13, 99)))]);
    let fields = crate::log::fields::packet_fields(&bytes[20..]).unwrap();
    assert!(fields.contains("222.13 · unknown"));
    assert!(fields.contains("complete UISV bytes"));
}

#[test]
fn plot_samples_use_wire_indices_and_leave_missing_values_absent() {
    use crate::log::fields::{packet_fields, plot::fields};
    let dest = Tab::new().table(0, Tab::new().u8(0, 1).u8(1, 4))
        .vector(2, 2, vec![4, 10]).u8(3, 3);
    let bytes = file(&[(0.0, compressed(&uisv(42, dest)))]);
    let record = &bytes[20..];
    let text = packet_fields(record).unwrap();
    assert!(text.contains("Park in the driveway"));
    assert!(text.contains("Saved user preference"));
    assert!(text.contains("[1]  10 · Drop off at the entrance"));
    let sample = |id, path: &str, record: &[u8], indices: &[usize]| {
        fields(id).iter().find(|f| f.title.starts_with(path)).unwrap().sample(record, indices, &mut vec![])
    };
    assert_eq!(sample(42, "42.0.1", record, &[]), Some(4.0));
    assert_eq!(sample(42, "42.2[]", record, &[1]), Some(10.0));
    assert_eq!(sample(42, "42.2[]", record, &[2]), None);
    assert_eq!(sample(42, "42.4", record, &[]), None);
    assert_eq!(sample(42, "Sequence", record, &[]), Some(7.0));

    let pts = [420i16, -155, 3141, -2].into_iter().flat_map(i16::to_le_bytes).collect();
    let group = Tab::new().vector(4, 1, pts);
    let bytes = file(&[(0.0, uisv(23, Tab::new().tables(0, vec![group])))]);
    let field = fields(23).into_iter().find(|f| f.title.starts_with("23.0[].4[]") && f.title.contains("#1")).unwrap();
    assert_eq!(field.sample(&bytes[20..], &[0, 0], &mut vec![]), Some(-155.0));
    assert_eq!(field.sample(&bytes[20..], &[1, 0], &mut vec![]), None);
    assert_eq!(field.sample(&bytes[20..30], &[0, 0], &mut vec![]), None);
}

#[test]
fn frozen_paint_expires_while_spatial_paths_continue() {
    let packet = |frame, speed| {
        let mut path = vec![];
        for i in 0..40i16 {
            for v in [i * 210, 0, i * 210 - 135, speed, 0] {
                path.extend(v.to_le_bytes());
            }
        }
        uisv(23, Tab::new().tables(0, vec![]).u16(3, frame).vector(4, 40, path).vector(14, 0, vec![]))
    };
    let bytes = file(&[
        (0.0, packet(1169, 900)),
        (0.6, packet(1169, 950)),
        (0.8, packet(1171, 980)),
        (0.9, uisv(25, Tab::new().u8(0, 1))),
        (1.0, uisv(58, Tab::new().u8(0, 12))),
        (1.1, uisv(6, Tab::new().f32(9, f32::MAX).vector(12, 0, vec![]))),
    ]);
    let log = read(&bytes);
    assert!(log.channels.iter().all(|c| c.unsupported == 0));
    assert_eq!(log.points.packets.len(), 2);
    assert!(log.points.packets.sample(0.61).is_none());
    assert_eq!(log.forecasts.len(), 3);
    let path = log.forecasts.sample(0.61).unwrap();
    assert_eq!((path.duration, path.data[3]), (-1.0, 950));
    assert_eq!(get(&log.inspect_file(&bytes, 58, 0).unwrap().details, "Code 0"), &Value::Num(12.0));
}

#[test]
fn validates_detached_jpegs_without_drawing_unregistered_tiles() {
    let tile = |jpeg| uisv(29, part("dense_part_0007", Some(("keyframe_1", [0.0, 0.0, 1.0, 0.0])), Some((true, 2, jpeg))));
    let bytes = file(&[(0.0, tile(jpeg(32))), (0.1, tile(vec![0; 32]))]);
    let log = read(&bytes);
    assert!(log.parking.is_empty());
    assert_eq!(log.channel(29).unwrap().unsupported, 1);
    assert_eq!(get(&log.inspect_file(&bytes, 29, 0).unwrap().details, "JPEG bytes"), &Value::Num(32.0));
}

#[test]
fn cache_restores_columns_and_original_record_addresses() {
    use super::super::archive::*;
    let bytes = file(&[(0.0, vehicle(0, 0)), (1.0, compressed(&vehicle(2, 1)))]);
    let mut log = read(&bytes);
    log.lanes.set_support(0.5, [2, 3]);
    let a = log.blobs.add(&[11, 12]);
    let b = log.blobs.add(&vec![2; 600 << 10]);
    let mut copy = Log::default();
    let mut page = vec![];
    for i in 0..pages(&log) {
        pack(&log, 112, i, &mut page).unwrap();
        restore(&mut copy, 112, i, &page).unwrap();
        assert!(restore(&mut copy, 113, i, &page).is_none());
        assert!(restore(&mut copy, 112, i + 1, &page).is_none());
        page[0] ^= 1;
        assert!(restore(&mut copy, 112, i, &page).is_none());
    }
    assert_eq!(copy.lanes.support.sample(0.6), Some(&[2, 3]));
    assert_eq!(copy.blob(a), log.blob(a));
    assert_eq!(copy.blob(b), log.blob(b));
    assert_eq!(copy.records, log.records);
    assert_eq!(copy.poses, log.poses);
    assert_eq!(copy.motion.sample(1.2), log.motion.sample(1.2));
    assert_eq!(copy.inspect_file(&bytes, 1, 1), log.inspect_file(&bytes, 1, 1));
}

#[test]
fn map_replies_stay_out_of_the_apes_sequence_and_cross_live_windows() {
    use super::super::map::tests::{graph, on, GRAPH, MATCH};
    let reply = |name: &str, body: Vec<u8>| {
        finish(&Tab::new().u8(1, ape::MAP_REPLY).table(2, Tab::new().str(0, name).vector(1, body.len(), body)), Some(b"UISV"))
    };
    let bytes = file(&[(0., vehicle(0, 1)), (0.1, reply(GRAPH, graph(&[7]))), (11., reply(GRAPH, graph(&[8]))), (11.1, reply(MATCH, on(1, 8))),
        (11.2, reply("/tm_server/getVehicleState", vec![1])), (11.3, reply(GRAPH, vec![0x0a, 9]))]);
    let mut b = LogBuilder::new();
    b.push(&bytes);
    let c = b.log.channel(ape::MAP_REPLY).unwrap();
    assert_eq!((b.log.warning.as_str(), c.packets.len(), c.unsupported, b.log.sequence.absent), ("", 5, 2, 0));
    let mut next = LogBuilder::new();
    next.continue_live(&b);
    for log in [&b.log, &next.log] {
        assert_eq!(log.map_edge(11.5).map(|e| e.id), Some(8));
    }
    // The car doesn't repeat its graph: roads described long ago stay.
    assert_eq!([&b.log, &next.log].map(|l| l.map_edges.len()), [2, 2]);
}

#[test]
fn images_follow_content_and_repeated_packets_keep_their_own_addresses() {
    let tile = |n| uisv(29, part("surface_part_0000", Some(("ego", [1.0, 0.0, 1.0, 0.0])), Some((false, 1, jpeg(n)))));
    let scan = || uisv(21, Tab::new().u8(3, 0).u32(1, 255).u32(2, 384).vector(5, 3, vec![1, 2, 3]));
    let bytes = file(&[(0.0, tile(11)), (0.1, tile(12)), (0.2, tile(11)), (0.3, scan()), (0.4, scan())]);
    let log = read(&bytes);
    let image = |i| log.parking.value(i).surface.jpeg;
    assert_ne!(image(0), image(1));
    assert_eq!(image(0), image(2));
    assert_eq!(log.raster.value(0).value, log.raster.value(1).value);
    let packets = &log.channel(29).unwrap().packets;
    assert_ne!(packets[0].offset(), packets[2].offset());
    let inspect = log.inspect_file(&bytes, 29, 1).unwrap();
    assert_eq!(get(&inspect.details, "JPEG bytes"), &Value::Num(12.0));
}

#[test]
fn grounded_objects_cross_live_window_boundaries_without_a_new_report() {
    use crate::analysis::{landmark_hold::held, pose::{pose_at, Poses}};
    let mut prior = LogBuilder::new();
    let append = |log: &mut Log, i: u32| {
        let t = f64::from(i) * 0.02;
        let east = (4. * t) as f32;
        add_pose(&mut log.poses, t, 1, east, 0., 0.);
        if (300..=320).contains(&i) {
            log.landmarks.stage(Landmark { dimensions: [0.; 3], x: 50. - east, y: 1., height: 0., yaw: 0., value: 0, id: 0, kind: 34 }).unwrap();
        }
        log.landmarks.commit(t, ());
        log.duration = t;
    };
    for i in 0..=500 {
        append(&mut prior.log, i);
    }
    let mut next = LogBuilder::new();
    next.continue_live(&prior);
    for i in 501..=550 {
        append(&mut prior.log, i);
        append(&mut next.log, i);
    }
    let cones = |log: &Log| {
        let now = pose_at(&log.poses, log.duration);
        held(&log.landmarks, Poses::Local(&log.poses), log.duration, now.as_ref(), |k| k == 34)
    };
    let expected = cones(&prior.log);
    assert_eq!(expected.len(), 1);
    assert!((expected[0].x - 6.).abs() < 0.1);
    assert_eq!(cones(&next.log), expected);
    next.log.poses.last_mut().unwrap().gap = true;
    assert!(cones(&next.log).is_empty());
}

#[test]
fn live_rollover_preserves_the_full_vote_for_a_ground_object() {
    use crate::analysis::{landmark_hold::held, pose::{pose_at, Poses}};
    let mut prior = LogBuilder::new();
    // The oldest vote breaks the tie between cone and post. The last
    // packet is still current when the next window starts.
    for i in 0..=48 {
        let t = f64::from(i) * 0.25;
        add_pose(&mut prior.log.poses, t, 1, 0., 0., 0.);
        let kind = if i < 25 { 34 } else { 45 };
        prior.log.landmarks.stage(Landmark { dimensions: [0.; 3], x: 12., y: 0., height: 0., yaw: 0., value: 0, id: 7, kind }).unwrap();
        prior.log.landmarks.commit(t, ());
    }
    prior.log.duration = 12.25;
    add_pose(&mut prior.log.poses, prior.log.duration, 1, 0., 0., 0.);
    let mut next = LogBuilder::new();
    next.continue_live(&prior);
    let objects = |log: &Log| {
        let now = pose_at(&log.poses, log.duration);
        held(&log.landmarks, Poses::Local(&log.poses), log.duration, now.as_ref(), |_| true)
    };
    let expected = objects(&prior.log);
    assert_eq!(expected.len(), 1);
    assert_eq!(expected[0].kind, 34);
    assert_eq!(objects(&next.log), expected);
}

#[test]
fn live_roadside_keeps_the_two_latest_fresh_scans_including_an_empty_one() {
    let mut prior = LogBuilder::new();
    let point = ObsPoint { x: 4., y: 5., z: 0.8, color: 0 };
    for time in [0., 0.1, 0.2] {
        prior.log.edges.stage(point).unwrap();
        prior.log.edges.commit(time, ());
    }
    prior.log.edges.commit(0.3, ());
    prior.log.duration = 1.;
    let mut next = LogBuilder::new();
    next.continue_live(&prior);
    let scans = &next.log.edges;
    assert_eq!(scans.len(), 2);
    assert_eq!((scans.time(0), scans.time(1)), (0.2, 0.3));
    assert_eq!(scans.items(0), &[point]);
    assert!(scans.items(1).is_empty());
    next.log.duration = 2.;
    let mut expired = LogBuilder::new();
    expired.continue_live(&next);
    assert!(expired.log.edges.is_empty());
}

#[test]
fn stopped_live_map_keeps_its_approach_across_rollover() {
    use crate::analysis::{geo::Registration, pose::{pose_at, Poses}, route::geographic};
    let mut prior = LogBuilder::new();
    let origin = (47.377_f64.to_radians(), 8.54_f64.to_radians());
    for i in 0..=4200 {
        let t = f64::from(i) / 60.;
        let east = 8. * t.min(45.);
        let (lat, lon) = geographic(origin, east, 0.);
        let log = &mut prior.log;
        add_fix(&mut log.route, t, lat, lon, 0.);
        add_pose(&mut log.poses, t, 1, east as f32, 0., 0.);
        log.duration = t;
    }
    let registered = |log: &Log| {
        let pose = pose_at(&log.poses, log.duration);
        Registration::default().at(&log.route, Poses::Local(&log.poses), pose.as_ref(), log.duration)
    };
    let mut next = LogBuilder::new();
    next.continue_live(&prior);
    let before = registered(&prior.log).unwrap();
    assert!(before.quality > 0.5);
    assert_eq!(registered(&next.log), Some(before));
}

#[test]
fn forward_correction_keeps_its_camera_and_paving_through_live_refreshes() {
    use crate::analysis::{clearance::park_view, manoeuvre::manoeuvring};
    use crate::log::ape;
    let mut prior = LogBuilder::new();
    prior.log.gears.change(0., ape::DRIVE);
    prior.log.gears.change(10., ape::REVERSE);
    prior.log.gears.change(15., ape::DRIVE);
    for i in 0..=220 {
        let t = f64::from(i) / 10.;
        prior.log.speed.push(t, if (10. ..15.).contains(&t) { -3. } else { 2. });
    }
    prior.log.duration = 22.;
    let mut next = LogBuilder::new();
    next.continue_live(&prior);
    let camera = |log: &Log| park_view(log, log.duration);
    assert_eq!(camera(&next.log), camera(&prior.log));
    assert_eq!(camera(&next.log).lift, 1.);
    assert_eq!(manoeuvring(&next.log, 22.), 1.);

    next.log.gears.change(22., ape::REVERSE);
    next.log.duration = 22.1;
    let mut again = LogBuilder::new();
    again.continue_live(&next);
    assert_eq!(camera(&again.log).lift, 1.);
    assert_eq!(camera(&again.log), camera(&next.log));
    assert_eq!(again.log.gears.len(), 3);

    for (t, gear) in [(22.2, ape::DRIVE), (22.3, ape::REVERSE), (22.4, ape::DRIVE)] {
        again.log.gears.change(t, gear);
        again.log.speed.push(t, 2.);
    }
    again.log.duration = 22.5;
    let mut fresh = LogBuilder::new();
    fresh.continue_live(&again);
    assert_eq!(camera(&fresh.log), camera(&again.log));
    assert!((camera(&fresh.log).lift - 1.).abs() < 1e-6);
}

#[test]
fn stationary_record_clock_cannot_grow_the_retained_history() {
    let mut prior = LogBuilder::new();
    for i in 0..4500 {
        let log = &mut prior.log;
        add_pose(&mut log.poses, 0., 1, i as f32 / 100., 0., 0.);
        add_fix(&mut log.route, 0., 0.4, 0.2 + f64::from(i) * 1e-9, 0.);
        log.landmarks.commit(0., ());
        log.speed.push(0., 0.);
    }
    let mut next = LogBuilder::new();
    next.continue_live(&prior);
    assert_eq!(next.log.poses.len(), 4096);
    assert_eq!(next.log.poses.last(), prior.log.poses.last());
    assert_eq!(next.log.route.len(), 4097);
    assert_eq!(next.log.route[0], prior.log.route[0]);
    assert!(next.log.route[1].gap);
    assert_eq!(next.log.landmarks.len(), 1024);
    assert_eq!(next.log.speed.len(), 2048);
}

#[test]
fn brake_taps_survive_seeks_and_live_rollover_but_expire() {
    let packet = vehicle(1, 0);
    let mut builder = LogBuilder::new();
    for (ms, source) in [(0, "sender"), (20, "sender;brake=1"), (40, "sender;brake=0"), (60, "sender;brake=1")] {
        builder.live_record(frame::Record {
            offset: 0,
            time_ns: ms * 1_000_000,
            source: source.as_bytes(),
            payload: &packet,
        }).unwrap();
    }
    let lamps = &builder.log().brakes;
    assert_eq!(lamps.sample(0.05), Some(&false));
    assert_eq!(lamps.sample(0.02), Some(&true));
    assert_eq!(lamps.sample(0.), None);
    let mut next = LogBuilder::new();
    next.continue_live(&builder);
    assert_eq!(next.log().brakes.sample(0.1), Some(&true));
    assert_eq!(next.log().brakes.sample(0.6), None);
}

#[test]
fn source_tags_parse_in_any_order_and_ignore_garbage() {
    let t = |brake, state, lights| Tags { brake, state, lights, ..Tags::default() };
    for (source, want) in [
        ("sender", t(None, None, None)),
        ("1.2.3.4:5", t(None, None, None)),
        ("sender;brake=1", t(Some(true), None, None)),
        ("sender;state=513", t(None, Some(513), None)),
        ("sender;lights=0", t(None, None, Some(0))),
        ("sender;lights=55", t(None, None, Some(55))),
        ("sender;brake=0;state=65535;lights=255", t(Some(false), Some(65535), Some(255))),
        ("sender;lights=48;state=3;brake=1", t(Some(true), Some(3), Some(48))),
        ("sender;future=x;brake=1;state=4;lights=16;more", t(Some(true), Some(4), Some(16))),
        ("sender;brake=2;state=65536;lights=256", t(None, None, None)),
        ("sender;brake=;state=;lights=", t(None, None, None)),
        ("sender;state=+4;brake=true;lights=+1", t(None, None, None)),
        ("sender;state=-1;state=x1;lights=-1;lights=x1", t(None, None, None)),
        ("sender;brakes=1;statex=1;light=1", t(None, None, None)),
    ] {
        assert_eq!(Tags::parse(source), want, "{source}");
    }
    let omit = |source| Tags::parse(source).omit;
    assert_eq!((omit("sender;brake=1;omit=24"), omit("sender;omit=-1"), omit("sender;omit=")), (24, 0, 0));
    assert_eq!(omit("sender;omit=99999999999999999999"), 0);
}

#[test]
fn the_host_tells_the_weather_and_a_live_window_keeps_it() {
    let packet = vehicle(1, 0);
    let mut builder = LogBuilder::new();
    for (ms, source) in [(0, "sender;weather=90/1.5/0/2"), (900, "sender;weather=bad"), (1000, "sender")] {
        builder.live_record(frame::Record { offset: 0, time_ns: ms * 1_000_000, source: source.as_bytes(), payload: &packet }).unwrap();
    }
    let told = builder.log().weather.sample(1.).copied().unwrap();
    assert_eq!((told.cloud, told.rain, told.depth), (0.9, 1.5, 2.));
    let mut next = LogBuilder::new();
    next.continue_live(&builder);
    assert_eq!(next.log().weather.sample(1.5), Some(&told));
    assert_eq!(next.log().weather.sample(3.), None, "the host stopped telling");
}

#[test]
fn lights_hold_between_refreshes_expire_when_stale_and_survive_live_rollover() {
    let packet = vehicle(1, 0);
    let mut builder = LogBuilder::new();
    for (ms, source) in [
        (0, "sender"),
        (20, "sender;lights=0"),
        (500, "sender;lights=255"),
        (1500, "sender;lights=48"),
        (1600, "sender;lights=bad"),
        (5000, "sender"),
    ] {
        builder.live_record(frame::Record {
            offset: 0,
            time_ns: ms * 1_000_000,
            source: source.as_bytes(),
            payload: &packet,
        }).unwrap();
    }
    let log = builder.log();
    assert_eq!(log.lights.len(), 3);
    assert_eq!(log.lights.sample(0.), None);
    assert_eq!(log.lights.sample(0.1), Some(&0), "explicit off stays distinct from missing");
    // Bits 6-7 are masked off on ingest.
    assert_eq!(log.lights.sample(0.8), Some(&crate::ui::lights::MASK));
    assert_eq!(log.lights.sample(3.5), Some(&48), "held between refreshes");
    assert_eq!(log.lights.sample(4.1), None, "expired when recorder stops reporting");
    let mut next = LogBuilder::new();
    next.continue_live(&builder);
    assert_eq!(next.log().lights.sample(3.5), Some(&48));
    assert_eq!(next.log().lights.sample(4.1), None);
    let old = read(&file(&[(0., vehicle(1, 0)), (1., vehicle(1, 0))]));
    assert!(old.lights.is_empty());
}

#[test]
fn only_a_valid_supercharger_row_adds_neighbours() {
    let parse = |s: &str| Tags::parse(s).charger;
    assert_eq!(parse("host;stalls=2/7;charger=supercharger"), Some(Charger::SuperchargerRow { left: 1, right: 5 }));
    assert_eq!(parse("host;charger=wall;stalls=2/7"), Some(Charger::Wall));
    assert_eq!(parse("host;stalls=1/7"), None);
    for bad in ["0/7", "8/7", "2/999", "1/65", "2"] {
        assert_eq!(parse(&format!("host;charger=supercharger;stalls={bad}")), Some(Charger::Supercharger));
    }
}

#[test]
fn charger_is_independent_of_the_door_and_expires_across_rollover() {
    let packet = vehicle(1, 0);
    let mut builder = LogBuilder::new();
    for (ms, source) in [
        (0, "sender;state=64"), (100, "sender;charger=generic"), (200, "sender;charger=off"),
        (300, "sender;charger=wall"), (400, "sender;charger=supercharger"), (500, "sender;charger=?"),
    ] {
        builder.live_record(frame::Record {
            offset: 0, time_ns: ms * 1_000_000, source: source.as_bytes(), payload: &packet,
        }).unwrap();
    }
    let c = &builder.log().charger;
    assert_eq!(c.sample(0.), None);
    assert_eq!(c.sample(0.15), Some(&Charger::Generic));
    assert_eq!(c.sample(0.25), Some(&Charger::Disconnected));
    assert_eq!(c.sample(0.35), Some(&Charger::Wall));
    let mut next = LogBuilder::new();
    next.continue_live(&builder);
    assert_eq!(next.log().charger.sample(2.), Some(&Charger::Supercharger));
    assert_eq!(next.log().charger.sample(3.), None);
}

#[test]
fn openings_hold_between_refreshes_expire_when_stale_and_survive_live_rollover() {
    let packet = vehicle(1, 0);
    let mut builder = LogBuilder::new();
    for (ms, source) in [
        (0, "sender"), (20, "sender;brake=1;state=1"), (1020, "sender;state=1"),
        (1060, "sender;brake=0;state=133"), (1080, "sender;state=junk"), (5000, "sender"),
    ] {
        builder.live_record(frame::Record {
            offset: 0,
            time_ns: ms * 1_000_000,
            source: source.as_bytes(),
            payload: &packet,
        }).unwrap();
    }
    let log = builder.log();
    assert_eq!(log.openings.len(), 3);
    assert_eq!(log.openings.sample(0.), None);
    assert_eq!(log.openings.sample(0.9), Some(&1), "held between refreshes");
    // Park bit 7 is the viewer's, never the recorder's.
    assert_eq!(log.openings.sample(3.), Some(&5));
    assert_eq!(log.openings.sample(3.6), None, "recorder stopped reporting");
    assert_eq!(log.brakes.sample(0.03), Some(&true));
    let mut next = LogBuilder::new();
    next.continue_live(&builder);
    assert_eq!(next.log().openings.sample(2.), Some(&5));
    // Files without tags have no openings.
    let old = read(&file(&[(0., vehicle(1, 0)), (1., vehicle(1, 0))]));
    assert!(old.openings.is_empty());
}

#[test]
fn minor_warning_uses_vehicle_indicator_independently_of_engagement() {
    let log = read(&file(&[
        (0., vehicle(0, 1)), (0.1, vehicle(1, 0)),
        (0.2, uisv(1, Tab::new().f32(1, 25.))), (0.3, vehicle(3, 1)),
    ]));
    assert!(!log.signaling(0.05));
    assert!(log.signaling(0.15));
    assert!(!log.signaling(0.25));
    assert!(log.signaling(0.35));
    assert!(!log.signaling(0.9));
}

#[test]
fn warnings_follow_packet_indices_and_clear_on_reorder() {
    let car = |id, state| Tab::new().u8(0, 1).u8(1, state).u16(5, id)
        .f32s(2, &[10., 0., 0., 0., 0., 0.]).f32s(3, &[2., 1.5, 5.]);
    let pair = || Tab::new().tables(0, vec![car(1, 4), car(14, 0)]);
    let log = read(&file(&[
        (0., uisv(2, pair().f32(4, 0.6).u32(5, 1))),
        (0.1, uisv(2, Tab::new().tables(0, vec![car(14, 7), car(1, 0)]).f32(4, 1.))),
        (0.2, uisv(2, pair().f32(4, 1.).u32(5, 65535))),
        (0.3, uisv(2, pair().f32(4, f32::NAN))),
        (0.4, uisv(2, Tab::new().tables(0, vec![]))),
    ]));
    let alerts = |time| log.tracks.items(log.tracks.sample(time).unwrap()).iter()
        .map(|t| (t.id, t.alert.state, t.alert.headway)).collect::<Vec<_>>();
    assert_eq!(alerts(0.15), [(14, 7, 255), (1, 0, 0)]);
    assert_eq!(alerts(0.05), [(1, 4, 0), (14, 0, 153)]);
    for t in [0.25, 0.35] {
        assert_eq!(alerts(t), [(1, 4, 0), (14, 0, 0)]);
    }
    assert!(alerts(0.45).is_empty());
    assert!(log.tracks.sample(1.).is_none());
}

#[test]
fn lane_intervention_refreshes_and_clears_independently_of_geometry() {
    let support = |side, action| uisv(8, Tab::new().table(3, Tab::new().u8(0, side).u8(2, action)));
    let log = read(&file(&[
        (0., support(1, 3)), (0.4, support(1, 3)), (0.8, support(2, 4)), (0.9, support(0, 0)),
        (1., support(1, 2)), (1.1, uisv(8, Tab::new())),
    ]));
    let state = |t| log.lanes.support.sample(t).copied();
    assert_eq!(state(0.75), Some([1, 3]));
    assert_eq!(state(0.85), Some([2, 4]));
    assert_eq!(state(0.95), Some([0, 0]));
    assert_eq!(state(1.2), Some([0, 0]));
    assert_eq!(state(1.7), None);
}

/// The website's demo (scripts/zurich.mjs) must stay a drive that nobody
/// made: every position in Zurich's centre, and every message readable.
#[test]
fn the_demo_drive_reads_whole_and_stays_in_zurich() {
    let log = read(include_bytes!("../../../../public/examples/zurich.fsdv2"));
    assert_eq!(log.warning, "");
    assert!(log.duration > 120., "{}", log.duration);
    for id in [1, 2, 3, 4, 9, 23, ape::MAP_REPLY] {
        let c = log.channel(id).unwrap();
        assert_eq!((c.empty, c.unsupported), (0, 0), "type {id}");
    }
    assert_eq!((log.sequence.missing, log.sequence.absent), (0, 0));
    // The mocked map service has it on a road all along, once over a bridge.
    let roads: Vec<_> = (1..log.duration as u32).map(|t| log.map_edge(t.into()).unwrap()).collect();
    assert!(roads.iter().all(|e| e.class.is_some() && e.line.len() > 1));
    let mut bridge: Vec<_> = roads.iter().map(|e| e.bridge).collect();
    bridge.dedup();
    assert_eq!(bridge, [false, true, false]);
    let mut limits: Vec<_> = roads.iter().map(|e| e.limit).collect();
    limits.dedup();
    assert_eq!(limits, [50, 30, 50]);
    assert!(log.route.len() > 500);
    for f in &log.route {
        let (lat, lon) = (f.lat.to_degrees(), f.lon.to_degrees());
        assert!((47.362..47.368).contains(&lat) && (8.533..8.548).contains(&lon), "{lat}, {lon}");
    }
    assert_eq!([0., 30., log.duration].map(|t| log.gear_at(t)), [ape::PARK, ape::DRIVE, ape::PARK]);
    // Speed is km/h and agrees with the poses.
    let (a, b) = (log.poses.first().unwrap(), log.poses.last().unwrap());
    let driven: f64 = values(&log.speed).iter().map(|&v| f64::from(v) / 3.6 * 0.05).sum();
    assert!((driven - (b.meters - a.meters)).abs() < 20., "{driven} m, {} m", b.meters);
    assert!(log.poses.iter().all(|p| !p.gap || p.time == a.time));
    let states: Vec<_> = (0..log.signals.len()).flat_map(|i| log.signals.items(i)).map(|s| s.state).collect();
    assert!(states.contains(&1) && states.contains(&2), "red, then green");
    assert!((0..log.tracks.len()).any(|i| log.tracks.items(i).len() > 8), "traffic");
    // It keeps to the limit of the 30 zone, and brakes for it with its lamps lit.
    let zone = roads.iter().position(|e| e.limit == 30).unwrap() as f64;
    assert!(log.speed.sample(zone + 2.).is_some_and(|&v| v < 31.) && log.brakes.sample(zone - 1.) == Some(&true));
    // Somebody ahead is the one it follows.
    let lead = |i: usize| log.tracks.items(i).iter().filter(|t| t.alert.lead).count();
    assert!((0..log.tracks.len()).all(|i| lead(i) < 2) && (0..300).all(|i| lead(i) == 1));
}

/// It never touches anyone: parked, walking or crossing.
#[test]
fn the_demo_drive_is_clear_ahead() {
    let log = read(include_bytes!("../../../../public/examples/zurich.fsdv2"));
    for (i, pose) in log.poses.iter().enumerate().step_by(4) {
        let Some(n) = log.tracks.index_at(pose.time).filter(|_| i > 0) else { continue };
        for t in log.tracks.items(n) {
            // Beside the car itself, from bumper to bumper.
            let beside = (-1. - 0.5 * t.length..3.9 + 0.5 * t.length).contains(&t.x);
            let (s, c) = t.yaw.sin_cos();
            let half = 0.5 * (t.width * c.abs() + t.length * s.abs());
            assert!(!beside || t.y.abs() - half > 0.96, "{} at {:.1}, {:.2} after {:.1} s", t.kind, t.x, t.y, pose.time);
        }
    }
}

/// It is where people see what the viewer can draw: every class of road
/// user and object the car can report passes close by.
#[test]
fn the_demo_drive_shows_everything() {
    let log = read(include_bytes!("../../../../public/examples/zurich.fsdv2"));
    let near = |x: f32, y: f32| (0. ..40.).contains(&x) && y.abs() < 14.;
    let missing = |seen: &dyn Fn(u8) -> bool, classes: usize| (0..classes as u8).filter(|&k| !seen(k)).collect::<Vec<_>>();
    let mut fixed = [false; 102];
    // The car can't tell what a light shows until it is close.
    for i in 0..log.landmarks.len() {
        for l in log.landmarks.items(i) { fixed[usize::from(l.kind)] |= near(l.x, l.y) || l.state() == 0 && (2..=27).contains(&l.kind); }
    }
    assert_eq!(missing(&|k| fixed[usize::from(k)], fixed.len()), [0u8; 0]);
    let mut tracks = [false; ape::OBJECTS.len()];
    for i in 0..log.tracks.len() {
        for t in log.tracks.items(i) { tracks[usize::from(t.kind)] |= near(t.x, t.y); }
    }
    assert_eq!(missing(&|k| tracks[usize::from(k)], tracks.len()), [0u8; 0]);
    let states: Vec<_> = (0..log.signals.len()).flat_map(|i| log.signals.items(i)).map(|s| s.state).collect();
    assert_eq!(missing(&|k| states.contains(&k), 6), [0u8; 0]);
}

/// Dev tool for park assist screenshots (docs/viewer.md § Park assist):
/// a 16 s reverse into a bay between two parked cars, ending 25 cm from
/// a wall. 20 Hz type 1 (Reverse, then Park), 10 Hz type 2 tracks for the
/// parked cars and type 15 contours ray-cast against them and the wall.
/// `FSDVIZ_PARK_OUT=park.fsdv2 cargo test parking_fixture -- --ignored`
#[test]
#[ignore]
fn parking_fixture() {
    const WB: f64 = 2.875;
    let body = crate::analysis::clearance::Footprint::from_bounds(-3.73, 0.97, 1.05, WB);
    // World: final rear axle at the origin facing +x, y left.
    let cars = [[1.4, 2.65], [1.4, -2.65]].map(|[x, y]| (x, y, 4.7 / 2.0, 1.9 / 2.0));
    let mut walls: Vec<[[f64; 2]; 2]> = vec![[[-1.25, -8.0], [-1.25, 8.0]]];
    for (x, y, hl, hw) in cars {
        let c = [[x - hl, y - hw], [x + hl, y - hw], [x + hl, y + hw], [x - hl, y + hw]];
        walls.extend((0..4).map(|i| [c[i], c[(i + 1) % 4]]));
    }
    // Reverse speed (m/s) and handwheel (°) over time.
    let speed = |t: f64| match t {
        t if !(1.5..13.0).contains(&t) => 0.0,
        t if t < 3.0 => 0.9 * (t - 1.5) / 1.5,
        t if t < 10.0 => 0.9,
        t => 0.9 * (13.0 - t) / 3.0,
    };
    let wheel = |t: f64| match t {
        t if t < 7.0 => -420.0,
        t if t < 8.5 => -420.0 * (8.5 - t) / 1.5,
        _ => 0.0,
    };
    let dt = 0.05;
    let n = (16.0 / dt) as usize;
    // Integrate backwards from the final pose so the bay is exact.
    let mut states = vec![[0.0f64; 3]; n + 1];
    for i in (0..n).rev() {
        let t = i as f64 * dt;
        let [x, y, h] = states[i + 1];
        let v = -speed(t);
        let k = (-wheel(t).to_radians() / 12.0).clamp(-0.7, 0.7).tan() / WB;
        states[i] = [x - v * h.cos() * dt, y - v * h.sin() * dt, h - v * k * dt];
    }
    let ray = |o: [f64; 2], d: [f64; 2]| {
        walls.iter().filter_map(|[a, b]| {
            let (ex, ey) = (b[0] - a[0], b[1] - a[1]);
            let den = d[0] * ey - d[1] * ex;
            if den.abs() < 1e-9 {
                return None;
            }
            let (wx, wy) = (a[0] - o[0], a[1] - o[1]);
            let (t, u) = ((wx * ey - wy * ex) / den, (wx * d[1] - wy * d[0]) / den);
            (t > 0.0 && (0.0..=1.0).contains(&u)).then_some(t)
        }).fold(f64::INFINITY, f64::min)
    };
    let mut records = vec![];
    for (i, &[x, y, h]) in states.iter().enumerate().take(n) {
        let t = i as f64 * dt;
        let gear = if t < 14.5 { ape::REVERSE } else { ape::PARK };
        let mut pose = 441u32.to_le_bytes().to_vec();
        for v in [x as f32, y as f32, h as f32] {
            pose.extend(v.to_le_bytes());
        }
        // Recordings report reverse speed as negative km/h.
        let vehicle = Tab::new().u8(0, gear).f32(1, (-speed(t) * 3.6) as f32).f32(2, wheel(t) as f32).raw(11, &pose);
        records.push((t, uisv(1, vehicle)));
        if i % 2 != 0 {
            continue;
        }
        let (c, s) = (h.cos(), h.sin());
        let local = |px: f64, py: f64| ((px - x) * c + (py - y) * s, -(px - x) * s + (py - y) * c);
        let parked = cars.iter().enumerate().map(|(id, &(cx, cy, _, _))| {
            let (f, l) = local(cx, cy);
            // UISV yaw increases clockwise.
            Tab::new().u8(0, 1).f32s(2, &[f as f32, l as f32, 0.0, 0.0, 0.0, h as f32]).f32s(3, &[1.9, 1.45, 4.7]).u16(5, id as u16 + 1)
        }).collect();
        records.push((t + 0.01, uisv(2, Tab::new().tables(0, parked))));
        let origin = [x + 1.45 * c, y + 1.45 * s];
        let mut ring = uisv(15, Tab::new().table(6, Tab::new().raw(1, &[0; 12])));
        ring.extend(360u32.to_le_bytes());
        for k in 0..360 {
            let a = h + (k as f64).to_radians();
            let hit = ray(origin, [a.cos(), a.sin()]).min(7.0);
            let (f, l) = local(origin[0] + hit * a.cos(), origin[1] + hit * a.sin());
            // The car's own clearance and flag, set on every hit.
            let cm = (body.distance([-l, -f]) * 100.0).round() as i16;
            ring.extend([0u8; 4]);
            for v in [(f * 100.0).round() as i16, (l * 100.0).round() as i16, cm] {
                ring.extend(v.to_le_bytes());
            }
            ring.extend([u8::from(hit < 7.0), 0]);
        }
        records.push((t + 0.02, ring));
    }
    let bytes = file(&records);
    let log = read(&bytes);
    assert_eq!(log.proximity.len(), n / 2);
    assert!(log.proximity_cm.value(n / 2 - 1).iter().any(|&cm| (20..40).contains(&cm)));
    assert_eq!(log.gear_at(5.0), ape::REVERSE);
    let start = states[0];
    eprintln!("start {start:?}, {} records", log.records);
    std::fs::write(std::env::var("FSDVIZ_PARK_OUT").expect("set FSDVIZ_PARK_OUT"), bytes).unwrap();
}

#[test]
fn lead_identity_survives_zero_tint_and_lamp_bits_remain_independent() {
    let car = |id| Tab::new().u8(0, 1).u16(5, id).u8(12, 3)
        .f32s(2, &[10., 0., 0., 0., 0., 0.]).f32s(3, &[2., 1.5, 5.]);
    let pair = || Tab::new().tables(0, vec![car(7), car(12)]);
    let log = read(&file(&[
        (0., uisv(2, pair().u32(5, 1))),
        (0.1, uisv(2, pair().f32(4, 0.0001))),
        (0.2, uisv(2, pair().f32(4, -1.).u32(5, 1))),
        (0.3, uisv(2, pair())),
    ]));
    let tracks = |time| log.tracks.items(log.tracks.sample(time).unwrap());
    let lead = |time| tracks(time).iter().find(|t| t.alert.lead).map(|t| t.id);
    assert_eq!(lead(0.05), Some(12));
    assert_eq!(lead(0.15), Some(7));
    assert_eq!(lead(0.25), None);
    assert_eq!(lead(0.35), None);
    let t = tracks(0.15)[0];
    assert_eq!(t.alert.headway, 0);
    assert_eq!(t.alert.lamp_flags, 3);
    assert_eq!(t.indicator, Some(Indicator::Left));
}

#[test]
fn preserves_static_dimensions_and_unidentified_furniture() {
    let furniture = |kind| Tab::new().u8(0, kind).f32s(11, &[11., -3., 0.]);
    let cone = Tab::new().u8(0, 34).f32s(2, &[11., -3., 0., 0., 0., 0.]).f32s(3, &[0.4, 0.8, 0.4]).u32(4, 51);
    let log = read(&file(&[
        (0., uisv(2, Tab::new().tables(1, vec![cone]))),
        (0.1, uisv(3, Tab::new().tables(0, vec![furniture(5), furniture(23), furniture(3)]))),
    ]));
    let cone = log.landmarks.items(0)[0];
    assert_eq!((cone.dimensions, cone.id, cone.label().as_str()), ([0.4, 0.8, 0.4], 51, "Cone"));
    assert_eq!(log.furniture.items(0).iter().map(|o| o.color).collect::<Vec<_>>(), [5, 23]);
}

#[test]
fn maneuver_without_gps_expires_and_preserves_counter() {
    let packet = Tab::new().u8(1, 2).u8(18, 26).u8(47, 3).u32(55, 19).u8(63, 4);
    let log = read(&file(&[(0., uisv(9, packet))]));
    assert_eq!(log.nav_states.sample(0.), Some(&NavState {
        behavior: 2, status: 0, lane_change: 26, counter: 19, reason: 4,
    }));
    assert!(log.nav_states.sample(0.5).is_none());
}

#[cfg(feature = "native")]
#[test]
fn native_live_keeps_tags_and_accounting_on_diagnostic_packets() {
    let payload = uisv(31, Tab::new().u32(0, 4));
    let mut live = LogBuilder::new();
    let mut record = frame::Record { offset: 0, time_ns: 0, source: b"sender;brake=1", payload: &payload };
    live.live_record(record).unwrap();
    record.time_ns = 100_000_000;
    live.live_record(record).unwrap();
    assert_eq!(live.log().records, 2);
    assert_eq!(live.log().duration, 0.1);
    assert_eq!(live.live_bytes(), 2 * record.size() as u64);
    assert_eq!(live.log().brakes.sample(0.1), Some(&true));
    assert!(live.log().channel(31).is_none());
}

#[test]
fn file_backed_rasters_stay_out_of_blobs_and_warm_cache() {
    let layer = |kind: u8, frame: u16, data: &[u8]| {
        Tab::new().u8(3, kind).u32(1, 255).u32(2, 384).vector(5, data.len(), data.to_vec()).u16(6, frame)
    };
    let bytes = file(&[
        (0.0, uisv(21, layer(0, 1, &[10, 20, 30]))),
        (0.02, uisv(21, layer(4, 1, &[40, 50]))),
        (0.04, uisv(21, layer(9, 1, &[60, 70, 80, 90]))),
    ]);
    let mut b = LogBuilder::file_backed();
    b.push(&bytes);
    let log = b.finish().unwrap();
    let scan = *log.raster.value(0);
    // Pixels and Area stay file-backed; Feature stays in memory.
    assert!(scan.value.record().is_some());
    assert!(scan.area.unwrap().record().is_some());
    assert!(scan.feature.unwrap().record().is_none());
    assert_eq!(log.with_blob(scan.value, <[u8]>::to_vec), Some(vec![10, 20, 30]));
    assert_eq!(log.with_blob(scan.area.unwrap(), <[u8]>::to_vec), Some(vec![40, 50]));
    assert_eq!(log.with_blob(scan.feature.unwrap(), <[u8]>::to_vec), Some(vec![60, 70, 80, 90]));
    // A fresh clone starts with an empty transient cache and records misses.
    let cold = log.clone();
    assert_eq!(cold.with_blob(scan.value, <[u8]>::to_vec), None);
    let (off, _) = scan.value.record().unwrap();
    assert_eq!(cold.raster_cache.take_wanted(), vec![off]);
    cold.raster_cache.insert(off, &[10, 20, 30]);
    assert_eq!(cold.with_blob(scan.value, <[u8]>::to_vec), Some(vec![10, 20, 30]));
}

#[test]
fn pipelined_blocks_match_sequential_push() {
    let bytes = file(&[
        (0.0, vehicle(1, 0)),
        (0.2, compressed(&vehicle(2, 1))),
        (0.4, vehicle(0, 1)),
    ]);
    let expected = read(&bytes);
    let mut b = LogBuilder::file_backed();
    assert!(b.try_queue_into(bytes.len(), |dst| dst.copy_from_slice(&bytes)));
    let mut queue = Vec::new();
    while let Some(item) = b.take_block_with(|block, frame| (block, frame.to_vec())) {
        queue.push(item);
    }
    assert_eq!(queue.len(), 3);
    for (block, raw) in queue {
        let expanded = block.expand(&raw[block::HEADER..]).unwrap();
        b.consume_block(block, &raw, Some(&expanded));
    }
    let got = b.finish().unwrap();
    assert_eq!(got.warning, "");
    assert_eq!(got.records, expected.records);
    assert_eq!(got.duration, expected.duration);
    assert_eq!(values(&got.speed), values(&expected.speed));
    assert_eq!(values(&got.engaged), values(&expected.engaged));
}

#[test]
fn file_backed_proximity_warms_cache_and_tracks_misses() {
    let mut ring = uisv(15, Tab::new().table(6, Tab::new().u32(0, 1).u32(1, 2).u32(2, 3)));
    ring.extend(360u32.to_le_bytes());
    for i in 0..360u16 {
        ring.extend([0u8; 4]);
        ring.extend((i as i16 * 2).to_le_bytes());
        ring.extend((-(i as i16)).to_le_bytes());
        ring.extend((50i16).to_le_bytes());
        ring.extend([1u8, 0]);
    }
    let bytes = file(&[(0.2, ring)]);
    let mut b = LogBuilder::file_backed();
    b.push(&bytes);
    let log = b.finish().unwrap();
    assert!(log.proximity.is_empty());
    assert_eq!(log.proximity_records.len(), 1);
    assert_eq!(log.proximity_first_time(), Some(0.0));
    let sample = log.with_proximity_sample(0.0, |r, cm| (r[0], r[2], r[3], cm.unwrap()[1]));
    assert_eq!(sample, Some((0, 2, -1, 50)));
    // Cold clone misses, records wanted offset, and recovers once inserted via parse_contour.
    let cold = log.clone();
    assert_eq!(cold.with_proximity_sample(0.0, |r, _| r[2]), None);
    let Blob::Record { offset, size, start, len } = *cold.proximity_records.value(0) else {
        panic!("expected Blob::Record");
    };
    assert_eq!(cold.contour_cache.take_wanted(), vec![offset]);
    let block = block::lookup(&cold.blocks, offset).unwrap();
    let expanded = block.expand(&bytes[block.physical as usize..block.physical as usize + block.stored]).unwrap();
    let rec = block.record(&expanded, offset, size as usize).unwrap();
    let mut scratch = vec![];
    let payload = record_payload(rec, &mut scratch).unwrap();
    let parsed = parse_contour(&payload[start as usize..start as usize + len as usize]).unwrap();
    cold.contour_cache.insert(offset, parsed);
    assert_eq!(cold.with_proximity_sample(0.0, |r, cm| (r[2], cm.unwrap()[1])), Some((2, 50)));
}

#[test]
fn lone_pin_needs_a_recent_route_long_enough_to_reach_it() {
    let gps = |distance| uisv(9, Tab::new().f32(5, distance).f64s(26, &[47.37f64.to_radians(), 8.54f64.to_radians()]));
    let pin = || uisv(42, Tab::new().f64s(9, &[47.371, 8.54, 0.]));
    let log = read(&file(&[
        (0., gps(15.)), (0.1, pin()), (0.2, gps(130.)), (0.3, pin()), (1., pin()),
    ]));
    assert_eq!(log.targets.len(), 1);
    assert_eq!(log.targets.time(0), 0.3);
    assert!(log.targets.sample(1.).is_none());
}
