use super::*;

const CAR: Footprint = Footprint { front: -3.7, rear: 1.0, half_width: 0.93, wheelbase: 2.9, mirrors: [-1.9, 1.05] };

fn styles(o: &Overlay) -> Vec<u8> {
    o.vertices.iter().map(|v| v.shape[2] as u8).collect()
}

#[test]
fn chip_text_has_glyphs_and_sets_proportionally() {
    for text in ["STOP", "NO DATA", "UNCONFIRMED", "0123456789 cm"] {
        assert!(text.chars().all(|c| c == ' ' || glyph(c).is_some()), "{text}");
    }
    // A 1 is narrower than an 8; a trailing space counts.
    assert!(width("1", 20.0) < width("8", 20.0) / 2.0);
    assert!(width("8 ", 20.0) > width("8", 20.0));
}

#[test]
fn fence_rises_toward_the_stop_band_and_stays_bounded() {
    assert_eq!(fence_height(0.), fence_height(STOP));
    assert!(fence_height(STOP) > fence_height(CLOSE));
    assert!(fence_height(CLOSE) > fence_height(CAUTION));
    assert_eq!(fence_height(2.), fence_height(9.));
}

#[test]
fn overhead_fence_keeps_its_foot_on_the_measured_line() {
    let mut overlay = Overlay::default();
    overlay.wall(&CAR, Contour::new(&[145, 150, 146, 150]));
    let [base, rim, ..] = overlay.vertices.as_slice() else { panic!("missing fence") };
    assert_eq!(base.position, [-1.5, 0., -1.45]);
    assert!(rim.position[0] < base.position[0] && rim.position[1] > 0.);
}

#[test]
fn ramp_hits_the_band_colours() {
    assert_eq!(ramp(0.1), linear(RED).extend(1.0));
    assert_eq!(ramp(0.7), linear(ORANGE).extend(1.0));
    assert_eq!(ramp(1.5), linear(FAR).extend(1.0));
    assert_eq!(ramp(9.0), linear(FAR).extend(0.25));
}

#[test]
fn a_zone_wash_fills_only_the_space_left_in_its_zone() {
    let mut c = Clearance::default();
    c.sectors[Sector::Rear as usize] = Some(Return { at: [0.0, 1.5], distance: 0.5 });
    let mut o = Overlay::default();
    o.gaps(&CAR, &c);
    assert!(!o.vertices.is_empty());
    // Behind the bumper, within the middle third, and never past the
    // return; Close doesn't pulse.
    assert!(o.vertices.iter().all(|v| v.position[2] > 1.0 && v.position[2] <= 1.5 + 1e-4 && v.position[0].abs() < 0.93));
    assert!(o.vertices.iter().all(|v| v.shape[3] >= 0.0));
    // Clear: nothing.
    let mut clear = Overlay::default();
    clear.gaps(&CAR, &Clearance::default());
    assert!(clear.vertices.is_empty());
}

#[test]
fn outlines_pair_up_at_any_offset() {
    let (a, b) = (outline(&CAR, 0.1), outline(&CAR, 0.5));
    assert_eq!(a.len(), b.len());
    for (p, q) in a.iter().zip(&b) {
        assert!((dist(*p, *q) - 0.4).abs() < 1e-9, "{p:?} {q:?}");
    }
}

#[test]
fn missing_data_says_so_and_empty_space_draws_no_zones() {
    let arc = Arc::new(crate::log::ape::REVERSE, 0.0, CAR.wheelbase);
    let empty: Vec<i16> = (0..360)
        .flat_map(|k| {
            let a = (k as f64).to_radians();
            [(145.0 + 700.0 * a.cos()) as i16, (700.0 * a.sin()) as i16]
        })
        .collect();
    let moment = |contour, arc, presence| Moment { fp: CAR, contour, arc, presence, status: true, parking: true, follow: true, planned: false };
    let o = Overlay::build(&moment(Some(Contour::new(&empty)), arc, 1.0));
    assert!(o.labels.is_empty() && o.screen.is_empty());
    assert!(!styles(&o).contains(&(Style::Gap as u8)));
    // The corridor still shows where the car will go.
    assert!(o.vertices.iter().any(|v| v.position[2] > CAR.rear as f32 + 2.0));
    let forecast = Overlay::build(&Moment { planned: true, ..moment(None, arc, 1.) });
    assert!(forecast.vertices.is_empty(), "no second path under a forecast");
    assert_eq!(forecast.labels, ["NO DATA"]);
    let reversing = Overlay::build(&moment(None, arc, 1.0));
    assert_eq!(reversing.labels, ["NO DATA"]);
    assert!(reversing.screen.iter().all(|v| v.position[2] < CAR.front as f32));
    let stopped = Overlay::build(&moment(None, None, 1.0));
    assert_eq!(stopped.labels, ["NO DATA"]);
    assert!(stopped.screen.iter().all(|v| v.position[2] > CAR.rear as f32));
    // Fading out with speed: no chips or corridor.
    let o = Overlay::build(&moment(None, arc, 0.5));
    assert!(o.labels.is_empty() && o.vertices.is_empty() && o.screen.is_empty());
}

#[test]
fn ordinary_traffic_shows_no_outline_that_could_be_road_paint() {
    // Returns 60 cm beside the mirrors, then 2 m ahead, and one the car
    // doesn't confirm.
    let ring = [200, 160, 201, 160, 590, -45, 590, -50, -300, 40, -300, 50];
    let build = |parking| Overlay::build(&Moment {
        fp: CAR, contour: Some(Contour { ring: &ring, cm: Some(&[60, 60, 200, 200, -1, -1]) }),
        presence: 1., status: false, parking, follow: false, arc: None, planned: false,
    });
    let outline = |o: &Overlay| styles(o).iter().any(|&s| s == Style::Fence as u8 || s == Style::Dash as u8);
    let (driving, parking) = (build(false), build(true));
    assert!(outline(&parking) && !outline(&driving));
    // The wash and its distance still warn.
    assert!(styles(&driving).contains(&(Style::Gap as u8)));
    assert_eq!(driving.labels, ["60 cm"]);
}

#[test]
fn a_closer_side_wall_does_not_hide_the_front_gap() {
    let ring = [200, 148, 201, 148, 456, -45, 456, -50];
    let contour = Contour { ring: &ring, cm: Some(&[55, 55, 86, 86]) };
    let moment = Moment {
        fp: CAR, contour: Some(contour), presence: 1., status: false, parking: false, follow: true, planned: false,
        arc: Arc::new(crate::log::ape::DRIVE, 0., CAR.wheelbase),
    };
    let o = Overlay::build(&moment);
    assert_eq!(o.labels, ["86 cm", "55 cm"]);
    let forecast = Overlay::build(&Moment { planned: true, ..moment });
    assert_eq!(forecast.labels, o.labels);
    assert_eq!(forecast.vertices, o.vertices, "keep the steering warning before impact");
    assert!(o.screen.iter().all(|v| v.position[0].abs() > 1.5));
    assert_eq!(Overlay::build(&Moment { arc: None, ..moment }).labels, ["55 cm"]);
}

#[test]
fn stop_chip_reads_stop_over_centimetres_on_red() {
    let near = Return { at: [0.0, 1.25], distance: 0.25 };
    let mut o = Overlay::default();
    o.distance_label(&CAR, &near);
    assert_eq!(o.labels, ["STOP", "25 cm"]);
    assert!(o.vertices.is_empty(), "all on screen");
    let chip = o.screen.iter().find(|v| v.shape[2] as u8 == Style::Chip as u8).unwrap();
    assert!(chip.shape[3] < 0.0, "filled");
    assert_eq!(chip.color, linear(RED).extend(1.0).to_array());
    // On screen, pinned behind the car.
    assert!(o.screen.iter().all(|v| v.position[2] > 1.0 && v.position[1] == CHIP_Y));
    let mut far = Overlay::default();
    far.distance_label(&CAR, &Return { at: [0.0, 5.0], distance: 4.0 });
    assert!(far.labels.is_empty() && far.screen.is_empty());
}

#[test]
fn the_corridor_stops_at_the_impact() {
    let arc = Arc::new(crate::log::ape::REVERSE, 0.0, CAR.wheelbase).unwrap();
    let mut o = Overlay::default();
    o.guides(&CAR, &arc, Some(0.5));
    let far = o.vertices.iter().map(|v| v.position[2]).fold(0.0f32, f32::max);
    assert!(far < 1.0 + 0.5 + 0.19, "{far}");
}
