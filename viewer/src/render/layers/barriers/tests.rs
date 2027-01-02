use super::*;
use crate::analysis::pose::{pose_at, test_pose};
use crate::log::{model::Lists, ObsPoint};

#[test]
fn a_packet_stays_on_the_road_until_it_is_stale_or_the_poses_break() {
    let mut edges = Lists::default();
    edges.stage(ObsPoint { x: 12., y: 5., z: 0.8, color: 0 }).unwrap();
    edges.commit(1., ());
    let mut route: Vec<PoseSample> = (0..=60).map(|i| test_pose(i as f64 * 0.05, i as f64 * 0.5, 0., 0., i == 0)).collect();
    let get = |r: &[PoseSample], t| packet(&edges, r, t, pose_at(r, t).as_ref());
    let (i, m) = get(&route, 1.5).unwrap();
    assert!(i == 0 && (m.w_axis.z - 5.).abs() < 1e-5);
    assert!(get(&route, 0.9).is_none() && get(&route, 2.5).is_none());
    route[25].gap = true;
    assert!(get(&route, 1.2).is_some() && get(&route, 1.5).is_none());
}

#[test]
fn a_house_front_is_no_wall_wherever_the_map_puts_it_within_reason() {
    // A house 12 m long, its front 6 m east of the origin and facing it.
    let mut built = Built::default();
    built.set(vec![vec![[6., -6.], [16., -6.], [16., 6.], [6., 6.]]], vec![]);
    let origin = test_pose(0., 0., 0., std::f64::consts::FRAC_PI_2, false);
    let wall = |x: f32, height: f32, from: i32, to: i32| (from * 2..=to * 2).map(|y| Lip { at: glam::Vec2::new(x, y as f32 * 0.5), height, sure: 1., tall: if height > 1.5 { 0.9 } else { 0. }, ..Default::default() }).collect::<Vec<_>>();
    let told = |mut line: Vec<Lip>| {
        let taken = built.taken(&line, &origin);
        open(&mut line, &taken);
        line
    };
    let left = |line: Vec<Lip>| told(line).iter().filter(|p| p.height > 0.25).count();
    for x in [4.5, 5.5, 6.5, 8.] { assert_eq!(left(wall(x, 2., -6, 6)), 0, "{x}"); }
    // The kerb before and after the house runs on along it.
    let mut street = wall(5.5, 2., -6, 6);
    let end = |from, to| wall(5.5, 0.14, from, to).into_iter().map(|p| Lip { kerb: 1., ..p }).collect::<Vec<_>>();
    street.splice(0..0, end(-12, -7));
    assert!(told(street.clone())[20..].iter().all(|p| p.kerb == 0. && p.sure == 1.));
    street.extend(end(7, 12));
    assert!(told(street).iter().all(|p| p.kerb == 1.));
    // A garden wall before it stays, even where the map puts the house
    // right on it. So does a tall one further off or past the corner.
    for x in [5., 5.9, 6.1, 9.] { assert_eq!(left(wall(x, 1.4, -6, 6)), 25); }
    assert_eq!(left(wall(3.5, 2., -6, 6)), 25);
    assert_eq!(left(wall(5.5, 2., -3, 20)), 25);
    // One that runs up to the front ends at its foot.
    let across = (-20..=12).map(|x| Lip { at: glam::Vec2::new(x as f32 * 0.5, 0.), height: 2., sure: 1., tall: 0.9, ..Default::default() }).collect();
    assert_eq!(left(across), 31);
}

#[test]
fn a_tall_face_under_a_bridge_reaches_up_to_it() {
    // Its underside is 6 m up, across the road from 4 to 16 m north.
    let mut built = Built::default();
    built.set(vec![], vec![Soffit { corners: vec![[-8., 4.], [20., 5.], [20., 17.], [-8., 16.]], height: 6. }]);
    let origin = test_pose(0., 0., 0., std::f64::consts::FRAC_PI_2, false);
    let told = |height: f32, from: i32| {
        let mut line: Vec<_> = (from..60).map(|i| Lip { at: glam::Vec2::new(5., i as f32 * -0.5), height, ..Default::default() }).collect();
        built.carry(&mut line, &origin);
        line
    };
    let under = |line: &[Lip]| line.iter().filter(|p| p.face == Face::Solid && p.height == 6.).count();
    // Beyond both of its edges the wall goes on as high as it was.
    let wall = told(1.5, -20);
    assert_eq!(under(&wall), 24);
    assert!(wall.iter().filter(|p| p.at.y > -4. || p.at.y < -17.).all(|p| p.face == Face::Solid && p.height == 1.5));
    // Neither a guard rail nor a pillar.
    assert_eq!([under(&told(0.8, -20)), under(&told(1.5, 26))], [0; 2]);
    // Of one known in part, the rest up to both sides of the bridge, but
    // not into a road.
    let seen: Vec<_> = wall.iter().filter(|p| (-10.2..-5.8).contains(&p.at.y)).copied().collect();
    let ends = |road: fn(Vec2) -> bool| built.span(std::slice::from_ref(&seen), &origin, road).iter().map(|l| {
        assert!(l.iter().all(|p| p.height == 6. && p.face == Face::Solid));
        (l[0].at.y, l[l.len() - 1].at.y)
    }).collect::<Vec<_>>();
    assert_eq!(ends(|_| false), [(-4.5, -6.), (-10., -16.)]);
    assert_eq!(ends(|p| p.y < -13.), [(-4.5, -6.), (-10., -13.)]);
    assert!(built.span(&[wall], &origin, |_| false).is_empty());
    // Two known in part are one.
    let parts = [1.5, -5.5].map(|by| seen.iter().map(|p| Lip { at: p.at + Vec2::Y * by, ..*p }).collect::<Vec<_>>());
    let rest = built.span(&parts, &origin, |_| false);
    assert_eq!(rest.iter().map(|l| (l[0].at.y, l[l.len() - 1].at.y)).collect::<Vec<_>>(), [(-8.5, -11.5), (-15.5, -16.)]);
}

#[test]
fn a_wall_that_goes_on_from_an_abutment_lines_the_cutting() {
    // Northwards below a bridge, 10 m to 20 m on. Tall faces behind the
    // pavement, as each scan finds them in a frame of its own.
    let bridge = || Soffit { corners: vec![[-20., 10.], [20., 10.], [20., 20.], [-20., 20.]], height: 6. };
    let mut built = Built::default();
    let mut scan = |bridges: bool, x: f32, [from, to]: [i32; 2]| {
        built.set(vec![], if bridges { vec![bridge()] } else { vec![] });
        let middle = f64::from(from + to) * 0.5;
        let origin = test_pose(0., 0., middle, std::f64::consts::FRAC_PI_2, false);
        let mut line: Vec<_> = (2 * from..2 * to).map(|i| Lip { at: Vec2::new(x, middle as f32 - 0.5 * i as f32), height: 2.2, tall: 0.9, face: Face::Planting, ..Default::default() }).collect();
        built.carry(&mut line, &origin);
        built.retain(&mut line, &origin);
        let solid = line.iter().filter(|p| p.face == Face::Solid).count();
        assert!(solid == 0 || solid == line.len());
        built.learn(std::iter::once(&line), &origin);
        solid > 0
    };
    // A hedge before it, until one knows better.
    assert!(!scan(true, 4.5, [-20, 0]));
    assert!(scan(true, 4.5, [0, 30]));
    // On the way up the bridge is out of sight.
    for at in [30, 50, 70, 90, 110] { assert!(scan(false, 4.5, [at + 5, at + 20]), "{at}"); }
    // A hedge in another line, beyond a side street, or once the road is up.
    assert!(!scan(false, 7., [115, 130]) && !scan(false, 4.5, [145, 160]));
    for at in [130, 150, 170] { scan(false, 4.5, [at, at + 20]); }
    assert!(!scan(false, 4.5, [190, 210]));
    // Each piece goes on to where the next scan will know, up to a road.
    let wall: Vec<_> = (0..40).map(|i| Lip { at: Vec2::new(4.5, 10. - 0.5 * i as f32), height: 2.2, tall: 0.9, face: Face::Solid, ..Default::default() }).collect();
    let ends = |line: &[Lip], facing: Vec2, road: fn(Vec2) -> bool| Built::onward(line, Vec2::ZERO, facing, road).map(|l| (l[0].at.y, l[l.len() - 1].at.y));
    let back: Vec<_> = wall.iter().rev().copied().collect();
    assert_eq!(ends(&wall, Vec2::NEG_Y, |_| false), Some((-9.5, -33.5)));
    assert_eq!(ends(&back, Vec2::NEG_Y, |_| false), Some((-33.5, -9.5)));
    assert_eq!(ends(&wall, Vec2::NEG_Y, |p| p.y < -13.), Some((-9.5, -13.)));
    assert_eq!(ends(&wall, Vec2::X, |_| false), None);
    // And is no evidence of its own.
    let guess = Built::onward(&wall, Vec2::ZERO, Vec2::NEG_Y, |_| false).unwrap();
    built.cutting = vec![([4.5, 9.5], 20.)];
    built.learn(std::iter::once(&guess), &test_pose(0., 0., 0., std::f64::consts::FRAC_PI_2, false));
    assert_eq!(built.cutting.len(), 1);
    assert!(guess.iter().all(|p| p.tall == 0.));
    built.forget();
    assert!(built.cutting.is_empty());
}

#[test]
fn a_low_face_is_a_guard_rail_along_an_expressway() {
    let origin = test_pose(0., 1000., -500., 0., false);
    let roads = Mapped { expressways: vec![[[900., -492.], [1100., -492.]]], ..Default::default() };
    let told = |face: Face, line: fn(f32) -> glam::Vec2| {
        let mut line: Vec<_> = (0..40).map(|i| Lip { at: line(i as f32 * 0.5), height: [0.8, 0.7, 0.9][i % 3], face, ..Default::default() }).collect();
        roads.tell(&mut line, &origin);
        assert!(line.iter().all(|p| p.face == line[0].face && (p.height == 0.8 || p.face == Face::Wall)));
        line[0].face
    };
    for face in [Face::Low, Face::Planting, Face::Edge] { assert_eq!(told(face, |s| glam::Vec2::new(s, 0.)), Face::Rail); }
    assert_eq!(told(Face::Wall, |s| glam::Vec2::new(s, 0.)), Face::Wall);
    // Off to the side, and across below a flyover.
    for line in [|s| glam::Vec2::new(s, 9.), |s| glam::Vec2::new(0., s - 10.)] {
        assert_eq!([Face::Low, Face::Planting, Face::Rail].map(|face| told(face, line)), [Face::Wall, Face::Planting, Face::Rail]);
    }
}

#[test]
fn the_map_says_what_a_face_is_and_the_roads_own_edge_is_none() {
    // Mapped a metre and a half off for the second half of 40 m.
    let origin = test_pose(0., 1000., -500., 0., false);
    let told = |kind: Option<Face>, face: Face, height: f32| {
        let map = Mapped { barriers: vec![(kind, [[1020., -498.5], [1060., -498.5]]), (Some(Face::Solid), [[1030., -520.], [1030., -480.]])], ..Default::default() };
        let mut line: Vec<_> = (0..80).map(|i| Lip { at: glam::Vec2::new(i as f32 * 0.5, 0.), height, face, ..Default::default() }).collect();
        map.tell(&mut line, &origin);
        [line[10], line[70]].map(|p| (p.face, p.height))
    };
    // Drawn taller than the returns only where it is known to be solid.
    assert_eq!(told(Some(Face::Solid), Face::Wall, 2.25), [(Face::Wall, 1.5), (Face::Solid, 2.25)]);
    assert_eq!(told(Some(Face::Fence), Face::Wall, 2.25), [(Face::Wall, 1.5), (Face::Fence, 1.5)]);
    assert_eq!(told(Some(Face::Solid), Face::Edge, 2.25), [(Face::Edge, 0.), (Face::Solid, 2.25)]);
    // A noise barrier comes from the map. What is low is in front of it.
    assert_eq!(told(None, Face::Wall, 2.25), [(Face::Wall, 1.5), (Face::Wall, 0.)]);
    assert_eq!(told(None, Face::Wall, 0.8), [(Face::Wall, 0.8); 2]);
}

#[test]
fn what_stands_on_a_low_wall_starts_where_its_height_does() {
    for h in 0..=150 {
        let h = f64::from(h) * 0.01;
        let toe = footing(h, 0.35);
        assert!((h.min(0.32)..=h.min(0.5)).contains(&toe));
        assert!((0. ..=0.01001).contains(&(footing(h + 0.01, 0.35) - toe)));
        assert!((footing(h, 0.8) - h).abs() < 1e-6);
    }
    let post = EdgePoint::new(0., 0., 1.5);
    let wall = EdgePoint { z: 1., tall: 1., ..post };
    let blend = post.lerp(wall, 0.62);
    assert!((footing(blend.h, blend.tall) - 1.).abs() < 1e-6);
}

#[test]
fn no_face_stands_in_the_car() {
    let run = |x: f32| (-8..=8).map(|z| EdgePoint::new(x.into(), z.into(), 1.)).collect::<Vec<_>>();
    let off = |x| off_car(run(x), |p| Vec2::new(p.x as f32, p.z as f32), |p| p);
    // Exactly at the end of a fade there is no run to place.
    assert!(off_car(vec![], |_| Vec2::ZERO, |p| p).is_empty());
    assert_eq!(off(2.), [run(2.)]);
    // Beside it, one that is a little off gives way.
    let near = off(1.);
    let within = |p: &EdgePoint| p.x.abs() < 1.2 && (-3.9..1.1).contains(&p.z);
    assert!(near.len() == 1 && near[0].len() == 17 && !near[0].iter().any(within), "{near:?}");
    // Right through it, only what is before and behind the car stands.
    let through = off(0.);
    assert!(through.len() == 2 && !through.iter().flatten().any(within), "{through:?}");
}

#[test]
fn the_ground_and_wall_clear_the_same_rotated_car_but_a_kerb_stays_put() {
    let axle = Vec2::new(0.11, -0.09);
    for angle in [0., 0.7, -2.3] {
        let facing = Vec2::from_angle(angle);
        let side = facing.perp();
        let line = |height| (-2..=4).map(|i| Lip {
            at: axle + side * 0.9 + facing * i as f32, height, ..Default::default()
        }).collect::<Vec<_>>();
        let mut wall = line(1.2);
        let mut kerb = line(0.15);
        clear_bumpers(&mut wall, axle, facing);
        clear_bumpers(&mut kerb, axle, facing);
        for ((w, k), before) in wall.iter().zip(&kerb).zip(line(1.2)) {
            assert_eq!(k.at, before.at);
            assert!((w.at - before.at - side * 0.35).length() < 1e-5);
        }
    }
}

#[test]
fn a_clear_wall_does_not_jump_when_split_at_a_fading_post() {
    for angle in [0., 0.7, -2.3] {
        let facing = Vec2::from_angle(angle);
        let side = facing.perp();
        let half = Vec2::new(1.25, 2.6);
        for sign in [-1., 1.] {
            for length in [1, 3, 12] {
                let wall = |x| (0..=length).map(move |i| side * (sign * x) + facing * (1.3 + i as f32));
                assert_eq!(stand_off(wall(1.6), facing, half), None);
                let move_out = stand_off(wall(1.2), facing, half).unwrap();
                assert!((move_out - side * (sign * 0.05)).length() < 1e-5);
            }
        }
    }
}

#[test]
fn splitting_a_diagonal_at_the_bumper_cannot_push_one_panel_sideways() {
    let half = Vec2::new(1.25, 2.6);
    let facing = Vec2::Y;
    for side in [-1., 1.] {
        let n = Vec2::new(side * 0.92, 0.39).normalize();
        let along = Vec2::new(-side * n.y, n.x.abs());
        let corner = Vec2::new(side * half.x, half.y);
        for start in [-4., -1.5, -0.4] {
            let line = |gap| [start, 0., 1., 5.].into_iter().map(move |s| corner + along * s + n * gap);
            assert_eq!(stand_off(line(0.04), facing, half).unwrap_or_default(), Vec2::ZERO);
            let shift = stand_off(line(-0.06), facing, half).unwrap();
            assert!((shift - 0.06 * n).length() < 1e-5, "{shift:?}");
        }
    }
}

#[test]
fn a_distant_bend_does_not_move_a_partial_wall_at_the_bumper() {
    let size = Vec2::new(1.25, 2.6);
    for side in [-1., 1.] {
        let corner = Vec2::new(side * size.x, size.y);
        let n = Vec2::new(side * 0.94, 0.34).normalize();
        let along = Vec2::new(-side * n.y, n.x.abs());
        // A fade splits the run just short of the closest point to
        // the centre of the car. The road bends farther up the street.
        for gap in [-0.03, 0.04] {
            let at = |s| corner + n * gap + along * s;
            let line = [at(-0.5), at(0.5), at(2.), at(11.) - n];
            let expect = n * (-gap).max(0.);
            let mut reverse = line;
            reverse.reverse();
            for points in [line, reverse] {
                for angle in [0., 1.4] {
                    let turn = Vec2::from_angle(angle);
                    let shift = stand_off(points.iter().map(|p| turn.rotate(*p)), turn.rotate(Vec2::Y), size);
                    assert!((shift.unwrap_or_default() - turn.rotate(expect)).length() < 1e-5, "{shift:?}");
                }
            }
        }
    }
}

#[test]
fn a_wall_grazing_a_bumper_stays_straight_between_the_posts() {
    let point = |p: &EdgePoint| Vec2::new(p.x as f32, p.z as f32);
    let middle = Vec2::new(0., -1.4);
    // A slant across the front corner, with the closest approach
    // falling at a different spot between two posts at each step.
    for i in 0..=30 {
        let normal = Vec2::from_angle(-0.75 - i as f32 * 0.02);
        let along = normal.perp();
        let support = normal.abs().dot(Vec2::new(1.25, 2.6));
        let line = (-14..=14).map(|k| {
            let q = middle + normal * (support - 0.68) + along * (k as f32 + i as f32 / 30.);
            EdgePoint::new(q.x.into(), q.y.into(), 1.5)
        }).collect::<Vec<_>>();
        let drawn = off_car(line.clone(), point, |p| p);
        assert_eq!(drawn.len(), 1);
        assert_eq!(drawn[0].len(), line.len());
        for (p, before) in drawn[0].iter().zip(&line) {
            let distance = point(before).distance(middle);
            if distance <= 4. { assert!(((point(p) - middle).dot(normal) - support).abs() < 1e-5); }
            if distance >= 10. { assert_eq!(p, before); }
        }
    }
}

#[test]
fn only_a_clipped_solid_wall_takes_its_height_from_the_land() {
    // Going south with the land in the west. It rises to 3 m at once.
    let mut wall: Vec<_> = (0..20).map(|z| EdgePoint::new(5., z.into(), 2.0)).collect();
    hold(&mut wall, |p| if p.x > 4. { 9. } else if p.z < 10. { 0. } else { 3. });
    assert!(wall[0].h == 2.0 && wall[12..].iter().all(|p| (p.h - 3.).abs() < 1e-9));
    assert!(wall.windows(2).all(|w| (0. ..0.351).contains(&(w[1].h - w[0].h))), "{wall:?}");
    // Adjacent to the same high land, an opening, an incoming
    // transition and a measured fence keep their actual profiles.
    for (p, h) in wall.iter_mut().zip([0., 0.02, 0.9, 1.5]) { p.h = h; }
    hold(&mut wall, |_| 4.);
    assert_eq!(wall[..4].iter().map(|p| p.h).collect::<Vec<_>>(), [0., 0.02, 0.9, 1.5]);
}

#[test]
fn the_posts_of_a_rail_stand_still_while_it_grows() {
    let run = |from: f64, to: f64| {
        let n = (to - from).ceil() as usize;
        (0..=n).map(|i| from + (to - from) * i as f64 / n as f64).map(|s| EdgePoint::new(0.8 * s, -0.6 * s, 0.8)).collect::<Vec<_>>()
    };
    // Every post is a metre into its section, as the shader draws them.
    let posts = |from: f64, to: f64, origin: [f64; 2]| sections(&run(from, to), origin).into_iter().filter_map(|([a, b], along)| {
        let (length, at) = ((b.x - a.x).hypot(b.z - a.z), 1. - along);
        (at > 0. && at < length).then(|| [a.x + (b.x - a.x) * at / length + origin[0], a.z + (b.z - a.z) * at / length + origin[1]])
    }).collect::<Vec<_>>();
    let whole = posts(0., 40., [37.3, -812.9]);
    assert!((15..=17).contains(&whole.len()));
    // Three metres on, seen from another origin.
    let later = posts(-2.4, 41.3, [39.7, -814.7]);
    for p in &whole[1..whole.len() - 1] {
        assert!(later.iter().any(|q| (q[0] - p[0]).hypot(q[1] - p[1]) < 0.01), "{p:?}");
    }
    let covered: f64 = sections(&run(0., 40.), [0.3, 0.]).iter().map(|([a, b], _)| (b.x - a.x).hypot(b.z - a.z)).sum();
    assert!((covered - 40.).abs() < 1e-6);
}
