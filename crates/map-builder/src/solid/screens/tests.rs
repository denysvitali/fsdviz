use super::*;
use crate::tiles::World;
use map_core::{fixture, Cut, Environment, Id, Kind, Markings, Polygon, Roads, Structure};
use map_format::{mesh::Triangles, RENDER_EXTENT};

fn place(tags: &str, line: &[P]) -> (Inputs, Barrier) {
    let mut inputs = fixture::town();
    inputs.terrain.heights.fill(410.);
    let id = Id::new(Kind::OsmWay, 17);
    inputs.features = vec![Feature {
        id, source: 0, evidence: Evidence::Mapped,
        tags: tags.split_whitespace().filter_map(|t| t.split_once('=')).map(|(k, v)| (k.into(), v.into())).collect(),
        geometry: Geometry::Line(line.iter().enumerate().map(|(i, &p)| (i as u64, p)).collect()),
    }];
    (inputs, Barrier { id, line: line.to_vec(), material: Material::Concrete, height: 3., thickness: 0.2, tops: vec![] })
}

fn local(inputs: &Inputs, p: P) -> Local {
    let frame = inputs.frame;
    let tile = frame.tile.descendants(16).find(|&t| {
        let [lo, hi] = frame.bounds(t);
        p.cmpge(lo).all() && p.cmplt(hi).all()
    }).unwrap();
    let bounds = frame.bounds(tile);
    Local { tile, bounds, rim: bounds, base: 410., grain: [1.; 2] }
}

fn detail(barriers: &Barriers, ground: &Ground, tile: &Local) -> Meshes {
    let mut meshes = Meshes::new();
    barriers.screens(&mut meshes, tile, &Surface { ground, stride: 1 });
    meshes
}

#[test]
fn chain_link_has_an_open_weave_and_opaque_posts_only_up_close() {
    let (mut inputs, mut b) = place("barrier=fence fence_type=chain_link", &[P::splat(20.), P::new(30., 20.)]);
    b.material = Material::Metal;
    b.thickness = 0.04;
    let ground = Ground::new(&inputs.frame, &inputs.terrain);
    let l = local(&inputs, b.line[0]);
    let barriers = [b];
    let placed = Barriers::new(&inputs, &barriers, &ground, &[], &[]);
    let mut meshes = detail(&placed, &ground, &l);
    let wire = meshes.remove(&(Material::Translucent as i32)).unwrap().finish();
    assert!(!wire.indices.is_empty());
    assert!(wire.vertices.iter().any(|v| v.uv[0] > 100 && v.uv[1] < -100));
    assert_eq!(wire.encode(Material::Translucent).decode().unwrap(), wire);
    assert!(!meshes.remove(&(Material::Metal as i32)).unwrap().finish().indices.is_empty());
    placed.screens(&mut meshes, &l, &Surface { ground: &ground, stride: 4 });
    assert!(meshes.is_empty());
    inputs.features[0].tags.insert("noise_barrier".into(), "yes".into());
    assert!(source(&inputs, &barriers[0]).is_none());
    inputs.features[0].tags.clear();
    assert!(source(&inputs, &barriers[0]).is_none());
}

#[test]
fn only_explicit_screens_get_frames() {
    let (mut inputs, mut b) = place("", &[P::ONE, P::splat(20.)]);
    for key in ["wall", "barrier"] {
        for value in ["noise_barrier", "sound_barrier", "noise_wall", "sound_wall"] {
            inputs.features[0].tags = [(key.into(), value.into())].into();
            assert!(source(&inputs, &b).is_some());
        }
    }
    for (key, value) in [("noise_barrier", "yes"), ("man_made", "noise_reduction")] {
        inputs.features[0].tags = [("barrier".into(), "wall".into()), (key.into(), value.into())].into();
        assert!(source(&inputs, &b).is_some());
    }
    inputs.features[0].tags = [("barrier".into(), "jersey_barrier".into())].into();
    assert!(source(&inputs, &b).is_none());
    inputs.features[0].tags = [("barrier".into(), "gate".into()), ("wall".into(), "noise_barrier".into())].into();
    assert!(source(&inputs, &b).is_none());
    inputs.features[0].tags.insert("barrier".into(), "wall".into());
    inputs.features[0].evidence = Evidence::Procedural;
    assert!(source(&inputs, &b).is_none());
    inputs.features[0].evidence = Evidence::Surveyed;
    assert!(source(&inputs, &b).is_some());
    inputs.features[0].evidence = Evidence::Measured;
    assert!(source(&inputs, &b).is_some());
    b.tops = vec![420., 420.];
    assert!(source(&inputs, &b).is_none());
    b.tops.clear();
    b.material = Material::Metal;
    assert!(source(&inputs, &b).is_none());
    b.material = Material::Concrete;
    b.id = Id::new(Kind::OsmWay, 18);
    assert!(source(&inputs, &b).is_none());
}

/// Extents of the tall steel faces along the screen, joining the pieces at the
/// terrain grid and tile boundaries. Short horizontal joints do not count.
fn posts(parts: &[(Local, Triangles)], axis: usize) -> Vec<[f64; 2]> {
    let mut intervals = vec![];
    for (local, t) in parts {
        let [lo, hi] = local.bounds;
        for f in t.indices.chunks_exact(3) {
            let at = [f[0], f[1], f[2]].map(|i| t.vertices[i as usize].at);
            let z = at.map(|v| v[2]);
            if z.iter().max().unwrap() - z.iter().min().unwrap() < 2000 { continue; }
            let x = at.map(|v| {
                let step = (hi.x - lo.x) / RENDER_EXTENT;
                [lo.x + f64::from(v[0]) * step, hi.y - f64::from(v[1]) * step][axis]
            });
            intervals.push([x.into_iter().fold(f64::INFINITY, f64::min), x.into_iter().fold(f64::NEG_INFINITY, f64::max)]);
        }
    }
    intervals.sort_by(|a, b| a[0].total_cmp(&b[0]));
    let mut merged: Vec<[f64; 2]> = vec![];
    for [a, b] in intervals {
        match merged.last_mut() {
            Some(last) if last[1] + 0.01 >= a => last[1] = last[1].max(b),
            _ => merged.push([a, b]),
        }
    }
    merged
}

#[test]
fn uprights_keep_the_ways_rhythm_through_a_gap_and_across_a_tile_edge() {
    let p = |x| P::new(x, 37.);
    let (inputs, b) = place("barrier=wall wall=noise_barrier material=wood", &[p(-28.), p(-5.3), p(20.)]);
    // Placement left a gap from x=1 to x=3. One post straddles x=0.
    let mut env = Environment { barriers: vec![
        Barrier { line: vec![p(-10.8), p(-5.3), p(1.)], ..b.clone() },
        Barrier { line: vec![p(3.), p(11.4)], ..b },
    ], ..Default::default() };
    let ground = Ground::new(&inputs.frame, &inputs.terrain);
    let (roads, marks) = (Roads::default(), Markings::default());
    let world = World::new(&inputs, &roads, &ground, &marks, &mut env);
    let mut steel = vec![];
    let mut triangles = 0;
    for x in [-5., 5.] {
        let l = local(&inputs, p(x));
        let made = world.detail(l.tile);
        for m in made.meshes.iter().filter(|m| matches!(m.kind(), Material::Wall | Material::Metal | Material::Concrete)) {
            let t = m.decode().unwrap();
            triangles += t.indices.len() / 3;
            let [lo, hi] = l.bounds;
            let unit = (hi.x - lo.x) / RENDER_EXTENT;
            for v in &t.vertices {
                let x = lo.x + f64::from(v.at[0]) * unit;
                let y = hi.y - f64::from(v.at[1]) * unit;
                assert!((-10.81..=1.01).contains(&x) || (2.99..=11.41).contains(&x), "{x}");
                assert!((y - 37.).abs() < 0.104, "{y}");
                assert!((-80..=3000).contains(&v.at[2]));
            }
            if m.kind() == Material::Wall { assert!(t.runs.iter().all(|r| r.finish() == Finish::Timber)); }
            if m.kind() == Material::Metal { steel.push((l, t)); }
        }
    }
    let actual = posts(&steel, 0);
    let expected = [-10.725, -8., -4., 0., 0.925, 3.075, 4., 8., 11.325];
    assert_eq!(actual.len(), expected.len(), "{actual:?}");
    for ([a, b], x) in actual.into_iter().zip(expected) {
        assert!(((a + b) / 2. - x).abs() < 0.01 && (b - a - POST).abs() < 0.01, "{a}..{b} at {x}");
    }
    let overview = world.overview();
    assert!(!overview.meshes.iter().any(|m| m.kind() == Material::Metal));
    let wall = overview.meshes.iter().find(|m| m.kind() == Material::Wall).unwrap().decode().unwrap();
    assert!(wall.indices.len() / 3 < triangles / 10);
    assert_eq!(wall.runs.iter().map(|r| r.part).collect::<Vec<_>>(), [6, 7]);
}

#[test]
fn neighbouring_units_keep_one_bay_across_their_edge() {
    let south = fixture::town().frame;
    let north = map_core::Frame::new(map_format::TileId { y: south.tile.y - 1, ..south.tile });
    let nearest = |frame: map_core::Frame, sign: f64| {
        let p = |metres| {
            let (lat, lon) = south.unproject(P::new(40., south.side / 2. + metres));
            frame.project(lat, lon)
        };
        let (mut inputs, mut b) = place("barrier=acoustic_barrier", &[p(-502.), p(300.)]);
        inputs.frame = frame;
        // Placement moved the screen out onto the shoulder, making the
        // south fragment longer. Both stop a little past their unit.
        let shoulder = |s| p(s) + 1.5 * P::X;
        b.line = if sign < 0. {
            vec![p(-502.), p(-205.), shoulder(-201.), shoulder(5.)]
        } else {
            vec![shoulder(-5.), shoulder(300.)]
        };
        let ground = Ground::new(&frame, &inputs.terrain);
        let l = local(&inputs, p(sign));
        let mut meshes = detail(&Barriers::new(&inputs, &[b], &ground, &[], &[]), &ground, &l);
        let steel = meshes.remove(&(Material::Metal as i32)).unwrap().finish();
        posts(&[(l, steel)], 1).into_iter().map(|[a, b]| ((a + b) / 2. - p(0.).y).abs() * frame.scale(p(0.))).fold(f64::INFINITY, f64::min)
    };
    let gap = nearest(south, -1.) + nearest(north, 1.);
    assert!((gap - BAY).abs() < 0.01, "bay over the edge is {gap} m");
}

#[test]
fn a_screen_exactly_on_a_tile_edge_has_one_owner() {
    let line = [P::new(0., 30.), P::new(0., 10.)];
    let (inputs, b) = place("barrier=wall wall=sound_wall", &line);
    let ground = Ground::new(&inputs.frame, &inputs.terrain);
    let barriers = [b];
    let built = Barriers::new(&inputs, &barriers, &ground, &[], &[]);
    let tile = |x| detail(&built, &ground, &local(&inputs, P::new(x, 20.)));
    assert!(tile(-1.).is_empty());
    assert!(tile(1.).contains_key(&(Material::Wall as i32)));
}

#[test]
fn a_closed_screen_shares_one_corner_section_and_post_at_the_join() {
    let p = P::splat(21.);
    let ring = [p, p + P::X * 16., p + P::splat(16.), p + P::Y * 16., p];
    let (mut inputs, _) = place("barrier=wall wall=noise_barrier area=yes", &ring);
    inputs.features[0].geometry = Geometry::Area(Polygon::new(vec![ring.to_vec()]));
    let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
    let env = map_environment::build(&inputs, &Roads::default(), &mut ground);
    let tile = local(&inputs, p);
    let mut meshes = detail(&Barriers::new(&inputs, &env.barriers, &ground, &[], &[]), &ground, &tile);
    let unit = (tile.bounds[1].x - tile.bounds[0].x) / RENDER_EXTENT;
    let near = |v: Vertex| {
        let at = P::new(tile.bounds[0].x, tile.bounds[1].y) + P::new(f64::from(v.at[0]), -f64::from(v.at[1])) * unit;
        at.distance(p) < 0.3
    };
    let base = meshes.remove(&(Material::Concrete as i32)).unwrap().finish();
    let corner: std::collections::BTreeSet<_> = base.vertices.iter().filter(|&&v| near(v)).map(|v| [v.at[0], v.at[1]]).collect();
    assert_eq!(corner.len(), 2);
    // Two halves of one upright, each with two sides and an outer end.
    let steel = meshes.remove(&(Material::Metal as i32)).unwrap().finish();
    let faces = steel.indices.chunks_exact(3).filter(|f| f.iter().all(|&i| near(steel.vertices[i as usize]))).count();
    assert_eq!(faces, 12);
}

#[test]
fn only_prepare_posts_close_enough_to_show_in_this_unit() {
    let line = [P::new(-3000., 20.), P::new(2500., 20.)];
    let (inputs, b) = place("barrier=noise_wall", &line);
    let ground = Ground::new(&inputs.frame, &inputs.terrain);
    let barriers = [b];
    let built = Barriers::new(&inputs, &barriers, &ground, &[], &[]);
    let posts = &built.screens[0].uprights;
    assert!((posts.len() as f64 - inputs.frame.side / BAY).abs() < 2.);
    assert!(posts.iter().all(|s| (line[0].x + s).abs() <= inputs.frame.side / 2. + POST));
}

#[test]
fn the_downhill_edge_of_a_wide_base_stays_in_the_ground() {
    let line = [P::new(10., 30.), P::new(75., 30.)];
    let (inputs, mut b) = place("barrier=wall wall=noise_barrier", &line);
    b.thickness = 0.8;
    let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
    for i in 0..ground.heights.len() {
        ground.heights[i] = 410. + (ground.node(i).y - 30.) / 2.;
    }
    let l = local(&inputs, line[0]);
    let mut meshes = detail(&Barriers::new(&inputs, &[b], &ground, &[], &[]), &ground, &l);
    let base = meshes.remove(&(Material::Concrete as i32)).unwrap().finish();
    let mut bottom = base.vertices.iter().filter(|v| v.at[2] < 0).peekable();
    assert!(bottom.peek().is_some());
    // The lower edge of the footprint is 20 cm below its centre line.
    assert!(bottom.all(|v| v.at[2] <= -200));
    assert_eq!(base.vertices.iter().map(|v| v.at[2]).max(), Some(440));
}

#[test]
fn plinth_steps_onto_a_cut_floor_and_over_a_tunnel_without_blocking_either() {
    let p = |x| P::new(x, 50.);
    let (inputs, b) = place("barrier=sound_wall", &[p(5.), p(50.)]);
    let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
    let mut bottom = std::collections::HashMap::new();
    ground.around(p(25.), 40., |i, _| { bottom.insert(i, 405.); });
    let band = |lo, hi| Shape::from(Polygon::rectangle([p(lo) - P::Y * 8., p(hi) + P::Y * 8.]));
    ground.cuts.push(Cut::new(0, band(10., 40.), bottom));
    let roof = band(20., 30.);
    let deck = Deck {
        structure: Structure::Tunnel, layer: -1, line: vec![p(25.) - P::Y * 8., p(25.) + P::Y * 8.],
        heights: vec![408.; 2], outline: roof.clone(), asphalt: roof.clone(), roads: vec![], bore: Bore::STREET,
    };
    let l = local(&inputs, p(25.));
    let mut meshes = detail(&Barriers::new(&inputs, &[b], &ground, &[deck], &[roof]), &ground, &l);
    let base = meshes.remove(&(Material::Concrete as i32)).unwrap().finish();
    // A triangle must not stretch across the step at either side. At the
    // centre the roof, 408 + 4.3 + 0.6, stands above the uncut terrain.
    let mut seen = [false; 3];
    for f in base.indices.chunks_exact(3) {
        let face = [f[0], f[1], f[2]].map(|i| base.vertices[i as usize].at);
        let level = [0, -5000, 2900].into_iter().position(|foot| {
            face.iter().all(|v| [foot - 80, foot + 440].contains(&v[2]))
        }).unwrap_or_else(|| panic!("triangle over a step: {face:?}"));
        // Both end caps can have the same rounded x at a step.
        let x = face.map(|v| f64::from(v[0]) * (l.bounds[1].x - l.bounds[0].x) / RENDER_EXTENT);
        let in_band = |a, b| x.iter().all(|&p| p >= a - 0.005 && p <= b + 0.005);
        assert!([in_band(5., 10.) || in_band(40., 50.), in_band(10., 20.) || in_band(30., 40.), in_band(20., 30.)][level], "{x:?}");
        seen[level] = true;
    }
    assert!(seen.into_iter().all(|v| v));

    // The rim belongs to the cut, even when the line clipper assigns it
    // to the outside fragment.
    let (inputs, edge) = place("barrier=sound_wall", &[p(15.) + P::Y * 8., p(35.) + P::Y * 8.]);
    let mut rim = detail(&Barriers::new(&inputs, &[edge], &ground, &[], &[]), &ground, &l);
    let base = rim.remove(&(Material::Concrete as i32)).unwrap().finish();
    assert_eq!(base.vertices.iter().map(|v| v.at[2]).max(), Some(-4560));
}

#[test]
fn clear_panels_preserve_sightlines_and_solid_materials_do_not_get_glazing() {
    let line = [P::new(15., 30.), P::new(90., 30.)];
    let (inputs, _) = place("", &line);
    let ground = Ground::new(&inputs.frame, &inputs.terrain);
    let l = local(&inputs, line[0]);
    for (tags, finish, open) in [
        ("wall:material=glass", Finish::Frosted, true),
        ("material=plexiglass", Finish::Frosted, true),
        ("material=plastic transparent=yes", Finish::Frosted, true),
        ("material=glass transparent=no", Finish::Frosted, false),
        ("material=glass;wood", Finish::Timber, false),
        ("material=stone", Finish::Ashlar, false),
        ("material=marble", Finish::Marble, false),
        ("material=concrete", Finish::BoardFormed, false),
        ("material=wood", Finish::Timber, false),
    ] {
        let (inputs, b) = place(&format!("barrier=noise_barrier {tags}"), &line);
        let mut meshes = detail(&Barriers::new(&inputs, &[b], &ground, &[], &[]), &ground, &l);
        let t = meshes.remove(&(Material::Wall as i32)).unwrap().finish();
        assert!(t.runs.iter().all(|r| r.finish() == finish));
        let unit = (l.bounds[1].x - l.bounds[0].x) / RENDER_EXTENT;
        // Test a full bay between two regular posts. The end posts are
        // inset so they cannot protrude into an opening.
        let blocks = t.indices.chunks_exact(3).any(|f| {
            let v = [f[0], f[1], f[2]].map(|i| t.vertices[i as usize].at);
            let x = v.map(|v| l.bounds[0].x + f64::from(v[0]) * unit);
            v.iter().any(|p| p[2] < 1400) && v.iter().any(|p| p[2] >= 1400)
                && x.iter().any(|&x| x > 19.2) && x.iter().any(|&x| x < 22.8)
        });
        assert_eq!(!blocks, open, "{tags}");
    }
}

#[test]
fn a_tall_screen_is_bounded_in_height_and_cost() {
    let line = [P::new(10., 24.), P::new(210., 24.)];
    let (inputs, mut b) = place("barrier=wall noise_barrier=yes material=metal", &line);
    b.height = 21.;
    let l = local(&inputs, line[0]);
    let ground = Ground::new(&inputs.frame, &inputs.terrain);
    let meshes = detail(&Barriers::new(&inputs, &[b], &ground, &[], &[]), &ground, &l);
    let all: Vec<_> = meshes.into_values().map(|m| m.finish()).collect();
    assert_eq!(all.iter().flat_map(|m| &m.vertices).map(|v| v.at[2]).max(), Some(21_000));
    let count: usize = all.iter().map(|m| m.indices.len() / 3).sum();
    assert!(count < 4000, "{count} triangles in 200 metres");
}

#[test]
fn courses_follow_the_grade_around_a_bend() {
    let line = [P::new(15., 30.), P::new(85., 35.), P::new(120., 95.)];
    let (inputs, b) = place("barrier=wall man_made=noise_reduction material=wood", &line);
    let mut ground = Ground::new(&inputs.frame, &inputs.terrain);
    for i in 0..ground.heights.len() {
        let p = ground.node(i);
        ground.heights[i] = 410. + (p.x / 7.).sin() * 1.5 + p.y * 0.08;
    }
    let l = local(&inputs, line[0]);
    let mut meshes = detail(&Barriers::new(&inputs, &[b], &ground, &[], &[]), &ground, &l);
    let wall = meshes.remove(&(Material::Wall as i32)).unwrap().finish();
    let unit = (l.bounds[1].x - l.bounds[0].x) / RENDER_EXTENT;
    // Check the middle of each triangle. Getting just its corners right
    // would still let long panels span a dip or disappear into a crest.
    for f in wall.indices.chunks_exact(3) {
        let v = [f[0], f[1], f[2]].map(|i| wall.vertices[i as usize]);
        let xy = v.map(|p| P::new(f64::from(p.at[0]), -f64::from(p.at[1]))).into_iter().sum::<P>();
        let centre = P::new(l.bounds[0].x, l.bounds[1].y) + xy * unit / 3.;
        let base = l.base + v.map(|p| f64::from(p.at[2] - p.uv[0] * 10)).into_iter().sum::<f64>() / 3000.;
        assert!((base - ground.floor(centre)).abs() < 0.03, "{centre:?} at {base}");
    }
}

#[test]
fn a_mapped_way_cannot_fill_the_opening_left_for_traffic() {
    let p = |y| P::new(90., y);
    let (mut inputs, b) = place("barrier=noise_barrier height=25 width=0.3", &[p(45.), p(155.)]);
    inputs.features.insert(0, Feature {
        id: Id::new(Kind::OsmWay, 16), source: 0, evidence: Evidence::Mapped,
        tags: [("highway".into(), "motorway".into()), ("lanes".into(), "3".into())].into(),
        geometry: Geometry::Line(vec![(10, P::new(20., 100.)), (11, P::new(180., 100.))]),
    });
    let (roads, mut ground) = map_roads::build(&inputs);
    let marks = Markings::default();
    let mut env = map_environment::build(&inputs, &roads, &mut ground);
    let pieces: Vec<_> = env.barriers.iter().filter(|part| part.id == b.id).collect();
    assert!(pieces.len() >= 2);
    assert!(pieces.iter().all(|b| b.height == 25. && b.thickness == 0.3 && b.tops.is_empty()));
    let world = World::new(&inputs, &roads, &ground, &marks, &mut env);
    let tile = local(&inputs, p(100.)).tile;
    let made = world.detail(tile);
    assert!(made.meshes.iter().any(|m| m.runs.iter().any(|r| r.rgb == CAP.1)));
    let issues = world.headroom(tile, &made);
    assert!(issues.is_empty(), "{issues:#?}");
}
