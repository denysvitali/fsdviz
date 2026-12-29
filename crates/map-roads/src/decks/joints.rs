use super::{Arm, Chain, Decks, EDGE, FLUSH};
use map_core::{geom, Polygon, Road, Shape, Structure, P};

impl Decks<'_> {
    /// The outlines can touch all the way to the abutment even though
    /// the ramp leaves the shared pavement and then bends back over it.
    /// Only the first run rides on the through deck (see flush_all).
    pub(super) fn ramp_tail(&self, ramp: &Chain, start: bool, main: &Chain, shared: &Shape) -> Option<Shape> {
        // A second junction has a gore of its own.
        let far = if start { ramp.to } else { ramp.from };
        if !self.heads.contains(&far) { return None; }
        let roads = &self.net.roads;
        let last = ramp.line.len() - 1;
        let link = &roads[ramp.road_at(if start { 0 } else { last - 1 })];
        if link.structure != Structure::Bridge || !link.class.ends_with("_link")
            || roads[main.roads[0].0].structure != Structure::Bridge { return None; }
        let mut away = (1..last).map(|i| if start { i } else { last - i });
        let first = away.find(|&i| !shared.contains(ramp.line[i]))?;
        if !away.any(|i| shared.contains(ramp.line[i])) { return None; }

        // Split the space between the nearest lane centres. Giving
        // the ramp its full mapped width could take a through lane.
        let outside = |r: &Road| r.width * (1. - 1. / f64::from(r.lanes.max(1))) / 2.;
        let section = |i: usize| {
            let p = ramp.line[i];
            let (s, d) = geom::project(&main.line, p);
            let (q, _) = geom::at(&main.line, s)?;
            let a = &roads[ramp.road_at(i.min(last - 1))];
            let b = &roads[main.road_at(main.sample(s).saturating_sub(1))];
            if !matches!(b.class.as_str(), "motorway" | "trunk") || a.layer != b.layer || d <= outside(a) + outside(b) { return None; }
            let n = (q - p) / d;
            let half = a.width / 2.;
            let edge = (d + outside(a) - outside(b)) / 2.;
            Some([p - n * half, p + n * half.min(edge)])
        };
        let tail = if start { first..=last } else { 0..=first };
        let sections = tail.map(section).collect::<Option<Vec<_>>>()?;
        // A crossing, unlike a ramp running alongside, changes sides.
        if sections.windows(2).any(|w| (w[0][1] - w[0][0]).dot(w[1][1] - w[1][0]) <= 0.) { return None; }
        Some(Shape::union(sections.windows(2).map(|w| Polygon::quad([w[0][0], w[0][1], w[1][1], w[1][0]]))))
    }

    /// Where a deck runs higher or lower than the one it shares space with,
    /// too much to use its asphalt. A ramp can share an abutment and much of
    /// a deck and still drop away from it, so ask at each station along the
    /// overlap: its middle says nothing about the ends.
    pub(super) fn own_level(&self, c: usize, shared: &Shape, apart: impl Fn(P) -> f64) -> Shape {
        if shared.is_empty() { return Shape::default(); }
        let chain = &self.chains[c];
        let half = chain.roads.iter().map(|&(r, _)| self.net.roads[r].width / 2.).fold(0., f64::max) + 6.;
        let [lo, hi] = shared.bounds();
        let away: Vec<bool> = chain.line.iter().map(|&p| apart(p) >= FLUSH).collect();
        let bands: Vec<Polygon> = chain.line.windows(2).zip(away.windows(2))
            .filter(|(w, away)| (away[0] || away[1]) && geom::overlaps(geom::bounds(*w), [lo - half, hi + half]))
            .flat_map(|(w, _)| geom::stroke(w, 2. * half, geom::Cap::Butt).0).collect();
        if bands.is_empty() { Shape::default() } else { Shape::union(bands).and(shared) }
    }

    /// Two square ends leave a wedge open to the valley outside a bend.
    /// Carry the narrower pavement around the corner on the bridge, then
    /// let the usual bevel cut it flush against the square tunnel mouth.
    pub(super) fn portal_corner(&self, node: u64) -> Option<([P; 3], f64)> {
        let [a, b] = self.net.arms[&node][..] else { return None };
        if ![a, b].iter().any(|arm| self.net.roads[arm.road].structure == Structure::Tunnel) { return None; }
        let end = |arm: Arm| {
            let road = &self.net.roads[arm.road];
            let line = &road.line;
            let (p, q) = if arm.start { (line[0], line[1]) } else { (line[line.len() - 1], line[line.len() - 2]) };
            (p, (q - p).clamp_length_max(EDGE), road.width / 2.)
        };
        let ((p, u, a), (q, v, b)) = (end(a), end(b));
        (p == q && u.dot(v) < 0. && u.perp_dot(v) != 0.).then_some(([p + u, p, p + v], a.min(b)))
    }
}

#[test]
fn a_ramp_that_bends_back_beside_the_bridge_keeps_its_own_asphalt() {
    use super::tests::roads;

    for reverse in [false, true] {
        // The two outlines still touch at the widest separation.
        let mut through = [[-80, 0], [0, 0], [210, 0]];
        let mut exit = [[0, 0], [35, 4], [75, 7], [110, 7], [155, 4], [200, 4]];
        let mut bank = [[200, 4], [270, 10]];
        if reverse { through.reverse(); exit.reverse(); bank.reverse(); }
        let inputs = roads(&[
            ("highway=motorway bridge=yes layer=1 lanes=2 width=10", &through),
            ("highway=motorway_link bridge=yes layer=1 lanes=1 width=4", &exit),
            ("highway=motorway_link lanes=1 width=4", &bank),
        ]);
        let (network, _) = crate::build(&inputs);
        let [main, ramp] = &network.decks[..] else { panic!("expected two decks") };
        let paved = |p| {
            let asphalt = [main, ramp].map(|d| d.asphalt.contains(p));
            assert_eq!(asphalt, [main, ramp].map(|d| d.outline.contains(p)), "deck edge at {p}");
            asphalt
        };
        // Keep the initial gore on the through deck in either direction.
        assert_eq!(paved(P::new(18., 2.)), [true, false]);
        assert_eq!(paved(P::new(90., 7.)), [false, true]);
        for x in 160..200 {
            let x = f64::from(x);
            assert_eq!(paved(P::new(x, 4.)), [false, true], "ramp at {x}");
            for y in [-2.5, 2.5] { assert_eq!(paved(P::new(x, y)), [true, false], "through at {x}"); }
        }
    }
}

#[test]
fn a_ramp_that_drops_away_from_a_shared_abutment_stays_paved() {
    use super::tests::{roads, terrain};

    for reverse in [false, true] {
        // Both bridges begin on one bank. The ramp comes down on a slope
        // beside the wide deck before it has left its outer lane.
        let mut main = [[0, -60], [0, 0], [0, 30], [0, 90]];
        let mut exit = [[0, 0], [3, 14], [10, 27]];
        let mut bank = [[10, 27], [24, 40], [60, 48]];
        if reverse { main.reverse(); exit.reverse(); bank.reverse(); }
        let [a, b, c, d] = main;
        let mut inputs = roads(&[
            ("highway=motorway oneway=yes lanes=4", &[a, b]),
            ("highway=motorway oneway=yes lanes=4 bridge=yes layer=1", &[b, c]),
            ("highway=motorway oneway=yes lanes=4", &[c, d]),
            ("highway=motorway_link oneway=yes lanes=1 bridge=yes layer=1", &exit),
            ("highway=motorway_link oneway=yes lanes=1", &bank),
        ]);
        terrain(&mut inputs, |x| 400. - ((x - 8.) / 3.).clamp(0., 5.));
        let (network, _) = crate::build(&inputs);
        let ramp = network.roads.iter().find(|r| r.class == "motorway_link" && r.structure == Structure::Bridge).unwrap();
        let height = |line: &[P], heights: &[f64], p: P| {
            let (s, _) = geom::project(line, p);
            let mut at = 0.;
            for (w, h) in line.windows(2).zip(heights.windows(2)) {
                let l = w[0].distance(w[1]);
                if s <= at + l { return h[0] + (h[1] - h[0]) * ((s - at) / l); }
                at += l;
            }
            heights[heights.len() - 1]
        };
        let (mut low, length) = (0_f64, geom::length(&ramp.line));
        for i in 1..(length * 2.) as usize {
            let (p, _) = geom::at(&ramp.line, i as f64 / 2.).unwrap();
            let own = height(&ramp.line, &ramp.heights, p);
            let gaps: Vec<f64> = network.decks.iter().filter(|d| d.asphalt.contains(p) && d.outline.contains(p)).map(|d| (height(&d.line, &d.heights, p) - own).abs()).collect();
            assert!(gaps.iter().any(|&g| g < 0.5), "no asphalt at {p}: {gaps:?}");
            low = low.max(gaps.into_iter().fold(0., f64::max));
        }
        assert!(low > 0.6, "the decks never part: {low}");
    }
}

#[test]
fn a_ramp_rejoining_the_same_bridge_keeps_both_gores() {
    use super::tests::roads;

    let inputs = roads(&[
        ("highway=motorway bridge=yes layer=1 lanes=2 width=10", &[[-80, 0], [0, 0], [200, 0], [280, 0]]),
        ("highway=motorway_link bridge=yes layer=1 lanes=1 width=4", &[[0, 0], [50, 4], [100, 7], [150, 4], [200, 0]]),
    ]);
    let net = crate::graph::build(&inputs);
    let (shapes, joins) = Decks::new(&net, &inputs).shapes();
    assert_eq!(joins[1].len(), 2);
    for x in [25., 175.] {
        let p = P::new(x, 2.);
        assert!(shapes[0].iter().all(|s| s.contains(p)));
        assert!(shapes[1].iter().all(|s| !s.contains(p)));
    }
}

#[test]
fn rounding_the_shared_edge_cannot_release_a_ramp() {
    use super::tests::roads;
    use map_core::{Ground, Polygon, Shape};

    for start in [true, false] {
        let mut link = [[0, 0], [40, 0]];
        if !start { link.reverse(); }
        let inputs = roads(&[
            ("highway=motorway bridge=yes lanes=3 width=12", &[[0, -80], [0, 0], [0, 80]]),
            ("highway=motorway_link bridge=yes lanes=1", &link),
            ("highway=motorway_link lanes=1", &[[40, 0], [100, 0]]),
        ]);
        let net = crate::graph::build(&inputs);
        let decks = Decks::new(&net, &inputs);
        let [main, ramp] = &decks.chains[..] else { panic!("expected two decks") };
        let ground = Ground::new(&inputs.frame, &inputs.terrain);
        let fit = |edge, width| {
            let overlap = Shape::from(Polygon::rectangle([P::new(edge, -2.), P::new(width, 2.)]));
            let joins = [vec![], vec![(start, 0, overlap)]];
            let mut levels = [vec![402.; main.line.len()], ramp.line.iter().map(|p| 402. - p.x / 20.).collect()];
            let pinned = decks.flush_all(&joins, &ground, &mut levels);
            (pinned[1].len(), levels[1].clone())
        };
        // The same square end rounded either way by a fraction of an overlay cell.
        let shared = fit(-0.0001, 6.);
        assert_eq!(shared, fit(0.0001, 6.));
        assert!(shared.0 >= 2);
        let last = ramp.line.len() - 1;
        assert_eq!(shared.1[if start { 1 } else { last - 1 }], 402.);
        assert_eq!(shared.1[if start { last } else { 0 }], 400.);
        // Touching at the node alone doesn't give the ramp a shared grade.
        assert_eq!(fit(-0.0001, 0.5).0, 0);
    }
}

#[test]
fn a_bridge_paves_both_sides_of_the_bend_at_a_square_portal() {
    use super::tests::roads;
    use map_core::P;

    // The middle of a wide cap is on its boundary, so a point-in-polygon
    // check alone can give different results in the two orientations.
    for (lanes, width) in [(2, 8), (3, 12)] {
        let road = format!("highway=motorway lanes={lanes} width={width}");
        let span = format!("{road} bridge=yes layer=1");
        let bore = format!("{road} tunnel=yes layer=-1");
        for (x, y) in [(-120_i32, -8), (-120, 8), (120, -8), (120, 8)] {
            let bridge = (span.as_str(), &[[-x, y], [0, 0]][..]);
            let tunnel = (bore.as_str(), &[[0, 0], [x, 0]][..]);
            for ways in [[bridge, tunnel], [tunnel, bridge]] {
                let (network, _) = crate::build(&roads(&ways));
                let deck = |kind| network.decks.iter().find(|d| d.structure == kind).unwrap();
                let paved = |kind, p| deck(kind).outline.contains(p) && deck(kind).asphalt.contains(p);
                // Smoothing turns the first segment away from the mapped axis.
                let mouth = &deck(Structure::Tunnel).line;
                let into = (mouth[1] - mouth[0]).normalize();
                for side in 1 - width..width {
                    let offset = f64::from(side) / 2.;
                    for (kind, step) in [(Structure::Bridge, -0.02), (Structure::Tunnel, 0.02)] {
                        let p = P::new(step * f64::from(x.signum()), offset);
                        assert!(paved(Structure::Bridge, p) || paved(Structure::Tunnel, p), "gap at {p}");
                        let face = mouth[0] + into * step + into.perp() * offset;
                        assert!(paved(kind, face), "{kind:?} at {face}, {x} {y} {width}");
                    }
                }
            }
        }
    }
}
