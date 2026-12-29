use super::{Arm, Decks, EDGE};
use map_core::{Structure, P};

impl Decks<'_> {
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
