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
fn a_bridge_paves_both_sides_of_the_bend_at_a_square_portal() {
    use super::tests::roads;
    use map_core::P;

    for y in [-8, 8] {
        let bridge = ("highway=motorway bridge=yes layer=1 lanes=2 width=8", &[[-120, y], [0, 0]][..]);
        let tunnel = ("highway=motorway tunnel=yes layer=-1 lanes=2 width=8", &[[0, 0], [120, 0]][..]);
        for ways in [[bridge, tunnel], [tunnel, bridge]] {
            let (roads, _) = crate::build(&roads(&ways));
            let deck = |kind| roads.decks.iter().find(|d| d.structure == kind).unwrap();
            for side in -7..=7 {
                for (kind, x) in [(Structure::Bridge, -0.02), (Structure::Tunnel, 0.02)] {
                    let p = P::new(x, f64::from(side) / 2.);
                    let d = deck(kind);
                    assert!(d.outline.contains(p) && d.asphalt.contains(p), "{kind:?} at {p}");
                }
            }
        }
    }
}
