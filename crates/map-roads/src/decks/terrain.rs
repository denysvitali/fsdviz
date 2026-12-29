use super::Decks;
use map_core::Ground;

impl Decks<'_> {
    /// Ways are whole, but the ground grid ends just beyond the unit.
    /// Outside it, `floor` repeats the rim. A hillside there can be hundreds
    /// of metres above a distant viaduct, enough for the grade fit to carry
    /// the false rise all the way back across the unit edge.
    pub(super) fn clear_terrain(&self, c: usize, ground: &Ground, mut need: impl FnMut(f64, f64, f64)) {
        let chain = &self.chains[c];
        let n = chain.stations[chain.stations.len() - 1];
        let tunnel = self.sign(c) < 0.;
        let far = ground.origin + ground.step * (Ground::NODES - 1) as f64;
        for (&p, &s) in chain.line.iter().zip(&chain.stations) {
            if !p.cmpge(ground.origin).all() || !p.cmple(far).all() { continue; }
            if tunnel {
                need(s, 0., self.bores[c].depth() - ground.floor(p));
            } else if s.min(n - s) > 10. {
                need(s, 0., ground.floor(p) + 0.05);
            }
        }
    }
}

#[test]
fn a_remote_hillside_cannot_change_the_grade_at_the_edge() {
    use super::{tests::roads, CLEAR, GRADE};
    use map_core::{Geometry, Structure, P};

    for (kind, tags, sign) in [
        (Structure::Bridge, "highway=motorway bridge=yes layer=1", 1.),
        (Structure::Tunnel, "highway=motorway tunnel=yes layer=-1", -1.),
    ] {
        let mut inputs = roads(&[
            (tags, &[[-900, -450], [2500, 1250]]),
            ("highway=secondary", &[[-20, 40], [20, -40]]),
        ]);
        let Geometry::Line(nodes) = &inputs.features[0].geometry else { unreachable!() };
        let reference = |x: f64| 400. + 0.01 * x;
        for &(node, p) in nodes { inputs.deck_heights.insert((kind, node), reference(p.x)); }
        // A hillside parallel to the deck. Clamping x alone moves the
        // samples up the slope (down it for the tunnel). The only real
        // obstacle is the street in the middle of the unit.
        let t = &mut inputs.terrain;
        for (i, z) in t.heights.iter_mut().enumerate() {
            let p = t.origin + P::new((i % t.columns) as f64, (i / t.columns) as f64) * t.step;
            let hill = (p.y - 0.5 * p.x - 50.).clamp(0., 160.);
            let valley = ((p.x.abs() - 80.) * 0.2).clamp(0., 20.);
            *z = (400. + sign * (hill - valley)) as f32;
        }
        let (network, ground) = crate::build(&inputs);
        let deck = &network.decks[0];
        let clearance = if sign > 0. { CLEAR } else { deck.bore.depth() };
        assert!(sign * (deck.height(P::ZERO) - ground.floor(P::ZERO)) >= clearance);
        for offset in [-40., 0., 40.] {
            let x = inputs.frame.side / 2. + offset;
            let z = deck.height(P::new(x, x / 2.));
            assert!((z - reference(x)).abs() < 0.001, "{kind:?} at {x}: {z}");
        }
        for (w, h) in deck.line.windows(2).zip(deck.heights.windows(2)) {
            assert!((h[1] - h[0]).abs() <= (GRADE + 0.001) * w[0].distance(w[1]));
        }
    }
}
