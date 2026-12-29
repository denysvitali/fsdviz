use super::{Chain, Decks, GRADE, RISE, ROUND, STEP};
use map_core::{Frame, Ground, MARGIN, P};

pub(super) fn on_grid(ground: &Ground, p: P) -> bool {
    let far = ground.origin + ground.step * (Ground::NODES - 1) as f64;
    p.cmpge(ground.origin).all() && p.cmple(far).all()
}

/// The ground is piecewise linear. A sharp peak between two deck
/// stations can lie on any of the three families of triangle edges.
fn triangle_edges(ground: &Ground, line: [P; 2], cuts: &mut Vec<f64>) {
    let [a, b] = line.map(|v| (v - ground.origin) / ground.step);
    cuts.clear();
    for axis in [P::X, P::Y, P::ONE] {
        let (u, v) = (a.dot(axis), b.dot(axis));
        for i in u.min(v).floor() as i32 + 1..u.max(v).ceil() as i32 {
            cuts.push((f64::from(i) - u) / (v - u));
        }
    }
    cuts.sort_unstable_by(f64::total_cmp);
    cuts.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
}

impl Decks<'_> {
    /// Ways are whole, but the ground grid ends just beyond the unit.
    /// Outside it, `floor` repeats the rim. A hillside there can be hundreds
    /// of metres above a distant viaduct, enough for the grade fit to carry
    /// the false rise all the way back across the unit edge.
    pub(super) fn clear_terrain(
        &self, c: usize, ground: &Ground, mut ridges: Option<&mut Ridges<'_>>, mut need: impl FnMut(f64, f64, f64),
    ) {
        let chain = &self.chains[c];
        let n = chain.stations[chain.stations.len() - 1];
        let tunnel = self.sign(c) < 0.;
        let mut previous: Option<(P, f64)> = None;
        let mut cuts = vec![];
        for (&p, &s) in chain.line.iter().zip(&chain.stations) {
            if !on_grid(ground, p) {
                previous = None;
                continue;
            }
            if tunnel {
                need(s, 0., self.bores[c].depth() - ground.floor(p));
                continue;
            }
            if s.min(n - s) <= 10. { continue; }
            let last = previous.replace((p, s)).filter(|_| ridges.is_some());
            let mut observe = |at, point| {
                let height = ground.floor(point) + 0.05;
                need(at, 0., height);
                if let Some(ridges) = &mut ridges { ridges.add(at, point, height); }
            };
            if let Some((q, start)) = last {
                triangle_edges(ground, [q, p], &mut cuts);
                for &t in &cuts { observe(start + t * (s - start), q.lerp(p, t)); }
            }
            observe(s, p);
        }
    }

    /// Only a through viaduct has room and a common grade for a long
    /// climb. Don't spread local changes at the abutments into the next
    /// unit by measuring the rise from an already adjusted profile.
    pub(super) fn ridges(&self, c: usize, reference: Option<[f64; 2]>) -> Option<Ridges<'_>> {
        let [a, b] = reference?;
        let chain = &self.chains[c];
        let n = chain.stations[chain.stations.len() - 1];
        if n <= MARGIN || self.sign(c) < 0. || self.net.roads[chain.roads[0].0].class.ends_with("_link") { return None; }
        Some(Ridges { chain, frame: &self.net.frame, start: a, grade: (b - a) / n, tops: vec![] })
    }
}

/// A long viaduct needn't dive between nearby ridges. For each window
/// containing a station, find the highest terrain rise above the reference.
/// Average the maxima so a pair of ridges gets one climb. Keep ordinary
/// clearance constraints as well, including rises too tall for this grade.
/// Reserve room in the margin for a crossing above us and final rounding.
const RADIUS: f64 = (MARGIN - RISE) / 2. - ROUND - STEP;

pub(super) struct Ridges<'a> {
    chain: &'a Chain,
    frame: &'a Frame,
    start: f64,
    grade: f64,
    tops: Vec<(f64, f64, f64)>,
}

impl Ridges<'_> {
    /// Add terrain in station order. Keep disjoint intervals of window
    /// centres, giving each overlap to the higher ridge. Widen the crest
    /// by the distance used by rounding, including interpolation.
    fn add(&mut self, s: f64, p: P, height: f64) {
        let rise = (height - (self.start + self.grade * s)).min(2. * RADIUS * GRADE);
        if rise <= 0. { return; }
        let reach = (RADIUS + ROUND + STEP) * self.frame.metre(p);
        let mut start = s - reach;
        while let Some((a, b, h)) = self.tops.last_mut() {
            if *b <= start { break; }
            if *h >= rise { start = *b; break; }
            if *a < start { *b = start; break; }
            self.tops.pop();
        }
        self.tops.push((start, s + reach, rise));
    }

    pub(super) fn raise(&self, base: &[f64], risen: &mut [f64], fade: impl Fn(f64) -> f64) {
        if self.tops.is_empty() { return; }
        let n = self.chain.stations[self.chain.stations.len() - 1];
        for (k, &s) in self.chain.stations.iter().enumerate() {
            let r = RADIUS * self.frame.metre(self.chain.line[k]);
            let from = self.tops.partition_point(|&(_, b, _)| b <= s - r);
            let area: f64 = self.tops[from..].iter().take_while(|&&(a, _, _)| a < s + r)
                .map(|&(a, b, h)| (b.min(s + r) - a.max(s - r)) * h).sum();
            // The base may already include part of the climb. Ease only
            // the extra lift away as the abutment takes over the profile.
            let free = s.min(n - s);
            let lift = (area / (2. * r)).min(GRADE * free);
            let crest = base[k].min(self.start + self.grade * s) + lift;
            risen[k] += (crest - risen[k]).max(0.) * (1. - fade(free));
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
            // The second street crosses beyond the grid. The far bank
            // also has a mapped approach, but only a reference height.
            ("highway=secondary", &[[700, 10], [1750, 1060]]),
            ("highway=motorway", &[[2500, 1250], [2700, 1350]]),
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
        assert!((deck.height(P::new(2500., 1250.)) - reference(2500.)).abs() < 0.001);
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

#[test]
fn a_viaduct_holds_its_grade_between_nearby_ridges() {
    use super::tests::{roads, terrain};
    use map_core::{Geometry, Structure, P};

    let mut inputs = roads(&[
        ("highway=motorway bridge=yes layer=1", &[[-700, 0], [700, 0]]),
        ("highway=motorway", &[[-850, 0], [-700, 0]]),
        ("highway=motorway", &[[700, 0], [850, 0]]),
    ]);
    let Geometry::Line(nodes) = &inputs.features[0].geometry else { unreachable!() };
    for &(node, _) in nodes { inputs.deck_heights.insert((Structure::Bridge, node), 400.); }
    terrain(&mut inputs, |x| {
        let valley = (560. - x.abs()).clamp(0., 20.);
        let ridge = (16. - (x.abs() - 64.).abs()).max(0.) * 2.;
        let shoulder = (8. - (x - 600.).abs()).max(0.) * 0.5;
        400. - valley + ridge + shoulder
    });
    let (network, ground) = crate::build(&inputs);
    let deck = &network.decks[0];
    for x in [-700., -320., 320., 700.] {
        assert!((deck.height(P::new(x, 0.)) - 400.).abs() < 0.001);
    }
    // The last rise mustn't pull the approach up to the grade limit.
    assert!((deck.height(P::new(695., 0.)) - 400.).abs() < 0.075);
    // Both narrow crests lie between the deck's own stations.
    let x = 10. * ground.step;
    let peak = ground.floor(P::new(x, 0.));
    assert!(peak > 410.);
    for i in -64..=64 {
        let p = P::new(x * f64::from(i) / 64., 0.);
        assert!(deck.height(p) >= peak + 0.049, "{p} below {peak}");
    }
    for (w, h) in deck.line.windows(2).zip(deck.heights.windows(2)) {
        assert!((h[1] - h[0]).abs() < 0.08 * w[0].distance(w[1]));
    }
}

#[test]
fn the_climb_over_a_viaduct_starts_at_the_bank() {
    use super::{tests::{roads, terrain}, CLEAR};
    use map_core::{Geometry, Structure};

    for dir in [-1, 1] {
        let mut inputs = roads(&[
            ("highway=motorway bridge=yes layer=1 lanes=2 width=10", &[[0, -700], [0, 700]]),
            ("highway=residential bridge=yes layer=2", &[[-48 * dir, 0], [48 * dir, 0]]),
        ]);
        let Geometry::Line(nodes) = &inputs.features[0].geometry else { unreachable!() };
        for &(node, _) in nodes { inputs.deck_heights.insert((Structure::Bridge, node), 400.); }
        // The straight 8% climb clears the viaduct. The extra allowance
        // for crossfall needs a small lift at the first station beside it.
        let slope = |x: f64| 400. + CLEAR + 0.55 + 0.08 * x;
        terrain(&mut inputs, |x| slope(x) - (40. - x.abs()).clamp(0., 10.));
        let (network, _) = crate::build(&inputs);
        let deck = |class| network.decks.iter().find(|d| network.roads[d.roads[0]].class == class).unwrap();
        let (above, below) = (deck("residential"), deck("motorway"));
        for x in [-48., 48.] {
            assert!((above.height(P::new(x, 0.)) - slope(x)).abs() < 0.001);
        }
        for x in [-5., 0., 5.] {
            let p = P::new(x, 0.);
            assert!(above.height(p) - below.height(p) >= CLEAR);
        }
        for (w, h) in above.line.windows(2).zip(above.heights.windows(2)) {
            let grade = (h[1] - h[0]) / (w[1].x - w[0].x);
            assert!((0.07..0.09).contains(&grade), "grade {grade} at {w:?}");
        }
    }
}
