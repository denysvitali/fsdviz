//! A road's own coordinates: metres along its line and to its left.
use map_core::{Polygon, P};

pub struct Track {
    points: Vec<P>,
    /// Metres from the start to each point.
    stations: Vec<f64>,
    /// How far each point moves per metre of offset: mitred normals.
    mitres: Vec<P>,
}

impl Track {
    pub fn new(line: &[P]) -> Option<Self> {
        let mut points: Vec<P> = vec![];
        for &p in line {
            if points.last().is_none_or(|q| q.distance(p) > 1e-3) { points.push(p); }
        }
        if points.len() < 2 { return None; }
        let mut stations = vec![0.];
        for w in points.windows(2) { stations.push(stations[stations.len() - 1] + w[0].distance(w[1])); }
        let normals: Vec<P> = points.windows(2).map(|w| (w[1] - w[0]).normalize().perp()).collect();
        let mitres = (0..points.len()).map(|i| {
            let (a, b) = (normals[i.saturating_sub(1)], normals[i.min(normals.len() - 1)]);
            let m = a + b;
            if m.length_squared() < 1. { a } else { m * (2. / m.length_squared()) }
        }).collect();
        Some(Self { points, stations, mitres })
    }

    /// Map the coordinates of a toll row to the actual paved width
    /// along both approaches, retaining the mitre at each bend.
    pub fn taper(&mut self, scale: impl Fn(f64) -> f64) {
        for (off, &at) in self.mitres.iter_mut().zip(&self.stations) {
            *off *= scale(at);
        }
    }

    /// Share the mitre an unsplit bend would have had.
    pub fn join(&mut self, next: &mut Self) -> bool {
        let end = self.points.len() - 1;
        let a = self.mitres[end];
        let b = next.mitres[0];
        if a.dot(b) < 0.85 || self.points[end].distance(next.points[0]) > 0.01 { return false; }
        let m = (a + b) / (1. + a.dot(b));
        self.mitres[end] = m;
        next.mitres[0] = m;
        true
    }

    pub fn bounds(&self) -> [P; 2] {
        map_core::geom::bounds(&self.points)
    }

    pub fn length(&self) -> f64 {
        self.stations[self.stations.len() - 1]
    }

    /// Continues straight beyond the ends. Beside a bend, stations fan out.
    pub fn at(&self, station: f64, left: f64) -> P {
        let i = self.stations.partition_point(|&s| s <= station).clamp(1, self.points.len() - 1) - 1;
        let t = (station - self.stations[i]) / (self.stations[i + 1] - self.stations[i]);
        self.points[i].lerp(self.points[i + 1], t) + self.mitres[i].lerp(self.mitres[i + 1], t.clamp(0., 1.)) * left
    }

    /// The direction there, evened out over a car's length.
    pub fn along(&self, station: f64) -> P {
        let [a, b] = [-1.8, 1.8].map(|d| (station + d).clamp(0., self.length()));
        (self.at(b, 0.) - self.at(a, 0.)).normalize_or(P::X)
    }

    /// The nearest station and the offset to the left.
    pub fn locate(&self, p: P) -> (f64, f64) {
        let (station, off) = map_core::geom::project(&self.points, p);
        (station, off.copysign(self.along(station).perp_dot(p - self.at(station, 0.))))
    }

    /// The photo search extends past both ends. Keep the longitudinal
    /// distance beyond an endpoint out of the lateral offset.
    pub fn locate_extended(&self, p: P) -> (f64, f64) {
        let (s, off) = self.locate(p);
        if s > 0. && s < self.length() { return (s, off); }
        let d = p - self.at(s, 0.);
        let along = self.along(s);
        (s + d.dot(along), along.perp_dot(d))
    }

    /// A painted line whose offset may change on the way.
    pub fn ribbon(&self, from: f64, to: f64, width: f64, left: &dyn Fn(f64) -> f64) -> Polygon {
        let mut stops = vec![from];
        stops.extend(self.stations.iter().filter(|&&s| s > from + 0.05 && s < to - 0.05));
        if (left(from) - left(to)).abs() > 0.02 {
            stops.extend((1..).map(|i| from + 4. * f64::from(i)).take_while(|&s| s < to - 0.05));
            stops.sort_by(f64::total_cmp);
        }
        stops.push(to);
        // Sub-pixel errors in adjacent photo samples make long stripes
        // kink. Keep the endpoints shared by successive pieces and use
        // their chord only if it stays within half a stripe of the trace.
        let centre = |s| self.at(s, left(s));
        let a = centre(from);
        let chord = centre(to) - a;
        if stops.len() > 2 && chord.length() > 0.98 * (to - from) && stops.iter().all(|&s| {
            centre(s).distance(a + chord * ((s - from) / (to - from))) < (0.5 * width).min(0.09)
        }) { stops = vec![from, to]; }
        let side = |by: f64| stops.iter().map(move |&s| self.at(s, left(s) + by)).collect::<Vec<_>>();
        let mut ring = side(-width / 2.);
        ring.extend(side(width / 2.).into_iter().rev());
        Polygon::new(vec![ring])
    }
}

/// A right-angled frame at one place on a road.
#[derive(Clone, Copy, Debug)]
pub struct Spot {
    pub at: P,
    pub along: P,
}

impl Spot {
    pub fn point(&self, along: f64, left: f64) -> P {
        self.at + self.along * along + self.along.perp() * left
    }

    pub fn polygon(&self, corners: &[[f64; 2]]) -> Polygon {
        Polygon::new(vec![corners.iter().map(|c| self.point(c[0], c[1])).collect()])
    }

    pub fn rectangle(&self, along: [f64; 2], left: [f64; 2]) -> Polygon {
        self.polygon(&[[along[0], left[0]], [along[1], left[0]], [along[1], left[1]], [along[0], left[1]]])
    }

    /// Facing the other way.
    pub fn back(self) -> Self {
        Self { along: -self.along, ..self }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keeps_real_bends_but_ignores_centimetres_of_jitter() {
        let stripe = |y| Track::new(&[P::ZERO, P::new(5., y), P::new(10., 0.)]).unwrap()
            .ribbon(0., 10., 0.14, &|_| 0.).rings[0].len();
        assert_eq!(stripe(0.05), 4);
        assert_eq!(stripe(0.25), 6);
    }

    #[test]
    fn follows_bends() {
        let t = Track::new(&[P::ZERO, P::new(10., 0.), P::new(10., 10.)]).unwrap();
        assert_eq!((t.length(), t.at(15., 1.)), (20., P::new(9., 5.5)));
        assert!(t.at(10., 1.).distance(P::new(9., 1.)) < 1e-9);
        let (s, off) = t.locate(P::new(5., -2.));
        assert_eq!((s, off), (5., -2.));
        assert!((t.ribbon(2., 8., 0.2, &|_| 1.).area() - 1.2).abs() < 0.2);
        assert!(Track::new(&[P::ZERO, P::ZERO]).is_none());
    }
}
