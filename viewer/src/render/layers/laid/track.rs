//! The driven path near a band, and where points lie against it.
use crate::analysis::route::Pose;

/// The driven path near a band, in the pose plane, with metres driven.
pub(super) struct Track {
    pub(super) points: Vec<([f64; 2], f64)>,
    /// A circle around every [`Self::RUN`] pieces.
    pub(super) circles: Vec<([f64; 2], f64)>,
}

/// A point against the path: metres off it and driven, its side, and the
/// direction of the path there.
#[derive(Clone, Copy)]
pub(super) struct Place {
    pub(super) off: f64,
    pub(super) at: f64,
    pub(super) right: bool,
    pub(super) along: [f64; 2],
}

impl Place {
    /// The direction of the path, one metre long.
    pub(super) fn unit(&self) -> [f64; 2] {
        let long = self.along[0].hypot(self.along[1]).max(1e-9);
        self.along.map(|v| v / long)
    }
}

impl Track {
    const RUN: usize = 12;
    /// Metres by which a later pass has to be nearer.
    const CLEARLY: f64 = 1.0;

    /// What `run` drove from `reach` before `middle` until as far after it.
    pub(super) fn around<P: Pose>(run: &[P], middle: f64, reach: f64) -> Self {
        let near = |m: f64| run.partition_point(|p| p.meters() < m);
        let mut points: Vec<([f64; 2], f64)> = vec![];
        for p in &run[near(middle - reach)..near(middle + reach)] {
            // The same points for every window: bands agree on whose ground is whose.
            if points.last().is_none_or(|l| (p.meters() / 1.5).floor() > (l.1 / 1.5).floor()) {
                points.push(([p.east(), p.north()], p.meters()));
            }
        }
        Self::new(points)
    }

    pub(super) fn new(points: Vec<([f64; 2], f64)>) -> Self {
        let circles = (0..points.len().saturating_sub(1)).step_by(Self::RUN).map(|i| {
            let run = &points[i..=(i + Self::RUN).min(points.len() - 1)];
            let middle = run[run.len() / 2].0;
            (middle, run.iter().map(|(p, _)| (p[0] - middle[0]).hypot(p[1] - middle[1])).fold(0.0, f64::max))
        }).collect();
        Self { points, circles }
    }

    /// Metres driven at the point of the path nearest to `p`.
    pub(super) fn station(&self, p: [f64; 2]) -> f64 {
        self.locate(p).at
    }

    /// Where the path is after `at` metres, and its direction there.
    pub(super) fn place(&self, at: f64) -> ([f64; 2], [f64; 2]) {
        const EITHER: f64 = 2.0;
        // Parked for the whole stretch.
        if self.points.len() < 2 { return (self.points.first().map_or([0.; 2], |p| p.0), [1., 0.]); }
        let point = |at: f64| {
            let k = self.points.partition_point(|p| p.1 <= at).clamp(1, self.points.len() - 1);
            let ((a, from), (b, to)) = (self.points[k - 1], self.points[k]);
            let t = (at - from) / (to - from).max(1e-9);
            [0, 1].map(|i| a[i] + (b[i] - a[i]) * t)
        };
        let (a, b) = (point(at - EITHER), point(at + EITHER));
        let along = [b[0] - a[0], b[1] - a[1]];
        (point(at), Place { off: 0., at, right: false, along }.unit())
    }

    /// The point of the path nearest to `p`. Of two passes the first wins
    /// unless the other is clearly closer.
    pub(super) fn locate(&self, p: [f64; 2]) -> Place {
        self.search(p, || 0..self.circles.len())
    }

    /// The circles that can hold the nearest point to any place within
    /// `reach` of `middle`, as long as the path comes that close to it.
    pub(super) fn near(&self, middle: [f64; 2], reach: f64) -> Vec<usize> {
        (0..self.circles.len()).filter(|&i| {
            let (c, r) = self.circles[i];
            (c[0] - middle[0]).hypot(c[1] - middle[1]) < r + 2. * reach + Self::CLEARLY
        }).collect()
    }

    /// [`Self::locate`] among the circles from [`Self::near`].
    pub(super) fn locate_in(&self, near: &[usize], p: [f64; 2]) -> Place {
        self.search(p, || near.iter().copied())
    }

    fn search<I: Iterator<Item = usize>>(&self, p: [f64; 2], among: impl Fn() -> I) -> Place {
        // A centre is itself on the path, giving an upper bound on
        // the nearest distance. Work in squared metres until we need
        // the margin. Coordinates here are local and bounded.
        let away = |c: &([f64; 2], f64)| (p[0] - c.0[0]).powi(2) + (p[1] - c.0[1]).powi(2);
        let near = among().map(|i| away(&self.circles[i])).fold(f64::INFINITY, f64::min).sqrt() + Self::CLEARLY;
        let mut best = Place { off: f64::INFINITY, at: self.points.first().map_or(0.0, |s| s.1), right: false, along: [1.0, 0.0] };
        for i in among().filter(|&i| away(&self.circles[i]) <= (near + self.circles[i].1).powi(2)) {
            let from = i * Self::RUN;
            for w in self.points[from..=(from + Self::RUN).min(self.points.len() - 1)].windows(2) {
                let ((a, from), (b, to)) = (w[0], w[1]);
                let (d, q) = ([b[0] - a[0], b[1] - a[1]], [p[0] - a[0], p[1] - a[1]]);
                let t = ((q[0] * d[0] + q[1] * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-9)).clamp(0.0, 1.0);
                let (off, at) = (((q[0] - t * d[0]).powi(2) + (q[1] - t * d[1]).powi(2)).sqrt(), from + (to - from) * t);
                if off < best.off - if at - best.at > 40.0 { Self::CLEARLY } else { 0.0 } {
                    best = Place { off, at, right: d[0] * q[1] - d[1] * q[0] < 0.0, along: d };
                }
            }
        }
        best
    }
}
