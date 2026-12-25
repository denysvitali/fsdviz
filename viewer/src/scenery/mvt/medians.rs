//! Guard rails between the carriageways of motorways. The map has them hardly
//! ever, yet hardly any motorway is without. They stand halfway between two
//! lines that run against each other with nothing else in between, and leave
//! a gap wherever something crosses. Illustrative: what the map has or the car
//! saw there replaces them (render/layers/greenery).
use super::super::details::{Class, Road};
use super::segments::Line;

/// Metres between places on the rail.
const STEP: f32 = 10.;
/// Between the middles of two carriageways, metres: next to each other, and
/// about as far as one rail serves both.
const APART: [f32; 2] = [7., 28.];
/// Cosine of the angle at which they run against each other.
const AGAINST: f32 = -0.96;
/// Another road this near leaves an opening, metres.
const CLEAR: f32 = 9.;
/// Shorter pieces are where a junction frays, metres.
const SHORT: f32 = 60.;
/// From one place to the next it may stray this far to the side, metres.
const STRAY: f32 = 2.;
const POINTS: usize = 4096;

fn expressway(r: &Road) -> bool {
    r.oneway && !r.link && !r.tunnel && !r.roundabout && matches!(r.class, Class::Motorway | Class::Trunk)
}

/// A straight piece of a road in metres, with what tells if it is near.
struct Piece {
    a: [f32; 2],
    d: [f32; 2],
    long: f32,
    fast: bool,
    trunk: bool,
}

impl Piece {
    fn of(r: &Road, width: f32) -> impl Iterator<Item = Self> + '_ {
        let (fast, trunk) = (expressway(r), r.class == Class::Trunk);
        r.line.windows(2).filter_map(move |w| {
            let [a, b] = [w[0], w[1]].map(|p| p.map(|v| v * width));
            let long = (b[0] - a[0]).hypot(b[1] - a[1]);
            (long > 0.01).then(|| Self { a, d: [(b[0] - a[0]) / long, (b[1] - a[1]) / long], long, fast, trunk })
        })
    }

    /// The nearest place on it, and how far that is.
    fn near(&self, p: [f32; 2]) -> ([f32; 2], f32) {
        let t = ((p[0] - self.a[0]) * self.d[0] + (p[1] - self.a[1]) * self.d[1]).clamp(0., self.long);
        let q = [self.a[0] + self.d[0] * t, self.a[1] + self.d[1] * t];
        (q, (p[0] - q[0]).hypot(p[1] - q[1]))
    }
}

/// The rails of a tile, in tile units like its `roads`, which still have the
/// buffer around it.
pub fn rails(roads: &[Road], width: f32) -> Vec<Line> {
    if !roads.iter().any(expressway) { return vec![]; }
    // Bridges and tunnels pass over or below. Ways for people on foot don't
    // cross on the ground.
    let pieces: Vec<Piece> = roads.iter().filter(|r| expressway(r) || !r.structure && r.class >= Class::Track).flat_map(|r| Piece::of(r, width)).collect();
    let mut out: Vec<Line> = vec![];
    let mut left = POINTS;
    // Every pair would come twice: once from either side.
    for of in pieces.iter().filter(|p| p.fast && (p.d[0], p.d[1]) > (0., 0.)) {
        let steps = (of.long / STEP).ceil().max(1.);
        let mut run: Line = vec![];
        for k in 0..=steps as usize {
            if left == 0 { break; }
            let at = of.long * k as f32 / steps;
            let p = [of.a[0] + of.d[0] * at, of.a[1] + of.d[1] * at];
            let middle = middle(of, p, &pieces);
            let goes_on = middle.is_some_and(|m| run.last().is_none_or(|l| {
                let by = [m[0] - l[0], m[1] - l[1]];
                (by[0] * of.d[1] - by[1] * of.d[0]).abs() < STRAY && by[0] * of.d[0] + by[1] * of.d[1] > 0.
            }));
            if !goes_on && !run.is_empty() { out.push(std::mem::take(&mut run)); }
            if let Some(m) = middle { run.push(m); left -= 1; }
        }
        if !run.is_empty() { out.push(run); }
    }
    let mut out = joined(out);
    out.retain(|l| l.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).sum::<f32>() >= SHORT);
    out.iter_mut().flatten().for_each(|p| *p = p.map(|v| v / width));
    out
}

/// Halfway to the nearest carriageway the other way, unless something is there.
fn middle(of: &Piece, p: [f32; 2], pieces: &[Piece]) -> Option<[f32; 2]> {
    let (q, apart) = pieces.iter().filter(|o| o.fast && o.trunk == of.trunk && o.d[0] * of.d[0] + o.d[1] * of.d[1] < AGAINST)
        .map(|o| o.near(p))
        // Beside it, not past its end.
        .filter(|(q, d)| ((q[0] - p[0]) * of.d[0] + (q[1] - p[1]) * of.d[1]).abs() < 0.3 * d + 0.5)
        .min_by(|a, b| a.1.total_cmp(&b.1))?;
    if !(APART[0]..APART[1]).contains(&apart) { return None; }
    let m = [(p[0] + q[0]) / 2., (p[1] + q[1]) / 2.];
    // A carriageway has to keep half of the way over. Anything else is an opening.
    let free = pieces.iter().all(|o| o.near(m).1 > if o.fast { 0.4 * apart } else { CLEAR });
    free.then_some(m)
}

/// Runs of neighbouring pieces as one.
fn joined(runs: Vec<Line>) -> Vec<Line> {
    let mut out: Vec<Line> = vec![];
    for mut run in runs {
        let near = |a: Option<&[f32; 2]>, b: Option<&[f32; 2]>| a.zip(b).is_some_and(|(a, b)| (a[0] - b[0]).hypot(a[1] - b[1]) < STRAY);
        while let Some(i) = out.iter().position(|o| near(o.last(), run.first()) || near(run.last(), o.first())) {
            let other = out.swap_remove(i);
            let (mut first, second) = if near(other.last(), run.first()) { (other, run) } else { (run, other) };
            first.extend_from_slice(&second[1..]);
            run = first;
        }
        out.push(run);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    const WIDTH: f32 = 1000.;

    fn road(class: Class, line: &[[f32; 2]]) -> Road {
        Road {
            line: line.iter().map(|p| p.map(|v| v / WIDTH)).collect(), class, width: 0., oneway: class >= Class::Trunk, link: false,
            structure: false, roundabout: false, unpaved: false, covered: false, tunnel: false,
        }
    }

    fn found(roads: &[Road]) -> Vec<Vec<[f32; 2]>> {
        rails(roads, WIDTH).into_iter().map(|l| l.into_iter().map(|p| p.map(|v| v * WIDTH)).collect()).collect()
    }

    fn motorway() -> [Road; 2] {
        // In pieces that don't end side by side, with a slight bend.
        [road(Class::Motorway, &[[0., 500.], [130., 500.], [600., 520.]]), road(Class::Motorway, &[[600., 534.], [90., 512.], [0., 512.]])]
    }

    #[test]
    fn a_motorway_has_one_rail_down_the_middle() {
        let rails = found(&motorway());
        assert_eq!(rails.len(), 1, "{rails:?}");
        assert!(rails[0][0][0] < 1. && rails[0].last().unwrap()[0] > 590.);
        assert!(rails[0].windows(2).all(|w| w[1][0] > w[0][0] && (w[1][1] - w[0][1]).abs() < 1.5));
        assert!(rails[0].iter().all(|p| p[1] > 505. && p[1] < 528.));
    }

    #[test]
    fn it_opens_where_something_crosses_or_joins() {
        let [a, b] = motorway();
        let gap = |road: Road| {
            let rails = found(&[a.clone(), b.clone(), road]);
            rails.iter().all(|l| l.windows(2).all(|w| !(w[0][0] < 300. && w[1][0] > 300.)))
        };
        // A crossover for the police, and a street on the same level.
        assert!(gap(road(Class::Service, &[[300., 507.], [300., 521.]])));
        assert!(gap(road(Class::Tertiary, &[[300., 300.], [300., 700.]])));
        // One above or below leaves it alone.
        assert!(!gap(Road { structure: true, ..road(Class::Tertiary, &[[300., 300.], [300., 700.]]) }));
    }

    #[test]
    fn nothing_stands_beside_a_single_road_or_between_two_that_part() {
        let [a, b] = motorway();
        assert!(found(std::slice::from_ref(&a)).is_empty());
        // The same way, far apart, or lanes for both ways on one line.
        assert!(found(&[a.clone(), Road { line: a.line.iter().map(|p| [p[0], p[1] + 0.012]).collect(), ..a.clone() }]).is_empty());
        assert!(found(&[a.clone(), Road { line: b.line.iter().map(|p| [p[0], p[1] + 0.03]).collect(), ..b.clone() }]).is_empty());
        assert!(found(&[Road { oneway: false, ..a }, b]).is_empty());
    }
}
