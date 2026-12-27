//! Finds every line painted along a road, wherever it runs and however it
//! drifts. A line is a chain of thin bright pieces on even asphalt. Kerbs,
//! cars, sunlight between shadows and arrows fail in the pieces, single marks
//! in the chain.
use super::grid::{fit, median, Grid};
use super::STEP;

/// Metres between rows. Across, samples are [`STEP`] apart.
const ROW: f64 = 0.2;
/// Samples from a line's middle to the asphalt beside it.
const FLANK: usize = 5;
/// The longest gap within one line.
const GAP: f64 = 15.;
/// An unbroken piece from here on is no dash.
const LONG: f64 = 7.5;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Piece {
    pub from: f64,
    pub to: f64,
    /// Not hidden by a car or a tree and only guessed from the rest.
    pub seen: bool,
}

#[derive(Clone, Debug)]
pub struct Line {
    pub yellow: bool,
    pub pieces: Vec<Piece>,
    /// Station and offset to the left, along the line.
    pub path: Vec<[f64; 2]>,
    pub confidence: f64,
}

/// A road's asphalt straightened out: rows along it, columns to the left.
pub struct Strip {
    first: i64,
    light: Grid,
    white: Grid,
    yellow: Grid,
    /// The brightness of sunlit asphalt around each row.
    lit: Vec<f32>,
}

impl Strip {
    /// `half` metres to both sides. `colour` takes a station and an offset.
    pub fn new(from: f64, to: f64, half: f64, colour: impl Fn(f64, f64) -> Option<[f32; 3]>) -> Self {
        let first = (from / ROW).ceil() as i64;
        let rows = ((to / ROW).floor() as i64 - first).max(0) as usize;
        let cols = 2 * (half / STEP).round() as usize + 1 + 2 * FLANK;
        let blank = || Grid { rows, cols, v: vec![0.; rows * cols] };
        let (mut light, mut white, mut yellow) = (blank(), blank(), blank());
        for i in 0..rows * cols {
            let Some([r, g, b]) = colour((first + (i / cols) as i64) as f64 * ROW, super::metres(i % cols, cols)) else { continue };
            light.v[i] = (r + g + b) / 3.;
            white.v[i] = r.min(g).min(b);
            yellow.v[i] = ((r.min(g) - b - 4. - g * 0.043) / (6. + g * 0.105)).clamp(0., 1.) * ((r - 0.81 * g + 1.) / (2. + 0.08 * g)).clamp(0., 1.);
        }
        let lit = lit(&light);
        let mut out = Self { first, white: blank(), yellow: blank(), light, lit };
        for r in 0..rows {
            for c in FLANK..cols - FLANK {
                let i = r * cols + c;
                let (a, b) = (out.light.v[i - FLANK], out.light.v[i + FLANK]);
                let (low, high, lit) = (a.min(b), a.max(b), out.lit[r]);
                // The same asphalt on both sides, and no sun shining through.
                if low < 9. || high > 1.3 * lit || high - low > 4. + 0.2 * high || high < 0.6 * lit && out.light.v[i] > 0.75 * lit { continue; }
                let wing = white.v[i - FLANK].max(white.v[i + FLANK]);
                if white.v[i] > 22. { out.white.v[i] = ((white.v[i] - wing * 1.05) / (4. + 0.14 * wing)).clamp(0., 1.); }
                let wing = yellow.v[i - FLANK].max(yellow.v[i + FLANK]);
                if out.light.v[i] > 0.9 * high { out.yellow.v[i] = ((yellow.v[i] - wing) * 1.4).clamp(0., 1.); }
            }
        }
        out.white = out.white.smooth_along(3);
        out.yellow = out.yellow.smooth_along(3);
        out
    }

    fn row(&self, station: f64) -> Option<usize> {
        usize::try_from((station / ROW).round() as i64 - self.first).ok().filter(|&r| r < self.light.rows)
    }

    /// Whether plain asphalt is visible, in the sun or in even shade.
    fn plain(&self, r: usize, left: f64) -> bool {
        let at = |by: f64| self.light.between(r as f64, (left + by) / STEP + (self.light.cols - 1) as f64 / 2.);
        let [a, v, b] = [-0.45, 0., 0.45].map(at);
        v > 18. && v < 1.25 * self.lit[r] && (v - a).abs() < 3. + 0.1 * v && (v - b).abs() < 3. + 0.1 * v
    }

    /// The share of a stretch where plain, sunlit asphalt is visible.
    pub fn clear(&self, from: f64, to: f64, left: f64) -> f64 {
        let (mut clear, mut all) = (0, 0);
        for r in (0..((to - from) / ROW) as usize).filter_map(|i| self.row(from + i as f64 * ROW)) {
            all += 1;
            let c = (left / STEP + (self.light.cols - 1) as f64 / 2.).round().clamp(0., (self.light.cols - 1) as f64) as usize;
            clear += usize::from(self.plain(r, left) && self.light.at(r, c) > 0.7 * self.lit[r]);
        }
        if all == 0 { 0. } else { clear as f64 / all as f64 }
    }

    /// Whether something covers more than a third of a gap in a line.
    fn hidden(&self, from: f64, to: f64, left: &dyn Fn(f64) -> f64) -> bool {
        let rows: Vec<bool> = (0..=((to - from) / ROW) as usize).map(|i| from + i as f64 * ROW)
            .filter_map(|s| self.row(s).map(|r| self.plain(r, left(s)))).collect();
        rows.iter().filter(|p| !**p).count() * 3 > rows.len()
    }

    /// `ignore` names places that carry other paint, by station, and what
    /// only looks like a white line, by station and offset.
    pub fn lines(&self, ignore: &dyn Fn(f64) -> bool, rail: &dyn Fn(f64, f64) -> bool) -> Vec<Line> {
        let mut found: Vec<(f64, Line)> = vec![];
        for (yellow, score) in [(true, &self.yellow), (false, &self.white)] {
            for chain in chains(self.marks(score, ignore)) {
                let rails = chain.iter().flat_map(|m| &m.points).filter(|p| rail(p[0], p[1])).count();
                if !yellow && rails * 2 > chain.iter().map(|m| m.points.len()).sum() { continue; }
                found.extend(self.judge(&chain, yellow));
            }
        }
        // Worn yellow is also a bit white, and white beside yellow a bit
        // yellow. The stronger one is right.
        found.sort_by(|a, b| b.0.total_cmp(&a.0));
        let mut out: Vec<Line> = vec![];
        for (_, line) in found {
            let covered = line.path.iter().filter(|p| out.iter().any(|o| o.covers(p[0]) && (o.left(p[0]) - p[1]).abs() < 0.18)).count();
            if covered * 2 < line.path.len() { out.push(line); }
        }
        out.sort_by(|a, b| a.path[0][0].total_cmp(&b.path[0][0]).then(a.path[0][1].total_cmp(&b.path[0][1])));
        out
    }

    /// Bright pieces, followed from row to row.
    fn marks(&self, score: &Grid, ignore: &dyn Fn(f64) -> bool) -> Vec<Mark> {
        let mut open: Vec<Mark> = vec![];
        let mut out = vec![];
        for r in 0..score.rows {
            let station = (self.first + r as i64) as f64 * ROW;
            let line = score.row(r);
            let mut peaks: Vec<[f64; 2]> = vec![];
            if !ignore(station) {
                for c in FLANK..score.cols - FLANK {
                    if line[c] < 0.3 || line[c] < line[c - 1] || line[c] <= line[c + 1] { continue; }
                    let [a, b, d] = [line[c - 1], line[c], line[c + 1]].map(f64::from);
                    peaks.push([super::metres(c, score.cols) + (d - a) / (a + b + d) * STEP, b]);
                }
            }
            let mut taken = vec![false; peaks.len()];
            open.retain_mut(|m| {
                let last = m.points[m.points.len() - 1];
                let near = (0..peaks.len()).filter(|&i| !taken[i]).map(|i| (i, (peaks[i][0] - last[1]).abs())).min_by(|a, b| a.1.total_cmp(&b.1));
                if let Some((i, _)) = near.filter(|n| n.1 < 0.13) {
                    taken[i] = true;
                    m.points.push([station, peaks[i][0], peaks[i][1]]);
                    return true;
                }
                if station - last[0] < 2.5 * ROW { return true; }
                out.push(std::mem::take(m));
                false
            });
            open.extend(peaks.iter().zip(&taken).filter(|p| !p.1).map(|p| Mark { points: vec![[station, p.0[0], p.0[1]]] }));
        }
        out.append(&mut open);
        out.retain(|m| m.length() > 0.7 && m.points.len() as f64 * ROW > 0.75 * m.length());
        out.retain(|m| m.length() < 2. || m.slope().0.abs() < 0.13);
        out.sort_by(|a, b| a.from().total_cmp(&b.from()));
        out
    }

    /// Whether a chain is a line, and its paint. The number ranks it among
    /// others at the same place.
    fn judge(&self, chain: &[Mark], yellow: bool) -> Option<(f64, Line)> {
        let points: Vec<[f64; 3]> = chain.iter().flat_map(|m| &m.points).copied().collect();
        let path = smooth_path(&points);
        let left = |s: f64| crate::lines::between(&path, s).unwrap_or_default();
        // Specks between a line's parts have been smoothed over.
        let mut spans: Vec<[f64; 2]> = vec![];
        for m in chain {
            match spans.last_mut() {
                Some(last) if m.from() - last[1] < 0.55 => last[1] = last[1].max(m.to()),
                _ => spans.push([m.from() - ROW / 2., m.to() + ROW / 2.]),
            }
        }
        let mut pieces: Vec<Piece> = vec![];
        let mut sure = false;
        let long = |s: &[f64; 2]| s[1] - s[0] >= LONG;
        for group in spans.chunk_by(|a, b| long(a) == long(b)) {
            if long(&group[0]) {
                sure |= group.iter().map(|s| s[1] - s[0]).sum::<f64>() >= 11.;
                pieces.extend(group.iter().map(|s| Piece { from: s[0], to: s[1], seen: true }));
            } else if let Some([on, period, phase]) = rhythm(group) {
                let index = |s: &[f64; 2]| (((s[0] + s[1]) / 2. - phase) / period).round() as i64;
                let (a, b) = (index(&group[0]), index(&group[group.len() - 1]));
                let (mut seen, mut bare, mut blind) = (0, 0, 0);
                for k in a..=b {
                    let middle = phase + k as f64 * period;
                    let (from, to) = (middle - on / 2., middle + on / 2.);
                    let hit = group.iter().any(|s| index(s) == k);
                    if hit || self.hidden(from, to, &left) { pieces.push(Piece { from, to, seen: hit }); } else { bare += 1; }
                    seen += i32::from(hit);
                    blind += i32::from(hit && self.hidden(to, middle + period - on / 2., &left));
                }
                // Light through leaves has a rhythm too, but no road between.
                sure |= seen >= if on < 1.7 { 5 } else { 3 } && bare * 3 <= seen && blind * 2 <= seen;
            } else {
                pieces.extend(group.iter().filter(|s| s[1] - s[0] > 1.5).map(|s| Piece { from: s[0], to: s[1], seen: true }));
            }
        }
        if !sure { return None; }
        // Cars stand on unbroken lines, and trees hang over them.
        let gaps: Vec<Piece> = pieces.windows(2).filter(|w| long(&[w[0].from, w[0].to]) && long(&[w[1].from, w[1].to]))
            .map(|w| Piece { from: w[0].to, to: w[1].from, seen: false }).filter(|g| g.to > g.from && self.hidden(g.from, g.to, &left)).collect();
        pieces.extend(gaps);
        pieces.sort_by(|a, b| a.from.total_cmp(&b.from));
        // Beside a kerb the asphalt ends on one side.
        let mut sides: Vec<f64> = points.iter().filter_map(|p| {
            let at = |by: f64| f64::from(self.light.between(self.row(p[0])? as f64, (p[1] + by) / STEP + (self.light.cols - 1) as f64 / 2.)).into();
            let (a, b): (Option<f64>, Option<f64>) = (at(-0.55), at(0.55));
            Some((a? / b?.max(1.)).ln())
        }).collect();
        if median(&mut sides).abs() > 0.11 { return None; }
        let strength = points.iter().map(|p| p[2]).sum::<f64>() / points.len() as f64;
        Some((strength * points.len() as f64 * if yellow { 1.3 } else { 1. }, Line { yellow, pieces, path, confidence: 0.4 + 0.6 * strength }))
    }
}

impl Line {
    pub fn covers(&self, station: f64) -> bool {
        self.path[0][0] - 0.5 <= station && station <= self.path[self.path.len() - 1][0] + 0.5
    }

    pub fn left(&self, station: f64) -> f64 {
        crate::lines::between(&self.path, station).unwrap_or_default()
    }
}

/// The 65th percentile of the brightness, by stretches of 10 m with their
/// neighbours.
fn lit(light: &Grid) -> Vec<f32> {
    let block = (10. / ROW) as usize;
    let blocks: Vec<f32> = (0..light.rows.div_ceil(block)).map(|k| {
        let rows = (k * block).saturating_sub(block)..((k + 2) * block).min(light.rows);
        let mut v: Vec<f64> = rows.step_by(3).flat_map(|r| light.row(r).iter().step_by(3)).filter(|v| **v > 0.).map(|v| f64::from(*v)).collect();
        v.sort_by(f64::total_cmp);
        v.get(v.len() * 65 / 100).map_or(1., |v| *v as f32)
    }).collect();
    (0..light.rows).map(|r| blocks[r / block]).collect()
}

/// One bright piece: station, offset and score of each of its rows.
#[derive(Clone, Debug, Default)]
struct Mark {
    points: Vec<[f64; 3]>,
}

impl Mark {
    fn from(&self) -> f64 { self.points[0][0] }
    fn to(&self) -> f64 { self.points[self.points.len() - 1][0] }
    fn length(&self) -> f64 { self.to() - self.from() }
    fn slope(&self) -> (f64, f64) { fit(&self.points.iter().map(|p| (p[0], p[1])).collect::<Vec<_>>()) }
}

/// Joins pieces that continue each other.
fn chains(marks: Vec<Mark>) -> Vec<Vec<Mark>> {
    let mut out: Vec<Vec<Mark>> = vec![];
    // The first that may still be continued.
    let mut live = 0;
    for m in marks {
        let start = m.points[..m.points.len().min(8)].iter().map(|p| p[1]).sum::<f64>() / m.points.len().min(8) as f64;
        while live < out.len() && m.from() - out[live][out[live].len() - 1].to() > 4. * GAP { live += 1; }
        let error = |chain: &[Mark]| {
            let end = chain[chain.len() - 1].to();
            let gap = m.from() - end;
            if !(-0.1..GAP).contains(&gap) { return None; }
            let tail: Vec<(f64, f64)> = chain.iter().rev().flat_map(|c| c.points.iter().rev()).take_while(|p| p[0] > end - 18.).map(|p| (p[0], p[1])).collect();
            let known = end - tail[tail.len() - 1].0;
            let (slope, zero) = if known > 5. { fit(&tail) } else { (0., tail.iter().map(|t| t.1).sum::<f64>() / tail.len() as f64) };
            let off = (slope * m.from() + zero - start).abs();
            (off < 0.16 + gap * if known > 12. { 0.012 } else { 0.03 }).then_some(off + gap * 0.03)
        };
        let best = (live..out.len()).filter_map(|i| Some((i, error(&out[i])?))).min_by(|a, b| a.1.total_cmp(&b.1));
        match best {
            Some((i, _)) => out[i].push(m),
            None => out.push(vec![m]),
        }
    }
    out
}

/// The offsets every 2 m, each fitted to its surroundings.
fn smooth_path(points: &[[f64; 3]]) -> Vec<[f64; 2]> {
    let (from, to) = (points[0][0], points[points.len() - 1][0]);
    let steps = ((to - from) / 2.).ceil().max(1.) as usize;
    let mut out = vec![];
    for i in 0..=steps {
        let s = from + (to - from) * i as f64 / steps as f64;
        let near = |reach: f64| {
            let (a, b) = (points.partition_point(|p| p[0] < s - reach), points.partition_point(|p| p[0] <= s + reach));
            points[a..b].iter().map(|p| (p[0] - s, p[1])).collect::<Vec<_>>()
        };
        let close = near(3.);
        // Nothing here: a gap, which the neighbours bridge.
        if close.is_empty() { continue; }
        let wide = near(5.);
        let spread = wide[wide.len() - 1].0 - wide[0].0;
        out.push([s, if spread > 4. { fit(&wide).1 } else { close.iter().map(|p| p.1).sum::<f64>() / close.len() as f64 }]);
    }
    out
}

/// The length of dashes, their period and the middle of any, if they keep one.
fn rhythm(spans: &[[f64; 2]]) -> Option<[f64; 3]> {
    if spans.len() < 3 { return None; }
    let mut lengths: Vec<f64> = spans.iter().map(|s| s[1] - s[0]).collect();
    let on = median(&mut lengths);
    if lengths.iter().filter(|l| (**l - on).abs() < 0.3 + 0.2 * on).count() * 4 < lengths.len() * 3 { return None; }
    let on = regular(on);
    let middles: Vec<f64> = spans.iter().map(|s| (s[0] + s[1]) / 2.).collect();
    // The longest that fits: a part of a period fits too.
    (0..).map(|i| 19. - 0.05 * f64::from(i)).take_while(|p| *p > on + 0.45).find_map(|period| {
        let (sin, cos) = middles.iter().map(|m| (m / period * std::f64::consts::TAU).sin_cos()).fold((0., 0.), |s, v| (s.0 + v.0, s.1 + v.1));
        let phase = f64::atan2(sin, cos) / std::f64::consts::TAU * period;
        let fits = middles.iter().filter(|m| { let d = (*m - phase) / period; (d - d.round()).abs() * period < 0.12 + 0.06 * period.min(5.) }).count();
        (fits * 10 >= middles.len() * 8).then_some([on, period, phase])
    })
}

/// Dashes are laid to a gauge: 2.8 m read off a photo means 3.
fn regular(on: f64) -> f64 {
    [1., 1.5, 2., 3., 4., 4.5, 6.].into_iter().min_by(|a: &f64, b| (a - on).abs().total_cmp(&(b - on).abs())).filter(|g| (g - on).abs() < 0.4).unwrap_or(on)
}
