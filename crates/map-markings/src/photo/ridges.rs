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
/// Of a white line's score. Clear paint has at least 1.
const STRONG: f32 = 3.;
/// Metres across times the brightness beyond asphalt's: fresh white 0.18 m
/// wide, 2.5 times as bright.
const PAINT: f64 = 0.27;
/// The longest gap within one line.
const GAP: f64 = 15.;
/// The longest stretch out of view between two parts of a solid line.
const HIDDEN: f64 = 40.;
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
    /// Orange: at a building site, instead of the usual lines.
    pub temporary: bool,
    pub pieces: Vec<Piece>,
    /// Station and offset to the left, along the line.
    pub path: Vec<[f64; 2]>,
    pub confidence: f64,
    /// Long or regular enough on its own. Others only count as the
    /// continuation of one that is.
    sure: bool,
    /// The darkest asphalt it was seen on.
    dark: f32,
}

/// A road's asphalt straightened out: rows along it, columns to the left.
pub struct Strip {
    /// Expected motorway dash and gap. A ramp can share the main carriageway.
    gauge: Option<[f64; 2]>,
    first: i64,
    light: Grid,
    white: Grid,
    yellow: Grid,
    /// The logarithm of red over blue. The sky lights a shadow bluer.
    warm: Grid,
    /// The same of green over the mean of the others.
    green: Grid,
    /// The brightness of sunlit asphalt around each row.
    lit: Vec<f32>,
}

impl Strip {
    /// `half` metres to both sides. `colour` takes a station and an offset.
    pub fn new(from: f64, to: f64, half: f64, gauge: Option<[f64; 2]>, colour: impl Fn(f64, f64) -> Option<[f32; 3]>) -> Self {
        let first = (from / ROW).ceil() as i64;
        let rows = ((to / ROW).floor() as i64 - first).max(0) as usize;
        let cols = 2 * (half / STEP).round() as usize + 1 + 2 * FLANK;
        let blank = || Grid { rows, cols, v: vec![0.; rows * cols] };
        let [mut light, mut white, mut yellow, mut warm, mut green] = [(); 5].map(|()| blank());
        for i in 0..rows * cols {
            let Some([r, g, b]) = colour((first + (i / cols) as i64) as f64 * ROW, super::metres(i % cols, cols)) else { continue };
            light.v[i] = (r + g + b) / 3.;
            white.v[i] = r.min(g).min(b);
            warm.v[i] = ((r + 6.) / (b + 6.)).ln();
            green.v[i] = ((2. * g + 12.) / (r + b + 12.)).ln();
            yellow.v[i] = ((r.min(g) - b - 4. - g * 0.043) / (6. + g * 0.105)).clamp(0., 1.) * ((r - 0.81 * g + 1.) / (2. + 0.08 * g)).clamp(0., 1.);
        }
        let lit = lit(&light);
        // Noise first: what is cut off at 0 below wouldn't cancel out.
        let [light, white, yellow, warm, green] = [light, white, yellow, warm, green].map(|g| g.smooth_along(3));
        let mut out = Self { first, gauge, white: blank(), yellow: blank(), light, warm, green, lit };
        for r in 0..rows {
            for c in FLANK..cols - FLANK {
                let i = r * cols + c;
                let (a, b) = (out.light.v[i - FLANK], out.light.v[i + FLANK]);
                let (low, high, lit) = (a.min(b), a.max(b), out.lit[r]);
                // Next to a motorway median the outside may be pale concrete.
                // A bright white stripe can still stand out against both.
                if gauge.is_some() && low > 65. && white.v[i] > 1.5 * low && white.v[i] > 1.2 * high {
                    out.white.v[i] = 1.;
                }
                // The same asphalt on both sides, and no sun shining through.
                if low < 9. || high > 1.3 * lit || high - low > 4. + 0.2 * high { continue; }
                if high < 0.6 * lit && out.light.v[i - 2..=i + 2].iter().any(|v| *v > 0.75 * lit) { continue; }
                let wing = white.v[i - FLANK].max(white.v[i + FLANK]);
                if white.v[i] > 22. { out.white.v[i] = ((white.v[i] - wing * 1.05) / (4. + 0.14 * wing)).clamp(0., STRONG); }
                let wing = yellow.v[i - FLANK].max(yellow.v[i + FLANK]);
                if out.light.v[i] > 0.9 * high { out.yellow.v[i] = ((yellow.v[i] - wing) * 1.4).max(0.); }
                // In the shade yellow is hardly more than a tint. Sunlight is
                // warmer too, but no greener.
                if high < 0.62 * lit {
                    let tint = |of: &Grid, from: f32, to: f32| ((of.v[i] - of.v[i - FLANK].max(of.v[i + FLANK]) - from) / (to - from)).clamp(0., 1.);
                    let tint = tint(&out.warm, 0.04, 0.12) * tint(&out.green, 0.03, 0.07);
                    let ridge = ((out.light.v[i] - high * 1.05) / (4. + 0.14 * high)).clamp(0., 1.);
                    out.yellow.v[i] = out.yellow.v[i].max(ridge * tint);
                    out.white.v[i] *= 1. - tint;
                }
            }
            if gauge.is_some() {
                Self::paired(white.row(r), &mut out.white.v[r * cols..(r + 1) * cols], out.lit[r]);
            }
        }
        out
    }

    /// For two motorway stripes 30–50 cm apart each can fall on the
    /// other's background sample. Require two white crests, a dark dip
    /// between and similar asphalt outside them. Follow each independently
    /// so a broken line can run right alongside a continuous one.
    fn paired(white: &[f32], score: &mut [f32], lit: f32) {
        let peak = |i: usize| white[i] > 80. && white[i] > white[i - 1] && white[i] >= white[i + 1];
        let end = white.len() - FLANK;
        for i in FLANK..end {
            if !peak(i) { continue; }
            for j in i + 3..(i + FLANK + 1).min(end) {
                if !peak(j) { continue; }
                let (a, b) = (white[i - 4], white[j + 4]);
                let (low, high) = (a.min(b), a.max(b));
                let crest = white[i].min(white[j]);
                if low < 55. || high > 1.24 * lit.min(low) || crest < 1.46 * high { continue; }
                if white[i + 1..j].iter().all(|&v| v > 0.9 * crest) { continue; }
                // Preserve the centroid for a line between two samples.
                score[i - 2..=j + 2].fill(0.);
                for c in [i, j] {
                    score[c] = STRONG;
                    for k in [c - 1, c + 1] {
                        score[k] = 2. * (white[k] - high).max(0.) / (white[c] - high);
                    }
                }
            }
        }
    }

    fn row(&self, station: f64) -> Option<usize> {
        usize::try_from((station / ROW).round() as i64 - self.first).ok().filter(|&r| r < self.light.rows)
    }

    /// When an adjacent stripe occupies a background sample, check
    /// outside its crest. This matters even in the gaps between dashes.
    fn flank(&self, r: usize, left: f64, by: f64) -> f32 {
        let at = |offset: f64| self.light.between(r as f64, (left + offset) / STEP + (self.light.cols - 1) as f64 / 2.);
        let near = at(by);
        if self.gauge.is_some() {
            let c = self.column(left);
            if (3..=FLANK).any(|d| self.white.at(r, if by < 0. { c - d } else { c + d }) >= 0.8 * STRONG) {
                let far = at(by.signum() * 0.83);
                if far > 0.55 * self.lit[r] && near > 1.1 * far { return far; }
            }
        }
        near
    }

    /// Whether plain asphalt is visible, in the sun or in even shade.
    fn plain(&self, r: usize, left: f64) -> bool {
        let v = self.light.between(r as f64, left / STEP + (self.light.cols - 1) as f64 / 2.);
        let [a, b] = [-0.45, 0.45].map(|by| self.flank(r, left, by));
        v > 18. && v < 1.25 * self.lit[r] && (v - a).abs() < 3. + 0.1 * v && (v - b).abs() < 3. + 0.1 * v
    }

    /// The share of a stretch where a line would show, up to a metre beside
    /// the offset. Yellow hardly does in the shade.
    pub fn clear(&self, from: f64, to: f64, left: f64, yellow: bool) -> f64 {
        let rows: Vec<usize> = (0..((to - from) / ROW) as usize).filter_map(|i| self.row(from + i as f64 * ROW)).collect();
        let clear = rows.iter().filter(|&&r| {
            let lit = self.lit[r];
            (-4..=4).map(|i| left + 0.25 * f64::from(i)).filter(|&l| {
                let c = (l / STEP + (self.light.cols - 1) as f64 / 2.).round().clamp(0., (self.light.cols - 1) as f64) as usize;
                let v = self.light.at(r, c);
                // Between the bars of a hatching the asphalt isn't plain.
                let sunny = (0.75..1.2).contains(&(v / lit)) && self.green.at(r, c).abs() < 0.05 && self.warm.at(r, c).abs() < 0.2;
                sunny || !yellow && v > 32. && self.plain(r, l)
            }).count() > 4
        }).count();
        clear as f64 / rows.len().max(1) as f64
    }

    fn column(&self, left: f64) -> usize {
        let c = (left / STEP + (self.light.cols - 1) as f64 / 2.).round() as usize;
        c.clamp(FLANK, self.light.cols - 1 - FLANK)
    }

    fn cell(&self, station: f64, left: f64) -> Option<(usize, usize)> {
        Some((self.row(station)?, self.column(left)))
    }

    /// The darker of the asphalt on both sides.
    fn beside(&self, (r, c): (usize, usize)) -> f32 {
        self.light.at(r, c - FLANK).min(self.light.at(r, c + FLANK))
    }

    /// The metres of a gap in a line where asphalt without paint is in view.
    /// What is darker than `dark` may hide some.
    fn bare(&self, from: f64, to: f64, dark: f32, left: &dyn Fn(f64) -> f64) -> f64 {
        (0..((to - from) / ROW).round() as usize).map(|i| from + (i as f64 + 0.5) * ROW).filter(|&s| {
            self.cell(s, left(s)).is_some_and(|(r, c)| self.light.at(r, c) > dark.min(0.6 * self.lit[r]) && self.plain(r, left(s)))
        }).count() as f64 * ROW
    }

    /// How much paint a gap shows on average, where noise cancels out. Bare
    /// asphalt has 0, and from 1 on there is some.
    fn faint(&self, from: f64, to: f64, yellow: bool, left: &dyn Fn(f64) -> f64) -> f64 {
        let cells: Vec<_> = (0..((to - from) / ROW).ceil() as usize).filter_map(|k| { let s = from + k as f64 * ROW; self.cell(s, left(s)) }).collect();
        let mean = |f: &dyn Fn(usize, usize) -> f32| cells.iter().map(|&(r, c)| f(r, c)).sum::<f32>() / cells.len().max(1) as f32;
        let ridge = |of: &Grid| mean(&|r, c| (of.at(r, c - 1) + of.at(r, c) + of.at(r, c + 1)) / 3. - (of.at(r, c - FLANK) + of.at(r, c + FLANK)) / 2.);
        f64::from(if yellow {
            let warm = ridge(&self.warm);
            ((warm + ridge(&self.green)) / 0.06).min(warm / 0.03)
        } else {
            ridge(&self.light) / (0.15 * mean(&|r, c| self.beside((r, c)))).max(1.)
        })
    }

    /// Which parts of a chain belong together, by the gap after each.
    fn joints(&self, spans: &[[f64; 2]], dark: f32, yellow: bool, left: &dyn Fn(f64) -> f64) -> Vec<bool> {
        let size = |s: &[f64; 2]| s[1] - s[0];
        // Cars stand on unbroken lines, and trees hang over them. A nick is
        // worn, or the cross at the end of a bay.
        let mut out: Vec<bool> = spans.windows(2).map(|w| {
            let gap = w[1][0] - w[0][1];
            self.bare(w[0][1], w[1][0], dark, left) < 0.25 + 0.1 * gap || gap < 1.3 && size(&w[0]).min(size(&w[1])) > 3.
        }).collect();
        // In deep shade a line falls to pieces. Those between two long ones
        // are judged together, as a short gap says little.
        let long: Vec<usize> = (0..spans.len()).filter(|&i| size(&spans[i]) > 2.5).collect();
        for w in long.windows(2) {
            let (mut sum, mut all, mut open) = (0., 0., false);
            for i in (w[0]..w[1]).filter(|&i| !out[i]) {
                // The ends are blurred.
                let (from, to) = (spans[i][1] + 0.4, spans[i + 1][0] - 0.4);
                let steps = ((to - from) / 2.).ceil().max(1.);
                let step = (to - from).max(ROW) / steps;
                for k in 0..steps as usize {
                    let a = from + step * k as f64;
                    if self.bare(a, a + step, dark, left) < 0.3 * step { continue; }
                    let v = self.faint(a, a + step, yellow, left);
                    open |= step > 0.9 && v < 1.;
                    sum += v * step;
                    all += step;
                }
            }
            if !open && sum >= all { out[w[0]..w[1]].fill(true); }
        }
        out
    }

    /// Joins solid lines of one kind that disappear under something, such as
    /// a tent, and come out at the other end.
    fn bridge(&self, lines: &mut Vec<Line>, ignore: &dyn Fn(f64) -> bool) {
        let mut i = 0;
        while i < lines.len() {
            let a = &lines[i];
            let next = (0..lines.len()).filter(|&j| j != i && self.continues(a, &lines[j], ignore)).min_by(|&j, &k| lines[j].path[0][0].total_cmp(&lines[k].path[0][0]));
            let Some(j) = next else { i += 1; continue };
            let b = lines.remove(j);
            if j < i { i -= 1; }
            let a = &mut lines[i];
            a.pieces.push(Piece { from: a.pieces[a.pieces.len() - 1].to, to: b.pieces[0].from, seen: false });
            a.pieces.extend(b.pieces);
            a.path.extend(b.path);
            a.confidence = a.confidence.min(b.confidence);
            a.sure = true;
            a.dark = a.dark.min(b.dark);
        }
    }

    fn continues(&self, a: &Line, b: &Line, ignore: &dyn Fn(f64) -> bool) -> bool {
        let (from, to) = (a.pieces[a.pieces.len() - 1].to, b.pieces[0].from);
        let (p, q) = (a.path[a.path.len() - 1], b.path[0]);
        let gap = to - from;
        if !a.sure && !b.sure || (a.yellow, a.temporary) != (b.yellow, b.temporary) || !(0.0..HIDDEN).contains(&gap) || q[0] <= p[0] { return false; }
        // A dash ends in view. What disappears again may be as long as it likes.
        let (l, r) = (a.pieces[a.pieces.len() - 1], b.pieces[0]);
        let dark = a.dark.min(b.dark);
        let ends = [solid(a.pieces.iter().rev()), solid(b.pieces.iter())];
        let gone = [self.bare(l.from - 1.5, l.from, dark, &|s| a.left(s)), self.bare(r.to, r.to + 1.5, dark, &|s| b.left(s))].map(|m| m < 0.5);
        let solid = |i: usize| ends[i] >= 4.5 || ends[i] >= 1.5 && gone[i];
        if (p[1] - q[1]).abs() > 0.2 + 0.006 * gap || ends[0].max(ends[1]) < 4.5 || !solid(0) || !solid(1) { return false; }
        let slope = |path: &mut dyn Iterator<Item = &[f64; 2]>| fit(&path.take(6).map(|p| (p[0], p[1])).collect::<Vec<_>>()).0;
        if (slope(&mut a.path.iter().rev()) - slope(&mut b.path.iter())).abs() > 0.04 { return false; }
        // Bare road in view speaks against it.
        let left = |s: f64| p[1] + (q[1] - p[1]) * (s - p[0]) / (q[0] - p[0]);
        let mut open = 0.;
        (0..(gap / ROW) as usize).map(|k| from + (k as f64 + 0.5) * ROW).all(|s| {
            open = if !ignore(s) && self.bare(s - ROW / 2., s + ROW / 2., dark, &left) > 0. { open + ROW } else { 0. };
            open < 1.5
        })
    }

    /// Whether a yellow line is orange. Yellow has much less blue than the
    /// asphalt beside it but nearly as much green as red.
    fn orange(&self, points: &[[f64; 3]]) -> bool {
        // Relative to blue.
        let rgb = |r: usize, c: usize| {
            let red = self.warm.at(r, c).exp();
            let rgb = [red, self.green.at(r, c).exp() * (red + 1.) / 2., 1.];
            rgb.map(|v| f64::from(v / rgb.iter().sum::<f32>() * self.light.at(r, c)))
        };
        let gains: Vec<[f64; 3]> = points.iter().filter_map(|p| self.cell(p[0], p[1])).map(|(r, c)| {
            let (v, a, b) = (rgb(r, c), rgb(r, c - FLANK), rgb(r, c + FLANK));
            [0, 1, 2].map(|k| 2. * v[k] / (a[k] + b[k]).max(1.))
        }).collect();
        let median = |of: &dyn Fn(&[f64; 3]) -> f64| median(&mut gains.iter().map(of).collect::<Vec<_>>());
        // Yellow has up to 0.5 of it in photos, orange 0.7 to 1.5.
        median(&|g| g[0] - g[1]) > 0.6 * median(&|g| g[1] - g[2])
    }

    /// The sun shines through between two shadows. That is warmer than the
    /// shade, or more light than so little paint can throw back. A sum
    /// across the line, as blur doesn't change it.
    fn sunbeam(&self, points: &[[f64; 3]]) -> bool {
        let (mut warmer, mut excess) = (vec![], vec![]);
        for (r, c) in points.iter().filter_map(|p| self.cell(p[0], p[1])) {
            if self.beside((r, c)) > 0.62 * self.lit[r] { continue; }
            warmer.push(f64::from(self.warm.at(r, c) - (self.warm.at(r, c - FLANK) + self.warm.at(r, c + FLANK)) / 2.));
            let wings = (self.light.at(r, c - FLANK) + self.light.at(r, c + FLANK)) / 2.;
            excess.push(self.light.row(r)[c - FLANK..=c + FLANK].iter().map(|v| f64::from(v / wings - 1.)).sum::<f64>() * STEP);
        }
        warmer.len() * 2 > points.len() && (median(&mut warmer) > 0.1 || median(&mut excess) > PAINT)
    }

    /// `ignore` names places that carry other paint, by station. `other` tells
    /// of what is no line, by station and offset, and whether it is yellow.
    pub fn lines(&self, expected: &dyn Fn(f64, f64, bool) -> bool, ignore: &dyn Fn(f64) -> bool, other: &dyn Fn(f64, f64, bool) -> bool) -> Vec<Line> {
        let mut found: Vec<(f64, Line)> = vec![];
        for (yellow, score) in [(true, &self.yellow), (false, &self.white)] {
            for chain in chains(self.marks(score, ignore)) {
                let others = chain.iter().flat_map(|m| &m.points).filter(|p| other(p[0], p[1], yellow)).count();
                if others * 2 > chain.iter().map(|m| m.points.len()).sum() { continue; }
                found.extend(self.judge(&chain, yellow, expected));
            }
        }
        // Worn yellow is also a bit white, and white beside yellow a bit
        // yellow. The stronger one is right.
        found.sort_by(|a, b| b.1.sure.cmp(&a.1.sure).then(b.0.total_cmp(&a.0)));
        let mut out: Vec<Line> = vec![];
        for (_, line) in found {
            let covered = line.path.iter().filter(|p| out.iter().any(|o| o.covers(p[0]) && (o.left(p[0]) - p[1]).abs() < 0.18)).count();
            if covered * 2 < line.path.len() { out.push(line); }
        }
        out.sort_by(|a, b| a.path[0][0].total_cmp(&b.path[0][0]).then(a.path[0][1].total_cmp(&b.path[0][1])));
        self.bridge(&mut out, ignore);
        out.retain(|l| l.sure);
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
        out = out.iter().flat_map(Mark::sharpen).collect();
        out.retain(|m| m.length() > 0.7 && m.points.len() as f64 * ROW > 0.75 * m.length());
        out.retain(|m| m.length() < 2. || m.slope().0.abs() < 0.24);
        out.sort_by(|a, b| a.from().total_cmp(&b.from()));
        out
    }

    /// Whether a chain is a line, and its paint. The number ranks it among
    /// others at the same place.
    fn judge(&self, chain: &[Mark], yellow: bool, expected: &dyn Fn(f64, f64, bool) -> bool) -> Option<(f64, Line)> {
        let points: Vec<[f64; 3]> = chain.iter().flat_map(|m| &m.points).copied().collect();
        let path = smooth_path(&points);
        let left = |s: f64| crate::lines::between(&path, s).unwrap_or_default();
        if !yellow && self.sunbeam(&points) { return None; }
        // Where asphalt as dark as this showed paint, none is missed.
        let mut beside: Vec<f64> = points.iter().filter_map(|p| Some(f64::from(self.beside(self.cell(p[0], p[1])?)))).collect();
        beside.sort_by(f64::total_cmp);
        let dark = *beside.get(beside.len() / 10)? as f32 * 0.85;
        let bare = |from: f64, to: f64| self.bare(from, to, dark, &left);
        // Specks between a line's parts have been smoothed over.
        let mut spans: Vec<[f64; 2]> = vec![];
        for m in chain {
            match spans.last_mut() {
                Some(last) if m.from() - ROW / 2. - last[1] < 0.35 => last[1] = last[1].max(m.to() + ROW / 2.),
                _ => spans.push([m.from() - ROW / 2., m.to() + ROW / 2.]),
            }
        }
        // A bridge or a short way can show just two motorway dashes. They
        // are farther apart than town arrows. Flecks between them should
        // neither invalidate the entire row nor turn into short dashes.
        let motorway = self.gauge.is_some_and(|[on, gap]| {
            let mut dashes = spans.iter().filter(|s| (s[1] - s[0] - on).abs() < 0.6);
            let Some(mut prev) = dashes.next() else { return false };
            !yellow && on >= 4.5 && dashes.any(|next| {
                let fits = (next[0] - prev[0] - on - gap).abs() < 0.7 && bare(prev[1], next[0]) > 0.6 * gap;
                prev = next;
                fits
            })
        });
        if motorway { spans.retain(|s| s[1] - s[0] > 2.5); }
        let joints = self.joints(&spans, dark, yellow, &left);
        let mut whole: Vec<&[[f64; 2]]> = vec![];
        let mut start = 0;
        for i in 0..spans.len() {
            if joints.get(i) != Some(&true) { whole.push(&spans[start..=i]); start = i + 1; }
        }
        let sum = |s: &[[f64; 2]]| s.iter().map(|s| s[1] - s[0]).sum::<f64>();
        let long = |s: &&[[f64; 2]]| sum(s) >= LONG && sum(s) > 0.4 * (s[s.len() - 1][1] - s[0][0]);
        let strength = points.iter().map(|p| p[2].min(1.)).sum::<f64>() / points.len() as f64;
        let mut pieces: Vec<Piece> = vec![];
        let mut sure = motorway && strength > 0.8;
        for group in whole.chunk_by(|a, b| long(a) == long(b)) {
            if long(&group[0]) {
                sure |= group.iter().map(|s| sum(s)).sum::<f64>() >= 9. || strength > 0.8;
                for run in group {
                    pieces.extend(run.iter().map(|s| Piece { from: s[0], to: s[1], seen: true }));
                    pieces.extend(run.windows(2).map(|w| Piece { from: w[0][1], to: w[1][0], seen: false }));
                }
                continue;
            }
            let group: Vec<[f64; 2]> = group.iter().flat_map(|s| s.iter()).copied().collect();
            let dashes = rhythm(&group).and_then(|[on, period, phase]| {
                let index = |s: &[f64; 2]| (((s[0] + s[1]) / 2. - phase) / period).round() as i64;
                let (group, rest): (Vec<_>, Vec<_>) = group.iter().partition(|s| off((s[0] + s[1]) / 2., [on, period, phase]) < 0.5);
                let (a, b) = (index(group.first()?), index(group.last()?));
                let (mut seen, mut missing, mut blind) = (0, 0, 0);
                let mut dashes: Vec<Piece> = rest.iter().filter(|s| s[1] - s[0] > 0.9).map(|s| Piece { from: s[0], to: s[1], seen: true }).collect();
                for k in a..=b {
                    let hit = group.iter().find(|&s| index(s) == k);
                    let middle = hit.map_or(phase + k as f64 * period, |s| (s[0] + s[1]) / 2.);
                    let (from, to, hit) = (middle - on / 2., middle + on / 2., hit.is_some());
                    if hit || bare(from, to) < 0.5 * on { dashes.push(Piece { from, to, seen: hit }); } else { missing += 1; }
                    seen += i32::from(hit);
                    blind += i32::from(hit && bare(to, middle + period - on / 2.) < 0.5 * (period - on));
                }
                // Light through leaves has a rhythm too, but no road between.
                let least = if on < 1.7 { 5 } else { 3 };
                (seen >= least && missing * 3 <= seen && blind * 2 <= seen && i64::from(seen) * 2 > b - a).then_some(dashes)
            });
            sure |= dashes.is_some();
            // Two of a kind are a line, two arrows stand farther apart.
            sure |= strength > 0.8 && group.windows(2).any(|w| {
                let [a, b] = [w[0], w[1]].map(|s| s[1] - s[0]);
                a.min(b) > 1.7 && (a - b).abs() < 0.5 && w[1][0] - w[0][1] < 6.6 && bare(w[0][1], w[1][0]) > 0.6 * (w[1][0] - w[0][1])
            });
            pieces.extend(dashes.unwrap_or_else(|| group.iter().filter(|s| s[1] - s[0] > 0.65).map(|s| Piece { from: s[0], to: s[1], seen: true }).collect()));
        }
        if !sure {
            // Clear, but short.
            if strength < 0.8 { return None; }
            pieces = whole.iter().filter(|w| sum(w) >= 4.5).flat_map(|w| {
                let seen = w.iter().map(|s| Piece { from: s[0], to: s[1], seen: true });
                seen.chain(w.windows(2).map(|w| Piece { from: w[0][1], to: w[1][0], seen: false }))
            }).collect();
            if pieces.is_empty() { return None; }
        }
        pieces.sort_by(|a, b| a.from.total_cmp(&b.from));
        // Beside a kerb the asphalt ends on one side.
        let mut sides: Vec<f64> = points.iter().filter_map(|p| {
            let r = self.row(p[0])?;
            let [a, b] = [-0.55, 0.55].map(|by| f64::from(self.flank(r, p[1], by)));
            Some((a / b.max(1.)).ln())
        }).collect();
        // A resurfaced lane can leave a shade change along its divider.
        // Require sustained paint where the lane layout supports it. Yellow
        // uses a colour score, often weaker than white on faded bus lanes.
        let contrast = median(&mut sides).abs();
        // Barriers throw a narrow shadow beside a glint. A stripe can run
        // through shade too, but then the entire profile gets darker.
        // On a motorway the real stripe can have a rail immediately
        // outside it. Search farther on the traffic side.
        let edge = !yellow && points[points.len() / 2][1].abs() > 2.5;
        if edge {
            let shadow = points.iter().filter(|p| self.cell(p[0], p[1]).is_some_and(|(r, c)| {
                let threshold = (0.7 * self.lit[r]).min(0.5 * self.light.at(r, c));
                let outside = if self.gauge.is_some() { 2 } else { FLANK };
                let (a, b) = if p[1] > 0. { (8, outside) } else { (outside, 8) };
                self.light.row(r)[c.saturating_sub(a)..=(c + b).min(self.light.cols - 1)].iter().any(|&v| v < threshold)
            })).count();
            if shadow * 2 > points.len() { return None; }
        }
        // Require sustained contrast against the traffic side.
        if self.gauge.is_some() && edge {
            let bright = points.iter().filter(|p| self.cell(p[0], p[1]).is_some_and(|(r, c)| {
                let inside = if p[1] > 0. { c - FLANK } else { c + FLANK };
                self.light.at(r, c) > 1.4 * self.light.at(r, inside)
            })).count();
            if bright * 2 < points.len() { return None; }
        } else if contrast > 0.11 {
            let (minimum, metres) = if yellow { (0.45, 12.) } else { (0.9, 15.) };
            if contrast > 0.18 || !sure || strength < minimum { return None; }
            let supported = points.iter().filter(|p| expected(p[0], p[1], yellow)).count();
            if supported as f64 * ROW < metres { return None; }
        }
        Some((strength * points.len() as f64 * if yellow { 1.3 } else { 1. }, Line { yellow, temporary: yellow && self.orange(&points), pieces, path, confidence: 0.4 + 0.6 * strength, sure, dark }))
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

/// The metres seen of the solid line that comes first.
pub(crate) fn solid<'a>(pieces: impl Iterator<Item = &'a Piece>) -> f64 {
    let mut last: Option<&Piece> = None;
    pieces.take_while(|p| {
        let touches = last.is_none_or(|l| (p.from - l.to).abs().min((l.from - p.to).abs()) < 0.1);
        last = Some(p);
        touches
    }).filter(|p| p.seen).map(|p| p.to - p.from).sum()
}

/// The brightest that a fair share of the even surface has, by stretches of
/// 10 m with their neighbours. Most of a street may be in the shade.
fn lit(light: &Grid) -> Vec<f32> {
    const BINS: usize = 60;
    let block = (10. / ROW) as usize;
    let blocks: Vec<f32> = (0..light.rows.div_ceil(block)).map(|k| {
        let rows = (k * block).saturating_sub(2 * block)..((k + 3) * block).min(light.rows);
        // Ten to a factor of e.
        let mut bins = [0usize; BINS];
        for r in rows.step_by(3) {
            for w in light.row(r).windows(7).step_by(3) {
                if w[3] > 1. && (w[0] - w[3]).abs().max((w[6] - w[3]).abs()) < 3. + 0.07 * w[3] { bins[(w[3].ln() * 10.) as usize] += 1; }
            }
        }
        let all: usize = bins.iter().sum();
        let near = |i: usize| bins[i - 1] + bins[i] + bins[i + 1];
        let top = (1..BINS - 1).rev().find(|&i| near(i) * 25 > all && near(i) >= near(i - 1));
        // Beyond 200 it is no asphalt but tents or roofs, up to twice as bright.
        let top = top.map(|t| if t < 53 { t } else { (t.saturating_sub(8).max(1)..t.saturating_sub(3)).rev().find(|&i| near(i) > 2 * near(t) && near(i) >= near(i - 1)).unwrap_or(t) });
        top.filter(|_| all > 0).map_or(1., |i| ((i as f32 + 0.5) / 10.).exp())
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
    /// Without the faint ends and gaps that blur adds.
    fn sharpen(&self) -> Vec<Self> {
        let half = median(&mut self.points.iter().map(|p| p[2]).collect::<Vec<_>>()) / 2.;
        self.points.split(|p| p[2] < half).filter(|p| !p.is_empty()).map(|p| Self { points: p.to_vec() }).collect()
    }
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
            let ahead = |(slope, zero): (f64, f64)| (slope * m.from() + zero - start).abs();
            let level = (0., tail.iter().map(|t| t.1).sum::<f64>() / tail.len() as f64);
            // A dash points where the next one is, though not precisely.
            let off = if known > 5. { ahead(fit(&tail)) } else if known > 1.5 { ahead(fit(&tail)).min(ahead(level)) } else { ahead(level) };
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
    // No country leaves gaps beyond 3.4 times the paint.
    (0..).map(|i| (4.4 * on).min(19.) - 0.05 * f64::from(i)).take_while(|p| *p > on + 0.45).find_map(|period| {
        let phase = |v: &[f64]| {
            let (sin, cos) = v.iter().map(|m| (m / period * std::f64::consts::TAU).sin_cos()).fold((0., 0.), |s, v| (s.0 + v.0, s.1 + v.1));
            f64::atan2(sin, cos) / std::f64::consts::TAU * period
        };
        let fits = |phase: f64| middles.iter().copied().filter(|m| off(*m, [on, period, phase]) < 0.12 + 0.06 * period.min(5.)).collect::<Vec<_>>();
        // Again without the few that aren't part of it.
        let phase = phase(&fits(phase(&middles)));
        let n = fits(phase).len();
        (n * 10 >= middles.len() * 8 || n > 3 && n * 10 >= middles.len() * 6).then_some([on, period, phase])
    })
}

/// Metres from the middle of the nearest dash.
fn off(middle: f64, [_, period, phase]: [f64; 3]) -> f64 {
    let d = (middle - phase) / period;
    (d - d.round()).abs() * period
}

/// Dashes are laid to a gauge: 2.8 m read off a photo means 3.
fn regular(on: f64) -> f64 {
    [1., 1.5, 2., 3., 4., 4.5, 6.].into_iter().min_by(|a: &f64, b| (a - on).abs().total_cmp(&(b - on).abs())).filter(|g| (g - on).abs() < 0.4).unwrap_or(on)
}
