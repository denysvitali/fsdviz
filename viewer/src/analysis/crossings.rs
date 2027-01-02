//! Inferred crossings from channel 255, the crosswalk mask. Sparse blobs span the mouths of junctions: fit
//! a rectangle around each elongated island, whose long axis runs across the
//! street. Stripe spacing and colour are illustrative, not part of the mask.
use super::lane_fit::Curve;
use super::markings::Line;
use super::pose::{relative, PoseSample, Relative};
use super::terrain::{js_round, unpack_channel, Key, ScanChannel, Timeline, COL, COUNT, HEIGHT, ROW, SCALE, WIDTH};
use crate::log::Log;

/// Half a stripe's width along the crossing, metres.
pub const HALF_STRIPE: f64 = 0.24;

/// One zebra bar: centre `(x, z)` in the scan's car frame, the crossing's
/// axis `(c, s)` (bars are `2·HALF_STRIPE` wide along it) and `span` metres
/// long across it. Corners: `(x + c·u − s·v, z + s·u + c·v)` for
/// u = ±HALF_STRIPE, v = ±span/2.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stripe {
    pub x: f64,
    pub z: f64,
    pub c: f64,
    pub s: f64,
    pub span: f64,
}

impl Stripe {
    pub fn placed(self, to: Relative) -> Self {
        Self {
            x: self.x * to.c + self.z * to.s + to.dx,
            z: self.z * to.c - self.x * to.s + to.dz,
            c: self.c * to.c + self.s * to.s,
            s: self.s * to.c - self.c * to.s,
            span: self.span,
        }
    }

    /// Whether paint from `a` to `b` belongs to this crossing. Lanes stop at
    /// it, and a stop line keeps at least a metre away: a line traced along
    /// the ends of the bars is their edge.
    pub fn absorbs(&self, a: [f64; 2], b: [f64; 2]) -> bool {
        let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
        let across = (dx * self.c + dz * self.s).abs() > 0.8 * dx.hypot(dz);
        let reach = self.span / 2. + if across { 0.8 } else { 0. };
        let (x, z) = ((a[0] + b[0]) / 2. - self.x, (a[1] + b[1]) / 2. - self.z);
        (x * self.c + z * self.s).abs() < if across { 1.6 } else { 0.8 } && (z * self.c - x * self.s).abs() < reach
    }

    /// Whether another crossing's bar lies on this one's ground.
    pub fn covers(&self, other: &Stripe) -> bool {
        let (x, z) = (other.x - self.x, other.z - self.z);
        (x * self.c + z * self.s).abs() < 1.2 && (z * self.c - x * self.s).abs() < self.span / 2. + 1.5
    }

    /// The two ends of its middle line.
    pub fn ends(&self) -> [[f64; 2]; 2] {
        [-0.5, 0.5].map(|k| k * self.span).map(|v| [self.x - self.s * v, self.z + self.c * v])
    }

    /// A mapped width can extend onto a pavement or across a refuge.
    /// Require a confident return at two places along the same edge of
    /// the bar so one noisy cell cannot break up a row.
    fn off_road(&self, area: &[u8]) -> bool {
        let off = |[x, z]: [f64; 2]| {
            let (u, v) = (js_round(COL + x * SCALE), js_round(ROW + z * SCALE));
            (0. ..WIDTH as f64).contains(&u) && (0. ..HEIGHT as f64).contains(&v)
                && area.get(v as usize * WIDTH + u as usize).is_some_and(|&n| n >= super::surface::CERTAIN)
        };
        let [a, b, c, d] = self.corners();
        [[a, b], [c, d]].into_iter().any(|[p, q]| {
            let middle = [(p[0] + q[0]) * 0.5, (p[1] + q[1]) * 0.5];
            [p, middle, q].into_iter().filter(|&v| off(v)).count() >= 2
        })
    }

    /// The four corners (u−v−, u−v+, u+v−, u+v+; triangles 0-1-2, 2-1-3).
    pub fn corners(&self) -> [[f64; 2]; 4] {
        let at = |u: f64, v: f64| [self.x + self.c * u - self.s * v, self.z + self.s * u + self.c * v];
        let (h, w) = (HALF_STRIPE, self.span / 2.0);
        [at(-h, -w), at(-h, w), at(h, -w), at(h, w)]
    }
}

/// A mapped zebra: its middle, and the direction and half width of its road.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Zebra {
    pub at: [f64; 2],
    pub along: [f64; 2],
    pub half: f64,
}

/// Whether somebody drove along a crossing instead of over it.
fn driven(bars: &[Stripe], path: &[[f64; 2]]) -> bool {
    let Some(&Stripe { c, s, span, .. }) = bars.first() else { return false };
    let ([x, z], half) = (mid(bars), 0.5 * bars.len() as f64);
    let inside = path.iter().map(|p| [(p[0] - x) * c + (p[1] - z) * s, (p[1] - z) * c - (p[0] - x) * s])
        .filter(|p| p[0].abs() < half && p[1].abs() < 0.5 * span);
    inside.clone().zip(inside.skip(1)).any(|(p, q)| (q[0] - p[0]).abs() > (q[1] - p[1]).abs())
}

/// The mask of a narrow road's crossing can be longer along the road than
/// across it. Its bars run the way the road was driven.
pub fn upright(bars: Vec<Stripe>, path: &[[f64; 2]]) -> Vec<Stripe> {
    if !driven(&bars, path) { return bars; }
    let (Stripe { c, s, span, .. }, [x, z]) = (bars[0], mid(&bars));
    let count = span.round().max(2.);
    (0..count as i32).map(|k| {
        let u = f64::from(k) - (count - 1.) / 2.;
        Stripe { x: x - s * u, z: z + c * u, c: -s, s: c, span: (bars.len() as f64).min(4.) }
    }).collect()
}

/// Crossings between two short straight lines side by side: APE traces both
/// ends of the bars. That places them far better than `mask`, which only
/// has to fill the space between, and tells where a refuge interrupts them.
/// `path` are points driven: nobody drives along a crossing, so two lines
/// on either side of it bound a lane.
pub fn framed(curves: &[Curve], mask: &[u8], path: &[[f64; 2]]) -> Vec<Vec<Stripe>> {
    let edges: Vec<([f64; 2], [f64; 2], f64)> = curves.iter().filter_map(|c| {
        let shown: Vec<_> = c.iter().filter(|n| n.alpha > 0.4).map(|n| n.p).collect();
        let (a, b) = (*shown.first()?, *shown.last()?);
        let length = (b[0] - a[0]).hypot(b[1] - a[1]);
        let straight = length > 0.97 * shown.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).sum::<f64>();
        ((2.5..24.).contains(&length) && straight).then_some((a, [(b[0] - a[0]) / length, (b[1] - a[1]) / length], length))
    }).collect();
    let marked = |p: [f64; 2]| {
        let (u, v) = (js_round(COL + p[0] * SCALE), js_round(ROW + p[1] * SCALE));
        (0.0..WIDTH as f64).contains(&u) && (0.0..HEIGHT as f64).contains(&v)
            && mask.get(v as usize * WIDTH + u as usize).is_some_and(|&m| m >= 34)
    };
    let mut out: Vec<(f64, Vec<Stripe>)> = vec![];
    for (i, &(a, [c, s], length)) in edges.iter().enumerate() {
        for &(b, other, reach) in &edges[i + 1..] {
            if (c * other[0] + s * other[1]).abs() < 0.985 { continue; }
            // The second line along and beside the first.
            let ends = [b, [b[0] + other[0] * reach, b[1] + other[1] * reach]].map(|p| {
                let d = [p[0] - a[0], p[1] - a[1]];
                [d[0] * c + d[1] * s, d[1] * c - d[0] * s]
            });
            let (from, to) = (ends[0][0].min(ends[1][0]), ends[0][0].max(ends[1][0]));
            let gap = (ends[0][1] + ends[1][1]) / 2.;
            let shared = to.min(length) - from.max(0.);
            if !(2.2..5.5).contains(&gap.abs()) || shared < 2.5 || shared < 0.5 * length.min(reach) { continue; }
            let (from, to) = (from.min(0.), to.max(length));
            let count = (to - from) as i32;
            let first = (from + to - f64::from(count) + 1.) / 2.;
            let at = |u: f64, v: f64| [a[0] + c * u - s * v, a[1] + s * u + c * v];
            let on = |k: i32| [0.3, 0.5, 0.7].iter().filter(|&&v| marked(at(first + f64::from(k), gap * v))).count();
            let sure = (0..count).map(on).sum::<usize>() as f64 / (3. * f64::from(count));
            if sure < 0.6 { continue; }
            // Either line can stop short of the kerb.
            let more = |step: i32, from: i32| (0..12).take_while(|i| on(from + step * i) > 1).count() as i32;
            let bars = (-more(-1, -1)..count + more(1, count)).filter(|&k| on(k) > 0).map(|k| {
                let [x, z] = at(first + f64::from(k), gap / 2.);
                Stripe { x, z, c, s, span: gap.abs() }
            }).collect::<Vec<_>>();
            if !driven(&bars, path) { out.push((sure * shared, bars)); }
        }
    }
    // A third line, such as a stop line, can pair up as well.
    out.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut kept: Vec<Vec<Stripe>> = vec![];
    for (_, bars) in out {
        if !bars.iter().any(|b| kept.iter().flatten().any(|k| k.covers(b))) { kept.push(bars); }
    }
    kept
}

/// Class 14 points trace the ends of zebra bars. Require observations
/// spread along both edges of the mask before trusting a narrow crossing.
pub(crate) fn edged(log: &Log, packet: Option<u32>, bars: &[Stripe]) -> bool {
    edge_support(log, packet, bars, false)
}

fn edge_support(log: &Log, packet: Option<u32>, bars: &[Stripe], inset: bool) -> bool {
    let Some(i) = packet else { return false };
    if bars.len() < 4 { return false; }
    let [x, z] = mid(bars);
    let Stripe { c, s, span, .. } = bars[0];
    if !(2.2..=5.5).contains(&span) { return false; }
    // The strong core of a merged mask can end one cell inside the
    // measured edge. Accept that gap only with a longer, denser trace
    // at both ends. The fitted bars themselves stay inside the core.
    let (outside, points, spread) = if inset { (0.6 + 1. / SCALE, 4, 2.25) } else { (0.6, 2, 1.5) };
    let mut edges = [(f64::INFINITY, f64::NEG_INFINITY, 0); 2];
    for g in log.points.packets.items(i as usize).iter().filter(|g| g.kind == 14) {
        for p in log.points.points(g) {
            let (dx, dz) = (-f64::from(p.y) * 0.01 - x, -f64::from(p.x) * 0.01 - z);
            let (u, v) = (dx * c + dz * s, dz * c - dx * s);
            if u.abs() > bars.len() as f64 / 2. + 0.5 || !(-0.6..=outside).contains(&(v.abs() - span / 2.)) { continue; }
            let (lo, hi, count) = &mut edges[usize::from(v > 0.)];
            *lo = lo.min(u);
            *hi = hi.max(u);
            *count += 1;
        }
    }
    edges.into_iter().all(|(lo, hi, count)| count >= points && hi - lo >= spread)
}

fn supported(row: &[Stripe], mask: &[u8], to: Relative, fragmented: bool) -> usize {
    row.iter().filter(|p| {
        if p.span < 2.2 { return false; }
        let q = p.placed(to);
        let (u, v) = (js_round(COL + q.x * SCALE), js_round(ROW + q.z * SCALE));
        if !(0. ..WIDTH as f64).contains(&u) || !(0. ..HEIGHT as f64).contains(&v) { return false; }
        let (x, y) = (u as usize, v as usize);
        let hit = |x: usize, y: usize| mask.get(y * WIDTH + x).is_some_and(|&n| n >= 64);
        // The centre texel can be a hole in a fragmented witness. One
        // cell is less than half the spacing between adjacent bars.
        hit(x, y) || fragmented && (y.saturating_sub(1)..=(y + 1).min(HEIGHT - 1))
            .any(|v| (x.saturating_sub(1)..=(x + 1).min(WIDTH - 1)).any(|u| hit(u, v)))
    }).count()
}

/// Rows over the side streets ahead: along our way and past our lane.
/// Their edges go unreported, and the mask also marks plain pavements that
/// continue over a driveway, mostly fainter. So it has to be all but certain.
fn beside(stripes: &[Stripe], mask: &[u8]) -> Vec<Stripe> {
    let sure = |row: &[Stripe]| {
        let sum: f64 = row.iter().flat_map(|p| [-0.3, 0., 0.3].map(|v| [p.x - p.s * v * p.span, p.z + p.c * v * p.span])).map(|[x, z]| {
            let (u, v) = (js_round(COL + x * SCALE), js_round(ROW + z * SCALE));
            if !(0. ..WIDTH as f64).contains(&u) || !(0. ..HEIGHT as f64).contains(&v) { return 0.; }
            mask.get(v as usize * WIDTH + u as usize).map_or(0., |&n| f64::from(n))
        }).sum();
        sum >= CERTAIN * 3. * row.len() as f64
    };
    stripes.chunk_by(same_row).filter(|row| {
        row.len() >= 5 && row[0].s.abs() >= 0.8 && row.iter().all(|p| p.x.abs() >= 1.8)
            && (0. ..=45.).contains(&-mid(row)[1]) && sure(row)
    }).flatten().copied().collect()
}

/// In the live pane, only show a crossing ahead that also occupies the
/// same part of a second scan. Keep or reject a row of bars together.
fn confirmed(stripes: &[Stripe], other: &[u8], to: Relative, dt: f64, fragmented: bool, edges: impl Fn(&[Stripe]) -> bool) -> Vec<Stripe> {
    // The witness can come before or after this scan. The signed
    // interval gives the same turning direction in either case.
    let yaw_rate = if dt.abs() >= 0.05 { to.s / dt } else { 0. };
    let mut out = vec![];
    for row in stripes.chunk_by(same_row) {
        // A transverse row spanning the approach lane. Ignore short blobs,
        // side streets and diagonal hatching during a parking manoeuvre.
        // A long crossing on the exit of a turn is still oblique.
        // Allow up to 45° only when turning towards its normal.
        let turning = row[0].c >= row[0].s.abs() && row[0].s * yaw_rate < -0.1;
        if (row.len() < 5 && !edges(row)) || (!turning && row[0].c.abs() < 0.8)
            || !row.iter().any(|p| p.x.abs() < 1.8 && (0. ..=45.).contains(&-p.z)) {
            continue;
        }
        let n = supported(row, other, to, fragmented);
        if (row[0].c.abs() >= 0.8 && n * 5 >= row.len() * 4) || (turning && n >= 8 && n * 10 >= row.len() * 7) {
            out.extend_from_slice(row);
        }
    }
    out
}

pub(super) fn same_row(a: &Stripe, b: &Stripe) -> bool {
    a.c == b.c && a.s == b.s && (a.x - b.x).abs() < 4. && (a.z - b.z).abs() < 4.
}

/// A confirmed row stays in the pose frame of its first report. Reports from
/// afar are metres off and count too many bars, so all of them vote, near
/// ones more, and the bars move only when the outcome really changes.
struct Row {
    pose: PoseSample,
    seen: f64,
    bars: Vec<Stripe>,
    votes: Vec<(Vec<Stripe>, f64)>,
    /// Scans in a row that show nothing at any bar.
    blank: u8,
    /// The longest report whose every bar the latest mask still covers.
    whole: Option<Vec<Stripe>>,
    /// The latest mask says nothing against the width shown.
    fits: bool,
}

pub(super) fn mid(bars: &[Stripe]) -> [f64; 2] {
    let (a, b) = (&bars[0], &bars[bars.len() - 1]);
    [(a.x + b.x) / 2., (a.z + b.z) / 2.]
}

impl Row {
    const VOTES: usize = 24;
    /// Shifts below this are noise, metres.
    const STILL: f64 = 0.4;
    /// A report this many bars short of another misses a part of the crossing.
    const PART: usize = 3;

    /// Whether to retain the row. At a red light the mask can still cover
    /// the crossing long after its edges stop fitting a rectangle. Renew
    /// the row in place without moving any bars or changing a vote.
    fn refresh(&mut self, pose: PoseSample, mask: &[u8]) -> bool {
        let age = pose.time - self.seen;
        let to = relative(Some(&self.pose), Some(&pose));
        // A fresh blank mask can retract a row while still in front. Once
        // under the nose of the car the mask no longer tells us.
        let ahead = self.bars[self.bars.len() / 2].placed(to).z <= -6.;
        let covered = supported(&self.bars, mask, to, true);
        let blank = ahead && covered == 0;
        self.fits = !ahead || covered == self.bars.len();
        // Traffic blanks a real crossing for a scan or two. Bare road stays
        // blank, however many scans had taken it for one.
        self.blank = if blank { self.blank + 1 } else { 0 };
        if self.blank >= 3 { return false; }
        self.whole = self.votes.iter().map(|v| &v.0).filter(|b| supported(b, mask, to, true) == b.len()).max_by_key(|b| b.len()).cloned();
        // A single fit can mistake transverse dashes for a crossing.
        if self.votes.len() < 2 { return age < 1. || !blank; }
        if (0. ..=2.).contains(&age) && supported(&self.bars, mask, to, false) * 5 >= self.bars.len() * 4 {
            self.seen = pose.time;
        }
        true
    }

    /// `bars` in this row's frame, reported from `distance` metres.
    fn vote(&mut self, bars: Vec<Stripe>, distance: f64) {
        // At a refuge the mask of one crossing breaks in some scans and not
        // in others. Our side alone is no vote for a shorter crossing.
        let bars = self.whole.take().filter(|w| w.len() >= bars.len() + Self::PART).unwrap_or(bars);
        if self.votes.len() == Self::VOTES { self.votes.remove(0); }
        self.votes.push((bars, 1. / (1. + (distance / 10.).powi(2))));
        let median = |value: &dyn Fn(&[Stripe]) -> f64| {
            let mut all: Vec<_> = self.votes.iter().map(|(b, w)| (value(b), *w)).collect();
            all.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
            let mut left = all.iter().map(|v| v.1).sum::<f64>() / 2.;
            all.iter().find(|v| { left -= v.1; left <= 0. }).map_or(all[0].0, |v| v.0)
        };
        let count = median(&|b| b.len() as f64) as usize;
        let [x, z] = [median(&|b| mid(b)[0]), median(&|b| mid(b)[1])];
        let old = mid(&self.bars);
        // Votes near a tie would have its end come and go.
        if count < self.bars.len() && self.fits { return; }
        if count == self.bars.len() && (x - old[0]).hypot(z - old[1]) < Self::STILL { return; }
        // The latest report with this many bars keeps its angle and refuge.
        let Some((bars, _)) = self.votes.iter().rev().find(|(b, _)| b.len() == count) else { return };
        let [dx, dz] = { let m = mid(bars); [x - m[0], z - m[1]] };
        self.bars = bars.iter().map(|b| Stripe { x: b.x + dx, z: b.z + dz, ..*b }).collect();
    }
}

struct Bar {
    u: f64,
    v: f64,
    lo: f64,
    hi: f64,
    index: i32,
}

/// Pixel sums for an island of the mask or its high-confidence core.
#[derive(Default)]
struct Moments {
    n: f64,
    x: f64,
    z: f64,
    xx: f64,
    xz: f64,
    zz: f64,
}

impl Moments {
    fn add(&mut self, u: usize, v: usize) {
        let (x, z) = (u as f64, v as f64);
        self.n += 1.;
        self.x += x;
        self.z += z;
        self.xx += x * x;
        self.xz += x * z;
        self.zz += z * z;
    }

    fn join(&mut self, other: Self) {
        self.n += other.n;
        self.x += other.x;
        self.z += other.z;
        self.xx += other.xx;
        self.xz += other.xz;
        self.zz += other.zz;
    }

    fn distance(&self, other: &Self) -> f64 {
        (self.x / self.n - other.x / other.n).hypot(self.z / self.n - other.z / other.n)
    }

    /// Major axis in the scan plane, then the two dimensions in metres.
    fn rectangle(&self) -> (f64, f64, f64, f64) {
        let Self { n: nf, x, z, xx, xz, zz } = *self;
        let angle = (2.0 * (xz - (x * z) / nf)).atan2(xx - zz - (x * x - z * z) / nf) / 2.0;
        let (c, s) = (angle.cos(), angle.sin());
        let along = (xx - (x * x) / nf) * c * c + (zz - (z * z) / nf) * s * s + 2.0 * (xz - (x * z) / nf) * c * s;
        let across = xx + zz - (x * x + z * z) / nf - along;
        (c, s, ((12.0 * along) / nf).sqrt() / SCALE, ((12.0 * across) / nf).sqrt() / SCALE)
    }
}

/// Flood-fill marks of cells to look at again. An unrelated strong island
/// cannot become a new crossing on a later pass.
const JOINED: u8 = 2;
const ACROSS: u8 = 3;
const STRONG: u8 = 160;
/// Mean of a stretch of the mask that needs no other evidence.
const CERTAIN: f64 = 210.;

enum MaskPass {
    Averaged,
    Single { traced: bool },
    /// The strong cores of islands the single pass rejected.
    Split,
    /// Their stretches straight across the car's way.
    Across,
}

/// Reusable flood-fill buffers (two raster-sized arrays, kept between scans).
pub struct Crossings {
    seen: Vec<u8>,
    queue: Vec<u32>,
    rows: Vec<Row>,
    /// Those over side streets, which never vote on a row over our road.
    beside: Vec<Row>,
    mapped: Vec<(PoseSample, Zebra)>,
    /// Last fit in its own scan frame, including its own stop-line clipping.
    candidate: Option<(PoseSample, Vec<Stripe>)>,
}

impl Default for Crossings {
    fn default() -> Self {
        Self { seen: vec![0; COUNT], queue: vec![0; COUNT], rows: vec![], beside: vec![], mapped: vec![], candidate: None }
    }
}

/// The second mask eligible to confirm a live crossing.
pub(super) fn witness<'a>(tl: &'a Timeline, key: &Key) -> Option<&'a super::terrain::ScanRef> {
    let scan = tl.scan(key);
    let i = key.first as usize;
    let witness = if key.last > key.first { tl.scans.get(i + 1) } else {
        i.checked_sub(1).filter(|_| !scan.gap).map(|j| &tl.scans[j])
    };
    witness.filter(|p| p.pose.is_some() && (p.time - scan.time).abs() < 0.5)
}

impl Crossings {
    /// The live pane has no future scans for averaging. Confirm each
    /// crossing against a different, already received mask.
    pub fn live(&mut self, log: &Log, tl: &Timeline, key: &Key, lines: &[Line], mask: &mut [u8]) -> Vec<Stripe> {
        let scan = tl.scan(key);
        let previous = self.candidate.take();
        let Some(pose) = scan.pose else {
            self.rows.clear();
            self.beside.clear();
            return vec![];
        };
        if scan.gap && key.first > 0 {
            self.rows.clear();
            self.beside.clear();
        }
        let feature = |i, mask: &mut [u8]| unpack_channel(log, i as usize, ScanChannel::Feature, mask) == Ok(true);
        if !feature(scan.raster, mask) {
            return self.hold(pose, &[]);
        }
        for rows in [&mut self.rows, &mut self.beside] { rows.retain_mut(|row| row.refresh(pose, mask)); }
        let bars = self.observed(log, scan.points, mask, lines);
        let side = beside(&bars, mask);
        let mut fresh = vec![];
        if let Some(prev) = witness(tl, key) {
            if bars.is_empty() {
                // A broad row can break into islands too small to fit as
                // the car reaches it. Only the immediately preceding scan
                // may supply the geometry, never a held row or a later fit.
                if let Some((origin, row)) = previous.filter(|(p, _)| Some(*p) == prev.pose && prev.time < scan.time) {
                    let to = relative(Some(&origin), Some(&pose));
                    fresh = confirmed(&row, mask, to, prev.time - scan.time, true, |bars| edged(log, prev.points, bars));
                    for bar in &mut fresh { *bar = bar.placed(to); }
                }
            } else if feature(prev.raster, mask) {
                let to = relative(Some(&pose), prev.pose.as_ref());
                fresh = confirmed(&bars, mask, to, scan.time - prev.time, false, |row| edged(log, scan.points, row));
                for row in side.chunk_by(same_row).filter(|row| supported(row, mask, to, false) * 5 >= row.len() * 4) {
                    Self::held(&mut self.beside, pose, row);
                }
            }
        }
        if !bars.is_empty() { self.candidate = Some((pose, bars)); }
        self.hold(pose, &fresh)
    }

    fn hold(&mut self, pose: PoseSample, fresh: &[Stripe]) -> Vec<Stripe> {
        Self::held(&mut self.rows, pose, fresh)
    }

    /// Adds the crossings over side streets to `out`, both in the frame of
    /// the scan last given to `live`. A turn makes one a crossing on our own
    /// road, which then takes over.
    pub fn add_beside(&mut self, scan: PoseSample, out: &mut Vec<Stripe>) {
        self.beside.retain(|r| {
            let to = relative(Some(&r.pose), Some(&scan));
            !r.bars.iter().map(|b| b.placed(to)).any(|b| out.iter().any(|o| (o.c * b.c + o.s * b.s).abs() > 0.8 && o.covers(&b)))
        });
        out.extend(Self::held(&mut self.beside, scan, &[]));
    }

    fn held(rows: &mut Vec<Row>, pose: PoseSample, fresh: &[Stripe]) -> Vec<Stripe> {
        let centre = |bars: &[Stripe]| bars[bars.len() / 2];
        let transform = |r: &Row| relative(Some(&r.pose), Some(&pose));
        rows.retain(|r| {
            let p = centre(&r.bars).placed(transform(r));
            // Nothing ahead can confirm a crossing once the car is on it. The
            // surface scans take over, or it drops out of view behind.
            let age = pose.time - r.seen;
            age >= 0. && (age <= 2. || p.z > -8.) && p.x.abs() < 20. && p.z < 12.
        });
        for bars in fresh.chunk_by(same_row) {
            let a = centre(bars);
            let distance = a.x.hypot(a.z);
            // A wider report moves the centre sideways, sometimes by
            // several bars. Match by depth but require overlapping rows
            // facing the same way. A turn can put a different crossing at
            // that depth on the exit road.
            if let Some(row) = rows.iter_mut().find(|r| {
                let b = centre(&r.bars).placed(transform(r));
                let (dx, dz) = (a.x - b.x, a.z - b.z);
                (a.c * b.c + a.s * b.s).abs() > 0.8 && (dx * a.c + dz * a.s).abs() < 0.5 * (bars.len() + r.bars.len()) as f64
                    && (dz * a.c - dx * a.s).abs() < 4.
            }) {
                let back = relative(Some(&pose), Some(&row.pose));
                row.vote(bars.iter().map(|p| p.placed(back)).collect(), distance);
                row.seen = pose.time;
            } else {
                let mut row = Row { pose, seen: pose.time, bars: bars.to_vec(), votes: vec![], blank: 0, whole: None, fits: false };
                row.vote(bars.to_vec(), distance);
                rows.push(row);
            }
        }
        rows.iter().flat_map(|r| {
            let to = transform(r);
            r.bars.iter().map(move |p| p.placed(to))
        }).collect()
    }

    /// Mapped paint on the approach lane only. Keep it out of the scan
    /// votes: the first confirmed observation always replaces the map.
    pub fn fill_mapped(&mut self, zebras: &[Zebra], car: &PoseSample, scan: &PoseSample, area: Option<&[u8]>, out: &mut Vec<Stripe>) {
        let mut next = Vec::new();
        let to_scan = relative(Some(car), Some(scan));
        let observed = out.len();
        for &z in zebras {
            let [x, back] = z.at;
            // Road axis is undirected. Require the car's heading to cut
            // across the mapped stripe row, inside its two kerbs.
            let [dx, dz] = z.along;
            if dz.abs() < 0.92 || !(-26. ..=8.).contains(&back) || !(2. ..=8.).contains(&z.half)
                || x.abs() > (z.half - 0.5) * dz.abs() { continue; }
            // Pin small changes in GPS registration to the road. Only
            // keep an anchor while the same map feature remains present.
            let (anchor, z) = self.mapped.iter().copied().find(|(pose, old)| {
                let to = relative(Some(pose), Some(car));
                let [a, b] = super::lane_fit::moved(&to, old.at);
                let [u, v] = super::lane_fit::turned(&to, old.along);
                !car.gap && (0. ..0.6).contains(&(car.time - pose.time)) && (a - x).hypot(b - back) < 1.
                    && (dx * u + dz * v).abs() > 0.98
            }).unwrap_or((*car, z));
            let to = relative(Some(&anchor), Some(car));
            let at = super::lane_fit::moved(&to, z.at);
            let along = super::lane_fit::turned(&to, z.along);
            let centre = Stripe { x: at[0], z: at[1], c: -along[1], s: along[0], span: 3. }.placed(to_scan);
            // Allow GPS error against a measured row. Overlapping tiles
            // repeat the same map point much more precisely.
            if out.iter().enumerate().any(|(i, b)| {
                let (dx, dz) = (centre.x - b.x, centre.z - b.z);
                let depth = (dx * centre.s - dz * centre.c).abs();
                let across = (dx * centre.c + dz * centre.s).abs();
                // A held crossing can be on a side street after a turn.
                // Reserve only its actual footprint if the axes disagree.
                let aligned = (centre.c * b.c + centre.s * b.s).abs() >= 0.7;
                if !aligned { return depth < 2. && across < z.half + 0.5 * b.span; }
                across < z.half + HALF_STRIPE && depth < if i < observed { 8. } else { 4. }
            }) { continue; }
            let start = out.len();
            let count = (2. * z.half - 0.5) as i32;
            out.extend((0..count).map(|i| {
                let u = f64::from(i) - 0.5 * f64::from(count - 1);
                Stripe { x: centre.x + u * centre.c, z: centre.z + u * centre.s, ..centre }
            }).filter(|bar| area.is_none_or(|mask| !bar.off_road(mask))));
            if out.len() - start < 3 {
                out.truncate(start);
            } else {
                next.push((*car, Zebra { at, along, ..z }));
            }
        }
        self.mapped = next;
    }

    /// Stripes for an averaged mask (`COUNT` cells). A solid line in `lines`
    /// (the scan's markings) crossing a bar shortens it, so a projected stop
    /// line keeps its recorded position.
    pub fn stripes(&mut self, mask: &[u8], lines: &[Line]) -> Vec<Stripe> {
        self.fit(mask, lines, MaskPass::Averaged).0
    }

    /// Several crossings can touch at a junction. Split only the rejected
    /// islands, and require both observed edges of each recovered crossing.
    /// These rows still need a separate witness scan in `live`.
    fn observed(&mut self, log: &Log, packet: Option<u32>, mask: &[u8], lines: &[Line]) -> Vec<Stripe> {
        let traced = packet.is_some_and(|i| log.points.packets.items(i as usize).iter().any(|g| g.kind == 14));
        let (mut out, joined) = self.fit(mask, lines, MaskPass::Single { traced });
        if !joined { return out; }
        let across = self.across(mask, lines);
        if traced {
            let (cores, _) = self.fit(mask, lines, MaskPass::Split);
            for row in cores.chunk_by(same_row) {
                if out.iter().any(|p| row.iter().any(|q| p.covers(q))) { continue; }
                if edged(log, packet, row) || edge_support(log, packet, row, true) {
                    out.extend_from_slice(row);
                }
            }
        }
        for row in across.chunk_by(same_row) {
            if !out.iter().any(|p| row.iter().any(|q| p.covers(q))) { out.extend_from_slice(row); }
        }
        out
    }

    /// A crossing that meets the one over a side street at a corner makes an
    /// L without a gap, and the strong core of an L is an L as well. Keep only
    /// the cells with enough of the core to either side of them, which leaves
    /// out the other arm. Such a stretch needs no traced edges if the mask is
    /// all but certain of it.
    fn across(&mut self, mask: &[u8], lines: &[Line]) -> Vec<Stripe> {
        let run = |a: &usize, b: &usize| b - a == 1 && !b.is_multiple_of(WIDTH);
        let joined: Vec<usize> = (0..COUNT).filter(|&i| self.seen[i] == JOINED && mask[i] >= STRONG).collect();
        for cells in joined.chunk_by(run).filter(|cells| cells.len() as f64 >= 5. * SCALE) {
            for &i in cells { self.seen[i] = ACROSS; }
        }
        let rows = self.fit(mask, lines, MaskPass::Across).0;
        // The other pass looks at the same islands.
        for i in joined { self.seen[i] = JOINED; }
        rows
    }

    fn fit(&mut self, mask: &[u8], lines: &[Line], pass: MaskPass) -> (Vec<Stripe>, bool) {
        let mut out = vec![];
        if mask.len() < COUNT {
            return (out, false);
        }
        const MIN_CELLS: usize = 84;
        const ASPECT: f64 = 1.42;
        const HALF_WIDTH: f64 = 5.6;
        // At three cells per metre, at least eight of nine cells per
        // square metre must be present to infer a nearly square crossing.
        const DENSE: f64 = 8.;
        let across = matches!(pass, MaskPass::Across);
        let split = across || matches!(pass, MaskPass::Split);
        let (eligible, threshold, support) = if split {
            (if across { ACROSS } else { JOINED }, STRONG, 64)
        } else {
            self.seen.fill(0);
            (0, 34, 34)
        };
        let mut joined = false;
        let mut halves: Vec<(Moments, f64)> = vec![];
        let supported = |u: f64, v: f64| {
            let (i, j) = (js_round(u), js_round(v));
            i >= 0.0 && i < WIDTH as f64 && j >= 0.0 && j < HEIGHT as f64 && mask[j as usize * WIDTH + i as usize] >= support
        };
        for start in 0..COUNT {
            if self.seen[start] != eligible || mask[start] < threshold {
                continue;
            }
            let mut n = 1usize;
            let mut island = Moments::default();
            self.seen[start] = 1;
            self.queue[0] = start as u32;
            let mut i = 0;
            while i < n {
                let p = self.queue[i] as usize;
                let (u, v) = (p % WIDTH, p / WIDTH);
                island.add(u, v);
                for a in v.saturating_sub(1)..=(v + 1).min(HEIGHT - 1) {
                    for b in u.saturating_sub(1)..=(u + 1).min(WIDTH - 1) {
                        let j = a * WIDTH + b;
                        if self.seen[j] == eligible && mask[j] >= threshold {
                            self.seen[j] = 1;
                            self.queue[n] = j as u32;
                            n += 1;
                        }
                    }
                }
                i += 1;
            }
            // Two scans can share a faint halo across the approach to a
            // junction. Require a peak above the mask midpoint on the
            // island itself. A weaker scan can still confirm a strong one.
            let single = matches!(pass, MaskPass::Single { .. });
            if n < MIN_CELLS || (single && !self.queue[..n].iter().any(|&p| mask[p as usize] > 128)) {
                continue;
            }
            let (mut c, mut s, mut length, mut span) = island.rectangle();
            // Combine nearly square halves across a refuge for orientation
            // only. Clip the actual bars against the original mask.
            if span >= 2.5 && length <= HALF_WIDTH && length < span * ASPECT {
                let pair = halves.iter().position(|(half, size)| {
                    let d = half.distance(&island) / SCALE;
                    (size - span).abs() < 1.0 && d >= size.max(span) && d <= (span + size) / 2.0 + 3.0
                });
                let Some(i) = pair else {
                    halves.push((island, span));
                    continue;
                };
                island.join(halves.remove(i).0);
                (c, s, length, span) = island.rectangle();
            } else if matches!(pass, MaskPass::Single { traced: false }) && length > HALF_WIDTH && span <= 6.
                && length < span * ASPECT && island.n >= length * span * DENSE
            {
                // Some raised crossings report no edge traces. A faint
                // rim can make their masks almost square. Trust the core
                // only if it is dense, elongated, covers half the island,
                // and lies within two cells of its centre facing the same way.
                // Keep the measured road width. Only shorten the bars.
                let mut core = Moments::default();
                for &p in &self.queue[..n] {
                    let p = p as usize;
                    if mask[p] >= STRONG { core.add(p % WIDTH, p / WIDTH); }
                }
                if core.n * 2. >= island.n && core.n >= MIN_CELLS as f64 && core.distance(&island) <= 2. {
                    let (cc, ss, l, w) = core.rectangle();
                    if l >= w * ASPECT && cc >= 0.9 && core.n >= l * w * DENSE && c * cc + s * ss >= 0.95 {
                        (c, s, span) = (cc, ss, w);
                    }
                }
            }
            if n > 1600 || span > 6.0 || length < span * ASPECT {
                if !split && length >= 5.0 {
                    for &p in &self.queue[..n] { self.seen[p as usize] = JOINED; }
                    joined = true;
                }
                continue;
            }
            if !(span >= 1.8 && (5.0..=30.0).contains(&length) && island.n >= length * span * if across { DENSE } else { 5. }) {
                continue;
            }
            if across && self.queue[..n].iter().map(|&p| f64::from(mask[p as usize])).sum::<f64>() < CERTAIN * n as f64 {
                continue;
            }
            let (cx, cz) = (island.x / island.n, island.z / island.n);
            // A projected stop line can fall inside a noisy mask. Keep its
            // recorded position and shorten just the intersecting stripes.
            let borders: Vec<&Line> = lines
                .iter()
                .filter(|l| {
                    l.dash == 0.0
                        && (l.dx * c + l.dz * s).abs() > 0.8
                        && ((l.z - (cz - ROW) / SCALE) * c - (l.x - (cx - COL) / SCALE) * s).abs() < 3.0
                })
                .collect();
            let stripes = length.floor() as i32;
            let mut bars: Vec<Bar> = vec![];
            for j in 0..stripes {
                let d = j as f64 - (stripes - 1) as f64 / 2.0;
                // The fitted rectangle can span a refuge, an unmarked gap or a
                // tapered corner. Stop each stripe at the observed mask boundary.
                let (u, v) = (cx + c * d * SCALE, cz + s * d * SCALE);
                let h = HALF_STRIPE * SCALE;
                let filled = |r: f64| {
                    supported(u - s * r, v + c * r)
                        && supported(u - s * r + c * h, v + c * r + s * h)
                        && supported(u - s * r - c * h, v + c * r - s * h)
                };
                if !filled(0.0) {
                    continue;
                }
                // The strong core is already inset. Trace each bar to
                // its fitted edge while the mask still supports it.
                let limit = if split { (span * 0.5).min(2.25) } else { (span * 0.44).min(2.) } * SCALE;
                let (mut lo, mut hi) = (0.0f64, 0.0f64);
                while lo - 0.5 >= -limit && filled(lo - 0.5) {
                    lo -= 0.5;
                }
                while hi + 0.5 <= limit && filled(hi + 0.5) {
                    hi += 0.5;
                }
                for line in &borders {
                    let rx = line.x - (u - COL) / SCALE;
                    let rz = line.z - (v - ROW) / SCALE;
                    let start = rx * c + rz * s;
                    let dot = line.dx * c + line.dz * s;
                    let end = start + line.length * dot;
                    if start.min(end) > HALF_STRIPE || start.max(end) < -HALF_STRIPE {
                        continue;
                    }
                    let t = line.length.min(0f64.max(-start / dot));
                    let distance = (rz + t * line.dz) * c - (rx + t * line.dx) * s;
                    let margin = line.width / 2.0 + 0.12;
                    if distance < 0.0 {
                        lo = lo.max((distance + margin) * SCALE);
                    } else {
                        hi = hi.min((distance - margin) * SCALE);
                    }
                }
                if hi - lo >= 1.2 * SCALE {
                    bars.push(Bar { u, v, lo, hi, index: j });
                }
            }
            // Taper toward nearby clipped ends when a border drops out.
            // Only shorten paint, and never transfer a limit across a refuge.
            let trim = |bars: &mut [Bar], i: usize, j: usize| {
                if (bars[i].index - bars[j].index).abs() != 1 {
                    return;
                }
                let (blo, bhi) = (bars[j].lo, bars[j].hi);
                bars[i].lo = bars[i].lo.max(blo - 0.15 * SCALE);
                bars[i].hi = bars[i].hi.min(bhi + 0.15 * SCALE);
            };
            for i in 1..bars.len() {
                trim(&mut bars, i, i - 1);
            }
            for i in (0..bars.len().saturating_sub(1)).rev() {
                trim(&mut bars, i, i + 1);
            }
            for b in &bars {
                if b.hi - b.lo < 1.2 * SCALE {
                    continue;
                }
                let center = (b.hi + b.lo) / 2.0;
                out.push(Stripe {
                    x: (b.u - COL - s * center) / SCALE,
                    z: (b.v - ROW + c * center) / SCALE,
                    c,
                    s,
                    span: (b.hi - b.lo) / SCALE,
                });
            }
        }
        (out, joined)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::lane_fit::{follow, Look};
    use crate::analysis::markings::Style;

    /// Paints a filled rectangle of raster cells.
    fn blob(mask: &mut [u8], u: std::ops::Range<usize>, v: std::ops::Range<usize>) {
        for row in v {
            for col in u.clone() {
                mask[row * WIDTH + col] = 200;
            }
        }
    }

    /// A solid line from `a` to `b`.
    fn curve(a: [f64; 2], b: [f64; 2]) -> Curve {
        let look = Look { style: Style { dash: 0., gap: 0., width: 0.13 }, yellow: false };
        follow(&[(a, look, 1.), (b, look, 1.)]).unwrap()
    }

    #[test]
    fn two_lines_along_a_mask_place_the_bars_between_them() {
        let mut mask = vec![0u8; COUNT];
        // Blurred: wider than the bars, and with a refuge in the middle.
        let v = (ROW - 15.7 * SCALE) as usize;
        blob(&mut mask, 106..124, v..v + 15);
        blob(&mut mask, 130..151, v..v + 15);
        let edges = [curve([-6., -15.], [7., -15.]), curve([-5.5, -11.5], [4., -11.5])];
        // A stop line before it, and a lane line up to it.
        let others = [curve([0., -9.], [3.5, -9.]), curve([0., 8.], [0., -8.])];
        let path: Vec<_> = (0..40).map(|i| [1.8, 20. - f64::from(i)]).collect();
        let all: Vec<_> = edges.iter().chain(&others).cloned().collect();
        let [bars] = &framed(&all, &mask, &path)[..] else { panic!("one crossing") };
        assert!(bars.iter().all(|b| (b.z + 13.25).abs() < 0.1 && (b.span - 3.5).abs() < 0.1 && b.c.abs() > 0.99));
        assert!((11..=13).contains(&bars.len()) && bars.iter().all(|b| b.x.abs() > 0.5), "{bars:?}");
        assert!(bars.iter().any(|b| b.x > 6.), "past the end of the shorter line");
        // Without the mask these are just lines.
        assert!(framed(&all, &vec![0; COUNT], &path).is_empty());
        // The edges of the lane driven never frame a crossing.
        let along: Vec<_> = (0..40).map(|i| [20. - f64::from(i), -13.]).collect();
        assert!(framed(&all, &mask, &along).is_empty());
        let row = upright(bars.clone(), &along);
        assert!(row.iter().all(|b| b.s.abs() > 0.99 && b.span <= 4.) && (3..=4).contains(&row.len()));
        assert_eq!(&upright(bars.clone(), &path), bars);
    }

    #[test]
    fn live_crossings_need_a_registered_second_report() {
        let mut mask = vec![0u8; COUNT];
        let v = (ROW - 13.5 * SCALE) as usize;
        blob(&mut mask, 114..141, v..v + 9);
        let stripes = Crossings::default().stripes(&mask, &[]);
        assert!(stripes.len() >= 5);
        let mut other = vec![0u8; COUNT];
        blob(&mut other, 114..141, v - 15..v - 6);
        let shift = Relative { dz: -5., ..Default::default() };
        assert!(confirmed(&stripes, &other, Relative::default(), 0.2, false, |_| false).is_empty());
        assert_eq!(confirmed(&stripes, &other, shift, 0.2, false, |_| false), stripes);
        assert!(confirmed(&stripes[..4], &other, shift, 0.2, false, |_| false).is_empty());
        let short = &stripes[2..6];
        assert_eq!(confirmed(short, &other, shift, 0.2, false, |_| true), short);
        assert!(confirmed(short, &[], shift, 0.2, false, |_| true).is_empty());
        assert!(confirmed(&stripes, &[], shift, 0.2, false, |_| false).is_empty());
    }

    #[test]
    fn fragments_confirm_only_the_previous_fit_in_its_registered_place() {
        use crate::analysis::terrain::tests::{push_raster, raster};
        let mut log = Log::default();
        let mut mask = raster(0, None);
        let start = mask.len() - COUNT;
        let row = (ROW - 13.5 * SCALE) as usize;
        blob(&mut mask[start..], 114..141, row..row + 9);
        let mut pattern = Crossings::default();
        let bars = pattern.stripes(&mask[start..], &[]);
        assert!(bars.len() >= 5);
        let mut fragments = raster(0, None);
        for p in &bars {
            let x = js_round(COL + p.x * SCALE) as usize;
            let y = js_round(ROW + (p.z + 3.) * SCALE) as usize;
            fragments[start + y * WIDTH + x + 1] = 96;
        }
        for (i, bytes) in [&mask, &fragments, &fragments].into_iter().enumerate() {
            let t = 0.2 * i as f64;
            crate::analysis::route::add_pose(&mut log.poses, t, 0, 3. * i as f32, 0., 0.);
            push_raster(&mut log, t + 0.16, &raster(0, None), None);
            log.raster.last_mut().unwrap().1.feature = Some(log.blobs.add(bytes));
        }
        let tl = Timeline::new(&log);
        let mut scratch = vec![0; COUNT];
        let mut live = Crossings::default();
        assert!(live.live(&log, &tl, &tl.keys[0], &[], &mut scratch).is_empty());
        let shown = live.live(&log, &tl, &tl.keys[1], &[], &mut scratch);
        assert_eq!(shown.len(), bars.len());
        assert!((shown[0].z - bars[0].z - 3.).abs() < 0.01);
        let mut skipped = Crossings::default();
        skipped.live(&log, &tl, &tl.keys[0], &[], &mut scratch);
        assert!(skipped.live(&log, &tl, &tl.keys[2], &[], &mut scratch).is_empty());
    }

    #[test]
    fn a_certain_row_over_a_side_street_shows_after_a_second_scan() {
        use crate::analysis::terrain::tests::{push_raster, raster};
        let shown = |strength: u8| {
            let mut log = Log::default();
            for i in 0..2 {
                let t = 0.2 * i as f64;
                let mut mask = raster(0, None);
                let start = mask.len() - COUNT;
                let row = (ROW - 26. * SCALE) as usize + 9 * i;
                blob(&mut mask[start..], 148..157, row..row + 36);
                for v in &mut mask[start..] { if *v > 0 { *v = strength; } }
                crate::analysis::route::add_pose(&mut log.poses, t, 0, 3. * i as f32, 0., 0.);
                push_raster(&mut log, t + 0.16, &raster(0, None), None);
                log.raster.last_mut().unwrap().1.feature = Some(log.blobs.add(&mask));
            }
            let tl = Timeline::new(&log);
            let (mut scratch, mut live) = (vec![0; COUNT], Crossings::default());
            [0, 1].map(|k| {
                let mut bars = live.live(&log, &tl, &tl.keys[k], &[], &mut scratch);
                assert!(bars.is_empty(), "never one of our own road's");
                let pose = tl.scan(&tl.keys[k]).pose.unwrap();
                live.add_beside(pose, &mut bars);
                if k == 0 || bars.is_empty() { return bars; }
                // Once we turn into the street, the fit on our road replaces it.
                let mut own = vec![Stripe { x: bars[2].x + 0.3, ..bars[2] }];
                live.add_beside(pose, &mut own);
                assert_eq!(own.len(), 1);
                bars
            })
        };
        let [first, second] = shown(240);
        assert!(first.is_empty());
        assert!(second.len() >= 5 && second.iter().all(|b| b.x > 6. && b.s.abs() > 0.8));
        assert!(shown(200)[1].is_empty(), "a pavement over a driveway");
    }

    #[test]
    fn an_oblique_crossing_needs_a_turn_towards_it_and_eight_witnesses() {
        let bars: Vec<_> = (-5..=5).map(|i| {
            let d = i as f64;
            let c = std::f64::consts::FRAC_1_SQRT_2;
            Stripe { x: c * d, z: -14. + c * d, c, s: c, span: 3. }
        }).collect();
        let shift = Relative { s: -0.08, c: 0.997, ..Default::default() };
        let mut other = vec![0; COUNT];
        for p in &bars[..8] {
            let q = p.placed(shift);
            other[js_round(ROW + q.z * SCALE) as usize * WIDTH + js_round(COL + q.x * SCALE) as usize] = 128;
        }
        assert_eq!(confirmed(&bars, &other, shift, 0.2, false, |_| false), bars);
        assert!(confirmed(&bars, &other, shift, -0.2, false, |_| false).is_empty());
        assert!(confirmed(&bars, &other, shift, 0., false, |_| false).is_empty());
        assert!(confirmed(&bars[..7], &other, shift, 0.2, false, |_| false).is_empty());
        let along: Vec<_> = bars.iter().map(|b| Stripe { c: 0.69, s: 0.724, ..*b }).collect();
        assert!(confirmed(&along, &other, shift, 0.2, false, |_| false).is_empty());
    }

    #[test]
    fn confirmed_rows_stay_on_the_road_until_missing_or_behind() {
        use super::super::pose::test_pose;
        let at = |time, distance| test_pose(time, distance, 0., 0., false);
        let bar = Stripe { x: 1., z: -25., c: 1., s: 0., span: 3. };
        let mut crossings = Crossings::default();
        assert_eq!(crossings.hold(at(0., 0.), &[bar]), [bar]);
        let jitter = Stripe { x: 1.3, z: -20.2, ..bar };
        assert_eq!(crossings.hold(at(0.6, 5.), &[jitter]), [Stripe { z: -20., ..bar }]);
        assert_eq!(crossings.hold(at(2.3, 12.), &[]), [Stripe { z: -13., ..bar }]);
        assert_eq!(crossings.hold(at(2.7, 18.), &[]).len(), 1, "held while we drive over it");
        assert!(crossings.hold(at(2.9, 38.), &[]).is_empty());
        assert!(crossings.hold(at(1., 1.), &[]).is_empty());
    }

    #[test]
    fn a_blank_mask_can_retract_a_single_fit_still_in_view() {
        use super::super::pose::test_pose;
        let pose = |time, x| test_pose(time, x, 0., 0., false);
        let bar = Stripe { x: 0., z: -10., c: 1., s: 0., span: 3. };
        let mut crossings = Crossings::default();
        crossings.hold(pose(0., 0.), &[bar]);
        let mut mask = vec![0; COUNT];
        let row = &mut crossings.rows[0];
        assert!(row.refresh(pose(0.8, 0.), &mask));
        assert!(!row.refresh(pose(1., 0.), &mask));
        assert!(row.refresh(pose(1., 6.), &mask));
        mask[js_round(ROW - 10. * SCALE) as usize * WIDTH + COL as usize] = 128;
        assert!(row.refresh(pose(1., 0.), &mask));
        assert_eq!(row.seen, 0.);
    }

    #[test]
    fn a_stopped_crossing_can_keep_its_place_without_a_new_outline() {
        use super::super::pose::test_pose;
        let pose = |time, x| test_pose(time, x, 0., 0., false);
        let bars: Vec<_> = (-3..=3).map(|x| Stripe { x: f64::from(x), z: -15., c: 1., s: 0., span: 3. }).collect();
        let mut crossings = Crossings::default();
        crossings.hold(pose(0., 0.), &bars);
        crossings.hold(pose(0.2, 0.), &bars);
        let mut mask = vec![0; COUNT];
        // Ten metres ahead, each bar still has a return, but the
        // isolated cells cannot give a fresh fit.
        for bar in &bars {
            mask[js_round(ROW - 10. * SCALE) as usize * WIDTH + (COL + bar.x * SCALE) as usize] = 200;
        }
        let row = &mut crossings.rows[0];
        assert!(row.refresh(pose(1., 0.), &mask));
        assert_eq!(row.seen, 0.2, "the car has not moved to the mask yet");
        for t in 1..=12 { assert!(row.refresh(pose(f64::from(t), 5.), &mask)); }
        assert_eq!((row.seen, row.votes.len()), (12., 2));
        assert!(row.refresh(pose(15., 5.), &mask));
        assert_eq!(row.seen, 12., "a lone late mask cannot revive an expired row");
        assert_eq!(crossings.hold(pose(13., 5.), &[]).len(), bars.len());
        assert!(crossings.hold(pose(15., 5.), &[]).is_empty());
    }

    #[test]
    fn lines_on_a_crossing_or_along_its_ends_belong_to_it() {
        let bar = Stripe { x: 1., z: -10., c: 1., s: 0., span: 3. };
        assert!(bar.absorbs([1.2, -11.], [1.2, -9.5]), "a lane through the bars");
        assert!(bar.absorbs([0.5, -8.], [1.5, -8.]), "their near edge");
        assert!(!bar.absorbs([0.5, -7.4], [1.5, -7.4]), "a stop line before it");
        assert!(!bar.absorbs([1.2, -8.], [1.2, -5.]), "the lane up to it");
        assert!(!bar.absorbs([3., -11.], [3., -9.5]), "beside the bar");
    }

    #[test]
    fn near_reports_outvote_the_first_distant_one() {
        use super::super::pose::test_pose;
        let row = |n: i32, z: f64| -> Vec<_> { (0..n).map(|i| Stripe { x: f64::from(i) - f64::from(n - 1) / 2., z, c: 1., s: 0., span: 3. }).collect() };
        let mut crossings = Crossings::default();
        // Really 6 bars at 40 m. From 30 m away: 8 of them, 1.5 m too far.
        let mut seen = vec![];
        for i in 0..8 {
            let driven = 10. + 3. * f64::from(i);
            let (bars, off) = if i < 3 { (8, 1.5) } else { (6, 0.1 * f64::from(i % 3 - 1)) };
            let shown = crossings.hold(test_pose(f64::from(i) * 0.3, driven, 0., 0., false), &row(bars, -(40. + off - driven)));
            seen.push((shown.len(), 40. - driven + shown[0].z));
        }
        let (count, error) = seen[7];
        assert_eq!(count, 6);
        assert!(error.abs() < 0.2, "{seen:?}");
        // It settled once instead of following every report.
        assert!(seen.windows(2).filter(|w| w[0].0 != w[1].0 || (w[0].1 - w[1].1).abs() > 1e-6).count() <= 2, "{seen:?}");
    }

    #[test]
    fn an_exit_crossing_does_not_vote_on_the_approach_row() {
        use super::super::pose::test_pose;
        let mut crossings = Crossings::default();
        let bar = Stripe { x: 0., z: -4., c: 1., s: 0., span: 3. };
        let row = |bar: Stripe| (-3..=3).map(|i| Stripe { x: f64::from(i), ..bar }).collect::<Vec<_>>();
        crossings.hold(test_pose(0., 0., 0., 0., false), &row(bar));
        // After the turn the first row runs alongside the car. The second
        // crosses the new road at the same depth.
        let turn = test_pose(1., 4., 0., std::f64::consts::FRAC_PI_2, false);
        let shown = crossings.hold(turn, &row(Stripe { z: -2., ..bar }));
        assert_eq!(shown.len(), 14);
        assert!(shown[0].s.abs() > 0.99 && shown[7].c.abs() > 0.99);
    }

    #[test]
    fn mapped_fallback_stays_in_the_lane_and_yields_to_scans() {
        use super::super::pose::test_pose;
        let scan = test_pose(0., 0., 0., 0., false);
        let car = test_pose(0.2, 2., 0., 0., false);
        let z = Zebra { at: [1.5, -12.], along: [0., -1.], half: 3.6 };
        let mut crossings = Crossings::default();
        let mut bars = vec![];
        let other = [
            Zebra { at: [5., -4.], ..z }, Zebra { along: [1., 0.], at: [0., -4.], ..z },
            Zebra { at: [0., 10.], ..z },
        ];
        crossings.fill_mapped(&other, &car, &scan, None, &mut bars);
        assert!(bars.is_empty());
        crossings.fill_mapped(&[z, z], &car, &scan, None, &mut bars);
        assert_eq!(bars.len(), 6);
        assert_eq!(mid(&bars), [1.5, -14.]);
        let next = test_pose(0.4, 4., 0., 0., false);
        let jitter = Zebra { at: [1.7, -10.4], along: [0., 1.], ..z };
        bars.clear();
        crossings.fill_mapped(&[jitter], &next, &car, None, &mut bars);
        assert_eq!(mid(&bars), [1.5, -12.]);
        let observed = Stripe { x: 0., z: -16., c: 1., s: 0., span: 3. };
        bars = vec![observed];
        crossings.fill_mapped(&[jitter], &next, &car, None, &mut bars);
        assert_eq!(bars, [observed]);
        bars.clear();
        crossings.fill_mapped(&[], &next, &car, None, &mut bars);
        assert!(bars.is_empty());
    }

    #[test]
    fn side_street_paint_only_blocks_a_mapped_row_where_they_overlap() {
        let p = PoseSample::default();
        let z = Zebra { at: [0., -12.], along: [0., -1.], half: 3.6 };
        let side = Stripe { x: 7., z: -12., c: 0., s: 1., span: 3. };
        for other in [side, Stripe { x: 2., z: -7., ..side }, Stripe { c: 1., s: 0., ..side }] {
            let mut bars = vec![other];
            Crossings::default().fill_mapped(&[z], &p, &p, None, &mut bars);
            assert_eq!(bars.len(), 7);
            assert_eq!(bars[0], other);
        }
        let mut bars = vec![Stripe { x: 4., ..side }];
        Crossings::default().fill_mapped(&[z], &p, &p, None, &mut bars);
        assert_eq!(bars.len(), 1);
    }

    #[test]
    fn a_single_scan_row_cannot_trim_a_mapped_bar() {
        let mut area = vec![0; COUNT];
        let bar = Stripe { x: 0., z: -10., c: 1., s: 0., span: 3. };
        let y = js_round(ROW - 11.5 * SCALE) as usize;
        blob(&mut area, 124..131, y..y + 1);
        assert!(!bar.off_road(&area));
        area[js_round(ROW - 10. * SCALE) as usize * WIDTH + 128] = 220;
        assert!(bar.off_road(&area));
    }

    #[test]
    fn clip_mapped_bars_in_the_scan_frame_without_erasing_measured_paint() {
        let scan = PoseSample::default();
        let car = PoseSample { east: 3., ..scan };
        let z = Zebra { at: [0., -12.], along: [0., -1.], half: 3.6 };
        let mut area = vec![0; COUNT];
        // The right kerb is only visible at the scan depth of 15 m.
        let y = js_round(ROW - 15. * SCALE) as usize;
        blob(&mut area, COL as usize + 5..WIDTH, y - 6..y + 7);
        // A single contrary cell beside the leftmost stripe.
        area[y * WIDTH + COL as usize - 8] = 240;
        let mut bars = vec![];
        let mut crossings = Crossings::default();
        crossings.fill_mapped(&[z], &car, &scan, Some(&area), &mut bars);
        assert_eq!(bars.iter().map(|s| s.x).collect::<Vec<_>>(), [-2.5, -1.5, -0.5, 0.5]);
        area.fill(240);
        let observed = Stripe { x: 0., z: 0., c: 1., s: 0., span: 3. };
        bars = vec![observed];
        crossings.fill_mapped(&[z], &car, &scan, Some(&area), &mut bars);
        assert_eq!(bars, [observed]);
    }

    #[test]
    fn a_faint_island_can_confirm_but_not_start_a_live_crossing() {
        let mut weak = vec![0; COUNT];
        for v in 265..274 {
            weak[v * WIDTH + 114..v * WIDTH + 141].fill(112);
        }
        // Confidence at another place in the same scan doesn't count.
        weak[260 * WIDTH + 127] = 255;
        let log = Log::default();
        let mut crossings = Crossings::default();
        let averaged = crossings.stripes(&weak, &[]);
        assert!(!averaged.is_empty());
        assert!(crossings.observed(&log, None, &weak, &[]).is_empty());
        let mut clear = weak.clone();
        clear[269 * WIDTH + 124..269 * WIDTH + 131].fill(200);
        let row = crossings.observed(&log, None, &clear, &[]);
        assert_eq!(row, averaged);
        assert_eq!(confirmed(&row, &weak, Relative::default(), 0.2, false, |_| false), row);
    }

    #[test]
    fn a_dense_transverse_core_resolves_a_broad_mask_without_narrowing_the_road() {
        let log = Log::default();
        let mut seen = Crossings::default();
        let mut mask = vec![0; COUNT];
        for v in 260..277 { mask[v * WIDTH + 117..v * WIDTH + 137].fill(80); }
        let row = |u, v| {
            let mut sample = mask.clone();
            blob(&mut sample, u, v);
            sample
        };
        // An undifferentiated square, a thin band and a longitudinal
        // marking are all ambiguous even at high confidence.
        for sample in [row(117..137, 260..277), row(118..136, 267..271), row(121..133, 260..277)] {
            assert!(seen.observed(&log, None, &sample, &[]).is_empty());
        }
        let clear = row(118..136, 263..274);
        assert!(seen.stripes(&clear, &[]).is_empty());
        assert!(seen.fit(&clear, &[], MaskPass::Single { traced: true }).0.is_empty());
        let bars = seen.observed(&log, None, &clear, &[]);
        assert_eq!(bars.len(), 6);
        assert!(bars.iter().all(|b| b.c > 0.99 && (2.5..3.6).contains(&b.span)));
        assert_eq!(confirmed(&bars, &mask, Relative::default(), 0.2, false, |_| false), bars);
        mask.fill(0);
        assert!(confirmed(&bars, &mask, Relative::default(), 0.2, false, |_| false).is_empty());
    }

    #[test]
    fn touching_crossings_need_two_edges_and_another_scan() {
        use crate::log::{BevPoint, PointGroup};
        let mut mask = vec![0; COUNT];
        blob(&mut mask, 114..141, 285..297);
        blob(&mut mask, 142..154, 257..284);
        mask[284 * WIDTH + 141] = 70;
        for row in [284, 297] { mask[row * WIDTH + 114..row * WIDTH + 141].fill(80); }
        let mut seen = Crossings::default();
        assert!(seen.stripes(&mask, &[]).is_empty());
        let mut log = Log::default();
        for x in [1100, 1500, 1040, 1560] {
            for y in [-200, 200] {
                log.points.points.push(BevPoint { x, y, direction: 0, score: 200 });
            }
        }
        // A strong core can be inset from both measured edges.
        // Compare evenly spaced points with four bunched on one side.
        for x in [1040, 1560] {
            for y in [-200, -100, 100, 200] {
                log.points.points.push(BevPoint { x, y, direction: 0, score: 200 });
            }
        }
        for y in [-40, -20, 20, 40] {
            log.points.points.push(BevPoint { x: 1040, y, direction: 0, score: 200 });
        }
        for (time, start, len) in [(0., 0, 2), (0.2, 0, 4), (0.4, 4, 4), (0.6, 8, 8), (0.8, 12, 8)] {
            log.points.packets.stage(PointGroup { kind: 14, color: 0, start, len }).unwrap();
            log.points.packets.commit(time, ());
        }
        assert!(seen.observed(&log, Some(0), &mask, &[]).is_empty());
        // Do not extend the core into a weak halo to reach two
        // unrelated transverse traces outside the fitted rectangle.
        assert!(seen.observed(&log, Some(2), &mask, &[]).is_empty());
        let bars = seen.observed(&log, Some(1), &mask, &[]);
        assert_eq!(bars.len(), 8);
        assert!(bars.iter().all(|b| b.c > 0.99 && (b.z + 13.).abs() < 0.1));
        assert!(!edged(&log, Some(3), &bars));
        assert_eq!(seen.observed(&log, Some(3), &mask, &[]), bars);
        assert!(seen.observed(&log, Some(4), &mask, &[]).is_empty());
        assert!(confirmed(&bars, &[], Relative::default(), 0.2, false, |_| true).is_empty());
        assert_eq!(confirmed(&bars, &mask, Relative::default(), 0.2, false, |_| true), bars);
    }

    #[test]
    fn a_certain_crossing_that_meets_another_at_a_corner_needs_no_edges() {
        // Ours, 10 m across and 14 m ahead, and one over the side street
        // on the left joined to its end all the way.
        let corner = |level: u8| {
            let mut mask = vec![0; COUNT];
            blob(&mut mask, 112..142, 282..293);
            blob(&mut mask, 100..112, 282..320);
            for cell in &mut mask { if *cell > 0 { *cell = level; } }
            mask
        };
        let (log, mut seen) = (Log::default(), Crossings::default());
        let bars = seen.observed(&log, None, &corner(240), &[]);
        assert!(bars.len() >= 10, "{bars:?}");
        assert!(bars.iter().all(|b| b.c > 0.95 && (b.z + 14.).abs() < 0.8 && b.x < 5.), "{bars:?}");
        assert!(seen.observed(&log, None, &corner(200), &[]).is_empty());
        // Nothing runs on straight across a square or a street painted all over.
        let mut square = vec![0; COUNT];
        blob(&mut square, 112..142, 270..300);
        for cell in &mut square { if *cell > 0 { *cell = 240; } }
        assert!(seen.observed(&log, None, &square, &[]).is_empty());
    }

    #[test]
    fn a_confirmed_row_goes_once_three_scans_show_bare_road() {
        use super::super::pose::test_pose;
        let pose = |time: f64| test_pose(time, 0., 0., 0., false);
        let bars: Vec<_> = (0..8).map(|i| Stripe { x: f64::from(i) - 3.5, z: -20., c: 1., s: 0., span: 3. }).collect();
        let mut painted = vec![0; COUNT];
        let v = (ROW - 20. * SCALE) as usize;
        blob(&mut painted, 112..142, v - 5..v + 5);
        let bare = vec![0; COUNT];
        let mut row = Row { pose: pose(0.), seen: 0., bars: bars.clone(), votes: vec![(bars.clone(), 1.), (bars, 1.)], blank: 0, whole: None, fits: false };
        // A vehicle hides it for two scans.
        for (i, mask) in [&bare, &bare, &painted, &bare, &bare].into_iter().enumerate() {
            assert!(row.refresh(pose(0.2 * i as f64), mask), "{i}");
        }
        assert!(!row.refresh(pose(1.), &bare));
    }

    /// From afar only our side of a refuge fits. Close up the mask is whole in
    /// every other scan, and breaks at the refuge in the rest.
    #[test]
    fn a_crossing_reaches_past_its_refuge_while_the_mask_does() {
        use super::super::pose::test_pose;
        let pose = |time: f64| test_pose(time, 0., 0., 0., false);
        let row = |from: i32, to: i32| (from..to).map(|i| Stripe { x: f64::from(i) + 0.5, z: -12., c: 1., s: 0., span: 3. }).collect::<Vec<_>>();
        let (ours, whole) = (row(-4, 5), row(-13, 5));
        let v = (ROW - 12. * SCALE) as usize;
        let painted = |from: f64| {
            let mut mask = vec![0; COUNT];
            blob(&mut mask, (COL + from * SCALE) as usize..(COL + 5. * SCALE) as usize + 1, v - 5..v + 5);
            mask
        };
        let (wide, narrow) = (painted(-13.), painted(-4.));
        let fresh = |bars: &[Stripe]| Row { pose: pose(0.), seen: 0., bars: bars.to_vec(), votes: vec![], blank: 0, whole: None, fits: false };
        let mut r = fresh(&ours);
        for _ in 0..5 { r.vote(ours.clone(), 30.); }
        let widths: Vec<_> = (0..8).map(|i| {
            assert!(r.refresh(pose(0.2 * f64::from(i)), &wide));
            r.vote(if i % 2 == 0 { whole.clone() } else { ours.clone() }, 12.);
            r.bars.len()
        }).collect();
        assert!(widths.is_sorted() && widths[3..].iter().all(|&n| n == whole.len()), "{widths:?}");
        // One long report doesn't outlast a mask that ends at our side.
        let mut r = fresh(&whole);
        r.vote(whole.clone(), 30.);
        for i in 1..4 {
            assert!(r.refresh(pose(0.2 * f64::from(i)), &narrow));
            r.vote(ours.clone(), 12.);
        }
        assert_eq!(r.bars.len(), ours.len());
    }

    #[test]
    fn stripes_a_crossing_across_the_street() {
        // 9 m across (x), 3 m along the road (z), 20 m ahead.
        let mut mask = vec![0u8; COUNT];
        let v0 = (ROW - 21.5 * SCALE) as usize;
        blob(&mut mask, 114..141, v0..v0 + 9);
        let s = Crossings::default().stripes(&mask, &[]);
        assert_eq!(s.len(), 8);
        for st in &s {
            // Long axis along x: bars run along z.
            assert!((st.c.abs() - 1.0).abs() < 1e-9);
            assert!(st.span > 2.2 && st.span < 3.1, "{}", st.span);
            assert!((st.z + 20.0).abs() < 0.6);
        }
        // Noise and blobs that aren't elongated draw nothing.
        let mut square = vec![0u8; COUNT];
        blob(&mut square, 100..124, v0..v0 + 24);
        assert!(Crossings::default().stripes(&square, &[]).is_empty());
    }

    #[test]
    fn aligns_square_halves_without_painting_the_refuge() {
        let mut mask = vec![0; COUNT];
        blob(&mut mask, 112..124, 260..272);
        blob(&mut mask, 131..143, 260..272);
        let bars = Crossings::default().stripes(&mask, &[]);
        assert!(bars.iter().any(|b| b.x < -2.0));
        assert!(bars.iter().any(|b| b.x > 2.0));
        assert!(bars.iter().all(|b| b.x.abs() > 1.0 && (b.c - 1.0).abs() < 1e-6));
    }

    #[test]
    fn a_stop_line_shortens_the_bars_it_crosses() {
        let mut mask = vec![0u8; COUNT];
        let v0 = (ROW - 21.5 * SCALE) as usize;
        blob(&mut mask, 114..141, v0..v0 + 9);
        // A solid line across the street at z = -19.4 (inside the blob's far half).
        let stop = Line { x: -5.0, z: -19.4, dx: 1.0, dz: 0.0, length: 10.0, width: 0.3, dash: 0.0, gap: 0.0, yellow: false, weight: 1.0 };
        let s = Crossings::default().stripes(&mask, &[stop]);
        assert!(!s.is_empty());
        for st in &s {
            let near = st.z + st.span / 2.0;
            assert!(near <= -19.4 - 0.27 + 1e-9, "{near}");
        }
    }
}
