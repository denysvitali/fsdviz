//! Zebra crossings and the other ways to mark where people cross.
use crate::photo::{zebra, zebra::Zebra, Patch};
use crate::{canvas::Canvas, canvas::Ink, symbols, track::Spot, Scene};
use map_core::{Country, Crossing, Evidence, Marking, Material, Polygon, Shape, Site, P};

/// Across the traffic.
const BAR: f64 = 0.5;
/// Half of a bar's usual length.
const HALF: f64 = 2.;
/// Half a refuge's width, where its outline isn't known.
const REFUGE: f64 = 0.725;

/// A crossing's paint, before the canvas cuts it to the asphalt.
pub struct Layout {
    pub crossing: Crossing,
    /// With their confidence, 0 where local rules made them.
    pub bars: Vec<(Polygon, f64)>,
    /// Under and around the bars.
    pub red: Option<Polygon>,
    /// Other paint keeps out.
    pub slot: Polygon,
    /// From the crossing's middle to where the bars end, along the road.
    pub half: f64,
    /// The same at the road's middle, and how that place shifts along the
    /// road per metre to the left.
    pub reach: f64,
    pub skew: f64,
}

/// Paint at a bridge end can lie partly on the approach. Only join
/// surfaces connected at that node, never a street below the bridge.
pub struct Surface {
    deck: Option<usize>,
    split: Option<Shape>,
}

impl Surface {
    pub fn new(scene: &Scene, i: usize, station: f64, length: f64) -> Self {
        let road = &scene.roads.roads[i];
        for (node, distance) in [(road.from, station), (road.to, length - station)] {
            if distance > HALF + 1. { continue; }
            for &(j, _) in &scene.junctions.arms[&node] {
                use map_core::Structure::{Bridge, Ground};
                let bridge = match (road.structure, scene.roads.roads[j].structure) {
                    (Bridge, Ground) => i,
                    (Ground, Bridge) => j,
                    _ => continue,
                };
                if let Some(d) = scene.decks[bridge] {
                    // Split at the end face, not along the kerbs. Outside
                    // a narrow deck the ground may be another street.
                    let line = &scene.roads.roads[bridge].line;
                    let n = line.len();
                    let (at, next) = if scene.roads.roads[bridge].from == node {
                        (line[0], line[1])
                    } else {
                        (line[n - 1], line[n - 2])
                    };
                    let face = Spot { at, along: (next - at).normalize_or_zero() };
                    // The paved deck can project beyond its last node.
                    // Keep the entire bridge side reserved, and follow the
                    // actual end of the asphalt where it overlaps the approach.
                    let split = Shape::from(face.rectangle([0., 40.], [-40., 40.]))
                        .or(&scene.roads.decks[d].asphalt);
                    return Self { deck: Some(d), split: Some(split) };
                }
            }
        }
        Self { deck: scene.decks[i], split: None }
    }

    fn at(&self, p: P) -> Option<usize> {
        self.deck.filter(|_| self.split.as_ref().is_none_or(|outline| outline.contains(p)))
    }

    pub fn put(&self, canvas: &mut Canvas, ink: Ink, polygon: Polygon, least: f64) -> bool {
        let Some(outline) = &self.split else { return canvas.put(ink, polygon, least) };
        let shape = Shape::from(polygon);
        let mut painted = false;
        for (deck, part) in [(self.deck, shape.and(outline)), (None, shape.minus(outline))] {
            for piece in part.0 { painted |= canvas.put(Ink { deck, ..ink }, piece, least); }
        }
        painted
    }
}

/// Where the asphalt lies across a road, as offsets to the left. Only what is
/// paved over a crossing's whole depth.
pub fn spans(canvas: &Canvas, surface: &Surface, spot: Spot, reach: f64) -> Vec<[f64; 2]> {
    const STEP: f64 = 0.05;
    let mut out: Vec<[f64; 2]> = vec![];
    let n = (reach / STEP) as i32;
    let mut open = false;
    for i in -n..=n {
        let left = f64::from(i) * STEP;
        let paved = [-1., 0., 1.].iter().all(|&d| { let p = spot.point(d, left); canvas.paved(surface.at(p), p) });
        match out.last_mut() {
            Some(last) if paved && open => last[1] = left,
            _ if paved => out.push([left; 2]),
            _ => {}
        }
        open = paved;
    }
    out.retain(|s| s[1] - s[0] > 0.65);
    out
}

/// What the site's tags say about its paint.
fn tagged(scene: &Scene, site: &Site) -> bool {
    scene.feature(site.id).is_some_and(|f| {
        f.tag("crossing_ref").is_some_and(|v| v.contains("zebra"))
            || f.tag("crossing:markings").is_some_and(|v| v != "no")
            || matches!(f.tag("crossing"), Some("zebra" | "marked" | "uncontrolled"))
    })
}

/// By local rules, within the given spans.
pub fn layout(scene: &Scene, site: &Site, spot: Spot, spans: &[[f64; 2]]) -> Layout {
    let country = scene.countries[site.road];
    let road = &scene.roads.roads[site.road];
    let mut bars = vec![];
    let middle = |s: &[f64; 2]| (s[0] + s[1]) / 2.;
    // Germany marks signalled crossings by two broken lines, and so does
    // whoever is tagged as signalled without a zebra elsewhere.
    let lines = !site.zebra && site.signals;
    for s in spans {
        if site.zebra {
            let count = (s[1] - s[0] + 0.1).floor().max(1.);
            bars.extend((0..count as usize).map(|i| {
                let x = middle(s) + i as f64 - (count - 1.) / 2.;
                spot.rectangle([-HALF, HALF], [x - BAR / 2., x + BAR / 2.])
            }));
        } else if lines {
            let count = (s[1] - s[0] - 0.1).floor().max(1.);
            bars.extend((0..count as usize).flat_map(|i| {
                let x = middle(s) + i as f64 - (count - 1.) / 2.;
                [-1.8, 1.8].map(|d| spot.rectangle([d - 0.075, d + 0.075], [x - 0.25, x + 0.25]))
            }));
        }
    }
    let evidence = if tagged(scene, site) { Evidence::Mapped } else { Evidence::Inferred };
    let across = spans.first().zip(spans.last()).map_or(0., |(a, b)| (a[0] + b[1]) / 2.);
    let side = road.width / 2. + 0.1;
    Layout {
        crossing: Crossing {
            at: spot.point(0., across), along: spot.along, zebra: site.zebra && !bars.is_empty(), yellow: country == Country::CH,
            stripes: if site.zebra { bars.len() as u32 } else { 0 }, evidence, confidence: 0.,
        },
        slot: spot.rectangle([-HALF - 0.4, HALF + 0.4], [-side, side]),
        bars: bars.into_iter().map(|b| (b, 0.)).collect(), red: None, half: HALF, reach: HALF, skew: 0.,
    }
}

/// The area between two offsets to the left, `half` metres to both sides of a
/// zebra's middle and as oblique as that.
fn sheared(z: &Zebra, frame: Spot, [right, left]: [f64; 2], half: f64) -> Polygon {
    let corner = |side: f64, d: f64| [z.along + z.skew * (side - z.middle()) + d, side + z.slope * d];
    frame.polygon(&[corner(right, -half), corner(left, -half), corner(left, half), corner(right, half)])
}

/// What the photo shows at a site. `rule` fills in one side of a refuge if
/// only the other is visible.
pub fn measure(scene: &Scene, site: &Site, spot: Spot, spans: &[[f64; 2]], rule: &Layout) -> Option<Layout> {
    let photo = scene.inputs.photo.as_ref()?;
    let yellow = scene.countries[site.road] == Country::CH;
    let (middle, half) = width(scene, site);
    let look = |middle: f64, half: f64, shift: f64| {
        let frame = Spot { at: spot.point(shift, middle), ..spot };
        let patch = Patch::of(photo, frame, [zebra::ALONG, half + zebra::BESIDE]);
        if patch.known() < 0.9 { return None; }
        let z = if yellow { zebra::find(&patch, half + 0.48, true) } else { zebra::find_on_red(&patch, half + 0.48) };
        // Where nobody mapped one, a hedge has passed for a faint zebra.
        z.filter(|z| site.zebra || z.confidence >= 0.6).map(|z| (z, frame))
    };
    let best = |middle: f64, half: f64| [0., 4., -4.].into_iter().find_map(|shift| look(middle, half, shift));
    let side = scene.roads.roads[site.road].width / 2. + 0.1;
    // Bars may continue across an island in one rhythm, or not.
    let mut parts = vec![[middle - half, middle + half]];
    let mut found = vec![best(middle, half)];
    if found[0].is_none() && site.island && spans.len() == 2 {
        parts = spans.to_vec();
        found = parts.iter().map(|p| best((p[0] + p[1]) / 2., (p[1] - p[0]) / 2.)).collect();
    }
    let (z, frame) = found.iter().flatten().max_by(|a, b| a.0.confidence.total_cmp(&b.0.confidence))?;
    let mut bars = vec![];
    for (part, seen) in parts.iter().zip(&found) {
        match seen {
            Some((z, frame)) => bars.extend(z.bars().map(|[along, left]| {
                let end = |d: f64, by: f64| [along + d, left + z.slope * (along + d - z.along) + by];
                let half = z.length / 2.;
                // Laid to a gauge, unless it's clearly another.
                let bar = z.width.filter(|w| (w - BAR).abs() > 0.12).unwrap_or(BAR);
                (frame.polygon(&[end(-half, -bar / 2.), end(half, -bar / 2.), end(half, bar / 2.), end(-half, bar / 2.)]), z.confidence)
            })),
            None => {
                let shift = spot.along * ((frame.at - spot.at).dot(spot.along) + z.along);
                bars.extend(rule.bars.iter().filter(|b| (part[0]..part[1]).contains(&spot.along.perp_dot(b.0.centroid() - spot.at)))
                    .map(|b| (Polygon { rings: b.0.rings.iter().map(|r| r.iter().map(|&p| p + shift).collect()).collect() }, 0.)));
            }
        }
    }
    // The detector bridges missing stripes under vehicles. Where the two
    // sides keep the same rhythm it can also bridge a mapped refuge.
    if let (true, [right, left]) = (site.island, spans) {
        bars.retain(|(bar, _)| {
            let across = spot.along.perp_dot(bar.centroid() - spot.at);
            across <= right[1] || across >= left[0]
        });
        if bars.is_empty() { return None; }
    }
    let offset = spot.along.perp_dot(frame.at - spot.at);
    let ends = [z.first - BAR / 2., z.first + (z.count - 1) as f64 * z.spacing + BAR / 2.];
    let at = if parts.len() == 1 { frame.point(z.along, z.middle()) } else { spot.point((frame.at - spot.at).dot(spot.along) + z.along, 0.) };
    Some(Layout {
        crossing: Crossing { at, along: spot.along, zebra: true, yellow, stripes: bars.len() as u32, evidence: Evidence::Detected, confidence: z.confidence },
        red: z.red.then(|| sheared(z, *frame, [ends[0] - 0.32, ends[1] + 0.32], z.length / 2. + 0.32)),
        slot: sheared(z, *frame, [ends[0].min(-side - offset), ends[1].max(side - offset)], z.length / 2. + 0.35),
        half: z.length / 2. + z.skew.abs() * half,
        bars, reach: z.length / 2., skew: z.skew,
    })
}

/// Paints a layout and says how many of its bars fit.
pub fn paint(surface: &Surface, canvas: &mut Canvas, layout: &Layout) -> usize {
    let deck = surface.deck;
    let c = &layout.crossing;
    let ink = Ink {
        material: if c.yellow && c.zebra { Material::PaintYellow } else { Material::PaintWhite }, kind: Marking::Zebra,
        evidence: c.evidence, confidence: c.confidence, deck,
    };
    let count = layout.bars.iter().filter(|(bar, confidence)| {
        let evidence = if *confidence == 0. && c.evidence == Evidence::Detected { Evidence::Inferred } else { c.evidence };
        surface.put(canvas, Ink { evidence, confidence: *confidence, ..ink }, bar.clone(), 0.5)
    }).count();
    if let Some(red) = &layout.red {
        surface.put(canvas, Ink { material: Material::PaintRed, kind: Marking::Background, ..ink }, red.clone(), 0.);
    }
    if count > 0 {
        let slot = Shape::from(layout.slot.clone());
        if let Some(outline) = &surface.split { canvas.block(None, slot.minus(outline)); }
        canvas.block(deck, slot);
    }
    count
}

/// Triangles before a mapped raised crossing, where they are customary.
pub fn table(scene: &Scene, canvas: &mut Canvas, site: &Site, spot: Spot) {
    let country = scene.countries[site.road];
    let raised = scene.feature(site.id).is_some_and(|f| f.tag("traffic_calming").is_some_and(|v| matches!(v, "table" | "raised_crossing")));
    if !raised || ![Country::FR, Country::SI].contains(&country) { return; }
    let ink = Ink {
        material: if country == Country::SI { Material::PaintYellow } else { Material::PaintWhite },
        kind: Marking::Unspecified, evidence: Evidence::Inferred, confidence: 0., deck: scene.decks[site.road],
    };
    for sign in [1., -1.] {
        let Some([a, b]) = scene.approach(site.road, sign) else { continue };
        let facing = if sign > 0. { spot } else { spot.back() };
        for t in symbols::ramp(country, facing, [a * sign, b * sign]) { canvas.put(ink, t, 0.9); }
    }
}

/// Where to look for a crossing: its site without the parking lanes, which
/// end before it.
pub fn width(scene: &Scene, site: &Site) -> (f64, f64) {
    let road = &scene.roads.roads[site.road];
    let (left, right) = (road.left.parking, road.right.parking);
    if road.width - left - right > 3.6 { ((right - left) / 2., (road.width - left - right) / 2.) } else { (0., road.width / 2.) }
}

pub fn clip(spans: Vec<[f64; 2]>, middle: f64, half: f64) -> Vec<[f64; 2]> {
    spans.into_iter().map(|s| [s[0].max(middle - half), s[1].min(middle + half)]).filter(|s| s[1] - s[0] > 0.65).collect()
}

/// Leaves room for an island that isn't in the asphalt.
pub fn divided(spans: Vec<[f64; 2]>, site: &Site) -> Vec<[f64; 2]> {
    if !site.island || spans.len() != 1 || spans[0][1] - spans[0][0] < 6.9 { return spans; }
    let middle = (spans[0][0] + spans[0][1]) / 2.;
    vec![[spans[0][0], middle - REFUGE], [middle + REFUGE, spans[0][1]]]
}

/// Two sites at the same place: the second one's paint would fall between the
/// first one's bars.
pub fn repeats(earlier: &[(Spot, P)], at: P) -> bool {
    earlier.iter().any(|(spot, middle)| {
        let d = at - *middle;
        d.dot(spot.along).abs() < 3.5 && d.perp_dot(spot.along).abs() < 2.
    })
}
