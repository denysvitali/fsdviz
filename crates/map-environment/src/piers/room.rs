//! Horizontal exclusion all the way up. The disc around the whole cap
//! also covers the post, its bevels and anything crossing between vertices.
use super::beam;
use crate::index::Segments;
use crate::tags::{length, one_of, yes};
use map_core::{geom, Environment, Feature, Geometry, Ground, Inputs, Material, Model, Polygon, Roads, Structure, P};

struct Strip {
    ends: [P; 2],
    half: f64,
    divided: bool,
}

pub(super) struct Room<'a> {
    ground: &'a Ground,
    areas: Segments,
    next: u32,
    lines: Segments,
    strips: Vec<Strip>,
    reach: f64,
}

impl<'a> Room<'a> {
    fn area(&mut self, polygon: &Polygon) {
        self.areas.area(&polygon.rings, self.next);
        self.next += 1;
    }

    fn edge(&mut self, a: P, b: P, half: f64, divided: bool) {
        self.lines.push(a, b, self.strips.len() as u32);
        self.strips.push(Strip { ends: [a, b], half, divided });
        self.reach = self.reach.max(half);
    }

    // Some paths, tramways, railway bridges, culverts and underground
    // structures don't get a ground surface in the compiled scene.
    fn mapped(&mut self, f: &Feature) {
        let width = |usual| length(f, "width").unwrap_or(usual).max(usual) / 2.;
        let half = if one_of(f, "natural", &["tree", "tree_row"]) {
            // A trunk owned by the next tile can have a crown over this one.
            length(f, "diameter_crown").unwrap_or(6.5).min(26.) * 1.5
        } else if yes(f, "railway") { width(6.) }
        else if yes(f, "waterway") { width(if f.is("waterway", "river") { 8. } else { 3. }) }
        else if one_of(f, "highway", &["footway", "steps", "cycleway", "track", "path", "pedestrian", "bridleway", "platform", "corridor"])
            || f.is("public_transport", "platform") || f.is("place", "square") { width(4.) }
        else if yes(f, "tunnel") || yes(f, "covered") || f.is("location", "underground") || f.is("man_made", "gantry") { width(6.) }
        else if one_of(f, "barrier", &["toll_booth", "border_control"]) || f.is("highway", "toll_gantry") { 20. }
        else if yes(f, "barrier") || yes(f, "building") || yes(f, "building:part") || yes(f, "area:highway")
            || yes(f, "water") || yes(f, "hazard") || yes(f, "power") || !beam(f)
            || (yes(f, "bridge:support") && super::mapped(f).is_none())
            || one_of(f, "natural", &["water", "wetland", "cliff", "mud", "sinkhole"])
            || one_of(f, "amenity", &["parking", "parking_space", "parking_entrance", "bus_station", "bicycle_parking", "motorcycle_parking"])
            || one_of(f, "leisure", &["pitch", "track", "playground"])
            || one_of(f, "survey:surface", &["road", "walk", "rail", "island", "lake", "parking"])
            || one_of(f, "man_made", &["pier", "mast", "tower", "embankment"]) { width(1.) }
        else { return };
        match &f.geometry {
            Geometry::Area(a) => self.area(a),
            Geometry::Point(p) => self.edge(*p, *p, half, false),
            Geometry::Line(line) => for pair in line.windows(2) { self.edge(pair[0].1, pair[1].1, half, false); },
        }
    }

    pub(super) fn new(inputs: &Inputs, roads: &Roads, ground: &'a Ground, env: &Environment) -> Self {
        let mut out = Self {
            ground, areas: Segments::new(&inputs.frame), next: roads.decks.len() as u32,
            lines: Segments::new(&inputs.frame), strips: vec![], reach: 0.,
        };
        // The deck index identifies the sole permitted area. Give every
        // other polygon its own index, so overlaps don't cancel by parity.
        for (i, d) in roads.decks.iter().enumerate() {
            out.areas.area(d.outline.0.iter().flat_map(|p| &p.rings), i as u32);
            if d.structure == Structure::Tunnel {
                let half = d.roads.iter().filter_map(|&r| roads.roads.get(r)).map(|r| r.width / 2.).fold(4., f64::max);
                for &p in d.line.first().into_iter().chain(d.line.last()) { out.edge(p, p, half + 8., false); }
            }
        }
        for shape in [&roads.asphalt, &roads.sidewalk, &roads.island, &roads.toll_slabs]
            .into_iter().chain(env.water.iter().map(|w| &w.0))
            .chain(env.land.iter().filter(|l| matches!(l.0, Material::Asphalt | Material::Paving | Material::Gravel
                | Material::Pitch | Material::Ballast | Material::Rail | Material::Water)).map(|l| &l.1)) {
            for a in &shape.0 { out.area(a); }
        }
        for fan in &roads.toll_fans { out.area(&fan.apron); }
        for b in &env.buildings { out.area(&b.polygon); }
        for p in &env.platforms { out.area(&p.polygon); }
        for f in &inputs.features { out.mapped(f); }
        // Protect the lane envelope independently of the pavement. Surveys
        // can leave holes, particularly under another road.
        for r in roads.roads.iter().filter(|r| r.structure == Structure::Ground) {
            let extra = if matches!(r.class.as_str(), "motorway" | "trunk") { 2.5 } else { 0. };
            let half = r.width / 2. + r.left.sidewalk.max(r.right.sidewalk).max(extra);
            for w in r.line.windows(2) { out.edge(w[0], w[1], half, r.oneway); }
        }
        for b in &env.barriers {
            let half = if b.material == Material::Woodland { b.thickness.max(0.48) * 1.4 } else { b.thickness / 2. };
            for w in b.line.windows(2) { out.edge(w[0], w[1], half, false); }
        }
        for w in &env.wires {
            for e in w.line.windows(2) { out.edge(e[0], e[1], 0.1, false); }
        }
        for p in &env.props {
            // Leave room for sprays of leaves that turn towards the eye.
            let width = |usual| if p.width > 0. { p.width } else { usual };
            let half = match p.model {
                Model::TreeBroadleaf => width(6.5) * 1.15,
                Model::TreeConifer => width(5.5) * 1.15,
                Model::TreePalm => width(3.8) * 1.15,
                Model::Shrub => width(1.7) * 1.25,
                Model::Lamp | Model::LampWall => p.width.max(1.4) + 0.2,
                Model::BusShelter | Model::Kiosk | Model::CafeSet => p.width.max(4.) * 0.75,
                _ => p.width.max(1.) / 2.,
            };
            out.edge(p.at, p.at, half, false);
        }
        out
    }

    pub(super) fn clear(&self, p: P, radius: f64, deck: u32, m: f64) -> bool {
        let gap = radius + 1.2 * m;
        if self.areas.nearest(p, gap).is_some() || self.areas.containing(p) != [deck] { return false; }
        let reach = self.reach + gap + 12. * m;
        let mut sides = vec![];
        for i in self.lines.around([p - reach, p + reach]) {
            let strip = &self.strips[i as usize];
            let (s, distance) = geom::project(&strip.ends, p);
            if distance < strip.half + gap { return false; }
            // A planted median needn't have an explicit island. Look for
            // one-way carriageways on opposite sides of the foot.
            if strip.divided && distance < strip.half + 12. * m {
                let Some((q, _)) = geom::at(&strip.ends, s) else { continue };
                let side = (q - p) / distance;
                if sides.iter().any(|&other| side.dot(other) < -0.9) { return false; }
                sides.push(side);
            }
        }
        self.level_footing(p, gap)
    }

    fn level_footing(&self, p: P, gap: f64) -> bool {
        // Use the finished retaining face. Its 22 cm coping can extend
        // behind the cut, with a little rounding in the render mesh.
        let rim = gap + 0.24;
        let bounds = [p - rim, p + rim];
        if self.ground.cuts.iter().any(|c| geom::overlaps(bounds, c.bounds)
            && (c.rows.contains(p) || c.rows.edges(bounds).any(|e| geom::project(&e, p).1 < rim))) { return false; }

        // Leave a ledge around the footing, even beside a drop that
        // starts just outside its corners. Slopes over 1.1 can become
        // concrete banks when the builder draws the ground.
        let u = P::X * gap;
        let v = P::Y * gap;
        let [a, b, c, d] = [p - u - v, p + u - v, p + u + v, p - u + v];
        let mut clear = true;
        for triangle in [[a, b, c], [a, c, d]] {
            self.ground.cut(triangle, |part| {
                let centre = part.iter().copied().sum::<P>() / part.len() as f64;
                // Each grid triangle has both legs at the first corner.
                let [z, x, y] = self.ground.corners(centre).map(|(i, _)| self.ground.heights[i]);
                clear &= (x - z).hypot(y - z) <= 1.1 * self.ground.step;
            });
        }
        clear
    }
}
