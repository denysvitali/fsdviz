//! The distinctive parts of a place, in metres in its own footprint.
//! They travel as ordinary compressed meshes to all three viewers.
use super::{Model, Paint};
use glam::DVec3 as V;
use map_core::{Building, P};
use map_format::proto::Finish::{Ashlar, Frosted, Unspecified as Plain};
use map_format::proto::Material::{Concrete, Metal, RoofFlat, Wall};

const STEEL: Paint = (Metal, 0x8d989e, Plain);
const RIM: Paint = (Metal, 0xe1e0d8, Plain);
const DARK: Paint = (Metal, 0x434d53, Plain);

impl Model<'_> {
    /// Rectangular section, in any direction. The first two axes span
    /// the cross section, the third runs from end to end.
    fn beam(&mut self, finish: Paint, from: V, to: V, width: f64, height: f64) {
        let d = (to - from).normalize();
        let across = if d.z.abs() > 0.999 { V::X } else { V::Z.cross(d).normalize() };
        let u = across * (width / 2.);
        let v = d.cross(across) * (height / 2.);
        let side = [-u - v, u - v, u + v, -u + v];
        self.face(finish, side.map(|p| to + p));
        self.face(finish, [side[3], side[2], side[1], side[0]].map(|p| from + p));
        for i in 0..4 {
            let (a, b) = (side[i], side[(i + 1) % 4]);
            self.face(finish, [from + a, from + b, to + b, to + a]);
        }
    }

    fn block(&mut self, finish: Paint, middle: [f64; 3], [length, width, height]: [f64; 3]) {
        let p = V::from(middle);
        let r = V::X * (length / 2.);
        self.beam(finish, p - r, p + r, width, height);
    }

    /// Mario Botta's Lugano Centro canopy. Four pairs of piers carry
    /// two deep box girders. Each supports a high inner and low outer wing.
    pub(super) fn terminal(&mut self, b: &Building, half: P) {
        let (l, w) = (half.x, half.y);
        let high = b.height;
        let low = b.min_height + 0.25;
        let girder = w * 0.55;
        let panel = (Wall, b.wall_rgb, Frosted);
        for side in [-1., 1.] {
            let y = side * girder;
            // Inner polycarbonate screen, low wing fascia and silver channels.
            self.block(panel, [0., y, (high + 2.85) / 2.], [2. * l, 0.24, high - 2.85]);
            self.block((Wall, 0xcfd3c8, Frosted), [0., y + side * 0.47, (low + 2.85) / 2.], [2. * l, 0.7, low - 2.85]);
            for (inside, outside, z) in [(0.33, girder + 0.12, high), (girder + 0.72, w, low)] {
                let centre = side * (inside + outside) / 2.;
                let width = outside - inside;
                self.block((Metal, b.roof_rgb, Frosted), [0., centre, z - 0.11], [2. * l, width, 0.22]);
                if self.part != 0 { continue; }
                for edge in [inside, outside] {
                    self.block(RIM, [0., side * edge, z - 0.12], [2. * l + 0.12, 0.095, 0.32]);
                }
                for k in [-1., 1.] {
                    self.block(RIM, [k * l, centre, z - 0.12], [0.13, width, 0.32]);
                    self.block(STEEL, [0., centre + k * width / 6., z - 0.235], [2. * l, 0.045, 0.055]);
                }
                // Fine ribs show on both faces of the translucent roof.
                for i in -34..=34 {
                    let x = l * f64::from(i) / 35.;
                    let metal = if i % 5 == 0 { STEEL } else { (Metal, 0xabb2af, Plain) };
                    self.block(metal, [x, centre, z - 0.12], [0.045, width, 0.27]);
                }
            }
            for k in [-3., -1., 1., 3.] {
                let x = l * k / 4.;
                self.block((Concrete, 0x999993, Plain), [x, y, 1.1], [0.65, 0.72, 3.9]);
                if self.part != 0 { continue; }
                self.block(STEEL, [x, y, 2.77], [0.95, 1.08, 0.17]);
                self.block(DARK, [x, y, 0.29], [0.73, 0.78, 0.35]);
                self.board(x, y, side);
            }
            if self.part != 0 { continue; }
            self.block(STEEL, [0., y + side * 0.34, 2.84], [2. * l, 1.04, 0.14]);
            self.block(RIM, [0., y - side * 0.12, 5.05], [2. * l, 0.1, 0.085]);
            for i in -35..=35 {
                let x = l * f64::from(i) / 35.;
                self.block((Metal, 0x9da6a6, Plain), [x, y - side * 0.13, 4.95], [0.045, 0.05, high - 3.12]);
                self.block((Metal, 0xb2b6ae, Plain), [x, y + side * 0.82, 3.89], [0.04, 0.05, 2.14]);
            }
            // Open grille at the ends of each girder.
            for k in [-1., 1.] {
                let x = k * (l + 0.05);
                self.block(DARK, [x, y + side * 0.47, 3.94], [0.07, 0.67, 2.16]);
                for i in 0..15 {
                    self.block(RIM, [x + k * 0.05, y + side * 0.47, 2.99 + f64::from(i) * 0.14], [0.07, 0.68, 0.055]);
                }
            }
            for i in [-1., 0., 1.] {
                let x = i * l / 2.;
                for k in [-1., 1.] {
                    self.block(STEEL, [x + k * 1.14, y, 0.34], [0.12, 0.46, 0.53]);
                }
                self.block((Metal, 0xb1b6b5, Plain), [x, y, 0.62], [3., 0.54, 0.11]);
                self.block(STEEL, [x, y + side * 0.22, 0.84], [3., 0.07, 0.41]);
            }
        }
        // A continuous open slot under the sky with ties across it.
        if self.part == 0 {
            for i in -14..=14 {
                self.block(STEEL, [l * f64::from(i) / 14., 0., high - 0.12], [0.11, 0.76, 0.12]);
            }
        }
    }

    fn board(&mut self, x: f64, y: f64, side: f64) {
        // Double-sided passenger timetable in an aluminium case.
        let x = x + 0.87;
        self.block(DARK, [x, y, 1.51], [1.09, 0.26, 2.55]);
        for face in [-1., 1.] {
            self.block((Wall, 0xe6e5d9, Plain), [x, y + face * 0.14, 1.51], [0.98, 0.035, 2.38]);
            self.block((Wall, 0x284760, Plain), [x, y + face * 0.17, 2.45], [0.98, 0.035, 0.25]);
            for (i, rgb) in [0x964463, 0xd57e36, 0x286798].into_iter().enumerate() {
                let h = 2.05 - 0.24 * i as f64;
                self.block((Wall, rgb, Plain), [x - 0.31 * face, y + face * 0.17, h], [0.16, 0.035, 0.16]);
                self.block(STEEL, [x + 0.11 * face, y + face * 0.17, h], [0.54, 0.035, 0.055]);
            }
        }
        self.block(DARK, [x, y + side * 0.91, 4.12], [0.085, 0.94, 1.04]);
        self.block(RIM, [x, y + side * 0.91, 4.12], [0.12, 0.88, 0.98]);
    }

    /// The Cattaneo lift and two stair entrances sit at the broad end of a
    /// tapered canopy. Round the mapped chords while retaining the asymmetry.
    pub(super) fn pavilion(&mut self, b: &Building) {
        let [lo, hi] = b.polygon.bounds();
        self.centre = (lo + hi) / 2.;
        // The lift is on a different axis from the outside of the canopy.
        self.along = P::from_angle(0.065);
        let ring = &b.polygon.rings[0];
        let outline: Vec<_> = ring.iter().map(|&p| {
            let q = p - self.centre;
            P::new(q.dot(self.along), q.dot(self.along.perp()))
        }).collect();
        let mut edge = vec![];
        for i in 0..outline.len() {
            let (a, p, c) = (outline[(i + outline.len() - 1) % outline.len()], outline[i], outline[(i + 1) % outline.len()]);
            let steps = if self.part > 0 { 1 } else { 5 };
            for j in 0..steps {
                let t = f64::from(j) / f64::from(steps);
                edge.push(a.midpoint(p).lerp(p, t).lerp(p.lerp(p.midpoint(c), t), t));
            }
        }
        let top = b.height;
        let soffit = b.min_height;
        let concrete = (Concrete, b.wall_rgb, Plain);
        let stone = (Concrete, 0xd5bd9d, Ashlar);
        let red = (Wall, 0xa02f23, Plain);
        let inset = |p: P| p - (p + P::X * 3.2).normalize_or_zero() * 0.14;
        let pier = |i: usize| {
            let x = edge[i % edge.len()].midpoint(edge[(i + 1) % edge.len()]).x;
            (-5.8..-3.6).contains(&x) || (1.55..3.9).contains(&x)
        };
        for i in 0..edge.len() {
            let (p, q) = (edge[i], edge[(i + 1) % edge.len()]);
            let (u, v) = (inset(p), inset(q));
            self.face(concrete, [p.extend(soffit), q.extend(soffit), q.extend(top), p.extend(top)]);
            self.face((RoofFlat, b.roof_rgb, Plain), [V::Z * (top - 0.06), u.extend(top), v.extend(top)]);
            self.face(concrete, [p.extend(top), q.extend(top), v.extend(top), u.extend(top)]);
            self.face(red, [V::Z * soffit, q.extend(soffit), p.extend(soffit)]);
            // Curved bearing walls continue the line of the outer fascia.
            if pier(i) {
                let (a, c) = (inset(u), inset(v));
                self.face(concrete, [p.extend(-0.6), q.extend(-0.6), q.extend(soffit), p.extend(soffit)]);
                self.face(concrete, [c.extend(-0.6), a.extend(-0.6), a.extend(soffit), c.extend(soffit)]);
                for (x, y, neighbour) in [(a, p, i + edge.len() - 1), (q, c, i + 1)] {
                    if pier(neighbour) { continue; }
                    self.face(concrete, [x.extend(-0.6), y.extend(-0.6), y.extend(soffit), x.extend(soffit)]);
                }
            }
        }
        // The lift housing and parapets are aligned with the survey's
        // stair flights. Leave the pedestrian path open towards the point.
        self.block(stone, [-1.08, 0.67, (soffit - 0.7) / 2.], [2.72, 3.15, soffit + 0.7]);
        if self.part != 0 { return; }
        for side in [-1., 1.] {
            let y = 0.67 + side * 1.68;
            self.block(stone, [-3.70, y, 0.33], [2.62, 0.22, 1.66]);
            self.block(STEEL, [-3.70, y, 1.19], [2.67, 0.245, 0.07]);
            self.block(stone, [-2.56, y + side * 1.26, 0.34], [0.21, 2.65, 1.69]);
            self.block(STEEL, [-2.56, y + side * 1.26, 1.22], [0.25, 2.68, 0.07]);
            let end = y + side * 2.64;
            self.block(DARK, [-3.68, y + side * 1.31, 0.18], [2.02, 2.34, 0.07]);
            for j in 0..7 {
                self.block(STEEL, [-3.68, y + side * (0.30 + f64::from(j) * 0.33), 0.23], [2.02, 0.04, 0.036]);
            }
            self.block(stone, [-3.78, end, 0.33], [2.7, 0.20, 1.66]);
            self.block(STEEL, [-3.78, end, 1.19], [2.74, 0.23, 0.07]);
            // Brushed doors with a reveal and a narrow central joint.
            let x = -1.08 + side * 1.38;
            self.block(DARK, [x, 0.67, 1.35], [0.08, 1.85, 2.58]);
            for k in [-1., 1.] {
                self.block((Metal, 0xb1aca4, Plain), [x + side * 0.05, 0.67 + 0.4 * k, 1.34], [0.065, 0.77, 2.35]);
            }
            self.block(DARK, [x, -0.55, 1.38], [0.068, 0.18, 0.37]);
            self.block((Wall, 0xf3cb8c, Plain), [x + side * 0.04, -0.55, 1.42], [0.035, 0.09, 0.09]);
            for i in 1..7 {
                self.block((Wall, 0xad9273, Plain), [-1.08, 0.67 + side * 1.58, f64::from(i) * 0.59], [2.70, 0.018, 0.018]);
            }
        }
        // Guardrail around the curved end of the stairwell.
        let at = |i: i32, z| {
            let d = P::from_angle(f64::from(i) * 0.15);
            V::new(-3.54 - 4.55 * d.x, 0.66 + 4.55 * d.y, z)
        };
        for i in -8..8 {
            for z in [0.44, 0.78, 1.14] {
                self.beam(STEEL, at(i, z), at(i + 1, z), 0.06, 0.065);
            }
        }
        for i in (-8..=8).step_by(2) {
            self.beam(STEEL, at(i, -0.25), at(i, 1.18), 0.07, 0.07);
        }
    }
}
