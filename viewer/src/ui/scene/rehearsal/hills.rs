//! Made-up drives over made-up hills: GPS that is metres off, no lane line in
//! sight, and more than one surface where the car is.
use super::*;
use crate::analysis::route::{add_fix, add_pose, geographic, local_position};
use glam::DVec2;
use map_format::proto::{self, Material, RenderTile, Run, SemanticTile, Structure};
use map_format::{mesh::{Triangles, Vertex}, TileId, RENDER_EXTENT, SEMANTIC_EXTENT};

const START: (f64, f64) = (0.826_69, 0.148_94);
const HALF: f64 = 3.2;
const NONE: (f64, f64) = (0., 0.);

/// A stretch of the way with a second surface: metres from and to, and how
/// much higher or, for a bridge, lower that one is.
type Storey = (f64, f64, f64);

struct Course {
    /// Metres east and north.
    line: Vec<DVec2>,
    /// By metres along the way: the road's height, and that of the land.
    road: fn(f64) -> f64,
    land: fn(f64) -> f64,
    storeys: Vec<Storey>,
    structure: Structure,
    /// Metres from and to where the map has only the land.
    gap: (f64, f64),
}

impl Course {
    fn length(&self) -> f64 {
        self.line.windows(2).map(|w| w[0].distance(w[1])).sum()
    }

    fn at(&self, mut s: f64) -> (DVec2, DVec2) {
        for w in self.line.windows(2) {
            let d = w[1] - w[0];
            if s <= d.length() { return (w[0] + d.normalize() * s, d.normalize()); }
            s -= d.length();
        }
        let n = self.line.len();
        (self.line[n - 1], (self.line[n - 1] - self.line[n - 2]).normalize())
    }

    /// Metres along to the nearest place on it, and how far that is.
    fn nearest(&self, p: DVec2) -> (f64, f64) {
        let (mut best, mut before) = ((0., f64::INFINITY), 0.);
        for w in self.line.windows(2) {
            let d = w[1] - w[0];
            let t = ((p - w[0]).dot(d) / d.length_squared()).clamp(0., 1.);
            let away = p.distance(w[0] + d * t);
            if away < best.1 { best = (before + t * d.length(), away); }
            before += d.length();
        }
        best
    }

    /// The surface that is everywhere, and another one some places have.
    fn surfaces(&self, p: DVec2) -> (f64, Option<f64>) {
        let (s, away) = self.nearest(p);
        if (self.gap.0..self.gap.1).contains(&s) { return ((self.land)(s), None); }
        let second = self.storeys.iter().find(|x| (x.0..x.1).contains(&s) && away < 40.).map(|x| (self.road)(s) + x.2);
        (if away < HALF + 1.5 { (self.road)(s) } else { (self.land)(s) }, second)
    }

    fn store(&self) -> map_runtime::Memory {
        let top = TileId::containing(START.0, START.1, 12);
        let place = |id: TileId, u: f64, v: f64| DVec2::from(local_position(START, id.at(u, v)));
        let tile = |id: TileId| {
            let middle = place(id, 0.5, 0.5);
            let near = self.line.windows(2).any(|w| { let m = (w[0] + w[1]) / 2.; m.distance(middle) < w[0].distance(w[1]) / 2. + 330. });
            let n = if id.z == 16 && near { 160 } else { 1 };
            let mut meshes = vec![];
            for (second, material) in [(false, Material::Asphalt), (true, Material::Asphalt), (false, Material::Grass)] {
                let mut t = Triangles { vertices: vec![], indices: vec![], runs: vec![] };
                for (i, j) in (0..n).flat_map(|j| (0..n).map(move |i| (i, j))) {
                    let (s, away) = self.nearest(place(id, (f64::from(i) + 0.5) / f64::from(n), (f64::from(j) + 0.5) / f64::from(n)));
                    let paved = away < HALF + 1.5 && !(self.gap.0..self.gap.1).contains(&s);
                    if !second && paved != (material == Material::Asphalt) { continue; }
                    let corners = [(i, j + 1), (i + 1, j + 1), (i + 1, j), (i, j)].map(|(i, j)| {
                        let (u, v) = (f64::from(i) / f64::from(n), f64::from(j) / f64::from(n));
                        let (first, other) = self.surfaces(place(id, u, v));
                        let h = if second { other } else { Some(first) };
                        h.map(|h| Vertex { at: [u * RENDER_EXTENT, v * RENDER_EXTENT, (400. + h) * 1000.].map(|v| v.round() as i32), uv: [0; 2] })
                    });
                    let [Some(a), Some(b), Some(c), Some(d)] = corners else { continue };
                    let first = t.vertices.len() as u32;
                    t.vertices.extend([a, b, c, d]);
                    t.indices.extend([0, 1, 2, 0, 2, 3].map(|k| first + k));
                }
                if t.vertices.is_empty() { continue; }
                t.runs = vec![Run { vertices: t.vertices.len() as u32, ..Default::default() }];
                meshes.push(t.encode(material));
            }
            RenderTile { z: id.z.into(), x: id.x, y: id.y, base_cm: 0, meshes, instances: vec![] }
        };
        let semantic = |id: TileId| {
            let corner = [0., 1.].map(|v| place(id, v, 1. - v));
            // Cut where the structure changes, as the map does.
            let mut cuts: Vec<f64> = std::iter::once(0.).chain(self.storeys.iter().flat_map(|s| [s.0, s.1])).chain([self.length()]).collect();
            cuts.dedup();
            let roads = cuts.windows(2).filter(|c| c[1] - c[0] > 0.1).map(|c| {
                let steps = ((c[1] - c[0]) / 6.).ceil();
                let points = (0..=steps as i32).map(|k| {
                    let p = (self.at(c[0] + (c[1] - c[0]) * f64::from(k) / steps).0 - corner[0]) / (corner[1] - corner[0]);
                    [p.x, 1. - p.y].map(|v| (v * SEMANTIC_EXTENT).round() as i32)
                });
                let on = self.storeys.iter().any(|s| s.0 == c[0]);
                proto::Road { line: Some(proto::Line::new(points)), class: "residential".into(), width_cm: (HALF * 200.) as u32, structure: if on { self.structure } else { Structure::Ground }.into(), ..Default::default() }
            }).collect();
            SemanticTile { x: id.x, y: id.y, roads, ..Default::default() }
        };
        let units: Vec<TileId> = top.descendants(14).collect();
        let fine: Vec<TileId> = units.iter().filter(|u| place(**u, 0.5, 0.5).length() < 2300.).flat_map(|u| u.descendants(16)).collect();
        map_runtime::fixture::store(std::iter::once(top).chain(units.iter().copied()).chain(fine).map(tile), units.iter().copied().map(semantic))
    }

    /// At 10 m/s in the right lane, with GPS `off` by so much and lost below ground.
    fn log(&self, off: DVec2) -> Log {
        let mut log = Log::default();
        let end = self.length() - 5.;
        let mut i = 0;
        while f64::from(i) < end {
            let (s, t) = (f64::from(i), f64::from(i) / 10.);
            let (p, along) = self.at(s);
            let p = p + DVec2::new(along.y, -along.x) * 1.6;
            let heading = along.y.atan2(along.x);
            add_pose(&mut log.poses, t, 1, p.x as f32, p.y as f32, heading as f32);
            let below = self.storeys.iter().any(|x| x.2 > 0. && (x.0..x.1).contains(&s));
            if i % 5 == 0 && !below {
                let (lat, lon) = geographic(START, p.x + off.x + along.x * 1.2, p.y + off.y + along.y * 1.2);
                add_fix(&mut log.route, t, lat, lon, heading as f32);
            }
            log.speed.push(t, 36.);
            i += 1;
        }
        log.duration = f64::from(i) / 10.;
        log
    }

    /// Plays it and compares where the car stands with where it was.
    #[track_caller]
    fn check(self, off: DVec2, sought: &[f64]) {
        let mut stage = Stage::new(self.log(off), looks()[0]);
        stage.lay(self.store());
        let look = |stage: &Stage, t: f64, settled: bool| {
            let r = stage.scene.renderer();
            assert!(r.mapped(), "no map at {t} s");
            let (lat, lon, height) = r.world.as_ref().unwrap().standing().unwrap();
            let (p, along) = self.at(t * 10.);
            let miss = DVec2::from(local_position(START, (lat, lon))) - p - DVec2::new(along.y, -along.x) * 1.6;
            let up = height - 400. - (self.road)(t * 10.);
            assert!(up.abs() < 1.2, "{up:.1} m too high at {t} s, {miss:.1} off");
            let side = r.lift.grade.tilt()[2][1];
            assert!(side.abs() < 0.15, "leans by {side:.2} at {t} s");
            // Along a straight road nothing says how far, and a bend shows it.
            let aside = miss.dot(DVec2::new(along.y, -along.x));
            assert!(!settled || aside.abs() < if self.line.len() > 2 { 2. } else { 0.8 }, "{aside:.1} m to the right at {t} s");
        };
        stage.rest(4.);
        let last = self.length() / 10. - 2.;
        let mut t = 4.;
        while t < last {
            for i in 0..15 {
                stage.frame(t + f64::from(i) / 15., true);
                assert!(stage.scene.renderer().mapped(), "the map went at {t} s");
            }
            t += 1.;
            look(&stage, t - 1. / 15., t > 12.);
        }
        for t in sought {
            stage.rest(*t);
            look(&stage, *t, *t > 12.);
        }
    }
}

fn straight(length: f64) -> Vec<DVec2> {
    // Not along the axes.
    vec![DVec2::ZERO, DVec2::new(0.42, 0.9).normalize() * length]
}

#[test]
fn up_a_steep_road() {
    Course { line: straight(420.), road: |s| 0.14 * (s - 60.).clamp(0., 260.), land: |s| 0.14 * (s - 60.).clamp(0., 260.) + 0.3, storeys: vec![], structure: Structure::Ground, gap: NONE }
        .check(DVec2::new(3., -4.), &[25.]);
}

#[test]
fn below_the_railway() {
    fn ramp(s: f64) -> f64 { -5.6 * (1. - ((s - 200.).abs() - 18.).max(0.) / 60.).max(0.) }
    // Mapped as a tunnel, or only the tracks as a bridge.
    for structure in [Structure::Tunnel, Structure::Ground] {
        Course { line: straight(420.), road: ramp, land: |_| 0., storeys: vec![(185., 215., 5.6)], structure, gap: NONE }.check(DVec2::new(-3., 3.5), &[20., 8., 19.]);
    }
}

#[test]
fn beside_a_ramp_by_gps_alone() {
    // Up on the street, by GPS, while the road goes down.
    Course { line: straight(420.), road: |s| -0.09 * (s - 80.).clamp(0., 80.), land: |_| 0., storeys: vec![], structure: Structure::Ground, gap: NONE }
        .check(DVec2::new(6., -2.8), &[15., 22.]);
}

#[test]
fn over_a_street_on_a_bridge() {
    Course { line: straight(420.), road: |_| 0., land: |_| 0., storeys: vec![(190., 214., -6.)], structure: Structure::Bridge, gap: NONE }.check(DVec2::new(4., 2.), &[20.2]);
}

#[test]
fn through_a_long_tunnel() {
    Course { line: straight(720.), road: |s| 0.03 * s, land: |s| 0.03 * s + 0.2, storeys: vec![(150., 560., 24.)], structure: Structure::Tunnel, gap: NONE }.check(DVec2::new(2., -3.), &[40., 30.]);
}

#[test]
fn around_a_roundabout() {
    let ring = |a: i32| DVec2::new(0., 200.) + DVec2::from_angle(f64::from(a).to_radians()) * 15.;
    let mut line = vec![DVec2::ZERO, DVec2::new(0., 150.), ring(-68)];
    line.extend((-4..=9).map(|k| ring(k * 15)));
    line.extend([DVec2::new(-30., 238.), DVec2::new(-160., 330.)]);
    Course { line, road: |s| 0.04 * s, land: |s| 0.04 * s, storeys: vec![], structure: Structure::Ground, gap: NONE }.check(DVec2::new(3., 3.), &[]);
}

#[test]
fn a_road_that_the_map_lacks_belongs_to_the_older_look() {
    // Under a hill whose tunnel nobody dug, then just a meadow.
    for structure in [Structure::Tunnel, Structure::Ground] {
        let course = Course {
            line: straight(520.), road: |_| 0., land: |s| if (150. ..350.).contains(&s) { 12. } else { 0.1 },
            storeys: if structure == Structure::Tunnel { vec![(150., 350., 12.)] } else { vec![] }, structure, gap: (150., 350.),
        };
        let mut stage = Stage::new(course.log(DVec2::new(2., 1.)), looks()[0]);
        stage.lay(course.store());
        stage.rest(8.);
        assert!(stage.scene.renderer().mapped());
        for i in 8 * 12..46 * 12 {
            stage.frame(f64::from(i) / 12., true);
            let (s, mapped) = (f64::from(i) / 1.2, stage.scene.renderer().mapped());
            assert!(mapped || s > 150., "went at {s} m");
            assert!(!mapped || !(190. ..345.).contains(&s), "in the meadow at {s} m");
            assert!(mapped || s < 400., "not back at {s} m");
        }
        stage.rest(27.);
        assert!(!stage.scene.renderer().mapped());
    }
}
