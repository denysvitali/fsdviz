//! A replay diagnostic. A disagreement between two visible estimates
//! says nothing about real clearance. Leave the recorded alerts, road
//! geometry and path alone and hatch the conflicting part of the plan.
use super::RibbonVertex;
use glam::{Mat4, Vec2, Vec4Swizzles};

const REACH: f32 = 16.;

/// A cross section of the actual strip, in the forecast's frame.
pub(super) struct Crossing {
    centre: Vec2,
    half: Vec2,
    at: f32,
}

pub(super) fn sections(strip: &[RibbonVertex], out: &mut Vec<Crossing>) {
    let add = |a: RibbonVertex, b: RibbonVertex| {
        let xz = |p: RibbonVertex| Vec2::new(p.position[0], p.position[2]);
        let (a, b, at) = (xz(a), xz(b), a.guide[1]);
        // Remove the pixel filter's extra width and ignore a graze
        // within the last few centimetres of either side.
        Crossing { centre: 0.5 * (a + b), half: (0.5 * 0.92 / 1.25) * (b - a), at }
    };
    if strip.is_empty() { return; }
    out.push(add(strip[0], strip[1]));
    for quad in strip.chunks_exact(6) {
        out.push(add(quad[2], quad[5]));
        if quad[2].guide[1] > REACH { break; }
    }
}

struct Panel {
    centre: Vec2,
    axis: Vec2,
    half: Vec2,
}

impl Panel {
    /// Separating axes of the wall rectangle and the bumper segment.
    fn crosses(&self, centre: Vec2, half: Vec2) -> bool {
        let d = centre - self.centre;
        let along = self.axis.dot(half).abs();
        let across = self.axis.perp_dot(half).abs();
        self.axis.dot(d).abs() < self.half.x + along
            && self.axis.perp_dot(d).abs() < self.half.y + across
            && half.perp_dot(d).abs() < self.half.x * across + self.half.y * along
    }
}

#[derive(Default)]
pub(crate) struct PlanCheck {
    walls: Vec<Panel>,
    pub(crate) overlap: Option<[f32; 2]>,
}

impl PlanCheck {
    pub(crate) fn clear(&mut self) {
        self.walls.clear();
        self.overlap = None;
    }

    /// Only upright wall bases that actually made the instance budget.
    /// Ignore caps and the inclined infill along the top.
    pub(crate) fn panel(&mut self, model: Mat4) {
        let centre = model.w_axis.xz();
        if model.y_axis.y < 0.3 || model.y_axis.xz().length_squared() > 1e-6 || centre.length_squared() > REACH * REACH { return; }
        let length = model.z_axis.xz();
        self.walls.push(Panel {
            centre, axis: length.normalize_or_zero(),
            half: 0.5 * Vec2::new(length.length(), model.x_axis.xz().length()),
        });
    }

    pub(super) fn compare(&mut self, sweep: &[Crossing], [c, s, x, z]: [f32; 4], advance: f32) -> Option<[f32; 2]> {
        self.overlap = None;
        if self.walls.is_empty() { return None; }
        let turn = Vec2::new(c, -s);
        let mut from = None;
        for p in sweep.iter().filter(|p| p.at >= advance) {
            let centre = turn.rotate(p.centre) + Vec2::new(x, z);
            let half = turn.rotate(p.half);
            if self.walls.iter().any(|w| w.crosses(centre, half)) {
                let start = *from.get_or_insert(p.at);
                // Require a continuous span. Never join unrelated hits
                // across a driveway, or flicker for one endpoint.
                if p.at - start >= 0.18 { self.overlap = Some([start, p.at]); }
            } else if self.overlap.is_some() {
                break;
            } else {
                from = None;
            }
        }
        self.overlap
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use super::super::{ribbon, ForecastPoint, Section};
    use glam::Vec3;

    #[test]
    fn only_the_conflicting_span_of_the_visible_plan_is_marked() {
        let mut check = PlanCheck::default();
        let panel = |x| Mat4::from_translation(Vec3::new(x, 0., -5.)) * Mat4::from_scale(Vec3::new(0.24, 1., 1.1));
        let place = [1., 0., 0., 0.];
        let path: Vec<_> = (0..31).map(|i| ForecastPoint { z: -0.1 * f64::from(i), ..Default::default() }).collect();
        let mut sweep = vec![];
        sections(&ribbon(&path, false, Section { half: 1., z: -3.5 }, &[]), &mut sweep);
        check.panel(panel(1.1));
        assert_eq!(check.compare(&sweep, place, 0.), None);
        check.panel(panel(-0.8));
        assert_eq!(check.compare(&sweep, place, 0.), Some([1., 2.]));
        assert_eq!(check.compare(&sweep, place, 1.89), None);
        assert_eq!(check.compare(&sweep, [0., 1., 0., 0.], 0.), None);
        check.clear();
        assert_eq!(check.compare(&sweep, place, 0.), None);
    }

    #[test]
    fn a_gap_and_two_brushes_are_not_a_continuous_crossing() {
        let mut check = PlanCheck::default();
        let place = [1., 0., 0., 0.];
        let bumper = |at| Crossing { centre: Vec2::new(0., at), half: Vec2::X, at };
        let sweep: Vec<_> = (1..=9).map(|i| bumper(i as f32 * 0.1)).collect();
        let box_at = |z, height, length| {
            Mat4::from_translation(Vec3::new(0.7, 0., z)) * Mat4::from_scale(Vec3::new(0.2, height, length))
        };
        check.panel(box_at(0.25, 1., 0.17));
        check.panel(box_at(0.75, 1., 0.17));
        check.panel(box_at(0.50, 0.09, 1.));
        assert_eq!(check.compare(&sweep, place, 0.), None);
        check.panel(box_at(0.5, 1., 0.32));
        assert_eq!(check.compare(&sweep, place, 0.), Some([0.2, 0.8]));
    }

    #[test]
    fn a_reversing_bumper_and_the_wall_use_the_same_scene_frame() {
        let mut check = PlanCheck::default();
        check.panel(Mat4::from_translation(Vec3::new(5., 0., 2.6))
            * Mat4::from_scale(Vec3::new(0.6, 0.7, 0.2)));
        let path: Vec<_> = (0..9).map(|i| ForecastPoint { z: 0.25 * f64::from(i), ..Default::default() }).collect();
        let mut sweep = vec![];
        sections(&ribbon(&path, false, Section { half: 0.9, z: 1. }, &[]), &mut sweep);
        assert_eq!(check.compare(&sweep, [0., 1., 3., 2.], 0.), Some([0.75, 1.25]));
        assert_eq!(check.compare(&sweep, [0., -1., 3., 2.], 0.), None);
    }
}
