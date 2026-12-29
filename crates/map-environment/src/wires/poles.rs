//! Local distribution lines, only between identified poles. A bend in a
//! line is not evidence of a pole, and a transmission tower is a different
//! structure altogether.
use crate::crowd::Crowd;
use crate::index::yaw;
use crate::tags::{hidden, length, one_of};
use crate::{prop, Site, CLEAR};
use map_core::{Evidence, Geometry, Model, Wire, WireBase, WireKind, P};
use std::collections::BTreeMap;

#[derive(Clone, Copy)]
struct Pole {
    at: P,
    top: f64,
    arm: P,
}

fn span(site: &Site, a: Pole, mut b: Pole, three: bool, out: &mut Vec<Wire>) {
    let length = a.at.distance(b.at);
    if !(3. ..=150.).contains(&length) { return; }
    if a.arm.dot(b.arm) < 0. { b.arm = -b.arm; }
    let n = (length / 8.).ceil() as u32;
    let sag = (length * 0.019).min(2.4);
    let mut wires = vec![];
    for &side in if three { &[-1., 0., 1.][..] } else { &[0.] } {
        let mut points = Vec::with_capacity(n as usize + 1);
        for i in 0..=n {
            let t = f64::from(i) / f64::from(n);
            let p = (a.at + a.arm * side).lerp(b.at + b.arm * side, t);
            let h = a.top + (b.top - a.top) * t - 4. * sag * t * (1. - t) - site.ground.floor(p);
            if h < 5.5 || site.built(p, 0.1, h) { return; }
            points.push((p, h));
        }
        let (line, heights) = points.into_iter().unzip();
        wires.push(Wire { line, heights, kind: WireKind::Cable, evidence: Evidence::Inferred, base: WireBase::Ground });
    }
    out.extend(wires);
}

pub(super) fn build(site: &Site, crowd: &mut Crowd, out: &mut Vec<Wire>) {
    let poles: BTreeMap<_, _> = site.inputs.features.iter()
        .filter(|f| matches!(f.geometry, Geometry::Point(_)) && f.is("power", "pole") && !hidden(f))
        .map(|f| (f.id.number(), length(f, "height").unwrap_or(11.5).clamp(6., 22.))).collect();
    if poles.is_empty() { return; }
    let mut placed = BTreeMap::new();
    for f in site.inputs.features.iter().filter(|f| one_of(f, "power", &["line", "minor_line"]) && !hidden(f)) {
        let Geometry::Line(nodes) = &f.geometry else { continue };
        let three = f.is("cables", "3");
        let mut last = None;
        for (i, &(id, at)) in nodes.iter().enumerate() {
            let Some(&height) = poles.get(&id) else { last = None; continue };
            if !site.owns_near(at) { last = None; continue; }
            let pole = if let Some(&pole) = placed.get(&id) { pole } else {
                if !site.free(at, CLEAR, 0.2, height) || !crowd.room(at, 0.3) { last = None; continue; }
                let axis = nodes[(i + 1).min(nodes.len() - 1)].1 - nodes[i.saturating_sub(1)].1;
                let arm = axis.normalize_or(P::Y).perp() * 1.25;
                crowd.add(prop(Model::Mast, at, yaw(arm), [height, 0.34], Evidence::Mapped));
                let top = site.ground.floor(at) + height - 0.25;
                if three {
                    let line = vec![at - arm * 1.08, at + arm * 1.08];
                    let heights = line.iter().map(|&p| top - site.ground.floor(p)).collect();
                    out.push(Wire { line, heights, kind: WireKind::Arm, evidence: Evidence::Inferred, base: WireBase::Ground });
                }
                let pole = Pole { at, top, arm };
                placed.insert(id, pole);
                pole
            };
            if let Some(a) = last { span(site, a, pole, three, out); }
            last = Some(pole);
        }
    }
}
