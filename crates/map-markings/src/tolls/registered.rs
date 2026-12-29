//! At a rebuilt plaza the new passage positions supersede the temporary
//! roadworks in the imagery. Keep an edge either side of each island
//! across the concrete, then ease into the actual lanes on the asphalt.
use crate::{Canvas, Evidence, Ink, Marking, Material};
use map_core::{P, Polygon, TollFan, TollMerge};

const STRIPE: f64 = 0.16;
const GREEN: u32 = 0x398663;

/// The sides are vectors from the centre to the edges. Cut long runs
/// into pieces small enough for the canvas's local pavement clip.
fn strip(canvas: &mut Canvas, kind: Marking, rgb: u32, a: (P, P), b: (P, P)) {
    let ink = Ink { material: Material::PaintWhite, kind, evidence: Evidence::Inferred, confidence: 0., deck: None };
    let n = (a.0.distance(b.0) / crate::canvas::PIECE).ceil().max(1.) as u32;
    let mut start = a;
    for i in 1..=n {
        let t = f64::from(i) / f64::from(n);
        let end = (a.0.lerp(b.0, t), a.1.lerp(b.1, t));
        let shape = Polygon::quad([start.0 + start.1, end.0 + end.1, end.0 - end.1, start.0 - start.1]);
        canvas.tinted(ink, shape, 0., rgb);
        start = end;
    }
}

pub(super) fn paint(canvas: &mut Canvas, fan: &TollFan, join: TollMerge, incoming: bool, green: bool) {
    let offset = if incoming { -fan.approach[0] } else { fan.approach[1] };
    let across = fan.along.perp();
    let end = fan.centre + fan.along * offset;
    let normal = join.side.normalize();
    let pitch = 2. * join.side.length() / f64::from(join.lanes);
    let line = |d: f64| across * (fan.pitch * (f64::from(fan.channels) / 2. - d));
    let on_road = |d: f64| join.centre + join.side - normal * (pitch * d);

    // Keep the marked express lane on the driver's left. A green
    // approach says nothing about the current state of the signals.
    if incoming && green {
        let half = (0.5 * (fan.pitch - TollFan::ISLAND) - STRIPE - 0.07).min(1.55);
        let narrow = half.min(pitch / 2. - 0.3);
        strip(canvas, Marking::Hatch, GREEN, (end + line(0.5), across * half), (on_road(0.5), normal * narrow));
    }

    // Reserve one divider at the left where there is a dedicated lane.
    // Choose the other surviving dividers in order, without crossing
    // over a neighbour when a pair of payment lanes becomes one.
    let left = u32::from(green);
    let divider = |i: u32| {
        if i <= left { return i; }
        left + (f64::from((i - left) * (fan.channels - left)) / f64::from(join.lanes - left)).round() as u32
    };
    let half = STRIPE / 2.;
    let inset = 0.5 * TollFan::ISLAND + half;
    for k in 0..=fan.channels {
        let edge = k == 0 || k == fan.channels;
        let kind = if edge { Marking::Edge } else { Marking::Lane };
        let at = line(f64::from(k));
        let start = end + at;
        let i = (1..=join.lanes).find(|&i| k <= divider(i)).unwrap_or(join.lanes);
        let (a, b) = (divider(i - 1), divider(i));
        let t = f64::from(k - a) / f64::from(b - a);
        let far = on_road(f64::from(i - 1) + t);
        let finish = far + normal * if k == 0 { -0.22 } else if k == fan.channels { 0.22 } else { 0. };
        let narrow = (11. / start.distance(finish)).min(0.4);
        let neck = start.lerp(finish, narrow);
        let side = across.lerp(normal, narrow) * half;
        for sign in [-1., 1.] {
            if k == 0 && sign > 0. || k == fan.channels && sign < 0. { continue; }
            let shift = at + across * (sign * inset);
            let p = end + shift;
            strip(canvas, kind, 0, (fan.centre + shift, across * half), (p, across * half));
            strip(canvas, kind, 0, (p, across * half), (neck, side));
        }
        if edge || k == 1 && green {
            strip(canvas, kind, 0, (neck, side), (finish, normal * half));
            continue;
        }
        // Drop short guides before a merge opens into a through lane.
        let length = neck.distance(finish);
        let limit = if k == b { length } else { 0.35 * length };
        let sample = |s: f64| (neck.lerp(finish, s / length), side.lerp(normal * half, s / length));
        let mut s = 2.5;
        while s + 2.5 <= limit {
            strip(canvas, kind, 0, sample(s), sample(s + 2.5));
            s += 5.;
        }
    }
}
