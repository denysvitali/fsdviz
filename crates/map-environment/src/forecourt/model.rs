//! Painted sheet metal, dark reveals, blank display glass and a stowed
//! hose or lead. No station branding, pricing, grades or status indications.
use super::{Device, Kind};
use crate::tags::{colour, plausible};
use map_core::{Material, Platform, Polygon, P};

const SHELL: u32 = 0xe1e3df;
const GRAPHITE: u32 = 0x30393e;
const DISPLAY: u32 = 0x58717c;
const RUBBER: u32 = 0x232629;

pub(super) fn draw(out: &mut Vec<Platform>, d: &Device, front: P, [foot, base]: [f64; 2]) {
    let paint = d.f.tag("colour").and_then(colour).map_or(SHELL, plausible);
    let (x, y) = (-front.perp() * d.size.x, front * d.size.y);
    // Widths and heights as fractions of the device's envelope. The
    // plinth extends below the low corner on gently sloping ground.
    let mut part = |[u, v, w, depth]: [f64; 4], [lo, hi]: [f64; 2], rgb: u32, bevel: bool| {
        let p = d.at + x * u + y * v;
        let (a, b) = (x * (w / 2.), y * (depth / 2.));
        let polygon = if bevel {
            let (i, j) = (a * 0.9, b * 0.82);
            Polygon::new(vec![vec![p - i - b, p + i - b, p + a - j, p + a + j, p + i + b, p - i + b, p - a + j, p - a - j]])
        } else {
            Polygon::quad([p - a - b, p + a - b, p + a + b, p - a + b])
        };
        out.push(Platform {
            id: d.f.id, polygon, material: Material::Metal, rgb,
            bottom: if lo == 0. { foot } else { base + d.height * lo },
            top: base + d.height * hi, piles: None,
        });
    };

    part([0., 0., 0.84, 0.92], [0., 0.07], GRAPHITE, true);
    if d.kind == Kind::Pump {
        part([0., 0., 0.74, 0.84], [0.07, 0.45], paint, true);
        part([0., 0., 0.78, 0.88], [0.45, 0.72], GRAPHITE, true);
        part([0., 0., 0.91, 0.96], [0.91, 0.94], GRAPHITE, false);
        part([0., 0., 1., 1.], [0.94, 1.], paint, true);
        for sign in [-1., 1.] {
            part([0., sign * 0.465, 0.42, 0.07], [0.55, 0.67], DISPLAY, false);
            part([sign * 0.335, 0., 0.09, 0.65], [0.72, 0.91], paint, false);
        }
    } else {
        part([0., 0., 0.8, 0.8], [0.07, 0.92], paint, true);
        part([0., 0., 0.81, 0.82], [0.92, 0.95], 0x308a92, true);
        part([0., 0., 0.84, 0.88], [0.95, 1.], paint, true);
        part([0., 0.415, 0.56, 0.07], [0.55, 0.86], GRAPHITE, false);
        part([0., 0.46, 0.4, 0.08], [0.66, 0.8], DISPLAY, false);
        part([0., 0.42, 0.21, 0.1], [0.44, 0.51], GRAPHITE, false);
    }
    if d.cable || d.kind == Kind::Pump {
        let (top, side) = if d.kind == Kind::Pump { (0.91, -1.) } else { (0.89, 1.) };
        // Strain relief at the back, a hanging loop and the grip docked
        // at the front. Even on the smallest post the lead survives the
        // detail tile's coordinate rounding.
        part([side * 0.425, -0.26, 0.11, 0.15], [top - 0.06, top], GRAPHITE, false);
        part([side * 0.46, -0.26, 0.06, 0.1], [0.22, top - 0.06], RUBBER, false);
        part([side * 0.46, 0., 0.06, 0.44], [0.17, 0.195], RUBBER, false);
        for sign in [-1., 1.] {
            part([side * 0.46, sign * 0.215, 0.06, 0.17], [0.195, 0.22], RUBBER, false);
        }
        part([side * 0.46, 0.26, 0.06, 0.1], [0.22, 0.46], RUBBER, false);
        part([side * 0.455, 0.26, 0.09, 0.16], [0.46, 0.55], GRAPHITE, true);
        part([side * 0.41, 0.26, 0.17, 0.21], [0.55, 0.6], 0x626b70, true);
    }
}
