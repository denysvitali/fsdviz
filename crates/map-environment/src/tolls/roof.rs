//! Details recorded for a particular rebuilt plaza. Use only the record
//! the road builder matched to both banks under this roof.
use super::{feature, length, Axis, Parts, GRAPHITE};
use map_core::{Building, Evidence, Feature, Inputs, Material, Roads, Roof, Shape};

pub(super) fn record<'a>(inputs: &'a Inputs, roads: &Roads, b: &Building) -> Option<&'a Feature> {
    roads.toll_fans.iter().find_map(|fan| {
        let id = fan.register?;
        if b.polygon.contains(fan.centre) { feature(inputs, id) } else { None }
    })
}

pub(super) fn apply(b: &mut Building, mapped: &Feature, survey: &Feature, height_known: bool) {
    if !height_known {
        // Keep the underside and any clearance the roads require.
        if let Some(h) = length(survey, "height").filter(|&h| h >= b.min_height + b.roof_height + 0.55) {
            b.height = h;
            b.height_evidence = Evidence::Surveyed;
        }
    }
    if survey.is("building:material", "wood") && ["building:material", "building:colour", "colour"].iter().all(|key| mapped.tag(key).is_none()) {
        b.wall_rgb = GRAPHITE;
    }
}

/// Standard photovoltaic modules laid parallel to the long eave. Omit
/// incomplete panels at returns, light wells and adjoining structures.
/// The array layout is an estimate, including the maintenance aisles.
pub(super) fn array(parts: &mut Parts, b: &Building, roof: &Shape, top: f64, metre: f64) {
    if b.roof != Roof::Flat || b.roof_height > 0.01 { return; }
    let ring = &b.polygon.rings[0];
    let Some(edge) = ring.iter().zip(ring.iter().cycle().skip(1)).map(|(&a, &b)| b - a)
        .max_by(|a,b| a.length_squared().total_cmp(&b.length_squared())) else { return };
    let Some(across) = edge.try_normalize() else { return };
    let axis = Axis { centre: b.polygon.centroid(), unit: -across.perp() * metre };
    let half = ring.iter().map(|&p| across.dot(p - axis.centre).abs() / metre).fold(0., f64::max);
    let limit = (half / 1.18).ceil() as i32;
    let room = roof.buffer(-0.5 * metre);
    for row in [-3.25, -1.22, 1.22, 3.25] {
        for col in -limit..=limit {
            let module = axis.rect(row, f64::from(col) * 1.18, 1.95, 1.12);
            if Shape::from(module.clone()).minus(&room).is_empty() {
                parts.add(module, top, top + 0.095, Material::Metal, 0x20324a);
            }
        }
    }
}
