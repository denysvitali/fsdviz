//! What a building is for where its own tags don't say: the zone it stands
//! in, the shops in it and the parking beside it.
use super::{winds, Part, Plan};
use crate::scenery::mvt::ground::Surface;
use crate::scenery::mvt::overture::Use;

/// Smaller than these a building is not what the zone around it is for,
/// square metres. Works have offices and porters' lodges, too.
const HALL: f32 = 250.;
/// From here on, one with a shop or a car park is a store.
const STORE: f32 = 700.;
const PARKING: f32 = 15.;

struct Zone {
    surface: Surface,
    min: [f32; 2],
    max: [f32; 2],
    rings: std::ops::Range<usize>,
}

impl Zone {
    fn away(&self, p: &Part) -> f32 {
        let gap = |k: usize| (self.min[k] - p.max[k]).max(p.min[k] - self.max[k]).max(0.);
        gap(0).max(gap(1))
    }
}

/// `areas`: the footprints without courtyards.
pub fn guess(plan: &mut Plan, areas: &[f32]) {
    let zones: Vec<Zone> = plan.land.patches.iter().filter(|p| p.surface == Surface::Asphalt || p.surface.zone().is_some()).filter_map(|p| {
        let outer = plan.land.rings.get(p.rings.start)?;
        let (min, max) = super::bounds(&plan.land.points[outer.clone()]);
        Some(Zone { surface: p.surface, min, max, rings: p.rings.clone() })
    }).collect();
    for (i, &area) in areas.iter().enumerate() {
        let part = &plan.parts[i];
        if part.design.usage != Use::Unknown || part.min_height > 0. || area < HALL { continue; }
        let at = [0, 1].map(|k| (part.min[k] + part.max[k]) * 0.5);
        let within = |z: &&Zone| z.away(part) == 0. && {
            let mut rings = plan.land.rings[z.rings.clone()].iter().map(|r| winds(&plan.land.points[r.clone()], at));
            rings.next() == Some(true) && !rings.any(|hole| hole)
        };
        // Broad ones first: a park of shops inside a suburb wins.
        let zone = zones.iter().rev().filter(|z| z.surface != Surface::Asphalt).find(within).map(|z| z.surface);
        let store = area >= STORE && (plan.shops.iter().any(|&s| plan.inside(i as u32, s))
            || zones.iter().any(|z| z.surface == Surface::Asphalt && z.away(part) < PARKING) && zone != Some(Surface::Residential));
        plan.parts[i].design.usage = match zone {
            Some(Surface::Industrial) => Use::Industrial,
            Some(Surface::Commercial | Surface::Campus) => Use::Commercial,
            _ if store => Use::Commercial,
            _ => continue,
        };
    }
}

#[cfg(test)]
mod tests {
    use super::super::tests::plan_of;
    use super::*;
    use crate::scenery::mvt::ground::{Areas, Patch};

    /// A 30 by 30 m building on the land given as squares: (from, to, surface).
    fn used(land: &[(f32, f32, Surface)], shop: Option<[f32; 2]>) -> Use {
        let mut plan = plan_of(&[[0., 0.], [30., 0.], [30., 30.], [0., 30.]], 7.);
        plan.land = Areas::default();
        for &(from, to, surface) in land {
            let (p, r) = (plan.land.points.len(), plan.land.rings.len());
            plan.land.points.extend([[from, from], [to, from], [to, to], [from, to]]);
            plan.land.rings.push(p..p + 4);
            plan.land.patches.push(Patch { rings: r..r + 1, surface });
        }
        plan.shops.extend(shop);
        guess(&mut plan, &[900.]);
        plan.parts[0].design.usage
    }

    #[test]
    fn a_hall_is_what_its_zone_its_shops_and_its_parking_say() {
        use Surface::*;
        assert_eq!(used(&[], None), Use::Unknown);
        assert_eq!(used(&[(-99., 99., Residential)], None), Use::Unknown);
        assert_eq!(used(&[(-99., 99., Residential), (-9., 50., Industrial)], None), Use::Industrial);
        assert_eq!(used(&[(-99., 99., Commercial)], None), Use::Commercial);
        assert_eq!(used(&[(-99., 99., Residential)], Some([5., 5.])), Use::Commercial);
        assert_eq!((used(&[(40., 90., Asphalt)], None), used(&[(60., 90., Asphalt)], None)), (Use::Commercial, Use::Unknown));
        // Flats have parking, too.
        assert_eq!(used(&[(-99., 99., Residential), (40., 90., Asphalt)], None), Use::Unknown);
    }
}
