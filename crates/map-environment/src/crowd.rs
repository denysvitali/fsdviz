//! What stands where already, so that nothing else does.
use crate::index::Points;
use map_core::{Model, Prop, P};

/// The room something takes, by radius.
fn girth(p: &Prop) -> f64 {
    match p.model {
        Model::TreeBroadleaf | Model::TreeConifer | Model::TreePalm => 0.4,
        Model::Shrub | Model::Fountain | Model::BusShelter | Model::Bench | Model::BicycleRack | Model::Kiosk | Model::StreetCabinet => p.width / 2.,
        Model::CafeSet => 1.35,
        Model::CafeTable => 0.75,
        Model::Bicycle => 0.3,
        Model::AdvertisingColumn => 0.75,
        Model::TreeGrate | Model::TreePit | Model::LampSuspended | Model::Drain | Model::Manhole => 0.,
        _ => 0.25,
    }
}

const LARGEST: f64 = 3.2;

#[derive(Default)]
pub struct Crowd {
    pub all: Vec<Prop>,
    /// With their radii in centimetres.
    places: Points,
}

impl Crowd {
    pub fn new(all: Vec<Prop>) -> Self {
        let mut out = Self::default();
        for p in all { out.add(p); }
        out
    }

    pub fn add(&mut self, p: Prop) {
        self.places.push(p.at, (girth(&p) * 100.) as u32);
        self.all.push(p);
    }

    /// Whether nothing is within `r` of a place.
    pub fn room(&self, p: P, r: f64) -> bool {
        self.places.within(p, r + LARGEST).all(|(q, own)| own == 0 || q.distance(p) >= r + f64::from(own) / 100.)
    }

    pub fn try_add(&mut self, p: Prop) -> bool {
        let free = self.room(p.at, girth(&p));
        if free { self.add(p); }
        free
    }
}
