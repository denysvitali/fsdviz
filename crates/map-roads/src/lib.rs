//! From tagged ways to surfaces a car could stand on.
mod decks;
mod galleries;
mod grade;
mod graph;
pub mod index;
mod sites;
mod surfaces;
mod tags;
mod tolls;

pub use galleries::{Galleries, Shelter, ShelterSection};
use map_core::{Ground, Inputs, Roads, Structure};
pub use tags::{drivable, width_limit};

pub fn build(inputs: &Inputs) -> (Roads, Ground) {
    let bare = Ground::new(&inputs.frame, &inputs.terrain);
    let mut net = graph::build(inputs);
    let mut out = Roads::default();
    tolls::measure(inputs, &mut net, &mut out);
    let mut profile = grade::Profile::new(&net, inputs, &bare);
    profile.toll_banks(&net, &out);
    out.shared_bores = decks::shared_bores(inputs, &net);
    let (decks, mut ground) = decks::build(inputs, &mut net, &mut profile, &bare, &out.shared_bores, &mut out.notes);
    out.decks = decks;
    let sites = sites::build(inputs, &net);
    surfaces::build(inputs, &net, &sites, &mut out);
    profile.widen(&mut ground, &out.asphalt);
    grade::cycle_paths(inputs, &out.asphalt, &mut ground);
    for road in net.roads.iter_mut().filter(|r| r.structure == Structure::Ground) { road.heights = road.line.iter().map(|&p| ground.floor(p)).collect(); }
    out.sites = sites;
    out.roads = net.roads;
    (out, ground)
}
