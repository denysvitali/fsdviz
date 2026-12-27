//! What a country paints. These are the usual cases of its regulations:
//! where a photo shows something else, the photo wins.
use map_core::{Country, Material, Road};

pub fn zebra_ink(country: Country) -> Material {
    if country == Country::CH { Material::PaintYellow } else { Material::PaintWhite }
}

pub fn cycle_ink(country: Country) -> Material {
    zebra_ink(country)
}

pub fn bus_ink(country: Country) -> Material {
    if [Country::CH, Country::IT, Country::SI].contains(&country) { Material::PaintYellow } else { Material::PaintWhite }
}

pub fn fast(road: &Road) -> bool {
    road.class.starts_with("motorway") || road.class.starts_with("trunk")
}

/// Paint and gap of the line between lanes, metres.
pub fn dash(country: Country, road: &Road) -> [f64; 2] {
    let motorway = road.class.starts_with("motorway") || fast(road) && road.speed >= 90;
    let town = road.speed <= 50;
    match country {
        // IISR 7: T1.
        Country::FR => [3., 10.],
        // Regolamento CdS 138.
        Country::IT if motorway => [4.5, 7.5],
        Country::IT if town => [3., 3.],
        Country::IT => [3., 4.5],
        _ if motorway => [6., 12.],
        // RMS-1.
        Country::DE if !town => [4., 8.],
        _ => [3., 6.],
    }
}

pub fn line_width(road: &Road) -> f64 {
    if fast(road) { 0.2 } else { 0.14 }
}

/// Teeth across the lane where one gives way, or else a broken line.
pub fn teeth(country: Country) -> bool {
    ![Country::DE, Country::AT, Country::FR].contains(&country)
}

/// Too small to interrupt the paint of a street it meets.
pub fn access(road: &Road) -> bool {
    matches!(road.class.as_str(), "service" | "track") || road.unpaved
}
