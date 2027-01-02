//! Pure scene reconstruction from a decoded log.
pub mod route;
pub mod pose;
pub mod geometry;
pub mod geo;
pub mod autopilot;
pub mod journey;
pub mod forecast;
pub mod velocity;
pub mod manoeuvre;
pub mod ride;
pub mod heading;
pub mod track_motion;
mod settle;
pub mod continuity;
pub mod terrain;
pub mod trails;
pub mod traffic_body;
pub mod footprints;
pub mod settlement;
pub mod indoor;
pub mod terrain_window;
pub mod distant_road;
pub mod relief;
pub mod meadow;
pub mod road_paint;
pub mod markings;
pub mod smoothing;
pub mod lane_field;
pub mod lane_fit;
pub mod lane_history;
pub mod lane_strokes;
pub mod line_class;
pub mod crossings;
#[cfg(any(test, target_arch = "wasm32", feature = "native"))]
pub(crate) mod junction_paint;
pub mod signal_map;
pub mod signals;
pub mod signs;
pub mod obstacles;
pub mod open_road;
pub mod landmark_hold;
pub mod loose;
pub mod barriers;
pub mod guard_rail;
pub mod parking;
pub mod parking_objects;
pub mod celestial;
pub mod weather;
pub mod clearance;
pub mod annotations;
pub mod town;
pub mod surface;
pub mod valley;
pub mod hamlet;
pub mod road_view;
#[cfg(test)]
mod paint_parity;
pub mod read_ahead;
pub mod scan_worker;
#[cfg(test)]
mod drive_parity;
#[cfg(test)]
mod road_parity;
pub mod world;

#[cfg(all(feature = "native", feature = "capture"))]
pub(crate) mod audit_curbs;
#[cfg(all(feature = "native", feature = "capture"))]
pub(crate) mod audit_geo;
