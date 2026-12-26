//! Where the camera looks this frame: at a chased track, along the road, or
//! as the Director and Roadside choose per replay time.
use super::Moment;
use crate::analysis::clearance::park_view;
use crate::analysis::pose::{with_poses, Poses};
use crate::analysis::ride;
use crate::analysis::route::{local_position, route_index, Pose};
use crate::log::model::{Log, Track};
use crate::render::camera::junction::{JunctionView, Lookout, Place};
use crate::render::camera::shots::{self, GroundPose, Relative, TrackBox};
use crate::render::camera::View;
use crate::render::frame::Toggle;
use crate::render::layers::bridges::Overhead;
use crate::render::layers::street_map::junctions::Near;
use crate::render::renderer::Renderer;
use glam::{Affine2, Vec2, Vec4Swizzles};

/// shots.rs's view of the log for the Director (director.ts).
struct Director<'a> {
    log: &'a Log,
    poses: Poses<'a>,
}

fn heading_from<P: Pose>(route: &[P], from: f64, t: f64) -> Option<f64> {
    let start = route_index(route, from)?;
    let mut cursor = start;
    let next = route_index(route, t)?;
    while cursor < next && !route[cursor + 1].gap() {
        cursor += 1;
    }
    let fix = &route[cursor];
    (cursor == next && t - fix.time() < 0.5 && fix.heading().is_finite()).then(|| fix.heading())
}

impl shots::Drive for Director<'_> {
    fn duration(&self) -> f64 {
        self.log.duration
    }
    fn speed(&self, t: f64) -> Option<f64> {
        self.log.speed.sample(t).map(|&v| f64::from(v))
    }
    fn heading(&self, from: f64, t: f64) -> Option<f64> {
        with_poses!(self.poses, p => heading_from(p, from, t))
    }
}

fn ground(p: &impl Pose) -> GroundPose {
    GroundPose { east: p.east(), north: p.north(), heading: p.heading() }
}

/// The Roadside camera's anchor pose for `pose` at index `index`.
fn roadside_anchor<P: Pose>(route: &[P], index: usize) -> GroundPose {
    let i = shots::roadside_anchor(|i| route[i].meters(), |i| route[i].gap(), index);
    ground(&route[i])
}

/// The junctions around the car, gathered anew when it has moved on or the
/// map has changed, and what the camera makes of them.
#[derive(Default)]
pub(super) struct Junctions {
    near: Near,
    /// What `near` is about (latitude, longitude), and made of.
    anchor: (f64, f64),
    sources: Option<[u64; 2]>,
    lookout: Lookout,
}

impl Junctions {
    /// Metres the car gets from the anchor.
    const MOVE: f32 = 90.;

    fn view(&mut self, r: &mut Renderer, m: &Moment) -> JunctionView {
        let Moment { frame: f, log, poses, pose, .. } = *m;
        let none = JunctionView::default();
        // Without a map there is nothing to say where one is.
        let Some(pose) = pose.filter(|p| !p.gap && p.heading.is_finite()) else { return none };
        let map = &r.street_map;
        let Some(geo) = r.scenery.geo(&log.route, poses, Some(&pose), f.time).filter(|geo| geo.presence > 0.5 && map.anchor().is_some()) else {
            return none;
        };
        let sources = [map.known, map.overhead.version];
        if self.sources != Some(sources) || geo.to_scene(self.anchor.0, self.anchor.1).length() > Self::MOVE {
            // The same junctions from elsewhere are no news.
            let version = self.near.version + u64::from(self.sources != Some(sources));
            (self.anchor, self.sources) = (geo.car(), Some(sources));
            let [above, _] = map.overhead.about(self.anchor);
            self.near = Near::gather(map.networks().map(|t| {
                let (east, north) = local_position(self.anchor, t.id.center());
                (Vec2::new(east as f32, north as f32), &*t.network)
            }), |a, b| Overhead::holds(&above, a, b));
            self.near.version = version;
        }
        let to_scene = geo.enu_to_scene(self.anchor);
        let to_map = Affine2::from_cols(to_scene.x_axis.xz(), to_scene.y_axis.xz(), to_scene.w_axis.xz()).inverse();
        let speed = |t: f64| log.speed.sample(t).map_or(0., |v| v.abs());
        let camera = &r.camera;
        with_poses!(poses, route => self.lookout.at(f.time, route, speed, &self.near, &Place { pose, to_map }, |points, aim| camera.fit(points, aim)))
    }
}

/// Aims at `target`, else as the view asks. `chased` is the track it followed
/// last frame. Returns the view in use.
pub(super) fn aim(r: &mut Renderer, m: &Moment, target: Option<&Track>, chased: &mut Option<u32>, ahead: &mut Junctions, body_z: f32) -> View {
    let Moment { frame: f, log, poses, pose, sampling, raw, now } = *m;
    if chased.is_some() && target.is_none() {
        let view = r.camera.view();
        if r.live.is_some() {
            r.reset_live();
        } else {
            r.set_view(view);
        }
    }
    let view = r.camera.view();
    r.camera.set_center_z(if target.is_some() { 0. } else { body_z });
    let moved = match target {
        Some(o) => {
            let changed = *chased != Some(u32::from(o.id));
            let shot = shots::chase(&TrackBox { x: o.x, y: o.y, yaw: o.yaw, length: o.length, height: o.height });
            if changed {
                r.camera.aim(f64::NAN, |_| Some(shot));
            }
            r.camera.aim(f.time, |_| Some(shot))
        }
        None if view == View::Director => {
            r.camera.aim(f.time, |lens| Some(shots::director(&Director { log, poses }, f.time, lens.aspect)))
        }
        None if view == View::Roadside => r.camera.aim(f.time, |lens| {
            let (pose, index) = (pose?, with_poses!(poses, p => route_index(p, f.time))?);
            let anchor = with_poses!(poses, p => roadside_anchor(p, index));
            anchor.heading.is_finite().then(|| {
                let mut rel = Relative::between(ground(&pose), anchor);
                // Pan towards the body without moving the roadside site.
                rel.dz -= body_z;
                shots::roadside(rel, lens.aspect)
            })
        }),
        None => false,
    };
    let park = if r.live.is_some() && target.is_none() && f.layers.has(Toggle::ParkAssist) {
        park_view(log, f.time)
    } else {
        Default::default()
    };
    let moved = r.camera.frame_park(park) || moved;
    let junction = if r.live.is_some() && view == View::Follow && target.is_none() && !f.reduced_motion {
        ahead.view(r, m)
    } else {
        Default::default()
    };
    let moved = r.camera.frame_junction(junction) || moved;
    let lean = if matches!(view, View::Follow | View::Chase) && target.is_none() {
        let into = if f.reduced_motion { 0. } else { ride::lean(log, f.time) * (1. - park.lift) };
        match (poses, pose) {
            (Poses::Local(route), Some(p)) if !raw => into + ride::damping(route, p, sampling, f.time),
            _ => into,
        }
    } else { 0. };
    let moved = r.camera.lean(lean) || moved;
    let moved = r.camera.catch_up(now) || moved;
    let heading = pose.filter(|p| !f.live_edge && !p.gap && target.is_none()
        && matches!(view, View::Follow | View::Chase | View::Wide | View::Overhead | View::Orbit)).map(|p| p.heading);
    let map_rotation = if heading.is_some() && f.layers.render_mode().uses_map() {
        r.scenery.geo(&log.route, poses, pose.as_ref(), f.time)
            .filter(|geo| geo.quality > 0.5).map(|geo| geo.map_rotation())
    } else { None };
    let moved = r.camera.overview(f.time, heading, map_rotation) || moved;
    *chased = target.map(|o| u32::from(o.id));
    if moved {
        r.request_redraw();
    }
    view
}
