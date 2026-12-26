//! Decodes parking scans off the frame, for the diagnostic views and the
//! paint memory: in the browser on its workers, natively on a thread.
use crate::analysis::parking::{feed::Shot, tracer::Trace};
use crate::analysis::pose::{crosses_pose_gap, interpolate, relative, with_poses};
use crate::analysis::route::route_index;
use crate::log::model::{Log, Parking as Keyframe};
use crate::render::frame::Frame;
use glam::{Mat4, Vec3};

#[cfg(feature = "native")]
mod native;
#[cfg(target_arch = "wasm32")]
mod web;

#[cfg(feature = "native")]
pub(super) use self::native::Decoder;
#[cfg(target_arch = "wasm32")]
pub(super) use self::web::Decoder;

/// Raw scans show for this long.
const RAW_LIFE: f64 = 0.5;

// Blob offsets are local to one history window. Use the recording
// clock and keyframe ID to find a decoded scan in the overlap.
#[derive(Clone, Copy, PartialEq)]
pub(super) struct ScanKey {
    time: f64,
    id: u32,
    pub volume: bool,
}

impl ScanKey {
    pub fn at(log: &Log, now: f64, volume: bool) -> Option<Self> {
        // Only the height slices need time to join the surface packet.
        let i = log.parking.index_at(if volume { now - 0.1 } else { now })?;
        let time = log.parking.time(i);
        (now - time < RAW_LIFE).then_some(Self { time, id: log.parking.value(i).id, volume })
    }

    fn frame(self, log: &Log) -> Option<&Keyframe> {
        let i = log.parking.index_at(self.time)?;
        let frame = log.parking.value(i);
        (log.parking.time(i) == self.time && frame.id == self.id).then_some(frame)
    }

    /// The recorded plane, moved with the car since the scan.
    pub fn place<'a>(self, f: &'a Frame) -> Option<(&'a Keyframe, Mat4)> {
        let log = f.log;
        let frame = self.frame(log)?;
        let age = f.time - self.time;
        let origin = with_poses!(f.poses, p => {
            if !(0.0..RAW_LIFE).contains(&age) || crosses_pose_gap(p, route_index(p, self.time), route_index(p, f.time)) {
                return None;
            }
            interpolate(p, self.time)
        });
        // Without motion, never drag a stale mask along.
        if (origin.is_none() || f.pose.is_none()) && age > 0.1 { return None; }
        // The volume keeps its own grid while stepping through a stop.
        let r = if self.volume { Default::default() } else { relative(origin.as_ref(), f.pose.as_ref()) };
        let shift = Mat4::from_translation(Vec3::new(r.dx as f32, 0., r.dz as f32)) * Mat4::from_rotation_y(r.s.atan2(r.c) as f32);
        let key = Mat4::from_translation(Vec3::new(-frame.pose.y as f32, 0., -frame.pose.x as f32)) * Mat4::from_rotation_y(frame.pose.angle as f32);
        Some((frame, shift * key))
    }
}

/// What the decoder is asked for.
pub(super) enum Want {
    /// The latest scan as recorded.
    Raw(ScanKey),
    /// The next scans of the memory, and whether to start over.
    Fold(bool, Vec<Shot>),
}

pub(super) enum Done {
    Raw(Raw),
    Trace(Trace),
}

/// A decoded scan for the diagnostic views.
pub(super) struct Raw {
    pub key: ScanKey,
    pub mask: Option<Vec<u8>>,
    /// Voxel centres (keyframe frame) and linear colours.
    pub voxels: Vec<(Vec3, [f32; 3])>,
}
