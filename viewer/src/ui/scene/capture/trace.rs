//! An optional, independent reader for the replay path. Decode only local
//! odometry in a small window ahead. No later record goes into live state.
use super::{record, Capture};
use crate::analysis::{forecast::driven, pose::{display_pose, Poses}, route::{add_pose, LocalPose}};
use crate::log::decode::{expand, root, vehicle_pose};
use wasm_bindgen::JsValue;

#[derive(Default)]
pub(super) struct Trace {
    poses: Vec<LocalPose>,
    scratch: Vec<u8>,
    // Remaining block count is a stable index as the main reader advances.
    left: usize,
    data: Vec<u8>,
    cursor: usize,
}

impl Capture {
    pub(super) async fn prepare_path(&mut self) -> Result<(), JsValue> {
        let Some(trace) = &mut self.trace else { return Ok(()); };
        let (last, origin) = {
            let log = self.live.drive.log();
            (log.poses.last().copied(), display_pose(&log, Poses::Local(&log.poses), log.duration, false))
        };
        let (Some(last), Some(origin)) = (last, origin) else {
            self.scene.renderer.borrow_mut().driven_path = Some(vec![]);
            return Ok(());
        };
        let blocks = self.blocks.as_slice();
        if trace.poses.is_empty() || trace.left > blocks.len() || trace.left == blocks.len() && trace.cursor < self.cursor {
            // Sparse capture or first sample. Start at the live cursor,
            // preserving the current origin even after a frame-ID reset.
            trace.poses.clear();
            trace.poses.push(last);
            trace.left = blocks.len();
            trace.cursor = self.cursor;
        } else {
            let count = trace.poses.partition_point(|p| p.time <= last.time);
            trace.poses.drain(..count.saturating_sub(1));
        }
        // At most one extra expanded block and a bounded pose vector,
        // even if timestamps stop advancing. Skip long forward seeks.
        let mut bytes = 0;
        while trace.poses.len() < 4096 && bytes < 16 << 20 {
            if trace.poses.last().is_some_and(|p| p.meters - origin.meters >= 40.) { break; }
            let data = if trace.left == blocks.len() { &self.data } else { &trace.data };
            if trace.cursor == data.len() {
                if trace.left == 0 { break; }
                trace.data = self.file.expand_block(blocks[blocks.len() - trace.left]).await?;
                trace.left -= 1;
                trace.cursor = 0;
                continue;
            }
            let r = record(&data[trace.cursor..])?;
            let time = r.time_ns.checked_sub(self.start).ok_or("Invalid pose timestamp")? as f64 / 1e9;
            if time > origin.time + 12. { break; }
            bytes += r.size();
            trace.cursor += r.size();
            let payload = expand(r.payload, &mut trace.scratch)?;
            if let Ok((_, t, 1)) = root(payload) {
                if let Some((frame, x, y, angle)) = vehicle_pose(&t, 11) {
                    add_pose(&mut trace.poses, time, frame, x, y, angle);
                }
            }
        }
        self.scene.renderer.borrow_mut().driven_path = Some(driven(&trace.poses, &origin));
        Ok(())
    }
}
