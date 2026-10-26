use super::Slot;
use crate::device::math::{pose_transform, quat_rotate_vec3, vec3_cross};
use crate::util::now_ns;
use crate::xrt::*;

use std::sync::atomic::Ordering;
use std::time::Duration;

/// Once the tracker has not seen the controller for this long, the pose it dead-reckons from
/// its last solve is reported as not tracked: it keeps integrating the IMU for as long as it
/// has samples, and double-integrated accelerometer noise is not a position after a second.
const OBSERVATION_STALE: Duration = Duration::from_secs(1);
/// ...and is no longer offered back to the tracker as its prior. Until then it is: the
/// tracker's fusion drops the controller after three frames without a solve, but keeps
/// dead-reckoning its last state, and near that a solve needs fewer LEDs to re-lock than a
/// cold search does. Past this the dead reckoning has drifted, and the tracker
/// leans on the prior - a solve that disagrees with it needs most of the ring in view - so
/// a drifted prior keeps every real solve out and nothing ever corrects it. Withholding it
/// lets the cold search re-acquire the controller.
const PRIOR_FRESH: Duration = OBSERVATION_STALE;

impl Slot {
    fn fused(&self, when_ns: i64) -> Option<xrt_space_relation> {
        if self.tracker.is_null() {
            return None;
        }
        let mut relation = xrt_space_relation::default();
        let ret = unsafe { t_constellation_tracker_get_tracked_pose(self.tracker, self.id, when_ns, &mut relation) };
        (ret == 0 && relation.relation_flags.0 != 0).then_some(relation)
    }

    fn observed_within(&self, within: Duration) -> bool {
        now_ns() - self.last_observed_ns.load(Ordering::Relaxed) < within.as_nanos() as i64
    }

    pub fn get_pose(&self, when_ns: i64) -> Option<xrt_space_relation> {
        let mut relation = self.imu_to_device(&self.fused(when_ns)?);
        if !self.observed_within(OBSERVATION_STALE) {
            relation.relation_flags.0 &= !xrt_space_relation_flags::XRT_SPACE_RELATION_POSITION_TRACKED_BIT.0;
        }
        Some(relation)
    }

    /// The LED frame's origin is offset from the IMU, so it also moves with the angular
    /// velocity.
    fn imu_to_device(&self, imu: &xrt_space_relation) -> xrt_space_relation {
        let mut out = *imu;
        out.pose = pose_transform(&imu.pose, &self.t_imu_device);
        let arm = quat_rotate_vec3(&imu.pose.orientation, &self.t_imu_device.position);
        let swing = vec3_cross(&imu.angular_velocity, &arm);
        out.linear_velocity.x += swing.x;
        out.linear_velocity.y += swing.y;
        out.linear_velocity.z += swing.z;
        out
    }
}

pub(super) unsafe extern "C" fn slot_get_tracked_pose(
    source: *mut t_constellation_tracker_tracking_source,
    when_ns: i64,
    out: *mut xrt_space_relation,
) {
    let me = unsafe { &*((source as *const u8).sub(std::mem::offset_of!(Slot, source)) as *const Slot) };
    let prior = me.observed_within(PRIOR_FRESH).then(|| me.fused(when_ns)).flatten();
    unsafe { *out = prior.unwrap_or_default() };
}
