use crate::device::camera_settings::CameraSettings;
use crate::device::constellation::{Constellation, Hand};
use crate::device::hmd::distortion::PIMAX_DEVICE_CONFIG;
use crate::device::slam::Slam;
use crate::xrt::skew_tracker::SkewTracker;
use crate::xrt::*;
use pimax_protocol::status::hmd::HmdStatus;

use pimax_protocol::status::controller::ControllerStatus;
use std::collections::VecDeque;
use std::f32::consts::FRAC_1_SQRT_2;
use std::sync::{Condvar, Mutex, OnceLock};
use std::time::Duration;

/// About a second at 500 Hz; anything older is useless to the tracker anyway.
const IMU_QUEUE_CAP: usize = 512;

#[derive(Clone, Copy)]
pub struct Latest<T> {
    pub status: T,
    pub timestamp_ns: i64,
}

pub struct ControllerHapticFrame {
    pub hand: Hand,
    pub amplitude: f32,
    pub duration_ms: u16,
}

pub struct Tracking {
    pub clock: Mutex<SkewTracker>,
    /// Must be set before the camera thread starts.
    pub slam: OnceLock<Slam>,
    /// Must be set after `slam` and before the camera thread starts.
    pub constellation: OnceLock<Constellation>,
    pub camera_settings: CameraSettings,
    pub hmd_status: Mutex<Option<Latest<HmdStatus>>>,
    pub controller_status: [Mutex<Option<Latest<ControllerStatus>>>; 2],
    controller_haptic_queue: Mutex<VecDeque<ControllerHapticFrame>>,
    /// Basalt's input queues are bounded and a push into a full one blocks, so nothing that has
    /// to stay responsive (the status thread) may call into the tracker directly.
    imu_queue: Mutex<VecDeque<xrt_imu_sample>>,
    imu_queued: Condvar,
}

impl Tracking {
    pub fn new() -> Self {
        Self {
            clock: Mutex::new(SkewTracker::new(2048)),
            slam: OnceLock::new(),
            constellation: OnceLock::new(),
            camera_settings: CameraSettings::default(),
            hmd_status: Mutex::new(None),
            controller_status: [Mutex::new(None), Mutex::new(None)],
            controller_haptic_queue: Mutex::new(VecDeque::with_capacity(16)),
            imu_queue: Mutex::new(VecDeque::with_capacity(IMU_QUEUE_CAP)),
            imu_queued: Condvar::new(),
        }
    }

    pub fn queue_imu(&self, reading: xrt_imu_sample) {
        let mut q = self.imu_queue.lock().unwrap();
        if q.len() == IMU_QUEUE_CAP {
            q.pop_front();
        }
        q.push_back(reading);
        self.imu_queued.notify_one();
    }

    pub fn take_imu(&self, timeout: Duration) -> Vec<xrt_imu_sample> {
        let q = self.imu_queue.lock().unwrap();
        let (mut q, _) = self.imu_queued.wait_timeout_while(q, timeout, |q| q.is_empty()).unwrap();
        q.drain(..).collect()
    }

    pub fn queue_haptic_frame(&self, haptic: ControllerHapticFrame) {
        let mut q = self.controller_haptic_queue.lock().unwrap();
        if q.len() == q.capacity() {
            q.pop_front();
        }
        q.push_back(haptic);
    }

    pub fn pop_haptic_frame(&self) -> Option<ControllerHapticFrame> {
        let mut q = self.controller_haptic_queue.lock().unwrap();
        q.pop_front()
    }

    pub fn ipd_meters(&self) -> Option<f32> {
        let ipd_mm = self.hmd_status.lock().unwrap().as_ref()?.status.ipd_mm;
        (ipd_mm > 0.0).then_some(ipd_mm / 1000.0)
    }

    pub fn slam_pose(&self, at_ns: i64) -> Option<xrt_space_relation> {
        let mut relation = self.slam_imu_pose(at_ns)?;
        let imu_pose = relation.pose;
        unsafe { math_pose_transform(&imu_pose, &PIMAX_DEVICE_CONFIG.display_in_imu(), &mut relation.pose) };
        Some(relation)
    }

    /// The camera extrinsics are relative to this, not to [`Self::slam_pose`].
    pub fn slam_imu_pose(&self, at_ns: i64) -> Option<xrt_space_relation> {
        let mut relation = self.slam.get()?.get_pose(at_ns);
        let tracked = xrt_space_relation_flags::XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT
            | xrt_space_relation_flags::XRT_SPACE_RELATION_POSITION_TRACKED_BIT;
        if relation.relation_flags & tracked == xrt_space_relation_flags(0) {
            return None;
        }
        relation.pose = world_from_basalt(relation.pose);
        relation.relation_flags = tracked
            | xrt_space_relation_flags::XRT_SPACE_RELATION_ORIENTATION_VALID_BIT
            | xrt_space_relation_flags::XRT_SPACE_RELATION_POSITION_VALID_BIT;
        Some(relation)
    }

    pub fn slam_imu_covariance(&self, at_ns: i64) -> Option<xrt_pose_covariance> {
        let basalt = self.slam.get()?.get_pose_covariance(at_ns)?;
        let mut covariance = xrt_pose_covariance { m: [0.0; 36] };
        unsafe { math_pose_covariance_transform_parent(&BASALT_TO_MONADO_WORLD, &basalt, &mut covariance) };
        Some(covariance)
    }
}

/// Basalt's world is z-up, Monado's y-up; the same correction the Rift S driver applies. The
/// body frame is already y-up, -z-forward (see `calibration::to_headset_frame_vec`), so no
/// further per-device turn is needed.
const BASALT_TO_MONADO_WORLD: xrt_pose = xrt_pose {
    orientation: xrt_quat { x: -FRAC_1_SQRT_2, y: 0., z: 0., w: FRAC_1_SQRT_2 },
    position: xrt_vec3 { x: 0., y: 0., z: 0. },
};

fn world_from_basalt(pose: xrt_pose) -> xrt_pose {
    let mut out = xrt_pose::default();
    unsafe { math_pose_transform(&BASALT_TO_MONADO_WORLD, &pose, &mut out) };
    out
}
