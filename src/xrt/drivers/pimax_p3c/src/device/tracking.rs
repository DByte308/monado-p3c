use crate::device::camera::camera_settings::CameraSettings;
use crate::device::camera::frame::Graph;
use crate::device::constellation::{Constellation, Hand};
use crate::device::slam::Slam;
use crate::xrt::skew_tracker::SkewTracker;
use pimax_protocol::status::hmd::HmdStatus;

use arraydeque::{ArrayDeque, Wrapping};
use pimax_protocol::status::controller::ControllerStatus;
use std::f32::consts::FRAC_1_SQRT_2;
use std::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use std::sync::{Arc, Mutex, OnceLock};
use monado_sys::{math_pose_covariance_transform_parent, math_pose_transform, xrt_pose, xrt_pose_covariance, xrt_quat, xrt_space_relation, xrt_space_relation_flags, xrt_vec3};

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
    pub graph: Graph,
    display_in_imu: xrt_pose,
    pub clock: Mutex<SkewTracker>,
    /// Must be set before the camera thread starts.
    pub slam: OnceLock<Slam>,
    /// Basalt blocks if its internal IMU queue becomes full, wait for camera start before pushing.
    pub slam_frames_started: AtomicBool,
    /// Must be set after `slam` and before the camera thread starts.
    pub constellation: OnceLock<Constellation>,
    pub camera_settings: CameraSettings,
    pub hmd_status: Mutex<Option<Latest<HmdStatus>>>,
    pub controller_status: [Mutex<Option<Latest<ControllerStatus>>>; 2],
    /// Last reported controller battery percent (0..=100), or `u8::MAX` if unknown.
    pub controller_battery_percent: [AtomicU8; 2],
    controller_haptic_queue: Mutex<ArrayDeque<ControllerHapticFrame, 16, Wrapping>>,
    pub eye: OnceLock<Arc<crate::device::eye::EyeTracker>>,
    pub auto_ipd_status: Mutex<crate::device::session::auto_ipd::AutoIpdStatus>,
}

impl Tracking {
    pub fn new(display_in_imu: xrt_pose) -> Self {
        Self {
            graph: Graph::new(),
            display_in_imu,
            clock: Mutex::new(SkewTracker::new(2048)),
            slam: OnceLock::new(),
            slam_frames_started: AtomicBool::new(false),
            constellation: OnceLock::new(),
            camera_settings: CameraSettings::default(),
            hmd_status: Mutex::new(None),
            controller_status: [Mutex::new(None), Mutex::new(None)],
            controller_battery_percent: [AtomicU8::new(u8::MAX), AtomicU8::new(u8::MAX)],
            controller_haptic_queue: Mutex::new(ArrayDeque::new()),
            eye: OnceLock::new(),
            auto_ipd_status: Mutex::new(crate::device::session::auto_ipd::AutoIpdStatus::default()),
        }
    }

    pub fn controller_battery(&self, hand: Hand, now_ns: i64, timeout_ns: i64) -> Option<u8> {
        let connected = self.controller_status[hand as usize]
            .lock()
            .unwrap()
            .as_ref()
            .is_some_and(|l| now_ns - l.timestamp_ns < timeout_ns);
        if !connected {
            return None;
        }
        let pct = self.controller_battery_percent[hand as usize].load(Ordering::Relaxed);
        (pct <= 100).then_some(pct)
    }

    pub fn queue_haptic_frame(&self, haptic: ControllerHapticFrame) {
        let mut q = self.controller_haptic_queue.lock().unwrap();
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

    pub fn display_in_imu(&self) -> xrt_pose {
        self.display_in_imu
    }

    pub fn slam_pose(&self, at_ns: i64) -> Option<xrt_space_relation> {
        let mut relation = self.slam_imu_pose(at_ns)?;
        let imu_pose = relation.pose;
        unsafe { math_pose_transform(&imu_pose, &self.display_in_imu, &mut relation.pose) };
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
        unsafe {
            math_pose_covariance_transform_parent(&BASALT_TO_MONADO_WORLD, &basalt, &mut covariance)
        };
        Some(covariance)
    }
}

/// Basalt's world is z-up, Monado's y-up; the same correction the Rift S driver applies. The
/// body frame is already y-up, -z-forward (see `calibration::to_headset_frame_vec`), so no
/// further per-device turn is needed.
const BASALT_TO_MONADO_WORLD: xrt_pose = xrt_pose {
    orientation: xrt_quat {
        x: -FRAC_1_SQRT_2,
        y: 0.,
        z: 0.,
        w: FRAC_1_SQRT_2,
    },
    position: xrt_vec3 {
        x: 0.,
        y: 0.,
        z: 0.,
    },
};

fn world_from_basalt(pose: xrt_pose) -> xrt_pose {
    let mut out = xrt_pose::default();
    unsafe { math_pose_transform(&BASALT_TO_MONADO_WORLD, &pose, &mut out) };
    out
}
