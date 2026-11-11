mod blobs;
mod slot;
pub mod led_model;

pub use blobs::BLOB_DUMP_ENV;

use crate::device::slam::calibration;
use crate::device::tracking::Tracking;
use blobs::BlobTee;
use led_model::LedModel;
use pimax_protocol::calibration::SlamCalibration;
use slot::Slot;

use std::ptr;
use std::sync::{Arc, Weak};
use monado_sys::{t_constellation_tracker_tracking_source, xrt_frame_sink, XRT_TRACKING_MAX_CAMS, t_constellation_tracker_params, t_constellation_tracker_flags, t_constellation_tracker_camera, t_constellation_tracker, t_constellation_tracker_create, xrt_space_relation, xrt_pose_covariance};

/// Basalt's hard-coded `g` (`basalt/utils/imu_types.h`), which its world is built around.
const BASALT_GRAVITY_M_S2: f64 = 9.81;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Hand {
    Left = 0,
    Right = 1,
}

impl Hand {
    pub const BOTH: [Hand; 2] = [Hand::Left, Hand::Right];
}

pub struct Constellation {
    /// Null for cameras that failed to set up.
    frame_sinks: Vec<*mut xrt_frame_sink>,
    /// Kept alive for the tracker's lifetime: it holds the pointer.
    _source: Box<Source>,
    _tees: Vec<Box<BlobTee>>,
    slots: [Option<Box<Slot>>; 2],
}

// Everything is behind pointers to objects that synchronise themselves.
unsafe impl Send for Constellation {}
unsafe impl Sync for Constellation {}

#[repr(C)]
struct Source {
    base: t_constellation_tracker_tracking_source,
    tracking: Weak<Tracking>,
}

impl Constellation {
    pub fn create(
        tracking: &Arc<Tracking>,
        doc: &SlamCalibration,
        cam_count: usize,
        models: [Option<LedModel>; 2],
    ) -> Option<Self> {
        let cam_count = cam_count.min(doc.cameras.len()).min(XRT_TRACKING_MAX_CAMS as usize);
        let graph = tracking.graph.as_ptr();
        let mut source = Box::new(Source {
            base: t_constellation_tracker_tracking_source {
                get_tracked_pose: Some(source_get_tracked_pose),
                get_pose_covariance: Some(source_get_pose_covariance),
            },
            tracking: Arc::downgrade(tracking),
        });

        let mut params: t_constellation_tracker_params = unsafe { std::mem::zeroed() };
        params.flags = t_constellation_tracker_flags::T_CONSTELLATION_TRACKER_FLAGS_NONE;
        params.num_mosaics = 1;
        let mosaic = &mut params.mosaics[0];
        // Left unset, the tracker takes the headset as the world: fine only while it doesn't move.
        if tracking.slam.get().is_some() {
            mosaic.tracking_origin = &mut source.base;
            mosaic.tracking_origin_gravity_m_s2 = BASALT_GRAVITY_M_S2;
        }
        mosaic.num_cameras = cam_count;
        for (i, cam) in doc.cameras.iter().take(cam_count).enumerate() {
            mosaic.cameras[i] = t_constellation_tracker_camera {
                calibration: calibration::camera_calibration(cam),
                pose_in_origin: calibration::camera_pose_in_imu(doc, i)?,
                has_concrete_pose: true,
                blob_sink: ptr::null_mut(),
            };
        }

        let mut tracker: *mut t_constellation_tracker = ptr::null_mut();
        let ret = unsafe { t_constellation_tracker_create(graph, &mut params, &mut tracker) };
        if ret != 0 || tracker.is_null() {
            error!("t_constellation_tracker_create failed ({ret})");
            return None;
        }

        let dump = blobs::open_dump();
        let mut tees = Vec::new();
        let mut frame_sinks = Vec::with_capacity(cam_count);
        for (i, camera) in params.mosaics[0].cameras.iter().take(cam_count).enumerate() {
            let mut blob_sink = camera.blob_sink;
            if blob_sink.is_null() {
                warn!("constellation tracker gave no blob sink for camera {i}");
                frame_sinks.push(ptr::null_mut());
                continue;
            }
            if let Some(log) = &dump {
                let mut tee = BlobTee::new(blob_sink, i, log.clone());
                blob_sink = tee.sink();
                tees.push(tee);
            }
            frame_sinks.push(blobs::create_blobwatch(
                graph,
                blob_sink,
                i,
                camera,
                params.mosaics[0].tracking_origin,
            ));
        }

        let mut slots = [None, None];
        for (hand, model) in Hand::BOTH.into_iter().zip(models) {
            let Some(model) = model else { continue };
            slots[hand as usize] = Slot::add_to_tracker(tracker, hand, model);
        }

        Some(Self { frame_sinks, _source: source, _tees: tees, slots })
    }

    /// Null for cameras that failed to set up.
    pub fn frame_sinks(&self) -> &[*mut xrt_frame_sink] {
        &self.frame_sinks
    }

    pub fn has_controller(&self, hand: Hand) -> bool {
        self.slots[hand as usize].is_some()
    }

    pub fn get_pose(&self, hand: Hand, when_ns: i64) -> Option<xrt_space_relation> {
        self.slots[hand as usize].as_ref()?.get_pose(when_ns)
    }

    pub fn push_controller_imu(&self, hand: Hand, timestamp_ns: i64, accel_m_s2: [f64; 3], gyro_rad_s: [f64; 3]) {
        if let Some(slot) = &self.slots[hand as usize] {
            slot.push_imu(timestamp_ns, accel_m_s2, gyro_rad_s);
        }
    }
}

unsafe extern "C" fn source_get_tracked_pose(
    source: *mut t_constellation_tracker_tracking_source,
    when_ns: i64,
    out: *mut xrt_space_relation,
) {
    let me = unsafe { &*(source as *const Source) };
    // The IMU pose, not the eye centre: the cameras' `pose_in_origin` are relative to the IMU.
    let relation = me.tracking.upgrade().and_then(|t| t.slam_imu_pose(when_ns)).unwrap_or_default();
    unsafe { *out = relation };
}

unsafe extern "C" fn source_get_pose_covariance(
    source: *mut t_constellation_tracker_tracking_source,
    when_ns: i64,
    out: *mut xrt_pose_covariance,
) -> bool {
    let me = unsafe { &*(source as *const Source) };
    let Some(covariance) = me.tracking.upgrade().and_then(|t| t.slam_imu_covariance(when_ns)) else {
        return false;
    };
    unsafe { *out = covariance };
    true
}
