pub mod distortion;
mod startup;
mod views;

use crate::device::camera::Cameras;
use crate::device::session::Interfaces;
use crate::device::tracking::Tracking;
use crate::util::{option_bool, set_str};
use crate::xrt::*;

use crate::device::session::usb_thread::{RunUsbThreadReturn, UsbThreads, run_usb_thread};
use crate::xrt::math::{XRT_POSE_IDENTITY, XRT_VEC3_ZERO};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

#[derive(PartialEq, Clone, Copy)]
pub enum PimaxP3CHmdDisplay {
    DreamAir,
    DreamAirSE,
    CrystalLight,
    CrystalSuper50PPD,
    CrystalSuper57PPD,
    CrystalSuperUltrawide,
    CrystalSuperOLED,
}

#[repr(C)]
pub struct PimaxHmd {
    base: xrt_device, // must be first
    hmd_parts: Box<xrt_hmd_parts>,
    inputs: Box<[xrt_input; 1]>,
    tracking_origin: Box<xrt_tracking_origin>,

    tracking: Arc<Tracking>,
    cameras: Option<Cameras>,
    stop: Arc<AtomicBool>,
    usb_threads: Option<UsbThreads>,
}

pub fn create(
    xp: *mut xrt_prober,
    serial: &str,
    interfaces: Interfaces,
) -> (*mut xrt_device, Vec<*mut xrt_device>) {
    info!("Initializing pimax device, serial: {}", serial);

    let tracking = Arc::new(Tracking::new());
    let stop = Arc::new(AtomicBool::new(false));
    let mut me = Box::new(PimaxHmd {
        base: unsafe { std::mem::zeroed() },
        hmd_parts: Box::new(unsafe { std::mem::zeroed() }),
        inputs: Box::new([unsafe { std::mem::zeroed() }]),
        tracking_origin: Box::new(unsafe { std::mem::zeroed() }),
        tracking: tracking.clone(),
        cameras: None,
        stop: stop.clone(),
        usb_threads: None,
    });
    me.describe(serial);

    let file_calibration = startup::calibration_from_file(serial);
    let read_device_calibration = file_calibration.is_none();
    let RunUsbThreadReturn {
        usb_threads,
        calibration,
        hmd_identifier,
        lighthouse_plate,
    } = run_usb_thread(interfaces, tracking.clone(), stop, read_device_calibration);
    me.usb_threads = Some(usb_threads);
    let doc = file_calibration.or_else(|| startup::store_and_parse_calibration(serial, calibration?));

    let mut slam_up = false;
    if option_bool("PIMAX_SLAM", !lighthouse_plate) {
        match doc
            .as_ref()
            .and_then(|doc| startup::start_slam(&tracking, doc))
        {
            Some(slam) => {
                let _ = tracking.slam.set(slam);
                slam_up = true;
            }
            None => warn!("SLAM unavailable, tracking orientation only"),
        }
    }
    let controllers = if option_bool("PIMAX_CONSTELLATION", !lighthouse_plate) {
        doc.as_ref().map_or_else(Vec::new, |doc| {
            startup::start_controllers(me.base.tracking_origin, &tracking, doc, serial)
        })
    } else {
        vec![]
    };
    me.set_tracking_capabilities(slam_up);
    unsafe { views::setup_views(&mut me, hmd_identifier) };

    if slam_up || tracking.constellation.get().is_some() {
        me.cameras = startup::start_cameras(xp, &tracking, doc.as_ref());
    }

    (Box::into_raw(me) as *mut xrt_device, controllers)
}

impl PimaxHmd {
    fn describe(&mut self, serial: &str) {
        self.base.hmd = &mut *self.hmd_parts;
        self.hmd_parts.view_count = 2;
        self.base.inputs = self.inputs.as_mut_ptr();
        self.base.input_count = 1;
        self.inputs[0].name = xrt_input_name::XRT_INPUT_GENERIC_HEAD_POSE;
        self.inputs[0].active = true;
        self.base.tracking_origin = Box::as_mut_ptr(&mut self.tracking_origin);
        set_str(&mut self.tracking_origin.name, "Pimax Tracking Origin");
        self.tracking_origin.type_ = xrt_tracking_type::XRT_TRACKING_TYPE_NONE;
        self.tracking_origin.initial_offset = XRT_POSE_IDENTITY;

        self.base.name = xrt_device_name::XRT_DEVICE_GENERIC_HMD;
        self.base.device_type = xrt_device_type::XRT_DEVICE_TYPE_HMD;
        set_str(&mut self.base.str_, "Pimax Crystal Super");
        set_str(&mut self.base.serial, serial);

        unsafe {
            u_device_populate_function_pointers(
                &mut self.base,
                Some(pimax_get_tracked_pose),
                Some(pimax_destroy),
            )
        };
        self.base.get_view_poses = Some(views::pimax_get_view_poses);
    }

    fn set_tracking_capabilities(&mut self, slam_up: bool) {
        self.base.supported.orientation_tracking = slam_up;
        self.base.supported.position_tracking = slam_up;
        self.tracking_origin.type_ = if slam_up {
            xrt_tracking_type::XRT_TRACKING_TYPE_EXTERNAL_SLAM
        } else {
            xrt_tracking_type::XRT_TRACKING_TYPE_NONE
        };
    }
}

unsafe extern "C" fn pimax_get_tracked_pose(
    xdev: *mut xrt_device,
    name: xrt_input_name,
    at_ns: i64,
    out: *mut xrt_space_relation,
) -> xrt_result_t {
    if name != xrt_input_name::XRT_INPUT_GENERIC_HEAD_POSE {
        return xrt_result::XRT_ERROR_INPUT_UNSUPPORTED;
    }
    let me = unsafe { &*(xdev as *mut PimaxHmd) };

    let relation = me.tracking.slam_pose(at_ns).unwrap_or(xrt_space_relation {
        relation_flags: xrt_space_relation_flags::XRT_SPACE_RELATION_ORIENTATION_VALID_BIT,
        pose: XRT_POSE_IDENTITY,
        linear_velocity: XRT_VEC3_ZERO,
        angular_velocity: XRT_VEC3_ZERO,
    });
    unsafe { *out = relation };
    xrt_result::XRT_SUCCESS
}

unsafe extern "C" fn pimax_destroy(xdev: *mut xrt_device) {
    let mut me = unsafe { Box::from_raw(xdev as *mut PimaxHmd) };
    drop(me.cameras.take());
    me.stop.store(true, Ordering::Relaxed);
    if let Some(usb_threads) = me.usb_threads.take() {
        usb_threads.join();
    }
    drop(me);
}
