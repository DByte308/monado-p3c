pub mod distortion;
mod startup;
mod views;

use crate::device::math::{XRT_POSE_IDENTITY, XRT_VEC3_ZERO};
use crate::device::camera::Cameras;
use crate::device::session::{Interfaces, run_usb_thread};
use crate::device::tracking::Tracking;
use crate::util::set_str;
use crate::xrt::*;

use crate::device::hmd::distortion::PIMAX_DEVICE_CONFIG;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

const DISPLAY_READY_TIMEOUT: Duration = Duration::from_secs(15);

#[repr(C)]
pub struct PimaxHmd {
    base: xrt_device, // must be first
    hmd_parts: Box<xrt_hmd_parts>,
    inputs: Box<[xrt_input; 1]>,
    tracking_origin: Box<xrt_tracking_origin>,

    cant: f32,
    /// The mesh is sampled once, at creation; only the view poses follow the live IPD.
    mesh_ipd_meters: f32,

    tracking: Arc<Tracking>,
    cameras: Option<Cameras>,
    stop: Arc<AtomicBool>,
    usb_thread: Option<JoinHandle<()>>,
    imu_thread: Option<JoinHandle<()>>,
}

pub fn create(
    serial: &str,
    interfaces: Interfaces,
    cameras: Option<Cameras>,
) -> (*mut xrt_device, Vec<*mut xrt_device>) {
    eprintln!("Initializing pimax device, serial: {}", serial);

    let tracking = Arc::new(Tracking::new());
    let stop = Arc::new(AtomicBool::new(false));
    let mut me = Box::new(PimaxHmd {
        base: unsafe { std::mem::zeroed() },
        hmd_parts: Box::new(unsafe { std::mem::zeroed() }),
        inputs: Box::new([unsafe { std::mem::zeroed() }]),
        tracking_origin: Box::new(unsafe { std::mem::zeroed() }),
        cant: PIMAX_DEVICE_CONFIG.render.eyes[0]
            .fov_fix_degree
            .to_radians(),
        mesh_ipd_meters: views::DEFAULT_IPD_METERS,
        tracking: tracking.clone(),
        cameras: None,
        stop: stop.clone(),
        usb_thread: None,
        imu_thread: None,
    });
    me.describe(serial);

    // The USB thread reads the calibration first, then brings the panel up; the trackers have
    // to exist before either the IMU or the cameras can feed them, so build them in between.
    let file_calibration = startup::calibration_from_file();
    let read_device_calibration = file_calibration.is_none();
    let (events_tx, events_rx) = mpsc::sync_channel(2);
    let deadline = Instant::now() + DISPLAY_READY_TIMEOUT;
    me.usb_thread = Some(thread::spawn({
        let tracking = tracking.clone();
        let stop = stop.clone();
        move || run_usb_thread(interfaces, tracking, stop, events_tx, read_device_calibration)
    }));
    let doc = file_calibration.or_else(|| startup::wait_for_calibration(&events_rx, deadline));

    let mut slam_up = false;
    if startup::slam_wanted() {
        match doc.as_ref().and_then(startup::start_slam) {
            Some(slam) => {
                let _ = tracking.slam.set(slam);
                slam_up = true;
            }
            None => eprintln!("[pimax] SLAM unavailable, tracking orientation only"),
        }
    }
    let controllers = doc.as_ref().map_or_else(Vec::new, |doc| {
        startup::start_controllers(me.base.tracking_origin, &tracking, doc, serial)
    });
    me.set_tracking_capabilities(slam_up);

    if !startup::wait_for_display(&events_rx, deadline) {
        eprintln!(
            "[pimax] timed out after {DISPLAY_READY_TIMEOUT:?} waiting for the display to come up, continuing anyway"
        );
    }

    // The status thread has been reading reports since the device was opened, so the IPD
    // the mesh is baked at is the real one unless nothing was ever read.
    me.mesh_ipd_meters = tracking.ipd_meters().unwrap_or(views::DEFAULT_IPD_METERS);
    eprintln!("[pimax] IPD {:.2} mm", me.mesh_ipd_meters * 1000.);
    unsafe { views::setup_views(&mut me) };

    if slam_up || tracking.constellation.get().is_some() {
        me.cameras = cameras.and_then(|c| startup::start_cameras(c, &tracking, doc.as_ref()));
        if let Some(cameras) = &me.cameras {
            me.imu_thread = startup::spawn_imu_thread(cameras, &tracking, &stop);
        }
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
    // Upstream of the trackers first, while they still drain their queues, so no push is left
    // blocked: Basalt may hold images back until the IMU covers them, so the IMU thread has to
    // outlive the camera stream. The trackers are torn down when the last `Tracking` reference,
    // ours, drops.
    drop(me.cameras.take());
    me.stop.store(true, Ordering::Relaxed);
    join(me.imu_thread.take());
    join(me.usb_thread.take());
    drop(me);
}

fn join(handle: Option<JoinHandle<()>>) {
    if let Some(handle) = handle {
        let _ = handle.join();
    }
}
