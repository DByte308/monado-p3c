pub mod distortion;
mod startup;
pub(crate) mod views;

use crate::device::anchor::Anchor;
use crate::device::camera::Cameras;
use crate::device::hmd::distortion::PimaxDeviceConfig;
use crate::device::session::bringup::Identity;
use crate::device::session::usb_thread::UsbThreads;
use crate::device::tracking::Tracking;
use crate::util::{option_bool, set_str};
use pimax_protocol::calibration::SlamCalibration;
use std::sync::Arc;
use monado_sys::{u_device_populate_function_pointers, xrt_device, xrt_device_name, xrt_device_type, xrt_hmd_parts, xrt_input, xrt_input_name, xrt_prober, xrt_result, xrt_result_t, xrt_space_relation, xrt_space_relation_flags, xrt_tracking_origin, xrt_tracking_type};
use monado_sys::math::{XRT_POSE_IDENTITY, XRT_VEC3_ZERO};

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

impl PimaxP3CHmdDisplay {
    /// Crystal Super series (all panel variants).
    pub fn is_crystal_super(self) -> bool {
        matches!(
            self,
            Self::CrystalSuper50PPD | Self::CrystalSuper57PPD | Self::CrystalSuperUltrawide | Self::CrystalSuperOLED
        )
    }

    pub fn display_name(self) -> &'static str {
        match self {
            Self::DreamAir => "Pimax Dream Air",
            Self::DreamAirSE => "Pimax Dream Air SE",
            Self::CrystalLight => "Pimax Crystal Light",
            Self::CrystalSuper50PPD => "Pimax Crystal Super 50PPD",
            Self::CrystalSuper57PPD => "Pimax Crystal Super 57PPD",
            Self::CrystalSuperUltrawide => "Pimax Crystal Super Ultrawide",
            Self::CrystalSuperOLED => "Pimax Crystal Super Micro-OLED",
        }
    }

    /// The variant name, stable for external tools.
    pub fn variant_name(self) -> &'static str {
        match self {
            Self::DreamAir => "DreamAir",
            Self::DreamAirSE => "DreamAirSE",
            Self::CrystalLight => "CrystalLight",
            Self::CrystalSuper50PPD => "CrystalSuper50PPD",
            Self::CrystalSuper57PPD => "CrystalSuper57PPD",
            Self::CrystalSuperUltrawide => "CrystalSuperUltrawide",
            Self::CrystalSuperOLED => "CrystalSuperOLED",
        }
    }

    pub fn config_file(self) -> &'static str {
        match self {
            Self::DreamAir => "Pimax K11.json",
            Self::DreamAirSE => "Pimax K10.json",
            Self::CrystalLight => "Pimax P3C9.json",
            Self::CrystalSuper50PPD => "Pimax P3C10 50PPD QLED.json",
            Self::CrystalSuper57PPD => "Pimax P3C10 57PPD QLED.json",
            Self::CrystalSuperUltrawide => "Pimax P3C10 Ultrawide.json",
            Self::CrystalSuperOLED => "Pimax P3C10 Micro-OLED.json",
        }
    }
}

#[repr(C)]
pub struct PimaxHmd {
    base: xrt_device, // must be first
    hmd_parts: Box<xrt_hmd_parts>,
    inputs: Box<[xrt_input; 3]>,
    tracking_origin: Box<xrt_tracking_origin>,

    model: PimaxP3CHmdDisplay,
    config: PimaxDeviceConfig,
    tracking: Arc<Tracking>,
    cameras: Option<Cameras>,
    usb_threads: UsbThreads,
    eye: Option<Arc<crate::device::eye::EyeTracker>>,
    anchor: Option<Arc<Anchor>>,
}

pub fn create(
    xp: *mut xrt_prober,
    identity: &Identity,
    config: PimaxDeviceConfig,
    tracking: Arc<Tracking>,
    usb_threads: UsbThreads,
    calibration: Option<&SlamCalibration>,
    lighthouse_plate: bool,
) -> (*mut xrt_device, Vec<*mut xrt_device>) {
    let anchor = Anchor::new().map(Arc::new);
    let mut me = Box::new(PimaxHmd {
        base: unsafe { std::mem::zeroed() },
        hmd_parts: Box::new(unsafe { std::mem::zeroed() }),
        inputs: Box::new(unsafe { std::mem::zeroed() }),
        tracking_origin: Box::new(unsafe { std::mem::zeroed() }),
        model: identity.model,
        config,
        tracking: tracking.clone(),
        cameras: None,
        usb_threads,
        eye: None,
        anchor: anchor.clone(),
    });
    me.describe(identity);
    unsafe { views::setup_views(&mut me) };

    let mut slam_up = false;
    if option_bool("PIMAX_SLAM", !lighthouse_plate) {
        match calibration.and_then(|doc| startup::start_slam(&tracking, doc)) {
            Some(slam) => {
                let _ = tracking.slam.set(slam);
                slam_up = true;
            }
            None => warn!("SLAM unavailable, tracking orientation only"),
        }
    }
    let controllers = match calibration {
        Some(doc) if option_bool("PIMAX_CONSTELLATION", !lighthouse_plate) => {
            startup::start_controllers(me.base.tracking_origin, &tracking, doc, &identity.serial, anchor.clone())
        }
        _ => vec![],
    };
    me.set_tracking_capabilities(slam_up);

    if slam_up || !controllers.is_empty() || option_bool("PIMAX_PASSTHROUGH", false) {
        me.cameras = startup::start_cameras(xp, &tracking, calibration);
    }

    let tracking_origin = me.base.tracking_origin;
    let mut others = controllers;
    if option_bool("PIMAX_EYE_TRACKING", true) {
        let eye = crate::device::eye::EyeTracker::start();
        let _ = tracking.eye.set(eye.clone());
        others.push(crate::device::eye::create_device(
            tracking_origin,
            tracking.clone(),
            eye.clone(),
            anchor.clone(),
        ));
        me.eye = Some(eye);
    }
    (Box::into_raw(me) as *mut xrt_device, others)
}

impl PimaxHmd {
    fn describe(&mut self, identity: &Identity) {
        self.base.hmd = &mut *self.hmd_parts;
        self.hmd_parts.view_count = 2;
        self.base.inputs = self.inputs.as_mut_ptr();
        self.base.input_count = 3;
        self.inputs[0].name = xrt_input_name::XRT_INPUT_GENERIC_HEAD_POSE;
        self.inputs[0].active = true;
        self.inputs[1].name = xrt_input_name::XRT_INPUT_PIMAX_VOLUP_CLICK;
        self.inputs[1].active = true;
        self.inputs[2].name = xrt_input_name::XRT_INPUT_PIMAX_VOLDOWN_CLICK;
        self.inputs[2].active = true;
        self.base.tracking_origin = Box::as_mut_ptr(&mut self.tracking_origin);
        set_str(&mut self.tracking_origin.name, "Pimax Tracking Origin");
        self.tracking_origin.type_ = xrt_tracking_type::XRT_TRACKING_TYPE_NONE;
        self.tracking_origin.initial_offset = XRT_POSE_IDENTITY;

        self.base.name = xrt_device_name::XRT_DEVICE_PIMAX;
        self.base.device_type = xrt_device_type::XRT_DEVICE_TYPE_HMD;
        set_str(&mut self.base.str_, identity.model.display_name());
        set_str(&mut self.base.serial, &identity.serial);

        unsafe {
            u_device_populate_function_pointers(
                &mut self.base,
                Some(pimax_get_tracked_pose),
                Some(pimax_destroy),
            );
            self.base.update_inputs = Some(pimax_update_inputs);
        };
        self.base.get_view_poses = Some(views::pimax_get_view_poses);
        self.base.get_visibility_mask = Some(views::pimax_get_visibility_mask);
        // Quad views (context + gaze-following inset) are produced by views.rs.
        self.base.supported.get_views_quad = option_bool("PIMAX_FOVEATION", true);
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

unsafe extern "C" fn pimax_update_inputs(
    xdev: *mut xrt_device,
) -> xrt_result_t {
    let me = unsafe { &mut *(xdev as *mut PimaxHmd) };
    let Some(status) = *me.tracking.hmd_status.lock().unwrap() else {
        me.inputs[1].value.boolean = false;
        me.inputs[2].value.boolean = false;
        return xrt_result_t::XRT_SUCCESS;
    };
    me.inputs[1].value.boolean = status.status.buttons.volume_up();
    me.inputs[2].value.boolean = status.status.buttons.volume_down();
    xrt_result_t::XRT_SUCCESS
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

    let mut relation = me.tracking.slam_pose(at_ns).unwrap_or(xrt_space_relation {
        relation_flags: xrt_space_relation_flags::XRT_SPACE_RELATION_ORIENTATION_VALID_BIT,
        pose: XRT_POSE_IDENTITY,
        linear_velocity: XRT_VEC3_ZERO,
        angular_velocity: XRT_VEC3_ZERO,
    });
    if let Some(anchor) = &me.anchor {
        anchor.record(at_ns, &relation);
        anchor.apply(&mut relation);
    }
    unsafe { *out = relation };
    xrt_result::XRT_SUCCESS
}

unsafe extern "C" fn pimax_destroy(xdev: *mut xrt_device) {
    let mut me = unsafe { Box::from_raw(xdev as *mut PimaxHmd) };
    let t = std::time::Instant::now();
    if let Some(eye) = me.eye.take() {
        eye.shutdown();
    }
    info!("destroy: eye tracker stopped after {:?}", t.elapsed());
    drop(me.cameras.take());
    info!("destroy: cameras stopped after {:?}", t.elapsed());
    me.usb_threads.stop();
    info!("destroy: usb threads stopped after {:?}", t.elapsed());
    crate::device::session::tap_passthrough::shutdown();
}
