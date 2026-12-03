use crate::device::camera::Cameras;
use crate::device::constellation::led_model::LedModel;
use crate::device::constellation::{BLOB_DUMP_ENV, Constellation, Hand};
use crate::device::anchor::Anchor;
use crate::device::controller::PimaxController;
use crate::device::slam::Slam;
use crate::device::slam::calibration;
use crate::device::tracking::Tracking;
use crate::util::option_str;
use monado_sys::{xrt_device, xrt_prober, xrt_tracking_origin};
use pimax_protocol::calibration::SlamCalibration;
use std::sync::Arc;

pub fn start_slam(tracking: &Tracking, doc: &SlamCalibration) -> Option<Slam> {
    let calib = calibration::to_slam_calibration(doc);
    let slam = Slam::create(tracking.graph.as_ptr(), calib)?;
    info!("SLAM tracker up with {} cameras", slam.cam_sinks().len());
    Some(slam)
}

fn start_constellation(tracking: &Arc<Tracking>, doc: &SlamCalibration) -> Option<Constellation> {
    let models = Hand::BOTH.map(LedModel::load);
    if models.iter().all(Option::is_none) && option_str(BLOB_DUMP_ENV).is_none() {
        return None;
    }
    let cams = pimax_protocol::camera::N_CAMS;
    let constellation = Constellation::create(tracking, doc, cams, models)?;
    info!(
        "constellation tracker up with {} cameras",
        constellation.frame_sinks().len()
    );
    Some(constellation)
}

pub fn start_controllers(
    tracking_origin: *mut xrt_tracking_origin,
    tracking: &Arc<Tracking>,
    doc: &SlamCalibration,
    serial: &str,
    anchor: Option<Arc<Anchor>>,
) -> Vec<*mut xrt_device> {
    let Some(constellation) = start_constellation(tracking, doc) else {
        return Vec::new();
    };
    let controllers = Hand::BOTH
        .into_iter()
        .filter(|&hand| constellation.has_controller(hand))
        .map(|hand| PimaxController::create(tracking_origin, hand, tracking.clone(), serial, anchor.clone()))
        .collect();
    let _ = tracking.constellation.set(constellation);
    controllers
}

pub fn start_cameras(
    xp: *mut xrt_prober,
    tracking: &Arc<Tracking>,
    doc: Option<&SlamCalibration>,
) -> Option<Cameras> {
    let Some(mut cameras) = Cameras::open(xp, tracking) else {
        warn!("tracking cameras not found");
        return None;
    };
    let offset_ns = doc.map_or(0, calibration::camera_time_offset_ns);
    cameras
        .start(tracking.clone(), doc, offset_ns)
        .then_some(cameras)
}
