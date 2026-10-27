use crate::config;
use crate::device::camera::Cameras;
use crate::device::constellation::led_model::LedModel;
use crate::device::constellation::{BLOB_DUMP_ENV, Constellation, Hand};
use crate::device::controller::PimaxController;
use crate::device::slam::Slam;
use crate::device::slam::calibration;
use crate::device::tracking::Tracking;
use crate::util::option_str;
use crate::xrt::{xrt_device, xrt_prober, xrt_tracking_origin};
use pimax_protocol::calibration::SlamCalibration;
use std::sync::Arc;

fn calibration_file(serial: &str) -> String {
    format!("calibration/{serial}.xml")
}

pub fn calibration_from_file(serial: &str) -> Option<SlamCalibration> {
    let file = config::read(calibration_file(serial)).ok()?;
    match SlamCalibration::parse_xml(&file) {
        Ok(c) => Some(c),
        Err(e) => {
            warn!("{}: {e}; reading the device instead", calibration_file(serial));
            None
        }
    }
}

pub fn store_and_parse_calibration(serial: &str, calibration_doc: String) -> Option<SlamCalibration> {
    if let Err(e) = config::write(calibration_file(serial), calibration_doc.as_bytes()) {
        warn!("Failed to store the SLAM calibration: {e}");
    };

    SlamCalibration::parse_xml(&calibration_doc)
        .inspect_err(|e| {
            warn!("Failed to parse slam calibration document: {:?}", e);
        })
        .ok()
}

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
) -> Vec<*mut xrt_device> {
    let Some(constellation) = start_constellation(tracking, doc) else {
        return Vec::new();
    };
    let controllers = Hand::BOTH
        .into_iter()
        .filter(|&hand| constellation.has_controller(hand))
        .map(|hand| PimaxController::create(tracking_origin, hand, tracking.clone(), serial))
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
        .start(tracking.clone(), offset_ns)
        .then_some(cameras)
}
