use crate::config::{get_config_file, write_config_file};
use crate::device::camera::Cameras;
use crate::device::constellation::led_model::{self, LedModel};
use crate::device::constellation::{BLOB_DUMP_ENV, Constellation, Hand};
use crate::device::controller::PimaxController;
use crate::device::slam::Slam;
use crate::device::slam::calibration;
use crate::device::tracking::Tracking;
use crate::util::option_str;
use crate::xrt::{xrt_device, xrt_prober, xrt_tracking_origin};
use pimax_protocol::calibration::SlamCalibration;
use std::sync::Arc;

// TODO: Should probably be based on serial to distinguish multiple pimax headsets
const SLAM_CALIBRATION_FILE: &str = "slam_calibration.xml";

pub fn calibration_from_file() -> Option<SlamCalibration> {
    let file = get_config_file(SLAM_CALIBRATION_FILE)?;
    let parsed = SlamCalibration::parse_xml(&file).map_err(|e| e.to_string());
    match parsed {
        Ok(c) => Some(c),
        Err(e) => {
            warn!("slam_calibration.xml: {e}; reading the device instead");
            None
        }
    }
}

pub fn store_and_parse_calibration(calibration_doc: String) -> Option<SlamCalibration> {
    if let Err(e) = write_config_file(SLAM_CALIBRATION_FILE, calibration_doc.as_bytes()) {
        warn!("Failed to store slam_calibration.xml: {:?}", e);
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
    let models = [
        LedModel::from_env(led_model::LEFT_ENV),
        LedModel::from_env(led_model::RIGHT_ENV),
    ];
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
