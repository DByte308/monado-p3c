use crate::config::{get_config_file, write_config_file};
use crate::device::camera::{self, Cameras};
use crate::device::constellation::led_model::{self, LedModel};
use crate::device::constellation::{BLOB_DUMP_ENV, Constellation, Hand};
use crate::device::controller::PimaxController;
use crate::device::session::Event;
use crate::device::slam::Slam;
use crate::device::slam::calibration;
use crate::device::tracking::Tracking;
use crate::util::env_flag;
use crate::xrt::{xrt_device, xrt_tracking_origin};
use pimax_protocol::calibration::SlamCalibration;
use std::sync::Arc;
use std::sync::atomic::AtomicBool;
use std::sync::mpsc::Receiver;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

const SLAM_ENV: &str = "PIMAX_SLAM";

// TODO: Should probably be based on serial to distinguish multiple pimax headsets
const SLAM_CALIBRATION_FILE: &str = "slam_calibration.xml";

const FIRST_SLAM_FRAME_TIMEOUT: Duration = Duration::from_secs(5);

pub fn slam_wanted() -> bool {
    env_flag(SLAM_ENV, true)
}

pub fn calibration_from_file() -> Option<SlamCalibration> {
    let file = get_config_file(SLAM_CALIBRATION_FILE)?;
    let parsed = SlamCalibration::parse_xml(&file).map_err(|e| e.to_string());
    match parsed {
        Ok(c) => Some(c),
        Err(e) => {
            eprintln!("[pimax] slam_calibration.xml: {e}; reading the device instead");
            None
        }
    }
}

pub fn wait_for_calibration(
    events: &Receiver<Event>,
    deadline: Instant,
) -> Option<SlamCalibration> {
    let remaining = deadline.saturating_duration_since(Instant::now());
    match events.recv_timeout(remaining) {
        Ok(Event::Calibration(c)) => {

            if let Some(calibration_doc) = &c {
                if let Err(e) = write_config_file(SLAM_CALIBRATION_FILE, calibration_doc.as_bytes()) {
                    eprintln!("[pimax] Failed to store slam_calibration.xml: {:?}", e);
                };
            };

            c.map_or(None, |xml| {
                SlamCalibration::parse_xml(&xml)
                    .inspect_err(|e| {
                        eprintln!("[pimax] Failed to parse slam calibration document: {:?}", e);
                    })
                    .ok()
            })
        },
        // Can't happen before the calibration event, but don't wedge if it does.
        Ok(Event::DisplayReady) => None,
        Err(_) => {
            eprintln!("[pimax] timed out waiting for the calibration document");
            None
        }
    }
}

/// Monado must not try to grab the display before the bring-up ladder has run once.
pub fn wait_for_display(events: &Receiver<Event>, deadline: Instant) -> bool {
    loop {
        let remaining = deadline.saturating_duration_since(Instant::now());
        match events.recv_timeout(remaining) {
            Ok(Event::DisplayReady) => return true,
            Ok(Event::Calibration(_)) => continue,
            Err(_) => return false,
        }
    }
}

pub fn start_slam(doc: &SlamCalibration) -> Option<Slam> {
    let calib = calibration::to_slam_calibration(doc);
    let slam = Slam::create(calib)?;
    eprintln!("[pimax] SLAM tracker up with {} cameras", slam.cam_sinks().len());
    Some(slam)
}

fn start_constellation(tracking: &Arc<Tracking>, doc: &SlamCalibration) -> Option<Constellation> {
    let models = [
        LedModel::from_env(led_model::LEFT_ENV),
        LedModel::from_env(led_model::RIGHT_ENV),
    ];
    if models.iter().all(Option::is_none) && std::env::var_os(BLOB_DUMP_ENV).is_none() {
        return None;
    }
    let cams = pimax_protocol::camera::N_CAMS;
    let constellation = Constellation::create(tracking, doc, cams, models)?;
    eprintln!(
        "[pimax] constellation tracker up with {} cameras",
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

pub fn start_cameras(mut cameras: Cameras, tracking: &Arc<Tracking>, doc: Option<&SlamCalibration>) -> Option<Cameras> {
    let offset_ns = doc.map_or(0, calibration::camera_time_offset_ns);
    cameras.start(tracking.clone(), offset_ns).then_some(cameras)
}

/// Basalt drains its IMU queue only once images flow, and a push into a full one blocks.
pub fn spawn_imu_thread(
    cameras: &Cameras,
    tracking: &Arc<Tracking>,
    stop: &Arc<AtomicBool>,
) -> Option<JoinHandle<()>> {
    tracking.slam.get()?;
    if !cameras.wait_for_slam_frames(FIRST_SLAM_FRAME_TIMEOUT) {
        eprintln!("[pimax] no SLAM frames after {FIRST_SLAM_FRAME_TIMEOUT:?}, not feeding it the IMU");
        return None;
    }
    let (tracking, stop) = (tracking.clone(), stop.clone());
    Some(thread::spawn(move || camera::run_imu_thread(tracking, stop)))
}
