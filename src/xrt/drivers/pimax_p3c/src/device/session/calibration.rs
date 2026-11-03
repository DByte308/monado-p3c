use crate::config;
use pimax_protocol::CommandDevice;
use pimax_protocol::calibration::{SlamCalibration, read_slam_calibration_xml};

fn calibration_file(serial: &str) -> String {
    format!("calibration/{serial}.xml")
}

pub(super) fn load(cmd: &CommandDevice, serial: &str) -> Option<SlamCalibration> {
    from_file(serial).or_else(|| store_and_parse(serial, read_from_device(cmd)?))
}

fn from_file(serial: &str) -> Option<SlamCalibration> {
    let file = config::read(calibration_file(serial)).ok()?;
    match SlamCalibration::parse_xml(&file) {
        Ok(c) => Some(c),
        Err(e) => {
            warn!("{}: {e}; reading the device instead", calibration_file(serial));
            None
        }
    }
}

fn read_from_device(cmd: &CommandDevice) -> Option<String> {
    read_slam_calibration_xml(cmd)
        .inspect_err(|e| warn!("could not read the SLAM calibration: {e}"))
        .ok()
}

fn store_and_parse(serial: &str, calibration_doc: String) -> Option<SlamCalibration> {
    if let Err(e) = config::write(calibration_file(serial), calibration_doc.as_bytes()) {
        warn!("Failed to store the SLAM calibration: {e}");
    };

    SlamCalibration::parse_xml(&calibration_doc)
        .inspect_err(|e| warn!("Failed to parse slam calibration document: {:?}", e))
        .ok()
}
