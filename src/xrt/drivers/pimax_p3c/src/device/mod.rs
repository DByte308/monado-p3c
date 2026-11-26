pub mod camera;
pub mod eye;
mod constellation;
mod controller;
pub mod hmd;
pub mod session;
mod slam;
pub(crate) mod smoothing;
mod tracking;

use crate::device::hmd::distortion::PimaxDeviceConfig;
use crate::device::tracking::Tracking;
use monado_sys::{xrt_device, xrt_prober};
use session::Interfaces;
use session::bringup;
use std::sync::Arc;
use std::thread::sleep;
use std::time::Duration;
use crate::util::option_num;

const DISPLAY_WAIT_ENV_SECS: &str = "PIMAX_DISPLAY_WAIT_SECS";
pub fn display_wait_secs() -> u64 {
    option_num(DISPLAY_WAIT_ENV_SECS, 5) as u64
}

pub(crate) fn create_devices(xp: *mut xrt_prober, interfaces: Interfaces) -> Vec<*mut xrt_device> {
    let Some(identity) = bringup::identify(&interfaces.cmd, interfaces.model) else {
        return Vec::new();
    };
    info!(
        "Initializing {}, serial: {}",
        identity.model.display_name(),
        identity.serial
    );

    let config = match PimaxDeviceConfig::load(identity.model) {
        Ok(config) => config,
        Err(e) => {
            error!("display config: {e}");
            return Vec::new();
        }
    };

    let headset = bringup::bring_up(interfaces, &identity);

    let tracking = Arc::new(Tracking::new(config.display_in_imu()));
    let usb_threads = headset.sessions.start(tracking.clone());

    // Give the display and other stuff time to start up
    sleep(Duration::from_secs(display_wait_secs()));

    let (hmd, controllers) = hmd::create(
        xp,
        &identity,
        config,
        tracking,
        usb_threads,
        headset.calibration.as_ref(),
        headset.lighthouse_plate,
    );
    std::iter::once(hmd).chain(controllers).collect()
}
