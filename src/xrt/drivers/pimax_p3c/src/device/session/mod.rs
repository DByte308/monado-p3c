pub mod bringup;
mod calibration;
mod command;
mod extras;
mod log;
mod status_file;
pub(crate) mod status;
pub mod usb_thread;
mod video;

use crate::device::hmd::PimaxP3CHmdDisplay;
use crate::util::option_num;
use pimax_protocol::log::LogStream;
use pimax_protocol::{CommandDevice, ControllerStatusStream, HmdStatusStream};

const REFRESH_HZ_ENV: &str = "PIMAX_REFRESH_HZ";
const CAMERA_HZ_ENV: &str = "PIMAX_CAMERA_HZ";

fn default_refresh_hz(model: PimaxP3CHmdDisplay) -> u8 {
    match model {
        PimaxP3CHmdDisplay::DreamAirSE => 72,
        PimaxP3CHmdDisplay::CrystalLight => 120,
        PimaxP3CHmdDisplay::CrystalSuper50PPD
        | PimaxP3CHmdDisplay::CrystalSuper57PPD
        | PimaxP3CHmdDisplay::CrystalSuperUltrawide
        | PimaxP3CHmdDisplay::CrystalSuperOLED
        | PimaxP3CHmdDisplay::DreamAir => 90,
    }
}
pub fn refresh_hz(model: PimaxP3CHmdDisplay) -> u8 {
    option_num(REFRESH_HZ_ENV, default_refresh_hz(model) as i64) as u8
}

pub fn camera_hz() -> u8 {
    option_num(CAMERA_HZ_ENV, 50) as u8
}

pub struct Interfaces {
    pub cmd: CommandDevice,
    pub hmd_status_stream: HmdStatusStream,
    pub controller_status_stream: Option<ControllerStatusStream>,
    pub mcu_log: Option<LogStream>,
    pub panel_log: Option<LogStream>,
    pub model: PimaxP3CHmdDisplay,
}
