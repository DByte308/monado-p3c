pub mod bringup;
mod calibration;
mod command;
mod extras;
mod log;
mod status;
pub mod usb_thread;
mod video;

use pimax_protocol::log::LogStream;
use pimax_protocol::{CommandDevice, ControllerStatusStream, HmdStatusStream};
use crate::device::hmd::PimaxP3CHmdDisplay;

const DEFAULT_REFRESH_HZ: u8 = 90;
const REFRESH_HZ_ENV: &str = "PIMAX_REFRESH_HZ";

pub struct Interfaces {
    pub cmd: CommandDevice,
    pub hmd_status_stream: HmdStatusStream,
    pub controller_status_stream: Option<ControllerStatusStream>,
    pub mcu_log: Option<LogStream>,
    pub panel_log: Option<LogStream>,
    pub model: PimaxP3CHmdDisplay,
}
