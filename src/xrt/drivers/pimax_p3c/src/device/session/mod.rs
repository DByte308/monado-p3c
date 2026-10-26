mod command;
mod eye_tracking;
mod log;
mod status;
mod usb_thread;
mod video;

pub use usb_thread::{Event, run_usb_thread};

use pimax_protocol::log::LogStream;
use pimax_protocol::{CommandDevice, ControllerStatusStream, HmdStatusStream};

const DEFAULT_REFRESH_HZ: u8 = 90;
const REFRESH_HZ_ENV: &str = "PIMAX_REFRESH_HZ";
pub const LOG_ENV: &str = "PIMAX_LOG";

pub struct Interfaces {
    pub cmd: CommandDevice,
    pub imu_1khz: HmdStatusStream,
    pub imu_500hz: Option<ControllerStatusStream>,
    pub mcu_log: Option<LogStream>,
    pub panel_log: Option<LogStream>,
}
