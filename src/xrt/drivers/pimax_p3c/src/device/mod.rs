mod auto_exposure;
pub mod camera;
mod camera_settings;
mod constellation;
mod controller;
mod frame;
mod hmd;
mod math;
pub mod session;
mod slam;
mod tracking;

use crate::xrt::{xrt_device, xrt_prober};
use pimax_protocol::CommandDevice;
use pimax_protocol::cmd::read_sn::CmdReadSn;
use session::Interfaces;

fn probe_serial(cmd: &CommandDevice) -> Option<String> {
    cmd.query(&CmdReadSn).ok()
}

pub(crate) fn create_devices(xp: *mut xrt_prober, interfaces: Interfaces) -> Vec<*mut xrt_device> {
    let Some(serial) = probe_serial(&interfaces.cmd) else {
        eprintln!("[pimax] could not read the serial number");
        return Vec::new();
    };
    let (hmd, controllers) = hmd::create(xp, &serial, interfaces);
    std::iter::once(hmd).chain(controllers).collect()
}
