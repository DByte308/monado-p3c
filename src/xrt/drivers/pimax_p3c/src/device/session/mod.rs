pub mod bringup;
mod calibration;
mod command;
mod edid;
mod extras;
mod log;
mod status_file;
pub(crate) mod status;
pub mod usb_thread;
mod video;

use crate::device::hmd::PimaxP3CHmdDisplay;
use crate::util::option_num;
use std::sync::OnceLock;
use std::thread::sleep;
use std::time::Duration;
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
/// The refresh rate sent to the headset. A requested rate (PIMAX_REFRESH_HZ) is only used if the headset's own
/// display lists it in its EDID: the rate goes to the headset unchecked, and a rate the panel cannot drive must
/// never reach it. Without a readable headset EDID only the model default is used. Resolved once per process.
pub fn refresh_hz(model: PimaxP3CHmdDisplay) -> u8 {
    static RATE: OnceLock<u8> = OnceLock::new();
    *RATE.get_or_init(|| {
        let default = default_refresh_hz(model);
        let requested = option_num(REFRESH_HZ_ENV, 0);
        // The headset's display may still be coming up right after power-on.
        let mut rates = edid::headset_rates();
        for _ in 0..10 {
            if rates.is_some() {
                break;
            }
            sleep(Duration::from_millis(300));
            rates = edid::headset_rates();
        }
        match (&rates, requested) {
            (Some(r), _) => info!("headset display modes: {r:?} Hz"),
            (None, _) => warn!("no headset EDID found; refresh rate stays at the model default {default} Hz"),
        }
        let supported = |hz: i64| rates.as_ref().is_some_and(|r| u32::try_from(hz).is_ok_and(|hz| r.contains(&hz)));
        if requested > 0 && i64::from(default) != requested {
            if supported(requested) {
                return requested as u8;
            }
            warn!("{REFRESH_HZ_ENV}={requested} is not offered by this headset; using {default} Hz instead");
        }
        if rates.is_some() && !supported(default.into()) {
            // The model default is not in the EDID either: pick the highest listed rate at or below it.
            if let Some(&hz) = rates.as_ref().and_then(|r| r.range(..=u32::from(default)).next_back()) {
                warn!("the model default {default} Hz is not offered by this headset; using {hz} Hz");
                return hz as u8;
            }
        }
        default
    })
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
