pub mod bringup;
mod calibration;
mod command;
mod controls;
mod edid;
mod extras;
mod log;
mod status_file;
pub(crate) mod status;
pub mod usb_thread;
mod video;
pub(crate) mod volume_keys;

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
/// never reach it. Without a readable headset EDID only the model default is used. Resolved once per process,
/// first right before the rate is sent (after the headset's video work mode is set, when its display is up).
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
        match &rates {
            Some(r) => info!("headset display modes: {r:?} Hz"),
            None => warn!("no headset EDID found; refresh rate stays at the model default {default} Hz"),
        }
        let Some(rates) = rates else { return default };
        let listed = |hz: i64| u32::try_from(hz).is_ok_and(|hz| rates.contains(&hz));
        if requested > 0 && i64::from(default) != requested {
            if let (true, Ok(hz)) = (listed(requested), u8::try_from(requested)) {
                return hz;
            }
            warn!("{REFRESH_HZ_ENV}={requested} is not offered by this headset; using the default instead");
        }
        if listed(default.into()) {
            return default;
        }
        // The model default is not listed either: the highest listed rate below it, else the lowest listed one.
        // (edid_rates only returns 24..=255 Hz, so the conversion cannot fail.)
        let hz = rates.range(..=u32::from(default)).next_back().or_else(|| rates.first()).copied();
        let hz = hz.and_then(|hz| u8::try_from(hz).ok()).unwrap_or(default);
        warn!("the model default {default} Hz is not offered by this headset; using {hz} Hz");
        hz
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
