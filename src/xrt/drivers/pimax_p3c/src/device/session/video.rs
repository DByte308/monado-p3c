use super::command::CommandSession;
use pimax_protocol::cmd::get_video_ctrl_info::CmdGetVideoCtrlInfo;
use pimax_protocol::cmd::video_ctrl::{CmdVideoCtrl, GpuType};
use crate::device::hmd::PimaxP3CHmdDisplay;
use pimax_protocol::{CommandDevice, Error};
use std::thread::sleep;

use std::time::{Duration, Instant};

const CAMERA_SETTINGS_INTERVAL: Duration = Duration::from_millis(500);

const GPU_ENV: &str = "PIMAX_GPU";

/// `PIMAX_GPU`: `nvidia` (default) or `amd`.
fn gpu_type() -> GpuType {
    match crate::util::option_str(GPU_ENV).map(|v| v.trim().to_ascii_lowercase()) {
        None => GpuType::Nvidia,
        Some(v) if v.is_empty() || v == "nvidia" => GpuType::Nvidia,
        Some(v) if v == "amd" => GpuType::Amd,
        Some(v) => {
            warn!("{GPU_ENV}={v}: expected nvidia or amd; using nvidia");
            GpuType::Nvidia
        }
    }
}

/// Starts video and returns the refresh rate sent to the headset.
pub(super) fn start_video(cmd: &CommandDevice, model: PimaxP3CHmdDisplay, serial: &str) -> Result<u8, Error> {
    cmd.query(&CmdVideoCtrl::SetWorkMode(gpu_type()))?;
    match cmd.query(&CmdGetVideoCtrlInfo) {
        Ok(payload) => debug!("GetVideoCtrlInfo -> {payload:02X?}"),
        Err(e) => warn!("GetVideoCtrlInfo: {e}"),
    }
    sleep(Duration::from_secs(6));
    let rate_hz = super::refresh_hz(model);
    cmd.query(&CmdVideoCtrl::SetRate(rate_hz))?;
    cmd.query(&CmdVideoCtrl::Start)?;
    // The headset display comes up about a second after this; keep its EDID for the next session's rate.
    super::edid::store_when_up(serial.to_string(), rate_hz);
    Ok(rate_hz)
}

impl CommandSession {
    pub(super) fn apply_camera_settings(&mut self) -> Result<(), Error> {
        if self.camera_settings_checked.elapsed() < CAMERA_SETTINGS_INTERVAL {
            return Ok(());
        }
        self.camera_settings_checked = Instant::now();
        if matches!(self.tracking.slam.get(), None)
            && matches!(self.tracking.constellation.get(), None)
        {
            return Ok(());
        }
        let settings = self.tracking.camera_settings.to_cmd();
        match self.cmd.query(&settings) {
            Ok(payload) => debug!(
                "camera settings: visual {} us gain {}, IR {} us gain {}, result = {}",
                settings.exposure_visual_us,
                settings.analog_gain_visual,
                settings.exposure_ir_us,
                settings.analog_gain_ir,
                payload.first().unwrap_or(&0u8)
            ),
            Err(e) => warn!("camera settings failed: {e}"),
        }
        Ok(())
    }
}
