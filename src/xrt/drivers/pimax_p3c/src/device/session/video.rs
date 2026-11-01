use super::command::CommandSession;
use super::{DEFAULT_REFRESH_HZ, REFRESH_HZ_ENV};
use crate::util::option_num;
use pimax_protocol::Error;
use pimax_protocol::cmd::get_video_ctrl_info::CmdGetVideoCtrlInfo;
use pimax_protocol::cmd::video_ctrl::{CmdVideoCtrl, GpuType};
use std::thread::sleep;

use std::time::{Duration, Instant};

const CAMERA_SETTINGS_INTERVAL: Duration = Duration::from_millis(500);

pub fn refresh_hz() -> u8 {
    option_num(REFRESH_HZ_ENV, DEFAULT_REFRESH_HZ.into()) as u8
}

impl CommandSession {
    pub(super) fn start_video(&mut self, rate_hz: u8) -> Result<(), Error> {
        self.cmd
            .query(&CmdVideoCtrl::SetWorkMode(GpuType::Nvidia))?;
        match self.cmd.query(&CmdGetVideoCtrlInfo) {
            Ok(payload) => debug!("GetVideoCtrlInfo -> {payload:02X?}"),
            Err(e) => warn!("GetVideoCtrlInfo: {e}"),
        }
        sleep(Duration::from_secs(6));
        self.cmd.query(&CmdVideoCtrl::SetRate(rate_hz))?;
        self.cmd.query(&CmdVideoCtrl::Start)?;

        self.required_rate = rate_hz;
        Ok(())
    }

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
