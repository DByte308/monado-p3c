use super::command::CommandSession;
use super::{DEFAULT_REFRESH_HZ, REFRESH_HZ_ENV};
use crate::util::env_or;
use pimax_protocol::Error;
use pimax_protocol::cmd::get_video_ctrl_info::CmdGetVideoCtrlInfo;
use pimax_protocol::cmd::video_ctrl::{CmdVideoCtrl, GpuType};
use std::thread::sleep;

use std::time::{Duration, Instant};

/// So a slider drag sends at most a couple of requests a second.
const CAMERA_SETTINGS_INTERVAL: Duration = Duration::from_millis(500);

pub fn refresh_hz() -> u8 {
    env_or(REFRESH_HZ_ENV, DEFAULT_REFRESH_HZ)
}

impl CommandSession {
    pub(super) fn start_video(&mut self, rate_hz: u8) -> Result<(), Error> {
        self.cmd
            .query(&CmdVideoCtrl::SetWorkMode(GpuType::Nvidia))?;
        match self.cmd.query(&CmdGetVideoCtrlInfo) {
            Ok(payload) => eprintln!("[pimax] GetVideoCtrlInfo -> {payload:02X?}"),
            Err(e) => eprintln!("[pimax] GetVideoCtrlInfo: {e}"),
        }
        sleep(Duration::from_secs(6));
        self.cmd.query(&CmdVideoCtrl::SetRate(rate_hz))?;
        self.cmd.query(&CmdVideoCtrl::Start)?;

        self.required_rate = rate_hz;
        self.camera_settings_sent = None;
        Ok(())
    }

    pub(super) fn apply_camera_settings(&mut self) -> Result<(), Error> {
        if self.camera_settings_checked.elapsed() < CAMERA_SETTINGS_INTERVAL {
            return Ok(());
        }
        self.camera_settings_checked = Instant::now();
        let settings = self.tracking.camera_settings.to_cmd();
        // if let Some(prev_settings) = &self.camera_settings_sent
        //     && *prev_settings == settings
        // {
        //     return Ok(());
        // }
        match self.cmd.query(&settings) {
            Ok(payload) => {
                eprintln!(
                    "[pimax] camera settings: visual {} us gain {}, IR {} us gain {}, result = {}",
                    settings.exposure_visual_us,
                    settings.analog_gain_visual,
                    settings.exposure_ir_us,
                    settings.analog_gain_ir,
                    payload.first().unwrap_or(&0u8)
                );
                self.camera_settings_sent = Some(settings);
            }
            Err(e) => eprintln!("[pimax] camera settings failed: {e}"),
        }
        Ok(())
    }

    pub(super) fn apply_camera_settings_now(&mut self) -> Result<(), Error> {
        self.camera_settings_checked = Instant::now() - CAMERA_SETTINGS_INTERVAL;
        self.apply_camera_settings()
    }
}
