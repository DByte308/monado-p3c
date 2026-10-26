use crate::device::tracking::Tracking;
use pimax_protocol::{Error, ImuFormat};
use pimax_protocol::calibration::read_slam_calibration_xml;
use pimax_protocol::cmd::pc_heartbeat::CmdPcHeartbeat;
use pimax_protocol::command::CommandDevice;

use crate::device::constellation::Hand;
use pimax_protocol::cmd::send_controller_haptic::CmdSendControllerHaptic;
use pimax_protocol::device::PimaxSubDevice;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};
use pimax_protocol::cmd::read_imu_config::{CmdReadImuConfig, ImuConfig};
use pimax_protocol::cmd::set_camera_settings::CmdSetCameraSettings;

const HEARTBEAT_INTERVAL: Duration = Duration::from_millis(200);
/// Bounds how late a heartbeat or a `stop` can be noticed.
const CMD_POLL_MS: i32 = 10;

pub(super) struct CommandSession {
    pub(super) cmd: CommandDevice,
    pub(super) tracking: Arc<Tracking>,
    pub(super) required_rate: u8,
    last_beat: Instant,
    pub(super) camera_settings_sent: Option<CmdSetCameraSettings>,
    pub(super) camera_settings_checked: Instant,
    /// Must be checked everywhere this thread would otherwise wait, so `destroy` never blocks
    /// for the length of a bring-up settle.
    stop: Arc<AtomicBool>,
}

impl CommandSession {
    pub(super) fn new(cmd: CommandDevice, tracking: Arc<Tracking>, stop: Arc<AtomicBool>) -> Self {
        Self {
            cmd,
            tracking,
            required_rate: 0,
            last_beat: Instant::now(),
            camera_settings_sent: None,
            camera_settings_checked: Instant::now(),
            stop,
        }
    }

    fn stopping(&self) -> bool {
        self.stop.load(Ordering::Relaxed)
    }

    /// Never answered, but the display MCU stays at `pc_alive:0` without it.
    fn beat(&mut self) -> Result<(), Error> {
        if self.last_beat.elapsed() < HEARTBEAT_INTERVAL {
            return Ok(());
        }
        self.cmd.send(&CmdPcHeartbeat {
            required_video_rate: self.required_rate,
        })?;
        self.last_beat = Instant::now();
        Ok(())
    }

    /// The command endpoint's unsolicited status reports pile up unless something reads them.
    pub fn idle(&mut self, timeout_ms: i32) -> Result<(), Error> {
        self.beat()?;
        match self.cmd.read_result(timeout_ms) {
            Ok(_) | Err(Error::MalformedResult(_)) => Ok(()),
            Err(e) => Err(e),
        }
    }

    pub(super) fn read_calibration(&mut self) -> Option<String> {
        read_slam_calibration_xml(&self.cmd)
            .inspect_err(|e| {
                eprintln!("[pimax] could not read the SLAM calibration: {e}");
            })
            .ok()
    }

    pub(super) fn read_imu_config(&mut self) -> Option<(ImuFormat, ImuFormat, ImuFormat)> {
        let hmd = self.cmd.query(&CmdReadImuConfig(PimaxSubDevice::Hmd)).ok()?;
        let controller_left = self.cmd.query(&CmdReadImuConfig(PimaxSubDevice::ControllerLeft)).ok()?;
        let controller_right = self.cmd.query(&CmdReadImuConfig(PimaxSubDevice::ControllerRight)).ok()?;
        Some((hmd.into(), controller_left.into(), controller_right.into()))
    }

    pub(super) fn run(&mut self) -> Result<(), Error> {
        while !self.stopping() {
            self.apply_camera_settings()?;
            if let Some(haptic_frame) = self.tracking.pop_haptic_frame() {
                let device = match haptic_frame.hand {
                    Hand::Left => PimaxSubDevice::ControllerLeft,
                    Hand::Right => PimaxSubDevice::ControllerRight,
                };
                self.cmd.send(&CmdSendControllerHaptic::new(
                    device,
                    haptic_frame.amplitude,
                    haptic_frame.duration_ms,
                ).unwrap())?
            }
            self.idle(CMD_POLL_MS)?;
        }
        Ok(())
    }
}
