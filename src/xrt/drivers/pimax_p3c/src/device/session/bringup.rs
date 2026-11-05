use super::command::CommandSession;
use super::log::LogSession;
use super::status::StatusSession;
use super::usb_thread::UsbThreads;
use super::{calibration, extras, refresh_hz, video, Interfaces};
use crate::device::hmd::PimaxP3CHmdDisplay;
use crate::device::tracking::Tracking;

use pimax_protocol::calibration::SlamCalibration;
use pimax_protocol::cmd::read_imu_config::CmdReadImuConfig;
use pimax_protocol::cmd::read_sn::CmdReadSn;
use pimax_protocol::cmd::vision_sts::{CmdVisionSts1, SuperOpticalEngine};
use pimax_protocol::device::PimaxSubDevice;
use pimax_protocol::status::imu::{CONTROLLER_FORMAT, HMD_FORMAT};
use pimax_protocol::{CommandDevice, ControllerStatusStream, HmdStatusStream, ImuFormat};
use std::sync::Arc;
use std::sync::atomic::AtomicBool;
use std::thread;
use std::thread::{sleep, JoinHandle};
use std::time::Duration;

pub struct Identity {
    pub serial: String,
    pub model: PimaxP3CHmdDisplay,
}

pub fn identify(cmd: &CommandDevice, model: PimaxP3CHmdDisplay) -> Option<Identity> {
    let serial = cmd
        .query(&CmdReadSn)
        .inspect_err(|e| error!("could not read the serial number: {e}"))
        .ok()?;
    Some(Identity {
        serial,
        model: resolve_crystal_super_engine(cmd, model),
    })
}

fn resolve_crystal_super_engine(cmd: &CommandDevice, model: PimaxP3CHmdDisplay) -> PimaxP3CHmdDisplay {
    if model != PimaxP3CHmdDisplay::CrystalSuper50PPD {
        return model;
    }
    match cmd.query(&CmdVisionSts1) {
        Ok(SuperOpticalEngine::Ultrawide) => PimaxP3CHmdDisplay::CrystalSuperUltrawide,
        Ok(SuperOpticalEngine::Oled) => PimaxP3CHmdDisplay::CrystalSuperOLED,
        Ok(SuperOpticalEngine::Ppd50) => PimaxP3CHmdDisplay::CrystalSuper50PPD,
        Ok(SuperOpticalEngine::Ppd57) => PimaxP3CHmdDisplay::CrystalSuper57PPD,
        Err(e) => {
            warn!("could not read the optical engine, assuming 50 PPD: {e}");
            model
        }
    }
}

pub struct BringUp {
    pub calibration: Option<SlamCalibration>,
    pub lighthouse_plate: bool,
    pub sessions: Sessions,
}

pub struct Sessions {
    cmd: CommandDevice,
    required_rate: u8,
    hmd_status_stream: HmdStatusStream,
    controller_status_stream: Option<ControllerStatusStream>,
    log_thread: Option<JoinHandle<()>>,
    stop: Arc<AtomicBool>,
}

pub fn bring_up(interfaces: Interfaces, serial: &str) -> BringUp {
    let Interfaces {
        cmd,
        mut hmd_status_stream,
        mut controller_status_stream,
        mcu_log,
        panel_log,
        model,
    } = interfaces;

    let stop = Arc::new(AtomicBool::new(false));
    let log_thread = LogSession::spawn(mcu_log, panel_log, stop.clone());

    let calibration = calibration::load(&cmd, serial);

    let rate_hz = refresh_hz(model);
    let required_rate = match video::start_video(&cmd, rate_hz) {
        Ok(()) => rate_hz,
        Err(e) => {
            error!("video bring-up failed: {e}");
            0
        }
    };
    if let Err(e) = extras::activate_eye_tracker(&cmd) {
        warn!("eye tracking enable failed {e}")
    }
    let lighthouse_plate = extras::activate_lighthouse_pogo(&cmd).unwrap_or_else(|e| {
        warn!("lighthouse pogo enable failed {e}");
        false
    });

    let (hmd, controller_left, controller_right) =
        read_imu_config(&cmd).unwrap_or((HMD_FORMAT, CONTROLLER_FORMAT, CONTROLLER_FORMAT));
    hmd_status_stream.set_format(hmd);
    if let Some(s) = controller_status_stream.as_mut() {
        s.set_format(controller_left, controller_right);
    }

    // Give the display and other stuff time to start up
    sleep(Duration::from_secs(5));

    BringUp {
        calibration,
        lighthouse_plate,
        sessions: Sessions {
            cmd,
            required_rate,
            hmd_status_stream,
            controller_status_stream,
            log_thread,
            stop,
        },
    }
}

fn read_imu_config(cmd: &CommandDevice) -> Option<(ImuFormat, ImuFormat, ImuFormat)> {
    let read = |device| cmd.query(&CmdReadImuConfig(device)).ok().map(Into::into);
    Some((
        read(PimaxSubDevice::Hmd)?,
        read(PimaxSubDevice::ControllerLeft)?,
        read(PimaxSubDevice::ControllerRight)?,
    ))
}

impl Sessions {
    pub fn start(self, tracking: Arc<Tracking>) -> UsbThreads {
        let Self {
            cmd,
            required_rate,
            hmd_status_stream,
            controller_status_stream,
            log_thread,
            stop,
        } = self;

        let status_thread = thread::spawn({
            let (tracking, stop) = (tracking.clone(), stop.clone());
            move || {
                let mut status =
                    StatusSession::new(hmd_status_stream, controller_status_stream, tracking, stop);
                if let Err(e) = status.run() {
                    error!("status streams dropped, restart Monado to reconnect: {e}");
                }
            }
        });

        let mut session = CommandSession::new(cmd, required_rate, tracking, stop.clone());
        let usb_thread = thread::spawn(move || {
            if let Err(e) = session.run() {
                error!("device dropped, restart Monado to reconnect: {e}");
            }
        });

        UsbThreads {
            stop,
            log_thread,
            status_thread,
            usb_thread,
        }
    }
}
