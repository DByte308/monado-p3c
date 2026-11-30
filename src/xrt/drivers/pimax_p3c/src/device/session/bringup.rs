use super::command::CommandSession;
use super::log::LogSession;
use super::status_file::StatusFile;
use super::status::{ControllerReportStream, StatusSession};
use super::usb_thread::UsbThreads;
use super::{Interfaces, calibration, extras, refresh_hz, video};
use crate::device::hmd::PimaxP3CHmdDisplay;
use crate::device::tracking::Tracking;

use pimax_protocol::calibration::SlamCalibration;
use pimax_protocol::cmd::read_imu_config::CmdReadImuConfig;
use pimax_protocol::cmd::device_check::CmdDeviceCheck;
use pimax_protocol::cmd::read_sn::CmdReadSn;
use pimax_protocol::cmd::soft_ver::CmdSoftVer;
use pimax_protocol::cmd::vision_sts::{CmdVisionSts1, SuperOpticalEngine};
use pimax_protocol::device::PimaxSubDevice;
use pimax_protocol::status::imu::{CONTROLLER_FORMAT, HMD_FORMAT};
use pimax_protocol::{CommandDevice, ControllerStatusStream, HmdStatusStream, ImuFormat};
use std::sync::Arc;
use std::sync::atomic::AtomicBool;
use std::thread;
use std::thread::JoinHandle;

pub struct Identity {
    pub serial: String,
    pub model: PimaxP3CHmdDisplay,
}

pub fn identify(cmd: &CommandDevice, model: PimaxP3CHmdDisplay) -> Option<Identity> {
    let serial = cmd
        .query(&CmdReadSn(PimaxSubDevice::Hmd))
        .inspect_err(|e| error!("could not read the serial number: {e}"))
        .ok()?;
    Some(Identity {
        serial,
        model: resolve_crystal_super_engine(cmd, model),
    })
}

fn parse_optical_engine_override() -> Option<PimaxP3CHmdDisplay> {
    let raw = std::env::var("PIMAX_OPTICAL_ENGINE").ok()?;
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return None;
    }
    match trimmed.to_ascii_lowercase().as_str() {
        "ultrawide" | "uw" => Some(PimaxP3CHmdDisplay::CrystalSuperUltrawide),
        "50ppd" | "50" => Some(PimaxP3CHmdDisplay::CrystalSuper50PPD),
        "57ppd" | "57" => Some(PimaxP3CHmdDisplay::CrystalSuper57PPD),
        "oled" | "micro-oled" | "microoled" => Some(PimaxP3CHmdDisplay::CrystalSuperOLED),
        _ => {
            warn!(
                "ignoring unknown PIMAX_OPTICAL_ENGINE='{trimmed}' (expected ultrawide, 50ppd, 57ppd, or oled)"
            );
            None
        }
    }
}

fn resolve_crystal_super_engine(
    cmd: &CommandDevice,
    model: PimaxP3CHmdDisplay,
) -> PimaxP3CHmdDisplay {
    if model != PimaxP3CHmdDisplay::CrystalSuper50PPD {
        return model;
    }
    if let Some(override_model) = parse_optical_engine_override() {
        info!("PIMAX_OPTICAL_ENGINE override: using {}", override_model.display_name());
        return override_model;
    }
    match cmd.query(&CmdVisionSts1) {
        Ok(SuperOpticalEngine::Ultrawide) => PimaxP3CHmdDisplay::CrystalSuperUltrawide,
        Ok(SuperOpticalEngine::Oled) => PimaxP3CHmdDisplay::CrystalSuperOLED,
        Ok(SuperOpticalEngine::Ppd50) => PimaxP3CHmdDisplay::CrystalSuper50PPD,
        Ok(SuperOpticalEngine::Ppd57) => PimaxP3CHmdDisplay::CrystalSuper57PPD,
        Err(pimax_protocol::Error::UnexpectedPayload(ref p)) if p.len() == 2 && p[0] == 0x01 => {
            let raw = p[1];
            let engine_type = (raw >> 4) & 0x0f;
            let flags = raw & 0x0f;
            let resolved = match engine_type {
                1 => Some(PimaxP3CHmdDisplay::CrystalSuper57PPD),
                2 => Some(PimaxP3CHmdDisplay::CrystalSuper50PPD),
                3 => Some(PimaxP3CHmdDisplay::CrystalSuperOLED),
                4 => Some(PimaxP3CHmdDisplay::CrystalSuperUltrawide),
                _ => None,
            };
            if let Some(m) = resolved {
                warn!(
                    "optical engine returned 0x{raw:02X} (type={engine_type}, flags=0x{flags:X}); using {}",
                    m.display_name()
                );
                m
            } else {
                warn!("could not read the optical engine (raw 0x{raw:02X}), assuming 50 PPD");
                model
            }
        }
        Err(e) => {
            warn!("could not read the optical engine, assuming 50 PPD: {e}");
            model
        }
    }
}

/// Firmware and self-test results, for the log and the status file. Failures only warn.
#[derive(Clone, Default)]
pub struct DeviceInfo {
    pub firmware: Option<String>,
    pub device_check: Option<String>,
}

fn printable_or_hex(bytes: &[u8]) -> String {
    let end = bytes.iter().rposition(|&b| b != 0).map_or(0, |i| i + 1);
    let bytes = &bytes[..end];
    if !bytes.is_empty() && bytes.iter().all(|b| (0x20..0x7F).contains(b)) {
        String::from_utf8_lossy(bytes).into_owned()
    } else {
        bytes.iter().map(|b| format!("{b:02X}")).collect::<Vec<_>>().join(" ")
    }
}

impl DeviceInfo {
    fn query(cmd: &CommandDevice) -> Self {
        let mut firmware = Vec::new();
        // The MCU does not answer this command.
        for (name, device) in [("HMD", PimaxSubDevice::Hmd)] {
            match cmd.query(&CmdSoftVer { cmd_opt: device }) {
                Ok(payload) => {
                    let text = printable_or_hex(&payload);
                    info!("software version ({name}): {text} (raw {payload:02X?})");
                    if !text.is_empty() {
                        firmware.push(if device == PimaxSubDevice::Hmd { text } else { format!("{name} {text}") });
                    }
                }
                Err(e) => warn!("could not read the software version ({name}): {e}"),
            }
        }
        let device_check = match cmd.query(&CmdDeviceCheck) {
            Ok(check) => {
                let text = check
                    .subsystems()
                    .filter(|&(_, exists, _)| exists)
                    .map(|(name, _, ok)| format!("{name}={}", if ok { "ok" } else { "FAIL" }))
                    .collect::<Vec<_>>()
                    .join(", ");
                info!("device check: {:#X}: {text}", check.status);
                Some(text)
            }
            Err(e) => {
                warn!("device check failed: {e}");
                None
            }
        };
        Self {
            firmware: (!firmware.is_empty()).then(|| firmware.join("; ")),
            device_check,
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
    status_file: Option<StatusFile>,
    hmd_status_stream: HmdStatusStream,
    controller_status_stream: Option<ControllerStatusStream>,
    log_thread: Option<JoinHandle<()>>,
    stop: Arc<AtomicBool>,
    upscale_supported: bool,
}

pub fn bring_up(interfaces: Interfaces, identity: &Identity) -> BringUp {
    let serial = identity.serial.as_str();
    let Interfaces {
        cmd,
        mut hmd_status_stream,
        mut controller_status_stream,
        mcu_log,
        panel_log,
        model: _,
    } = interfaces;
    let model = identity.model;

    let stop = Arc::new(AtomicBool::new(false));
    let log_thread = LogSession::spawn(mcu_log, panel_log, stop.clone());

    let calibration = calibration::load(&cmd, serial);
    let device_info = DeviceInfo::query(&cmd);

    super::set_headset_serial(serial);
    let required_rate = match video::start_video(&cmd, model, serial) {
        Ok(rate_hz) => rate_hz,
        Err(e) => {
            error!("video bring-up failed: {e}");
            0
        }
    };
    extras::apply_ipd(&cmd);
    if let Err(e) = extras::activate_eye_tracker(&cmd) {
        warn!("eye tracking enable failed {e}")
    }
    let lighthouse_plate = extras::activate_lighthouse_pogo(&cmd).unwrap_or_else(|e| {
        warn!("lighthouse pogo enable failed {e}");
        false
    });

    let hmd = read_imu_format(&cmd, PimaxSubDevice::Hmd, "headset", HMD_FORMAT);
    hmd_status_stream.set_format(hmd);
    if let Some(s) = controller_status_stream.as_mut() {
        let left = read_imu_format(&cmd, PimaxSubDevice::ControllerLeft, "left controller", CONTROLLER_FORMAT);
        let right = read_imu_format(&cmd, PimaxSubDevice::ControllerRight, "right controller", CONTROLLER_FORMAT);
        s.set_format(left, right);
    }

    BringUp {
        calibration,
        lighthouse_plate,
        sessions: Sessions {
            cmd,
            required_rate,
            status_file: StatusFile::new(model.variant_name(), serial, device_info, refresh_hz(model)),
            hmd_status_stream,
            controller_status_stream,
            log_thread,
            stop,
            upscale_supported: !model.is_crystal_super(),
        },
    }
}

/// Smallest measuring ranges IMUs are made with; a reply below them (zero, say) is not a real configuration.
const MIN_ACCEL_LIMIT_G: u8 = 2;
const MIN_GYRO_LIMIT_DPS: u16 = 125;

/// The IMU scale of one device, each checked on its own: a failed query or an implausible range (a controller that
/// is not reachable yet can answer with one; a zero range would turn every sample into inf/NaN, a tiny one would
/// scale the gyro to nothing for the whole session) falls back to the known default for that device only.
fn read_imu_format(cmd: &CommandDevice, device: PimaxSubDevice, name: &str, default: ImuFormat) -> ImuFormat {
    match cmd.query(&CmdReadImuConfig(device)) {
        Ok(c) if c.accel_limit_g >= MIN_ACCEL_LIMIT_G && c.gyro_limit_dps >= MIN_GYRO_LIMIT_DPS => {
            info!(
                "{name} IMU: \u{b1}{} g, \u{b1}{} deg/s, {} Hz",
                c.accel_limit_g, c.gyro_limit_dps, c.sample_rate_hz
            );
            c.into()
        }
        Ok(c) => {
            warn!(
                "{name} IMU reported an implausible range (\u{b1}{} g, \u{b1}{} deg/s); using the default",
                c.accel_limit_g, c.gyro_limit_dps
            );
            default
        }
        Err(e) => {
            warn!("{name} IMU range could not be read ({e}); using the default");
            default
        }
    }
}

impl Sessions {
    pub fn start(self, tracking: Arc<Tracking>) -> UsbThreads {
        let Self {
            cmd,
            required_rate,
            status_file,
            hmd_status_stream,
            controller_status_stream,
            log_thread,
            stop,
            upscale_supported,
        } = self;

        let hmd_status_thread =
            StatusSession::spawn_thread(hmd_status_stream, tracking.clone(), stop.clone());
        let controller_status_thread = controller_status_stream
            .map(|stream| StatusSession::spawn_thread(ControllerReportStream(stream), tracking.clone(), stop.clone()));

        let mut session =
            CommandSession::new(cmd, required_rate, tracking, status_file, stop.clone(), upscale_supported);
        let usb_thread = thread::spawn(move || {
            if let Err(e) = session.run() {
                error!("device dropped, restart Monado to reconnect: {e}");
            }
        });

        UsbThreads {
            stop,
            log_thread,
            hmd_status_thread,
            controller_status_thread,
            usb_thread,
        }
    }
}
