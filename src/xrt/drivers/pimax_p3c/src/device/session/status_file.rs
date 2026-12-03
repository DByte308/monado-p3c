//! Periodic JSON status snapshot for external UIs (Envision): `$XDG_RUNTIME_DIR/pimax-p3c/status.json`.
//! Written to `status.json.tmp` and renamed, so readers never see a partial file. Never removed.

use super::bringup::DeviceInfo;
use crate::device::constellation::Hand;
use crate::device::tracking::Tracking;
use crate::util::{now_ns, option_bool};
use serde_json::{Value, json};
use std::path::PathBuf;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

const WRITE_INTERVAL: Duration = Duration::from_secs(1);
const CONTROLLER_TIMEOUT_NS: i64 = 2_000_000_000;

pub(super) struct StatusFile {
    dir: PathBuf,
    model: &'static str,
    serial: String,
    info: DeviceInfo,
    refresh_hz: u8,
    last_write: Option<Instant>,
    warned: bool,
}

impl StatusFile {
    pub(super) fn new(model: &'static str, serial: &str, info: DeviceInfo, refresh_hz: u8) -> Option<Self> {
        let Some(runtime_dir) = std::env::var_os("XDG_RUNTIME_DIR").filter(|d| !d.is_empty()) else {
            warn!("XDG_RUNTIME_DIR is not set; not writing the status file");
            return None;
        };
        Some(Self {
            dir: PathBuf::from(runtime_dir).join("pimax-p3c"),
            model,
            serial: serial.to_owned(),
            info,
            refresh_hz,
            last_write: None,
            warned: false,
        })
    }

    /// Call often; writes at most once a second.
    pub(super) fn tick(&mut self, tracking: &Tracking) {
        if self.last_write.is_some_and(|t| t.elapsed() < WRITE_INTERVAL) {
            return;
        }
        self.last_write = Some(Instant::now());
        if let Err(e) = self.write(&self.snapshot(tracking)) {
            if !self.warned {
                warn!("could not write the status file in {}: {e}", self.dir.display());
                self.warned = true;
            }
        }
    }

    fn write(&self, value: &Value) -> std::io::Result<()> {
        std::fs::create_dir_all(&self.dir)?;
        let tmp = self.dir.join("status.json.tmp");
        std::fs::write(&tmp, serde_json::to_vec(value).unwrap_or_default())?;
        std::fs::rename(tmp, self.dir.join("status.json"))
    }

    fn snapshot(&self, tracking: &Tracking) -> Value {
        let now = now_ns();
        let controller = |hand: Hand| {
            let connected = tracking.controller_status[hand as usize]
                .lock()
                .unwrap()
                .as_ref()
                .is_some_and(|l| now - l.timestamp_ns < CONTROLLER_TIMEOUT_NS);
            let battery_percent = tracking.controller_battery(hand, now, CONTROLLER_TIMEOUT_NS);
            json!({ "connected": connected, "battery_percent": battery_percent })
        };
        let ipd_mm = tracking.ipd_meters().map(|m| (m as f64 * 100_000.0).round() / 100.0);
        let auto_ipd = tracking.auto_ipd_status.lock().unwrap().clone();
        let unix_ms = SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |d| d.as_millis() as u64);
        json!({
            "version": 1,
            "updated_unix_ms": unix_ms,
            "model": self.model,
            "serial": self.serial,
            "firmware": self.info.firmware,
            "device_check": self.info.device_check,
            "refresh_hz": self.refresh_hz,
            "ipd_mm": ipd_mm,
            "auto_ipd": {
                "state": auto_ipd.state,
                "at": auto_ipd.at,
                "target_ipd_mm": auto_ipd.target_ipd_mm,
                "message": auto_ipd.message,
            },
            "eye_tracking": {
                "enabled": option_bool("PIMAX_EYE_TRACKING", true),
                "calibrated": crate::device::eye::calib_coeffs().is_some(),
                // The correction actually applied (parsed PIMAX_EYE_CALIB); a recalibration is fitted on top of it.
                "calib": crate::device::eye::calib_coeffs(),
            },
            "foveation": option_bool("PIMAX_FOVEATION", true),
            // This driver re-reads settings.json (crate::live), so Envision can skip the restart for live options.
            "live_settings": true,
            "fov_percent": (crate::device::hmd::views::fov_scale() * 100.0).round(),
            "controllers": {
                "left": controller(Hand::Left),
                "right": controller(Hand::Right),
            },
        })
    }
}
