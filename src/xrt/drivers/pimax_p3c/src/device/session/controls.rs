//! Headset controls that can change while the session runs (live settings, see `crate::live`):
//! panel brightness, local dimming, display upscaling, and restarting the headset.
//!
//! - `PIMAX_BRIGHTNESS`     1..=100, sent whenever it changes (unset: the headset keeps its own setting)
//! - `PIMAX_LOCAL_DIMMING`  0..=100, sent via Vision KV `ld_level` whenever it changes (unset: keeps headset default)
//! - `PIMAX_UPSCALE`        "1" on, "0" or unset off (the bring-up sequence switches upscaling off, so off is the state
//!   a session starts in; going back to unset switches it off again)
//! - `PIMAX_RESTART_AT`     a Unix time in milliseconds, read from the live file only (never from the environment or a
//!   stored setting); the headset restarts at most once per session, and only for a request newer than the
//!   service's start.

use pimax_protocol::cmd::kv_read::CmdKvRead;
use pimax_protocol::cmd::{Command, Query};
use pimax_protocol::device::PimaxSubDevice;
use pimax_protocol::{CmdResult, CommandDevice, Error, Matcher};

const BRIGHTNESS_ENV: &str = "PIMAX_BRIGHTNESS";
const LOCAL_DIMMING_ENV: &str = "PIMAX_LOCAL_DIMMING";
const UPSCALE_ENV: &str = "PIMAX_UPSCALE";
const RESTART_ENV: &str = "PIMAX_RESTART_AT";
const IPD_ENV: &str = "PIMAX_IPD_MM";

/// Move the motorized lenses to the given IPD in mm (58..=72).
///
/// Crystal Super (P3C) wire frame: `00 58 06 5C 05 01 <u16 LE in 0.01 mm>`.
/// `pimax_protocol::cmd::set_ipd::CmdSetIpd` sends `opt = Hmd (0x00)`, which the Crystal Super
/// MCU ignores; targeting `PimaxSubDevice::Vision (0x05)` is required.
pub(super) struct SetIpd(pub f32);

impl Command for SetIpd {
    const ID: u8 = 0x5C;

    fn cmd_opt(&self) -> PimaxSubDevice {
        PimaxSubDevice::Vision
    }

    fn write_payload(&self, out: &mut Vec<u8>) {
        out.reserve(3);
        out.push(0x01);
        let centimm = (self.0.clamp(58.0, 72.0) * 100.0).round() as u16;
        out.extend_from_slice(&centimm.to_le_bytes());
    }

    fn matcher(&self) -> Matcher {
        Matcher::CmdIdAndOpt
    }
}

impl Query for SetIpd {
    type Response = Vec<u8>;

    fn decode(result: CmdResult) -> pimax_protocol::Result<Self::Response> {
        Ok(result.payload)
    }
}

/// Panel brightness, 1..=100.
struct SetBrightness(u8);

impl Command for SetBrightness {
    const ID: u8 = 0x2A;
    fn cmd_opt(&self) -> PimaxSubDevice {
        PimaxSubDevice::Hmd
    }
    fn write_payload(&self, out: &mut Vec<u8>) {
        out.push(self.0);
    }
}

/// Hardware local dimming level (`0..=100`) via Vision `ld_level` KV write (`0x26`, `opt = 0x05`).
///
/// Note: `pimax_protocol::cmd::kv_write::CmdKvWrite` writes a 4-byte LE length, whereas P3C
/// Vision expects `[key (8 B), len (u8 = 1), val (u8)]` (matching `CmdKvRead`'s 1-byte length).
struct SetLocalDimming(u8);

impl SetLocalDimming {
    const KEY: [u8; 8] = *b"ld_level";
}

impl Command for SetLocalDimming {
    const ID: u8 = 0x26;

    fn cmd_opt(&self) -> PimaxSubDevice {
        PimaxSubDevice::Vision
    }

    fn write_payload(&self, out: &mut Vec<u8>) {
        out.extend_from_slice(&Self::KEY);
        out.push(1);
        out.push(self.0.min(100));
    }

    fn matcher(&self) -> Matcher {
        Matcher::Key(Self::KEY)
    }
}

impl Query for SetLocalDimming {
    type Response = Vec<u8>;

    fn decode(result: CmdResult) -> pimax_protocol::Result<Self::Response> {
        Ok(result.payload)
    }
}

/// Display upscaling on or off.
struct SetUpscale(bool);

impl Command for SetUpscale {
    const ID: u8 = 0x5A;
    fn cmd_opt(&self) -> PimaxSubDevice {
        PimaxSubDevice::Vision
    }
    fn write_payload(&self, out: &mut Vec<u8>) {
        out.push(u8::from(self.0));
    }
}

/// Restart the headset (no payload).
struct Restart;

impl Command for Restart {
    const ID: u8 = 0x28;
    fn cmd_opt(&self) -> PimaxSubDevice {
        PimaxSubDevice::Hmd
    }
}

fn parse_brightness(v: &str) -> Option<u8> {
    let n: f64 = v.trim().parse().ok()?;
    n.is_finite().then(|| n.round().clamp(1.0, 100.0) as u8)
}

fn parse_local_dimming(v: &str) -> Option<u8> {
    let n: f64 = v.trim().parse().ok()?;
    n.is_finite().then(|| n.round().clamp(0.0, 100.0) as u8)
}

fn parse_upscale(v: &str) -> Option<bool> {
    match v.trim() {
        "1" | "on" | "true" => Some(true),
        "0" | "off" | "false" => Some(false),
        _ => None,
    }
}

fn parse_ipd(v: &str) -> Option<f32> {
    let mm: f32 = v.trim().parse().ok()?;
    (mm.is_finite() && (58.0..=72.0).contains(&mm)).then_some(mm)
}

/// Read back the level the headset holds in `ld_level`. The write above is acked, but the ack does not
/// prove the level was accepted: the device gates the setting on `support_local_dimming_level` and on
/// the local-dimming equity, so a silent refusal looks exactly like success.
fn read_local_dimming(cmd: &CommandDevice) -> Option<u8> {
    let v = cmd.query(&CmdKvRead::new(PimaxSubDevice::Vision, "ld_level")).ok()?;
    v.first().copied()
}

pub(super) struct Controls {
    generation: Option<u64>,
    started_ms: u64,
    brightness: Option<u8>,
    local_dimming: Option<u8>,
    /// One read-back per session when the user never set a level, so the log says what the headset holds.
    local_dimming_reported: bool,
    ipd_mm: Option<f32>,
    upscale: Option<bool>,
    /// False on models where upscaling showed no effect (Crystal Super series): the setting is ignored there.
    upscale_supported: bool,
    restarted: bool,
    auto_ipd: super::auto_ipd::AutoIpd,
}

impl Controls {
    pub(super) fn new(upscale_supported: bool) -> Self {
        // The eye-tracking bring-up sequence (extras.rs) switches upscaling off when active.
        let upscale_off_at_start = crate::util::option_bool("PIMAX_EYE_TRACKING", true);
        // Startup apply_ipd() already sent the initial env value if valid; seed it so we don't re-send on tick 0.
        let initial_ipd = std::env::var(IPD_ENV).ok().as_deref().and_then(parse_ipd);
        Self {
            generation: None,
            started_ms: crate::live::process_started_ms(),
            brightness: None,
            local_dimming: None,
            local_dimming_reported: false,
            ipd_mm: initial_ipd,
            upscale: upscale_off_at_start.then_some(false),
            upscale_supported,
            restarted: false,
            auto_ipd: super::auto_ipd::AutoIpd::new(),
        }
    }

    /// Sends what changed since the last call. Cheap when nothing changed.
    pub(super) fn apply(&mut self, cmd: &CommandDevice, tracking: &crate::device::tracking::Tracking) -> Result<(), Error> {
        self.auto_ipd.tick(cmd, tracking, &mut self.ipd_mm);
        let generation = crate::live::generation();
        if self.generation == Some(generation) {
            return Ok(());
        }
        self.generation = Some(generation);

        if let Some(b) = crate::live::get_str(BRIGHTNESS_ENV).as_deref().and_then(parse_brightness) {
            if self.brightness != Some(b) {
                info!("panel brightness {b}");
                cmd.send(&SetBrightness(b))?;
                self.brightness = Some(b);
            }
        }
        if let Some(ld) = crate::live::get_str(LOCAL_DIMMING_ENV).as_deref().and_then(parse_local_dimming) {
            if self.local_dimming != Some(ld) {
                match cmd.query(&SetLocalDimming(ld)) {
                    Ok(ack) => {
                        self.local_dimming = Some(ld);
                        match read_local_dimming(cmd) {
                            Some(rb) if rb == ld => info!("local dimming {ld} (live), device confirms {rb}"),
                            Some(rb) => warn!("local dimming {ld} (live) ack {ack:02x?}, device reports {rb}"),
                            None => info!("local dimming {ld} (live), ack {ack:02x?}, read-back failed"),
                        }
                    }
                    Err(e) => warn!("local dimming {ld} (live) failed: {e}"),
                }
            }
        } else if !self.local_dimming_reported {
            // No level chosen: say once what the headset is running with, so a support case knows the baseline.
            self.local_dimming_reported = true;
            match read_local_dimming(cmd) {
                Some(rb) => info!("local dimming left at the headset value {rb}"),
                None => debug!("local dimming not readable on this headset"),
            }
        }
        if let Some(mm) = crate::live::get_str(IPD_ENV).as_deref().and_then(parse_ipd) {
            let changed = self.ipd_mm.is_none_or(|prev| (prev - mm).abs() >= 0.05);
            if changed {
                match cmd.query(&SetIpd(mm)) {
                    Ok(ack) => {
                        info!("set IPD {mm:.2} mm (live), ack {ack:02x?}");
                        self.ipd_mm = Some(mm);
                    }
                    Err(e) => warn!("set IPD {mm:.2} mm (live) failed: {e}"),
                }
            }
        }
        let upscale = match crate::live::get_str(UPSCALE_ENV) {
            _ if !self.upscale_supported => None,
            Some(v) => parse_upscale(&v),
            None => Some(false),
        };
        if let Some(on) = upscale {
            if self.upscale != Some(on) {
                info!("display upscaling {}", if on { "on" } else { "off" });
                cmd.send(&SetUpscale(on))?;
                self.upscale = Some(on);
            }
        }
        if let Some(at) = crate::live::get_live_only(RESTART_ENV).and_then(|v| v.trim().parse::<u64>().ok()) {
            if at > self.started_ms && !self.restarted {
                self.restarted = true;
                warn!("restarting the headset (requested); the session ends when it disconnects");
                cmd.send(&Restart)?;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parsing() {
        assert_eq!(parse_brightness("0"), Some(1));
        assert_eq!(parse_brightness("55.4"), Some(55));
        assert_eq!(parse_brightness("400"), Some(100));
        assert_eq!(parse_brightness("nan"), None);
        assert_eq!(parse_brightness("x"), None);
        assert_eq!(parse_local_dimming("-5"), Some(0));
        assert_eq!(parse_local_dimming("0"), Some(0));
        assert_eq!(parse_local_dimming("50"), Some(50));
        assert_eq!(parse_local_dimming("100"), Some(100));
        assert_eq!(parse_local_dimming("150"), Some(100));
        assert_eq!(parse_local_dimming("nan"), None);
        assert_eq!(parse_local_dimming(""), None);
        let ld_req = SetLocalDimming(80).request();
        assert_eq!(ld_req.cmd_id, 0x26);
        assert_eq!(ld_req.cmd_opt, 0x05);
        assert_eq!(ld_req.payload, b"ld_level\x01\x50");
        assert_eq!(parse_upscale("1"), Some(true));
        assert_eq!(parse_upscale("0"), Some(false));
        assert_eq!(parse_upscale(""), None);
        assert_eq!(parse_ipd("64.5"), Some(64.5));
        assert_eq!(parse_ipd("57.9"), None);
        assert_eq!(parse_ipd("72.1"), None);
        let req = SetIpd(64.5).request();
        assert_eq!(req.cmd_id, 0x5C);
        assert_eq!(req.cmd_opt, 0x05);
        assert_eq!(req.payload, vec![0x01, 0x32, 0x19]);
    }
}
