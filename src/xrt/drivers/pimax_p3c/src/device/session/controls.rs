//! Headset controls that can change while the session runs (live settings, see `crate::live`):
//! panel brightness, display upscaling, and restarting the headset.
//!
//! - `PIMAX_BRIGHTNESS`  1..=100, sent whenever it changes (unset: the headset keeps its own setting)
//! - `PIMAX_UPSCALE`     "1" on, "0" or unset off (the bring-up sequence switches upscaling off, so off is the state
//!   a session starts in; going back to unset switches it off again)
//! - `PIMAX_RESTART_AT`  a Unix time in milliseconds, read from the live file only (never from the environment or a
//!   stored setting); the headset restarts at most once per session, and only for a request newer than the
//!   service's start.

use pimax_protocol::cmd::Command;
use pimax_protocol::device::PimaxSubDevice;
use pimax_protocol::{CommandDevice, Error};

const BRIGHTNESS_ENV: &str = "PIMAX_BRIGHTNESS";
const UPSCALE_ENV: &str = "PIMAX_UPSCALE";
const RESTART_ENV: &str = "PIMAX_RESTART_AT";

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

fn parse_upscale(v: &str) -> Option<bool> {
    match v.trim() {
        "1" | "on" | "true" => Some(true),
        "0" | "off" | "false" => Some(false),
        _ => None,
    }
}

pub(super) struct Controls {
    generation: Option<u64>,
    started_ms: u64,
    brightness: Option<u8>,
    upscale: Option<bool>,
    /// False on models where upscaling showed no effect (Crystal Super series): the setting is ignored there.
    upscale_supported: bool,
    restarted: bool,
}

impl Controls {
    pub(super) fn new(upscale_supported: bool) -> Self {
        // The eye-tracking bring-up sequence (extras.rs) switches upscaling off unless it was skipped.
        let upscale_off_at_start = crate::util::option_bool("PIMAX_EYE_TRACKING", true)
            && crate::util::option_bool("PIMAX_EYE_BRINGUP", true);
        Self {
            generation: None,
            started_ms: crate::live::process_started_ms(),
            brightness: None,
            upscale: upscale_off_at_start.then_some(false),
            upscale_supported,
            restarted: false,
        }
    }

    /// Sends what changed since the last call. Cheap when nothing changed.
    pub(super) fn apply(&mut self, cmd: &CommandDevice) -> Result<(), Error> {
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
        assert_eq!(parse_upscale("1"), Some(true));
        assert_eq!(parse_upscale("0"), Some(false));
        assert_eq!(parse_upscale(""), None);
    }
}
