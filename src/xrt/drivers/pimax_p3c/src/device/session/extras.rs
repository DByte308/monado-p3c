use pimax_protocol::{CommandDevice, Error};
use pimax_protocol::cmd::eye_track_enable::CmdEyeTrackEnable;
use pimax_protocol::cmd::visor_ctl::CmdVisorCtl;
use pimax_protocol::cmd::visor_status::CmdVisorStatus;
use super::controls::SetIpd;

/// `PIMAX_IPD_MM` (58..72): move the lens motors to this IPD at start-up (command 0x5C, opt 0x05 Vision).
/// Unset: lenses stay where they are.
pub(super) fn apply_ipd(cmd: &CommandDevice) {
    let Ok(raw) = std::env::var("PIMAX_IPD_MM") else { return };
    match raw.parse::<f32>() {
        Ok(mm) if (58.0..=72.0).contains(&mm) => match cmd.query(&SetIpd(mm)) {
            Ok(ack) => info!("set IPD {mm:.2} mm, ack {ack:02x?}"),
            Err(e) => warn!("set IPD {mm:.2} mm failed: {e}"),
        },
        Ok(0.0) => {}
        _ => warn!("PIMAX_IPD_MM={raw}: need 58..72 mm; lenses not moved"),
    }
}

/// Enable eye tracking via `CmdEyeTrackEnable` unless disabled with `PIMAX_EYE_TRACKING=0`.
pub(super) fn activate_eye_tracker(cmd: &CommandDevice) -> Result<(), Error> {
    if !crate::util::option_bool("PIMAX_EYE_TRACKING", true) {
        info!("eye tracking disabled (PIMAX_EYE_TRACKING=0): skipping CmdEyeTrackEnable");
        return Ok(());
    }
    cmd.query(&CmdEyeTrackEnable)?;
    Ok(())
}

pub(super) fn activate_lighthouse_pogo(cmd: &CommandDevice) -> Result<bool, Error> {
    let status = cmd.query(&CmdVisorStatus)?;
    if !status.present() {
        return Ok(false);
    }
    if !status.active() {
        cmd.query(&CmdVisorCtl(true))?;
    }
    Ok(true)
}
