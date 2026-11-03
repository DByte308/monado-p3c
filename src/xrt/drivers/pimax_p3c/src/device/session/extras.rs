use pimax_protocol::{CommandDevice, Error};
use pimax_protocol::cmd::eye_track_enable::CmdEyeTrackEnable;
use pimax_protocol::cmd::visor_ctl::CmdVisorCtl;
use pimax_protocol::cmd::visor_status::CmdVisorStatus;

pub(super) fn activate_eye_tracker(cmd: &CommandDevice) -> Result<(), Error> {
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
