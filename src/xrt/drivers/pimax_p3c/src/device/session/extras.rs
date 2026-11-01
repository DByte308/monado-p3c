use super::command::CommandSession;
use pimax_protocol::Error;
use pimax_protocol::cmd::eye_track_enable::CmdEyeTrackEnable;
use pimax_protocol::cmd::video_ctrl::CmdVideoCtrl;
use pimax_protocol::cmd::visor_ctl::CmdVisorCtl;
use pimax_protocol::cmd::visor_status::CmdVisorStatus;

impl CommandSession {
    pub(super) fn activate_eye_tracker(&mut self) -> Result<(), Error> {
        self.cmd.query(&CmdEyeTrackEnable)?;
        Ok(())
    }

    pub(super) fn activate_lighthouse_pogo(&mut self) -> Result<bool, Error> {
        let status = self.cmd.query(&CmdVisorStatus)?;
        if !status.present() {
            return Ok(false);
        }
        if !status.active() {
            self.cmd.query(&CmdVisorCtl(true))?;
        }
        Ok(true)
    }
}
