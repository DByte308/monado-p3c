use super::command::CommandSession;
use pimax_protocol::Error;
use pimax_protocol::cmd::eye_track_enable::CmdEyeTrackEnable;

impl CommandSession {
    pub(super) fn activate_eye_tracker(&mut self) -> Result<(), Error> {
        self.cmd.query(&CmdEyeTrackEnable)?;
        Ok(())
    }
}
