use pimax_protocol::cmd::{Command, Query};
use pimax_protocol::device::PimaxSubDevice;
use pimax_protocol::{CmdResult, CommandDevice, Error};
use pimax_protocol::cmd::eye_track_enable::CmdEyeTrackEnable;
use pimax_protocol::cmd::set_ipd::CmdSetIpd;
use pimax_protocol::cmd::visor_ctl::CmdVisorCtl;
use pimax_protocol::cmd::visor_status::CmdVisorStatus;

/// Raw Vision (sub-device 0x05) command.
struct VisionRaw<const ID: u8>(&'static [u8]);

impl<const ID: u8> Command for VisionRaw<ID> {
    const ID: u8 = ID;
    fn cmd_opt(&self) -> PimaxSubDevice {
        PimaxSubDevice::Vision
    }
    fn write_payload(&self, out: &mut Vec<u8>) {
        out.extend_from_slice(self.0)
    }
}

impl<const ID: u8> Query for VisionRaw<ID> {
    type Response = Vec<u8>;
    fn decode(result: CmdResult) -> pimax_protocol::Result<Vec<u8>> {
        Ok(result.payload)
    }
}

/// The Vision bring-up sequence the eye-tracking chip needs: without it the EyeChip enumerates and streams, but
/// its eye cameras/illuminators stay idle and every gaze column is constant.  Panel, level, named-parameter and licence
/// commands are deliberately left out.
/// `PIMAX_IPD_MM` (58..72): move the lens motors to this IPD at start-up (command 0x5C, semantics inferred from the
/// protocol crate, not yet confirmed on the device). Unset: lenses stay where they are.
pub(super) fn apply_ipd(cmd: &CommandDevice) {
    let Ok(raw) = std::env::var("PIMAX_IPD_MM") else { return };
    match raw.parse::<f32>() {
        Ok(mm) if (58.0..=72.0).contains(&mm) => match cmd.query(&CmdSetIpd(mm)) {
            Ok(ack) => info!("set IPD {mm} mm, ack {ack}"),
            Err(e) => warn!("set IPD {mm} mm failed: {e}"),
        },
        Ok(0.0) => {}
        _ => warn!("PIMAX_IPD_MM={raw}: need 58..72 mm; lenses not moved"),
    }
}

pub(super) fn activate_eye_tracker(cmd: &CommandDevice) -> Result<(), Error> {
    if !crate::util::option_bool("PIMAX_EYE_TRACKING", true) {
        info!("eye tracking disabled (PIMAX_EYE_TRACKING=0): no Vision bring-up");
        return Ok(());
    }
    // Diagnostic: PIMAX_EYE_BRINGUP=0 skips the replayed Vision sequence (only CmdEyeTrackEnable is sent).
    let replay = if crate::util::option_bool("PIMAX_EYE_BRINGUP", true) {
        true
    } else {
        info!("PIMAX_EYE_BRINGUP=0: skipping the replayed Vision bring-up sequence");
        false
    };
    for r in if !replay { vec![] } else { vec![
        cmd.query(&VisionRaw::<0x3A>(&[0x03])),
        cmd.query(&VisionRaw::<0x3A>(&[0x01])),
        cmd.query(&VisionRaw::<0x3A>(&[0x00])),
        cmd.query(&VisionRaw::<0x56>(&[0x0A])),
        cmd.query(&VisionRaw::<0x56>(&[0x0B, 0, 0, 1])),
        cmd.query(&VisionRaw::<0x1B>(&[0x01])),
        cmd.query(&VisionRaw::<0x5B>(&[0x02, 0x02])),
        cmd.query(&VisionRaw::<0x5A>(&[0x00])),
    ] } {
        if let Err(e) = r {
            warn!("eye tracking bring-up command failed: {e}");
        }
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
