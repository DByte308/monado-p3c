use crate::device::camera::auto_exposure;
use crate::device::camera::camera_settings::CameraSettings;
use crate::device::camera::frame::FrameRef;
use crate::device::tracking::Tracking;
use pimax_protocol::camera::{FrameHeader, N_CAMS};

use std::ffi::CString;
use monado_sys::{u_aeg_step, u_aeg_strategy, u_autoexpgain, u_autoexpgain_add_vars, u_autoexpgain_create_with_steps, u_autoexpgain_destroy, u_autoexpgain_get_exposure, u_autoexpgain_get_gain, u_autoexpgain_update, u_var_add_root, u_var_remove_root};

const AEG_FRAME_DELAY: i32 = 2;
const AEG_STEPS: [u_aeg_step; 5] = [
    u_aeg_step { brightness: 0.0, exposure: 120.0, gain: 16.0 },
    u_aeg_step { brightness: 0.3, exposure: 6000.0, gain: 16.0 },
    u_aeg_step { brightness: 0.5, exposure: 9000.0, gain: 32.0 },
    u_aeg_step { brightness: 0.8, exposure: 9000.0, gain: 255.0 },
    u_aeg_step { brightness: 1.0, exposure: 13000.0, gain: 358.0 },
];

pub fn ready(header: &FrameHeader, exposure: u16, gain: u16) -> bool {
    header.exposure_us[0] == exposure && header.analog_gain[0] == gain
}

pub struct VisualAutoExposure {
    aeg: *mut u_autoexpgain,
}

impl VisualAutoExposure {
    pub fn new() -> Self {
        let aeg = unsafe {
            u_autoexpgain_create_with_steps(
                u_aeg_strategy::U_AEG_STRATEGY_TRACKING,
                true,
                AEG_FRAME_DELAY,
                AEG_STEPS.as_ptr(),
                AEG_STEPS.len() as i32,
            )
        };
        let root = aeg.cast();
        let name = CString::new("Pimax visual auto exposure").unwrap();
        let prefix = CString::new("").unwrap();
        unsafe {
            u_var_add_root(root, name.as_ptr(), false);
            u_autoexpgain_add_vars(aeg, root, prefix.as_ptr().cast_mut());
        }
        Self { aeg }
    }

    pub fn update(&mut self, tracking: &Tracking, header: &FrameHeader, image: &FrameRef) {
        let settings = &tracking.camera_settings;
        let (exposure, gain) = settings.visual();
        if !ready(header, exposure, gain) {
            return;
        }
        let (new_exposure, new_gain) = unsafe {
            u_autoexpgain_update(self.aeg, image.as_ptr());
            (u_autoexpgain_get_exposure(self.aeg), u_autoexpgain_get_gain(self.aeg))
        };
        let clamp = |v: f32, (lo, hi): (u16, u16)| (v.round() as u16).clamp(lo, hi);
        let new_exposure = clamp(new_exposure, CameraSettings::EXPOSURE_VISUAL_RANGE);
        let new_gain = clamp(new_gain, CameraSettings::GAIN_VISUAL_RANGE);
        if (new_exposure, new_gain) == (exposure, gain) {
            return;
        }
        debug!("visual auto exposure: {exposure} us gain {gain} -> {new_exposure} us gain {new_gain}");
        settings.set_visual(new_exposure, new_gain);
    }
}

impl Drop for VisualAutoExposure {
    fn drop(&mut self) {
        unsafe {
            u_var_remove_root(self.aeg.cast());
            u_autoexpgain_destroy(&mut self.aeg);
        }
    }
}

pub struct IrAutoExposure;

impl IrAutoExposure {
    pub fn update(&mut self, tracking: &Tracking, header: &FrameHeader, band: &FrameRef) {
        let settings = &tracking.camera_settings;
        let (exposure, gain) = settings.ir();
        if !ready(header, exposure, gain) {
            return;
        }
        let mut stats = auto_exposure::IrStats::default();
        for cam in 0..N_CAMS {
            for row in band.cams(cam, 1).rows() {
                stats.add_row(row);
            }
            stats.end_image();
        }
        if let Some((new_exposure, new_gain)) = auto_exposure::step(exposure, gain, &stats) {
            debug!(
                "IR auto exposure: {} blobs of {:.1} px, {} clipped, peak {}: {exposure} us gain {gain} -> {new_exposure} us gain {new_gain}",
                stats.blobs, stats.px_per_blob(), stats.saturated, stats.peak
            );
            settings.set_ir(new_exposure, new_gain);
        }
    }
}
