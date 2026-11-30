use crate::device::camera::auto_exposure;
use crate::device::camera::camera_settings::CameraSettings;
use crate::device::camera::frame::FrameRef;
use crate::device::tracking::Tracking;
use pimax_protocol::camera::{FrameHeader, N_CAMS};

use std::ffi::CString;
use monado_sys::{u_aeg_step, u_aeg_strategy, u_autoexpgain, u_autoexpgain_add_vars, u_autoexpgain_create_with_steps, u_autoexpgain_destroy, u_autoexpgain_get_exposure, u_autoexpgain_get_gain, u_autoexpgain_update, u_var_add_root, u_var_remove_root};

const AEG_FRAME_DELAY: i32 = 2;
// Shaped after Pimax Play's indoor AE range (~6000-8050 us, gain ~59-96) rather than ramping to
// 9000-13000 us / gain 255-358, which blurs/noises moving SLAM frames and triggers Basalt Jacobian failures.
const AEG_STEPS: [u_aeg_step; 5] = [
    u_aeg_step { brightness: 0.0, exposure: 120.0, gain: 16.0 },
    u_aeg_step { brightness: 0.3, exposure: 4000.0, gain: 32.0 },
    u_aeg_step { brightness: 0.6, exposure: 6000.0, gain: 64.0 },
    u_aeg_step { brightness: 0.85, exposure: 8000.0, gain: 100.0 },
    u_aeg_step { brightness: 1.0, exposure: 8000.0, gain: 128.0 },
];

const DEFAULT_MAX_VISUAL_EXPOSURE_US: u16 = 8000;
const DEFAULT_MAX_VISUAL_GAIN: u16 = 110;

fn env_u16_cap(name: &str, default: u16, (lo, hi): (u16, u16)) -> u16 {
    std::env::var(name)
        .ok()
        .and_then(|v| v.trim().parse::<u16>().ok())
        .unwrap_or(default)
        .clamp(lo, hi)
}

pub fn ready(header: &FrameHeader, exposure: u16, gain: u16) -> bool {
    header.exposure_us[0] == exposure && header.analog_gain[0] == gain
}

pub struct VisualAutoExposure {
    aeg: *mut u_autoexpgain,
    max_exposure_us: u16,
    max_gain: u16,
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
        let max_exposure_us = env_u16_cap(
            "PIMAX_VISUAL_MAX_EXPOSURE_US",
            DEFAULT_MAX_VISUAL_EXPOSURE_US,
            CameraSettings::EXPOSURE_VISUAL_RANGE,
        );
        let max_gain = env_u16_cap(
            "PIMAX_VISUAL_MAX_GAIN",
            DEFAULT_MAX_VISUAL_GAIN,
            CameraSettings::GAIN_VISUAL_RANGE,
        );
        info!("visual auto exposure caps: max {max_exposure_us} us, max gain {max_gain}");
        Self { aeg, max_exposure_us, max_gain }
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
        let new_exposure = clamp(new_exposure, (CameraSettings::EXPOSURE_VISUAL_RANGE.0, self.max_exposure_us));
        let new_gain = clamp(new_gain, (CameraSettings::GAIN_VISUAL_RANGE.0, self.max_gain));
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
        // Pimax Play keeps IR fixed at 40 us / gain 62 (0x28 / 0x3e). Dynamic IR dimming dropped
        // gain down to 4 after close-up passes, starving grazing-angle LEDs at arm's length.
        // Set PIMAX_IR_AUTO_EXPOSURE=1 to re-enable dynamic IR auto-exposure.
        static ENABLED: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        let enabled = *ENABLED.get_or_init(|| {
            std::env::var("PIMAX_IR_AUTO_EXPOSURE")
                .map(|v| matches!(v.trim(), "1" | "true" | "TRUE" | "yes" | "on"))
                .unwrap_or(false)
        });
        if !enabled {
            return;
        }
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
