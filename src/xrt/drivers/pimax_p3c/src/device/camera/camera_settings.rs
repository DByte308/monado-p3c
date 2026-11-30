use std::sync::atomic::{AtomicU16, Ordering};
use pimax_protocol::cmd::set_camera_settings::CmdSetCameraSettings;
use crate::device::session::camera_hz;

pub struct CameraSettings {
    exposure_visual_us: AtomicU16,
    gain_visual: AtomicU16,
    exposure_ir_us: AtomicU16,
    gain_ir: AtomicU16,
}

impl CameraSettings {
    pub const EXPOSURE_VISUAL_RANGE: (u16, u16) = (10, 13070);
    pub const GAIN_VISUAL_RANGE: (u16, u16) = (10, 358);
    pub const EXPOSURE_IR_RANGE: (u16, u16) = (0, 80);
    pub const GAIN_IR_RANGE: (u16, u16) = (0, 80);
    pub const DEFAULT_EXPOSURE_VISUAL_US: u16 = 3500;
    pub const DEFAULT_GAIN_VISUAL: u16 = 60;
    pub const DEFAULT_EXPOSURE_IR_US: u16 = 0x28;
    // Matches Pimax Play's fixed IR setting (0x28 = 40 us, 0x3e = gain 62) so grazing-angle LEDs
    // stay visible at arm's length during fast swings.
    pub const DEFAULT_GAIN_IR: u16 = 0x3e;

    pub fn to_cmd(&self) -> CmdSetCameraSettings {
        let clamp = |v: &AtomicU16, (lo, hi): (u16, u16)| v.load(Ordering::Relaxed).clamp(lo, hi);
        CmdSetCameraSettings {
            camera_hz: camera_hz(),
            exposure_visual_us: clamp(&self.exposure_visual_us, Self::EXPOSURE_VISUAL_RANGE),
            analog_gain_visual: clamp(&self.gain_visual, Self::GAIN_VISUAL_RANGE),
            exposure_ir_us: clamp(&self.exposure_ir_us, Self::EXPOSURE_IR_RANGE),
            analog_gain_ir: clamp(&self.gain_ir, Self::GAIN_IR_RANGE),
        }
    }

    pub fn visual(&self) -> (u16, u16) {
        (
            self.exposure_visual_us.load(Ordering::Relaxed),
            self.gain_visual.load(Ordering::Relaxed),
        )
    }

    pub fn set_visual(&self, exposure_us: u16, gain: u16) {
        self.exposure_visual_us
            .store(exposure_us, Ordering::Relaxed);
        self.gain_visual.store(gain, Ordering::Relaxed);
    }

    pub fn ir(&self) -> (u16, u16) {
        (
            self.exposure_ir_us.load(Ordering::Relaxed),
            self.gain_ir.load(Ordering::Relaxed),
        )
    }

    pub fn set_ir(&self, exposure_us: u16, gain: u16) {
        self.exposure_ir_us.store(exposure_us, Ordering::Relaxed);
        self.gain_ir.store(gain, Ordering::Relaxed);
    }
}

impl Default for CameraSettings {
    fn default() -> Self {
        Self {
            exposure_visual_us: AtomicU16::new(Self::DEFAULT_EXPOSURE_VISUAL_US),
            gain_visual: AtomicU16::new(Self::DEFAULT_GAIN_VISUAL),
            exposure_ir_us: AtomicU16::new(Self::DEFAULT_EXPOSURE_IR_US),
            gain_ir: AtomicU16::new(Self::DEFAULT_GAIN_IR),
        }
    }
}
