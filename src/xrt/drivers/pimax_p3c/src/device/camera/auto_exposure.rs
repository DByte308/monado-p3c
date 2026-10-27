use crate::device::camera::camera_settings::CameraSettings;

/// Must match the blob detector's pixel threshold.
pub const IR_LIT: u8 = 0x50;
pub const IR_SATURATED: u8 = 254;
/// Fewer blobs than this are reflections, not a controller to judge by.
const IR_MIN_BLOBS: u32 = 8;
/// Lit pixels per blob to aim between. The ring's LEDs are 2 cm apart, under 10 px at
/// arm's length, so anything much bigger than 4 px across merges with its neighbour; and a
/// spot never gets smaller than about 12 px however dark the exposure (the optics), so aiming
/// below that only loses the dimmer LEDs.
const IR_MAX_BLOB_PX: f32 = 20.0;
const IR_MIN_BLOB_PX: f32 = 6.0;
const IR_MIN_PEAK: u8 = 160;
const IR_DARKEN: f32 = 0.6;
const IR_BRIGHTEN: f32 = 1.3;
/// Below this the exposure no longer covers the strobe.
const IR_EXPOSURE_FLOOR_US: f32 = 10.0;
const IR_GAIN_FLOOR: f32 = 4.0;

#[derive(Clone, Default, Debug, PartialEq, Eq)]
pub struct IrStats {
    pub lit: u32,
    pub saturated: u32,
    pub peak: u8,
    /// Counts lit pixels with no lit neighbour left or above, which is exact only because LED
    /// blobs are convex.
    pub blobs: u32,
    prev_lit: Vec<bool>,
}

impl IrStats {
    /// Call `end_image` between images, or blobs spanning the seam are miscounted.
    pub fn add_row(&mut self, row: &[u8]) {
        if self.prev_lit.len() != row.len() {
            self.prev_lit = vec![false; row.len()];
        }
        let mut left = false;
        for (x, &p) in row.iter().enumerate() {
            let lit = p >= IR_LIT;
            if lit {
                self.lit += 1;
                if p >= IR_SATURATED {
                    self.saturated += 1;
                }
                self.peak = self.peak.max(p);
                if !left && !self.prev_lit[x] {
                    self.blobs += 1;
                }
            }
            self.prev_lit[x] = lit;
            left = lit;
        }
    }

    pub fn end_image(&mut self) {
        self.prev_lit.clear();
    }

    pub fn px_per_blob(&self) -> f32 {
        self.lit as f32 / self.blobs.max(1) as f32
    }
}

pub fn step(exposure_us: u16, gain: u16, stats: &IrStats) -> Option<(u16, u16)> {
    if stats.blobs < IR_MIN_BLOBS {
        return None;
    }
    let px = stats.px_per_blob();
    let correction = if px > IR_MAX_BLOB_PX {
        IR_DARKEN
    } else if px < IR_MIN_BLOB_PX || stats.peak < IR_MIN_PEAK {
        IR_BRIGHTEN
    } else {
        return None;
    };
    let (exposure, gain_f) = (exposure_us as f32, gain as f32);
    let (exp_lo, exp_hi) = CameraSettings::EXPOSURE_IR_RANGE;
    let (gain_lo, gain_hi) = CameraSettings::GAIN_IR_RANGE;
    let (new_exposure, new_gain) = if correction > 1.0 {
        // Brighten with exposure first: gain is noise, and the strobe is short anyway.
        if exposure < exp_hi as f32 {
            ((exposure * correction).min(exp_hi as f32), gain_f)
        } else {
            (exposure, (gain_f * correction).min(gain_hi as f32))
        }
    } else if gain_f > IR_GAIN_FLOOR {
        (exposure, (gain_f * correction).max(IR_GAIN_FLOOR))
    } else {
        ((exposure * correction).max(IR_EXPOSURE_FLOOR_US), gain_f)
    };
    let out = (
        (new_exposure.round() as u16).clamp(exp_lo, exp_hi),
        (new_gain.round() as u16).clamp(gain_lo, gain_hi),
    );
    (out != (exposure_us, gain)).then_some(out)
}
