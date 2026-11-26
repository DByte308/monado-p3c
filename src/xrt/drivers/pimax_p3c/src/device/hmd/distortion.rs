use serde::Deserialize;
use super::{PimaxHmd, PimaxP3CHmdDisplay};
use crate::config;
use std::mem::swap;
use monado_sys::{u_compute_distortion_rift_fov, u_rift_eye_profile, u_rift_panel, xrt_device, xrt_fov, xrt_pose, xrt_quat, xrt_result, xrt_result_t, xrt_uv_triplet, xrt_vec2, xrt_vec3};

#[derive(Deserialize)]
pub struct PimaxDeviceConfig {
    pub displays: [PimaxDeviceConfigDisplay; 1],
    /// Per-level corrections to `lens[0].separation` (Ultrawide: [0, -0.0045]).
    #[serde(default)]
    pub lens_separation_level_offsets: Vec<f32>,
    pub render: PimaxDeviceConfigRender,
    pub lens: [PimaxDeviceConfigLens; 1],
    q_d2i: [f32; 4],
    t_d2i: [f32; 3],
}

impl PimaxDeviceConfig {
    pub fn load(model: PimaxP3CHmdDisplay) -> Result<Self, String> {
        let file = model.config_file();
        let json = config::read(format!("displays/{file}")).map_err(|e| e.to_string())?;
        serde_json::from_str(&json).map_err(|e| format!("{file}: {e}"))
    }

    pub fn display_in_imu(&self) -> xrt_pose {
        let [x, y, z, w] = self.q_d2i;
        let [px, py, pz] = self.t_d2i;
        xrt_pose {
            orientation: xrt_quat { x, y, z, w },
            position: xrt_vec3 {
                x: px,
                y: py,
                z: pz,
            },
        }
    }
}

#[derive(Deserialize)]
pub struct PimaxDeviceConfigRender {
    pub eyes: [PimaxDeviceConfigRenderEye; 2],
}

#[derive(Deserialize)]
pub struct PimaxDeviceConfigRenderEye {
    pub rotate: u32,
    pub fov_fix_degree: f32,
}

#[derive(Deserialize)]
pub struct PimaxDeviceConfigDisplay {
    pub v_size: f32,
    pub h_size: f32,
    #[serde(default)]
    pub gap: f32,
    pub native_width: u32,
    pub native_height: u32,
}

#[derive(Deserialize)]
pub struct PimaxDeviceConfigLens {
    /// Distance between the two lens optical centres, metres (before the level offset).
    #[serde(default)]
    pub separation: f32,
    #[serde(alias = "MetersPerTanAngleAtCenter")]
    pub meters_per_tan_angle_at_center: f32,
    pub v_center_off: f32,
    pub distortion_param: PimaxDeviceConfigLensDistortion,
}

#[derive(Deserialize)]
pub struct PimaxDeviceConfigLensDistortion {
    #[serde(alias = "K")]
    pub k: Vec<f32>,
    #[serde(alias = "ChromaticAberration")]
    pub chromatic_aberration: Vec<f32>,
    #[serde(alias = "MaxRadius")]
    pub max_radius: f32,
}

fn rift_panel(config: &PimaxDeviceConfig) -> u_rift_panel {
    let PimaxDeviceConfigDisplay {
        mut h_size,
        mut v_size,
        mut native_width,
        mut native_height,
        ..
    } = config.displays[0];
    let view_rotation = config.render.eyes[0].rotate;
    if view_rotation == 90 || view_rotation == 270 {
        swap(&mut h_size, &mut v_size);
        h_size *= 2.;
        v_size /= 2.;

        swap(&mut native_width, &mut native_height);
        native_width *= 2;
        native_height /= 2;
    }

    let lens = &config.lens[0];
    u_rift_panel {
        size_m: xrt_vec2 {
            x: h_size,
            y: v_size,
        },
        eye_gap_m: 0.,
        size_px: xrt_vec2 {
            x: native_width as f32,
            y: native_height as f32,
        },
        lens_center_separation_m: lens_center_separation(config, h_size),
        lens_center_from_panel_top: v_size / 2. + lens.v_center_off,
        lens_diameter_m: 0.,
    }
}

/// Lens optical-centre separation passed to `u_compute_distortion_rift_fov` (with `eye_gap_m = 0`).
///
/// Each Pimax config specifies two eye panels of width `h_size / 2` separated by `displays[0].gap`,
/// so the physical panel centres are `h_size / 2 + gap` apart. `lens[0].separation` is the physical
/// distance between the two lens optical centres in that same frame:
/// - Crystal Super 50/57PPD & Crystal Light: `separation == h_size / 2 + gap` (lens centred on panel)
/// - Crystal Super Ultrawide: `separation` is 4.0 mm narrower (2.0 mm nasal per eye -> 6.2 %)
/// - Dream Air SE (K10): `gap = 52.18 mm`, `separation` is 1.0 mm narrower (0.5 mm nasal -> 5.5 %)
///
/// Because `u_compute_distortion_rift_fov` computes `from_left` in the left-eye frame while `distort()`
/// evaluates in the right-eye frame (`-x` = nasal), passing `h_size - (separation - gap)` places the
/// optical centre at the exact physical nasal/temporal offset on all P3C models (QLED, Ultrawide,
/// Micro-OLED, Dream Air, Dream Air SE) without inflating `tan_scale.x`. Override: `PIMAX_LENS_SEP_MM`.
fn lens_center_separation(config: &PimaxDeviceConfig, h_size: f32) -> f32 {
    if let Some(mm) = std::env::var("PIMAX_LENS_SEP_MM").ok().and_then(|v| v.parse::<f32>().ok()) {
        let sep = mm / 1000.;
        if sep > 0. && sep < h_size {
            return sep;
        }
    }
    let lens = &config.lens[0];
    if lens.separation <= 0. {
        return h_size / 2.;
    }
    let eff = h_size - (lens.separation - config.displays[0].gap);
    if eff > 0. && eff < h_size {
        eff
    } else {
        h_size / 2.
    }
}

fn rift_eye_profile(config: &PimaxDeviceConfig) -> u_rift_eye_profile {
    let lens = &config.lens[0];
    let distortion = &lens.distortion_param;
    let chromatic_abberation: [f32; 4] = {
        let ca = &distortion.chromatic_aberration;
        match ca.len() {
            4 => ca[..].try_into().unwrap(),
            6 => [ca[0], ca[1], ca[3], ca[4]], // Assuming these contain second-order terms, TODO: Handle properly
            _ => {
                warn!("Invalid chromatic aberration parameters: {:?}", ca);
                // Better to not correct aberrations than crash on startup
                [0.; 4]
            },
        }
    };
    u_rift_eye_profile {
        eye_relief_m: 0.,
        k: distortion.k.as_ptr(),
        k_count: distortion.k.len() as i32,
        chromatic_abberation,
        max_r: distortion.max_radius,
        meters_per_tan_angle: lens.meters_per_tan_angle_at_center,
    }
}

fn rift_distortion(config: &PimaxDeviceConfig, fov: &xrt_fov, view: u32, u: f32, v: f32) -> xrt_uv_triplet {
    let mut out = xrt_uv_triplet::default();
    unsafe {
        u_compute_distortion_rift_fov(
            &rift_panel(config),
            &rift_eye_profile(config),
            fov,
            view,
            u,
            v,
            &mut out,
        )
    };
    out
}

fn seen_through_lens(config: &PimaxDeviceConfig, u: f32, v: f32) -> xrt_vec2 {
    use std::f32::consts::FRAC_PI_4;
    // A ±45° view maps tan-angle -1..1 straight onto 0..1.
    let unit = xrt_fov {
        angle_left: -FRAC_PI_4,
        angle_right: FRAC_PI_4,
        angle_up: FRAC_PI_4,
        angle_down: -FRAC_PI_4,
    };
    let g = rift_distortion(config, &unit, 1, u, v).g;
    xrt_vec2 {
        x: 2. * g.x - 1.,
        y: 2. * g.y - 1.,
    }
}

pub fn view_fov(config: &PimaxDeviceConfig, view: usize) -> xrt_fov {
    let panel = rift_panel(config);
    let lens_center_v = panel.lens_center_from_panel_top / panel.size_m.y;

    // Visible extent through the lens on each side of the optical centre (view 1 = unmirrored right eye, so u=1 is
    // the temporal edge). With the lens off-centre towards the nose the temporal half is the wider one. The eye cant
    // (fov_fix_degree) is applied to the view pose, not added to the frustum again.
    let outward = seen_through_lens(config, 1., lens_center_v).x.abs();
    let inward = seen_through_lens(config, 0., lens_center_v).x.abs();
    let (left, right) = if view == 0 {
        (outward, inward)
    } else {
        (inward, outward)
    };
    // Vertical is symmetrised to the larger half, matching the Pimax runtime.
    // The strip below the optical axis is overfill.
    let vertical = seen_through_lens(config, 0.5, 1.).y.atan();
    xrt_fov {
        angle_left: -left.atan(),
        angle_right: right.atan(),
        angle_up: vertical,
        angle_down: -vertical,
    }
}

pub unsafe extern "C" fn pimax_compute_distortion(
    xdev: *mut xrt_device,
    view: u32,
    u: f32,
    v: f32,
    out: *mut xrt_uv_triplet,
) -> xrt_result_t {
    if view >= 2 {
        return xrt_result::XRT_ERROR_INPUT_UNSUPPORTED;
    }

    // Diagnostic: PIMAX_BLANK_EYE=0|1 blacks out that view (uv outside the image: culled by SteamVR, border colour in
    // Monado). Tells which physical eye each viewport reaches; the stereo bug could be a swapped eye assignment.
    if crate::util::option_num("PIMAX_BLANK_EYE", -1) == view as i64 {
        let off = xrt_vec2 { x: -1., y: -1. };
        unsafe { *out = xrt_uv_triplet { r: off, g: off, b: off } };
        return xrt_result::XRT_SUCCESS;
    }

    let config = unsafe { &(*(xdev as *mut PimaxHmd)).config };
    let fov = view_fov(config, view as usize);

    let (u, v) = match config.render.eyes[view as usize].rotate {
        0 => (u, v),
        90 => (v, 1. - u),
        180 => (1. - u, 1. - v),
        270 => (1. - v, u),
        _ => return xrt_result::XRT_ERROR_INPUT_UNSUPPORTED,
    };
    let distortion = rift_distortion(config, &fov, view, u, v);
    unsafe { *out = distortion };
    xrt_result::XRT_SUCCESS
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg(h_size: f32, v_size: f32, gap: f32, separation: f32, rotate: u32) -> PimaxDeviceConfig {
        PimaxDeviceConfig {
            displays: [PimaxDeviceConfigDisplay {
                v_size,
                h_size,
                gap,
                native_width: 5088,
                native_height: 2544,
            }],
            lens_separation_level_offsets: vec![0.0, -0.0045],
            render: PimaxDeviceConfigRender {
                eyes: [
                    PimaxDeviceConfigRenderEye { rotate, fov_fix_degree: 0.0 },
                    PimaxDeviceConfigRenderEye { rotate, fov_fix_degree: 0.0 },
                ],
            },
            lens: [PimaxDeviceConfigLens {
                separation,
                meters_per_tan_angle_at_center: 0.013,
                v_center_off: 0.0,
                distortion_param: PimaxDeviceConfigLensDistortion {
                    k: vec![1.0, 1.0, 1.0, 1.0],
                    chromatic_aberration: vec![0.0, 0.0, 0.0, 0.0],
                    max_radius: 1.0,
                },
            }],
            q_d2i: [0.0, 0.0, 0.0, 1.0],
            t_d2i: [0.0, 0.0, 0.0],
        }
    }

    fn lcx(c: &PimaxDeviceConfig) -> f32 {
        let p = rift_panel(c);
        1.0 - 2.0 * p.lens_center_separation_m / p.size_m.x
    }

    #[test]
    fn lens_center_separation_all_models() {
        // Crystal Super 50PPD / 57PPD QLED: centered
        assert!(lcx(&cfg(0.12902, 0.06290, 0.0128, 0.07731, 180)).abs() < 1e-4);
        // Crystal Light (P3C9): centered (square 2880x2880 rotated 270/90)
        assert!(lcx(&cfg(0.11404, 0.05702, 0.0128, 0.06982, 270)).abs() < 1e-4);
        // Crystal Super Ultrawide: ~6.2% nasal (-0.062)
        assert!((lcx(&cfg(0.12902, 0.06290, 0.0128, 0.07331, 180)) - (-0.0620)).abs() < 1e-3);
        // Dream Air SE (K10): ~5.5% nasal (-0.055), NOT -2.55!
        assert!((lcx(&cfg(0.036629625, 0.0183148125, 0.0521836, 0.0694984125, 270)) - (-0.0546)).abs() < 1e-3);
        // Dream Air (K11): rotated non-square panel -> post-rot h_size=0.04838 -> ~2.5% nasal (-0.025)
        assert!((lcx(&cfg(0.04476, 0.02419, 0.0521836, 0.07577, 90)) - (-0.0250)).abs() < 1e-3);
        // Crystal Super Micro-OLED: rotated non-square panel -> post-rot h_size=0.04838 -> ~3.3% nasal (-0.033)
        assert!((lcx(&cfg(0.04476, 0.02419, 0.0521836, 0.0755736, 90)) - (-0.0331)).abs() < 1e-3);
    }
}
