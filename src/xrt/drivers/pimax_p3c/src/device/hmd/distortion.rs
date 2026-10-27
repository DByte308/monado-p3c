use crate::xrt::{
    u_compute_distortion_rift_fov, u_rift_eye_profile, u_rift_panel, xrt_device, xrt_fov, xrt_pose,
    xrt_quat, xrt_result, xrt_result_t, xrt_uv_triplet, xrt_vec2, xrt_vec3,
};
use serde::Deserialize;
use std::f32::consts::PI;
use std::sync::OnceLock;

#[derive(Deserialize)]
pub struct PimaxDeviceConfig {
    pub displays: [PimaxDeviceConfigDisplay; 1],
    pub render: PimaxDeviceConfigRender,
    pub lens: [PimaxDeviceConfigLens; 1],
    q_d2i: [f32; 4],
    t_d2i: [f32; 3],
}

impl PimaxDeviceConfig {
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
    pub fov_fix_degree: f32,
}

#[derive(Deserialize)]
pub struct PimaxDeviceConfigDisplay {
    pub v_size: f32,
    pub h_size: f32,
    pub native_width: u32,
    pub native_height: u32,
}

#[derive(Deserialize)]
pub struct PimaxDeviceConfigLens {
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

pub static PIMAX_DEVICE_CONFIG: OnceLock<PimaxDeviceConfig> = OnceLock::new();

fn rift_panel() -> u_rift_panel {
    let PimaxDeviceConfigDisplay {
        h_size,
        v_size,
        native_width,
        native_height,
    } = PIMAX_DEVICE_CONFIG.get().unwrap().displays[0];
    let lens = &PIMAX_DEVICE_CONFIG.get().unwrap().lens[0];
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
        lens_center_separation_m: h_size / 2.,
        lens_center_from_panel_top: v_size / 2. + lens.v_center_off,
        lens_diameter_m: 0.,
    }
}

fn rift_eye_profile() -> u_rift_eye_profile {
    let lens = &PIMAX_DEVICE_CONFIG.get().unwrap().lens[0];
    let distortion = &lens.distortion_param;
    u_rift_eye_profile {
        eye_relief_m: 0.,
        k: distortion.k.as_ptr(),
        k_count: distortion.k.len() as i32,
        chromatic_abberation: distortion.chromatic_aberration[..].try_into().unwrap(),
        max_r: distortion.max_radius,
        meters_per_tan_angle: lens.meters_per_tan_angle_at_center,
    }
}

fn rift_distortion(fov: &xrt_fov, view: u32, u: f32, v: f32) -> xrt_uv_triplet {
    let mut out = xrt_uv_triplet::default();
    unsafe {
        u_compute_distortion_rift_fov(
            &rift_panel(),
            &rift_eye_profile(),
            fov,
            view,
            u,
            v,
            &mut out,
        )
    };
    out
}

fn seen_through_lens(u: f32, v: f32) -> xrt_vec2 {
    use std::f32::consts::FRAC_PI_4;
    // A ±45° view maps tan-angle -1..1 straight onto 0..1.
    let unit = xrt_fov {
        angle_left: -FRAC_PI_4,
        angle_right: FRAC_PI_4,
        angle_up: FRAC_PI_4,
        angle_down: -FRAC_PI_4,
    };
    let g = rift_distortion(&unit, 1, u, v).g;
    xrt_vec2 {
        x: 2. * g.x - 1.,
        y: 2. * g.y - 1.,
    }
}

pub fn view_fov(view: usize) -> xrt_fov {
    let PimaxDeviceConfigDisplay { v_size, .. } = PIMAX_DEVICE_CONFIG.get().unwrap().displays[0];
    let lens_center_v = 0.5 + PIMAX_DEVICE_CONFIG.get().unwrap().lens[0].v_center_off / v_size;

    let base = seen_through_lens(1., lens_center_v).x.atan();
    let fix = 6. / 180. * PI * if view == 0 { 1. } else { -1. }; // render.eyes[].fov_fix_degree = 6 deg
    let (outward, inward) = ((base + fix).tan(), (base - fix).tan());
    let (left, right) = if view == 0 {
        (outward, inward)
    } else {
        (inward, outward)
    };
    // Vertical is symmetrised to the larger half, matching the Pimax runtime.
    // The strip below the optical axis is overfill.
    let vertical = seen_through_lens(0.5, 1.).y.atan();
    xrt_fov {
        angle_left: -left.atan(),
        angle_right: right.atan(),
        angle_up: vertical,
        angle_down: -vertical,
    }
}

pub unsafe extern "C" fn pimax_compute_distortion(
    _xdev: *mut xrt_device,
    view: u32,
    u: f32,
    v: f32,
    out: *mut xrt_uv_triplet,
) -> xrt_result_t {
    if view >= 2 {
        return xrt_result::XRT_ERROR_INPUT_UNSUPPORTED;
    }

    let distortion = rift_distortion(&view_fov(view as usize), view, 1. - u, 1. - v);
    unsafe { *out = distortion };
    xrt_result::XRT_SUCCESS
}
