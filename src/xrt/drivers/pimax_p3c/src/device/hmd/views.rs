use super::{PimaxHmd, PimaxP3CHmdDisplay};
use crate::config;
use crate::device::hmd::distortion::{
    PIMAX_DEVICE_CONFIG, PimaxDeviceConfigDisplay, pimax_compute_distortion, view_fov,
};
use crate::xrt::*;

const DISPLAY_REFRESH_HZ: u64 = 90;

pub unsafe fn setup_views(me: &mut PimaxHmd, hmd_identifier: PimaxP3CHmdDisplay) {
    let config_name = match hmd_identifier {
        PimaxP3CHmdDisplay::DreamAir => "Pimax K11.json",
        PimaxP3CHmdDisplay::DreamAirSE => "Pimax K10.json",
        PimaxP3CHmdDisplay::CrystalLight => "Pimax P3C9.json",
        PimaxP3CHmdDisplay::CrystalSuper50PPD => "Pimax P3C10 50PPD QLED.json",
        PimaxP3CHmdDisplay::CrystalSuper57PPD => "Pimax P3C10 57PPD QLED.json",
        PimaxP3CHmdDisplay::CrystalSuperUltrawide => "Pimax P3C10 Ultrawide.json",
        PimaxP3CHmdDisplay::CrystalSuperOLED => "Pimax P3C10 Micro-OLED.json",
    };
    let device_config = config::read(format!("displays/{config_name}"))
        .map_err(|e| e.to_string())
        .and_then(|json| serde_json::from_str(&json).map_err(|e| format!("{config_name}: {e}")))
        .unwrap_or_else(|e| panic!("display config: {e}"));
    PIMAX_DEVICE_CONFIG.set(device_config).ok();

    let PimaxDeviceConfigDisplay {
        native_width,
        native_height,
        ..
    } = PIMAX_DEVICE_CONFIG.get().unwrap().displays[0];

    let hmd = &mut *me.hmd_parts;
    let eye_w = native_width / 2;
    let eye_h = native_height;

    hmd.screens[0].w_pixels = native_width as i32;
    hmd.screens[0].h_pixels = native_height as i32;
    hmd.screens[0].nominal_frame_interval_ns = 1_000_000_000 / DISPLAY_REFRESH_HZ;

    hmd.blend_modes[0] = xrt_blend_mode::XRT_BLEND_MODE_OPAQUE;
    hmd.blend_mode_count = 1;

    for (i, view) in hmd.views.iter_mut().enumerate().take(2) {
        view.display.w_pixels = eye_w;
        view.display.h_pixels = eye_h;
        view.viewport.x_pixels = eye_w * i as u32;
        view.viewport.y_pixels = 0;
        view.viewport.w_pixels = eye_w;
        view.viewport.h_pixels = eye_h;
        view.rot = xrt_matrix_2x2 {
            __bindgen_anon_1: xrt_matrix_2x2__bindgen_ty_1 {
                v: [1., 0., 0., 1.],
            },
        };
    }

    for view in 0..2 {
        hmd.distortion.fov[view] = view_fov(view);
    }
    me.base.compute_distortion = Some(pimax_compute_distortion);
    hmd.distortion.models = xrt_distortion_model::XRT_DISTORTION_MODEL_COMPUTE;
    hmd.distortion.preferred = xrt_distortion_model::XRT_DISTORTION_MODEL_COMPUTE;

    unsafe { u_distortion_mesh_fill_in_compute(&mut me.base) };
}

pub unsafe extern "C" fn pimax_get_view_poses(
    xdev: *mut xrt_device,
    default_eye_relation: *const xrt_vec3,
    at_timestamp_ns: i64,
    view_type: xrt_view_type,
    view_count: u32,
    out_head_relation: *mut xrt_space_relation,
    out_fovs: *mut xrt_fov,
    out_poses: *mut xrt_pose,
) -> xrt_result_t {
    let me = unsafe { &*(xdev as *mut PimaxHmd) };
    let Some(ipd) = me.tracking.ipd_meters() else {
        return xrt_result::XRT_ERROR_DEVICE_CREATION_FAILED;
    };
    let eye_relation = xrt_vec3 {
        x: ipd,
        ..unsafe { *default_eye_relation }
    };
    let ret = unsafe {
        u_device_get_view_poses(
            xdev,
            &eye_relation,
            at_timestamp_ns,
            view_type,
            view_count,
            out_head_relation,
            out_fovs,
            out_poses,
        )
    };
    if ret != xrt_result::XRT_SUCCESS {
        return ret;
    }
    let poses = unsafe { std::slice::from_raw_parts_mut(out_poses, view_count as usize) };
    for (i, pose) in poses.iter_mut().enumerate().take(2) {
        // Rotation about +y: positive turns the left eye's forward vector (-z) towards -x.
        let outwards = if i == 0 { 1. } else { -1. };
        let (sin, cos) = (PIMAX_DEVICE_CONFIG.get().unwrap().render.eyes[0]
            .fov_fix_degree
            .to_radians()
            / 2.)
            .sin_cos();
        pose.orientation = xrt_quat {
            x: 0.,
            y: outwards * sin,
            z: 0.,
            w: cos,
        };
    }
    xrt_result::XRT_SUCCESS
}
