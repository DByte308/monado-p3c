use monado_sys::{u_device_get_view_poses, u_distortion_mesh_fill_in_compute, xrt_blend_mode, xrt_device, xrt_distortion_model, xrt_fov, xrt_matrix_2x2, xrt_matrix_2x2__bindgen_ty_1, xrt_pose, xrt_quat, xrt_result, xrt_result_t, xrt_space_relation, xrt_vec3, xrt_view_type};
use super::PimaxHmd;
use crate::device::hmd::distortion::{
    PimaxDeviceConfigDisplay, pimax_compute_distortion, view_fov,
};
use crate::device::session::refresh_hz;

pub unsafe fn setup_views(me: &mut PimaxHmd) {
    let PimaxDeviceConfigDisplay {
        native_width,
        native_height,
        ..
    } = me.config.displays[0];
    let view_rotation = me.config.render.eyes[0].rotate;

    let hmd = &mut *me.hmd_parts;
    let eye_w = native_width / 2;
    let eye_h = native_height;

    hmd.screens[0].w_pixels = native_width as i32;
    hmd.screens[0].h_pixels = native_height as i32;
    hmd.screens[0].nominal_frame_interval_ns = 1_000_000_000 / refresh_hz(me.model) as u64;

    hmd.blend_modes[0] = xrt_blend_mode::XRT_BLEND_MODE_OPAQUE;
    hmd.blend_mode_count = 1;

    for (i, view) in hmd.views.iter_mut().enumerate().take(2) {
        if view_rotation == 90 || view_rotation == 270 {
            view.display.w_pixels = eye_h;
            view.display.h_pixels = eye_w;
        } else {
            view.display.w_pixels = eye_w;
            view.display.h_pixels = eye_h;
        }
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
        hmd.distortion.fov[view] = view_fov(&me.config, view);
    }
    me.base.compute_distortion = Some(pimax_compute_distortion);
    hmd.distortion.models = xrt_distortion_model::XRT_DISTORTION_MODEL_COMPUTE;
    hmd.distortion.preferred = xrt_distortion_model::XRT_DISTORTION_MODEL_COMPUTE;

    // Calls back into `pimax_compute_distortion`, which reads `me.config` through this pointer.
    let xdev: *mut PimaxHmd = me;
    unsafe { u_distortion_mesh_fill_in_compute(xdev.cast()) };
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
        let (sin, cos) = (me.config.render.eyes[0]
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
