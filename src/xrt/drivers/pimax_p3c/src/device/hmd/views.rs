use monado_sys::{u_device_get_view_poses, u_distortion_mesh_fill_in_compute, xrt_blend_mode, xrt_device, xrt_distortion_model, xrt_fov, xrt_matrix_2x2, xrt_matrix_2x2__bindgen_ty_1, xrt_pose, xrt_quat, xrt_result, xrt_result_t, xrt_space_relation, xrt_vec3, xrt_view_type};
use super::PimaxHmd;
use crate::device::hmd::distortion::{
    PimaxDeviceConfigDisplay, pimax_compute_distortion, view_fov,
};
use crate::device::session::refresh_hz;

/// `PIMAX_IPD_OFFSET_MM` (-5..5): added to the rendered eye distance only (world scale), as a
/// software IPD offset. The lenses are moved with `PIMAX_IPD_MM` instead.
fn render_ipd_offset_m() -> f32 {
    static OFF: std::sync::OnceLock<f32> = std::sync::OnceLock::new();
    *OFF.get_or_init(|| {
        let mm = std::env::var("PIMAX_IPD_OFFSET_MM").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(0.0);
        let mm = mm.clamp(-5.0, 5.0);
        if mm != 0.0 {
            info!("render IPD offset {mm} mm");
        }
        mm / 1000.0
    })
}

/// `PIMAX_FOV_PERCENT` (50..100, default 100): selectable FOV levels. Scales the view tangents, so the image
/// is cropped and the compositor fills the rest with black. The compositor scales the recommended render size by the
/// same tangent ratio (view FOV vs distortion FOV), keeping the pixel density and saving GPU time.
pub fn fov_scale() -> f32 {
    static V: std::sync::OnceLock<f32> = std::sync::OnceLock::new();
    *V.get_or_init(|| {
        let pct = crate::util::option_num("PIMAX_FOV_PERCENT", 100).clamp(50, 100);
        if pct != 100 {
            info!("FOV level {pct} %");
        }
        pct as f32 / 100.0
    })
}

/// `XRT_FOVEATION_INSET_DEG` (10..90, default 40): full width/height of the foveal inset. Shared with the OpenXR
/// state tracker, which sizes the inset images from the angles this returns.
fn inset_half_fov_rad() -> f32 {
    static V: std::sync::OnceLock<f32> = std::sync::OnceLock::new();
    *V.get_or_init(|| {
        let deg = crate::util::option_num("XRT_FOVEATION_INSET_DEG", 40).clamp(10, 90);
        info!("foveal inset {deg} deg");
        (deg as f32 / 2.0).to_radians()
    })
}

fn scale_fov(f: &mut xrt_fov, k: f32) {
    if k >= 1.0 {
        return;
    }
    for a in [&mut f.angle_left, &mut f.angle_right, &mut f.angle_up, &mut f.angle_down] {
        *a = (a.tan() * k).atan();
    }
}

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
        // Full panel size: the compositor's scratch images cover the full distortion FOV. The recommended size for
        // apps follows the (possibly narrower) view FOV, see comp_compositor.c.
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
    // Lens IPD as reported by the headset (follows the lens motors); 63 mm until the first status report.
    let ipd = me.tracking.ipd_meters().unwrap_or(0.063);
    let eye_relation = xrt_vec3 {
        x: ipd + render_ipd_offset_m(),
        ..unsafe { *default_eye_relation }
    };
    let quad = view_type == xrt_view_type::XRT_VIEW_TYPE_QUAD && view_count == 4;
    let ret = unsafe {
        u_device_get_view_poses(
            xdev,
            &eye_relation,
            at_timestamp_ns,
            if quad { xrt_view_type::XRT_VIEW_TYPE_STEREO } else { view_type },
            if quad { 2 } else { view_count },
            out_head_relation,
            out_fovs,
            out_poses,
        )
    };
    if ret != xrt_result::XRT_SUCCESS {
        return ret;
    }
    let poses = unsafe { std::slice::from_raw_parts_mut(out_poses, view_count as usize) };
    let fovs = unsafe { std::slice::from_raw_parts_mut(out_fovs, view_count as usize) };
    for f in fovs.iter_mut().take(2) {
        scale_fov(f, fov_scale());
    }
    for (i, pose) in poses.iter_mut().enumerate().take(2) {
        // Rotation about +y: positive turns the left eye's forward vector (-z) towards -x.
        let outwards = if i == 0 { 1. } else { -1. };
        // PIMAX_CANT_SCALE (percent, default 100) scales the outward view rotation: 0 = no cant, -100 = reversed.
        let cant = crate::util::option_num("PIMAX_CANT_SCALE", 100) as f32 / 100.;
        let (sin, cos) = (me.config.render.eyes[0]
            .fov_fix_degree
            .to_radians()
            * cant
            / 2.)
            .sin_cos();
        pose.orientation = xrt_quat {
            x: 0.,
            y: outwards * sin,
            z: 0.,
            w: cos,
        };
    }
    if quad {
        // Views 2-3 are the foveal inset: centred on the gaze direction (head frame), fixed fine FOV.
        let gaze = me.eye.as_ref().and_then(|e| {
            e.touch();
            e.gaze()
        });
        let half = inset_half_fov_rad();
        for i in 0..2 {
            let eye_pos = poses[i].position;
            poses[2 + i] = xrt_pose {
                orientation: match &gaze {
                    Some(g) => crate::device::eye::gaze_pose(g).orientation,
                    None => poses[i].orientation, // no gaze: inset sits straight ahead in the eye's view
                },
                position: eye_pos,
            };
            fovs[2 + i] = xrt_fov { angle_left: -half, angle_right: half, angle_up: half, angle_down: -half };
        }
    }
    xrt_result::XRT_SUCCESS
}

