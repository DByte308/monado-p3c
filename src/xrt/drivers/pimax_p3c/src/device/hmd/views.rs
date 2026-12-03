use monado_sys::{u_device_get_view_poses, u_distortion_mesh_fill_in_compute, xrt_blend_mode, xrt_device, xrt_distortion_model, xrt_fov, xrt_matrix_2x2, xrt_matrix_2x2__bindgen_ty_1, xrt_pose, xrt_quat, xrt_result, xrt_result_t, xrt_space_relation, xrt_vec2, xrt_vec3, xrt_view_type, xrt_visibility_mask, xrt_visibility_mask_type};
use super::PimaxHmd;
use crate::device::hmd::distortion::{
    PimaxDeviceConfigDisplay, PimaxDeviceConfigHiddenArea, pimax_compute_distortion, view_fov,
};
use crate::device::session::refresh_hz;

unsafe extern "C" {
    fn calloc(nmemb: usize, size: usize) -> *mut std::ffi::c_void;
}

/// `PIMAX_IPD_OFFSET_MM` (-5..5): added to the rendered eye distance only (world scale), as a
/// software IPD offset. The lenses are moved with `PIMAX_IPD_MM` instead. Live option (see `crate::live`).
fn render_ipd_offset_m() -> f32 {
    let mm = crate::live::get_str("PIMAX_IPD_OFFSET_MM").and_then(|v| v.trim().parse::<f32>().ok()).unwrap_or(0.0);
    mm.clamp(-5.0, 5.0) / 1000.0
}

/// `PIMAX_FOV_PERCENT` (50..100, default 100): selectable FOV levels. Scales the view tangents, so the image
/// is cropped and the compositor fills the rest with black. The compositor scales the recommended render size by the
/// same tangent ratio (view FOV vs distortion FOV), keeping the pixel density and saving GPU time.
/// `PIMAX_FOV_H_PERCENT` and `PIMAX_FOV_V_PERCENT` (50..100) override horizontal and vertical FOV independently,
/// falling back to `PIMAX_FOV_PERCENT` when unset.
fn read_axis_fov_scale(axis_var: &str, label: &str) -> f32 {
    let base = crate::util::option_num("PIMAX_FOV_PERCENT", 100);
    let pct = crate::util::option_num(axis_var, base).clamp(50, 100);
    if pct != 100 {
        info!("{label} FOV level {pct} %");
    }
    pct as f32 / 100.0
}

pub fn fov_scale_h() -> f32 {
    static V: std::sync::OnceLock<f32> = std::sync::OnceLock::new();
    *V.get_or_init(|| read_axis_fov_scale("PIMAX_FOV_H_PERCENT", "horizontal"))
}

pub fn fov_scale_v() -> f32 {
    static V: std::sync::OnceLock<f32> = std::sync::OnceLock::new();
    *V.get_or_init(|| read_axis_fov_scale("PIMAX_FOV_V_PERCENT", "vertical"))
}

pub fn fov_scale() -> f32 {
    fov_scale_h().min(fov_scale_v())
}

/// `XRT_FOVEATION_INSET_DEG` (10..90, default 25): full width/height of the foveal inset. Shared with the OpenXR
/// state tracker, which sizes the inset images from the angles this returns.
fn inset_half_fov_rad() -> f32 {
    static V: std::sync::OnceLock<f32> = std::sync::OnceLock::new();
    *V.get_or_init(|| {
        let deg = crate::util::option_num("XRT_FOVEATION_INSET_DEG", 25).clamp(10, 90);
        info!("foveal inset {deg} deg");
        (deg as f32 / 2.0).to_radians()
    })
}

fn scale_fov(f: &mut xrt_fov, kh: f32, kv: f32) {
    if kh < 1.0 {
        for a in [&mut f.angle_left, &mut f.angle_right] {
            *a = (a.tan() * kh).atan();
        }
    }
    if kv < 1.0 {
        for a in [&mut f.angle_up, &mut f.angle_down] {
            *a = (a.tan() * kv).atan();
        }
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
    let kh = fov_scale_h();
    let kv = fov_scale_v();
    for f in fovs.iter_mut().take(2) {
        scale_fov(f, kh, kv);
    }
    for (i, pose) in poses.iter_mut().enumerate().take(2) {
        // Rotation about +y: positive turns the left eye's forward vector (-z) towards -x.
        let outwards = if i == 0 { 1. } else { -1. };
        let (sin, cos) = (me.config.render.eyes[0].fov_fix_degree.to_radians() / 2.).sin_cos();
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

fn uv_to_tan(u: f32, v: f32, fov: &xrt_fov) -> xrt_vec2 {
    let tan_l = fov.angle_left.tan();
    let tan_r = fov.angle_right.tan();
    let tan_d = fov.angle_down.tan();
    let tan_u = fov.angle_up.tan();
    xrt_vec2 {
        x: tan_l + u * (tan_r - tan_l),
        y: tan_d + v * (tan_u - tan_d),
    }
}

fn build_visibility_mask_data(
    hidden: Option<&PimaxDeviceConfigHiddenArea>,
    custom_fov: bool,
    mask_type: xrt_visibility_mask_type,
    view_index: u32,
    fov: &xrt_fov,
) -> (Vec<u32>, Vec<xrt_vec2>) {
    if view_index >= 2 {
        return (Vec::new(), Vec::new());
    }
    let Some(h) = hidden.filter(|h| h.enable) else {
        return (Vec::new(), Vec::new());
    };
    let raw = if custom_fov && !h.triangles_custom_fov.is_empty() {
        &h.triangles_custom_fov
    } else {
        &h.triangles
    };
    if raw.len() < 6 || raw.len() % 6 != 0 {
        return (Vec::new(), Vec::new());
    }

    let mirror_x = view_index == 1;
    let mut tris_uv: Vec<[f32; 2]> = Vec::with_capacity(raw.len() / 2);
    for tri in raw.chunks_exact(6) {
        let map_u = |u: f32| if mirror_x { 1.0 - u } else { u };
        let a = [map_u(tri[0]), tri[1]];
        let mut b = [map_u(tri[2]), tri[3]];
        let mut c = [map_u(tri[4]), tri[5]];
        // Enforce CCW winding in +y-up view coordinates matching u_visibility_mask.c.
        let cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        if cross < 0.0 {
            std::mem::swap(&mut b, &mut c);
        }
        tris_uv.push(a);
        tris_uv.push(b);
        tris_uv.push(c);
    }

    match mask_type {
        xrt_visibility_mask_type::XRT_VISIBILITY_MASK_TYPE_HIDDEN_TRIANGLE_MESH => {
            let verts: Vec<xrt_vec2> = tris_uv.iter().map(|&[u, v]| uv_to_tan(u, v, fov)).collect();
            let indices: Vec<u32> = (0..verts.len() as u32).collect();
            (indices, verts)
        }
        xrt_visibility_mask_type::XRT_VISIBILITY_MASK_TYPE_LINE_LOOP
        | xrt_visibility_mask_type::XRT_VISIBILITY_MASK_TYPE_VISIBLE_TRIANGLE_MESH => {
            const EPS: f32 = 1e-4;
            let is_corner = |u: f32, v: f32| {
                (u <= EPS || u >= 1.0 - EPS) && (v <= EPS || v >= 1.0 - EPS)
            };
            let mut ring: Vec<[f32; 2]> = Vec::new();
            for &[u, v] in &tris_uv {
                if is_corner(u, v) {
                    continue;
                }
                if !ring.iter().any(|&[ru, rv]| (ru - u).abs() <= EPS && (rv - v).abs() <= EPS) {
                    ring.push([u, v]);
                }
            }
            if ring.len() < 3 {
                ring = vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
            } else {
                ring.sort_by(|a, b| {
                    let aa = (a[1] - 0.5).atan2(a[0] - 0.5);
                    let ba = (b[1] - 0.5).atan2(b[0] - 0.5);
                    aa.total_cmp(&ba)
                });
            }
            if mask_type == xrt_visibility_mask_type::XRT_VISIBILITY_MASK_TYPE_LINE_LOOP {
                let verts: Vec<xrt_vec2> = ring.iter().map(|&[u, v]| uv_to_tan(u, v, fov)).collect();
                let indices: Vec<u32> = (0..verts.len() as u32).collect();
                (indices, verts)
            } else {
                let n = ring.len() as u32;
                let mut verts: Vec<xrt_vec2> = ring.iter().map(|&[u, v]| uv_to_tan(u, v, fov)).collect();
                verts.push(uv_to_tan(0.5, 0.5, fov));
                let mut indices = Vec::with_capacity(ring.len() * 3);
                for i in 0..n {
                    indices.push(n);
                    indices.push(i);
                    indices.push((i + 1) % n);
                }
                (indices, verts)
            }
        }
        _ => (Vec::new(), Vec::new()),
    }
}

pub unsafe extern "C" fn pimax_get_visibility_mask(
    xdev: *mut xrt_device,
    mask_type: xrt_visibility_mask_type,
    view_index: u32,
    out_mask: *mut *mut xrt_visibility_mask,
) -> xrt_result_t {
    let me = unsafe { &*(xdev as *mut PimaxHmd) };
    let enabled = crate::util::option_bool("PIMAX_HIDDEN_AREA", true);
    let (indices, vertices) = if enabled && view_index < 2 {
        let kh = fov_scale_h();
        let kv = fov_scale_v();
        let mut fov = me.hmd_parts.distortion.fov[view_index as usize];
        scale_fov(&mut fov, kh, kv);
        build_visibility_mask_data(
            me.config.render.hidden_area.as_ref(),
            kh < 0.999 || kv < 0.999,
            mask_type,
            view_index,
            &fov,
        )
    } else {
        (Vec::new(), Vec::new())
    };

    let hdr_bytes = std::mem::size_of::<xrt_visibility_mask>();
    let idx_bytes = indices.len() * std::mem::size_of::<u32>();
    let vert_bytes = vertices.len() * std::mem::size_of::<xrt_vec2>();
    let ptr = unsafe { calloc(1, hdr_bytes + idx_bytes + vert_bytes) } as *mut xrt_visibility_mask;
    if ptr.is_null() {
        return xrt_result::XRT_ERROR_ALLOCATION;
    }
    unsafe {
        (*ptr).type_ = mask_type;
        (*ptr).index_count = indices.len() as u32;
        (*ptr).vertex_count = vertices.len() as u32;
        let idx_dst = (ptr as *mut u8).add(hdr_bytes) as *mut u32;
        if !indices.is_empty() {
            std::ptr::copy_nonoverlapping(indices.as_ptr(), idx_dst, indices.len());
        }
        if !vertices.is_empty() {
            let vert_dst = idx_dst.add(indices.len()) as *mut xrt_vec2;
            std::ptr::copy_nonoverlapping(vertices.as_ptr(), vert_dst, vertices.len());
        }
        *out_mask = ptr;
    }
    xrt_result::XRT_SUCCESS
}

#[cfg(test)]
mod tests {
    use super::*;

    fn symmetric_fov() -> xrt_fov {
        let a = std::f32::consts::FRAC_PI_4;
        xrt_fov { angle_left: -a, angle_right: a, angle_up: a, angle_down: -a }
    }

    fn p3c10_hidden() -> PimaxDeviceConfigHiddenArea {
        PimaxDeviceConfigHiddenArea {
            enable: true,
            triangles: vec![
                0.3, 0.0, 0.0, 0.0, 0.0, 0.3,
                0.0, 0.65, 0.0, 1.0, 0.35, 1.0,
                0.65, 1.0, 1.0, 1.0, 1.0, 0.65,
                1.0, 0.3, 1.0, 0.0, 0.7, 0.0,
            ],
            triangles_custom_fov: vec![
                0.4, 0.0, 0.0, 0.0, 0.0, 0.4,
                0.0, 0.6, 0.0, 1.0, 0.4, 1.0,
                0.8, 1.0, 1.0, 1.0, 1.0, 0.8,
                1.0, 0.2, 1.0, 0.0, 0.8, 0.0,
            ],
        }
    }

    #[test]
    fn hidden_mesh_winding_and_right_eye_mirror() {
        let h = p3c10_hidden();
        let fov = symmetric_fov();

        let (idx_l, verts_l) = build_visibility_mask_data(
            Some(&h),
            true,
            xrt_visibility_mask_type::XRT_VISIBILITY_MASK_TYPE_HIDDEN_TRIANGLE_MESH,
            0,
            &fov,
        );
        assert_eq!(idx_l.len(), 12);
        assert_eq!(verts_l.len(), 12);
        for tri in verts_l.chunks_exact(3) {
            let cross = (tri[1].x - tri[0].x) * (tri[2].y - tri[0].y)
                - (tri[1].y - tri[0].y) * (tri[2].x - tri[0].x);
            assert!(cross > 0.0, "expected CCW hidden triangle");
        }

        let (idx_r, verts_r) = build_visibility_mask_data(
            Some(&h),
            true,
            xrt_visibility_mask_type::XRT_VISIBILITY_MASK_TYPE_HIDDEN_TRIANGLE_MESH,
            1,
            &fov,
        );
        assert_eq!(idx_r.len(), 12);
        assert_eq!(verts_r.len(), 12);
        // Right eye mirrors asymmetric custom-FOV 0.4 bottom-left cutout onto bottom-right (+1.0).
        let bottom_right_x_max = verts_r.iter().filter(|v| v.y < 0.0).map(|v| v.x).fold(f32::NEG_INFINITY, f32::max);
        assert!((bottom_right_x_max - 1.0).abs() < 1e-5);
        for tri in verts_r.chunks_exact(3) {
            let cross = (tri[1].x - tri[0].x) * (tri[2].y - tri[0].y)
                - (tri[1].y - tri[0].y) * (tri[2].x - tri[0].x);
            assert!(cross > 0.0, "expected CCW mirrored right-eye hidden triangle");
        }
    }

    #[test]
    fn line_loop_and_visible_mesh_and_disabled() {
        let h = p3c10_hidden();
        let fov = symmetric_fov();

        let (l_idx, l_verts) = build_visibility_mask_data(
            Some(&h),
            false,
            xrt_visibility_mask_type::XRT_VISIBILITY_MASK_TYPE_LINE_LOOP,
            0,
            &fov,
        );
        assert_eq!(l_idx.len(), 8);
        assert_eq!(l_verts.len(), 8);

        let (v_idx, v_verts) = build_visibility_mask_data(
            Some(&h),
            false,
            xrt_visibility_mask_type::XRT_VISIBILITY_MASK_TYPE_VISIBLE_TRIANGLE_MESH,
            0,
            &fov,
        );
        assert_eq!(v_verts.len(), 9);
        assert_eq!(v_idx.len(), 24);
        for tri in v_idx.chunks_exact(3) {
            let a = v_verts[tri[0] as usize];
            let b = v_verts[tri[1] as usize];
            let c = v_verts[tri[2] as usize];
            let cross = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
            assert!(cross > 0.0, "expected CCW visible triangle");
        }

        let mut off = h.clone();
        off.enable = false;
        let (e_idx, e_verts) = build_visibility_mask_data(
            Some(&off),
            false,
            xrt_visibility_mask_type::XRT_VISIBILITY_MASK_TYPE_HIDDEN_TRIANGLE_MESH,
            0,
            &fov,
        );
        assert!(e_idx.is_empty() && e_verts.is_empty());

        let (q_idx, q_verts) = build_visibility_mask_data(
            Some(&h),
            false,
            xrt_visibility_mask_type::XRT_VISIBILITY_MASK_TYPE_HIDDEN_TRIANGLE_MESH,
            2,
            &fov,
        );
        assert!(q_idx.is_empty() && q_verts.is_empty());
    }

    #[test]
    fn scale_fov_per_axis() {
        let base = symmetric_fov();

        let mut same = base;
        scale_fov(&mut same, 1.0, 1.0);
        assert!((same.angle_left - base.angle_left).abs() < 1e-6);
        assert!((same.angle_right - base.angle_right).abs() < 1e-6);
        assert!((same.angle_up - base.angle_up).abs() < 1e-6);
        assert!((same.angle_down - base.angle_down).abs() < 1e-6);

        let mut h_only = base;
        scale_fov(&mut h_only, 0.8, 1.0);
        assert!((h_only.angle_left.tan() - base.angle_left.tan() * 0.8).abs() < 1e-5);
        assert!((h_only.angle_right.tan() - base.angle_right.tan() * 0.8).abs() < 1e-5);
        assert!((h_only.angle_up - base.angle_up).abs() < 1e-6);
        assert!((h_only.angle_down - base.angle_down).abs() < 1e-6);

        let mut v_only = base;
        scale_fov(&mut v_only, 1.0, 0.85);
        assert!((v_only.angle_left - base.angle_left).abs() < 1e-6);
        assert!((v_only.angle_right - base.angle_right).abs() < 1e-6);
        assert!((v_only.angle_up.tan() - base.angle_up.tan() * 0.85).abs() < 1e-5);
        assert!((v_only.angle_down.tan() - base.angle_down.tan() * 0.85).abs() < 1e-5);
    }
}

