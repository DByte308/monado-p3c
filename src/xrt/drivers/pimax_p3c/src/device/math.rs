use crate::xrt::*;

pub const XRT_QUAT_IDENTITY: xrt_quat = xrt_quat { x: 0., y: 0., z: 0., w: 1. };
pub const XRT_VEC3_ZERO: xrt_vec3 = xrt_vec3 { x: 0., y: 0., z: 0. };
pub const XRT_POSE_IDENTITY: xrt_pose = xrt_pose { orientation: XRT_QUAT_IDENTITY, position: XRT_VEC3_ZERO };

pub fn quat_rotate_vec3(q: &xrt_quat, v: &xrt_vec3) -> xrt_vec3 {
    let mut out = xrt_vec3::default();
    unsafe { math_quat_rotate_vec3(q, v, &mut out) };
    out
}

/// `a * b`: `b` in `a`'s frame.
pub fn pose_transform(a: &xrt_pose, b: &xrt_pose) -> xrt_pose {
    let mut out = xrt_pose::default();
    unsafe { math_pose_transform(a, b, &mut out) };
    out
}

pub fn pose_transform_point(pose: &xrt_pose, point: &xrt_vec3) -> xrt_vec3 {
    let mut out = xrt_vec3::default();
    unsafe { math_pose_transform_point(pose, point, &mut out) };
    out
}

pub fn vec3_cross(a: &xrt_vec3, b: &xrt_vec3) -> xrt_vec3 {
    xrt_vec3 { x: a.y * b.z - a.z * b.y, y: a.z * b.x - a.x * b.z, z: a.x * b.y - a.y * b.x }
}

pub fn pose_invert(pose: &xrt_pose) -> xrt_pose {
    let mut out = xrt_pose::default();
    unsafe { math_pose_invert(pose, &mut out) };
    out
}

/// `r` is row-major.
pub fn pose_from_rt(r: [[f64; 3]; 3], t: [f64; 3]) -> xrt_pose {
    let mat = xrt_matrix_3x3 { v: std::array::from_fn(|i| r[i / 3][i % 3] as f32) };
    let mut orientation = xrt_quat::default();
    unsafe {
        math_quat_from_matrix_3x3(&mat, &mut orientation);
        // Eigen does not renormalise, and the matrices come from files a few digits wide.
        math_quat_normalize(&mut orientation);
    }
    xrt_pose { orientation, position: vec3_from_f64(t) }
}

pub fn pose_from_rotation_vector(om: [f64; 3], t: [f64; 3]) -> xrt_pose {
    let mut orientation = xrt_quat::default();
    unsafe { math_quat_exp_so3(&vec3_from_f64(om), &mut orientation) };
    xrt_pose { orientation, position: vec3_from_f64(t) }
}

pub fn pose_from_isometry(isometry: xrt_matrix_4x4) -> xrt_pose {
    let mut out = xrt_pose::default();
    unsafe { math_pose_from_isometry(&isometry, &mut out) };
    out
}

/// Column-major, as `t_slam_camera_calibration::T_imu_cam` documents.
pub fn matrix_4x4_from_pose(pose: &xrt_pose) -> xrt_matrix_4x4 {
    let mut out = xrt_matrix_4x4::default();
    unsafe { math_matrix_4x4_isometry_from_pose(pose, &mut out) };
    out
}

fn vec3_from_f64([x, y, z]: [f64; 3]) -> xrt_vec3 {
    xrt_vec3 { x: x as f32, y: y as f32, z: z as f32 }
}
