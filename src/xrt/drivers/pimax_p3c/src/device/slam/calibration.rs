use pimax_protocol::calibration::{CameraCalibration, SlamCalibration};
use monado_sys::{t_slam_calibration, xrt_pose, xrt_vec3_f64, XRT_TRACKING_MAX_CAMS, t_slam_camera_calibration, t_camera_calibration, xrt_size, t_camera_calibration_kb4_params, t_camera_distortion_model, t_slam_imu_calibration, t_inertial_calibration, t_imu_calibration};
use monado_sys::math::{matrix_4x4_from_pose, pose_from_rotation_vector, pose_from_rt, pose_invert, pose_transform};
use crate::device::session::camera_hz;

pub const IMU_HZ: f64 = 1000.0;

/// Basalt defaults, when missing from the headset calibration document
const ACCEL_BIAS_STD: f64 = 0.001;
const GYRO_BIAS_STD: f64 = 0.0001;
const ACCEL_NOISE_STD: f64 = 0.016;
const GYRO_NOISE_STD: f64 = 0.000282;

pub fn to_headset_frame_vec(v: xrt_vec3_f64) -> xrt_vec3_f64 {
    xrt_vec3_f64 { x: -v.x, y: v.y, z: -v.z }
}

/// Camera timestamps carry `delta` to land on the IMU timeline. Nanoseconds.
pub fn camera_time_offset_ns(doc: &SlamCalibration) -> i64 {
    -(doc.imu.time_offset_s * 1e9) as i64
}

/// In the document's (OpenCV) camera convention, not Monado's.
pub(crate) fn camera_in_imu(doc: &SlamCalibration, cam: &CameraCalibration) -> xrt_pose {
    let t_imu_cam0 = pose_from_rotation_vector(doc.imu.om_body_cam, doc.imu.t_body_cam);
    let t_cam0_cami = pose_invert(&pose_from_rt(cam.rig_rotation, cam.rig_translation));
    pose_transform(&t_imu_cam0, &t_cam0_cami)
}

pub fn to_slam_calibration(doc: &SlamCalibration) -> t_slam_calibration {
    let cam_count = doc.cameras.len().min(XRT_TRACKING_MAX_CAMS as usize);
    let mut out: t_slam_calibration = unsafe { std::mem::zeroed() };
    out.cam_count = cam_count as i32;
    out.imu = imu_calibration(doc);
    for (i, cam) in doc.cameras.iter().take(cam_count).enumerate() {
        out.cams[i] = t_slam_camera_calibration {
            base: camera_calibration(cam),
            T_imu_cam: matrix_4x4_from_pose(&camera_in_imu(doc, cam)),
            frequency: (camera_hz() / 2) as f64,
        };
    }
    out
}

pub fn camera_pose_in_imu(doc: &SlamCalibration, i: usize) -> Option<xrt_pose> {
    let cam = doc.cameras.get(i)?;
    let cv_to_xr = pose_from_rt([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]], [0.0; 3]);
    Some(pose_transform(&camera_in_imu(doc, cam), &cv_to_xr))
}

pub fn camera_calibration(cam: &CameraCalibration) -> t_camera_calibration {
    let [fx, fy] = cam.focal_length;
    let [cx, cy] = cam.principal_point;
    let mut base: t_camera_calibration = unsafe { std::mem::zeroed() };
    base.image_size_pixels = xrt_size { w: cam.width as i32, h: cam.height as i32 };
    base.intrinsics = [[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]];
    let k = |i: usize| cam.distortion.get(i).copied().unwrap_or(0.0);
    base.__bindgen_anon_1.kb4 = t_camera_calibration_kb4_params { k1: k(0), k2: k(1), k3: k(2), k4: k(3) };
    base.distortion_model = t_camera_distortion_model::T_DISTORTION_FISHEYE_KB4;
    base
}

fn imu_calibration(doc: &SlamCalibration) -> t_slam_imu_calibration {
    let imu = &doc.imu;

    let accel_bias_std = ACCEL_BIAS_STD;
    let gyro_bias_std = GYRO_BIAS_STD;
    let accel_noise = if imu.noise.stationary_accel > 0. {
        imu.noise.stationary_accel
    } else {
        ACCEL_NOISE_STD
    };
    let gyro_noise = if imu.noise.stationary_gyro > 0. {
        imu.noise.stationary_gyro
    } else {
        GYRO_NOISE_STD
    };

    let inertial = |bias: [f64; 3], bias_std: f64, noise: f64| t_inertial_calibration {
        transform: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        offset: [-bias[0], -bias[1], -bias[2]],
        bias_std: [bias_std; 3],
        noise_std: [noise; 3],
    };
    t_slam_imu_calibration {
        base: t_imu_calibration {
            accel: inertial(imu.accel_bias, accel_bias_std, accel_noise),
            gyro: inertial(imu.gyro_bias, gyro_bias_std, gyro_noise),
        },
        frequency: IMU_HZ,
    }
}
