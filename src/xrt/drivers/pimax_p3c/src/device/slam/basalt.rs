use serde_json::{Value, json};
use std::ffi::CString;
use std::path::PathBuf;
use std::{fs, io, process};
use monado_sys::math::pose_from_isometry;
use monado_sys::{t_camera_distortion_model, t_slam_calibration};

const VIO_CONFIG: &str = include_str!("basalt_vio_config.json");
pub struct ConfigFiles {
    dir: PathBuf,
    unified: CString,
}

impl ConfigFiles {
    pub fn write(calib: &t_slam_calibration) -> io::Result<Self> {
        let calib_json = calibration_json(calib).map_err(io::Error::other)?;
        let dir = std::env::temp_dir().join(format!("pimax-basalt-{}", process::id()));
        fs::create_dir_all(&dir)?;
        let mut files = Self { dir, unified: CString::default() };

        let calib_path = files.dir.join("calibration.json");
        let vio_path = files.dir.join("vio_config.json");
        let unified_path = files.dir.join("basalt.toml");
        let calib_pretty = serde_json::to_string_pretty(&calib_json)?;
        fs::write(&calib_path, &calib_pretty)?;
        let rt_dir = crate::util::runtime_dir().join("pimax-p3c");
        if fs::create_dir_all(&rt_dir).is_ok() {
            let tmp = rt_dir.join("calibration.json.tmp");
            if fs::write(&tmp, &calib_pretty).is_ok() {
                let _ = fs::rename(&tmp, rt_dir.join("calibration.json"));
            }
        }
        let vio_config = match std::env::var("PIMAX_BASALT_OPTICAL_FLOW") {
            Ok(mode) if mode == "frame_to_frame" || mode == "patch" => {
                match serde_json::from_str::<Value>(VIO_CONFIG) {
                    Ok(mut v) => {
                        if let Some(obj) = v.get_mut("value0").and_then(Value::as_object_mut) {
                            obj.insert("config.optical_flow_type".into(), Value::String(mode));
                        }
                        serde_json::to_string_pretty(&v).unwrap_or_else(|_| VIO_CONFIG.to_string())
                    }
                    Err(_) => VIO_CONFIG.to_string(),
                }
            }
            _ => VIO_CONFIG.to_string(),
        };
        fs::write(&vio_path, &vio_config)?;
        // Basalt defaults num-threads to 1 if omitted, starving 4-camera pyramid + optical flow + VIO.
        let threads: u32 = std::env::var("PIMAX_BASALT_THREADS")
            .ok()
            .and_then(|s| s.parse().ok())
            .unwrap_or(4)
            .min(16);
        fs::write(
            &unified_path,
            format!("cam-calib = {calib_path:?}\nconfig-path = {vio_path:?}\nnum-threads = {threads}\n"),
        )?;

        // PIMAX_BASALT_SAVE=<dir>: keep a copy of the generated Basalt config (for replaying EuRoC recordings).
        if let Some(save) = std::env::var_os("PIMAX_BASALT_SAVE") {
            let save = PathBuf::from(save);
            let _ = fs::create_dir_all(&save);
            let _ = fs::copy(&calib_path, save.join("calibration.json"));
            let _ = fs::copy(&vio_path, save.join("vio_config.json"));
            let _ = fs::write(
                save.join("basalt.toml"),
                format!(
                    "cam-calib = {:?}\nconfig-path = {:?}\nnum-threads = {threads}\n",
                    save.join("calibration.json"),
                    save.join("vio_config.json"),
                ),
            );
        }
        files.unified = CString::new(unified_path.into_os_string().into_encoded_bytes()).map_err(io::Error::other)?;
        Ok(files)
    }

    pub fn unified(&self) -> &CString {
        &self.unified
    }
}

impl Drop for ConfigFiles {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.dir);
    }
}

fn calibration_json(calib: &t_slam_calibration) -> Result<Value, String> {
    let cams = &calib.cams[..calib.cam_count as usize];
    let mut t_imu_cam = Vec::new();
    let mut intrinsics = Vec::new();
    let mut resolution = Vec::new();
    for cam in cams {
        let pose = pose_from_isometry(cam.T_imu_cam);
        let (p, q) = (pose.position, pose.orientation);
        t_imu_cam.push(json!({"px": p.x, "py": p.y, "pz": p.z, "qx": q.x, "qy": q.y, "qz": q.z, "qw": q.w}));

        let base = &cam.base;
        if base.distortion_model != t_camera_distortion_model::T_DISTORTION_FISHEYE_KB4 {
            return Err(format!("unsupported distortion model {:?}", base.distortion_model));
        }
        let kb4 = unsafe { base.__bindgen_anon_1.kb4 };
        let k = &base.intrinsics;
        intrinsics.push(json!({"camera_type": "kb4", "intrinsics": {
            "fx": k[0][0], "fy": k[1][1], "cx": k[0][2], "cy": k[1][2],
            "k1": kb4.k1, "k2": kb4.k2, "k3": kb4.k3, "k4": kb4.k4,
        }}));
        resolution.push(json!([base.image_size_pixels.w, base.image_size_pixels.h]));
    }

    let accel = &calib.imu.base.accel;
    let gyro = &calib.imu.base.gyro;
    let (ao, at) = (accel.offset, accel.transform);
    let (go, gt) = (gyro.offset, gyro.transform);
    Ok(json!({"value0": {
        "T_imu_cam": t_imu_cam,
        "intrinsics": intrinsics,
        "resolution": resolution,
        "calib_accel_bias": [ao[0], ao[1], ao[2],
            at[0][0] - 1.0, at[1][0], at[2][0], at[1][1] - 1.0, at[2][1], at[2][2] - 1.0],
        "calib_gyro_bias": [go[0], go[1], go[2],
            gt[0][0] - 1.0, gt[1][0], gt[2][0], gt[0][1], gt[1][1] - 1.0, gt[2][1], gt[0][2], gt[1][2], gt[2][2] - 1.0],
        "imu_update_rate": calib.imu.frequency,
        "accel_noise_std": accel.noise_std,
        "gyro_noise_std": gyro.noise_std,
        "accel_bias_std": accel.bias_std,
        "gyro_bias_std": gyro.bias_std,
        // The driver already moves the frames onto the IMU's timeline, and Basalt's VIO ignores it.
        "cam_time_offset_ns": 0,
        "vignette": [],
    }}))
}
