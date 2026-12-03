use monado_sys::{debug_get_bool_option, debug_get_num_option, debug_get_option, os_monotonic_get_ns, xrt_imu_sample, xrt_vec3_f64};
use std::ffi::{CStr, CString};
use std::os::raw::c_char;
use std::ptr;

pub fn option_bool(name: &str, default: bool) -> bool {
    let name = CString::new(name).unwrap();
    unsafe { debug_get_bool_option(name.as_ptr(), default) }
}

pub fn option_num(name: &str, default: i64) -> i64 {
    let name = CString::new(name).unwrap();
    unsafe { debug_get_num_option(name.as_ptr(), default as _) as i64 }
}

pub fn option_str(name: &str) -> Option<String> {
    let name = CString::new(name).unwrap();
    let mut chars = [0 as c_char; 1024];
    let value = unsafe { debug_get_option(chars.as_mut_ptr(), chars.len(), name.as_ptr(), ptr::null()) };
    (!value.is_null()).then(|| unsafe { CStr::from_ptr(value) }.to_string_lossy().into_owned())
}

/// Longer strings are silently truncated.
pub fn set_str(dst: &mut [c_char], s: &str) {
    for (d, b) in dst.iter_mut().zip(s.bytes().chain(std::iter::once(0))) {
        *d = b as c_char;
    }
}

pub fn create_xrt_imu_sample(
    timestamp_ns: i64,
    accel_m_s2: xrt_vec3_f64,
    gyro_rad_secs: xrt_vec3_f64,
) -> xrt_imu_sample {
    xrt_imu_sample {
        timestamp_ns,
        accel_m_s2: accel_m_s2,
        gyro_rad_secs: gyro_rad_secs,
    }
}

pub fn env_flag_enabled(primary: &str, fallback: &str, default: bool) -> bool {
    let is_falsy = |v: &str| {
        matches!(
            v.trim().to_ascii_lowercase().as_str(),
            "0" | "false" | "off" | "no" | "n" | "f"
        )
    };
    match std::env::var(primary) {
        Ok(v) if !v.trim().is_empty() => !is_falsy(&v),
        _ => match std::env::var(fallback) {
            Ok(v) if !v.trim().is_empty() => !is_falsy(&v),
            _ => default,
        },
    }
}

pub fn runtime_dir() -> std::path::PathBuf {
    std::env::var_os("XDG_RUNTIME_DIR")
        .filter(|v| !v.is_empty())
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|| std::path::PathBuf::from("/tmp"))
}

pub fn now_ns() -> i64 {
    unsafe { os_monotonic_get_ns() }
}
