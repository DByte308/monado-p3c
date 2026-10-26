use crate::xrt::{os_monotonic_get_ns, xrt_imu_sample, xrt_vec3};
use std::os::raw::c_char;
use std::str::FromStr;

pub fn env_flag(name: &str, default: bool) -> bool {
    std::env::var(name).map_or(default, |v| v != "0" && !v.eq_ignore_ascii_case("false"))
}

pub fn env_or<T: FromStr>(name: &str, default: T) -> T {
    std::env::var(name)
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(default)
}

/// Longer strings are silently truncated.
pub fn set_str(dst: &mut [c_char], s: &str) {
    for (d, b) in dst.iter_mut().zip(s.bytes().chain(std::iter::once(0))) {
        *d = b as c_char;
    }
}

pub fn create_xrt_imu_sample(
    timestamp_ns: i64,
    accel_m_s2: xrt_vec3,
    gyro_rad_secs: xrt_vec3,
) -> xrt_imu_sample {
    xrt_imu_sample {
        timestamp_ns,
        accel_m_s2: accel_m_s2.into(),
        gyro_rad_secs: gyro_rad_secs.into(),
    }
}

pub fn now_ns() -> i64 {
    unsafe { os_monotonic_get_ns() }
}
