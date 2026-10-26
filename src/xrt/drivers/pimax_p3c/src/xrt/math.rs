use crate::xrt::{xrt_vec3, xrt_vec3_f64};

impl From<[f32; 3]> for xrt_vec3 {
    fn from(value: [f32; 3]) -> Self {
        Self {
            x: value[0],
            y: value[1],
            z: value[2],
        }
    }
}

impl From<xrt_vec3> for xrt_vec3_f64 {
    fn from(value: xrt_vec3) -> Self {
        Self {
            x: value.x as f64,
            y: value.y as f64,
            z: value.z as f64,
        }
    }
}
