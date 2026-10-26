use crate::xrt::{xrt_binding_output_pair, xrt_output_name};

pub fn simple_binding_output_pairs() -> [xrt_binding_output_pair; 1] {
    [xrt_binding_output_pair {
        from: xrt_output_name::XRT_OUTPUT_NAME_SIMPLE_VIBRATION,
        device: xrt_output_name::XRT_OUTPUT_NAME_TOUCH_HAPTIC,
    }]
}