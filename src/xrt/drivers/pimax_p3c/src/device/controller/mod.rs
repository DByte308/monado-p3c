mod inputs;
mod outputs;

use crate::device::constellation::Hand;
use crate::device::tracking::{ControllerHapticFrame, Tracking};
use crate::util::set_str;
use crate::xrt::*;

use std::sync::Arc;

#[repr(C)]
pub struct PimaxController {
    base: xrt_device, // must be first
    inputs: Box<inputs::Inputs>,
    outputs: Box<[xrt_output; 1]>,
    simple_pairs: Box<[xrt_binding_input_pair; 4]>,
    simple_output_pairs: Box<[xrt_binding_output_pair; 1]>,
    binding_profiles: Box<[xrt_binding_profile; 1]>,
    hand: Hand,
    tracking: Arc<Tracking>,
}

impl PimaxController {
    pub fn create(tracking_origin: *mut xrt_tracking_origin, hand: Hand, tracking: Arc<Tracking>, serial: &str) -> *mut xrt_device {
        let mut me = Box::new(PimaxController {
            base: unsafe { std::mem::zeroed() },
            inputs: Box::new(unsafe { std::mem::zeroed() }),
            outputs: Box::new(unsafe { std::mem::zeroed() }),
            simple_pairs: Box::new(inputs::simple_profile_pairs(hand)),
            simple_output_pairs: Box::new(outputs::simple_binding_output_pairs()),
            binding_profiles: Box::new(unsafe { std::mem::zeroed() }),
            hand,
            tracking,
        });

        for (input, name) in me.inputs.iter_mut().zip(inputs::names(hand)) {
            input.name = name;
            input.active = true;
        }
        me.base.inputs = me.inputs.as_mut_ptr();
        me.base.input_count = inputs::COUNT;

        me.outputs = Box::new([xrt_output {
            name: xrt_output_name::XRT_OUTPUT_NAME_TOUCH_HAPTIC,
        }]);
        me.base.outputs = me.outputs.as_mut_ptr();
        me.base.output_count = 1;

        me.binding_profiles[0] = xrt_binding_profile {
            name: xrt_device_name::XRT_DEVICE_SIMPLE_CONTROLLER,
            inputs: me.simple_pairs.as_mut_ptr(),
            input_count: me.simple_pairs.len(),
            outputs: me.simple_output_pairs.as_mut_ptr(),
            output_count: me.simple_output_pairs.len(),
        };
        me.base.binding_profiles = me.binding_profiles.as_mut_ptr();
        me.base.binding_profile_count = me.binding_profiles.len();

        me.base.tracking_origin = tracking_origin;

        me.base.name = xrt_device_name::XRT_DEVICE_TOUCH_CONTROLLER;
        me.base.device_type = match hand {
            Hand::Left => xrt_device_type::XRT_DEVICE_TYPE_LEFT_HAND_CONTROLLER,
            Hand::Right => xrt_device_type::XRT_DEVICE_TYPE_RIGHT_HAND_CONTROLLER,
        };
        let side = match hand {
            Hand::Left => "Left",
            Hand::Right => "Right",
        };
        set_str(
            &mut me.base.str_,
            &format!("Pimax Crystal Super {side} Controller"),
        );
        set_str(&mut me.base.serial, &format!("{serial}-{side}"));
        me.base.supported.orientation_tracking = true;
        me.base.supported.position_tracking = true;

        unsafe {
            u_device_populate_function_pointers(
                &mut me.base,
                Some(get_tracked_pose),
                Some(destroy),
            );
        }
        me.base.update_inputs = Some(update_inputs);
        me.base.set_output = Some(set_output);

        Box::into_raw(me) as *mut xrt_device
    }
}

unsafe extern "C" fn update_inputs(xdev: *mut xrt_device) -> xrt_result_t {
    let me = unsafe { &mut *(xdev as *mut PimaxController) };
    let latest = *me.tracking.controller_status[me.hand as usize]
        .lock()
        .unwrap();
    if let Some(latest) = latest {
        inputs::apply(&mut me.inputs, &latest.status, latest.timestamp_ns);
    }
    xrt_result::XRT_SUCCESS
}

unsafe extern "C" fn set_output(
    xdev: *mut xrt_device,
    output: xrt_output_name,
    value: *const xrt_output_value,
) -> xrt_result_t {
    if output != xrt_output_name::XRT_OUTPUT_NAME_TOUCH_HAPTIC {
        return xrt_result::XRT_ERROR_OUTPUT_UNSUPPORTED;
    }
    // IPC messages are packed, so the value may not be aligned.
    let value = unsafe { value.read_unaligned() };
    if value.type_ != xrt_output_value_type::XRT_OUTPUT_VALUE_TYPE_VIBRATION {
        return xrt_result::XRT_ERROR_OUTPUT_REQUEST_FAILURE;
    }
    let vibration = unsafe { value.__bindgen_anon_1.vibration };

    let me = unsafe { &*(xdev as *const PimaxController) };
    let controller_frame = ControllerHapticFrame {
        hand: me.hand,
        amplitude: vibration.amplitude,
        duration_ms: (vibration.duration_ns / 1_000_000) as u16,
    };
    me.tracking.queue_haptic_frame(controller_frame);
    xrt_result::XRT_SUCCESS
}

unsafe extern "C" fn get_tracked_pose(
    xdev: *mut xrt_device,
    name: xrt_input_name,
    at_ns: i64,
    out: *mut xrt_space_relation,
) -> xrt_result_t {
    if name != xrt_input_name::XRT_INPUT_TOUCH_GRIP_POSE
        && name != xrt_input_name::XRT_INPUT_TOUCH_AIM_POSE
    {
        return xrt_result::XRT_ERROR_INPUT_UNSUPPORTED;
    }
    let me = unsafe { &*(xdev as *const PimaxController) };
    // Nothing valid until the tracker has seen the controller; apps show it hidden.
    let relation = me
        .tracking
        .constellation
        .get()
        .and_then(|c| c.get_pose(me.hand, at_ns))
        .unwrap_or_default();
    unsafe { *out = relation };
    xrt_result::XRT_SUCCESS
}

unsafe extern "C" fn destroy(xdev: *mut xrt_device) {
    // The tracker itself is torn down with the HMD, which owns the threads feeding it.
    drop(unsafe { Box::from_raw(xdev as *mut PimaxController) });
}
