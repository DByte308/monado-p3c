use crate::device::constellation::Hand;
use crate::xrt::*;
use pimax_protocol::status::controller::ControllerStatus;

pub const LOWER_CLICK: usize = 0;
pub const LOWER_TOUCH: usize = 1;
pub const UPPER_CLICK: usize = 2;
pub const UPPER_TOUCH: usize = 3;
pub const MENU_OR_SYSTEM_CLICK: usize = 4;
pub const SQUEEZE_VALUE: usize = 5;
pub const TRIGGER_TOUCH: usize = 6;
pub const TRIGGER_VALUE: usize = 7;
pub const THUMBSTICK_CLICK: usize = 8;
pub const THUMBSTICK_TOUCH: usize = 9;
pub const THUMBSTICK: usize = 10;
pub const GRIP_POSE: usize = 11;
pub const AIM_POSE: usize = 12;
pub const COUNT: usize = 13;

pub type Inputs = [xrt_input; COUNT];

pub fn names(hand: Hand) -> [xrt_input_name; COUNT] {
    let (lower_click, lower_touch, upper_click, upper_touch) = match hand {
        Hand::Left => (
            xrt_input_name::XRT_INPUT_TOUCH_X_CLICK,
            xrt_input_name::XRT_INPUT_TOUCH_X_TOUCH,
            xrt_input_name::XRT_INPUT_TOUCH_Y_CLICK,
            xrt_input_name::XRT_INPUT_TOUCH_Y_TOUCH,
        ),
        Hand::Right => (
            xrt_input_name::XRT_INPUT_TOUCH_A_CLICK,
            xrt_input_name::XRT_INPUT_TOUCH_A_TOUCH,
            xrt_input_name::XRT_INPUT_TOUCH_B_CLICK,
            xrt_input_name::XRT_INPUT_TOUCH_B_TOUCH,
        ),
    };
    let mut names = [xrt_input_name::XRT_INPUT_GENERIC_HEAD_POSE; COUNT];
    names[LOWER_CLICK] = lower_click;
    names[LOWER_TOUCH] = lower_touch;
    names[UPPER_CLICK] = upper_click;
    names[UPPER_TOUCH] = upper_touch;
    names[MENU_OR_SYSTEM_CLICK] = menu_or_system(hand);
    names[SQUEEZE_VALUE] = xrt_input_name::XRT_INPUT_TOUCH_SQUEEZE_VALUE;
    names[TRIGGER_TOUCH] = xrt_input_name::XRT_INPUT_TOUCH_TRIGGER_TOUCH;
    names[TRIGGER_VALUE] = xrt_input_name::XRT_INPUT_TOUCH_TRIGGER_VALUE;
    names[THUMBSTICK_CLICK] = xrt_input_name::XRT_INPUT_TOUCH_THUMBSTICK_CLICK;
    names[THUMBSTICK_TOUCH] = xrt_input_name::XRT_INPUT_TOUCH_THUMBSTICK_TOUCH;
    names[THUMBSTICK] = xrt_input_name::XRT_INPUT_TOUCH_THUMBSTICK;
    names[GRIP_POSE] = xrt_input_name::XRT_INPUT_TOUCH_GRIP_POSE;
    names[AIM_POSE] = xrt_input_name::XRT_INPUT_TOUCH_AIM_POSE;
    names
}

/// The Pimax button is deliberately not an input: like the Oculus button on Touch, it is
/// reserved for the runtime.
pub fn menu_or_system(hand: Hand) -> xrt_input_name {
    match hand {
        Hand::Left => xrt_input_name::XRT_INPUT_TOUCH_MENU_CLICK,
        Hand::Right => xrt_input_name::XRT_INPUT_TOUCH_SYSTEM_CLICK,
    }
}

/// Mirrors how the Rift S driver maps the simple controller onto Touch.
pub fn simple_profile_pairs(hand: Hand) -> [xrt_binding_input_pair; 4] {
    let pair = |from, device| xrt_binding_input_pair { from, device };
    [
        pair(
            xrt_input_name::XRT_INPUT_SIMPLE_SELECT_CLICK,
            xrt_input_name::XRT_INPUT_TOUCH_TRIGGER_VALUE,
        ),
        pair(
            xrt_input_name::XRT_INPUT_SIMPLE_MENU_CLICK,
            menu_or_system(hand),
        ),
        pair(
            xrt_input_name::XRT_INPUT_SIMPLE_GRIP_POSE,
            xrt_input_name::XRT_INPUT_TOUCH_GRIP_POSE,
        ),
        pair(
            xrt_input_name::XRT_INPUT_SIMPLE_AIM_POSE,
            xrt_input_name::XRT_INPUT_TOUCH_AIM_POSE,
        ),
    ]
}

pub fn apply(inputs: &mut Inputs, status: &ControllerStatus, timestamp_ns: i64) {
    let mut set_bool = |index: usize, value: bool| {
        inputs[index].timestamp = timestamp_ns;
        inputs[index].value.boolean = value;
    };
    set_bool(LOWER_CLICK, status.buttons.get_xa());
    set_bool(LOWER_TOUCH, status.touch.get_xa());
    set_bool(UPPER_CLICK, status.buttons.get_by());
    set_bool(UPPER_TOUCH, status.touch.get_by());
    set_bool(MENU_OR_SYSTEM_CLICK, status.buttons.get_menu());
    set_bool(TRIGGER_TOUCH, status.touch.get_trigger());
    set_bool(THUMBSTICK_CLICK, status.buttons.get_stick());
    set_bool(THUMBSTICK_TOUCH, status.touch.get_stick());

    let mut set_f32 = |index: usize, x: f32| {
        inputs[index].timestamp = timestamp_ns;
        inputs[index].value.vec1.x = x;
    };
    set_f32(SQUEEZE_VALUE, status.grip);
    set_f32(TRIGGER_VALUE, status.trigger);

    inputs[THUMBSTICK].timestamp = timestamp_ns;
    inputs[THUMBSTICK].value.vec2 = xrt_vec2 {
        x: status.thumbstick[0],
        y: status.thumbstick[1],
    };
}
