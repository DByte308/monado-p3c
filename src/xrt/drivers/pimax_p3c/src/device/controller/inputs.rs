use crate::device::constellation::Hand;
use pimax_protocol::status::controller::ControllerStatus;
use monado_sys::{xrt_input, xrt_input_name, xrt_vec2};

pub const LOWER_CLICK: usize = 0;
pub const LOWER_TOUCH: usize = 1;
pub const UPPER_CLICK: usize = 2;
pub const UPPER_TOUCH: usize = 3;
pub const MENU_CLICK: usize = 4;
pub const SYSTEM_CLICK: usize = 5;
pub const SQUEEZE_VALUE: usize = 6;
pub const TRIGGER_TOUCH: usize = 7;
pub const TRIGGER_VALUE: usize = 8;
pub const THUMBSTICK_CLICK: usize = 9;
pub const THUMBSTICK_TOUCH: usize = 10;
pub const THUMBSTICK: usize = 11;
pub const GRIP_POSE: usize = 12;
pub const AIM_POSE: usize = 13;
pub const COUNT: usize = 14;

const DEADZONE_ENV: &str = "PIMAX_STICK_DEADZONE";

/// Percent, 0..=50; live option (see `crate::live`).
fn deadzone() -> f32 {
    static DEADZONE: std::sync::Mutex<Option<(u64, f32)>> = std::sync::Mutex::new(None);
    let generation = crate::live::generation();
    let mut cache = DEADZONE.lock().unwrap();
    if let Some((g, d)) = *cache {
        if g == generation {
            return d;
        }
    }
    let pct = crate::live::get_num(DEADZONE_ENV, 0);
    if !(0..=50).contains(&pct) {
        warn!("{DEADZONE_ENV}={pct}: need 0..50 percent; clamping");
    }
    let d = pct.clamp(0, 50) as f32 / 100.0;
    *cache = Some((generation, d));
    d
}

/// Radial deadzone: zero inside `deadzone` (fraction of full deflection), rescaled so the magnitude runs 0..1
/// from the deadzone edge to full deflection; direction is preserved.
pub fn apply_deadzone(stick: [f32; 2], deadzone: f32) -> [f32; 2] {
    let magnitude = stick[0].hypot(stick[1]);
    if deadzone <= 0.0 || magnitude <= 0.0 {
        return stick;
    }
    if magnitude <= deadzone {
        return [0.0, 0.0];
    }
    let scaled = ((magnitude - deadzone) / (1.0 - deadzone)).min(1.0);
    let k = scaled / magnitude;
    [stick[0] * k, stick[1] * k]
}

pub type Inputs = [xrt_input; COUNT];

pub fn names(hand: Hand) -> [xrt_input_name; COUNT] {
    let (lower_click, lower_touch, upper_click, upper_touch) = match hand {
        Hand::Left => (
            xrt_input_name::XRT_INPUT_PIMAX_X_CLICK,
            xrt_input_name::XRT_INPUT_PIMAX_X_TOUCH,
            xrt_input_name::XRT_INPUT_PIMAX_Y_CLICK,
            xrt_input_name::XRT_INPUT_PIMAX_Y_TOUCH,
        ),
        Hand::Right => (
            xrt_input_name::XRT_INPUT_PIMAX_A_CLICK,
            xrt_input_name::XRT_INPUT_PIMAX_A_TOUCH,
            xrt_input_name::XRT_INPUT_PIMAX_B_CLICK,
            xrt_input_name::XRT_INPUT_PIMAX_B_TOUCH,
        ),
    };
    let mut names = [xrt_input_name::XRT_INPUT_GENERIC_HEAD_POSE; COUNT];
    names[LOWER_CLICK] = lower_click;
    names[LOWER_TOUCH] = lower_touch;
    names[UPPER_CLICK] = upper_click;
    names[UPPER_TOUCH] = upper_touch;
    names[MENU_CLICK] = xrt_input_name::XRT_INPUT_PIMAX_MENU_CLICK;
    names[SYSTEM_CLICK] = xrt_input_name::XRT_INPUT_PIMAX_SYSTEM_CLICK;
    names[SQUEEZE_VALUE] = xrt_input_name::XRT_INPUT_PIMAX_SQUEEZE_VALUE;
    names[TRIGGER_TOUCH] = xrt_input_name::XRT_INPUT_PIMAX_TRIGGER_TOUCH;
    names[TRIGGER_VALUE] = xrt_input_name::XRT_INPUT_PIMAX_TRIGGER_VALUE;
    names[THUMBSTICK_CLICK] = xrt_input_name::XRT_INPUT_PIMAX_THUMBSTICK_CLICK;
    names[THUMBSTICK_TOUCH] = xrt_input_name::XRT_INPUT_PIMAX_THUMBSTICK_TOUCH;
    names[THUMBSTICK] = xrt_input_name::XRT_INPUT_PIMAX_THUMBSTICK;
    names[GRIP_POSE] = xrt_input_name::XRT_INPUT_PIMAX_GRIP_POSE;
    names[AIM_POSE] = xrt_input_name::XRT_INPUT_PIMAX_AIM_POSE;
    names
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
    set_bool(MENU_CLICK, status.buttons.get_menu());
    set_bool(SYSTEM_CLICK, status.pimax_button);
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
    let [x, y] = apply_deadzone(status.thumbstick, deadzone());
    inputs[THUMBSTICK].value.vec2 = xrt_vec2 { x, y };
}

#[cfg(test)]
mod tests {
    use super::apply_deadzone;

    fn close(a: [f32; 2], b: [f32; 2]) -> bool {
        (a[0] - b[0]).abs() < 1e-5 && (a[1] - b[1]).abs() < 1e-5
    }

    #[test]
    fn zero_deadzone_is_identity() {
        assert_eq!(apply_deadzone([0.3, -0.4], 0.0), [0.3, -0.4]);
    }

    #[test]
    fn inside_is_zero() {
        assert_eq!(apply_deadzone([0.05, 0.05], 0.2), [0.0, 0.0]);
        assert_eq!(apply_deadzone([0.2, 0.0], 0.2), [0.0, 0.0]);
    }

    #[test]
    fn full_deflection_stays_full() {
        assert!(close(apply_deadzone([1.0, 0.0], 0.3), [1.0, 0.0]));
        assert!(close(apply_deadzone([0.0, -1.0], 0.5), [0.0, -1.0]));
    }

    #[test]
    fn rescales_radially_keeping_direction() {
        // magnitude 0.6, deadzone 0.2 -> (0.6-0.2)/0.8 = 0.5
        assert!(close(apply_deadzone([0.36, 0.48], 0.2), [0.3, 0.4]));
    }

    #[test]
    fn corners_are_clamped() {
        let [x, y] = apply_deadzone([1.0, 1.0], 0.1);
        assert!((x.hypot(y) - 1.0).abs() < 1e-5);
    }
}
