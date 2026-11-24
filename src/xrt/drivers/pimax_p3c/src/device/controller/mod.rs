mod inputs;

use crate::device::constellation::Hand;
use crate::device::tracking::{ControllerHapticFrame, Tracking};
use crate::util::set_str;

use std::sync::Arc;
use monado_sys::{u_device_populate_function_pointers, xrt_device, xrt_device_name, xrt_device_type, xrt_input_name, xrt_output, xrt_output_name, xrt_output_value, xrt_output_value_type, xrt_result, xrt_result_t, xrt_space_relation, xrt_tracking_origin};

#[repr(C)]
pub struct PimaxController {
    base: xrt_device, // must be first
    inputs: Box<inputs::Inputs>,
    outputs: Box<[xrt_output; 1]>,
    hand: Hand,
    tracking: Arc<Tracking>,
}

impl PimaxController {
    pub fn create(tracking_origin: *mut xrt_tracking_origin, hand: Hand, tracking: Arc<Tracking>, serial: &str) -> *mut xrt_device {
        let mut me = Box::new(PimaxController {
            base: unsafe { std::mem::zeroed() },
            inputs: Box::new(unsafe { std::mem::zeroed() }),
            outputs: Box::new(unsafe { std::mem::zeroed() }),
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
            name: xrt_output_name::XRT_OUTPUT_NAME_PIMAX_HAPTIC,
        }]);
        me.base.outputs = me.outputs.as_mut_ptr();
        me.base.output_count = 1;

        me.base.tracking_origin = tracking_origin;

        me.base.name = xrt_device_name::XRT_DEVICE_PIMAX_CONTROLLER;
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
    if output != xrt_output_name::XRT_OUTPUT_NAME_PIMAX_HAPTIC {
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
    // The device declares XRT_INPUT_PIMAX_*_POSE (a792ef0a9); the Touch names stay accepted for older clients.
    if !matches!(
        name,
        xrt_input_name::XRT_INPUT_PIMAX_GRIP_POSE
            | xrt_input_name::XRT_INPUT_PIMAX_AIM_POSE
            | xrt_input_name::XRT_INPUT_TOUCH_GRIP_POSE
            | xrt_input_name::XRT_INPUT_TOUCH_AIM_POSE
    ) {
        return xrt_result::XRT_ERROR_INPUT_UNSUPPORTED;
    }
    let me = unsafe { &*(xdev as *const PimaxController) };
    let diag = &crate::device::session::status::CONTROLLER_DIAG[me.hand as usize];
    diag.pose_queries.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    // Nothing valid until the tracker has seen the controller; apps show it hidden.
    let relation = me
        .tracking
        .constellation
        .get()
        .and_then(|c| c.get_pose(me.hand, at_ns))
        .unwrap_or_default();
    let mut relation = relation;
    if relation.relation_flags.0 != 0 {
        diag.pose_valid.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        // Rotate the LED-model frame so -Z points where the controller points (thumb up). Angular velocity is in
        // world space and the origin stays, so only the orientation changes.
        let o = &mut relation.pose.orientation;
        let r = mul([o.x, o.y, o.z, o.w], aim_offset(me.hand));
        (o.x, o.y, o.z, o.w) = (r[0], r[1], r[2], r[3]);
    }
    unsafe { *out = relation };
    xrt_result::XRT_SUCCESS
}

unsafe extern "C" fn destroy(xdev: *mut xrt_device) {
    // The tracker itself is torn down with the HMD, which owns the threads feeding it.
    drop(unsafe { Box::from_raw(xdev as *mut PimaxController) });
}

/// Controller frame -> aim frame (x, y, z, w): `PIMAX_AIM_OFFSET_L` / `PIMAX_AIM_OFFSET_R` = "x,y,z,w". Default
/// -48.4 deg about device X for both hands, measured on 2026-11-24: controllers resting on their rings (the LED ring
/// plane is 53 deg from device +Y in the model) and a hand-held capture on 2026-11-23 agree, and in WayVR the beam
/// follows the controller. A rotation about X is its own mirror image about device X, so both hands share it.
const DEFAULT_AIM_OFFSET: [f32; 4] = [-0.410_032, 0.0, 0.0, 0.912_071];

fn aim_offset(hand: Hand) -> [f32; 4] {
    static OFFSETS: std::sync::OnceLock<[[f32; 4]; 2]> = std::sync::OnceLock::new();
    OFFSETS.get_or_init(|| {
        let read = |var: &str, default: [f32; 4]| -> [f32; 4] {
            let Ok(raw) = std::env::var(var) else { return default };
            let v: Vec<f32> = raw.split(',').filter_map(|c| c.trim().parse().ok()).collect();
            let n = v.iter().map(|c| c * c).sum::<f32>().sqrt();
            if v.len() == 4 && n > 1e-6 {
                [v[0] / n, v[1] / n, v[2] / n, v[3] / n]
            } else {
                warn!("{var}={raw}: want x,y,z,w; using the default");
                default
            }
        };
        let o = [
            read("PIMAX_AIM_OFFSET_L", DEFAULT_AIM_OFFSET),
            read("PIMAX_AIM_OFFSET_R", DEFAULT_AIM_OFFSET),
        ];
        info!("controller aim offsets L {:?} R {:?}", o[0], o[1]);
        o
    })[hand as usize]
}

fn mul(a: [f32; 4], b: [f32; 4]) -> [f32; 4] {
    let [ax, ay, az, aw] = a;
    let [bx, by, bz, bw] = b;
    [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]
}
