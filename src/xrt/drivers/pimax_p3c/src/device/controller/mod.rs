mod inputs;

use crate::device::anchor::Anchor;
use crate::device::constellation::Hand;
use crate::device::tracking::{ControllerHapticFrame, Tracking};
use crate::util::set_str;

use std::sync::Arc;
use monado_sys::{u_device_populate_function_pointers, xrt_device, xrt_device_name, xrt_device_type, xrt_input_name, xrt_output, xrt_output_name, xrt_output_value, xrt_output_value_type, xrt_pose, xrt_result, xrt_result_t, xrt_space_relation, xrt_space_relation_flags, xrt_tracking_origin};

#[repr(C)]
pub struct PimaxController {
    base: xrt_device, // must be first
    inputs: Box<inputs::Inputs>,
    outputs: Box<[xrt_output; 1]>,
    hand: Hand,
    tracking: Arc<Tracking>,
    anchor: Option<Arc<Anchor>>,
    /// Output-side guard against a wrong solve teleporting the controller. Per input: the grip and aim poses carry
    /// different offsets, so a single shared state would read the ~82 deg between them as a jump every frame.
    output: std::sync::Mutex<[OutputGuard; 2]>,
}

impl PimaxController {
    pub fn create(
        tracking_origin: *mut xrt_tracking_origin,
        hand: Hand,
        tracking: Arc<Tracking>,
        serial: &str,
        anchor: Option<Arc<Anchor>>,
    ) -> *mut xrt_device {
        let mut me = Box::new(PimaxController {
            base: unsafe { std::mem::zeroed() },
            inputs: Box::new(unsafe { std::mem::zeroed() }),
            outputs: Box::new(unsafe { std::mem::zeroed() }),
            hand,
            tracking,
            anchor,
            output: std::sync::Mutex::new([OutputGuard::default(), OutputGuard::default()]),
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
        me.base.supported.battery_status = true;

        unsafe {
            u_device_populate_function_pointers(
                &mut me.base,
                Some(get_tracked_pose),
                Some(destroy),
            );
        }
        me.base.update_inputs = Some(update_inputs);
        me.base.set_output = Some(set_output);
        me.base.get_battery_status = Some(get_battery_status);

        Box::into_raw(me) as *mut xrt_device
    }
}

unsafe extern "C" fn get_battery_status(
    xdev: *mut xrt_device,
    out_present: *mut bool,
    out_charging: *mut bool,
    out_charge: *mut f32,
) -> xrt_result_t {
    const CONTROLLER_TIMEOUT_NS: i64 = 2_000_000_000;
    let me = unsafe { &*(xdev as *const PimaxController) };
    let pct = me
        .tracking
        .controller_battery(me.hand, crate::util::now_ns(), CONTROLLER_TIMEOUT_NS);
    unsafe {
        if let Some(pct) = pct {
            if !out_present.is_null() {
                *out_present = true;
            }
            if !out_charging.is_null() {
                *out_charging = false;
            }
            if !out_charge.is_null() {
                *out_charge = pct as f32 / 100.0;
            }
        } else {
            if !out_present.is_null() {
                *out_present = false;
            }
            if !out_charging.is_null() {
                *out_charging = false;
            }
            if !out_charge.is_null() {
                *out_charge = 0.0;
            }
        }
    }
    xrt_result::XRT_SUCCESS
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
    if crate::device::session::status::input_log() {
        info!(
            "{} controller haptic: amplitude {:.3} duration {} ms ({} ns)",
            if me.hand == Hand::Left { "left" } else { "right" },
            vibration.amplitude,
            controller_frame.duration_ms,
            vibration.duration_ns
        );
    }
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
    let mut relation = me
        .tracking
        .constellation
        .get()
        .and_then(|c| c.get_pose(me.hand, at_ns))
        .unwrap_or_default();
    if relation.relation_flags.0 != 0 {
        diag.pose_valid.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let grip = matches!(
            name,
            xrt_input_name::XRT_INPUT_PIMAX_GRIP_POSE | xrt_input_name::XRT_INPUT_TOUCH_GRIP_POSE
        );
        let offsets = pose_offsets(me.hand);
        let q = {
            let o = &relation.pose.orientation;
            [o.x, o.y, o.z, o.w]
        };
        if grip {
            // Grip origin: the LED-model origin moved by a fixed lever in the model frame. Angular velocity is in
            // world space, so the moved origin also gains w x r of linear velocity.
            let r = rotate(q, offsets.grip_lever);
            let p = &mut relation.pose.position;
            (p.x, p.y, p.z) = (p.x + r[0], p.y + r[1], p.z + r[2]);
            let vel = xrt_space_relation_flags::XRT_SPACE_RELATION_LINEAR_VELOCITY_VALID_BIT.0
                | xrt_space_relation_flags::XRT_SPACE_RELATION_ANGULAR_VELOCITY_VALID_BIT.0;
            if relation.relation_flags.0 & vel == vel {
                let w = &relation.angular_velocity;
                let (wx, wy, wz) = (w.x, w.y, w.z);
                let v = &mut relation.linear_velocity;
                v.x += wy * r[2] - wz * r[1];
                v.y += wz * r[0] - wx * r[2];
                v.z += wx * r[1] - wy * r[0];
            }
        }
        // Rotate the LED-model frame into the grip or aim frame (-Z forward, thumb up). Angular velocity is in
        // world space, so only the orientation changes.
        let r = mul(q, if grip { offsets.grip } else { offsets.aim });
        let o = &mut relation.pose.orientation;
        (o.x, o.y, o.z, o.w) = (r[0], r[1], r[2], r[3]);
        if let Some(anchor) = &me.anchor {
            anchor.apply(&mut relation);
        }
        // Last line of defence: a single wrong solve must not teleport the controller across the room. The tracker
        // already refuses most of them; this catches what slips through after a fusion reset.
        {
            let mut guard = me.output.lock().unwrap();
            guard_pose(&mut guard[grip as usize], &mut relation);
        }
    }
    unsafe { *out = relation };
    xrt_result::XRT_SUCCESS
}

/// Timing and filtering state for one of the two pose inputs.
#[derive(Default)]
struct OutputGuard {
    /// The pose actually handed to the app last time, and when.
    last: Option<(i64, xrt_space_relation)>,
    /// A jump candidate that is being held back, and how many frames it has persisted.
    pending: Option<xrt_pose>,
    hits: u32,
    /// Consecutive frames whose step was too fast to believe, agreeing with each other or not.
    far: u32,
    /// The far pose a confirmed jump is heading for, so the following frames are rate limited instead of each being
    /// held again (which would step 20 cm every third frame instead of gliding there).
    confirmed: Option<xrt_pose>,
}

fn option_f32(name: &str, default: f32) -> f32 {
    crate::util::option_str(name)
        .and_then(|s| s.trim().parse().ok())
        .unwrap_or(default)
}

/// Fastest a hand can move the controller, m/s. A step faster than this is clamped instead of reported as is.
fn max_speed() -> f32 {
    static V: std::sync::OnceLock<f32> = std::sync::OnceLock::new();
    *V.get_or_init(|| option_f32("PIMAX_CTRL_MAX_SPEED", 10.0))
}

/// A step faster than this is treated as a bad solve: the previous pose is held for up to two more frames, and the
/// jump is only reported if it keeps agreeing with itself. 0 disables the guard.
fn jump_speed() -> f32 {
    static V: std::sync::OnceLock<f32> = std::sync::OnceLock::new();
    *V.get_or_init(|| option_f32("PIMAX_CTRL_JUMP_SPEED", 15.0))
}

fn dist3(a: &xrt_pose, b: &xrt_pose) -> f32 {
    let d = [
        a.position.x - b.position.x,
        a.position.y - b.position.y,
        a.position.z - b.position.z,
    ];
    (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
}

/// Keeps a wrong solve from moving the reported pose across the room in one frame.
///
/// * A step implying more than `jump_speed` is held back: the previous pose is reported for up to two more frames.
///   If the candidate keeps agreeing with itself it is accepted (a real, if implausible, move); if the next solve
///   comes back near the previous pose it is dropped and never seen by the app.
/// * Every accepted step is clamped to `max_speed`, so even an accepted jump is a small, plausible motion.
///
/// The returned pose keeps whatever validity and tracked flags the tracker gave it; only the transform is adjusted.
fn guard_pose(state: &mut OutputGuard, relation: &mut xrt_space_relation) {
    guard_pose_at(state, relation, crate::util::now_ns());
}

fn guard_pose_at(state: &mut OutputGuard, relation: &mut xrt_space_relation, now: i64) {
    let Some((last_ns, last)) = state.last else {
        state.last = Some((now, *relation));
        return;
    };
    let dt = (now - last_ns) as f32 * 1e-9;
    if dt <= 0.0 || dt > 0.25 {
        state.last = Some((now, *relation));
        state.pending = None;
        state.hits = 0;
        state.far = 0;
        state.confirmed = None;
        return;
    }

    let dist = dist3(&last.pose, &relation.pose);
    let speed = dist / dt;
    let jump = jump_speed();

    let heading_to_confirmed = state
        .confirmed
        .is_some_and(|c| dist3(&c, &relation.pose) <= 0.30);
    if jump > 0.0 && speed > jump && !heading_to_confirmed {
        state.far += 1;
        let same = state.pending.is_some_and(|p| dist3(&p, &relation.pose) <= 0.15);
        if same {
            state.hits += 1;
        } else {
            state.pending = Some(relation.pose);
            state.hits = 1;
        }
        // Three agreeing frames take the jump; six disagreeing ones give up holding (a solve that will not sit still is
        // not made better by freezing the controller forever). Either way the step below is rate limited.
        if !(state.hits >= 3 || state.far >= 6) {
            relation.pose = last.pose;
            relation.linear_velocity = monado_sys::xrt_vec3 { x: 0.0, y: 0.0, z: 0.0 };
            relation.angular_velocity = monado_sys::xrt_vec3 { x: 0.0, y: 0.0, z: 0.0 };
            state.last = Some((now, *relation));
            return;
        }
        // The jump persisted; take it, but as a rate-limited step rather than the full distance.
        state.confirmed = Some(relation.pose);
        state.pending = None;
        state.hits = 0;
        state.far = 0;
    } else {
        state.pending = None;
        state.hits = 0;
        state.far = 0;
        if !heading_to_confirmed {
            state.confirmed = None;
        }
    }

    let cap = max_speed();
    if cap > 0.0 && dist > 0.0 && speed > cap {
        let scale = (cap * dt) / dist;
        relation.pose.position.x = last.pose.position.x + (relation.pose.position.x - last.pose.position.x) * scale;
        relation.pose.position.y = last.pose.position.y + (relation.pose.position.y - last.pose.position.y) * scale;
        relation.pose.position.z = last.pose.position.z + (relation.pose.position.z - last.pose.position.z) * scale;
        // The velocity that matches the step actually reported, not the one the bad solve claimed.
        let vel = monado_sys::xrt_space_relation_flags::XRT_SPACE_RELATION_LINEAR_VELOCITY_VALID_BIT.0;
        if relation.relation_flags.0 & vel != 0 {
            relation.linear_velocity = monado_sys::xrt_vec3 {
                x: (relation.pose.position.x - last.pose.position.x) / dt,
                y: (relation.pose.position.y - last.pose.position.y) / dt,
                z: (relation.pose.position.z - last.pose.position.z) / dt,
            };
        }
    }
    state.last = Some((now, *relation));
}

unsafe extern "C" fn destroy(xdev: *mut xrt_device) {
    // The tracker itself is torn down with the HMD, which owns the threads feeding it.
    drop(unsafe { Box::from_raw(xdev as *mut PimaxController) });
}

/// Default aim offset: -48.4 deg about device X for both hands, measured on 2026-11-24 with the controllers resting on
/// their rings (the LED ring plane is 53 deg from device +Y in the model) and a hand-held capture on 2026-11-23; in
/// WayVR the beam follows the controller. A rotation about X is its own mirror image about device X, so both hands
/// share it.
const DEFAULT_AIM_OFFSET: [f32; 4] = [-0.410_032, 0.0, 0.0, 0.912_071];
/// Default grip offset: +34 deg about device X for both hands. With it the hands sit right in VRChat through
/// xrizer (2026-11-25); with the aim offset they were about 90 deg too far forward.
const DEFAULT_GRIP_OFFSET: [f32; 4] = [0.292_372, 0.0, 0.0, 0.956_305];
/// Default grip origin offset in the LED-model frame, metres: Rx(34 deg) * (0, 0, -36.209 mm).
const DEFAULT_GRIP_LEVER: [f32; 3] = [0.0, 0.020_248, -0.030_019];

struct PoseOffsets {
    grip: [f32; 4],
    aim: [f32; 4],
    grip_lever: [f32; 3],
}

/// Controller (LED-model) frame -> grip and aim frames. Overrides, "x,y,z,w": `PIMAX_GRIP_OFFSET_L/R`,
/// `PIMAX_AIM_OFFSET_L/R`; grip origin "x,y,z" in metres: `PIMAX_GRIP_LEVER_L/R`.
fn pose_offsets(hand: Hand) -> &'static PoseOffsets {
    static OFFSETS: std::sync::OnceLock<[PoseOffsets; 2]> = std::sync::OnceLock::new();
    &OFFSETS.get_or_init(|| {
        let floats = |var: &str| -> Option<Vec<f32>> {
            let raw = std::env::var(var).ok()?;
            let v: Vec<f32> = raw.split(',').map(|c| c.trim().parse().ok()).collect::<Option<_>>()?;
            Some(v)
        };
        let quat = |var: &str, default: [f32; 4]| -> [f32; 4] {
            if std::env::var_os(var).is_none() {
                return default;
            }
            match floats(var) {
                Some(v) if v.len() == 4 => {
                    let n = v.iter().map(|c| c * c).sum::<f32>().sqrt();
                    if n <= 1e-6 {
                        warn!("{var}: zero quaternion; using the default");
                        return default;
                    }
                    [v[0] / n, v[1] / n, v[2] / n, v[3] / n]
                }
                _ => {
                    warn!("{var}: want x,y,z,w; using the default");
                    default
                }
            }
        };
        let vec3 = |var: &str, default: [f32; 3]| -> [f32; 3] {
            if std::env::var_os(var).is_none() {
                return default;
            }
            match floats(var) {
                Some(v) if v.len() == 3 => [v[0], v[1], v[2]],
                _ => {
                    warn!("{var}: want x,y,z in metres; using the default");
                    default
                }
            }
        };
        let o = ["L", "R"].map(|h| PoseOffsets {
            grip: quat(&format!("PIMAX_GRIP_OFFSET_{h}"), DEFAULT_GRIP_OFFSET),
            aim: quat(&format!("PIMAX_AIM_OFFSET_{h}"), DEFAULT_AIM_OFFSET),
            grip_lever: vec3(&format!("PIMAX_GRIP_LEVER_{h}"), DEFAULT_GRIP_LEVER),
        });
        for (h, p) in ["L", "R"].iter().zip(&o) {
            info!("controller {h} offsets: grip {:?} lever {:?} m, aim {:?}", p.grip, p.grip_lever, p.aim);
        }
        o
    })[hand as usize]
}

/// Rotates `v` by the unit quaternion `q` (x, y, z, w).
fn rotate(q: [f32; 4], v: [f32; 3]) -> [f32; 3] {
    let [qx, qy, qz, qw] = q;
    // t = 2 * (q.xyz x v); v' = v + w * t + q.xyz x t
    let t = [2.0 * (qy * v[2] - qz * v[1]), 2.0 * (qz * v[0] - qx * v[2]), 2.0 * (qx * v[1] - qy * v[0])];
    [
        v[0] + qw * t[0] + (qy * t[2] - qz * t[1]),
        v[1] + qw * t[1] + (qz * t[0] - qx * t[2]),
        v[2] + qw * t[2] + (qx * t[1] - qy * t[0]),
    ]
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

