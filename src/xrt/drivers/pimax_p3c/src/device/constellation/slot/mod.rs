mod pose;

use crate::device::constellation::led_model::LedModel;
use crate::device::math::{pose_transform_point, quat_rotate_vec3};
use crate::util::{create_xrt_imu_sample, now_ns};
use crate::xrt::*;

use super::Hand;
use pose::slot_get_tracked_pose;

use std::ptr;
use std::sync::atomic::{AtomicI64, AtomicPtr, AtomicU64, Ordering};

#[repr(C)]
pub struct Slot {
    base: t_constellation_tracker_device,
    source: t_constellation_tracker_tracking_source,
    tracker: *mut t_constellation_tracker,
    imu_sink: AtomicPtr<xrt_imu_sink>,
    t_imu_device: xrt_pose,
    last_observed_ns: AtomicI64,
    samples: AtomicU64,
    log: bool,
    id: t_constellation_device_id_t,
    hand: Hand,
}

impl Slot {
    fn new(hand: Hand, tracker: *mut t_constellation_tracker, t_imu_device: xrt_pose, log: bool) -> Box<Self> {
        Box::new(Slot {
            base: t_constellation_tracker_device { push_constellation_tracker_sample: Some(slot_push_sample) },
            source: t_constellation_tracker_tracking_source {
                get_tracked_pose: Some(slot_get_tracked_pose),
                ..Default::default()
            },
            tracker,
            imu_sink: AtomicPtr::new(ptr::null_mut()),
            t_imu_device,
            last_observed_ns: AtomicI64::new(i64::MIN / 2),
            samples: AtomicU64::new(0),
            log,
            id: XRT_CONSTELLATION_INVALID_DEVICE_ID as t_constellation_device_id_t,
            hand,
        })
    }

    pub fn add_to_tracker(
        tracker: *mut t_constellation_tracker,
        hand: Hand,
        mut model: LedModel,
        log: bool,
    ) -> Option<Box<Self>> {
        model_to_imu_frame(&mut model);
        let mut slot = Self::new(hand, tracker, model.imu_to_device, log);
        let mut params = t_constellation_tracker_device_params {
            led_model: model.as_tracker_model(),
            tracking_source: &mut slot.source,
            has_imu_calibration: false,
            imu_calibration: unsafe { std::mem::zeroed() },
            imu_sink: ptr::null_mut(),
        };
        let ret = unsafe { t_constellation_tracker_add_device(tracker, &mut params, &mut slot.base, &mut slot.id) };
        if ret != 0 {
            eprintln!("[pimax] t_constellation_tracker_add_device({hand:?}) failed ({ret})");
            return None;
        }
        slot.imu_sink.store(params.imu_sink, Ordering::Release);
        if log {
            eprintln!("[pimax] {hand:?} controller added to the constellation tracker as device {}", slot.id);
        }
        Some(slot)
    }

    /// In the IMU's own frame, not the LED frame.
    pub fn push_imu(&self, timestamp_ns: i64, accel_m_s2: [f32; 3], gyro_rad_s: [f32; 3]) {
        let accel = xrt_vec3 { x: accel_m_s2[0], y: accel_m_s2[1], z: accel_m_s2[2] };
        let gyro = xrt_vec3 { x: gyro_rad_s[0], y: gyro_rad_s[1], z: gyro_rad_s[2] };

        let sink = self.imu_sink.load(Ordering::Acquire);
        if !sink.is_null() {
            let mut sample = create_xrt_imu_sample(timestamp_ns, accel, gyro);
            unsafe { xrt_sink_push_imu(sink, &mut sample) };
        }
    }

    fn push_sample(&self, sample: &t_constellation_tracker_sample) {
        if !sample.has_world_pose {
            return;
        }
        self.last_observed_ns.store(now_ns(), Ordering::Relaxed);
        if self.samples.fetch_add(1, Ordering::Relaxed) == 0 {
            eprintln!(
                "[pimax] first constellation fix for {:?} (device {}): {} of {} LEDs, {:.2} px error",
                self.hand,
                self.id,
                sample.metrics.matched_blob_count,
                sample.metrics.visible_led_count,
                sample.metrics.reprojection_error
            );
        }
    }
}

/// The tracker's fusion assumes the IMU sits at the model's origin, so its poses come back
/// for the IMU frame, not the LED frame.
fn model_to_imu_frame(model: &mut LedModel) {
    for led in &mut model.leds {
        led.position = pose_transform_point(&model.imu_to_device, &led.position);
        led.normal = quat_rotate_vec3(&model.imu_to_device.orientation, &led.normal);
    }
}

unsafe extern "C" fn slot_push_sample(
    device: *mut t_constellation_tracker_device,
    sample: *mut t_constellation_tracker_sample,
) {
    let me = unsafe { &*(device as *const Slot) };
    me.push_sample(unsafe { &*sample });
}
