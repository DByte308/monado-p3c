mod pose;

use crate::device::constellation::led_model::LedModel;
use crate::util::create_xrt_imu_sample;

use super::Hand;

use std::ptr;
use std::sync::atomic::{AtomicPtr, Ordering};
use monado_sys::{t_constellation_device_id_t, t_constellation_tracker, t_constellation_tracker_device, xrt_imu_noise_calibration, xrt_imu_sensor_calibration, xrt_imu_sink, xrt_pose, XRT_CONSTELLATION_INVALID_DEVICE_ID, t_constellation_tracker_device_params, t_constellation_tracker_add_device, xrt_sink_push_imu, t_constellation_tracker_sample};
use monado_sys::math::{pose_transform_point, quat_rotate_vec3};

#[repr(C)]
pub struct Slot {
    base: t_constellation_tracker_device,
    tracker: *mut t_constellation_tracker,
    imu_sink: AtomicPtr<xrt_imu_sink>,
    t_imu_device: xrt_pose,
    id: t_constellation_device_id_t,
    hand: Hand,
}

impl Slot {
    fn new(hand: Hand, tracker: *mut t_constellation_tracker, t_imu_device: xrt_pose) -> Box<Self> {
        Box::new(Slot {
            base: t_constellation_tracker_device {
                push_constellation_tracker_sample: Some(slot_push_sample),
            },
            tracker,
            imu_sink: AtomicPtr::new(ptr::null_mut()),
            t_imu_device,
            id: XRT_CONSTELLATION_INVALID_DEVICE_ID as t_constellation_device_id_t,
            hand,
        })
    }

    pub fn add_to_tracker(
        tracker: *mut t_constellation_tracker,
        hand: Hand,
        mut model: LedModel,
    ) -> Option<Box<Self>> {
        model_to_imu_frame(&mut model);
        let mut slot = Self::new(hand, tracker, model.device_to_imu);
        let mut params = t_constellation_tracker_device_params {
            led_model: model.as_tracker_model(),
            imu_sink: ptr::null_mut(),
            // The LED model is moved into the IMU's frame above, using the controller's calibration.
            imu_extrinsics_known: true,
            // Pimax P3C controller IMU: ±4000 deg/s gyro, ±32 g accel at 500 Hz.
            imu_calibration: xrt_imu_noise_calibration {
                gyro: xrt_imu_sensor_calibration {
                    noise_density: 3.1622777e-4,
                    scale_factor_noise_density: 9.1287093e-5,
                    cross_axis_noise_density: 9.1287093e-5,
                    // 0.97 * 4000 deg/s in rad/s
                    axis_saturation: 67.719,
                    saturated_noise_density: 0.25,
                    bias_random_walk: 1e-4,
                    bias_initial_sigma: 2e-4,
                },
                accel: xrt_imu_sensor_calibration {
                    noise_density: 1.5811388e-3,
                    scale_factor_noise_density: 9.1287093e-5,
                    cross_axis_noise_density: 9.1287093e-5,
                    // 0.97 * 32 g in m/s^2
                    axis_saturation: 304.40,
                    saturated_noise_density: 2.5,
                    bias_random_walk: 1e-3,
                    bias_initial_sigma: 1.5e-3,
                },
                accel_scale_random_walk: 1e-5,
                accel_scale_initial_sigma: 0.05,
            },
        };
        let ret = unsafe {
            t_constellation_tracker_add_device(tracker, &mut params, &mut slot.base, &mut slot.id)
        };
        if ret != 0 {
            error!("t_constellation_tracker_add_device({hand:?}) failed ({ret})");
            return None;
        }
        slot.imu_sink.store(params.imu_sink, Ordering::Release);
        info!(
            "{hand:?} controller added to the constellation tracker as device {}",
            slot.id
        );
        Some(slot)
    }

    pub fn push_imu(&self, timestamp_ns: i64, accel_m_s2: [f64; 3], gyro_rad_s: [f64; 3]) {
        let sink = self.imu_sink.load(Ordering::Acquire);
        if !sink.is_null() {
            let mut sample =
                create_xrt_imu_sample(timestamp_ns, accel_m_s2.into(), gyro_rad_s.into());
            unsafe { xrt_sink_push_imu(sink, &mut sample) };
        }
    }
}

fn model_to_imu_frame(model: &mut LedModel) {
    for led in &mut model.leds {
        led.position = pose_transform_point(&model.device_to_imu, &led.position);
        led.normal = quat_rotate_vec3(&model.device_to_imu.orientation, &led.normal);
    }
}

unsafe extern "C" fn slot_push_sample(
    _device: *mut t_constellation_tracker_device,
    _sample: *mut t_constellation_tracker_sample,
) {
}
