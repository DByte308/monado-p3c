use super::Hand;
use crate::config;
use serde::Deserialize;
use monado_sys::{t_constellation_tracker_led, xrt_pose, XRT_CONSTELLATION_MAX_LEDS_PER_DEVICE, xrt_matrix_4x4, xrt_vec3, t_constellation_led_id_it, t_constellation_tracker_led_model, t_constellation_tracker_led_model_match_parameters};
use monado_sys::math::{pose_from_isometry, pose_invert};

#[derive(Deserialize)]
struct LedModelFile {
    radius_m: f32,
    visibility_angle_deg: f32,
    imu_to_device: [f32; 16],
    leds: Vec<LedFile>,
}

#[derive(Deserialize)]
struct LedFile {
    position: [f32; 3],
    normal: [f32; 3],
}

pub struct LedModel {
    pub leds: Vec<t_constellation_tracker_led>,
    /// Maps LED-model (device) coordinates into the controller IMU's frame.
    pub device_to_imu: xrt_pose,
}

impl LedModel {
    pub fn from_json(json: &str) -> Result<Self, String> {
        let file: LedModelFile = serde_json::from_str(json).map_err(|e| e.to_string())?;
        if file.leds.is_empty() {
            return Err("no LEDs".into());
        }
        if file.leds.len() > XRT_CONSTELLATION_MAX_LEDS_PER_DEVICE as usize {
            return Err(format!(
                "{} LEDs, the tracker supports at most {XRT_CONSTELLATION_MAX_LEDS_PER_DEVICE}",
                file.leds.len()
            ));
        }
        if file.imu_to_device.len() != 16 {
            return Err(format!(
                "imu_to_device has {} values, want 16",
                file.imu_to_device.len()
            ));
        }
        // The file is row-major while `xrt_matrix_4x4` is column-major.
        let column_major = std::array::from_fn(|i| file.imu_to_device[(i % 4) * 4 + i / 4]);
        // `imu_to_device` maps IMU coordinates into the LED-model frame, as its name says. The tracker needs the
        // LEDs in the IMU frame, so its inverse is used. Measured by comparing the gyro against the rotation of
        // optical-only solves while the controllers were waved: used directly, the IMU reached the tracker rotated
        // by about 176 deg.
        let device_to_imu = pose_invert(&pose_from_isometry(xrt_matrix_4x4 { v: column_major }));
        let visibility_angle = file.visibility_angle_deg.to_radians();

        let leds = file
            .leds
            .iter()
            .enumerate()
            .map(|(i, led)| {
                let normal = led.normal;
                let len =
                    (normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]).sqrt();
                let normal = if len > 1e-9 {
                    normal.map(|c| c / len)
                } else {
                    [0.0, 0.0, 1.0]
                };
                t_constellation_tracker_led {
                    position: xrt_vec3 {
                        x: led.position[0],
                        y: led.position[1],
                        z: led.position[2],
                    },
                    normal: xrt_vec3 {
                        x: normal[0],
                        y: normal[1],
                        z: normal[2],
                    },
                    radius_m: file.radius_m,
                    visibility_angle,
                    id: i as t_constellation_led_id_it,
                }
            })
            .collect();
        Ok(Self {
            leds,
            device_to_imu,
        })
    }

    pub fn load(hand: Hand) -> Option<Self> {
        let file = match hand {
            Hand::Left => "controllers/left.json",
            Hand::Right => "controllers/right.json",
        };
        let parsed = config::read(file)
            .map_err(|e| e.to_string())
            .and_then(|json| Self::from_json(&json).map_err(|e| format!("{file}: {e}")));
        match parsed {
            Ok(model) => {
                info!("{file}: {} LEDs", model.leds.len());
                Some(model)
            }
            Err(e) => {
                warn!("{e}; no controller on that side");
                None
            }
        }
    }

    /// The tracker keeps pointers into `self`, which must outlive it.
    pub fn as_tracker_model(&mut self) -> t_constellation_tracker_led_model {
        t_constellation_tracker_led_model {
            leds: self.leds.as_mut_ptr(),
            led_count: self.leds.len() as u32,
            compute_led_visibility: None,
            match_parameters: t_constellation_tracker_led_model_match_parameters {
                min_leds_for_correspondence_search_without_prior: 5,
                min_leds_for_correspondence_search_with_prior: 3,
            },
        }
    }
}
