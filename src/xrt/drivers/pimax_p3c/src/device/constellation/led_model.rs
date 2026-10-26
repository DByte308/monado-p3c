use crate::config::get_config_path;
use crate::device::math;
use crate::xrt::*;
use serde::Deserialize;

pub const LEFT_ENV: &str = "PIMAX_LED_MODEL_LEFT";
pub const RIGHT_ENV: &str = "PIMAX_LED_MODEL_RIGHT";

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
    pub imu_to_device: xrt_pose,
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
        let imu_to_device = math::pose_from_isometry(xrt_matrix_4x4 { v: column_major });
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
            imu_to_device,
        })
    }

    pub fn from_env(env: &str) -> Option<Self> {
        let path = std::env::var(env)
            .ok()
            .map(|e| e.into())
            .unwrap_or(get_config_path(&format!("{env}.json")));
        let parsed = std::fs::read_to_string(&path)
            .map_err(|e| e.to_string())
            .and_then(|json| Self::from_json(&json));
        match parsed {
            Ok(model) => {
                eprintln!("[pimax] {env}={path:?}: {} LEDs", model.leds.len());
                Some(model)
            }
            Err(e) => {
                eprintln!("[pimax] {env}={path:?}: {e}; no controller on that side");
                None
            }
        }
    }

    /// The tracker keeps pointers into `self`, which must outlive it.
    pub fn as_tracker_model(&mut self) -> t_constellation_tracker_led_model {
        t_constellation_tracker_led_model {
            leds: self.leds.as_mut_ptr(),
            led_count: self.leds.len(),
            // No self-occlusion modelling; the visibility angle does all the work.
            compute_led_visibility: None,
            // The PS Sense driver's values, for a controller of about as many LEDs as ours.
            match_parameters: t_constellation_tracker_led_model_match_parameters {
                min_leds_for_correspondence_search_without_prior: 7,
                min_leds_for_correspondence_search_with_prior: 5,
            },
        }
    }
}
