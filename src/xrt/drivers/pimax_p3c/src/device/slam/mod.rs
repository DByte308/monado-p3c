use std::ptr;
use monado_sys::{t_slam_calibration, t_slam_create, t_slam_fill_default_config, t_slam_start, t_slam_tracker_config, xrt_frame_context, xrt_frame_sink, xrt_imu_sample, xrt_pose_covariance, xrt_sink_push_imu, xrt_slam_sinks, xrt_space_relation, xrt_tracked_slam, xrt_tracked_slam_get_pose_covariance, xrt_tracked_slam_get_tracked_pose};

mod basalt;
pub mod calibration;

pub struct Slam {
    tracker: *mut xrt_tracked_slam,
    sinks: *mut xrt_slam_sinks,
    _calibration: Box<t_slam_calibration>,
    cam_count: usize,
}

unsafe impl Send for Slam {}
unsafe impl Sync for Slam {}

impl Slam {
    pub fn create(graph: *mut xrt_frame_context, calibration: t_slam_calibration) -> Option<Self> {
        let calibration = Box::new(calibration);
        let cam_count = calibration.cam_count as usize;

        let mut config: t_slam_tracker_config = unsafe { std::mem::zeroed() };
        unsafe { t_slam_fill_default_config(&mut config) };
        config.cam_count = calibration.cam_count;
        config.slam_calib = &*calibration;
        // Without this the tracker waits for a button press in the debug UI.
        config.submit_from_start = true;

        // Don't override `SLAM_CONFIG`
        let config_files = if config.slam_config.is_null() {
            match basalt::ConfigFiles::write(&calibration) {
                Ok(files) => {
                    config.slam_config = files.unified().as_ptr();
                    Some(files)
                }
                Err(e) => {
                    warn!("could not write Basalt's config, running it on its defaults: {e}");
                    None
                }
            }
        } else {
            None
        };

        let mut tracker: *mut xrt_tracked_slam = ptr::null_mut();
        let mut sinks: *mut xrt_slam_sinks = ptr::null_mut();
        let created =
            unsafe { t_slam_create(graph, &mut config, &mut tracker, &mut sinks) };
        drop(config_files);
        if created != 0 || tracker.is_null() || sinks.is_null() {
            error!("t_slam_create failed ({created}); is libbasalt.so installed?");
            return None;
        }
        let started = unsafe { t_slam_start(tracker) };
        if started != 0 {
            error!("t_slam_start failed ({started})");
            return None;
        }

        let sink_cams = unsafe { (*sinks).cam_count } as usize;
        if sink_cams < cam_count {
            warn!("tracker exposes {sink_cams} camera sinks, wanted {cam_count}");
        }

        Some(Self {
            tracker,
            sinks,
            _calibration: calibration,
            cam_count: cam_count.min(sink_cams),
        })
    }

    pub fn cam_sinks(&self) -> &[*mut xrt_frame_sink] {
        let sinks = unsafe { &*self.sinks };
        &sinks.cams[..self.cam_count]
    }

    pub fn push_imu(&self, sample: xrt_imu_sample) {
        let sinks = unsafe { &*self.sinks };
        if sinks.imu_count < 1 || sinks.imus[0].is_null() {
            return;
        }
        let mut sample = sample;
        let sink = sinks.imus[0];
        unsafe { xrt_sink_push_imu(sink, &mut sample) };
    }

    pub fn get_pose(&self, when_ns: i64) -> xrt_space_relation {
        let mut out = xrt_space_relation::default();
        unsafe { xrt_tracked_slam_get_tracked_pose(self.tracker, when_ns, &mut out) };
        out
    }

    pub fn get_pose_covariance(&self, when_ns: i64) -> Option<xrt_pose_covariance> {
        let mut estimate_ns = 0;
        let mut covariance = xrt_pose_covariance { m: [0.0; 36] };
        unsafe {
            xrt_tracked_slam_get_pose_covariance(
                self.tracker,
                when_ns,
                &mut estimate_ns,
                &mut covariance,
            )
        }
        .then_some(covariance)
    }
}
