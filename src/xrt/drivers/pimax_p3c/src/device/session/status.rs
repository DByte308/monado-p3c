use crate::device::constellation::Hand;
use crate::device::slam::calibration::to_headset_frame_vec;
use crate::device::tracking::{Latest, Tracking};
use crate::util::{create_xrt_imu_sample, now_ns};
use pimax_protocol::status::controller::ControllerStatus;
use pimax_protocol::status::hmd::HmdStatus;
use pimax_protocol::{ControllerStatusStream, Error, HmdStatusStream, ImuFormat, ImuPoll};

use pimax_protocol::device::PimaxSubDevice;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use pimax_protocol::status::imu::{CONTROLLER_FORMAT, HMD_FORMAT, ImuSample};
use pimax_protocol::status::stream::StatusStream;

/// While the headset's stream is quiet, bounds how late the controllers' stream and `stop`
/// are looked at.
const HMD_POLL_MS: i32 = 2;
const CONTROLLER_BURST: usize = 256;

const GRAVITY_M_S2: f32 = 9.80665;
/// Measured by hand at rest on 2026-09-13, in the wire frame. The constellation tracker's
/// fusion holds orientation between fixes, so an uncorrected bias shows as the controller
/// slowly turning away from every fix.
const CONTROLLER_GYRO_BIAS_DPS: [[f32; 3]; 2] = [[0.58, 0.17, 0.79], [-0.06, 1.43, -0.13]];

fn subtract_bias(gyro_dps: [f32; 3], bias: [f32; 3]) -> [f32; 3] {
    [
        gyro_dps[0] - bias[0],
        gyro_dps[1] - bias[1],
        gyro_dps[2] - bias[2],
    ]
}

pub(super) struct StatusSession {
    hmd_status_stream: HmdStatusStream,
    controller_status_stream: Option<ControllerStatusStream>,
    reports: Reports,
    stop: Arc<AtomicBool>,
}

struct Reports {
    tracking: Arc<Tracking>,
}

impl StatusSession {
    pub(super) fn new(
        hmd_status_stream: HmdStatusStream,
        controller_status_stream: Option<ControllerStatusStream>,
        tracking: Arc<Tracking>,
        stop: Arc<AtomicBool>,
    ) -> Self {
        Self {
            hmd_status_stream,
            controller_status_stream,
            reports: Reports { tracking },
            stop,
        }
    }

    /// Blocks on the headset's stream so each report is timestamped on the host as soon as it
    /// lands.
    pub(super) fn run(&mut self) -> Result<(), Error> {
        self.hmd_status_stream.set_format(HMD_FORMAT);
        if let Some(imu) = self.controller_status_stream.as_mut() {
            imu.set_format(CONTROLLER_FORMAT, CONTROLLER_FORMAT);
        }

        while !self.stop.load(Ordering::Relaxed) {
            if let ImuPoll::Report(report) = self.hmd_status_stream.poll(HMD_POLL_MS)? {
                self.reports.on_hmd_status(report);
            }
            if let Some(imu) = &self.controller_status_stream {
                for _ in 0..CONTROLLER_BURST {
                    match imu.poll(0)? {
                        ImuPoll::Idle => break,
                        ImuPoll::Unparsed => {}
                        ImuPoll::Report(report) => self.reports.on_controller_status(report),
                    }
                }
            }
        }
        Ok(())
    }
}

impl Reports {
    fn on_hmd_status(&mut self, status: HmdStatus) {
        let sample = status.imu[0];
        let device_ns = sample.timestamp_us as i64 * 1000;
        let host_ns = self
            .tracking
            .clock
            .lock()
            .unwrap()
            .observe(device_ns, now_ns());

        let accel_m_s2 = to_headset_frame_vec(sample.accel.map(|g| g * GRAVITY_M_S2).into());
        let gyro_rad_s = to_headset_frame_vec(sample.gyro.map(|dps| dps.to_radians()).into());

        if let Some(tracking) = self.tracking.slam.get() {
            tracking.push_imu(create_xrt_imu_sample(host_ns, accel_m_s2, gyro_rad_s));
        }

        *self.tracking.hmd_status.lock().unwrap() = Some(Latest {
            status,
            timestamp_ns: host_ns,
        });
    }

    fn on_controller_status(&mut self, status: ControllerStatus) {
        let hand = match status.device {
            PimaxSubDevice::ControllerLeft => Hand::Left,
            PimaxSubDevice::ControllerRight => Hand::Right,
            _ => return,
        };
        let to_host = |sample: &ImuSample| {
            self.tracking.clock.lock().unwrap().to_host(sample.timestamp_us as i64 * 1000)
        };
        let Some(host_ns) = to_host(&status.imu[0]) else {
            return;
        };

        if let Some(constellation) = self.tracking.constellation.get() {
            let mut last_ns = i64::MIN;
            for sample in &status.imu {
                let Some(sample_ns) = to_host(sample) else { continue };
                // A zero offset would hand the fusion two samples at one instant.
                if sample_ns <= last_ns {
                    continue;
                }
                last_ns = sample_ns;
                let gyro = subtract_bias(sample.gyro, CONTROLLER_GYRO_BIAS_DPS[hand as usize]);
                constellation.push_controller_imu(
                    hand,
                    sample_ns,
                    sample.accel.map(|g| g * GRAVITY_M_S2),
                    gyro.map(|dps| dps.to_radians()),
                );
            }
        }
        *self.tracking.controller_status[hand as usize]
            .lock()
            .unwrap() = Some(Latest {
            status,
            timestamp_ns: host_ns,
        });
    }
}
