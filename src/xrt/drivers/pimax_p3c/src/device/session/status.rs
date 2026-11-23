use crate::device::constellation::Hand;
use crate::device::slam::calibration::to_headset_frame_vec;
use crate::device::tracking::{Latest, Tracking};
use crate::util::{create_xrt_imu_sample, now_ns};
use monado_sys::MATH_GRAVITY_M_S2;
use pimax_protocol::status::controller::ControllerStatus;
use pimax_protocol::status::hmd::HmdStatus;
use pimax_protocol::{Error, ImuPoll};
use std::marker::PhantomData;

use pimax_protocol::device::PimaxSubDevice;
use pimax_protocol::status::imu::ImuSample;
use pimax_protocol::status::stream::StatusStream;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::thread::JoinHandle;

pub(super) struct StatusSession<R: OnReport, S: StatusStream<R>> {
    stream: S,
    tracking: Arc<Tracking>,
    stop: Arc<AtomicBool>,
    _report: PhantomData<R>,
}

impl<R: OnReport, S: StatusStream<R> + Send + 'static> StatusSession<R, S> {
    pub(super) fn spawn_thread(
        stream: S,
        tracking: Arc<Tracking>,
        stop: Arc<AtomicBool>,
    ) -> JoinHandle<()> {
        thread::spawn({
            move || {
                let mut status = Self::new(stream, tracking, stop);
                if let Err(e) = status.run() {
                    error!("status stream dropped, restart Monado to reconnect: {e}");
                }
            }
        })
    }

    pub(super) fn new(stream: S, tracking: Arc<Tracking>, stop: Arc<AtomicBool>) -> Self {
        Self {
            stream,
            tracking,
            stop,
            _report: PhantomData::default(),
        }
    }

    pub(super) fn run(&mut self) -> Result<(), Error> {
        while !self.stop.load(Ordering::Relaxed) {
            if let ImuPoll::Report(report) = self.stream.poll(2)? {
                report.on_status(self.tracking.as_ref());
            }
        }
        Ok(())
    }
}

pub(super) trait OnReport: Sized {
    fn on_status(self, tracking: &Tracking);
}

impl OnReport for HmdStatus {
    fn on_status(self, tracking: &Tracking) {
        let device_ns = self.imu[0].timestamp_us as i64 * 1000;
        let host_ns = tracking.clock.lock().unwrap().observe(device_ns, now_ns());
        trace!("received HMD status: {device_ns} => {host_ns}");

        if tracking.slam_frames_started.load(Ordering::Relaxed)
            && let Some(slam) = tracking.slam.get()
        {
            for sample in self.imu {
                let timestamp_ns = host_ns + (sample.timestamp_us as i64 * 1000) - device_ns;

                let accel_m_s2 =
                    to_headset_frame_vec(sample.accel.map(|g| g as f64 * MATH_GRAVITY_M_S2).into());
                let gyro_rad_s = to_headset_frame_vec(sample.gyro.map(|dps| dps.to_radians()).into());

                slam.push_imu(create_xrt_imu_sample(
                    timestamp_ns,
                    accel_m_s2.into(),
                    gyro_rad_s.into(),
                ));
            }
            trace!("status pushed to SLAM");
        }

        *tracking.hmd_status.lock().unwrap() = Some(Latest {
            status: self,
            timestamp_ns: host_ns,
        });
    }
}

impl OnReport for ControllerStatus {
    fn on_status(self, tracking: &Tracking) {
        let hand = match self.device {
            PimaxSubDevice::ControllerLeft => Hand::Left,
            PimaxSubDevice::ControllerRight => Hand::Right,
            _ => return,
        };
        let to_host = |sample: &ImuSample| {
            tracking
                .clock
                .lock()
                .unwrap()
                .to_host(sample.timestamp_us as i64 * 1000)
        };
        let Some(host_ns) = to_host(&self.imu[0]) else {
            return;
        };

        if let Some(constellation) = tracking.constellation.get() {
            let mut last_ns = i64::MIN;
            for sample in &self.imu {
                let Some(sample_ns) = to_host(sample) else {
                    continue;
                };
                // A zero offset would hand the fusion two samples at one instant.
                if sample_ns <= last_ns {
                    continue;
                }
                last_ns = sample_ns;
                constellation.push_controller_imu(
                    hand,
                    sample_ns,
                    sample.accel.map(|g| g as f64 * MATH_GRAVITY_M_S2),
                    sample.gyro.map(|dps| dps.to_radians() as f64),
                );
            }
        }
        *tracking.controller_status[hand as usize].lock().unwrap() = Some(Latest {
            status: self,
            timestamp_ns: host_ns,
        });
    }
}
