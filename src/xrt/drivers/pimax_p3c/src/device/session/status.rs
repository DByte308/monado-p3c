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
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

/// Per-hand controller pipeline counters, logged once a second from the HMD stream (which always runs).
#[derive(Default)]
pub struct ControllerDiag {
    pub reports: AtomicU64,
    pub no_clock: AtomicU64,
    pub imu_pushed: AtomicU64,
    pub pose_queries: AtomicU64,
    pub pose_valid: AtomicU64,
}

pub static CONTROLLER_DIAG: [ControllerDiag; 2] = [const { ControllerDiag::new() }, const { ControllerDiag::new() }];
static DIAG_LAST_NS: AtomicU64 = AtomicU64::new(0);

impl ControllerDiag {
    const fn new() -> Self {
        Self {
            reports: AtomicU64::new(0),
            no_clock: AtomicU64::new(0),
            imu_pushed: AtomicU64::new(0),
            pose_queries: AtomicU64::new(0),
            pose_valid: AtomicU64::new(0),
        }
    }
}

/// Diagnostic A/B switch for the HMD IMU per-sample timestamp factor: `PIMAX_IMU_TS_SCALE` (default 1000 = us -> ns;
/// upstream ae0895d41 used 100).
fn imu_ts_scale() -> i64 {
    static S: std::sync::OnceLock<i64> = std::sync::OnceLock::new();
    *S.get_or_init(|| {
        let v = crate::util::option_num("PIMAX_IMU_TS_SCALE", 1000);
        info!("HMD IMU per-sample timestamp scale {v}");
        v
    })
}

fn log_controller_diag(now: i64) {
    let last = DIAG_LAST_NS.load(Ordering::Relaxed);
    if now - (last as i64) < 1_000_000_000 {
        return;
    }
    DIAG_LAST_NS.store(now as u64, Ordering::Relaxed);
    let take = |a: &AtomicU64| a.swap(0, Ordering::Relaxed);
    let [l, r] = &CONTROLLER_DIAG;
    info!(
        "controllers 1 s: L reports {} no_clock {} imu {} pose {}/{} | R reports {} no_clock {} imu {} pose {}/{}",
        take(&l.reports), take(&l.no_clock), take(&l.imu_pushed), take(&l.pose_valid), take(&l.pose_queries),
        take(&r.reports), take(&r.no_clock), take(&r.imu_pushed), take(&r.pose_valid), take(&r.pose_queries),
    );
}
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
        log_controller_diag(now_ns());

        if tracking.slam_frames_started.load(Ordering::Relaxed)
            && let Some(slam) = tracking.slam.get()
        {
            for sample in self.imu {
                let timestamp_ns = host_ns + (sample.timestamp_us as i64 * imu_ts_scale()) - device_ns;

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
        let diag = &CONTROLLER_DIAG[hand as usize];
        diag.reports.fetch_add(1, Ordering::Relaxed);
        let to_host = |sample: &ImuSample| {
            tracking
                .clock
                .lock()
                .unwrap()
                .to_host(sample.timestamp_us as i64 * 1000)
        };
        let Some(host_ns) = to_host(&self.imu[0]) else {
            diag.no_clock.fetch_add(1, Ordering::Relaxed);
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
                diag.imu_pushed.fetch_add(1, Ordering::Relaxed);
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
