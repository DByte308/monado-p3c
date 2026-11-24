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
    pub imu_placeholder: AtomicU64,
    pub pose_queries: AtomicU64,
    pub pose_valid: AtomicU64,
    /// Raw accelerometer sum (g) and count since the last log line.
    pub accel_sum: std::sync::Mutex<[f64; 4]>,
}

pub static CONTROLLER_DIAG: [ControllerDiag; 2] = [const { ControllerDiag::new() }, const { ControllerDiag::new() }];
static DIAG_LAST_NS: AtomicU64 = AtomicU64::new(0);

impl ControllerDiag {
    const fn new() -> Self {
        Self {
            reports: AtomicU64::new(0),
            no_clock: AtomicU64::new(0),
            imu_pushed: AtomicU64::new(0),
            imu_placeholder: AtomicU64::new(0),
            pose_queries: AtomicU64::new(0),
            pose_valid: AtomicU64::new(0),
            accel_sum: std::sync::Mutex::new([0.0; 4]),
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

/// Gate for the HMD's device clock before it reaches the shared skew tracker (which also times camera frames and
/// controllers). A report is accepted when its device clock advanced like the host clock (within 100 ms) since the
/// last accepted report. Otherwise it becomes a candidate, and the next report consistent with the candidate rebases
/// onto it. So a single outlier (a corrupted report, or the stale report left in the USB buffer from before start-up,
/// seen 6 s old; also flushed for the first 300 ms) never reaches the tracker, and a genuine device clock restart costs one report.
fn hmd_timestamp_plausible(device_ns: i64) -> bool {
    use std::sync::Mutex;
    static STATE: Mutex<(Option<(i64, i64)>, Option<(i64, i64)>)> = Mutex::new((None, None));
    let host = now_ns();
    // The USB buffer still holds reports from before start-up (seen 6 s old) and they arrive back to back, so
    // they are consistent with each other: discard everything from the first 300 ms of the stream.
    static FIRST: std::sync::OnceLock<i64> = std::sync::OnceLock::new();
    if host - *FIRST.get_or_init(|| host) < 300_000_000 {
        return false;
    }
    let consistent = |(d, h): (i64, i64)| device_ns > d && ((device_ns - d) - (host - h)).abs() < 100_000_000;
    let mut state = STATE.lock().unwrap();
    let (last, candidate) = &mut *state;
    if last.is_some_and(consistent) {
        *last = Some((device_ns, host));
        *candidate = None;
        return true;
    }
    if candidate.is_some_and(consistent) {
        if let Some((d, h)) = *last {
            warn!(
                "HMD clock rebased: reports now {:.3} ms off the previous base",
                ((device_ns - d) - (host - h)) as f64 / 1e6
            );
        }
        *last = Some((device_ns, host));
        *candidate = None;
        return true;
    }
    if let Some((d, h)) = *last {
        warn!(
            "HMD report dropped: device clock advanced {:.3} ms while the host advanced {:.3} ms",
            (device_ns - d) as f64 / 1e6,
            (host - h) as f64 / 1e6
        );
    }
    *candidate = Some((device_ns, host));
    false
}

/// Controller IMU axis adapter, `PIMAX_CTRL_IMU_AXES` = three of x,y,z with optional '-' (default "x,y,z" = raw).
/// The HMD's IMU needs (-x, y, -z) to land in its calibration frame (`to_headset_frame_vec`).
fn controller_axes(v: [f64; 3]) -> [f64; 3] {
    static MAP: std::sync::OnceLock<[(usize, f64); 3]> = std::sync::OnceLock::new();
    let map = MAP.get_or_init(|| {
        let raw = std::env::var("PIMAX_CTRL_IMU_AXES").unwrap_or_else(|_| "x,y,z".into());
        let parsed: Option<Vec<(usize, f64)>> = raw
            .split(',')
            .map(|t| {
                let t = t.trim();
                let (sign, axis) = t.strip_prefix('-').map_or((1.0, t), |a| (-1.0, a));
                ["x", "y", "z"].iter().position(|n| *n == axis).map(|i| (i, sign))
            })
            .collect();
        match parsed.filter(|v| v.len() == 3) {
            Some(v) => {
                info!("controller IMU axes: {raw}");
                [v[0], v[1], v[2]]
            }
            None => {
                warn!("PIMAX_CTRL_IMU_AXES={raw}: want e.g. -x,y,-z; using raw axes");
                [(0, 1.0), (1, 1.0), (2, 1.0)]
            }
        }
    });
    map.map(|(i, s)| v[i] * s)
}

/// All three gyro axes at the same large negative value: the placeholder a controller sends before its IMU runs.
fn is_placeholder_gyro(gyro: &[f32; 3]) -> bool {
    gyro[0] < -1000.0 && gyro[1] == gyro[0] && gyro[2] == gyro[0]
}

fn log_controller_diag(now: i64) {
    let last = DIAG_LAST_NS.load(Ordering::Relaxed);
    if now - (last as i64) < 1_000_000_000 {
        return;
    }
    DIAG_LAST_NS.store(now as u64, Ordering::Relaxed);
    let take = |a: &AtomicU64| a.swap(0, Ordering::Relaxed);
    let mean = |d: &ControllerDiag| {
        let mut a = d.accel_sum.lock().unwrap();
        let n = a[3].max(1.0);
        let m = [a[0] / n, a[1] / n, a[2] / n];
        *a = [0.0; 4];
        m
    };
    let [l, r] = &CONTROLLER_DIAG;
    // Diagnostics for controller tracking; once per second, so only at debug level.
    debug!(
        "controllers 1 s: L reports {} no_clock {} imu {} (placeholder {}) pose {}/{} | R reports {} no_clock {} imu {} (placeholder {}) pose {}/{} | raw accel g L {:.3?} R {:.3?}",
        take(&l.reports), take(&l.no_clock), take(&l.imu_pushed), take(&l.imu_placeholder), take(&l.pose_valid), take(&l.pose_queries),
        take(&r.reports), take(&r.no_clock), take(&r.imu_pushed), take(&r.imu_placeholder), take(&r.pose_valid), take(&r.pose_queries),
        mean(l), mean(r),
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
        if !hmd_timestamp_plausible(device_ns) {
            return;
        }
        let host_ns = tracking.clock.lock().unwrap().observe(device_ns, now_ns());
        trace!("received HMD status: {device_ns} => {host_ns}");
        log_controller_diag(now_ns());

        if tracking.slam_frames_started.load(Ordering::Relaxed)
            && let Some(slam) = tracking.slam.get()
        {
            for sample in self.imu {
                let timestamp_ns = host_ns + (sample.timestamp_us as i64 * imu_ts_scale()) - device_ns;
                // A sample from the future would make every later one "older than last" for SLAM.
                if timestamp_ns > now_ns() + 20_000_000 {
                    warn!("dropping HMD IMU sample {} ms in the future", (timestamp_ns - now_ns()) / 1_000_000);
                    continue;
                }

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

        super::volume_keys::on_keys(self.buttons.volume_up(), self.buttons.volume_down());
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
                // A zero offset would hand the fusion two samples at one instant; a future one breaks ordering.
                if sample_ns <= last_ns || sample_ns > now_ns() + 20_000_000 {
                    continue;
                }
                // The first ~30 samples after a controller connects carry the lowest raw value on all three gyro
                // axes (about -4000 deg/s each): no measurement, and a large kick to the fusion if pushed.
                if is_placeholder_gyro(&sample.gyro) {
                    diag.imu_placeholder.fetch_add(1, Ordering::Relaxed);
                    continue;
                }
                last_ns = sample_ns;
                diag.imu_pushed.fetch_add(1, Ordering::Relaxed);
                {
                    let mut a = diag.accel_sum.lock().unwrap();
                    for i in 0..3 {
                        a[i] += sample.accel[i] as f64;
                    }
                    a[3] += 1.0;
                }
                constellation.push_controller_imu(
                    hand,
                    sample_ns,
                    controller_axes(sample.accel.map(|g| g as f64 * MATH_GRAVITY_M_S2)),
                    controller_axes(sample.gyro.map(|dps| dps.to_radians() as f64)),
                );
            }
        }
        *tracking.controller_status[hand as usize].lock().unwrap() = Some(Latest {
            status: self,
            timestamp_ns: host_ns,
        });
    }
}
