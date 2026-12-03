//! Double-tap headset passthrough toggle using the 1000 Hz HMD IMU accelerometer.
//!
//! Detects two sharp, short-duration tap impulses separated by 120–550 ms while rejecting
//! continuous shaking and fast head turns (`|gyro| > 220 deg/s`), then toggles `xrpassthrough`.
//! Runs the child management on a worker thread so the 1000 Hz IMU status handler never blocks.

use pimax_protocol::status::imu::ImuSample;
use std::path::PathBuf;
use std::process::{Child, Command};
use std::sync::mpsc::{Sender, channel};
use std::sync::{Mutex, OnceLock};

const ENABLE_ENV: &str = "PIMAX_DOUBLE_TAP_PASSTHROUGH";
const THRESH_ENV: &str = "PIMAX_DOUBLE_TAP_THRESHOLD";
const DEFAULT_THRESH_G: f32 = 0.9;
const GYRO_MAX_DPS: f32 = 220.0;
const SHOCK_MAX_NS: i64 = 70_000_000;
const QUIET_RINGDOWN_NS: i64 = 90_000_000;
const MIN_GAP_NS: i64 = 120_000_000;
const MAX_GAP_NS: i64 = 550_000_000;
const COOLDOWN_NS: i64 = 1_000_000_000;
const SHAKE_COOLDOWN_NS: i64 = 400_000_000;
const LP_ALPHA: f32 = 0.012;

enum Phase {
    Idle,
    Tap1Shock { started_ns: i64 },
    WaitTap2 { tap1_ns: i64, quiet_until_ns: i64, deadline_ns: i64 },
    Tap2Shock { started_ns: i64 },
    Cooldown { until_ns: i64 },
}

pub(crate) struct TapDetector {
    lp: Option<[f32; 3]>,
    phase: Phase,
}

impl TapDetector {
    pub(crate) const fn new() -> Self {
        Self {
            lp: None,
            phase: Phase::Idle,
        }
    }

    /// Feeds one 1000 Hz IMU sample. Returns `true` when a clean double-tap completes.
    pub(crate) fn feed(&mut self, ts: i64, accel_g: [f32; 3], gyro_dps: [f32; 3], thresh_g: f32) -> bool {
        if !accel_g.iter().all(|v| v.is_finite()) || !gyro_dps.iter().all(|v| v.is_finite()) {
            return false;
        }
        let lp = match self.lp {
            Some(prev) => [
                prev[0] + LP_ALPHA * (accel_g[0] - prev[0]),
                prev[1] + LP_ALPHA * (accel_g[1] - prev[1]),
                prev[2] + LP_ALPHA * (accel_g[2] - prev[2]),
            ],
            None => accel_g,
        };
        self.lp = Some(lp);

        let hp = [accel_g[0] - lp[0], accel_g[1] - lp[1], accel_g[2] - lp[2]];
        let hp_mag = (hp[0] * hp[0] + hp[1] * hp[1] + hp[2] * hp[2]).sqrt();
        let gyro_mag = (gyro_dps[0] * gyro_dps[0] + gyro_dps[1] * gyro_dps[1] + gyro_dps[2] * gyro_dps[2]).sqrt();
        let quiet_level = 0.45 * thresh_g;

        match self.phase {
            Phase::Idle => {
                if hp_mag >= thresh_g && gyro_mag <= GYRO_MAX_DPS {
                    self.phase = Phase::Tap1Shock { started_ns: ts };
                }
            }
            Phase::Tap1Shock { started_ns } => {
                if hp_mag < quiet_level {
                    self.phase = Phase::WaitTap2 {
                        tap1_ns: started_ns,
                        quiet_until_ns: ts + QUIET_RINGDOWN_NS,
                        deadline_ns: started_ns + MAX_GAP_NS,
                    };
                } else if ts - started_ns > SHOCK_MAX_NS {
                    self.phase = Phase::Cooldown {
                        until_ns: ts + SHAKE_COOLDOWN_NS,
                    };
                }
            }
            Phase::WaitTap2 {
                tap1_ns,
                quiet_until_ns,
                deadline_ns,
            } => {
                if ts > deadline_ns {
                    self.phase = Phase::Idle;
                } else if ts >= quiet_until_ns && ts >= tap1_ns + MIN_GAP_NS {
                    if hp_mag >= thresh_g && gyro_mag <= GYRO_MAX_DPS {
                        self.phase = Phase::Tap2Shock { started_ns: ts };
                    }
                }
            }
            Phase::Tap2Shock { started_ns } => {
                if hp_mag < quiet_level {
                    self.phase = Phase::Cooldown {
                        until_ns: ts + COOLDOWN_NS,
                    };
                    return true;
                } else if ts - started_ns > SHOCK_MAX_NS {
                    self.phase = Phase::Cooldown {
                        until_ns: ts + SHAKE_COOLDOWN_NS,
                    };
                }
            }
            Phase::Cooldown { until_ns } => {
                if ts >= until_ns {
                    self.phase = Phase::Idle;
                }
            }
        }
        false
    }
}

enum WorkerMsg {
    Toggle,
    Shutdown,
}

fn pid_file_path() -> Option<PathBuf> {
    std::env::var_os("XDG_RUNTIME_DIR")
        .filter(|d| !d.is_empty())
        .map(|d| PathBuf::from(d).join("pimax-p3c/passthrough.pid"))
}

fn live_external_pid() -> Option<u32> {
    let path = pid_file_path()?;
    let pid: u32 = std::fs::read_to_string(path).ok()?.trim().parse().ok()?;
    if pid == 0 {
        return None;
    }
    let comm = std::fs::read_to_string(format!("/proc/{pid}/comm")).ok()?;
    comm.trim().starts_with("xrpassthrough").then_some(pid)
}

fn spawn_passthrough() -> Option<Child> {
    let local_bin = std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".local/bin/xrpassthrough"));
    if let Some(p) = local_bin.filter(|p| p.exists()) {
        match Command::new(&p).spawn() {
            Ok(c) => return Some(c),
            Err(e) => warn!("double-tap: failed to spawn {}: {e}", p.display()),
        }
    }
    match Command::new("xrpassthrough").spawn() {
        Ok(c) => Some(c),
        Err(e) => {
            warn!("double-tap: failed to spawn xrpassthrough: {e}");
            None
        }
    }
}

fn stop_child(child: &mut Child) {
    let _ = Command::new("kill").args(["-TERM", &child.id().to_string()]).status();
    for _ in 0..10 {
        if matches!(child.try_wait(), Ok(Some(_))) {
            return;
        }
        std::thread::sleep(std::time::Duration::from_millis(20));
    }
    let _ = child.kill();
    let _ = child.wait();
}

fn worker_tx() -> Option<&'static Mutex<Sender<WorkerMsg>>> {
    static TX: OnceLock<Option<Mutex<Sender<WorkerMsg>>>> = OnceLock::new();
    TX.get_or_init(|| {
        let (tx, rx) = channel::<WorkerMsg>();
        let spawned = std::thread::Builder::new().name("pimax-tap-pt".into()).spawn(move || {
            let mut child: Option<Child> = None;
            while let Ok(msg) = rx.recv() {
                match msg {
                    WorkerMsg::Toggle => {
                        // Drain any queued toggles arriving back-to-back.
                        while rx.try_recv().is_ok() {}
                        if let Some(c) = child.as_mut() {
                            if let Ok(Some(_)) = c.try_wait() {
                                child = None;
                            }
                        }
                        if let Some(mut c) = child.take() {
                            stop_child(&mut c);
                            info!("double-tap: passthrough off");
                        } else if let Some(pid) = live_external_pid() {
                            let _ = Command::new("kill").args(["-TERM", &pid.to_string()]).status();
                            info!("double-tap: passthrough off (pid {pid})");
                        } else if let Some(c) = spawn_passthrough() {
                            child = Some(c);
                            info!("double-tap: passthrough on");
                        }
                    }
                    WorkerMsg::Shutdown => {
                        if let Some(mut c) = child.take() {
                            stop_child(&mut c);
                        }
                        break;
                    }
                }
            }
        });
        match spawned {
            Ok(_) => Some(Mutex::new(tx)),
            Err(e) => {
                warn!("double-tap: worker thread failed: {e}");
                None
            }
        }
    })
    .as_ref()
}

fn live_config() -> (bool, f32) {
    static CACHE: Mutex<Option<(u64, bool, f32)>> = Mutex::new(None);
    let generation = crate::live::generation();
    let mut c = CACHE.lock().unwrap();
    if let Some((g, on, th)) = *c {
        if g == generation {
            return (on, th);
        }
    }
    let on = !matches!(
        crate::live::get_str(ENABLE_ENV)
            .as_deref()
            .map(|s| s.trim().to_ascii_lowercase())
            .as_deref(),
        Some("0" | "false" | "f" | "off" | "no" | "n")
    );
    let th = crate::live::get_str(THRESH_ENV)
        .and_then(|s| s.trim().parse::<f32>().ok())
        .filter(|v| v.is_finite())
        .map(|v| v.clamp(0.3, 4.0))
        .unwrap_or(DEFAULT_THRESH_G);
    *c = Some((generation, on, th));
    (on, th)
}

static DETECTOR: Mutex<TapDetector> = Mutex::new(TapDetector::new());

pub(crate) fn on_imu(samples: &[ImuSample], host_ns: i64, device_ns: i64) {
    let (enabled, thresh_g) = live_config();
    if !enabled {
        return;
    }
    let mut triggered = false;
    {
        let mut det = DETECTOR.lock().unwrap();
        for s in samples {
            let ts = host_ns + (s.timestamp_us as i64 * 1000) - device_ns;
            if det.feed(ts, s.accel, s.gyro, thresh_g) {
                triggered = true;
            }
        }
    }
    if triggered {
        if let Some(tx) = worker_tx() {
            let _ = tx.lock().unwrap().send(WorkerMsg::Toggle);
        }
    }
}

pub(crate) fn shutdown() {
    if let Some(tx) = worker_tx() {
        let _ = tx.lock().unwrap().send(WorkerMsg::Shutdown);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run_sim(steps_ms: i64, f: impl Fn(i64) -> ([f32; 3], [f32; 3])) -> Vec<i64> {
        let mut det = TapDetector::new();
        let mut hits = Vec::new();
        for ms in 0..steps_ms {
            let (a, g) = f(ms);
            if det.feed(ms * 1_000_000, a, g, DEFAULT_THRESH_G) {
                hits.push(ms);
            }
        }
        hits
    }

    #[test]
    fn clean_double_tap_triggers_once() {
        let hits = run_sim(1000, |ms| {
            let tap1 = (100..115).contains(&ms);
            let tap2 = (350..365).contains(&ms);
            let ax = if tap1 || tap2 { 1.5 } else { 0.0 };
            ([ax, 1.0, 0.0], [5.0, 0.0, 0.0])
        });
        assert_eq!(hits.len(), 1, "expected 1 double-tap trigger, got {hits:?}");
    }

    #[test]
    fn single_tap_does_not_trigger() {
        let hits = run_sim(1000, |ms| {
            let ax = if (100..115).contains(&ms) { 1.5 } else { 0.0 };
            ([ax, 1.0, 0.0], [0.0, 0.0, 0.0])
        });
        assert!(hits.is_empty());
    }

    #[test]
    fn sustained_shake_does_not_trigger() {
        let hits = run_sim(1000, |ms| {
            let ax = if (100..210).contains(&ms) || (350..365).contains(&ms) {
                1.5
            } else {
                0.0
            };
            ([ax, 1.0, 0.0], [0.0, 0.0, 0.0])
        });
        assert!(hits.is_empty());
    }

    #[test]
    fn fast_head_turn_rejected_by_gyro_gate() {
        let hits = run_sim(1000, |ms| {
            let tap1 = (100..115).contains(&ms);
            let tap2 = (350..365).contains(&ms);
            let ax = if tap1 || tap2 { 1.5 } else { 0.0 };
            ([ax, 1.0, 0.0], [300.0, 0.0, 0.0])
        });
        assert!(hits.is_empty());
    }

    #[test]
    fn third_tap_during_cooldown_ignored() {
        let hits = run_sim(1500, |ms| {
            let tap = (100..115).contains(&ms)
                || (350..365).contains(&ms)
                || (600..615).contains(&ms)
                || (850..865).contains(&ms);
            ([if tap { 1.5 } else { 0.0 }, 1.0, 0.0], [0.0; 3])
        });
        assert_eq!(hits.len(), 1, "expected cooldown to suppress 3rd/4th taps, got {hits:?}");
    }
}
