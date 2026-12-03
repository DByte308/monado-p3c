//! One-shot Auto-IPD measurement and motorized lens adjustment using Tobii `STREAM_EYES` origins.
//!
//! Each eye camera moves with its lens cup, so widening the motors by `+Δ` shifts the reported
//! horizontal separation `dx = left.x - right.x` by `-Δ` (`motor_ipd + dx ≈ const`). At centered
//! alignment (`motor_ipd == user_ipd`), `dx` is centered around `DEFAULT_REF_MM` (`54.8 mm`,
//! overridable via `PIMAX_AUTO_IPD_REF_MM`).

use super::controls::SetIpd;
use crate::device::tracking::Tracking;
use pimax_protocol::CommandDevice;
use std::time::{Duration, Instant};

const AUTO_IPD_AT_ENV: &str = "PIMAX_AUTO_IPD_AT";
const AUTO_IPD_REF_ENV: &str = "PIMAX_AUTO_IPD_REF_MM";
const DEFAULT_REF_MM: f32 = 54.8;
const IPD_MIN_MM: f32 = 58.0;
const IPD_MAX_MM: f32 = 72.0;
const MIN_SAMPLES: usize = 30;
const MIN_FALLBACK_SAMPLES: usize = 10;
const MIN_SAMPLE_WINDOW: Duration = Duration::from_millis(1000);
const SAMPLE_TIMEOUT: Duration = Duration::from_secs(5);
const SETTLE_DURATION: Duration = Duration::from_millis(1200);
const REFINE_THRESHOLD_MM: f32 = 1.0;
const MOVE_DEADBAND_MM: f32 = 0.1;

#[derive(Clone, Debug, PartialEq)]
pub struct AutoIpdStatus {
    pub state: &'static str,
    pub at: u64,
    pub target_ipd_mm: Option<f32>,
    pub message: Option<String>,
}

impl Default for AutoIpdStatus {
    fn default() -> Self {
        Self {
            state: "idle",
            at: 0,
            target_ipd_mm: None,
            message: None,
        }
    }
}

pub fn median(samples: &mut [f32]) -> Option<f32> {
    if samples.is_empty() {
        return None;
    }
    samples.sort_by(f32::total_cmp);
    let mid = samples.len() / 2;
    Some(if samples.len() % 2 == 1 {
        samples[mid]
    } else {
        0.5 * (samples[mid - 1] + samples[mid])
    })
}

pub fn compute_target_ipd(current_ipd_mm: f32, median_dx_mm: f32, ref_mm: f32) -> f32 {
    let raw = (current_ipd_mm + (median_dx_mm - ref_mm)).clamp(IPD_MIN_MM, IPD_MAX_MM);
    (raw * 10.0).round() / 10.0
}

fn reference_dx_mm() -> f32 {
    crate::live::get_str(AUTO_IPD_REF_ENV)
        .and_then(|s| s.trim().parse::<f32>().ok())
        .filter(|v| v.is_finite() && (35.0..=75.0).contains(v))
        .unwrap_or(DEFAULT_REF_MM)
}

fn set_status(tracking: &Tracking, status: AutoIpdStatus) {
    *tracking.auto_ipd_status.lock().unwrap() = status;
}

enum Phase {
    Idle,
    Sampling {
        trigger_at: u64,
        pass: u8,
        started: Instant,
        samples: Vec<f32>,
        last_sample_at: Option<Instant>,
    },
    Settling {
        trigger_at: u64,
        pass: u8,
        until: Instant,
    },
}

pub(super) struct AutoIpd {
    started_ms: u64,
    last_trigger_at: u64,
    phase: Phase,
}

impl AutoIpd {
    pub(super) fn new() -> Self {
        Self {
            started_ms: crate::live::process_started_ms(),
            last_trigger_at: 0,
            phase: Phase::Idle,
        }
    }

    pub(super) fn tick(
        &mut self,
        cmd: &CommandDevice,
        tracking: &Tracking,
        applied_ipd_mm: &mut Option<f32>,
    ) {
        if let Some(at) = crate::live::get_live_only(AUTO_IPD_AT_ENV).and_then(|v| v.trim().parse::<u64>().ok()) {
            if at > self.started_ms && at > self.last_trigger_at {
                self.last_trigger_at = at;
                let Some(eye) = tracking.eye.get() else {
                    set_status(
                        tracking,
                        AutoIpdStatus {
                            state: "failed",
                            at,
                            target_ipd_mm: None,
                            message: Some("Eye tracking is disabled".into()),
                        },
                    );
                    self.phase = Phase::Idle;
                    return;
                };
                if tracking.ipd_meters().is_none() {
                    set_status(
                        tracking,
                        AutoIpdStatus {
                            state: "failed",
                            at,
                            target_ipd_mm: None,
                            message: Some("Headset IPD readout unavailable".into()),
                        },
                    );
                    self.phase = Phase::Idle;
                    return;
                }
                eye.touch();
                info!("auto-IPD triggered (at={at})");
                set_status(
                    tracking,
                    AutoIpdStatus {
                        state: "running",
                        at,
                        target_ipd_mm: None,
                        message: Some("Measuring eyes...".into()),
                    },
                );
                self.phase = Phase::Sampling {
                    trigger_at: at,
                    pass: 1,
                    started: Instant::now(),
                    samples: Vec::with_capacity(MIN_SAMPLES),
                    last_sample_at: None,
                };
            }
        }

        match &mut self.phase {
            Phase::Idle => {}
            Phase::Settling {
                trigger_at,
                pass,
                until,
            } => {
                if let Some(eye) = tracking.eye.get() {
                    eye.touch();
                }
                if Instant::now() >= *until {
                    self.phase = Phase::Sampling {
                        trigger_at: *trigger_at,
                        pass: *pass,
                        started: Instant::now(),
                        samples: Vec::with_capacity(MIN_SAMPLES),
                        last_sample_at: None,
                    };
                }
            }
            Phase::Sampling {
                trigger_at,
                pass,
                started,
                samples,
                last_sample_at,
            } => {
                let Some(eye) = tracking.eye.get() else {
                    let at = *trigger_at;
                    self.phase = Phase::Idle;
                    set_status(
                        tracking,
                        AutoIpdStatus {
                            state: "failed",
                            at,
                            target_ipd_mm: None,
                            message: Some("Eye tracking is disabled".into()),
                        },
                    );
                    return;
                };
                eye.touch();
                if let Some(o) = eye.origins() {
                    if *last_sample_at != Some(o.at) {
                        *last_sample_at = Some(o.at);
                        samples.push(o.dx_mm);
                    }
                }
                let elapsed = started.elapsed();
                let enough = samples.len() >= MIN_SAMPLES && elapsed >= MIN_SAMPLE_WINDOW;
                let timed_out = elapsed >= SAMPLE_TIMEOUT;
                if !enough && !timed_out {
                    return;
                }

                let trigger_at = *trigger_at;
                let pass = *pass;
                let count = samples.len();
                let med_dx = if count >= MIN_FALLBACK_SAMPLES {
                    median(samples)
                } else {
                    None
                };
                let Some(med_dx) = med_dx else {
                    warn!("auto-IPD pass {pass}: timed out with only {count} binocular eye samples");
                    self.phase = Phase::Idle;
                    set_status(
                        tracking,
                        AutoIpdStatus {
                            state: "failed",
                            at: trigger_at,
                            target_ipd_mm: None,
                            message: Some(
                                "Could not detect both eyes \u{2014} put the headset on and look straight ahead".into(),
                            ),
                        },
                    );
                    return;
                };

                let Some(current_ipd) = tracking.ipd_meters().map(|m| m * 1000.0) else {
                    self.phase = Phase::Idle;
                    set_status(
                        tracking,
                        AutoIpdStatus {
                            state: "failed",
                            at: trigger_at,
                            target_ipd_mm: None,
                            message: Some("Headset IPD readout unavailable".into()),
                        },
                    );
                    return;
                };

                let ref_mm = reference_dx_mm();
                let target = compute_target_ipd(current_ipd, med_dx, ref_mm);
                let delta = (target - current_ipd).abs();
                info!(
                    "auto-IPD pass {pass}: current={current_ipd:.2} mm, median_dx={med_dx:.2} mm (n={count}, ref={ref_mm:.1} mm) -> target={target:.1} mm"
                );

                if delta >= MOVE_DEADBAND_MM {
                    match cmd.query(&SetIpd(target)) {
                        Ok(ack) => {
                            info!("auto-IPD pass {pass}: set IPD {target:.1} mm, ack {ack:02x?}");
                            *applied_ipd_mm = Some(target);
                        }
                        Err(e) => {
                            warn!("auto-IPD pass {pass}: set IPD {target:.1} mm failed: {e}");
                            self.phase = Phase::Idle;
                            set_status(
                                tracking,
                                AutoIpdStatus {
                                    state: "failed",
                                    at: trigger_at,
                                    target_ipd_mm: None,
                                    message: Some(format!("Motor command failed: {e}")),
                                },
                            );
                            return;
                        }
                    }
                }

                if pass == 1 && delta >= REFINE_THRESHOLD_MM && target > IPD_MIN_MM && target < IPD_MAX_MM {
                    self.phase = Phase::Settling {
                        trigger_at,
                        pass: 2,
                        until: Instant::now() + SETTLE_DURATION,
                    };
                } else {
                    self.phase = Phase::Idle;
                    set_status(
                        tracking,
                        AutoIpdStatus {
                            state: "done",
                            at: trigger_at,
                            target_ipd_mm: Some(target),
                            message: Some(format!("Adjusted to {target:.1} mm")),
                        },
                    );
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn median_odd_even_and_empty() {
        assert_eq!(median(&mut []), None);
        assert_eq!(median(&mut [55.2]), Some(55.2));
        assert_eq!(median(&mut [58.0, 54.0, 56.0]), Some(56.0));
        assert_eq!(median(&mut [58.0, 54.0, 55.0, 57.0]), Some(56.0));
    }

    #[test]
    fn target_ipd_calibration_and_clamping() {
        // Live calibration points measured for true user IPD = 64.3 mm:
        assert!((compute_target_ipd(60.0, 58.53, DEFAULT_REF_MM) - 63.7).abs() < 1e-4);
        assert!((compute_target_ipd(64.3, 54.76, DEFAULT_REF_MM) - 64.3).abs() < 1e-4);

        // Bounds clamped to 58.0..=72.0 mm:
        assert_eq!(compute_target_ipd(59.0, 50.0, DEFAULT_REF_MM), 58.0);
        assert_eq!(compute_target_ipd(70.0, 62.0, DEFAULT_REF_MM), 72.0);
    }
}
