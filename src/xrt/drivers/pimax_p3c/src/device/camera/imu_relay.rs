use crate::device::tracking::Tracking;
use crate::util::now_ns;

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

const BACKLOG: Duration = Duration::from_millis(200);
const WAIT: Duration = Duration::from_millis(100);

pub fn run_imu_thread(tracking: Arc<Tracking>, stop: Arc<AtomicBool>) {
    let Some(slam) = tracking.slam.get() else { return };
    let cutoff_ns = now_ns() - BACKLOG.as_nanos() as i64;
    while !stop.load(Ordering::Relaxed) {
        for r in tracking.take_imu(WAIT) {
            if stop.load(Ordering::Relaxed) {
                return;
            }
            if r.timestamp_ns >= cutoff_ns {
                slam.push_imu(r);
            }
        }
    }
}
