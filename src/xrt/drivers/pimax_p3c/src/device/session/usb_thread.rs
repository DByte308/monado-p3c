use super::command::CommandSession;
use super::log::LogSession;
use super::status::StatusSession;
use super::{Interfaces, video};
use crate::device::tracking::Tracking;

use pimax_protocol::status::imu::{CONTROLLER_FORMAT, HMD_FORMAT};
use std::sync::Arc;
use std::sync::atomic::AtomicBool;
use std::thread;
use std::thread::JoinHandle;

pub struct RunUsbThreadReturn {
    pub usb_threads: UsbThreads,
    pub calibration: Option<String>,
}

pub struct UsbThreads {
    log_thread: Option<JoinHandle<()>>,
    status_thread: JoinHandle<()>,
    usb_thread: JoinHandle<()>,
}

impl UsbThreads {
    pub fn join(self) {
        if let Some(log_thread) = self.log_thread {
            log_thread.join().ok();
        }
        self.status_thread.join().ok();
        self.usb_thread.join().ok();
    }
}

pub fn run_usb_thread(
    interfaces: Interfaces,
    tracking: Arc<Tracking>,
    stop: Arc<AtomicBool>,
    want_calibration: bool,
) -> RunUsbThreadReturn {
    let Interfaces {
        cmd,
        mut hmd_status_stream,
        mut controller_status_stream,
        mcu_log,
        panel_log,
    } = interfaces;

    let log_thread = LogSession::new(mcu_log, panel_log, stop.clone()).map(|mut logs| {
        thread::spawn(move || {
            if let Err(e) = logs.run() {
                warn!("log streams dropped: {e}");
            }
        })
    });

    let mut session = CommandSession::new(cmd, tracking.clone(), stop.clone());
    let calibration = want_calibration
        .then(|| session.read_calibration())
        .flatten();
    if let Err(e) = session.start_video(video::refresh_hz()) {
        error!("video bring-up failed: {e}");
    }
    if let Err(e) = session.activate_eye_tracker() {
        warn!("eye tracking enable failed {e}")
    }
    let (hmd, controller_left, controller_right) =
        session
            .read_imu_config()
            .unwrap_or((HMD_FORMAT, CONTROLLER_FORMAT, CONTROLLER_FORMAT));
    hmd_status_stream.set_format(hmd);
    controller_status_stream
        .as_mut()
        .map(|s| s.set_format(controller_left, controller_right));

    let status_thread = thread::spawn({
        let (tracking, stop) = (tracking.clone(), stop.clone());
        move || {
            let mut status =
                StatusSession::new(hmd_status_stream, controller_status_stream, tracking, stop);
            if let Err(e) = status.run() {
                error!("status streams dropped, restart Monado to reconnect: {e}");
            }
        }
    });

    let usb_thread = thread::spawn(move || {
        if let Err(e) = session.run() {
            error!("device dropped, restart Monado to reconnect: {e}");
        }
    });

    let threads = UsbThreads { log_thread, status_thread, usb_thread };

    RunUsbThreadReturn {
        usb_threads: threads,
        calibration,
    }
}
