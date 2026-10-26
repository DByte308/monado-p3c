use super::command::CommandSession;
use super::log::LogSession;
use super::status::StatusSession;
use super::{Interfaces, video};
use crate::device::tracking::Tracking;

use std::sync::Arc;
use std::sync::atomic::AtomicBool;
use std::sync::mpsc::SyncSender;
use std::thread;
use pimax_protocol::status::imu::{CONTROLLER_FORMAT, HMD_FORMAT};

pub enum Event {
    Calibration(Option<String>),
    DisplayReady,
}

pub fn run_usb_thread(
    interfaces: Interfaces,
    tracking: Arc<Tracking>,
    stop: Arc<AtomicBool>,
    events: SyncSender<Event>,
    want_calibration: bool,
) {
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
                eprintln!("[pimax] log streams dropped: {e}");
            }
        })
    });

    let mut session = CommandSession::new(cmd, tracking.clone(), stop.clone());
    if want_calibration {
        let _ = events.send(Event::Calibration(session.read_calibration()));
    }
    if let Err(e) = session.start_video(video::refresh_hz()) {
        eprintln!("[pimax] video bring-up failed: {e}");
    }
    if let Err(e) = session.activate_eye_tracker() {
        eprintln!("[pimax] eye tracking enable failed {e}")
    }
    let (hmd, controller_left, controller_right) = session.read_imu_config()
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
                eprintln!("[pimax] status streams dropped, restart Monado to reconnect: {e}");
            }
        }
    });

    let _ = events.send(Event::DisplayReady);
    if let Err(e) = session.run() {
        eprintln!("[pimax] device dropped, restart Monado to reconnect: {e}");
    }
    let _ = status_thread.join();
    if let Some(log_thread) = log_thread {
        let _ = log_thread.join();
    }
}
