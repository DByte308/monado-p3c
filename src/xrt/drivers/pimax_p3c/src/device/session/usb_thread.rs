use super::command::CommandSession;
use super::log::LogSession;
use super::status::StatusSession;
use super::{video, Interfaces};
use crate::device::tracking::Tracking;

use std::sync::atomic::AtomicBool;
use std::sync::mpsc::SyncSender;
use std::sync::Arc;
use std::thread;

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
        imu_1khz,
        imu_500hz,
        mcu_log,
        panel_log,
    } = interfaces;
    let status_thread = thread::spawn({
        let (tracking, stop) = (tracking.clone(), stop.clone());
        move || {
            let mut status = StatusSession::new(imu_1khz, imu_500hz, tracking, stop);
            if let Err(e) = status.run() {
                eprintln!("[pimax] status streams dropped, restart Monado to reconnect: {e}");
            }
        }
    });

    let log_thread = LogSession::new(mcu_log, panel_log, stop.clone()).map(|mut logs| {
        thread::spawn(move || {
            if let Err(e) = logs.run() {
                eprintln!("[pimax] log streams dropped: {e}");
            }
        })
    });

    let mut session = CommandSession::new(cmd, tracking, stop);
    if want_calibration {
        let _ = events.send(Event::Calibration(session.read_calibration()));
    }
    if let Err(e) = session.apply_camera_settings_now() {
        eprintln!("[pimax] camera settings failed: {e}");
    }
    if let Err(e) = session.start_video(video::refresh_hz()) {
        eprintln!("[pimax] video bring-up failed: {e}");
    }
    if let Err(e) = session.activate_eye_tracker() {
        eprintln!("[pimax] eye tracking enable failed {e}")
    }
    let _ = events.send(Event::DisplayReady);
    if let Err(e) = session.run() {
        eprintln!("[pimax] device dropped, restart Monado to reconnect: {e}");
    }
    let _ = status_thread.join();
    if let Some(log_thread) = log_thread {
        let _ = log_thread.join();
    }
}
