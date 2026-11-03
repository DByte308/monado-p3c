use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;

pub struct UsbThreads {
    pub(super) stop: Arc<AtomicBool>,
    pub(super) log_thread: Option<JoinHandle<()>>,
    pub(super) status_thread: JoinHandle<()>,
    pub(super) usb_thread: JoinHandle<()>,
}

impl UsbThreads {
    pub fn stop(self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(log_thread) = self.log_thread {
            log_thread.join().ok();
        }
        self.status_thread.join().ok();
        self.usb_thread.join().ok();
    }
}
