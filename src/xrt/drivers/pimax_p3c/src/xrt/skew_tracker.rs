use monado_sys::{
    m_clock_windowed_skew_tracker, m_clock_windowed_skew_tracker_alloc, m_clock_windowed_skew_tracker_destroy,
    m_clock_windowed_skew_tracker_push, m_clock_windowed_skew_tracker_to_local,
};
use std::ptr::NonNull;

pub struct SkewTracker(NonNull<m_clock_windowed_skew_tracker>);
unsafe impl Send for SkewTracker {}

impl SkewTracker {
    pub fn new(window_samples: usize) -> Self {
        let tracker = unsafe { m_clock_windowed_skew_tracker_alloc(window_samples) };
        Self(NonNull::new(tracker).expect("m_clock_windowed_skew_tracker_alloc failed"))
    }

    pub fn observe(&mut self, device_ns: i64, host_ns: i64) -> i64 {
        unsafe { m_clock_windowed_skew_tracker_push(self.0.as_ptr(), host_ns, device_ns) };
        self.to_host(device_ns).unwrap_or(host_ns)
    }

    pub fn to_host(&mut self, device_ns: i64) -> Option<i64> {
        let mut host_ns = 0;
        unsafe { m_clock_windowed_skew_tracker_to_local(self.0.as_ptr(), device_ns, &mut host_ns) }
            .then_some(host_ns)
    }
}

impl Drop for SkewTracker {
    fn drop(&mut self) {
        unsafe { m_clock_windowed_skew_tracker_destroy(self.0.as_ptr()) };
    }
}
