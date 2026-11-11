use pimax_protocol::HidTransport;
use std::io;
use std::ptr::NonNull;
use monado_sys::{os_hid_destroy, os_hid_device, os_hid_read, os_hid_write};

pub struct OsHid(NonNull<os_hid_device>);

// hidraw is a plain file descriptor, and each interface is only ever used by one thread at a
// time.
unsafe impl Send for OsHid {}

impl OsHid {
    /// # Safety
    /// `dev` must be null or a valid `os_hid_device` that nothing else will use or destroy.
    pub unsafe fn from_raw(dev: *mut os_hid_device) -> Option<Self> {
        NonNull::new(dev).map(Self)
    }
}

fn check(ret: i32) -> io::Result<usize> {
    usize::try_from(ret).map_err(|_| io::Error::last_os_error())
}

impl HidTransport for OsHid {
    fn write(&self, buf: &[u8]) -> io::Result<usize> {
        check(unsafe { os_hid_write(self.0.as_ptr(), buf.as_ptr(), buf.len()) })
    }

    fn read(&self, buf: &mut [u8], timeout_ms: i32) -> io::Result<usize> {
        check(unsafe { os_hid_read(self.0.as_ptr(), buf.as_mut_ptr(), buf.len(), timeout_ms) })
    }
}

impl Drop for OsHid {
    fn drop(&mut self) {
        unsafe { os_hid_destroy(self.0.as_ptr()) };
    }
}
