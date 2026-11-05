use crate::xrt::{debug_get_log_option, u_log, u_logging_level};
use std::ffi::CString;
use std::sync::LazyLock;

pub use crate::xrt::u_logging_level as Level;

static LEVEL: LazyLock<u_logging_level> = LazyLock::new(|| unsafe {
    debug_get_log_option(c"PIMAX_LOG".as_ptr(), u_logging_level::U_LOGGING_INFO)
});

pub fn enabled(level: u_logging_level) -> bool {
    level.0 >= LEVEL.0
}

pub fn write(file: &str, line: u32, func: &str, level: u_logging_level, msg: String) {
    let c = |s: String| CString::new(s.replace('\0', "")).unwrap_or_default();
    let (file, func, msg) = (c(file.into()), c(func.into()), c(msg));
    unsafe { u_log(file.as_ptr(), line as i32, func.as_ptr(), level, c"%s".as_ptr(), msg.as_ptr()) };
}

macro_rules! log_at {
    ($level:ident, $($arg:tt)*) => {
        if $crate::logging::enabled($crate::logging::Level::$level) {
            $crate::logging::write(
                file!(),
                line!(),
                module_path!(),
                $crate::logging::Level::$level,
                format!($($arg)*),
            );
        }
    };
}

macro_rules! error { ($($arg:tt)*) => { log_at!(U_LOGGING_ERROR, $($arg)*) }; }
macro_rules! warn { ($($arg:tt)*) => { log_at!(U_LOGGING_WARN, $($arg)*) }; }
macro_rules! info { ($($arg:tt)*) => { log_at!(U_LOGGING_INFO, $($arg)*) }; }
macro_rules! debug { ($($arg:tt)*) => { log_at!(U_LOGGING_DEBUG, $($arg)*) }; }
macro_rules! trace { ($($arg:tt)*) => { log_at!(U_LOGGING_TRACE, $($arg)*) }; }
