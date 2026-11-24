use monado_sys::u_file_get_config_dir;
use std::ffi::{CStr, c_char};
use std::path::{Path, PathBuf};
use std::sync::LazyLock;
use std::{fs, io};

const SUBDIR: &str = "pimax_p3c";

static CONFIG_DIR: LazyLock<Option<PathBuf>> = LazyLock::new(|| {
    let mut buf = [0 as c_char; 4096];
    let len = unsafe { u_file_get_config_dir(buf.as_mut_ptr(), buf.len()) };
    if len <= 0 || len as usize >= buf.len() {
        return None;
    }
    let dir = unsafe { CStr::from_ptr(buf.as_ptr()) }.to_str().ok()?;
    Some(Path::new(dir).join(SUBDIR))
});

pub fn path(relative: impl AsRef<Path>) -> io::Result<PathBuf> {
    CONFIG_DIR
        .as_ref()
        .map(|dir| dir.join(relative))
        .ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, "no config directory"))
}

fn with_path(path: &Path, e: io::Error) -> io::Error {
    io::Error::new(e.kind(), format!("{}: {e}", path.display()))
}

pub fn read(relative: impl AsRef<Path>) -> io::Result<String> {
    let path = path(relative)?;
    fs::read_to_string(&path).map_err(|e| with_path(&path, e))
}

/// Writes through a temporary file and a rename, so a reader never sees a half-written file.
pub fn write(relative: impl AsRef<Path>, contents: &[u8]) -> io::Result<()> {
    let path = path(relative)?;
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent).map_err(|e| with_path(parent, e))?;
    }
    let mut tmp = path.clone().into_os_string();
    tmp.push(format!(".tmp{}", std::process::id()));
    let tmp = PathBuf::from(tmp);
    fs::write(&tmp, contents).map_err(|e| with_path(&tmp, e))?;
    fs::rename(&tmp, &path).map_err(|e| {
        let _ = fs::remove_file(&tmp);
        with_path(&path, e)
    })
}

/// `<dir>/<serial>.<ext>` for a per-headset file, or None when the serial (raw bytes from the device) is empty or
/// has characters that do not belong in a file name; nothing is stored for such a headset then.
pub fn per_headset_file(dir: &str, serial: &str, ext: &str) -> Option<String> {
    let ok = !serial.is_empty()
        && serial.len() <= 64
        && serial.chars().all(|c| c.is_ascii_alphanumeric() || c == '-' || c == '_');
    if !ok {
        static WARNED: std::sync::Once = std::sync::Once::new();
        WARNED.call_once(|| warn!("headset serial {serial:?} is not usable as a file name; nothing is stored for it"));
    }
    ok.then(|| format!("{dir}/{serial}.{ext}"))
}
