use crate::xrt::u_file_get_config_dir;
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

pub fn write(relative: impl AsRef<Path>, contents: &[u8]) -> io::Result<()> {
    let path = path(relative)?;
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent).map_err(|e| with_path(parent, e))?;
    }
    fs::write(&path, contents).map_err(|e| with_path(&path, e))
}
