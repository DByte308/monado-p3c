// Copyright 2026, UltraDev.
// SPDX-License-Identifier: BSL-1.0

//! Utilities for config files
//!
//! Example usage:
//! ```
//! let config = DriverConfig::new("my_driver")?;
//! let settings: Settings = config.load("config.json")?.unwrap_or_default();
//! config.save("calibration.json", &calibration)?;
//! ```

use crate::u_file_get_config_dir;
use std::ffi::{CStr, c_char};
use std::path::{Path, PathBuf};
use std::{fs, io};

/// Monado config directory, defaults to `~/.config/monado`
pub fn config_dir() -> io::Result<PathBuf> {
    let mut buf = [0 as c_char; 4096];
    let len = unsafe { u_file_get_config_dir(buf.as_mut_ptr(), buf.len()) };
    if len <= 0 || len as usize >= buf.len() {
        return Err(io::Error::new(io::ErrorKind::NotFound, "no config directory"));
    }
    let dir = unsafe { CStr::from_ptr(buf.as_ptr()) }
        .to_str()
        .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
    Ok(PathBuf::from(dir))
}

fn error_with_path(path: &Path, e: impl std::fmt::Display, kind: io::ErrorKind) -> io::Error {
    io::Error::new(kind, format!("{}: {e}", path.display()))
}

/// A driver's subdirectory in config_dir
/// e.g. `DriverConfig::new("my_driver")` => `~/.config/monado/my_driver`
#[derive(Debug, Clone)]
pub struct DriverConfig {
    dir: PathBuf,
}

impl DriverConfig {
    pub fn new(subdir: impl AsRef<Path>) -> io::Result<Self> {
        Ok(Self { dir: config_dir()?.join(subdir) })
    }

    pub fn dir(&self) -> &Path {
        &self.dir
    }

    pub fn path(&self, relative: impl AsRef<Path>) -> PathBuf {
        self.dir.join(relative)
    }

    pub fn read(&self, relative: impl AsRef<Path>) -> io::Result<String> {
        let path = self.path(relative);
        fs::read_to_string(&path).map_err(|e| error_with_path(&path, &e, e.kind()))
    }

    /// Write arbitrary bytes to the file at `relative`, creating missing parent directories.
    /// Returns the full path to the file.
    pub fn write(&self, relative: impl AsRef<Path>, contents: impl AsRef<[u8]>) -> io::Result<PathBuf> {
        let path = self.path(relative);
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent).map_err(|e| error_with_path(parent, &e, e.kind()))?;
        }
        fs::write(&path, contents).map_err(|e| error_with_path(&path, &e, e.kind()))?;
        Ok(path)
    }

    /// Load a JSON config file, returns Ok(None) when the file does not exist.
    /// Parse errors are mapped to `ErrorKind::InvalidData`
    #[cfg(feature = "serde")]
    pub fn load<T: serde::de::DeserializeOwned>(&self, relative: impl AsRef<Path>) -> io::Result<Option<T>> {
        let json = match self.read(&relative) {
            Ok(json) => json,
            Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(None),
            Err(e) => return Err(e),
        };
        serde_json::from_str(&json)
            .map(Some)
            .map_err(|e| error_with_path(&self.path(relative), e, io::ErrorKind::InvalidData))
    }

    /// Save a JSON config file, pretty-printed.
    /// Returns the full path to the file.
    #[cfg(feature = "serde")]
    pub fn save<T: serde::Serialize + ?Sized>(&self, relative: impl AsRef<Path>, value: &T) -> io::Result<PathBuf> {
        let json = serde_json::to_string_pretty(value).map_err(io::Error::other)?;
        self.write(relative, json)
    }
}
