use std::{env, fs, io};
use std::path::PathBuf;
use std::sync::LazyLock;

static CONFIG_DIR: LazyLock<PathBuf> = LazyLock::new(|| get_config_dir());
fn get_config_dir() -> PathBuf {
    env::var_os("XDG_CONFIG_HOME")
        .map(PathBuf::from)
        .filter(|path| path.is_absolute())
        .or_else(|| env::home_dir().map(|path| path.join(".config")))
        .unwrap()
        .join("pimax")
}

pub fn get_config_path(name: &str) -> PathBuf {
    CONFIG_DIR.join(name)
}
pub fn get_config_file(name: &str) -> Option<String> {
    fs::read(CONFIG_DIR.join(name))
        .ok()
        .map(String::from_utf8)
        .map(Result::ok)
        .unwrap_or(None)
}

pub fn write_config_file(name: &str, contents: &[u8]) -> io::Result<()> {
    fs::write(CONFIG_DIR.join(name), contents)
}
