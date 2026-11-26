//! Options that can change while the service runs.
//!
//! Envision writes `$XDG_RUNTIME_DIR/pimax-p3c/settings.json` (`{"NAME": "value" | null}`) when one of these options
//! changes. A file older than this service process is ignored, so a stale file from an earlier session never
//! overrides the environment the service was started with; an edit made while the service was starting up (after its
//! environment was fixed) still counts. A key in the file wins over the environment; `null`
//! means "unset" (driver default). Keys not in the file come from the environment.

use std::collections::HashMap;
use std::sync::{LazyLock, Mutex, OnceLock};
use std::time::{Duration, Instant, SystemTime};

const CHECK_EVERY: Duration = Duration::from_millis(250);

struct State {
    last_check: Option<Instant>,
    mtime: Option<SystemTime>,
    map: HashMap<String, Option<String>>,
    generation: u64,
}

static STATE: LazyLock<Mutex<State>> =
    LazyLock::new(|| Mutex::new(State { last_check: None, mtime: None, map: HashMap::new(), generation: 0 }));

/// Start time of this process (from /proc: start ticks after boot vs uptime; /proc uses USER_HZ = 100).
fn process_start() -> Option<SystemTime> {
    let stat = std::fs::read_to_string("/proc/self/stat").ok()?;
    // Field 22 (starttime), counted after the ")" that ends the command name.
    let start_ticks: f64 = stat.rsplit_once(')')?.1.split_whitespace().nth(19)?.parse().ok()?;
    let uptime: f64 = std::fs::read_to_string("/proc/uptime").ok()?.split_whitespace().next()?.parse().ok()?;
    let age = (uptime - start_ticks / 100.0).max(0.0);
    SystemTime::now().checked_sub(Duration::from_secs_f64(age))
}

fn process_started() -> SystemTime {
    static T: OnceLock<SystemTime> = OnceLock::new();
    *T.get_or_init(|| process_start().unwrap_or_else(SystemTime::now))
}

fn started() -> SystemTime {
    // 100 ms margin for the 10 ms /proc tick resolution; small enough not to pick up a prior session's file.
    process_started().checked_sub(Duration::from_millis(100)).unwrap_or(SystemTime::UNIX_EPOCH)
}

/// Call once at driver start-up.
pub fn init() {
    started();
}

fn path() -> Option<std::path::PathBuf> {
    std::env::var_os("XDG_RUNTIME_DIR")
        .filter(|d| !d.is_empty())
        .map(|d| std::path::PathBuf::from(d).join("pimax-p3c/settings.json"))
}

fn refresh(st: &mut State) {
    let now = Instant::now();
    if st.last_check.is_some_and(|t| now.duration_since(t) < CHECK_EVERY) {
        return;
    }
    st.last_check = Some(now);
    let Some(p) = path() else { return };
    let Ok(mtime) = std::fs::metadata(&p).and_then(|m| m.modified()) else { return };
    if mtime < started() || st.mtime == Some(mtime) {
        return;
    }
    let parsed: Option<HashMap<String, Option<String>>> =
        std::fs::read(&p).ok().and_then(|b| serde_json::from_slice(&b).ok());
    match parsed {
        Some(map) => {
            st.mtime = Some(mtime);
            if map != st.map {
                info!("live settings: {map:?}");
                st.map = map;
                st.generation += 1;
            }
        }
        None => warn!("live settings: could not parse {}", p.display()),
    }
}

/// Bumped every time the live values change; lets callers cache parsed values.
pub fn generation() -> u64 {
    let mut st = STATE.lock().unwrap();
    refresh(&mut st);
    st.generation
}

/// Value of `name` from the live file only (no environment fallback): for one-shot requests that must never come
/// from a stored setting.
pub fn get_live_only(name: &str) -> Option<String> {
    let mut st = STATE.lock().unwrap();
    refresh(&mut st);
    st.map.get(name).cloned().flatten().filter(|v| !v.is_empty())
}

/// This process's start time in Unix milliseconds.
pub fn process_started_ms() -> u64 {
    process_started().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_millis() as u64).unwrap_or(0)
}

/// Current value of `name`: the live file if it has the key, else the environment.
pub fn get_str(name: &str) -> Option<String> {
    let mut st = STATE.lock().unwrap();
    refresh(&mut st);
    match st.map.get(name) {
        Some(v) => v.clone().filter(|v| !v.is_empty()),
        None => crate::util::option_str(name),
    }
}

/// Integer option (like debug_get_num_option: unparsable = default).
pub fn get_num(name: &str, default: i64) -> i64 {
    get_str(name).and_then(|v| v.trim().parse::<f64>().ok()).map(|v| v as i64).unwrap_or(default)
}
