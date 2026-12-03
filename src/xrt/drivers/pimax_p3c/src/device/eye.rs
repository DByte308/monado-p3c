//! Eye tracking: Tobii EyeChip (USB 2104:0220 VR4 / 2104:0561 XR5) speaking Tobii TTP over bulk endpoints.
//!
//! The headset powers the chip and starts its cameras/illuminators through the vendor HID commands in
//! `session::extras` (CmdEyeTrackEnable + the Vision "opt 05" bring-up).  This module only reads the chip:
//! vendor control transfers, TTP hello, subscribe to stream 1289 (0x509, combined gaze, ~120 Hz).
//! Wire format derived from observation; see docs/ROADMAP.md in the pimax-linux project.

use rusb::{Context, DeviceHandle, UsbContext};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

const VID: u16 = 0x2104;
/// Crystal Super (`0x0220`) and Dream Air SE (`0x0561`).
const PIDS: &[u16] = &[0x0220, 0x0561];
const EP_IN: u8 = 0x83;
const EP_OUT: u8 = 0x05;
const STREAM_GAZE: u16 = 1289;
const STREAM_EYES: u16 = 1285;
const OP_HELLO: u32 = 0x3E8;
const OP_SUBSCRIBE: u32 = 0x4C4;
const OP_UNSUBSCRIBE: u32 = 0x4CE;
const HELLO: [u8; 47] = [
    0, 0, 0x17, 0, 0, 0, 0x28, 0, 0, 0, 9, 0, 1, 0, 0, 0, 1, 0, 1, 0, 1, 0, 2, 0, 1, 0, 3, 0, 1, 0, 4, 0, 1, 0, 5, 0, 1, 0, 6,
    0, 1, 0, 7, 0, 1, 0, 8,
];
/// A sample older than this is reported as "no gaze".
const STALE: Duration = Duration::from_millis(250);

/// Saccade-preserving jitter deadzone + exponential low-pass filter run inside the monotonic 120 Hz USB reader.
/// Defaults match Pimax Play's `pi_server` config (`enable_eye_tracking_low_pass_filter = 1`,
/// `eye_tracking_low_pass_alpha = 0.35`, `eye_tracking_jitter_deadzone = 0.005`), with fast saccades (>= ~5 deg)
/// passing straight through.
struct GazeFilter {
    enabled: bool,
    alpha: f32,
    deadzone: f32,
    prev: Option<([f32; 3], Instant)>,
}

impl GazeFilter {
    fn new(enabled: bool, alpha: f32, deadzone: f32) -> Self {
        Self {
            enabled,
            alpha: alpha.clamp(0.05, 1.0),
            deadzone: deadzone.clamp(0.0, 0.1),
            prev: None,
        }
    }

    fn from_env() -> Self {
        let enabled = crate::util::option_bool("PIMAX_EYE_FILTER", true);
        let env_f32 = |k: &str, default: f32| {
            std::env::var(k)
                .ok()
                .and_then(|s| s.trim().parse::<f32>().ok())
                .filter(|v| v.is_finite())
                .unwrap_or(default)
        };
        let alpha = env_f32("PIMAX_EYE_FILTER_ALPHA", 0.35);
        let deadzone = env_f32("PIMAX_EYE_FILTER_DEADZONE", 0.005);
        info!("eye tracking: gaze filter={} (alpha={:.2}, deadzone={:.4})", if enabled { "on" } else { "off" }, alpha.clamp(0.05, 1.0), deadzone.clamp(0.0, 0.1));
        Self::new(enabled, alpha, deadzone)
    }

    fn update(&mut self, dir: [f32; 3], now: Instant) -> [f32; 3] {
        if !self.enabled || !dir.iter().all(|v| v.is_finite()) {
            self.prev = None;
            return dir;
        }
        let len = (dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]).sqrt();
        if len < 1e-6 {
            self.prev = None;
            return dir;
        }
        let dir = [dir[0] / len, dir[1] / len, dir[2] / len];

        let Some((prev, last_at)) = self.prev else {
            self.prev = Some((dir, now));
            return dir;
        };
        if now.saturating_duration_since(last_at) > Duration::from_millis(100) {
            self.prev = Some((dir, now));
            return dir;
        }

        let dx = dir[0] - prev[0];
        let dy = dir[1] - prev[1];
        let dz = dir[2] - prev[2];
        let dist = (dx * dx + dy * dy + dz * dz).sqrt();
        if dist <= self.deadzone {
            self.prev = Some((prev, now));
            return prev;
        }
        // Pass fast saccades (~5 deg = 0.087 rad chord) straight through without lag.
        if dist >= 0.087 {
            self.prev = Some((dir, now));
            return dir;
        }

        let mut out = [
            prev[0] + self.alpha * dx,
            prev[1] + self.alpha * dy,
            prev[2] + self.alpha * dz,
        ];
        let olen = (out[0] * out[0] + out[1] * out[1] + out[2] * out[2]).sqrt();
        if olen > 1e-6 {
            out = [out[0] / olen, out[1] / olen, out[2] / olen];
        } else {
            out = dir;
        }
        self.prev = Some((out, now));
        out
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Gaze {
    /// Combined gaze direction, chip frame: x right, y up, z forward (unit length).
    pub dir: [f32; 3],
    pub at: Instant,
}

#[derive(Clone, Copy, Debug)]
pub struct EyeOrigins {
    pub left: [f32; 3],
    pub right: [f32; 3],
    pub dx_mm: f32,
    pub at: Instant,
}

pub struct EyeTracker {
    latest: Mutex<Option<Gaze>>,
    latest_origins: Mutex<Option<EyeOrigins>>,
    want: AtomicBool,
    touched: Mutex<Option<Instant>>,
    stop: AtomicBool,
    thread: Mutex<Option<JoinHandle<()>>>,
}

impl EyeTracker {
    pub fn start() -> Arc<Self> {
        let me = Arc::new(Self {
            latest: Mutex::new(None),
            latest_origins: Mutex::new(None),
            want: AtomicBool::new(false),
            touched: Mutex::new(None),
            stop: AtomicBool::new(false),
            thread: Mutex::new(None),
        });
        let worker = me.clone();
        let handle = thread::Builder::new().name("pimax-eye".into()).spawn(move || worker.run()).ok();
        *me.thread.lock().unwrap() = handle;
        me
    }

    /// xrt_device::begin_feature / end_feature.
    pub fn set_enabled(&self, on: bool) {
        self.want.store(on, Ordering::Relaxed);
        if !on {
            *self.latest.lock().unwrap() = None;
            *self.latest_origins.lock().unwrap() = None;
        }
    }

    /// Foveation (quad views) asks for gaze every frame instead of via begin_feature; stays on 2 s after the last ask.
    pub fn touch(&self) {
        *self.touched.lock().unwrap() = Some(Instant::now());
    }

    fn wanted(&self) -> bool {
        self.want.load(Ordering::Relaxed) || self.touched.lock().unwrap().is_some_and(|t| t.elapsed() < Duration::from_secs(2))
    }

    pub fn gaze(&self) -> Option<Gaze> {
        let g = (*self.latest.lock().unwrap())?;
        (g.at.elapsed() < STALE).then_some(g)
    }

    pub fn origins(&self) -> Option<EyeOrigins> {
        let o = (*self.latest_origins.lock().unwrap())?;
        (o.at.elapsed() < STALE).then_some(o)
    }

    pub fn shutdown(&self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.lock().unwrap().take() {
            let _ = t.join();
        }
    }

    fn run(&self) {
        let Ok(ctx) = Context::new() else {
            warn!("eye tracking: libusb init failed");
            return;
        };
        let mut warned = false;
        while !self.stop.load(Ordering::Relaxed) {
            if !self.wanted() {
                thread::sleep(Duration::from_millis(100));
                continue;
            }
            match open_chip(&ctx) {
                Some((h, pid)) => {
                    warned = false;
                    info!("eye tracking: opened EyeChip {VID:04x}:{pid:04x}");
                    if let Err(e) = self.stream(&h) {
                        warn!("eye tracking: stream ended: {e}");
                    }
                    let _ = h.release_interface(0);
                }
                None => {
                    if !warned {
                        warn!(
                            "eye tracking: Tobii EyeChip ({VID:04x}:0220 / {VID:04x}:0561) not found or not accessible (udev rule?), retrying"
                        );
                        warned = true;
                    }
                }
            }
            thread::sleep(Duration::from_secs(1));
        }
    }

    fn stream(&self, h: &DeviceHandle<Context>) -> Result<(), String> {
        let t = Duration::from_millis(1500);
        let e = |what: &str, r: rusb::Error| format!("{what}: {r}");
        let mut buf = vec![0u8; 512];
        h.read_control(0xC1, 48, 0, 0, &mut buf, t).map_err(|r| e("info", r))?;
        h.read_control(0xC1, 70, 1, 0, &mut buf[..8], t).map_err(|r| e("counter", r))?;
        h.write_control(0x41, 65, 0, 0, &[], t).map_err(|r| e("session", r))?;
        thread::sleep(Duration::from_millis(200));

        let mut seq = 0u32;
        let mut pending = Vec::new();
        request(h, &mut seq, &mut pending, OP_HELLO, &HELLO)?;
        let sub = stream_payload(STREAM_GAZE);
        request(h, &mut seq, &mut pending, OP_SUBSCRIBE, &sub)?;
        let sub2 = stream_payload(STREAM_EYES);
        request(h, &mut seq, &mut pending, OP_SUBSCRIBE, &sub2)?;
        info!("eye tracking: streaming gaze from EyeChip");
        let mut gaze_filter = GazeFilter::from_env();
        let mut last_ok = Instant::now();
        let mut combined: Option<([f32; 3], Instant)> = None;
        let mut eyes: [Option<[f32; 3]>; 2] = [None, None];
        // Once-per-5-s statistics: messages per stream, how many gave a usable gaze, last combined state.
        let (mut n_gaze, mut n_eyes, mut ok_gaze, mut ok_eyes, mut n_out) = (0u32, 0u32, 0u32, 0u32, 0u32);
        let mut last_state: Option<u32> = None;
        let mut last_origins: ([Option<[f32; 3]>; 2], Option<f32>) = ([None, None], None);
        let mut stats_at = Instant::now();
        let mut origin_log_at = Instant::now();
        let result = loop {
            if stats_at.elapsed() > Duration::from_secs(5) {
                debug!(
                    "eye tracking: 5 s: combined {ok_gaze}/{n_gaze} usable (last state {last_state:?}), per-eye {ok_eyes}/{n_eyes}, gaze out {n_out}"
                );
                (n_gaze, n_eyes, ok_gaze, ok_eyes, n_out) = (0, 0, 0, 0, 0);
                stats_at = Instant::now();
            }
            if origin_log_at.elapsed() > Duration::from_secs(2) {
                if let ([Some(l), Some(r)], c29) = last_origins {
                    let dx = l[0] - r[0];
                    let dy = l[1] - r[1];
                    let dz = l[2] - r[2];
                    let dist = (dx * dx + dy * dy + dz * dz).sqrt();
                    debug!(
                        "eye origins (mm): L [{:.2}, {:.2}, {:.2}] R [{:.2}, {:.2}, {:.2}] | dist_3d={dist:.2} dx={dx:.2} col29={c29:?}",
                        l[0], l[1], l[2], r[0], r[1], r[2],
                    );
                }
                origin_log_at = Instant::now();
            }
            if self.stop.load(Ordering::Relaxed) || !self.wanted() {
                break Ok(());
            }
            match next_message(h, &mut pending, Duration::from_millis(200)) {
                Ok(Some(m)) if m.magic == 0x53 => {
                    last_ok = Instant::now();
                    let cols = parse_cols(&m.payload);
                    if m.op == STREAM_GAZE as u32 {
                        n_gaze += 1;
                        last_state = col(&cols, 2).and_then(|c| match c.first() {
                            Some(Val::U2(s)) => Some(*s),
                            _ => None,
                        });
                        combined = combined_gaze(&cols).map(|d| (d, Instant::now()));
                        ok_gaze += combined.is_some() as u32;
                    } else if m.op == STREAM_EYES as u32 {
                        n_eyes += 1;
                        eyes = eyes_gaze(&cols);
                        ok_eyes += eyes.iter().any(|e| e.is_some()) as u32;
                        last_origins = eyes_origins(&cols);
                        if let ([Some(l), Some(r)], _) = last_origins {
                            let dx = l[0] - r[0];
                            if dx.is_finite() && (35.0..=85.0).contains(&dx) {
                                *self.latest_origins.lock().unwrap() = Some(EyeOrigins {
                                    left: l,
                                    right: r,
                                    dx_mm: dx,
                                    at: Instant::now(),
                                });
                            }
                        }
                    }
                    // Prefer the combined gaze; else the mean of whichever eyes the chip tracks right now.
                    let dir = combined.filter(|(_, t)| t.elapsed() < Duration::from_millis(60)).map(|(d, _)| d).or_else(|| mean_dir(&eyes));
                    n_out += dir.is_some() as u32;
                    let now = Instant::now();
                    *self.latest.lock().unwrap() = dir.map(|dir| Gaze { dir: gaze_filter.update(dir, now), at: now });
                }
                Ok(_) => {
                    if last_ok.elapsed() > Duration::from_secs(3) {
                        break Err("no data for 3 s".to_string());
                    }
                }
                Err(err) => break Err(err),
            }
        };
        // Best effort; the chip keeps running if this fails.
        for sid in [STREAM_GAZE, STREAM_EYES] {
            let _ = send(h, &mut seq, OP_UNSUBSCRIBE, &stream_payload(sid));
        }
        result
    }
}

fn open_chip(ctx: &Context) -> Option<(DeviceHandle<Context>, u16)> {
    for &pid in PIDS {
        if let Some(h) = ctx.open_device_with_vid_pid(VID, pid) {
            let _ = h.set_auto_detach_kernel_driver(true);
            if h.claim_interface(0).is_ok() {
                return Some((h, pid));
            }
        }
    }
    let list = ctx.devices().ok()?;
    for dev in list.iter() {
        let Ok(desc) = dev.device_descriptor() else { continue };
        if desc.vendor_id() != VID {
            continue;
        }
        let Ok(h) = dev.open() else { continue };
        let is_eyechip = h
            .read_product_string_ascii(&desc)
            .is_ok_and(|s| s.to_ascii_lowercase().contains("eyechip"));
        if !is_eyechip {
            continue;
        }
        let _ = h.set_auto_detach_kernel_driver(true);
        if h.claim_interface(0).is_ok() {
            return Some((h, desc.product_id()));
        }
    }
    None
}

fn stream_payload(sid: u16) -> [u8; 20] {
    let mut p = [0, 0, 2, 0, 0, 0, 4, 0, 0, 0, 0, 0x17, 0, 0, 0, 4, 0, 0, 0, 0];
    p[9] = (sid >> 8) as u8;
    p[10] = (sid & 255) as u8;
    p
}

fn send(h: &DeviceHandle<Context>, seq: &mut u32, op: u32, payload: &[u8]) -> Result<u32, String> {
    *seq += 1;
    let ttp_len = 24 + payload.len() as u32;
    let mut f = Vec::with_capacity(8 + ttp_len as usize);
    f.extend_from_slice(&[0, 0, 0, 0]);
    f.extend_from_slice(&ttp_len.to_le_bytes());
    for v in [0x51u32, *seq, 0, op, 0, payload.len() as u32] {
        f.extend_from_slice(&v.to_be_bytes());
    }
    f.extend_from_slice(payload);
    h.write_bulk(EP_OUT, &f, Duration::from_millis(2000)).map_err(|r| format!("write: {r}"))?;
    Ok(*seq)
}

struct Message {
    magic: u32,
    seq: u32,
    op: u32,
    payload: Vec<u8>,
}

fn next_message(h: &DeviceHandle<Context>, pending: &mut Vec<u8>, wait: Duration) -> Result<Option<Message>, String> {
    let mut chunk = vec![0u8; 16384];
    for _ in 0..2 {
        if pending.len() >= 8 {
            let n = u32::from_le_bytes(pending[4..8].try_into().unwrap()) as usize;
            if n < 24 || n > 1 << 20 {
                pending.clear();
                return Err("bad TTP length".into());
            }
            if pending.len() >= n {
                let be = |o: usize| u32::from_be_bytes(pending[o..o + 4].try_into().unwrap());
                let (magic, seq, op, plen) = (be(8), be(12), be(20), be(28) as usize);
                let payload = pending.get(32..32 + plen).ok_or("short payload")?.to_vec();
                pending.drain(..n);
                return Ok(Some(Message { magic, seq, op, payload }));
            }
        }
        match h.read_bulk(EP_IN, &mut chunk, wait) {
            Ok(k) => pending.extend_from_slice(&chunk[..k]),
            Err(rusb::Error::Timeout) => return Ok(None),
            Err(r) => return Err(format!("read: {r}")),
        }
    }
    Ok(None)
}

fn request(h: &DeviceHandle<Context>, seq: &mut u32, pending: &mut Vec<u8>, op: u32, payload: &[u8]) -> Result<Vec<u8>, String> {
    let s = send(h, seq, op, payload)?;
    let start = Instant::now();
    while start.elapsed() < Duration::from_millis(2000) {
        if let Some(m) = next_message(h, pending, Duration::from_millis(500))? {
            if m.magic == 0x52 && m.seq == s {
                return Ok(m.payload);
            }
        }
    }
    Err(format!("no reply to op {op:#x}"))
}

type Cols = Vec<(u32, Vec<Val>)>;

/// Walk the TTP value items into columns: `[tag 134073][column id][values...]`.
fn parse_cols(p: &[u8]) -> Cols {
    let mut pos = 2usize;
    let mut cols: Cols = Vec::new();
    while pos < p.len() {
        let Some((v, next)) = item(p, pos) else { break };
        pos = next;
        match v {
            Val::U5(134073) => {
                let Some((idv, nx)) = item(p, pos) else { break };
                pos = nx;
                if let Val::U2(id) = idv {
                    cols.push((id, Vec::new()));
                }
            }
            other => {
                if let Some(c) = cols.last_mut() {
                    c.1.push(other);
                }
            }
        }
    }
    cols
}

fn col(cols: &Cols, id: u32) -> Option<&Vec<Val>> {
    cols.iter().find(|c| c.0 == id).map(|c| &c.1)
}

fn vec3(vals: &[Val]) -> Option<[f32; 3]> {
    let f: Vec<f32> = vals.iter().filter_map(|v| if let Val::F3(x) = v { Some(*x) } else { None }).collect();
    (f.len() == 3).then(|| [f[0], f[1], f[2]])
}

/// A usable unit gaze vector; the chip reports exactly (0,0,1) while it has no eyes/config.
fn usable(v: [f32; 3]) -> bool {
    let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    (0.9..1.1).contains(&n) && !(v[0].abs() < 1e-4 && v[1].abs() < 1e-4)
}

/// Stream 1289: col 2 = state (2 valid), col 5 = combined gaze direction.
fn combined_gaze(cols: &Cols) -> Option<[f32; 3]> {
    let state = match col(cols, 2)?.first()? {
        Val::U2(s) => *s,
        _ => return None,
    };
    let v = vec3(col(cols, 5)?)?;
    (state == 2 && usable(v)).then_some(v)
}

/// Stream 1285: per-eye gaze (col 4 left / col 10 right) valid when its flag (col 5 / col 11) is 1.
fn eyes_gaze(cols: &Cols) -> [Option<[f32; 3]>; 2] {
    let one = |gaze: u32, flag: u32| {
        let valid = matches!(col(cols, flag)?.first()?, Val::U2(1));
        let v = vec3(col(cols, gaze)?)?;
        (valid && usable(v)).then_some(v)
    };
    [one(4, 5), one(10, 11)]
}

/// Stream 1285: per-eye origin in mm (col 2 left / col 8 right) valid when its flag (col 3 / col 9) is 1,
/// plus col 29 (candidate chip distance/IPD scalar if present).
fn eyes_origins(cols: &Cols) -> ([Option<[f32; 3]>; 2], Option<f32>) {
    let one = |origin_col: u32, flag: u32| {
        let valid = matches!(col(cols, flag)?.first()?, Val::U2(1));
        let v = vec3(col(cols, origin_col)?)?;
        (valid && v.iter().all(|x| x.is_finite())).then_some(v)
    };
    let c29 = col(cols, 29).and_then(|vals| match vals.first() {
        Some(Val::F3(x)) if x.is_finite() => Some(*x),
        _ => None,
    });
    ([one(2, 3), one(8, 9)], c29)
}

fn mean_dir(eyes: &[Option<[f32; 3]>; 2]) -> Option<[f32; 3]> {
    let mut sum = [0.0f32; 3];
    let mut n = 0;
    for v in eyes.iter().flatten() {
        for i in 0..3 {
            sum[i] += v[i];
        }
        n += 1;
    }
    if n == 0 {
        return None;
    }
    let len = (sum[0] * sum[0] + sum[1] * sum[1] + sum[2] * sum[2]).sqrt();
    Some([sum[0] / len, sum[1] / len, sum[2] / len])
}

enum Val {
    U2(u32),
    F3(f32),
    U5(u32),
    Other,
}

fn item(p: &[u8], pos: usize) -> Option<(Val, usize)> {
    let t = *p.get(pos)?;
    let s = pos + 5;
    let u32_at = |o: usize| p.get(o..o + 4).map(|b| u32::from_be_bytes(b.try_into().unwrap()));
    match t {
        2 => Some((Val::U2(u32_at(s)?), s + 4)),
        3 => Some((Val::F3(u32_at(s)? as i32 as f32 * (1.0 / 65536.0)), s + 4)),
        4 | 6 => Some((Val::Other, s + 8)),
        5 => Some((Val::U5(u32_at(s)?), s + 4)),
        21 => Some((Val::Other, s + 4 + u32_at(s)? as usize)),
        23 => Some((Val::Other, s + 4 + u32_at(s)? as usize * 4)),
        _ => None,
    }
}

// ---------------------------------------------------------------------------------------------------------------
// xrt_device exposing XRT_INPUT_GENERIC_EYE_GAZE_POSE (role "eyes", bound through the ext eye-gaze profile)
// ---------------------------------------------------------------------------------------------------------------

use crate::device::tracking::Tracking;
use crate::util::set_str;
use monado_sys::math::{XRT_POSE_IDENTITY, XRT_VEC3_ZERO, pose_transform};
use monado_sys::*;

#[repr(C)]
struct EyeDevice {
    base: xrt_device, // must be first
    inputs: Box<[xrt_input; 1]>,
    eye: Arc<EyeTracker>,
    tracking: Arc<Tracking>,
    anchor: Option<Arc<crate::device::anchor::Anchor>>,
}

pub fn create_device(
    origin: *mut xrt_tracking_origin,
    tracking: Arc<Tracking>,
    eye: Arc<EyeTracker>,
    anchor: Option<Arc<crate::device::anchor::Anchor>>,
) -> *mut xrt_device {
    let mut me = Box::new(EyeDevice {
        base: unsafe { std::mem::zeroed() },
        inputs: Box::new([unsafe { std::mem::zeroed() }]),
        eye,
        tracking,
        anchor,
    });
    me.base.name = xrt_device_name::XRT_DEVICE_EYE_GAZE_INTERACTION;
    me.base.device_type = xrt_device_type::XRT_DEVICE_TYPE_EYE_TRACKER;
    set_str(&mut me.base.str_, "Pimax EyeChip (Tobii VR4)");
    set_str(&mut me.base.serial, "pimax-eye");
    me.base.inputs = me.inputs.as_mut_ptr();
    me.base.input_count = 1;
    me.inputs[0].name = xrt_input_name::XRT_INPUT_GENERIC_EYE_GAZE_POSE;
    me.inputs[0].active = true;
    me.base.tracking_origin = origin;
    me.base.supported.eye_gaze = true;
    me.base.supported.orientation_tracking = true;
    unsafe { u_device_populate_function_pointers(&mut me.base, Some(eye_get_tracked_pose), Some(eye_destroy)) };
    me.base.begin_feature = Some(eye_begin_feature);
    me.base.end_feature = Some(eye_end_feature);
    Box::into_raw(me) as *mut xrt_device
}

unsafe extern "C" fn eye_get_tracked_pose(
    xdev: *mut xrt_device,
    name: xrt_input_name,
    at_ns: i64,
    out: *mut xrt_space_relation,
) -> xrt_result_t {
    if name != xrt_input_name::XRT_INPUT_GENERIC_EYE_GAZE_POSE {
        return xrt_result::XRT_ERROR_INPUT_UNSUPPORTED;
    }
    let me = unsafe { &*(xdev as *mut EyeDevice) };
    let mut relation = xrt_space_relation {
        relation_flags: xrt_space_relation_flags(0),
        pose: XRT_POSE_IDENTITY,
        linear_velocity: XRT_VEC3_ZERO,
        angular_velocity: XRT_VEC3_ZERO,
    };
    if let Some(g) = me.eye.gaze() {
        // Gaze is relative to the head, so compose it onto the head pose (SLAM when up, else identity).
        let head = me.tracking.slam_pose(at_ns).map(|r| r.pose).unwrap_or(XRT_POSE_IDENTITY);
        relation.pose = pose_transform(&head, &gaze_pose(&g));
        relation.relation_flags = xrt_space_relation_flags::XRT_SPACE_RELATION_ORIENTATION_VALID_BIT
            | xrt_space_relation_flags::XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT;
        if let Some(anchor) = &me.anchor {
            anchor.apply(&mut relation);
        }
    }
    unsafe { *out = relation };
    xrt_result::XRT_SUCCESS
}

/// Chip frame is x right, y up, z forward (toward the scene); OpenXR gaze looks along -Z of the pose.
/// `PIMAX_EYE_FLIP` (letters x,y) mirrors axes if a calibration test shows a sign error.
/// `PIMAX_EYE_CALIB="ay,by,cy,ap,bp,cp"`: affine map in degrees from the measured gaze angles to the true ones,
/// `yaw = ay*m_yaw + by*m_pitch + cy`, `pitch = ap*m_yaw + bp*m_pitch + cp` (yaw + right, pitch + up, head frame).
/// Fitted by `tools/xrgaze/xrcalib` + `tools/xrgaze/fit_calib.py`. Unset or malformed: no correction.
/// Live option (see `crate::live`): re-parsed when Envision changes it.
pub fn calib_coeffs() -> Option<[f32; 6]> {
    static C: std::sync::Mutex<Option<(u64, Option<[f32; 6]>)>> = std::sync::Mutex::new(None);
    let generation = crate::live::generation();
    let mut cache = C.lock().unwrap();
    if let Some((g, c)) = *cache {
        if g == generation {
            return c;
        }
    }
    let parsed = crate::live::get_str("PIMAX_EYE_CALIB").and_then(|s| {
        let v: Vec<f32> = s.split(',').filter_map(|x| x.trim().parse().ok()).collect();
        match <[f32; 6]>::try_from(v) {
            Ok(c) => Some(c),
            Err(_) => {
                warn!("PIMAX_EYE_CALIB={s}: need 6 comma-separated numbers; no correction");
                None
            }
        }
    });
    if cache.is_none_or(|(_, old)| old != parsed) {
        info!("eye calibration: {parsed:?}");
    }
    *cache = Some((generation, parsed));
    parsed
}

fn calibrate(d: [f32; 3]) -> [f32; 3] {
    let Some(c) = calib_coeffs() else { return d };
    let my = d[0].atan2(-d[2]).to_degrees();
    let mp = d[1].atan2(d[0].hypot(d[2])).to_degrees();
    let y = (c[0] * my + c[1] * mp + c[2]).to_radians();
    let p = (c[3] * my + c[4] * mp + c[5]).to_radians();
    [y.sin() * p.cos(), p.sin(), -y.cos() * p.cos()]
}

pub fn gaze_pose(g: &Gaze) -> xrt_pose {
    let flip = crate::live::get_str("PIMAX_EYE_FLIP").unwrap_or_default();
    let sx = if flip.contains('x') { -1.0 } else { 1.0 };
    let sy = if flip.contains('y') { -1.0 } else { 1.0 };
    let d = calibrate([g.dir[0] * sx, g.dir[1] * sy, -g.dir[2]]);
    // Shortest rotation from -Z to d: w = 1 + dot(-Z, d) = 1 - d.z, axis = cross(-Z, d) = (d.y, -d.x, 0).
    let (w, x, y) = (1.0 - d[2], d[1], -d[0]);
    let n = (w * w + x * x + y * y).sqrt().max(1e-6);
    xrt_pose { orientation: xrt_quat { x: x / n, y: y / n, z: 0.0, w: w / n }, position: XRT_VEC3_ZERO }
}

unsafe extern "C" fn eye_begin_feature(xdev: *mut xrt_device, ty: xrt_device_feature_type) -> xrt_result_t {
    feature(xdev, ty, true)
}

unsafe extern "C" fn eye_end_feature(xdev: *mut xrt_device, ty: xrt_device_feature_type) -> xrt_result_t {
    feature(xdev, ty, false)
}

fn feature(xdev: *mut xrt_device, ty: xrt_device_feature_type, on: bool) -> xrt_result_t {
    let me = unsafe { &*(xdev as *mut EyeDevice) };
    if ty != xrt_device_feature_type::XRT_DEVICE_FEATURE_EYE_TRACKING {
        return xrt_result::XRT_ERROR_FEATURE_NOT_SUPPORTED;
    }
    info!("eye tracking feature {}", if on { "begin" } else { "end" });
    me.eye.set_enabled(on);
    xrt_result::XRT_SUCCESS
}

unsafe extern "C" fn eye_destroy(xdev: *mut xrt_device) {
    // The HMD shares the tracker and shuts it down; the thread only holds a clone.
    drop(unsafe { Box::from_raw(xdev as *mut EyeDevice) });
}

#[cfg(test)]
mod tests {
    use super::*;

    fn unit(x: f32, y: f32) -> [f32; 3] {
        let z = (1.0 - x * x - y * y).max(0.0).sqrt();
        [x, y, z]
    }

    #[test]
    fn gaze_filter_deadzone_lowpass_saccade_and_gap() {
        let t0 = Instant::now();
        let mut f = GazeFilter::new(true, 0.35, 0.005);
        let d0 = unit(0.0, 0.0);
        assert_eq!(f.update(d0, t0), d0);

        // Micro-jitter <= 0.005 holds steady.
        let t1 = t0 + Duration::from_millis(8);
        assert_eq!(f.update(unit(0.003, 0.002), t1), d0);

        // Medium move above deadzone blends with alpha 0.35.
        let t2 = t1 + Duration::from_millis(8);
        let d_med = unit(0.03, 0.0);
        let out_med = f.update(d_med, t2);
        assert!(out_med[0] > 0.009 && out_med[0] < 0.015);

        // Large saccade (>= 0.087) snaps immediately.
        let t3 = t2 + Duration::from_millis(8);
        let d_sac = unit(0.25, 0.0);
        assert_eq!(f.update(d_sac, t3), d_sac);

        // Gap > 100 ms resets directly onto the new sample.
        let t4 = t3 + Duration::from_millis(150);
        let d_post = unit(-0.02, 0.0);
        assert_eq!(f.update(d_post, t4), d_post);
    }
}
