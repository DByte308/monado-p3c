//! Room anchor hook (`PIMAX_ANCHOR=1`).
//!
//! Two files in `$XDG_RUNTIME_DIR` (overridable with `PIMAX_ANCHOR_FILE` /
//! `PIMAX_ANCHOR_HEAD_FILE`):
//!
//! * `pimax-anchor.offset` (written by `p3c-roommap apply`): text,
//!   `pimax-anchor-offset 1`, `pid N`, `pose px py pz qx qy qz qw`. Re-read when it changes and
//!   applied as `app_from_slam = offset * slam` to the head pose. Ignored unless `pid` is this
//!   process.
//! * `pimax-anchor.head` (written here): the raw head poses before the offset, so the room map can
//!   pair a camera frame with the pose at that instant. 16-byte header (u32 magic `0x434E4150`,
//!   u32 version 1, u32 seq, u32 pid) then 128 slots of 40 bytes (u64 ts_ns, f32 pos[3], f32
//!   quat[4] x y z w, u32 flags bit 0 = position valid), round robin.
//!
//! Layout kept in sync with `omarchyvr-anchor/src/world.rs`.

#![allow(dead_code)]

use monado_sys::{xrt_pose, xrt_space_relation};
use std::fs::{File, OpenOptions};
use std::io::{Read, Seek, SeekFrom, Write};
use std::path::PathBuf;
use std::sync::Mutex;
use std::time::{Duration, Instant};

const MAGIC: u32 = 0x434E_4150;
const VERSION: u32 = 1;
const SLOTS: usize = 128;
const HDR: usize = 16;
const SLOT: usize = 40;

fn runtime_dir() -> PathBuf {
    std::env::var_os("XDG_RUNTIME_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("/tmp"))
}

fn env_path(key: &str, default: &str) -> PathBuf {
    std::env::var_os(key)
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
        .unwrap_or_else(|| runtime_dir().join(default))
}

fn qmul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    let [ax, ay, az, aw] = a;
    let [bx, by, bz, bw] = b;
    [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]
}

fn qrot(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let u = [q[0], q[1], q[2]];
    let uv = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    let uuv = [
        u[1] * uv[2] - u[2] * uv[1],
        u[2] * uv[0] - u[0] * uv[2],
        u[0] * uv[1] - u[1] * uv[0],
    ];
    [
        v[0] + 2.0 * (q[3] * uv[0] + uuv[0]),
        v[1] + 2.0 * (q[3] * uv[1] + uuv[1]),
        v[2] + 2.0 * (q[3] * uv[2] + uuv[2]),
    ]
}

fn pose_of(p: &xrt_pose) -> ([f64; 3], [f64; 4]) {
    (
        [p.position.x as f64, p.position.y as f64, p.position.z as f64],
        [
            p.orientation.x as f64,
            p.orientation.y as f64,
            p.orientation.z as f64,
            p.orientation.w as f64,
        ],
    )
}

fn compose(a: &xrt_pose, b: &xrt_pose) -> xrt_pose {
    let (ta, qa) = pose_of(a);
    let (tb, qb) = pose_of(b);
    let rt = qrot(qa, tb);
    let q = qmul(qa, qb);
    let mut out = unsafe { std::mem::zeroed::<xrt_pose>() };
    out.position.x = (ta[0] + rt[0]) as f32;
    out.position.y = (ta[1] + rt[1]) as f32;
    out.position.z = (ta[2] + rt[2]) as f32;
    out.orientation.x = q[0] as f32;
    out.orientation.y = q[1] as f32;
    out.orientation.z = q[2] as f32;
    out.orientation.w = q[3] as f32;
    out
}

struct HeadRing {
    file: File,
    seq: u32,
}

impl HeadRing {
    fn open(path: &PathBuf) -> Option<HeadRing> {
        let mut file = OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .open(path)
            .ok()?;
        file.set_len((HDR + SLOTS * SLOT) as u64).ok()?;
        // Clear the previous session's samples: a new SLAM world makes them wrong, and a
        // reader must not pair them with the new session's frames.
        file.seek(SeekFrom::Start(HDR as u64)).ok()?;
        let zeros = [0u8; SLOT];
        for _ in 0..SLOTS {
            file.write_all(&zeros).ok()?;
        }
        let mut hdr = [0u8; HDR];
        hdr[0..4].copy_from_slice(&MAGIC.to_le_bytes());
        hdr[4..8].copy_from_slice(&VERSION.to_le_bytes());
        hdr[8..12].copy_from_slice(&1u32.to_le_bytes()); // odd: writing
        hdr[12..16].copy_from_slice(&std::process::id().to_le_bytes());
        file.seek(SeekFrom::Start(0)).ok()?;
        file.write_all(&hdr).ok()?;
        Some(HeadRing { file, seq: 1 })
    }

    fn push(&mut self, ts_ns: i64, pose: &xrt_pose, valid: bool) {
        self.seq = self.seq.wrapping_add(2); // leave the writer bit set
        let seq_odd = self.seq | 1;
        let _ = self.file.seek(SeekFrom::Start(8));
        let _ = self.file.write_all(&seq_odd.to_le_bytes());
        let slot = (self.seq as usize) % SLOTS;
        let mut b = [0u8; SLOT];
        b[0..8].copy_from_slice(&(ts_ns.max(0) as u64).to_le_bytes());
        b[8..12].copy_from_slice(&pose.position.x.to_le_bytes());
        b[12..16].copy_from_slice(&pose.position.y.to_le_bytes());
        b[16..20].copy_from_slice(&pose.position.z.to_le_bytes());
        b[20..24].copy_from_slice(&pose.orientation.x.to_le_bytes());
        b[24..28].copy_from_slice(&pose.orientation.y.to_le_bytes());
        b[28..32].copy_from_slice(&pose.orientation.z.to_le_bytes());
        b[32..36].copy_from_slice(&pose.orientation.w.to_le_bytes());
        b[36..40].copy_from_slice(&(valid as u32).to_le_bytes());
        let _ = self
            .file
            .seek(SeekFrom::Start((HDR + slot * SLOT) as u64));
        let _ = self.file.write_all(&b);
        self.seq = self.seq.wrapping_add(1); // even: idle
        let _ = self.file.seek(SeekFrom::Start(8));
        let _ = self.file.write_all(&self.seq.to_le_bytes());
    }
}

/// The anchor: offset state + head ring.
pub struct Anchor {
    offset_path: PathBuf,
    ring: Mutex<HeadRing>,
    state: Mutex<OffsetState>,
}

struct OffsetState {
    offset: Option<xrt_pose>,
    last_read: Instant,
    last_mtime: Option<std::time::SystemTime>,
}

impl Anchor {
    /// `None` unless `PIMAX_ANCHOR=1`.
    pub fn new() -> Option<Anchor> {
        if !std::env::var("PIMAX_ANCHOR")
            .map(|v| v == "1" || v == "true")
            .unwrap_or(false)
        {
            return None;
        }
        let offset_path = env_path("PIMAX_ANCHOR_FILE", "pimax-anchor.offset");
        let ring_path = env_path("PIMAX_ANCHOR_HEAD_FILE", "pimax-anchor.head");
        let _ = std::fs::remove_file(&offset_path); // a fresh SLAM world makes an old offset wrong
        let ring = HeadRing::open(&ring_path)?;
        Some(Anchor {
            offset_path,
            ring: Mutex::new(ring),
            state: Mutex::new(OffsetState {
                offset: None,
                last_read: Instant::now(),
                last_mtime: None,
            }),
        })
    }

    fn refresh(&self, st: &mut OffsetState) {
        if st.last_read.elapsed() < Duration::from_millis(250) {
            return;
        }
        st.last_read = Instant::now();
        let Ok(meta) = std::fs::metadata(&self.offset_path) else {
            st.offset = None;
            st.last_mtime = None;
            return;
        };
        let Ok(mtime) = meta.modified() else { return };
        if st.last_mtime == Some(mtime) {
            return;
        }
        st.last_mtime = Some(mtime);
        st.offset = parse_offset(&self.offset_path, std::process::id());
    }

    /// Raw pose (before the offset) for the head ring.
    pub fn record(&self, ts_ns: i64, relation: &xrt_space_relation) {
        let valid = (relation.relation_flags.0 & 0x2) != 0; // POSITION_VALID
        if let Ok(mut ring) = self.ring.lock() {
            ring.push(ts_ns, &relation.pose, valid);
        }
    }

    /// Apply the offset to the head pose, in place.
    pub fn apply(&self, relation: &mut xrt_space_relation) {
        let mut st = match self.state.lock() {
            Ok(s) => s,
            Err(_) => return,
        };
        self.refresh(&mut st);
        if let Some(offset) = st.offset {
            relation.pose = compose(&offset, &relation.pose);
        }
    }
}

fn parse_offset(path: &PathBuf, me: u32) -> Option<xrt_pose> {
    let mut text = String::new();
    File::open(path).ok()?.read_to_string(&mut text).ok()?;
    let mut lines = text.lines();
    if lines.next()?.trim() != "pimax-anchor-offset 1" {
        return None;
    }
    let pid: u32 = lines.next()?.strip_prefix("pid ")?.trim().parse().ok()?;
    if pid != me {
        return None;
    }
    let v: Vec<f64> = lines
        .next()?
        .strip_prefix("pose ")?
        .split_whitespace()
        .map(|x| x.parse().ok())
        .collect::<Option<_>>()?;
    if v.len() != 7 {
        return None;
    }
    let mut p = unsafe { std::mem::zeroed::<xrt_pose>() };
    p.position.x = v[0] as f32;
    p.position.y = v[1] as f32;
    p.position.z = v[2] as f32;
    p.orientation.x = v[3] as f32;
    p.orientation.y = v[4] as f32;
    p.orientation.z = v[5] as f32;
    p.orientation.w = v[6] as f32;
    Some(p)
}
