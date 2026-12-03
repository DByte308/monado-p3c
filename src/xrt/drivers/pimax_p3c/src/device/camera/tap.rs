//! Optional frame tap for the room map (`PIMAX_ROOMMAP_FRAMES=1`).
//!
//! Publishes the four visual camera images (8-bit grey, `CAM_W` x `CAM_H`) with their host timestamp
//! to `$PIMAX_ROOMMAP_FRAMES_FILE` (default `$XDG_RUNTIME_DIR/p3c-cam.frames`), so `p3c-roommap` can
//! read live frames without touching the SLAM path.
//!
//! Layout (little-endian):
//!
//! ```text
//! header (32 B): magic "PCF3" (u32 0x33464350), version 1, seq (odd while writing), pid,
//!                n_cams, width, height, slots, reserved
//! slot (16 B + n_cams*width*height): ts_ns i64, seq u32, pad u32, images (camera 0 first)
//! ```
//!
//! Eight slots, round robin. Nothing is written unless the variable is set.

use super::frame::FrameRef;
use crate::util::option_bool;
use pimax_protocol::camera::{CAM_H, CAM_W, N_CAMS};
use std::fs::{File, OpenOptions};
use std::io::{Seek, SeekFrom, Write};
use std::path::PathBuf;

const MAGIC: u32 = 0x3346_4350;
const VERSION: u32 = 1;
const HDR: usize = 32;
const SLOTS: usize = 8;

fn runtime_dir() -> PathBuf {
    std::env::var_os("XDG_RUNTIME_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("/tmp"))
}

fn path() -> PathBuf {
    std::env::var_os("PIMAX_ROOMMAP_FRAMES_FILE")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
        .unwrap_or_else(|| runtime_dir().join("p3c-cam.frames"))
}

pub struct FrameTap {
    file: File,
    seq: u32,
}

impl FrameTap {
    pub fn new() -> Option<FrameTap> {
        if !option_bool("PIMAX_ROOMMAP_FRAMES", false) {
            return None;
        }
        let p = path();
        let mut file = OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .open(&p)
            .ok()?;
        let slot = 16 + CAM_W * CAM_H * N_CAMS;
        file.set_len((HDR + SLOTS * slot) as u64).ok()?;
        // Clear the previous session's frames so a reader cannot pair them with new head poses.
        file.seek(SeekFrom::Start(HDR as u64)).ok()?;
        let zeros = vec![0u8; slot];
        for _ in 0..SLOTS {
            file.write_all(&zeros).ok()?;
        }
        let mut hdr = [0u8; HDR];
        hdr[0..4].copy_from_slice(&MAGIC.to_le_bytes());
        hdr[4..8].copy_from_slice(&VERSION.to_le_bytes());
        hdr[8..12].copy_from_slice(&1u32.to_le_bytes());
        hdr[12..16].copy_from_slice(&std::process::id().to_le_bytes());
        hdr[16..20].copy_from_slice(&(N_CAMS as u32).to_le_bytes());
        hdr[20..24].copy_from_slice(&(CAM_W as u32).to_le_bytes());
        hdr[24..28].copy_from_slice(&(CAM_H as u32).to_le_bytes());
        hdr[28..32].copy_from_slice(&(SLOTS as u32).to_le_bytes());
        file.seek(SeekFrom::Start(0)).ok()?;
        file.write_all(&hdr).ok()?;
        info!("room-map frame tap: {}", p.display());
        Some(FrameTap { file, seq: 1 })
    }

    pub fn push(&mut self, ts_ns: i64, band: &FrameRef) {
        let mut buf = Vec::with_capacity(CAM_W * CAM_H * N_CAMS);
        for i in 0..N_CAMS {
            let cam = band.cams(i, 1);
            for row in cam.rows() {
                buf.extend_from_slice(row);
            }
        }
        if buf.len() != CAM_W * CAM_H * N_CAMS {
            return;
        }
        self.seq = self.seq.wrapping_add(2);
        let slot = (self.seq as usize) % SLOTS;
        let slot_len = 16 + buf.len();
        let base = HDR + slot * slot_len;
        let mut head = [0u8; 16];
        head[0..8].copy_from_slice(&(ts_ns.max(0) as u64).to_le_bytes());
        head[8..12].copy_from_slice(&self.seq.to_le_bytes());
        let _ = self.file.seek(SeekFrom::Start(8));
        let _ = self.file.write_all(&(self.seq | 1).to_le_bytes());
        let _ = self.file.seek(SeekFrom::Start(base as u64));
        let _ = self.file.write_all(&head);
        let _ = self.file.write_all(&buf);
        self.seq = self.seq.wrapping_add(1);
        let _ = self.file.seek(SeekFrom::Start(8));
        let _ = self.file.write_all(&self.seq.to_le_bytes());
    }
}
