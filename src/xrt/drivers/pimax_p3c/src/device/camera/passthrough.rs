//! Monochrome passthrough publisher: exposes up to 4 OV7251 640×480 L8 tracking camera frames
//! plus their KB4 intrinsics and headset-to-camera extrinsics in `$XDG_RUNTIME_DIR/pimax-p3c/passthrough.shm`
//! so an OpenXR overlay client (`xrpassthrough`) can warp and stitch them across the full FOV.
//!
//! Zero-cost when no client is attached: if `client_heartbeat_ms` is older than 3 seconds,
//! `push()` returns after reading 8 bytes without copying or touching frame pixels.

use crate::device::camera::frame::FrameRef;
use crate::device::slam::calibration;
use monado_sys::math::{pose_invert, pose_transform};
use monado_sys::{xrt_pose, xrt_quat};
use pimax_protocol::calibration::SlamCalibration;
use std::fs::{File, OpenOptions};
use std::os::unix::fs::FileExt;
use std::path::PathBuf;
use std::time::{SystemTime, UNIX_EPOCH};

pub const PT_MAGIC: u32 = 0x5054_4D58; // "XMTP" LE
pub const PT_VERSION: u32 = 2;
pub const PT_MAX_CAMS: usize = pimax_protocol::camera::N_CAMS;
pub const PT_W: usize = pimax_protocol::camera::CAM_W;
pub const PT_H: usize = pimax_protocol::camera::CAM_H;
pub const PT_FRAME_BYTES: usize = PT_W * PT_H;

const HEADER_OFFSET_SEQ: u64 = 16;
const HEADER_OFFSET_HEARTBEAT: u64 = 24;
const HEADER_OFFSET_TIMESTAMP: u64 = 32;
const HEADER_OFFSET_ACTIVE_SLOT: u64 = 40;
const HEARTBEAT_TIMEOUT_MS: u64 = 3000;

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PtCam {
    pub fx: f32,
    pub fy: f32,
    pub cx: f32,
    pub cy: f32,
    pub k: [f32; 4],
    pub r_cam_from_disp: [f32; 9],
    pub pos_disp: [f32; 3],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct PtShmHeader {
    pub magic: u32,
    pub version: u32,
    pub width: u32,
    pub height: u32,
    pub seq: u64,
    pub client_heartbeat_ms: u64,
    pub timestamp_ns: u64,
    pub active_slot: u32,
    pub cam_count: u32,
    pub cam: [PtCam; PT_MAX_CAMS],
}

const HEADER_SIZE: usize = std::mem::size_of::<PtShmHeader>();
const TOTAL_SIZE: usize = HEADER_SIZE + 2 * PT_MAX_CAMS * PT_FRAME_BYTES;

fn unix_ms_now() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0)
}

/// Converts a unit quaternion `(x, y, z, w)` to a row-major 3×3 rotation matrix.
pub fn quat_to_mat3(q: xrt_quat) -> [f32; 9] {
    let xx = q.x * q.x;
    let yy = q.y * q.y;
    let zz = q.z * q.z;
    let xy = q.x * q.y;
    let xz = q.x * q.z;
    let yz = q.y * q.z;
    let wx = q.w * q.x;
    let wy = q.w * q.y;
    let wz = q.w * q.z;
    [
        1.0 - 2.0 * (yy + zz),
        2.0 * (xy - wz),
        2.0 * (xz + wy),
        2.0 * (xy + wz),
        1.0 - 2.0 * (xx + zz),
        2.0 * (yz - wx),
        2.0 * (xz - wy),
        2.0 * (yz + wx),
        1.0 - 2.0 * (xx + yy),
    ]
}

fn default_cam(pos_x: f32) -> PtCam {
    PtCam {
        fx: 320.0,
        fy: 320.0,
        cx: 320.0,
        cy: 240.0,
        k: [0.0; 4],
        // OpenXR display (+X right, +Y up, -Z forward) -> OpenCV camera (+X right, +Y down, +Z forward)
        r_cam_from_disp: [1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0],
        pos_disp: [pos_x, 0.0, 0.0],
    }
}

/// Collects up to `PT_MAX_CAMS` calibrated tracking cameras and their display-frame extrinsics.
pub fn collect_cameras(doc: Option<&SlamCalibration>, display_in_imu: xrt_pose) -> (usize, [PtCam; PT_MAX_CAMS]) {
    let mut cams = [default_cam(0.0); PT_MAX_CAMS];
    let Some(doc) = doc.filter(|d| !d.cameras.is_empty()) else {
        info!("passthrough: calibration unavailable, using 2 fallback cameras");
        cams[0] = default_cam(-0.05);
        cams[1] = default_cam(0.05);
        return (2, cams);
    };

    let inv_display_in_imu = pose_invert(&display_in_imu);
    let count = doc.cameras.len().min(PT_MAX_CAMS);
    for (i, cam) in doc.cameras.iter().take(count).enumerate() {
        let t_imu_cam = calibration::camera_in_imu(doc, cam);
        let t_disp_from_cam = pose_transform(&inv_display_in_imu, &t_imu_cam);
        let t_cam_from_disp = pose_transform(&pose_invert(&t_imu_cam), &display_in_imu);
        let r_cam_from_disp = quat_to_mat3(t_cam_from_disp.orientation);
        let k = |idx: usize| cam.distortion.get(idx).copied().unwrap_or(0.0) as f32;
        let pt = PtCam {
            fx: cam.focal_length[0] as f32,
            fy: cam.focal_length[1] as f32,
            cx: cam.principal_point[0] as f32,
            cy: cam.principal_point[1] as f32,
            k: [k(0), k(1), k(2), k(3)],
            r_cam_from_disp,
            pos_disp: [
                t_disp_from_cam.position.x,
                t_disp_from_cam.position.y,
                t_disp_from_cam.position.z,
            ],
        };
        info!(
            "passthrough cam{i}: pos=[{:.3}, {:.3}, {:.3}] m, fwd={:.2}",
            pt.pos_disp[0], pt.pos_disp[1], pt.pos_disp[2], -pt.r_cam_from_disp[8]
        );
        cams[i] = pt;
    }
    (count, cams)
}

pub struct PassthroughSink {
    path: PathBuf,
    file: File,
    cam_count: usize,
    seq: u64,
    active_slot: u32,
    scratch: Vec<u8>,
}

impl PassthroughSink {
    pub fn open(calibration: Option<&SlamCalibration>, display_in_imu: xrt_pose) -> Option<Self> {
        let runtime_dir = std::env::var_os("XDG_RUNTIME_DIR").filter(|d| !d.is_empty())?;
        let dir = PathBuf::from(runtime_dir).join("pimax-p3c");
        if let Err(e) = std::fs::create_dir_all(&dir) {
            warn!("passthrough: failed to create {}: {e}", dir.display());
            return None;
        }
        let path = dir.join("passthrough.shm");
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(true)
            .open(&path)
            .map_err(|e| warn!("passthrough: failed to open {}: {e}", path.display()))
            .ok()?;

        if let Err(e) = file.set_len(TOTAL_SIZE as u64) {
            warn!("passthrough: failed to size {}: {e}", path.display());
            return None;
        }

        let (cam_count, cam) = collect_cameras(calibration, display_in_imu);
        let header = PtShmHeader {
            magic: PT_MAGIC,
            version: PT_VERSION,
            width: PT_W as u32,
            height: PT_H as u32,
            seq: 0,
            client_heartbeat_ms: 0,
            timestamp_ns: 0,
            active_slot: 0,
            cam_count: cam_count as u32,
            cam,
        };
        let header_bytes = unsafe { std::slice::from_raw_parts((&header as *const PtShmHeader) as *const u8, HEADER_SIZE) };
        if let Err(e) = file.write_all_at(header_bytes, 0) {
            warn!("passthrough: failed to write header to {}: {e}", path.display());
            return None;
        }

        Some(Self {
            path,
            file,
            cam_count,
            seq: 0,
            active_slot: 0,
            scratch: vec![0u8; PT_FRAME_BYTES],
        })
    }

    pub fn push(&mut self, band: &FrameRef, timestamp_ns: i64) {
        let mut hb_bytes = [0u8; 8];
        if self.file.read_exact_at(&mut hb_bytes, HEADER_OFFSET_HEARTBEAT).is_err() {
            return;
        }
        let hb_ms = u64::from_ne_bytes(hb_bytes);
        if unix_ms_now().saturating_sub(hb_ms) > HEARTBEAT_TIMEOUT_MS {
            return;
        }

        let next_slot = 1 - (self.active_slot & 1);
        for cam_idx in 0..self.cam_count {
            let cam_frame = band.cams(cam_idx, 1);
            self.scratch.fill(0);
            for (y, row) in cam_frame.rows().take(PT_H).enumerate() {
                let copy_len = row.len().min(PT_W);
                let dst = y * PT_W;
                self.scratch[dst..dst + copy_len].copy_from_slice(&row[..copy_len]);
            }
            let offset = HEADER_SIZE + ((next_slot as usize) * PT_MAX_CAMS + cam_idx) * PT_FRAME_BYTES;
            if self.file.write_all_at(&self.scratch, offset as u64).is_err() {
                return;
            }
        }

        self.active_slot = next_slot;
        self.seq = self.seq.wrapping_add(1);
        let _ = self.file.write_all_at(&(timestamp_ns.max(0) as u64).to_ne_bytes(), HEADER_OFFSET_TIMESTAMP);
        let _ = self.file.write_all_at(&self.active_slot.to_ne_bytes(), HEADER_OFFSET_ACTIVE_SLOT);
        let _ = self.file.write_all_at(&self.seq.to_ne_bytes(), HEADER_OFFSET_SEQ);
    }
}

impl Drop for PassthroughSink {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.path);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::mem::offset_of;

    #[test]
    fn shm_header_layout_matches_c() {
        assert_eq!(std::mem::size_of::<PtCam>(), 80);
        assert_eq!(offset_of!(PtCam, pos_disp), 68);
        assert_eq!(offset_of!(PtShmHeader, magic), 0);
        assert_eq!(offset_of!(PtShmHeader, version), 4);
        assert_eq!(offset_of!(PtShmHeader, width), 8);
        assert_eq!(offset_of!(PtShmHeader, height), 12);
        assert_eq!(offset_of!(PtShmHeader, seq), 16);
        assert_eq!(offset_of!(PtShmHeader, client_heartbeat_ms), 24);
        assert_eq!(offset_of!(PtShmHeader, timestamp_ns), 32);
        assert_eq!(offset_of!(PtShmHeader, active_slot), 40);
        assert_eq!(offset_of!(PtShmHeader, cam_count), 44);
        assert_eq!(offset_of!(PtShmHeader, cam), 48);
        assert_eq!(HEADER_SIZE, 368);
    }

    #[test]
    fn quat_to_mat3_identity_and_cv_to_xr() {
        let id = quat_to_mat3(xrt_quat { x: 0.0, y: 0.0, z: 0.0, w: 1.0 });
        assert_eq!(id, [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);

        let rx180 = quat_to_mat3(xrt_quat { x: 1.0, y: 0.0, z: 0.0, w: 0.0 });
        for (a, b) in rx180.iter().zip([1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0].iter()) {
            assert!((a - b).abs() < 1e-6);
        }
        // Display forward [0, 0, -1] transformed by cv_to_xr yields +Z in camera space.
        assert!((-rx180[8]) > 0.9);
    }
}
