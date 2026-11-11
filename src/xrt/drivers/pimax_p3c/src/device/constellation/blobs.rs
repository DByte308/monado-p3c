use crate::util::option_str;

use std::fs::File;
use std::io::{BufWriter, Write};
use std::ptr;
use std::sync::{Arc, Mutex};
use monado_sys::{t_blob_observation, t_blob_sink, t_blobwatch, t_constellation_tracker_camera, t_constellation_tracker_tracking_source, t_rift_blobwatch_create, t_rift_blobwatch_params, u_sink_simple_queue_create, xrt_frame_context, xrt_frame_sink};

/// The dump's format is what `scripts/led_layout.py` reads.
pub const BLOB_DUMP_ENV: &str = "PIMAX_BLOB_DUMP";

/// The lenient (CV1) end of the Rift blobwatch's range, as the frames are near black apart
/// from the LEDs. `PIXEL_THRESHOLD` must match `auto_exposure::IR_LIT`.
const PIXEL_THRESHOLD: u8 = 0x50;
const BLOB_REQUIRED_THRESHOLD: u8 = 0x40;
const MAX_MATCH_DIST_PX: f32 = 50.0;
const MAX_BLOB_WIDTH_PX: u16 = 50;

pub type DumpFile = Arc<Mutex<BufWriter<File>>>;

pub fn open_dump() -> Option<DumpFile> {
    let path = option_str(BLOB_DUMP_ENV)?;
    match File::create(&path) {
        Ok(file) => {
            let mut w = BufWriter::new(file);
            let _ = writeln!(w, "timestamp_ns,cam,blob_id,x,y,w,h,brightness");
            info!("dumping blobs to {path}");
            Some(Arc::new(Mutex::new(w)))
        }
        Err(e) => {
            error!("{BLOB_DUMP_ENV}={path}: {e}");
            None
        }
    }
}

/// The queue in front keeps the camera thread from ever waiting on the detector.
pub fn create_blobwatch(
    xfctx: *mut xrt_frame_context,
    blob_sink: *mut t_blob_sink,
    cam: usize,
    camera: &t_constellation_tracker_camera,
    camera_origin: *mut t_constellation_tracker_tracking_source,
) -> *mut xrt_frame_sink {
    let params = t_rift_blobwatch_params {
        pixel_threshold: PIXEL_THRESHOLD,
        blob_required_threshold: BLOB_REQUIRED_THRESHOLD,
        max_match_dist: MAX_MATCH_DIST_PX,
        max_blob_width: MAX_BLOB_WIDTH_PX,
        camera_calibration: camera.calibration,
        camera_origin,
        camera_pose_in_origin: camera.pose_in_origin,
    };
    let mut frame_sink: *mut xrt_frame_sink = ptr::null_mut();
    let mut blobwatch: *mut t_blobwatch = ptr::null_mut();
    let ret = unsafe { t_rift_blobwatch_create(&params, xfctx, blob_sink, &mut frame_sink, &mut blobwatch) };
    if ret != 0 || frame_sink.is_null() {
        error!("t_rift_blobwatch_create failed for camera {cam} ({ret})");
        return ptr::null_mut();
    }
    let mut queued: *mut xrt_frame_sink = ptr::null_mut();
    if !unsafe { u_sink_simple_queue_create(xfctx, frame_sink, &mut queued) } || queued.is_null() {
        warn!("no queue for camera {cam}'s blobwatch; pushing straight into it");
        return frame_sink;
    }
    queued
}

#[repr(C)]
pub struct BlobTee {
    base: t_blob_sink,
    downstream: *mut t_blob_sink,
    cam: usize,
    log: DumpFile,
}

impl BlobTee {
    /// Boxed, since the tracker keeps the address.
    pub fn new(downstream: *mut t_blob_sink, cam: usize, log: DumpFile) -> Box<Self> {
        Box::new(Self {
            base: t_blob_sink { push_blobs: Some(tee_push_blobs), destroy: Some(tee_destroy) },
            downstream,
            cam,
            log,
        })
    }

    pub fn sink(&mut self) -> *mut t_blob_sink {
        &mut self.base
    }
}

unsafe extern "C" fn tee_push_blobs(sink: *mut t_blob_sink, observation: *mut t_blob_observation) {
    let me = unsafe { &*(sink as *const BlobTee) };
    let obs = unsafe { &*observation };
    let blobs = unsafe { std::slice::from_raw_parts(obs.blobs, obs.num_blobs as usize) };
    if let Ok(mut w) = me.log.lock() {
        for b in blobs {
            let _ = writeln!(
                w,
                "{},{},{},{:.2},{:.2},{},{},{:.3}",
                obs.timestamp_ns, me.cam, b.blob_id, b.center_distorted.x, b.center_distorted.y, b.size.x, b.size.y, b.brightness
            );
        }
        let _ = w.flush();
    }
    if let Some(push) = unsafe { (*me.downstream).push_blobs } {
        unsafe { push(me.downstream, observation) };
    }
}

unsafe extern "C" fn tee_destroy(_sink: *mut t_blob_sink) {
    // Owned by `Constellation`; freed with it.
}
