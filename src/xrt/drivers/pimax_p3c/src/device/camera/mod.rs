mod exposure;
mod imu_relay;

pub use imu_relay::run_imu_thread;

use crate::device::frame::{FrameRef, Graph};
use crate::device::tracking::Tracking;
use crate::util::{env_flag, now_ns};
use crate::xrt::*;
use exposure::{IrAutoExposure, VisualAutoExposure, ready};
use pimax_protocol::camera::{FrameHeader, HEADER_LEN, Kind, USB_PRODUCT};

use std::ffi::{CStr, c_char, c_void};
use std::ptr;
use std::sync::Arc;
use std::sync::mpsc::{self, Receiver, SyncSender};
use std::time::Duration;

/// About twice a second: how often the USB thread forwards settings, so the previous change
/// has landed before the next is judged.
const IR_AUTO_EXPOSURE_EVERY: u64 = 15;

pub struct Cameras {
    /// First: dropping it stops the stream and joins the frame server's thread, which is the
    /// only caller into `source`.
    _graph: Graph,
    xfs: *mut xrt_fs,
    source: Option<Box<CameraSource>>,
    first_slam_frame: Option<Receiver<()>>,
}

impl Cameras {
    pub fn open(xp: *mut xrt_prober) -> Option<Self> {
        let mut graph = Graph::new();
        let mut finder = Finder { xfctx: graph.as_ptr(), xfs: ptr::null_mut() };
        unsafe { xrt_prober_list_video_devices(xp, Some(on_video_device), &mut finder as *mut _ as *mut c_void) };
        if finder.xfs.is_null() {
            return None;
        }
        Some(Self { _graph: graph, xfs: finder.xfs, source: None, first_slam_frame: None })
    }

    pub fn start(&mut self, tracking: Arc<Tracking>, offset_ns: i64) -> bool {
        let log = env_flag(super::session::LOG_ENV, false);
        let visual_sinks = tracking.slam.get().map_or(&[][..], |s| s.cam_sinks()).to_vec();
        let ir_sinks = tracking.constellation.get().map_or(&[][..], |c| c.frame_sinks()).to_vec();
        eprintln!(
            "[pimax] feeding {} tracking cameras to SLAM and {} to the constellation tracker",
            visual_sinks.len(),
            ir_sinks.len()
        );
        let (first_slam_frame_tx, first_slam_frame) = mpsc::sync_channel(1);
        self.first_slam_frame = Some(first_slam_frame);
        let source = self.source.insert(Box::new(CameraSource {
            base: xrt_frame_sink { push_frame: Some(receive_frame) },
            tracking,
            visual_sinks,
            ir_sinks,
            offset_ns,
            first_slam_frame: Some(first_slam_frame_tx),
            visual_ready: false,
            ir_ready: false,
            ir_frames: 0,
            visual_exposure: VisualAutoExposure::new(log),
            ir_exposure: IrAutoExposure::new(log),
        }));
        // The hub has a single layout and its frame rate is set over HID, so any mode will do.
        let started = unsafe {
            xrt_fs_stream_start(self.xfs, &mut source.base, xrt_fs_capture_type::XRT_FS_CAPTURE_TYPE_TRACKING, 0)
        };
        if started != xrt_result::XRT_SUCCESS {
            eprintln!("[pimax] tracking camera stream failed to start ({})", started.0);
            return false;
        }
        true
    }

    pub fn wait_for_slam_frames(&self, timeout: Duration) -> bool {
        self.first_slam_frame.as_ref().is_some_and(|rx| rx.recv_timeout(timeout).is_ok())
    }
}

struct Finder {
    xfctx: *mut xrt_frame_context,
    xfs: *mut xrt_fs,
}

unsafe extern "C" fn on_video_device(
    xp: *mut xrt_prober,
    pdev: *mut xrt_prober_device,
    product: *const c_char,
    _manufacturer: *const c_char,
    _serial: *const c_char,
    ptr: *mut c_void,
) {
    let finder = unsafe { &mut *(ptr as *mut Finder) };
    if !finder.xfs.is_null() || pdev.is_null() || product.is_null() {
        return;
    }
    if !unsafe { CStr::from_ptr(product) }.to_string_lossy().contains(USB_PRODUCT) {
        return;
    }
    unsafe { xrt_prober_open_video_device(xp, pdev, finder.xfctx, &mut finder.xfs) };
}

#[repr(C)]
struct CameraSource {
    base: xrt_frame_sink,
    tracking: Arc<Tracking>,
    visual_sinks: Vec<*mut xrt_frame_sink>,
    ir_sinks: Vec<*mut xrt_frame_sink>,
    offset_ns: i64,
    first_slam_frame: Option<SyncSender<()>>,
    /// The hub streams while its cameras are still being configured; nothing before the first
    /// frame showing the requested settings is fit for a tracker to initialise on.
    visual_ready: bool,
    ir_ready: bool,
    ir_frames: u64,
    visual_exposure: VisualAutoExposure,
    ir_exposure: IrAutoExposure,
}

unsafe extern "C" fn receive_frame(sink: *mut xrt_frame_sink, captured: *mut xrt_frame) {
    let source = unsafe { &mut *(sink as *mut CameraSource) };
    source.on_frame(captured);
}

impl CameraSource {
    fn host_timestamp_ns(&self, header: &FrameHeader) -> Option<i64> {
        let device_us = header.mid_exposure_us(0) as i64;
        let timestamp_ns = self.tracking.clock.lock().unwrap().to_host(device_us * 1_000 + self.offset_ns)?;
        (timestamp_ns <= now_ns()).then_some(timestamp_ns)
    }

    fn on_frame(&mut self, captured: *mut xrt_frame) {
        let (data, size) = unsafe { ((*captured).data, (*captured).size) };
        let Some(header) = FrameHeader::parse(unsafe { std::slice::from_raw_parts(data, size.min(HEADER_LEN)) }) else {
            return;
        };
        let Some(timestamp_ns) = self.host_timestamp_ns(&header) else { return };
        let Some(band) = FrameRef::band(captured, &header, timestamp_ns) else { return };
        eprintln!("Captured frame: {header:?}");
        if header.kind == Kind::Ir {
            self.on_ir_frame(&header, &band);
        } else {
            self.on_visual_frame(&header, &band);
        }
    }

    fn on_ir_frame(&mut self, header: &FrameHeader, band: &FrameRef) {
        let (exposure, gain) = self.tracking.camera_settings.ir();
        // self.ir_ready |= ready(header, exposure, gain);
        // eprintln!("[pimax/camera] IR: {:?}, ready: {}", header, self.ir_ready);
        // if !self.ir_ready {
        //     return;
        // }
        self.ir_frames += 1;
        if self.ir_frames % IR_AUTO_EXPOSURE_EVERY == 0 {
            self.ir_exposure.update(&self.tracking, header, band);
        }
        push_cams(band, &self.ir_sinks);
    }

    fn on_visual_frame(&mut self, header: &FrameHeader, band: &FrameRef) {
        let (exposure, gain) = self.tracking.camera_settings.visual();
        // self.visual_ready |= ready(header, exposure, gain);
        // eprintln!("[pimax/camera] Visual: {:?}, ready: {}", header, self.visual_ready);
        // if self.visual_sinks.is_empty() || !self.visual_ready {
        //     return;
        // }
        self.visual_exposure.update(&self.tracking, header, &band.cams(0, self.visual_sinks.len()));
        push_cams(band, &self.visual_sinks);
        if let Some(first_slam_frame) = self.first_slam_frame.take() {
            eprintln!("[pimax] first SLAM frame set pushed (exposure {} us)", header.exposure_us[0]);
            let _ = first_slam_frame.send(());
        }
    }
}

fn push_cams(band: &FrameRef, sinks: &[*mut xrt_frame_sink]) {
    for (cam, &sink) in sinks.iter().enumerate() {
        if !sink.is_null() {
            band.cams(cam, 1).push(sink);
        }
    }
}
