mod exposure;
pub mod camera_settings;
mod auto_exposure;
pub mod frame;
pub mod passthrough;
mod tap;

use crate::device::tracking::Tracking;
use crate::util::now_ns;
use exposure::{IrAutoExposure, VisualAutoExposure};
use frame::FrameRef;
use passthrough::PassthroughSink;
use pimax_protocol::calibration::SlamCalibration;
use tap::FrameTap;
use pimax_protocol::camera::{FrameHeader, HEADER_LEN, Kind, USB_PRODUCT};

use std::ffi::{CStr, c_char, c_void};
use std::ptr;
use std::sync::Arc;
use std::sync::atomic::Ordering;
use monado_sys::{xrt_frame, xrt_frame_context, xrt_frame_sink, xrt_fs, xrt_fs_capture_type, xrt_fs_stream_start, xrt_fs_stream_stop, xrt_prober, xrt_prober_device, xrt_prober_list_video_devices, xrt_prober_open_video_device, xrt_result};

/// About twice a second: how often the USB thread forwards settings, so the previous change
/// has landed before the next is judged.
const IR_AUTO_EXPOSURE_EVERY: u64 = 15;

pub struct Cameras {
    xfs: *mut xrt_fs,
    source: Option<Box<CameraSource>>,
}

impl Cameras {
    pub fn open(xp: *mut xrt_prober, tracking: &Tracking) -> Option<Self> {
        let mut finder = Finder { xfctx: tracking.graph.as_ptr(), xfs: ptr::null_mut() };
        unsafe { xrt_prober_list_video_devices(xp, Some(on_video_device), &mut finder as *mut _ as *mut c_void) };
        if finder.xfs.is_null() {
            return None;
        }
        Some(Self { xfs: finder.xfs, source: None })
    }

    pub fn start(&mut self, tracking: Arc<Tracking>, calibration: Option<&SlamCalibration>, offset_ns: i64) -> bool {
        let visual_sinks = tracking.slam.get().map_or(&[][..], |s| s.cam_sinks()).to_vec();
        let ir_sinks = tracking.constellation.get().map_or(&[][..], |c| c.frame_sinks()).to_vec();
        info!(
            "feeding {} tracking cameras to SLAM and {} to the constellation tracker",
            visual_sinks.len(),
            ir_sinks.len()
        );
        let passthrough = PassthroughSink::open(calibration, tracking.display_in_imu());
        let source = self.source.insert(Box::new(CameraSource {
            base: xrt_frame_sink { push_frame: Some(receive_frame) },
            tracking,
            visual_sinks,
            ir_sinks,
            offset_ns,
            ir_frames: 0,
            last_visual: (i64::MIN, i64::MIN),
            stale_visual: 0,
            visual_exposure: VisualAutoExposure::new(),
            ir_exposure: IrAutoExposure,
            tap: FrameTap::new(),
            passthrough,
        }));
        // The hub has a single layout and its frame rate is set over HID, so any mode will do.
        let started = unsafe {
            xrt_fs_stream_start(self.xfs, &mut source.base, xrt_fs_capture_type::XRT_FS_CAPTURE_TYPE_TRACKING, 0)
        };
        if started != xrt_result::XRT_SUCCESS {
            error!("tracking camera stream failed to start ({})", started.0);
            return false;
        }
        true
    }
}

impl Drop for Cameras {
    fn drop(&mut self) {
        unsafe { xrt_fs_stream_stop(self.xfs) };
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
    ir_frames: u64,
    /// Last visual frame sent to SLAM: device mid-exposure (us) and host time (ns). Basalt aborts on a frame that is
    /// not newer than the previous one, so such a frame is dropped here.
    last_visual: (i64, i64),
    stale_visual: u64,
    visual_exposure: VisualAutoExposure,
    ir_exposure: IrAutoExposure,
    tap: Option<FrameTap>,
    passthrough: Option<PassthroughSink>,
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
        trace!("received frame: {:?}", unsafe { std::slice::from_raw_parts(data, size.min(HEADER_LEN)) });
        let Some(header) = FrameHeader::parse(unsafe { std::slice::from_raw_parts(data, size.min(HEADER_LEN)) }) else {
            return;
        };
        let Some(timestamp_ns) = self.host_timestamp_ns(&header) else { return };
        let Some(band) = FrameRef::band(captured, &header, timestamp_ns) else { return };
        if header.kind == Kind::Ir {
            self.on_ir_frame(&header, &band);
        } else {
            self.on_visual_frame(&header, &band, timestamp_ns);
        }
        trace!("finished processing frame: {timestamp_ns}");
    }

    fn on_ir_frame(&mut self, header: &FrameHeader, band: &FrameRef) {
        self.ir_frames += 1;
        if self.ir_frames % IR_AUTO_EXPOSURE_EVERY == 0 {
            self.ir_exposure.update(&self.tracking, header, band);
        }
        push_cams(band, &self.ir_sinks);
    }

    fn on_visual_frame(&mut self, header: &FrameHeader, band: &FrameRef, timestamp_ns: i64) {
        // A repeated or reordered frame (device time not newer), or one whose host time maps earlier than the last
        // because the clock estimate moved between the two conversions, would make Basalt abort.
        let device_us = header.mid_exposure_us(0) as i64;
        let (last_us, last_ns) = self.last_visual;
        if device_us <= last_us || timestamp_ns <= last_ns {
            self.stale_visual += 1;
            if self.stale_visual <= 5 || self.stale_visual.is_power_of_two() {
                warn!(
                    "dropping visual frame #{}: device {device_us} us (last {last_us}), host {timestamp_ns} ns (last {last_ns})",
                    self.stale_visual
                );
            }
            return;
        }
        self.last_visual = (device_us, timestamp_ns);
        self.visual_exposure.update(&self.tracking, header, &band.cams(0, self.visual_sinks.len()));
        trace!("pushing frame to SLAM tracker");
        push_cams(band, &self.visual_sinks);
        if let Some(tap) = &mut self.tap {
            tap.push(timestamp_ns, band);
        }
        if let Some(pt) = self.passthrough.as_mut() {
            pt.push(band, timestamp_ns);
        }
        if !self.visual_sinks.is_empty() && !self.tracking.slam_frames_started.load(Ordering::Relaxed) {
            info!("first slam frame received");
            self.tracking.slam_frames_started.store(true, Ordering::Release);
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
