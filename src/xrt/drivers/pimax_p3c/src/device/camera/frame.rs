use crate::xrt::*;
use pimax_protocol::camera::{CAM_H, CAM_W, FrameHeader, N_CAMS};

use std::cell::UnsafeCell;
use std::ptr::{self, NonNull};
use monado_sys::{u_frame_create_roi, xrt_format, xrt_frame, xrt_frame_context, xrt_frame_context_destroy_nodes, xrt_frame_reference, xrt_frame_sink, xrt_offset, xrt_rect, xrt_sink_push_frame, xrt_size};

/// Join every thread that pushes into the graph before dropping it. Nodes are broken apart
/// newest first, so add a source after the sinks it feeds.
pub struct Graph {
    /// Boxed: the nodes keep its address.
    xfctx: Box<UnsafeCell<xrt_frame_context>>,
}

unsafe impl Send for Graph {}
unsafe impl Sync for Graph {}

impl Graph {
    pub fn new() -> Self {
        Self { xfctx: Box::new(UnsafeCell::new(xrt_frame_context { nodes: ptr::null_mut() })) }
    }

    pub fn as_ptr(&self) -> *mut xrt_frame_context {
        self.xfctx.get()
    }
}

impl Drop for Graph {
    fn drop(&mut self) {
        unsafe { xrt_frame_context_destroy_nodes(self.xfctx.get()) };
    }
}

pub struct FrameRef(NonNull<xrt_frame>);

impl FrameRef {
    /// The hub's YUYV is really an 8-bit image of twice the width
    pub fn band(captured: *mut xrt_frame, header: &FrameHeader, timestamp_ns: i64) -> Option<Self> {
        let (width, height) = unsafe { ((*captured).width, (*captured).height) };
        let y0 = header.image_y0();
        if (width as usize * 2) < CAM_W * N_CAMS || (height as usize) < y0 + CAM_H {
            return None;
        }
        let whole = Self::roi(captured, 0, 0, width, height);
        let l8 = unsafe { &mut *whole.as_ptr() };
        l8.width *= 2;
        l8.format = xrt_format::XRT_FORMAT_L8;
        l8.timestamp = timestamp_ns;
        l8.source_timestamp = timestamp_ns;
        l8.source_sequence = header.frame_counter as u64;
        Some(Self::roi(whole.as_ptr(), 0, y0 as u32, (CAM_W * N_CAMS) as u32, CAM_H as u32))
    }

    pub fn cams(&self, first: usize, count: usize) -> Self {
        let view = Self::roi(self.as_ptr(), (first * CAM_W) as u32, 0, (count * CAM_W) as u32, CAM_H as u32);
        unsafe { (*view.as_ptr()).source_id = first as u64 };
        view
    }

    fn roi(frame: *mut xrt_frame, x: u32, y: u32, w: u32, h: u32) -> Self {
        let roi = xrt_rect {
            offset: xrt_offset { w: x as i32, h: y as i32 },
            extent: xrt_size { w: w as i32, h: h as i32 },
        };
        let mut xf: *mut xrt_frame = ptr::null_mut();
        unsafe { u_frame_create_roi(frame, roi, &mut xf) };
        Self(NonNull::new(xf).expect("u_frame_create_roi failed to allocate"))
    }

    pub fn rows(&self) -> impl Iterator<Item = &[u8]> {
        let frame = unsafe { &*self.as_ptr() };
        (0..frame.height as usize).map(move |y| unsafe {
            std::slice::from_raw_parts(frame.data.add(y * frame.stride), frame.width as usize)
        })
    }

    pub fn as_ptr(&self) -> *mut xrt_frame {
        self.0.as_ptr()
    }

    /// `sink` takes its own reference if it keeps the frame.
    pub fn push(&self, sink: *mut xrt_frame_sink) {
        unsafe { xrt_sink_push_frame(sink, self.as_ptr()) };
    }
}

impl Drop for FrameRef {
    fn drop(&mut self) {
        let mut frame = self.as_ptr();
        unsafe { xrt_frame_reference(&mut frame, ptr::null_mut()) };
    }
}
