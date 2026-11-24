//! Pimax P3C (Crystal Super/Light, Dream Air/SE) driver
#![cfg(XRT_BUILD_DRIVER_PIMAX_P3C)]

#[macro_use]
extern crate monado_sys;

setup_logging!("PIMAX");

pub mod device;
pub mod config;
pub mod xrt;
mod builder;
mod util;
mod live;

#[cfg(XRT_BUILD_DRIVER_STEAMVR_LIGHTHOUSE)]
mod lighthouse;
