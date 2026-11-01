use crate::device::session::Interfaces;
use crate::xrt::os_hid::OsHid;
use crate::xrt::{
    XRT_MAX_DEVICES_PER_PROBE, cJSON, xrt_bus_type, xrt_device, xrt_device_destroy, xrt_prober,
    xrt_prober_device, xrt_prober_found_func_t, xrt_prober_open_hid_interface,
};
use crate::{device, lighthouse, xrt};
use pimax_protocol::pimax_device::PimaxP3CDevice;
use pimax_protocol::{
    CommandDevice, ControllerStatusStream, HmdStatusStream, IFACE_COMMAND, IFACE_DISPLAY_LOG,
    IFACE_MCU_LOG, IFACE_STATUS_CONTROLLER, IFACE_STATUS_HMD, LogStream, pimax_device,
};
use std::os::raw::c_int;
use std::ptr;
use crate::device::hmd::PimaxP3CHmdDisplay;

const _: xrt_prober_found_func_t = Some(pimax_found);

pub fn is_usb(dev: *mut xrt_prober_device, vendor_id: u32, product_id: u32) -> bool {
    let dev = unsafe { &*dev };
    dev.bus == xrt_bus_type::XRT_BUS_TYPE_USB
        && u32::from(dev.vendor_id) == vendor_id
        && u32::from(dev.product_id) == product_id
}

fn find_display_mcu(
    devices: &[*mut xrt_prober_device],
    device: PimaxP3CDevice,
) -> Option<*mut xrt_prober_device> {
    devices
        .iter()
        .copied()
        .find(|&d| is_usb(d, device.vid as u32, device.display_pid as u32))
}

fn open_hid(xp: *mut xrt_prober, dev: *mut xrt_prober_device, iface: c_int) -> Option<OsHid> {
    let mut hid = ptr::null_mut();
    if unsafe { xrt_prober_open_hid_interface(xp, dev, iface, &mut hid) } != 0 {
        return None;
    }
    unsafe { OsHid::from_raw(hid) }
}

fn open_interfaces(
    xp: *mut xrt_prober,
    main_mcu: *mut xrt_prober_device,
    display_mcu: Option<*mut xrt_prober_device>,
    hmd_identifier: PimaxP3CHmdDisplay,
) -> Option<Interfaces> {
    let imu_hmd = open_hid(xp, main_mcu, IFACE_STATUS_HMD)?;
    let imu_controller = open_hid(xp, main_mcu, IFACE_STATUS_CONTROLLER);
    let mcu_log = open_hid(xp, main_mcu, IFACE_MCU_LOG);
    let panel_log = display_mcu.and_then(|d| open_hid(xp, d, IFACE_DISPLAY_LOG));
    let cmd = open_hid(xp, main_mcu, IFACE_COMMAND)?;
    Some(Interfaces {
        cmd: CommandDevice::new(cmd),
        hmd_status_stream: HmdStatusStream::new(imu_hmd),
        controller_status_stream: imu_controller.map(ControllerStatusStream::new),
        mcu_log: mcu_log.map(LogStream::new),
        panel_log: panel_log.map(LogStream::new),
        hmd_identifier,
    })
}

pub fn destroy(mut xdev: *mut xrt_device) {
    unsafe { xrt_device_destroy(&mut xdev) };
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn pimax_found(
    xp: *mut xrt_prober,
    devices: *mut *mut xrt_prober_device,
    device_count: usize,
    index: usize,
    _attached_data: *mut cJSON,
    out_xdevs: *mut *mut xrt_device,
) -> c_int {
    let devices = unsafe { std::slice::from_raw_parts(devices, device_count) };
    let main_mcu = devices[index];
    let (pimax_device_type, hmd_identifier) = match unsafe { (*main_mcu).product_id } as u32 {
        xrt::PIMAX_HID_PID_P3C10 => (pimax_device::P3C10, PimaxP3CHmdDisplay::CrystalSuper50PPD),
        xrt::PIMAX_HID_PID_P3C9 => (pimax_device::P3C9, PimaxP3CHmdDisplay::CrystalLight),
        xrt::PIMAX_HID_PID_K10 => (pimax_device::K10, PimaxP3CHmdDisplay::DreamAirSE),
        xrt::PIMAX_HID_PID_K11 => (pimax_device::K11, PimaxP3CHmdDisplay::DreamAir),
        _ => return 0,
    };
    let display_mcu = find_display_mcu(devices, pimax_device_type);
    let Some(interfaces) = open_interfaces(xp, main_mcu, display_mcu, hmd_identifier) else {
        error!("failed to open the HID interfaces");
        return 0;
    };

    let cap = XRT_MAX_DEVICES_PER_PROBE as usize;
    let mut xdevs = device::create_devices(xp, interfaces);
    if xdevs.is_empty() {
        return 0;
    }
    let fitting = xdevs.len().min(cap);
    xdevs.drain(fitting..).for_each(destroy);
    #[cfg(monado_driver = "steamvr_lighthouse")]
    lighthouse::add_devices(xp, devices, &mut xdevs, cap);

    unsafe { std::slice::from_raw_parts_mut(out_xdevs, xdevs.len()) }.copy_from_slice(&xdevs);
    xdevs.len() as c_int
}
