use crate::device::hmd::PimaxP3CHmdDisplay;
use crate::device::session::Interfaces;
use crate::xrt::os_hid::OsHid;
use monado_sys::{
    cJSON, t_builder, t_builder_open_system_static_roles, t_builder_options, u_device_assign_xdev_roles,
    u_system_devices_get_ht_device_conforming_left, u_system_devices_get_ht_device_conforming_right,
    u_system_devices_get_ht_device_unobstructed_left, u_system_devices_get_ht_device_unobstructed_right,
    xrt_builder, xrt_builder_estimate, xrt_bus_type, xrt_device, xrt_device_destroy, xrt_frame_context,
    xrt_prober, xrt_prober_device, xrt_prober_lock_list, xrt_prober_open_hid_interface,
    xrt_prober_unlock_list, xrt_result, xrt_result_t, xrt_system_devices, xrt_tracking_origin,
};
use crate::device;
use pimax_protocol::pimax_device::PimaxP3CDevice;
use pimax_protocol::{
    CommandDevice, ControllerStatusStream, HmdStatusStream, IFACE_COMMAND, IFACE_DISPLAY_LOG,
    IFACE_MCU_LOG, IFACE_STATUS_CONTROLLER, IFACE_STATUS_HMD, LogStream, pimax_device,
};
use std::ffi::c_char;
use std::os::raw::c_int;
use std::ptr;

const PIMAX_VID: u32 = 0x34A4;
const PIMAX_HID_PID_P3C9: u32 = 0x0018;
const PIMAX_HID_PID_P3C10: u32 = 0x0040;
const PIMAX_HID_PID_K10: u32 = 0x0042;
const PIMAX_HID_PID_K11: u32 = 0x0044;

pub fn is_usb(dev: *mut xrt_prober_device, vendor_id: u32, product_id: u32) -> bool {
    let dev = unsafe { &*dev };
    dev.bus == xrt_bus_type::XRT_BUS_TYPE_USB
        && u32::from(dev.vendor_id) == vendor_id
        && u32::from(dev.product_id) == product_id
}

pub fn destroy(mut xdev: *mut xrt_device) {
    unsafe { xrt_device_destroy(&mut xdev) };
}

fn model_of(product_id: u32) -> Option<(PimaxP3CDevice, PimaxP3CHmdDisplay)> {
    Some(match product_id {
        PIMAX_HID_PID_P3C10 => (pimax_device::P3C10, PimaxP3CHmdDisplay::CrystalSuper50PPD),
        PIMAX_HID_PID_P3C9 => (pimax_device::P3C9, PimaxP3CHmdDisplay::CrystalLight),
        PIMAX_HID_PID_K10 => (pimax_device::K10, PimaxP3CHmdDisplay::DreamAirSE),
        PIMAX_HID_PID_K11 => (pimax_device::K11, PimaxP3CHmdDisplay::DreamAir),
        _ => return None,
    })
}

fn find_main_mcu(
    devices: &[*mut xrt_prober_device],
) -> Option<(*mut xrt_prober_device, PimaxP3CDevice, PimaxP3CHmdDisplay)> {
    devices.iter().copied().find_map(|d| {
        let dev = unsafe { &*d };
        if dev.bus != xrt_bus_type::XRT_BUS_TYPE_USB || u32::from(dev.vendor_id) != PIMAX_VID {
            return None;
        }
        model_of(u32::from(dev.product_id)).map(|(ty, model)| (d, ty, model))
    })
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
    model: PimaxP3CHmdDisplay,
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
        model,
    })
}

fn create_devices(
    xp: *mut xrt_prober,
    devices: &[*mut xrt_prober_device],
    cap: usize,
) -> Vec<*mut xrt_device> {
    crate::live::init();
    let Some((main_mcu, device_type, model)) = find_main_mcu(devices) else {
        return Vec::new();
    };
    let display_mcu = find_display_mcu(devices, device_type);
    let Some(interfaces) = open_interfaces(xp, main_mcu, display_mcu, model) else {
        error!("failed to open the HID interfaces");
        return Vec::new();
    };

    let mut xdevs = device::create_devices(xp, interfaces);
    let fitting = xdevs.len().min(cap);
    xdevs.drain(fitting..).for_each(destroy);
    #[cfg(XRT_BUILD_DRIVER_STEAMVR_LIGHTHOUSE)]
    if !xdevs.is_empty() {
        crate::lighthouse::add_devices(xp, devices, &mut xdevs, cap);
    }
    xdevs
}

fn with_locked_list<R>(
    xp: *mut xrt_prober,
    f: impl FnOnce(&[*mut xrt_prober_device]) -> R,
) -> Result<R, xrt_result_t> {
    let mut list = ptr::null_mut();
    let mut count = 0;
    let xret = unsafe { xrt_prober_lock_list(xp, &mut list, &mut count) };
    if xret != xrt_result::XRT_SUCCESS {
        return Err(xret);
    }
    let devices = if list.is_null() { &[][..] } else { unsafe { std::slice::from_raw_parts(list, count) } };
    let r = f(devices);
    let xret = unsafe { xrt_prober_unlock_list(xp, &mut list) };
    if xret != xrt_result::XRT_SUCCESS {
        return Err(xret);
    }
    Ok(r)
}

unsafe extern "C" fn estimate_system(
    _xb: *mut xrt_builder,
    _config: *mut cJSON,
    xp: *mut xrt_prober,
    estimate: *mut xrt_builder_estimate,
) -> xrt_result_t {
    let estimate = unsafe { &mut *estimate };
    *estimate = xrt_builder_estimate::default();
    match with_locked_list(xp, |devices| find_main_mcu(devices).is_some()) {
        Ok(found) => {
            estimate.certain.head = found;
            estimate.maybe.left = found;
            estimate.maybe.right = found;
            xrt_result::XRT_SUCCESS
        }
        Err(xret) => xret,
    }
}

unsafe extern "C" fn open_system_impl(
    _xb: *mut xrt_builder,
    _config: *mut cJSON,
    xp: *mut xrt_prober,
    _origin: *mut xrt_tracking_origin,
    xsysd: *mut xrt_system_devices,
    _xfctx: *mut xrt_frame_context,
    tbo: *mut t_builder_options,
) -> xrt_result_t {
    let xsysd = unsafe { &mut *xsysd };
    let tbo = unsafe { &mut *tbo };

    let free = &mut xsysd.static_xdevs[xsysd.static_xdev_count..];
    let created = match with_locked_list(xp, |devices| create_devices(xp, devices, free.len())) {
        Ok(created) => created,
        Err(xret) => return xret,
    };
    if created.is_empty() {
        error!("failed to create Pimax devices");
        return xrt_result::XRT_ERROR_DEVICE_CREATION_FAILED;
    }
    free[..created.len()].copy_from_slice(&created);
    xsysd.static_xdev_count += created.len();
    info!("created {} Pimax device(s)", created.len());

    let (mut head, mut eyes, mut face, mut left, mut right, mut gamepad) = (-1, -1, -1, -1, -1, -1);
    unsafe {
        u_device_assign_xdev_roles(
            xsysd.static_xdevs.as_mut_ptr(),
            xsysd.static_xdev_count,
            &mut head,
            &mut eyes,
            &mut face,
            &mut left,
            &mut right,
            &mut gamepad,
        )
    };
    let role = |idx: c_int| usize::try_from(idx).map_or(ptr::null_mut(), |i| xsysd.static_xdevs[i]);

    if head < 0 {
        error!("unable to find the HMD");
        return xrt_result::XRT_ERROR_DEVICE_CREATION_FAILED;
    }
    tbo.head = role(head);
    tbo.eyes = role(eyes);
    tbo.face = role(face);
    tbo.left = role(left);
    tbo.right = role(right);
    tbo.gamepad = role(gamepad);

    let ht = &mut tbo.hand_tracking;
    unsafe {
        ht.unobstructed.left = u_system_devices_get_ht_device_unobstructed_left(xsysd);
        ht.unobstructed.right = u_system_devices_get_ht_device_unobstructed_right(xsysd);
        ht.conforming.left = u_system_devices_get_ht_device_conforming_left(xsysd);
        ht.conforming.right = u_system_devices_get_ht_device_conforming_right(xsysd);
    }

    xrt_result::XRT_SUCCESS
}

unsafe extern "C" fn destroy_builder(xb: *mut xrt_builder) {
    drop(unsafe { Box::from_raw(xb.cast::<t_builder>()) });
}

struct DriverList([*const c_char; 1]);
// SAFETY: the pointers are to 'static string literals and are never written through.
unsafe impl Sync for DriverList {}
static DRIVER_LIST: DriverList = DriverList([c"pimax_p3c".as_ptr()]);

#[unsafe(no_mangle)]
pub extern "C" fn t_builder_pimax_p3c_create() -> *mut xrt_builder {
    let tb = Box::new(t_builder {
        base: xrt_builder {
            estimate_system: Some(estimate_system),
            open_system: Some(t_builder_open_system_static_roles),
            destroy: Some(destroy_builder),
            identifier: c"pimax_p3c".as_ptr(),
            name: c"Pimax P3C (Crystal Super/Light, Dream Air/SE) devices builder".as_ptr(),
            driver_identifiers: DRIVER_LIST.0.as_ptr().cast_mut(),
            driver_identifier_count: DRIVER_LIST.0.len() as _,
            ..Default::default()
        },
        open_system_static_roles: Some(open_system_impl),
    });
    Box::into_raw(tb).cast::<xrt_builder>()
}
