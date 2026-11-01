use crate::prober::{destroy, is_usb};
use crate::util::{option_bool, option_str};
use crate::xrt::math::XRT_POSE_IDENTITY;
use crate::xrt::{
    VALVE_VID, VIVE_WATCHMAN_DONGLE, VIVE_WATCHMAN_DONGLE_GEN2, multi_create_tracking_override,
    steamvr_lh_create_devices, xrt_device, xrt_device_name, xrt_device_type, xrt_input_name,
    xrt_pose, xrt_prober, xrt_prober_device, xrt_result, xrt_system_devices,
    xrt_tracking_override_type,
};
use std::ffi::CStr;

fn watchman_dongle_present(devices: &[*mut xrt_prober_device]) -> bool {
    devices.iter().any(|&d| {
        is_usb(d, VALVE_VID, VIVE_WATCHMAN_DONGLE)
            || is_usb(d, VALVE_VID, VIVE_WATCHMAN_DONGLE_GEN2)
    })
}

fn create_trackers(
    xp: *mut xrt_prober,
    devices: &[*mut xrt_prober_device],
    cap: usize,
) -> Vec<*mut xrt_device> {
    if !option_bool("PIMAX_LIGHTHOUSE", true) || !watchman_dongle_present(devices) {
        return Vec::new();
    }
    let mut xsysd = Box::<xrt_system_devices>::default();
    if unsafe { steamvr_lh_create_devices(xp, &mut *xsysd) } != xrt_result::XRT_SUCCESS {
        warn!("SteamVR lighthouse driver failed, no lighthouse devices");
        return Vec::new();
    }
    let mut trackers = Vec::new();
    for &xdev in &xsysd.static_xdevs[..xsysd.static_xdev_count] {
        if trackers.len() == cap {
            destroy(xdev);
            continue;
        }
        let dev = unsafe { &mut *xdev };
        if dev.name == xrt_device_name::XRT_DEVICE_VIVE_TRACKER
            && dev.device_type == xrt_device_type::XRT_DEVICE_TYPE_ANY_HAND_CONTROLLER
        {
            dev.device_type = xrt_device_type::XRT_DEVICE_TYPE_GENERIC_TRACKER;
        }
        trackers.push(xdev);
    }
    trackers
}

#[cfg(monado_driver = "udcap")]
fn create_gloves(trackers: &[*mut xrt_device]) -> Vec<*mut xrt_device> {
    use crate::xrt::udcap_create_devices;
    let (mut left, mut right) = (std::ptr::null_mut(), std::ptr::null_mut());
    unsafe { udcap_create_devices(trackers.as_ptr(), trackers.len(), &mut left, &mut right) };
    [left, right].into_iter().filter(|g| !g.is_null()).collect()
}

fn serial_of(xdev: *mut xrt_device) -> String {
    let serial = unsafe { &(*xdev).serial };
    unsafe { CStr::from_ptr(serial.as_ptr()) }
        .to_string_lossy()
        .into_owned()
}

fn override_serials() -> Vec<String> {
    option_str("PIMAX_LH_OVERRIDE")
        .map(|s| {
            s.split(',')
                .map(|s| s.trim().to_owned())
                .filter(|s| !s.is_empty())
                .collect()
        })
        .unwrap_or_default()
}

fn pose_input_name(tracker: *mut xrt_device) -> xrt_input_name {
    let dev = unsafe { &*tracker };
    let inputs = if dev.inputs.is_null() {
        &[][..]
    } else {
        unsafe { std::slice::from_raw_parts(dev.inputs, dev.input_count as usize) }
    };
    let generic = xrt_input_name::XRT_INPUT_GENERIC_TRACKER_POSE;
    if inputs.iter().any(|i| i.name == generic) {
        generic
    } else {
        inputs.first().map_or(generic, |i| i.name)
    }
}

fn apply_override(xdevs: &mut [*mut xrt_device], trackers: &[*mut xrt_device]) {
    let Some(tracker) = trackers
        .iter()
        .copied()
        .find(|&t| {
            unsafe {
                (*t).device_type == xrt_device_type::XRT_DEVICE_TYPE_HMD
            }
        })
    else {
        let found: Vec<_> = trackers.iter().map(|&t| {
            unsafe {
                format!(
                    "{} {:?} {:?}",
                    CStr::from_ptr((*t).serial.as_ptr())
                        .to_string_lossy()
                        .into_owned(),
                    (*t).device_type,
                    (*(*t).tracking_origin).type_,
                )
            }
        }).collect();
        info!("no lighthouse faceplate found (have {found:?})");
        return;
    };
    let Some(hmd_idx) = xdevs.iter().position(|&d| !unsafe { (*d).hmd }.is_null()) else {
        return;
    };

    let mut offset = XRT_POSE_IDENTITY;
    let wrapped = unsafe {
        multi_create_tracking_override(
            xrt_tracking_override_type::XRT_TRACKING_OVERRIDE_ATTACHED,
            xdevs[hmd_idx],
            tracker,
            pose_input_name(tracker),
            &mut offset,
        )
    };
    if wrapped.is_null() {
        warn!("failed to create lighthouse tracking override, keeping native HMD tracking");
        return;
    }
    info!(
        "HMD tracking overridden by lighthouse device {}",
        serial_of(tracker)
    );
    // The wrapper owns the HMD from here on and destroys it along with itself.
    xdevs[hmd_idx] = wrapped;
}

pub fn add_devices(
    xp: *mut xrt_prober,
    devices: &[*mut xrt_prober_device],
    xdevs: &mut Vec<*mut xrt_device>,
    cap: usize,
) {
    let trackers = create_trackers(xp, devices, cap.saturating_sub(xdevs.len()));
    apply_override(xdevs, &trackers);
    #[cfg(monado_driver = "udcap")]
    {
        let gloves = create_gloves(&trackers);
        if xdevs.len() + trackers.len() + gloves.len() <= cap {
            xdevs.splice(1..1, gloves);
        } else {
            gloves.into_iter().for_each(destroy);
        }
    }
    xdevs.extend(trackers);
}
