use crate::config;
use crate::builder::{destroy, is_usb};
use crate::util::option_bool;
use crate::xrt::math::XRT_POSE_IDENTITY;
use crate::xrt::{
    VALVE_VID, VIVE_WATCHMAN_DONGLE, VIVE_WATCHMAN_DONGLE_GEN2, XRT_DEVICE_NAME_LEN, cJSON_Delete,
    cJSON_Parse, multi_create_tracking_override, steamvr_lh_create_devices, u_json_get,
    u_json_get_pose, u_json_get_string_into_array, xrt_device, xrt_device_name, xrt_device_type,
    xrt_input_name, xrt_pose, xrt_prober, xrt_prober_device, xrt_result, xrt_system_devices,
    xrt_tracking_override_type,
};
use std::ffi::{CStr, CString, c_char};
use std::io;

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

#[derive(Default)]
struct OverrideFile {
    tracker_device_serial: Option<String>,
    offset: Option<xrt_pose>,
}

fn override_file(hmd_serial: &str) -> String {
    format!("tracking_override/{hmd_serial}.json")
}

fn parse_override_file(json: &str) -> Result<OverrideFile, String> {
    let json = CString::new(json).map_err(|e| e.to_string())?;
    let root = unsafe { cJSON_Parse(json.as_ptr()) };
    if root.is_null() {
        return Err("invalid JSON".into());
    }
    let get = |key: &CStr| unsafe { u_json_get(root, key.as_ptr()) };
    let mut file = OverrideFile::default();
    let mut result = Ok(());

    let serial = get(c"tracker_device_serial");
    if !serial.is_null() {
        let mut buf = [0 as c_char; XRT_DEVICE_NAME_LEN as usize];
        if unsafe { u_json_get_string_into_array(serial, buf.as_mut_ptr(), buf.len()) } {
            let serial = unsafe { CStr::from_ptr(buf.as_ptr()) };
            file.tracker_device_serial = Some(serial.to_string_lossy().into_owned());
        } else {
            result = Err("tracker_device_serial is not a string".into());
        }
    }

    let offset = get(c"offset");
    if !offset.is_null() {
        let mut pose = XRT_POSE_IDENTITY;
        if unsafe { u_json_get_pose(offset, &mut pose) } {
            file.offset = Some(pose);
        } else {
            result = Err("offset needs orientation {x, y, z, w} and position {x, y, z}".into());
        }
    }

    unsafe { cJSON_Delete(root) };
    result.map(|()| file)
}

fn load_override_file(hmd_serial: &str) -> OverrideFile {
    let file = override_file(hmd_serial);
    match config::read(&file) {
        Ok(json) => parse_override_file(&json).unwrap_or_else(|e| {
            warn!("{file}: {e}; using defaults");
            OverrideFile::default()
        }),
        Err(e) if e.kind() == io::ErrorKind::NotFound => OverrideFile::default(),
        Err(e) => {
            warn!("{e}; using defaults");
            OverrideFile::default()
        }
    }
}

fn apply_override(xdevs: &mut [*mut xrt_device], trackers: &[*mut xrt_device]) {
    let Some(hmd_idx) = xdevs.iter().position(|&d| !unsafe { (*d).hmd }.is_null()) else {
        return;
    };
    let hmd_serial = serial_of(xdevs[hmd_idx]);
    let file = load_override_file(&hmd_serial);

    let tracker = match &file.tracker_device_serial {
        Some(wanted) => {
            let found = trackers.iter().copied().find(|&t| serial_of(t) == *wanted);
            if found.is_none() {
                warn!("{}: tracker {wanted} not found", override_file(&hmd_serial));
            }
            found
        }
        None => trackers
            .iter()
            .copied()
            .find(|&t| unsafe { (*t).device_type == xrt_device_type::XRT_DEVICE_TYPE_HMD }),
    };
    let Some(tracker) = tracker else {
        let found: Vec<_> = trackers
            .iter()
            .map(|&t| unsafe {
                format!(
                    "{} {:?} {:?}",
                    serial_of(t),
                    (*t).device_type,
                    (*(*t).tracking_origin).type_,
                )
            })
            .collect();
        info!("no lighthouse faceplate found (have {found:?})");
        return;
    };

    let mut offset = file.offset.unwrap_or(XRT_POSE_IDENTITY);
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
    xdevs[hmd_idx] = wrapped;
    let tracker = unsafe { &mut *tracker };
    if tracker.device_type == xrt_device_type::XRT_DEVICE_TYPE_HMD {
        tracker.device_type = xrt_device_type::XRT_DEVICE_TYPE_UNKNOWN;
    }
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
