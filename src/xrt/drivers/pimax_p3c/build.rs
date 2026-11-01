use std::path::{Path, PathBuf};
use std::{env, fs};

/// The xrt_config_*.h headers are generated at configure time and their
/// location differs between the CMake and Meson generators, so find one
/// and derive the include root from it.
fn find_config_include(build_dir: &Path) -> Option<PathBuf> {
    fn walk(dir: &Path, depth: u32) -> Option<PathBuf> {
        if depth == 0 {
            return None;
        }
        for entry in fs::read_dir(dir).ok()? {
            let path = entry.ok()?.path();
            if path.is_dir() {
                if let Some(hit) = walk(&path, depth - 1) {
                    return Some(hit);
                }
            } else if path.file_name()? == "xrt_config_have.h" {
                return path.parent()?.parent().map(Path::to_path_buf);
            }
        }
        None
    }
    walk(build_dir, 8)
}

fn emit_driver_cfgs(drivers_header: &Path) {
    let header = fs::read_to_string(drivers_header)
        .unwrap_or_else(|e| panic!("could not read {}: {e}", drivers_header.display()));
    println!("cargo:rustc-check-cfg=cfg(monado_driver, values(any()))");
    for driver in header
        .lines()
        .filter_map(|l| l.trim().strip_prefix("#define XRT_BUILD_DRIVER_"))
    {
        println!("cargo:rustc-cfg=monado_driver=\"{}\"", driver.trim().to_lowercase());
    }
}

fn main() {
    let manifest = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap());

    let src = env::var_os("MONADO_SRC")
        .map(PathBuf::from)
        .unwrap_or_else(|| manifest.ancestors().nth(4).unwrap().to_path_buf());

    let build = env::var_os("MONADO_BUILD")
        .map(PathBuf::from)
        .unwrap_or_else(|| src.join("build"));

    assert!(
        src.join("src/xrt/include/xrt/xrt_device.h").exists(),
        "Monado source not found at {}. Did you run \
         `git submodule update --init --recursive`? \
         Override with MONADO_SRC=<path>.",
        src.display()
    );

    let config_inc = find_config_include(&build).unwrap_or_else(|| {
        panic!(
            "Could not find xrt_config_have.h under {}.\n\
             Configure Monado first:\n  \
             cmake -B {} -S {} -DCMAKE_BUILD_TYPE=Debug\n\
             Override the build dir with MONADO_BUILD=<path>.",
            build.display(),
            build.display(),
            src.display()
        )
    });

    // Some Monado structs (os_mutex, so u_sink_debug) change layout with NDEBUG; match the build being linked.
    // RelWithDebInfo also defines NDEBUG, so read the per-config flags rather than the type name.
    let cache = fs::read_to_string(build.join("CMakeCache.txt")).unwrap_or_default();
    let build_type = cache
        .lines()
        .find_map(|l| l.strip_prefix("CMAKE_BUILD_TYPE:STRING="))
        .unwrap_or_default()
        .to_uppercase();
    let ndebug = cache
        .lines()
        .find_map(|l| l.strip_prefix(&format!("CMAKE_C_FLAGS_{build_type}:STRING=")))
        .is_some_and(|flags| flags.split_whitespace().any(|f| f == "-DNDEBUG"));
    let ndebug_flag = if ndebug { "-DNDEBUG" } else { "-UNDEBUG" };

    let drivers_header = config_inc.join("xrt/xrt_config_drivers.h");
    emit_driver_cfgs(&drivers_header);

    let include_dirs = [
        src.join("src/xrt/include"),
        src.join("src/xrt/auxiliary"),
        src.join("src/xrt/tracking"),
        src.join("src/xrt/drivers"),
        src.join("src/xrt/targets/helpers"),
        config_inc,
        manifest.clone(),
    ];

    let out = PathBuf::from(env::var("OUT_DIR").unwrap());
    let static_fns = out.join("static_fns.c");

    let bindings = bindgen::Builder::default()
        .header("wrapper.h")
        .clang_arg("-std=gnu11")
        // os_threading.h (pulled in by u_sink.h) uses pthread_setname_np.
        .clang_arg("-D_GNU_SOURCE")
        .clang_arg(ndebug_flag)
        .clang_args(include_dirs.iter().map(|d| format!("-I{}", d.display())))

        .allowlist_type("xrt_.*")
        .allowlist_type("t_slam_.*")
        .allowlist_type("t_camera_.*")
        .allowlist_type("t_constellation_.*")
        .allowlist_type("t_blob.*")
        .allowlist_type("t_rift_blobwatch_.*")
        .allowlist_type("t_builder.*")
        .allowlist_type("u_sink_debug")
        .allowlist_type("u_var_draggable_u16")
        .allowlist_type("os_hid_device")
        .allowlist_type("m_clock_observation")
        .allowlist_type("m_clock_windowed_skew_tracker")

        .allowlist_function("xrt_.*")
        .allowlist_function("t_constellation_tracker_.*")
        .allowlist_function("t_rift_blobwatch_create")
        .allowlist_function("u_sink_simple_queue_create")
        .allowlist_function("u_sink_debug_.*")
        .allowlist_function("t_slam_.*")
        .allowlist_function("u_frame_.*")
        .allowlist_function("u_device_.*")
        .allowlist_function("u_system_devices_get_ht_device_.*")
        .allowlist_function("t_builder_open_system_static_roles")
        .allowlist_function("u_distortion_mesh_.*")
        .allowlist_function("u_compute_distortion_rift_fov")
        .allowlist_function("u_var_.*")
        .allowlist_function("u_autoexpgain_.*")
        .allowlist_function("m_predict_.*")
        .allowlist_function("m_clock_windowed_skew_tracker_.*")
        .allowlist_function("math_.*")
        .allowlist_function("m_relation_chain_.*")
        .allowlist_function("os_monotonic_get_ns")
        .allowlist_function("u_log")
        .allowlist_function("u_file_get_config_dir")
        .allowlist_function("u_json_get(_string_into_array|_pose)?")
        .allowlist_function("cJSON_(Parse|Delete)")
        .allowlist_function("debug_get_(bool_|num_|log_)?option")
        .allowlist_function("os_hid_(read|write|destroy)")
        .allowlist_function("steamvr_lh_create_devices")
        .allowlist_function("multi_create_tracking_override")
        .allowlist_function("udcap_create_devices")

        .allowlist_var("XRT_.*")
        .allowlist_var("MATH_GRAVITY_M_S2")
        .allowlist_var("PIMAX_.*")
        .allowlist_var("VALVE_VID")
        .allowlist_var("VIVE_WATCHMAN_DONGLE.*")

        .bitfield_enum("xrt_space_relation_flags")
        .bitfield_enum("xrt_blend_mode")

        .default_enum_style(bindgen::EnumVariation::NewType {
            is_bitfield: false,
            is_global: false,
        })
        .derive_default(true)
        .derive_debug(true)
        .layout_tests(true)
        .wrap_static_fns(true)
        .wrap_static_fns_path(&static_fns)
        .blocklist_item("FP_.*")          // math.h macro collisions
        .blocklist_type("max_align_t")    // known bindgen layout-test false positive
        .parse_callbacks(Box::new(bindgen::CargoCallbacks::new()))
        .generate()
        .expect("bindgen failed");

    bindings
        .write_to_file(out.join("bindings.rs"))
        .expect("could not write bindings");

    cc::Build::new()
        .file(&static_fns)
        .std("gnu11")
        .define("_GNU_SOURCE", None)
        .flag(ndebug_flag)
        .includes(&include_dirs)
        .warnings(false)
        .compile("pimax_static_fns");

    println!("cargo:rerun-if-changed=wrapper.h");
    println!("cargo:rerun-if-changed=pimax_interface.h");
    println!("cargo:rerun-if-env-changed=MONADO_SRC");
    println!("cargo:rerun-if-env-changed=MONADO_BUILD");
    println!("cargo:rerun-if-changed={}", build.join("CMakeCache.txt").display());
    println!("cargo:rerun-if-changed={}", drivers_header.display());
}