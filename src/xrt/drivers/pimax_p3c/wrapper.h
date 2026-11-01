#pragma once

#include "xrt/xrt_device.h"
#include "xrt/xrt_defines.h"
#include "xrt/xrt_prober.h"
#include "xrt/xrt_frame.h"
#include "xrt/xrt_frameserver.h"
#include "xrt/xrt_tracking.h"

#include "util/u_device.h"
#include "util/u_distortion_mesh.h"
#include "util/u_var.h"
#include "util/u_logging.h"
#include "util/u_debug.h"
#include "util/u_file.h"
#include "util/u_json.h"
#include "math/m_predict.h"
#include "math/m_api.h"
#include "math/m_space.h"
#include "math/m_clock_tracking.h"
#include "os/os_time.h"
#include "os/os_hid.h"

#include "pimax_interface.h"
#include "util/u_system_helpers.h"
#include "target_builder_helpers.h"

#include "tracking/t_tracking.h"
#include "util/u_frame.h"

#include "tracking/t_constellation.h"
#include "constellation/t_constellation_tracker.h"
#include "constellation/t_rift_blobwatch.h"
#include "util/u_sink.h"

#include "util/u_autoexpgain.h"

#include "xrt/xrt_config_drivers.h"
#ifdef XRT_BUILD_DRIVER_STEAMVR_LIGHTHOUSE
#include "xrt/xrt_system.h"
#include "steamvr_lh/steamvr_lh_interface.h"
#include "vive/vive_common.h"
#include "multi_wrapper/multi.h"
#endif
#ifdef XRT_BUILD_DRIVER_UDCAP
#include "udcap/udcap_interface.h"
#endif
