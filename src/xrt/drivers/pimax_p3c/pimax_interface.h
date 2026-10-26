#pragma once
#include "xrt/xrt_device.h"
#include "xrt/xrt_prober.h"
#ifdef __cplusplus
extern "C" {
#endif

#define PIMAX_VID 0x34A4
// Two product id pairs share the same protocol; each main MCU comes with its own display MCU.
#define PIMAX_HID_PID_P3C9 0x0018
#define PIMAX_HID_PID_P3C10 0x0040
#define PIMAX_HID_PID_K10 0x0042
#define PIMAX_HID_PID_K11 0x0044

int
pimax_found(struct xrt_prober *xp,
            struct xrt_prober_device **devices,
            size_t device_count,
            size_t index,
            cJSON *attached_data,
            struct xrt_device **out_xdevs);

#ifdef __cplusplus
}
#endif
