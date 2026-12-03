// Copyright 2026, Beyley Cardellio
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Implementation of the main logic for the constellation tracker.
 * @author Beyley Cardellio <ep1cm1n10n123@gmail.com>
 * @ingroup tracking
 */

#include "xrt/xrt_config_build.h"
#include "xrt/xrt_defines.h"

#include "util/u_time.h"

#include "math/m_predict.h"
#include "math/m_vec3.h"

#include "constellation/correspondence_search.h"

#include "t_constellation_tracker_internal.hpp"
#include "t_constellation_tracker_dataset.hpp"

#ifdef XRT_FEATURE_RERUN
#include "constellation_tracker_rerun.hpp"
#endif

#include <atomic>
#include <mutex>
#include <algorithm>
#include <limits>
#include <string>
#include <cstring>


namespace xrt::tracking::constellation {

DEBUG_GET_ONCE_LOG_OPTION(constellation_tracker_log, "CONSTELLATION_TRACKER_LOG", U_LOGGING_WARN)
DEBUG_GET_ONCE_OPTION(constellation_tracker_data_recorder_output, "CONSTELLATION_TRACKER_DATA_RECORDER_OUTPUT", "")
// Prior gate for accepted solves (see prior_gate_accepts); 0 degrees disables it.
DEBUG_GET_ONCE_NUM_OPTION(constellation_prior_gate_deg, "CONSTELLATION_PRIOR_GATE_DEG", 25)
DEBUG_GET_ONCE_NUM_OPTION(constellation_prior_gate_cm, "CONSTELLATION_PRIOR_GATE_CM", 25)
DEBUG_GET_ONCE_NUM_OPTION(constellation_prior_gate_gap_ms, "CONSTELLATION_PRIOR_GATE_GAP_MS", 500)
// Delay (ms) and minimum consecutive shallow-search failures before deep search runs for a lost device.
// Upstream hardcoded 1000 ms and 10 failures (~333-1333 ms recovery lag after occlusion).
DEBUG_GET_ONCE_NUM_OPTION(constellation_deep_search_delay_ms, "CONSTELLATION_DEEP_SEARCH_DELAY_MS", 200)
DEBUG_GET_ONCE_NUM_OPTION(constellation_deep_search_min_fails, "CONSTELLATION_DEEP_SEARCH_MIN_FAILS", 2)
// Separate gravity-aligned tilt gate (deg) to reject near-planar LED ring flips tighter than yaw; 0 disables it.
DEBUG_GET_ONCE_NUM_OPTION(constellation_prior_gate_tilt_deg, "CONSTELLATION_PRIOR_GATE_TILT_DEG", 20)
// Covariance-scaled prior gate (multiplier on 1-sigma prior uncertainty); 0 disables scaling and uses fixed DEG/CM.
DEBUG_GET_ONCE_NUM_OPTION(constellation_prior_gate_cov_sigma, "CONSTELLATION_PRIOR_GATE_COV_SIGMA", 4)
DEBUG_GET_ONCE_NUM_OPTION(constellation_prior_gate_min_deg, "CONSTELLATION_PRIOR_GATE_MIN_DEG", 25)
DEBUG_GET_ONCE_NUM_OPTION(constellation_prior_gate_max_deg, "CONSTELLATION_PRIOR_GATE_MAX_DEG", 50)
DEBUG_GET_ONCE_NUM_OPTION(constellation_prior_gate_min_cm, "CONSTELLATION_PRIOR_GATE_MIN_CM", 25)
DEBUG_GET_ONCE_NUM_OPTION(constellation_prior_gate_max_cm, "CONSTELLATION_PRIOR_GATE_MAX_CM", 45)
// Re-acquisition may not land this close to another device that is being tracked, unless its orientation agrees
// with the device's own IMU-carried prediction; 0 disables the check. Needs the prior gate on (DEG > 0).
DEBUG_GET_ONCE_NUM_OPTION(constellation_reacquire_exclude_cm, "CONSTELLATION_REACQUIRE_EXCLUDE_CM", 6)
DEBUG_GET_ONCE_NUM_OPTION(constellation_reacquire_agree_deg, "CONSTELLATION_REACQUIRE_AGREE_DEG", 45)
// 2D cross-projection check during re-acquisition: refuse if the claimed blobs fall on another tracked device's
// projected LEDs in this camera (catches mirror-image false solves that land >8 cm off the other device's origin).
DEBUG_GET_ONCE_BOOL_OPTION(constellation_reacquire_2d_blob_check, "CONSTELLATION_REACQUIRE_2D_BLOB_CHECK", true)
// Exclusion radius while the device's prior is untrusted (escape, and re-acquisition until the fusion has a prior).
// 15 cm refused the right controller's own solves while it pointed at the left hand (2026-11-25, 11-15 cm apart);
// mirrored-ring mis-solves landed within about 2 cm.
DEBUG_GET_ONCE_NUM_OPTION(constellation_reacquire_strict_cm, "CONSTELLATION_REACQUIRE_STRICT_CM", 8)
// Consecutive rejected solves that agree with each other (within the gate) after which the prior counts as lost and the
// device is re-acquired from them; 0 disables it.
DEBUG_GET_ONCE_NUM_OPTION(constellation_prior_gate_escape, "CONSTELLATION_PRIOR_GATE_ESCAPE", 5)
// Seconds after a device's first optical solve during which fusion is still settling and escape triggers after
// 2 agreeing exposures (~40 ms) instead of waiting for the steady-state streak; 0 disables.
DEBUG_GET_ONCE_NUM_OPTION(constellation_prior_gate_startup_s, "CONSTELLATION_PRIOR_GATE_STARTUP_S", 5)
/*
 * Re-acquisition is not gated (the prior gate is bypassed after CONSTELLATION_PRIOR_GATE_GAP_MS), so one wrong
 * correspondence — the other controller's mirror-image ring, a depth-ambiguous 3-LED solve — used to be accepted
 * outright and drag the fusion with it. A candidate that moved farther than this from the last known pose has to be
 * confirmed by a second, independent exposure before it is accepted. 0 disables the check.
 */
DEBUG_GET_ONCE_NUM_OPTION(constellation_jump_confirm_cm, "CONSTELLATION_JUMP_CONFIRM_CM", 25)
DEBUG_GET_ONCE_NUM_OPTION(constellation_jump_confirm_deg, "CONSTELLATION_JUMP_CONFIRM_DEG", 25)
// Two solves are the same candidate when they agree within this.
DEBUG_GET_ONCE_NUM_OPTION(constellation_jump_agree_cm, "CONSTELLATION_JUMP_AGREE_CM", 5)
DEBUG_GET_ONCE_NUM_OPTION(constellation_jump_agree_deg, "CONSTELLATION_JUMP_AGREE_DEG", 5)
/*
 * A held controller is about an arm's length from the head, so a solve farther than this from the tracking origin is
 * more likely a bad correspondence than a real move and needs three agreeing exposures. Set down and walked away
 * from still re-acquires, one exposure later. 0 disables the check.
 */
DEBUG_GET_ONCE_NUM_OPTION(constellation_head_max_cm, "CONSTELLATION_HEAD_MAX_CM", 130)
// Linear (m/s) and angular (rad/s) velocity thresholds above which fast-path blob recovery is skipped.
// Upstream defaults (5 m/s, 2*pi rad/s) drop fast wrist flicks (e.g. Beat Saber swings).
DEBUG_GET_ONCE_NUM_OPTION(constellation_fast_shake_m_s, "CONSTELLATION_FAST_SHAKE_M_S", 12)
DEBUG_GET_ONCE_NUM_OPTION(constellation_fast_shake_rad_s, "CONSTELLATION_FAST_SHAKE_RAD_S", 18)
// Cross-camera same-exposure pose seeding & stereo 2-LED rescue: when another camera in the same mosaic
// solves a device in the same exposure (< 1 ms, matching SensorFusion::kKeyframeGroupingToleranceNs), project
// that world pose into this camera to match >= 2 LEDs and feed them into the shared SensorFusion keyframe.
DEBUG_GET_ONCE_BOOL_OPTION(constellation_multicam_seed, "CONSTELLATION_MULTICAM_SEED", true)
DEBUG_GET_ONCE_NUM_OPTION(constellation_multicam_min_blobs, "CONSTELLATION_MULTICAM_MIN_BLOBS", 2)
DEBUG_GET_ONCE_NUM_OPTION(constellation_multicam_max_reproj_px, "CONSTELLATION_MULTICAM_MAX_REPROJ_PX", 6)

// Unconditionally present to allow warning that the feature is not enabled.
DEBUG_GET_ONCE_BOOL_OPTION(constellation_tracker_enable_rerun, "CONSTELLATION_TRACKER_RERUN_ENABLE", false)
#ifdef XRT_FEATURE_RERUN
DEBUG_GET_ONCE_BOOL_OPTION(constellation_tracker_rerun_spawn, "CONSTELLATION_TRACKER_RERUN_SPAWN", true)
#endif

/*
 *
 * Helper functions
 *
 */

//! Gets the gravity vector of a pose, in the pose's local frame.
static void
get_pose_gravity_vector(xrt_pose &T_world_pose, xrt_vec3 &gravity)
{
	// Extract the gravity vector from the pose's orientation
	gravity = XRT_VEC3_UNIT_Y;

	xrt_quat T_pose_world_orientation;
	math_quat_invert(&T_world_pose.orientation, &T_pose_world_orientation);

	math_quat_rotate_vec3(&T_pose_world_orientation, &gravity, &gravity);
}

static uint32_t
num_blobs_for_device(CameraSample &sample, t_constellation_device_id_t device_id)
{
	uint32_t out_num_blobs = 0;
	for (uint32_t i = 0; i < sample.blob_count; i++) {
		t_blob &b = sample.blobs[i];
		if (b.matched_device_id == device_id) {
			out_num_blobs++;
		}
	}
	return out_num_blobs;
}

/*!
 * Sort key used to search for the devices closest to the camera first, since a near device covers more of the image and
 * is the one most likely to explain the blobs. Devices we have no prediction for sort last.
 *
 * @note The prediction is stored on the sample, so this is usable from the slow thread as well, where the fast thread's
 *       predictions are no longer being recomputed.
 */
static float
device_state_camera_distance_sqrd(const DeviceState *device_state)
{
	if (device_state == nullptr || !device_state->Tcv_cam_device_predicted.has_value()) {
		return std::numeric_limits<float>::infinity();
	}

	return m_vec3_len_sqrd(device_state->Tcv_cam_device_predicted->pose.position);
}

/*!
 * Collects the tracker's devices into @p out_devices, ordered nearest-camera-first for @p sample.
 *
 * The caller must hold @ref ConstellationTracker::device_lock for as long as it uses the result, since these are
 * borrowed pointers into @ref ConstellationTracker::devices.
 */
static uint32_t
collect_devices_nearest_first(ConstellationTracker *tracker,
                              CameraSample &sample,
                              std::array<Device *, XRT_CONSTELLATION_MAX_DEVICES> &out_devices)
{
	uint32_t device_count = 0;
	for (std::unique_ptr<Device> &device : tracker->devices) {
		assert(device_count < out_devices.max_size());
		out_devices[device_count++] = device.get();
	}

	std::stable_sort(out_devices.data(), out_devices.data() + device_count, [&sample](Device *x, Device *y) {
		return device_state_camera_distance_sqrd(sample.getDeviceState(x->id).value_or(nullptr)) <
		       device_state_camera_distance_sqrd(sample.getDeviceState(y->id).value_or(nullptr));
	});

	return device_count;
}

extern "C" void *
run_room_calibration_func(void *ptr)
{
	ConstellationTracker *tracker = static_cast<ConstellationTracker *>(ptr);
	auto &calib = tracker->rig_calibration;

	rig_calibration::CalibrationResult result;
	if (!calib->optimize(result)) {
		std::unique_lock<os::Mutex> lock(tracker->rig_calibration_lock);

		CT_ERROR(tracker, "Offline sensor calibration failed!");
		tracker->running_calibration = false;
		return nullptr;
	}

	for (const auto &calibration_camera : result.cameras) {
		if (calibration_camera.optimized) {
			auto &camera =
			    tracker->mosaics[calibration_camera.mosaic_idx]->cameras[calibration_camera.camera_idx];

			std::unique_lock<os::Mutex> cam_lock(camera->processing_lock);
			camera->locked_data.has_concrete_pose = true;
			// Copy the OpenCV pose in
			camera->locked_data.Txr_origin_cam = calibration_camera.Tcv_world_cam;
			// Convert to OpenXR
			math_pose_convert_from_opencv(&camera->locked_data.Txr_origin_cam,
			                              &camera->locked_data.Txr_origin_cam);
		}
	}

	{
		std::unique_lock<os::Mutex> lock(tracker->rig_calibration_lock);
		tracker->running_calibration = false;
	}

	std::shared_lock devices_lock(tracker->device_lock);
	for (auto &device : tracker->devices) {
		// Re-enable all devices now that setup is done.
		device->enabled.store(true);

		if (device->id == result.device_id) {
			// A known model -> IMU rotation stays at its seed (identity: this is the only place that sets the
			// stored calibration); the calibration then only refines the IMU intrinsics.
			device->sensor_fusion->setDeviceImuCalibration(sensor_fusion::DeviceImuCalibration{
			    .accel_bias = result.imu.accel_bias,
			    .gyro_bias = result.imu.gyro_bias,
			    .accel_scale = result.imu.accel_scale,
			    .Qcv_model_imu =
			        device->params.imu_extrinsics_known ? xrt_quat_f64{0.0, 0.0, 0.0, 1.0} : result.imu.Qcv_model_imu,
			});
		}
	}

	return nullptr;
}

/*
 *
 * CameraSample implementations
 *
 */

std::optional<DeviceState *>
CameraSample::getDeviceState(t_constellation_device_id_t device_id)
{
	for (uint32_t i = 0; i < this->device_count; i++) {
		if (this->device_states[i].device_id == device_id) {
			return &this->device_states[i];
		}
	}

	return std::nullopt;
}

DeviceState &
CameraSample::putDeviceState(t_constellation_device_id_t device_id)
{
	assert(this->device_count < XRT_CONSTELLATION_MAX_DEVICES);

	DeviceState &new_device_state = this->device_states[this->device_count++];
	new_device_state = {
	    .device_id = device_id,
	    .Txr_world_device_prior = std::nullopt,
	    .found_pose = std::nullopt,
	    .needs_slow_processing = false,
	};

	return new_device_state;
}


CameraSample::CameraSample(t_blob_observation &blobservation, Camera *camera)
{
	// Copy the blob observation into this sample, since we need the data to be safe.
	this->source = blobservation.source;
	this->id = blobservation.id;
	this->sequence_id = blobservation.sequence_id;
	this->timestamp_ns = blobservation.timestamp_ns;
	memcpy(blobs, blobservation.blobs, sizeof(t_blob) * blobservation.num_blobs);
	this->blob_count = blobservation.num_blobs;

	// Get the camera pose
	this->Txr_world_cam = camera->getWorldPose(blobservation.timestamp_ns, &this->Txr_world_cam_covariance);

	this->device_states = {};
	this->device_count = 0;

	auto mosaic = camera->mosaic.lock();
	U_ASSERT_WEAK_PTR_THROW(mosaic, "Camera's mosaic was destroyed while we still had a sample referencing it");

	this->mosaic_index = mosaic->index;
	this->camera_index = camera->index;
}

void
CameraSample::markMatchingBlobs(ConstellationTracker *ct,
                                t_constellation_tracker_led_model &led_model,
                                t_constellation_device_id_t device_id,
                                pose_metrics_blob_match_info &blob_match_info)
{
	// First clear existing blob labels for this device
	for (uint32_t i = 0; i < this->blob_count; i++) {
		t_blob &b = this->blobs[i];

		// Skip blobs which already have an ID not belonging to this device
		if (b.matched_device_id != device_id) {
			continue;
		}

		if (b.matched_device_led_id != XRT_CONSTELLATION_INVALID_LED_ID) {
			// @todo is this needed?
			// b.prev_led_id = b.led_id;
		}

		b.matched_device_led_id = XRT_CONSTELLATION_INVALID_LED_ID;
		b.matched_device_id = XRT_CONSTELLATION_INVALID_DEVICE_ID;
	}

	// Iterate the visible LEDs and mark matching blobs with this device ID and LED ID
	for (int i = 0; i < blob_match_info.num_visible_leds; i++) {
		pose_metrics_visible_led_info &led_info = blob_match_info.visible_leds[i];
		t_constellation_tracker_led *led = led_info.led;

		if (led_info.matched_blob != NULL) {
			t_blob *b = led_info.matched_blob;

			b->matched_device_led_id = led->id;
			b->matched_device_id = device_id;

			CT_DEBUG(ct, "Marking LED %d/%d at %f,%f angle %f now %d (was %d)", device_id, led->id,
			         b->center_distorted.x, b->center_distorted.y, RAD_TO_DEG(acosf(led_info.facing_dot)),
			         b->matched_device_led_id, /* b->prev_led_id */ -1);
		} else {
			CT_DEBUG(ct, "No blob for device %d LED %d @ %f,%f size %f px angle %f", device_id, led->id,
			         led_info.pos_px_undistorted.x, led_info.pos_px_undistorted.y,
			         2 * led_info.led_radius_px_undistorted, RAD_TO_DEG(acosf(led_info.facing_dot)));
		}
	}
}

/*
 *
 * Camera implementations
 *
 */

Camera::Camera(ConstellationTracker *tracker,
               std::weak_ptr<CameraMosaic> mosaic,
               const t_constellation_tracker_camera &camera_params,
               enum u_logging_level *log_level_ptr,
               uint32_t index)
    : tracker(tracker), mosaic(mosaic), calibration(camera_params.calibration), index(index)
{
	struct t_camera_model_params calib_true;
	t_camera_model_params_from_t_camera_calibration(&this->calibration, &calib_true);
	this->model = camera_model_init(calibration.image_size_pixels.w, calibration.image_size_pixels.h, &calib_true);

	this->locked_data = {
	    .Txr_origin_cam = camera_params.pose_in_origin,
	    .has_concrete_pose = camera_params.has_concrete_pose,
	};

	this->slow_processing_thread_data.cs = correspondence_search_new(log_level_ptr, &this->model);
	this->fast_processing_thread_data.cs = correspondence_search_new(log_level_ptr, &this->model);

	if (!this->tracker->deterministic) {
		if (os_thread_helper_init(&this->slow_processing_thread) < 0) {
			throw std::runtime_error("Slow processing thread failed to init");
		}
		if (os_thread_helper_init(&this->fast_processing_thread) < 0) {
			throw std::runtime_error("Fast processing thread failed to init");
		}

		if (os_thread_helper_start(&this->slow_processing_thread, constellation_tracker_camera_slow_thread,
		                           this) < 0) {
			throw std::runtime_error("Starting slow processing thread failed");
		}
		if (os_thread_helper_start(&this->fast_processing_thread, constellation_tracker_camera_fast_thread,
		                           this) < 0) {
			throw std::runtime_error("Starting fast processing thread failed");
		}
	}

	u_sink_debug_init(&this->slow_processing_thread_data.debug_sink);
	u_sink_debug_init(&this->fast_processing_thread_data.debug_sink);
}

Camera::~Camera()
{
	if (this->slow_processing_thread.initialized) {
		os_thread_helper_destroy(&this->slow_processing_thread);
	}

	if (this->fast_processing_thread.initialized) {
		os_thread_helper_destroy(&this->fast_processing_thread);
	}

	if (this->slow_processing_thread_data.cs) {
		correspondence_search_free(this->slow_processing_thread_data.cs);
		this->slow_processing_thread_data.cs = nullptr;
	}

	if (this->fast_processing_thread_data.cs) {
		correspondence_search_free(this->fast_processing_thread_data.cs);
		this->fast_processing_thread_data.cs = nullptr;
	}

	u_sink_debug_destroy(&this->slow_processing_thread_data.debug_sink);
	u_sink_debug_destroy(&this->fast_processing_thread_data.debug_sink);
}

std::optional<xrt_pose>
Camera::getWorldPose(timepoint_ns when_ns, std::optional<xrt_pose_covariance> *out_covariance)
{
	if (out_covariance != nullptr) {
		out_covariance->reset();
	}

	std::shared_ptr<CameraMosaic> mosaic = this->mosaic.lock();
	U_ASSERT_WEAK_PTR_RET(
	    mosaic, "Camera's mosaic was destroyed while we still had a pointer to it, this should never happen",
	    std::nullopt);

	auto Txr_world_origin = mosaic->getTrackingOriginPose(when_ns);
	if (!Txr_world_origin.has_value()) {
		return std::nullopt;
	}

	std::unique_lock<os::Mutex> lock(this->processing_lock);

	if (!this->locked_data.has_concrete_pose) {
		return std::nullopt;
	}

	xrt_pose Txr_world_cam;
	math_pose_transform(&Txr_world_origin.value(), &this->locked_data.Txr_origin_cam, &Txr_world_cam);

	if (out_covariance != nullptr) {
		if (auto Txr_world_origin_cov = mosaic->getTrackingOriginCovariance(when_ns)) {
			xrt_pose_covariance Txr_world_cam_cov;
			math_pose_covariance_transform_child(&Txr_world_origin.value(),         //
			                                     &this->locked_data.Txr_origin_cam, //
			                                     &Txr_world_origin_cov.value(),     //
			                                     &Txr_world_cam_cov);               //
			*out_covariance = Txr_world_cam_cov;
		}
	}

	return Txr_world_cam;
}

void
Camera::deferSampleToSlowThread(CameraSample &sample)
{
	os_thread_helper_lock(&this->slow_processing_thread);
	{
		if (this->slow_processing_thread_data.sample.has_value()) {
			// Warn that we're dropping a frame.
			CT_WARN(this->tracker,
			        "Dropping slow sample %" PRIu64 " at ts %" PRIi64 ". Tracker is likely running slow.",
			        this->slow_processing_thread_data.sample->id,
			        this->slow_processing_thread_data.sample->timestamp_ns);
		}

		this->slow_processing_thread_data.sample = sample;
		os_thread_helper_signal_locked(&this->slow_processing_thread);
	}
	os_thread_helper_unlock(&this->slow_processing_thread);
}

bool
Camera::tryDevicePose(Device *device,
                      CameraSample &sample,
                      DeviceState &device_state,
                      bool need_matching_ids,
                      const std::optional<xrt_space_relation> &Tcv_cam_device_prior,
                      const xrt_pose &Tcv_cam_device_candidate)
{
	bool success;
	pose_metrics score;
	if (Tcv_cam_device_prior.has_value()) {
		success = pose_metrics_evaluate_pose_with_prior( //
		    &score,                                      //
		    &Tcv_cam_device_candidate,                   //
		    false,                                       //
		    &Tcv_cam_device_prior.value().pose,          //
		    &device->prior_pos_error,                    //
		    &device->prior_rot_error,                    //
		    sample.blobs,                                //
		    sample.blob_count,                           //
		    &device->params.led_model,                   //
		    device->id,                                  //
		    sample.device_ids_by_distance.data(),        //
		    &this->model,                                //
		    NULL);                                       //
	} else {
		success = pose_metrics_evaluate_pose(     //
		    &score,                               //
		    &Tcv_cam_device_candidate,            //
		    sample.blobs,                         //
		    sample.blob_count,                    //
		    &device->params.led_model,            //
		    device->id,                           //
		    sample.device_ids_by_distance.data(), //
		    &this->model,                         //
		    NULL);                                //
	}

	// The actual call itself failed.
	if (!success) {
		return false;
	}

	bool was_good = POSE_HAS_FLAGS(&score, POSE_MATCH_GOOD | (need_matching_ids ? POSE_MATCH_LED_IDS : 0));
	bool was_strong = POSE_HAS_FLAGS(&score, POSE_MATCH_STRONG);

	if (was_good || was_strong) {
		return this->pushPose(        //
		    sample,                   //
		    device_state,             //
		    device,                   //
		    score,                    //
		    Tcv_cam_device_candidate, //
		    false);                   // was_optimized
	}

	return false;
}

bool
Camera::tryDeviceBlobRecovery(Device *device,
                              CameraSample &sample,
                              DeviceState &device_state,
                              const std::optional<xrt_space_relation> &Tcv_cam_device_prior)
{
	auto tracker = this->tracker;

	const uint32_t needed_blobs = 4;
	uint32_t num_blobs = 0;
	for (uint32_t index = 0; index < sample.blob_count; index++) {
		t_blob &b = sample.blobs[index];
		if (b.matched_device_id == device->id) {
			num_blobs++;

			if (num_blobs >= needed_blobs) {
				break;
			}
		}
	}
	if (num_blobs < needed_blobs) {
		return false;
	}

	// RANSAC-PnP with the matched blobs
	// The optimization should still be able to run with an identity pose.
	xrt_pose Tcv_cam_device =
	    Tcv_cam_device_prior
	        .value_or(xrt_space_relation{
	            .relation_flags = static_cast<xrt_space_relation_flags>(0),
	            .pose =
	                {
	                    .orientation = {.x = 0, .y = 1, .z = 0, .w = 0}, // 180 around Y, facing the camera
	                    .position = {0, 0, 1},
	                },
	            .linear_velocity = {},
	            .angular_velocity = {},
	        })
	        .pose;
	xrt_pose Tcv_cam_device_optimized;
	bool success = optimizePose(   //
	    tracker->log_level,        //
	    tracker->deterministic,    //
	    this->model,               //
	    Tcv_cam_device,            //
	    sample.blobs,              //
	    sample.blob_count,         //
	    &device->params.led_model, //
	    device->id,                //
	    Tcv_cam_device_optimized); //
	if (!success) {
		CT_DEBUG(tracker, "Camera %p RANSAC-PnP blob recovery for device %d from %u blobs failed", (void *)this,
		         device->id, sample.blob_count);
		return false;
	}

	CT_DEBUG(tracker, "Camera %p RANSAC-PnP blob recovery for device %d from %u blobs succeeded", (void *)this,
	         device->id, sample.blob_count);
	Tcv_cam_device = Tcv_cam_device_optimized;

	pose_metrics score;
	// Evaluate the pose, using the prior if available
	if (Tcv_cam_device_prior.has_value()) {
		success = pose_metrics_evaluate_pose_with_prior( //
		    &score,                                      //
		    &Tcv_cam_device,                             //
		    true,                                        //
		    &Tcv_cam_device_prior.value().pose,          //
		    &device->prior_pos_error,                    //
		    &device->prior_rot_error,                    //
		    sample.blobs,                                //
		    sample.blob_count,                           //
		    &device->params.led_model,                   //
		    device->id,                                  //
		    sample.device_ids_by_distance.data(),        //
		    &this->model,                                //
		    NULL);
	} else {
		success = pose_metrics_evaluate_pose(     //
		    &score,                               //
		    &Tcv_cam_device,                      //
		    sample.blobs,                         //
		    sample.blob_count,                    //
		    &device->params.led_model,            //
		    device->id,                           //
		    sample.device_ids_by_distance.data(), //
		    &this->model,                         //
		    NULL);                                //
	}

	// If the evaluate failed entirely, this isn't a success.
	if (!success) {
		return false;
	}

	/*
	 * @note I saw some cases where an otherwise valid solve was dropped because we didn't trust the RANSAC solve.
	 *       I don't think this will make things *worse*, but it seems to at least get some more valid solves
	 *       through, so this is fine for now, set as a constexpr bool for easy tweaking purposes.
	 *       Since a RANSAC has already made an assessment over the validity of the pose, and we already trust that
	 *       assessment, this shouldn't cause many problems. RANSAC is also only meaningful if more than 4 blobs
	 *       were matched in the RANSAC run, otherwise RANSAC did not even run.
	 */
	constexpr bool kAlwaysTrustRansac = true;

	if ((kAlwaysTrustRansac && score.matched_blobs > 4) || POSE_HAS_FLAGS(&score, POSE_MATCH_GOOD)) {
		CT_DEBUG(tracker, "Camera %p RANSAC-PnP recovered pose was good enough for device %d from %u blobs",
		         (void *)this, device->id, sample.blob_count);

		return this->pushPose( //
		    sample,             //
		    device_state,       //
		    device,             //
		    score,              //
		    Tcv_cam_device,     //
		    true);              // was_optimized
	} else {
		CT_DEBUG(tracker, "Camera %p RANSAC-PnP recovered pose for device %d from %u blobs was not good enough",
		         (void *)this, device->id, sample.blob_count);
	}

	return false;
}

bool
Camera::tryCrossCameraSeed(Device *device,
                           CameraSample &sample,
                           DeviceState &device_state,
                           const std::optional<xrt_pose> &Tcv_cam_world,
                           CameraMosaic *mosaic)
{
	if (!debug_get_bool_option_constellation_multicam_seed() || mosaic == nullptr || !Tcv_cam_world.has_value() ||
	    sample.blob_count == 0 || device->id < 0 ||
	    (size_t)device->id >= mosaic->last_exposure_solves.size()) {
		return false;
	}

	CameraMosaic::ExposureDeviceSolve seed{};
	{
		std::unique_lock<os::Mutex> lock(mosaic->exposure_solves_lock);
		seed = mosaic->last_exposure_solves[(size_t)device->id];
	}

	constexpr int64_t kSameExposureTolNs = U_TIME_1MS_IN_NS;
	if (!seed.valid || seed.camera_index == this->index ||
	    std::abs(sample.timestamp_ns - seed.timestamp_ns) >= kSameExposureTolNs) {
		return false;
	}

	xrt_pose Tcv_world_device;
	math_pose_convert_from_opencv(&seed.Txr_world_device, &Tcv_world_device);

	xrt_pose Tcv_cam_device;
	math_pose_transform(&Tcv_cam_world.value(), &Tcv_world_device, &Tcv_cam_device);

	pose_metrics_blob_match_info blob_match_info{};
	if (!pose_metrics_match_pose_to_blobs(          //
	        &Tcv_cam_device,                        //
	        sample.blobs,                           //
	        sample.blob_count,                      //
	        &device->params.led_model,              //
	        device->id,                             //
	        sample.device_ids_by_distance.data(),   //
	        &this->model,                           //
	        &blob_match_info)) {                    //
		return false;
	}

	uint32_t unique_matched_leds = 0;
	for (int i = 0; i < blob_match_info.num_visible_leds; i++) {
		if (blob_match_info.visible_leds[i].matched_blob != nullptr) {
			unique_matched_leds++;
		}
	}

	const uint32_t min_blobs =
	    (uint32_t)std::max<int64_t>(2, debug_get_num_option_constellation_multicam_min_blobs());
	if (blob_match_info.matched_blobs < min_blobs || unique_matched_leds < min_blobs) {
		return false;
	}

	const double max_reproj_px =
	    (double)std::max<int64_t>(1, debug_get_num_option_constellation_multicam_max_reproj_px());
	const double rms_px = std::sqrt(blob_match_info.reprojection_error / blob_match_info.matched_blobs);
	if (!std::isfinite(rms_px) || rms_px > max_reproj_px) {
		return false;
	}

	pose_metrics score{};
	score.matched_blobs = blob_match_info.matched_blobs;
	score.unmatched_blobs = blob_match_info.unmatched_blobs;
	score.visible_leds = blob_match_info.num_visible_leds;
	score.reprojection_error = blob_match_info.reprojection_error;
	score.match_flags = static_cast<enum pose_match_flags>(
	    POSE_MATCH_GOOD | (blob_match_info.degenerate_solution ? POSE_MATCH_DEGENERATE : 0) |
	    (blob_match_info.all_led_ids_matched ? POSE_MATCH_LED_IDS : 0));

	return this->pushPose(                             //
	    sample,                                        //
	    device_state,                                  //
	    device,                                        //
	    score,                                         //
	    Tcv_cam_device,                                //
	    blob_match_info.matched_blobs < 4,             // was_optimized
	    true);                                         // from_multicam_seed
}

void
Camera::handleStepComplete(CameraSample &sample)
{
	auto tracker = this->tracker;

#ifdef XRT_FEATURE_RERUN
	if (tracker->rerun_stream) {
		tracker->rerun_stream->logSample(*tracker, sample);
	}
#endif

	// Both callers hold `tracker->device_lock`, which is what lets this resolve the sample's devices.
	tracker->rig_calibration->pushCameraSample(tracker, sample);

	if (!tracker->checkSensorCalibration()) {
		CT_ERROR(tracker, "Sensor tried to do calibration but it failed.");
	}

	for (uint32_t i = 0; i < sample.device_count; i++) {
		auto &sample_device = sample.device_states[i];
		auto device_iter = std::find_if(
		    tracker->devices.begin(), tracker->devices.end(),
		    [&sample_device](const auto &device) { return sample_device.device_id == device->id; });
		// Skip removed devices
		if (device_iter == tracker->devices.end()) {
			continue;
		}
		auto &device = *device_iter;

		// Mark the device's found pose as handled.
		if (auto &found_pose = sample_device.found_pose) {
			if (!found_pose->handled) {
				device->sensor_fusion->pushCameraSample(tracker, sample);
			}

			found_pose->handled = true;
		}
	}
}

void
Camera::handleProcessingComplete(CameraSample &sample, const std::span<Device *> devices)
{
	std::shared_ptr<CameraMosaic> mosaic = this->mosaic.lock();
	U_ASSERT_WEAK_PTR_RET(mosaic,
	                      "Camera mosaic was destroyed while processing a sample, this should never happen since "
	                      "the mosaic owns the camera");

	int64_t sequence_id = static_cast<int64_t>(sample.sequence_id); // signed for math

	// Update the "was seen" states
	for (auto &device : devices) {
		const auto device_state = sample.getDeviceState(device->id);
		if (!device_state.has_value()) {
			continue;
		}

		std::lock_guard<os::Mutex> lock(device->data_lock);

		auto &per_camera_data =
		    device->locked_data.per_camera[(mosaic->index * XRT_TRACKING_MAX_CAMS) + this->index];

		// Only mark if this is the newest sample.
		if (device_state.value()->found_pose.has_value() &&
		    (!per_camera_data.last_seen_sequence_id.has_value() ||
		     sequence_id > per_camera_data.last_seen_sequence_id.value())) {
			per_camera_data.last_seen_sequence_id = sequence_id;
		}
	}
}

void
Camera::processSampleSlow(CameraSample &sample)
{
	ConstellationTracker *tracker = this->tracker;

	auto &data = this->slow_processing_thread_data;

	CT_TRACE(tracker, "Starting slow processing for camera %p with %u blobs", (void *)this, sample.blob_count);

	correspondence_search_set_blobs(data.cs, sample.blobs, sample.blob_count);
	// Copy in the device IDs by distance
	std::memcpy(                                  //
	    data.cs->device_ids_by_distance,          //
	    sample.device_ids_by_distance.data(),     //
	    sizeof(data.cs->device_ids_by_distance)); //

	std::shared_ptr<CameraMosaic> mosaic = this->mosaic.lock();
	U_ASSERT_WEAK_PTR_RET(mosaic,
	                      "Camera mosaic was destroyed while processing a sample, this should never happen since "
	                      "the mosaic owns the camera");

	std::shared_lock lock(tracker->device_lock);

	auto Txr_world_cam = sample.Txr_world_cam;
	std::optional<xrt_pose> Tcv_cam_world = std::nullopt;
	if (Txr_world_cam.has_value()) {
		xrt_pose Tcv_world_cam;
		math_pose_convert_from_opencv(&Txr_world_cam.value(), &Tcv_world_cam);
		Tcv_cam_world.emplace();
		math_pose_invert(&Tcv_world_cam, &Tcv_cam_world.value());
	}

	// Borrowed pointers, only valid while we hold the device lock taken above.
	std::array<Device *, XRT_CONSTELLATION_MAX_DEVICES> devices{};
	const uint32_t device_count = collect_devices_nearest_first(tracker, sample, devices);

	bool any_shallow_failed = false;

	for (int pass = 0; pass < 2; pass++) {
		for (uint32_t device_iter = 0; device_iter < device_count; device_iter++) {
			Device *device = devices[device_iter];

			// Device is not enabled.
			if (!device->enabled.load()) {
				continue;
			}

			// Do a shallow search first go around
			correspondence_search_flags search_flags =
			    pass == 0 ? CS_FLAG_SHALLOW_SEARCH : CS_FLAG_DEEP_SEARCH;

			{
				std::lock_guard<os::Mutex> lock(device->data_lock);

				auto &device_camera_data =
				    device->locked_data
				        .per_camera[(mosaic->index * XRT_TRACKING_MAX_CAMS) + this->index];
				int64_t sequence_id = static_cast<int64_t>(sample.sequence_id); // signed for math

				bool enable_slow_skip =
				    device->locked_data.last_known_pose.has_value() && // device has been seen
				    Txr_world_cam.has_value();                         // we have a pose

				if (enable_slow_skip) {
					const auto &last_known_pose = *device->locked_data.last_known_pose;

					time_duration_ns time_since_any_solve_ns =
					    sample.timestamp_ns - last_known_pose.timestamp_ns;

					bool seen_by_any_camera_recently =
					    time_since_any_solve_ns < (U_TIME_1MS_IN_NS * 150LL);
					bool seen_by_this_camera_recently =
					    device_camera_data.last_seen_sequence_id.has_value() &&
					    (sequence_id - device_camera_data.last_seen_sequence_id.value() <= 3);

					const int64_t deep_delay_ns =
					    debug_get_num_option_constellation_deep_search_delay_ms() * U_TIME_1MS_IN_NS;
					const int64_t deep_min_fails =
					    debug_get_num_option_constellation_deep_search_min_fails();
					const bool long_lost = time_since_any_solve_ns >= (U_TIME_1MS_IN_NS * 500LL);
					if (seen_by_any_camera_recently && !seen_by_this_camera_recently) {
						/*
						 * If the device has not been seen in the most recent 3 frames in this
						 * specific camera, and has been seen globally in the last 150ms, skip a
						 * shallow search for it.
						 */
						continue;
					} else if ((time_since_any_solve_ns < deep_delay_ns ||
					            (!long_lost && this->shallow_searches_failed.load() < deep_min_fails)) &&
					           (search_flags & CS_FLAG_DEEP_SEARCH)) {
						// Don't do a deep search until the device has been unseen for deep_delay_ns
						// and shallow search has failed deep_min_fails times (unless already long_lost).
						continue;
					}
				}
			}

			search_flags = (correspondence_search_flags)(search_flags | CS_FLAG_STOP_FOR_STRONG_MATCH);

			DeviceState *device_state_ptr = sample.getDeviceState(device->id).value_or(nullptr);
			// If there was no device state in the sample, that means this device appeared after the
			// constellation tracker started this sample, so we need to fill out the device state here.
			if (device_state_ptr == nullptr) {
				device_state_ptr = &sample.putDeviceState(device->id);

				// we need to do a slow process for this device since it wasn't present in the fast
				// processing
				device_state_ptr->needs_slow_processing = true;
			}
			DeviceState &device_state = *device_state_ptr;

			if (!device_state.needs_slow_processing) {
				// we already did a fast process for this device and it succeeded, so there is no need
				// to do a slow search
				continue;
			}

			xrt_pose Tcv_cam_device = XRT_POSE_IDENTITY;
			if (device_state.Txr_world_device_prior.has_value() && Txr_world_cam.has_value()) {
				xrt_pose Txr_cam_world;
				math_pose_invert(&Txr_world_cam.value(), &Txr_cam_world);

				xrt_pose Txr_cam_device;
				math_pose_transform(&Txr_cam_world, &device_state.Txr_world_device_prior.value(),
				                    &Txr_cam_device);

				math_pose_convert_from_opencv(&Txr_cam_device, &Tcv_cam_device);

				search_flags = (correspondence_search_flags)(search_flags | CS_FLAG_HAVE_POSE_PRIOR);
			}

			// Arbitrary threshold to prevent trusting a gravity vector if the device itself isn't confident
			// in it's own gravity.
			const float gravity_error_threshold_rad = DEG_TO_RAD(25.f);

			xrt_vec3 cv_camera_gravity_vector = {0.0, 1.0, 0.0};
			if ((search_flags & CS_FLAG_HAVE_POSE_PRIOR) != 0 &&
			    device->gravity_error_rad < gravity_error_threshold_rad) {
				// If we have a pose for the camera and we have a prior pose
				// (required by correspondence for search gravity matching)
				if (Txr_world_cam.has_value()) {
					xrt_pose Tcv_world_cam;
					math_pose_convert_from_opencv(&Txr_world_cam.value(), &Tcv_world_cam);

					// Acquire the camera's gravity vector under the processing lock
					get_pose_gravity_vector(Tcv_world_cam, cv_camera_gravity_vector);

					// Add in to check gravity
					search_flags =
					    (correspondence_search_flags)(search_flags | CS_FLAG_MATCH_GRAVITY);
				}
			}

			if (this->tryCrossCameraSeed(device, sample, device_state, Tcv_cam_world, mosaic.get())) {
				CT_DEBUG(tracker, "Camera %p slow processing for device %d succeeded via cross-camera seed",
				         (void *)this, device->id);
				device_state.needs_slow_processing = false;
				continue;
			}

			pose_metrics score;
			bool found_pose = correspondence_search_find_one_pose( //
			    data.cs,                                           //
			    device->search_model,                              //
			    search_flags,                                      //
			    &Tcv_cam_device,                                   //
			    &device->prior_pos_error,                          //
			    &device->prior_rot_error,                          //
			    &cv_camera_gravity_vector,                         //
			    device->gravity_error_rad,                         //
			    &score);                                           //
			if (found_pose) {
				found_pose = this->pushPose(sample,         //
				                            device_state,   //
				                            device,         //
				                            score,          //
				                            Tcv_cam_device, //
				                            false);         // was_optimized
			}
			if (found_pose) {

				// We found a pose for this device in this sample
				device_state.needs_slow_processing = false;
			} else {
				CT_TRACE(tracker, "Camera %p slow processing for device %d failed to find a pose",
				         (void *)this, device->id);

				if (search_flags & CS_FLAG_SHALLOW_SEARCH) {
					any_shallow_failed = true;
				}
			}
		}
	}

	if (any_shallow_failed) {
		this->shallow_searches_failed.fetch_add(1);
	} else {
		this->shallow_searches_failed.store(0);
	}

	for (uint32_t i = 0; i < sample.device_count; i++) {
		auto &device = sample.device_states[i];

		device.needs_slow_processing = false;
	}

	this->debugScribbleSample(sample, false);

	this->handleStepComplete(sample);

	this->handleProcessingComplete(sample, {devices.data(), device_count});
}

bool
Camera::processSampleFast(CameraSample &sample)
{
	ConstellationTracker *tracker = this->tracker;

	CT_TRACE(tracker, "Starting fast processing for camera %p with %u blobs", (void *)this, sample.blob_count);

	std::shared_ptr<CameraMosaic> mosaic = this->mosaic.lock();
	U_ASSERT_WEAK_PTR_RET(mosaic,
	                      "Camera mosaic was destroyed while processing a sample, this should never happen since "
	                      "the mosaic owns the camera",
	                      false);

	auto Txr_world_cam = sample.Txr_world_cam;
	auto Tcv_world_cam = Txr_world_cam;
	auto Tcv_cam_world = Txr_world_cam;
	if (Txr_world_cam.has_value()) {
		math_pose_convert_from_opencv(&Txr_world_cam.value(), &Tcv_world_cam.value());
		math_pose_invert(&Tcv_world_cam.value(), &Tcv_cam_world.value());
	}

	std::shared_lock lock(tracker->device_lock);

	// Figure out where all the devices are first, so we can then sort it.
	for (std::unique_ptr<Device> &device : tracker->devices) {
		xrt_space_relation device_predicted_relation = XRT_SPACE_RELATION_ZERO; //< AKA "the prior"
		optimizer::PoseCovarianceMatrix prior_cov = optimizer::PoseCovarianceMatrix::Zero();
		device->sensor_fusion->getKeyframeTrackedPose(sample.timestamp_ns, device_predicted_relation, &prior_cov);

		bool prior_pose_valid =
		    (device_predicted_relation.relation_flags &
		     (XRT_SPACE_RELATION_POSITION_VALID_BIT | XRT_SPACE_RELATION_ORIENTATION_VALID_BIT)) ==
		    (XRT_SPACE_RELATION_POSITION_VALID_BIT | XRT_SPACE_RELATION_ORIENTATION_VALID_BIT);

		std::optional<xrt_space_relation> Tcv_cam_device_predicted = std::nullopt; //< AKA "the prior"
		// Whether the prior pose is actually valid and we have a pose for the camera
		if (Tcv_cam_world.has_value() && prior_pose_valid) {
			xrt_space_relation Tcv_world_device_predicted = device_predicted_relation;
			math_space_relation_convert_from_opencv(&device_predicted_relation,
			                                        &Tcv_world_device_predicted);

			Tcv_cam_device_predicted.emplace(Tcv_world_device_predicted); // initialize it to a value
			math_pose_transform(&Tcv_cam_world.value(), &Tcv_world_device_predicted.pose,
			                    &Tcv_cam_device_predicted.value().pose);
			// @note technically we need to transform the velocities here but we aren't actually reading the
			//       values, just the magnitude rn so its fine.
		}

		auto &device_state = sample.putDeviceState(device->id);
		device_state.Txr_world_device_prior =
		    prior_pose_valid ? std::optional<xrt_pose>(device_predicted_relation.pose) : std::nullopt;
		if (prior_pose_valid) {
			const double pos_var = prior_cov(optimizer::kPosePosCovIndex, optimizer::kPosePosCovIndex) +
			                       prior_cov(optimizer::kPosePosCovIndex + 1, optimizer::kPosePosCovIndex + 1) +
			                       prior_cov(optimizer::kPosePosCovIndex + 2, optimizer::kPosePosCovIndex + 2);
			const double rot_var = prior_cov(optimizer::kPoseRotCovIndex, optimizer::kPoseRotCovIndex) +
			                       prior_cov(optimizer::kPoseRotCovIndex + 1, optimizer::kPoseRotCovIndex + 1) +
			                       prior_cov(optimizer::kPoseRotCovIndex + 2, optimizer::kPoseRotCovIndex + 2);
			if (std::isfinite(pos_var) && pos_var > 0.0) {
				device_state.prior_pos_sigma_cm = static_cast<float>(std::sqrt(pos_var) * 100.0);
			}
			if (std::isfinite(rot_var) && rot_var > 0.0) {
				device_state.prior_rot_sigma_deg =
				    static_cast<float>(std::sqrt(rot_var) * (180.0 / M_PI));
			}
		}
		device_state.Tcv_cam_device_predicted = Tcv_cam_device_predicted;
	}

	// Borrowed pointers, only valid while we hold the device lock taken above.
	std::array<Device *, XRT_CONSTELLATION_MAX_DEVICES> devices{};
	const uint32_t device_count = collect_devices_nearest_first(tracker, sample, devices);

	{
		uint32_t written_device_ids = 0;
		for (uint32_t i = 0; i < device_count; i++) {
			const auto device = devices[i];
			const auto device_state = sample.getDeviceState(device->id).value();

			// Only write the ID if the device has a pose in camera space.
			if (device_state->Tcv_cam_device_predicted.has_value() &&
			    device_state->Tcv_cam_device_predicted->relation_flags &
			        XRT_SPACE_RELATION_POSITION_VALID_BIT) {
				sample.device_ids_by_distance[written_device_ids++] = device->id;
			}
		}
		for (uint32_t i = written_device_ids; i < XRT_CONSTELLATION_MAX_DEVICES; i++) {
			sample.device_ids_by_distance[i] = XRT_CONSTELLATION_INVALID_DEVICE_ID;
		}
	}

	bool need_slow_search = false;
	for (uint32_t device_iter = 0; device_iter < device_count; device_iter++) {
		Device *device = devices[device_iter];

		// Device is not enabled.
		if (!device->enabled.load()) {
			continue;
		}

		// The first pass above put a state in the sample for every device we are about to walk.
		DeviceState &device_state = *sample.getDeviceState(device->id).value();

		const auto Tcv_cam_device_predicted = device_state.Tcv_cam_device_predicted; //< AKA "the prior"

		bool do_blob_recovery = true;
		if (Tcv_cam_device_predicted.has_value()) {
			const float max_lin = (float)debug_get_num_option_constellation_fast_shake_m_s();
			const float max_ang = (float)debug_get_num_option_constellation_fast_shake_rad_s();
			if ((max_lin > 0.0f && m_vec3_len(Tcv_cam_device_predicted->linear_velocity) > max_lin) ||
			    (max_ang > 0.0f && m_vec3_len(Tcv_cam_device_predicted->angular_velocity) > max_ang)) {
				do_blob_recovery = false;
			}
		}

		/*
		 * if we have a valid prior pose, try to use it for fast matching, allowing down to 3 LEDs, but with
		 * tight reprojection error checking against prior
		 */
		if (Tcv_cam_device_predicted.has_value() &&       //
		    this->tryDevicePose(device,                   //
		                        sample,                   //
		                        device_state,             //
		                        false,                    // need_matching_ids
		                        Tcv_cam_device_predicted, //
		                        Tcv_cam_device_predicted.value().pose)) {
			CT_DEBUG(tracker, "Fast processing for device %d succeeded with predicted pose", device->id);
			continue; // try the next device, we found a pose!
		}

		/*
		 * if we have a valid prior pose, try to use it for fast matching, requiring more LEDs, but with looser
		 * reprojection error checking against the prior
		 */
		if (Tcv_cam_device_predicted.has_value() && //
		    this->tryDevicePose(device,             //
		                        sample,             //
		                        device_state,       //
		                        false,              // need_matching_ids
		                        std::nullopt,       //
		                        Tcv_cam_device_predicted.value().pose)) {
			CT_DEBUG(tracker, "Fast processing for device %d succeeded with predicted pose", device->id);
			continue; // try the next device, we found a pose!
		}

		// Try to use blobs after we've checked the prior itself
		bool wipe_blob_associations = false;
		if (do_blob_recovery &&                       //
		    this->tryDeviceBlobRecovery(device,       //
		                                sample,       //
		                                device_state, //
		                                Tcv_cam_device_predicted)) {
			CT_DEBUG(tracker, "Fast processing for device %d succeeded with blob recovery", device->id);
			continue; // try the next device, we found a pose!
		} else {
			wipe_blob_associations = true;
		}

		// Try to get a last known pose
		std::optional<xrt_pose> Tcv_cam_device_last_known = std::nullopt;
		{
			std::unique_lock<os::Mutex> lock(device->data_lock);

			if (Tcv_cam_world.has_value() && device->locked_data.last_known_pose.has_value()) {
				xrt_pose Tcv_world_device;
				math_pose_convert_from_opencv(&device->locked_data.last_known_pose->Txr_world_device,
				                              &Tcv_world_device);

				Tcv_cam_device_last_known.emplace();
				math_pose_transform(&Tcv_cam_world.value(), &Tcv_world_device,
				                    &Tcv_cam_device_last_known.value());
			}
		}

		if (Tcv_cam_device_last_known.has_value() &&      //
		    this->tryDevicePose(device,                   //
		                        sample,                   //
		                        device_state,             //
		                        true,                     // need_matching_ids
		                        Tcv_cam_device_predicted, //
		                        Tcv_cam_device_last_known.value())) {
			CT_DEBUG(tracker, "Fast processing for device %d succeeded with last known pose", device->id);
			continue; // try the next device, we found a pose!
		}

		if (this->tryCrossCameraSeed(device, sample, device_state, Tcv_cam_world, mosaic.get())) {
			CT_DEBUG(tracker, "Fast processing for device %d succeeded with cross-camera seed", device->id);
			continue; // try the next device, we found a pose!
		}

		if (wipe_blob_associations) {
			// Blob-based recovery failed, unmark all blobs for this device.
			for (uint32_t i = 0; i < sample.blob_count; i++) {
				t_blob &b = sample.blobs[i];
				if (b.matched_device_id == device->id) {
					b.matched_device_led_id = XRT_CONSTELLATION_INVALID_LED_ID;
					b.matched_device_id = XRT_CONSTELLATION_INVALID_DEVICE_ID;
				}
			}
		}

		device_state.needs_slow_processing = true;

		need_slow_search = true;
	}

	this->debugScribbleSample(sample, true);

	// Only save samples on the fast processing thread, since the slow processing thread is *triggered* by the fast
	// processing thread.
	if (tracker->data_recorder) {
		tracker->data_recorder->recordSample(sample);
	}

	/*
	 * Handle any poses that this sample may now have, it's okay if this is called again in the slow thread, that's
	 * what @ref FoundDevicePose::handled is for.
	 */
	this->handleStepComplete(sample);

	if (!need_slow_search) {
		this->handleProcessingComplete(sample, {devices.data(), device_count});
	}

	return need_slow_search;
}

/*!
 * Whether a solve agrees with the device's own fused prediction (IMU-driven orientation, predicted position).
 *
 * Two controllers whose LED rings are mirror images can be solved onto each other's LEDs when the rings overlap in
 * the image (e.g. one hand turned to look at a watch, the other pointing at it). Every accept path ends in
 * Camera::pushPose, and an accepted pose seeds the next frame's search and the blob labels, so one wrong solve keeps
 * the device on the other ring. Rejecting solves far from the prior stops that. A device unseen for longer than the
 * gap (or without a prior) is not gated against its prior, so it can always be re-acquired; such a re-acquisition
 * is only refused when it lands on another device that is being tracked (see reacquire_lands_on_other_device).
 */
static bool
reacquire_lands_on_other_device(ConstellationTracker *tracker,
                                const CameraSample &sample,
                                const DeviceState &device_state,
                                const Device *device,
                                const xrt_pose &Txr_world_device,
                                struct camera_model *cam_model,
                                int64_t gap_ns,
                                bool prior_untrusted)
{
	int64_t exclude_cm = debug_get_num_option_constellation_reacquire_exclude_cm();
	const bool check_2d = debug_get_bool_option_constellation_reacquire_2d_blob_check();
	if (exclude_cm <= 0 && !check_2d) {
		return false;
	}
	// The prior was just declared lost: its orientation cannot vouch for the solve, so use a wider radius instead.
	if (prior_untrusted && exclude_cm > 0) {
		exclude_cm = std::max<int64_t>(exclude_cm, debug_get_num_option_constellation_reacquire_strict_cm());
	}
	// After a gap the predicted position is unreliable but the gyro-carried orientation is not: a solve that agrees
	// with it is exempt from the 3D proximity check (allows two-handed holds), but still checked by 2D blob
	// ownership so mirror-ring steals of another tracked device's blobs are caught even when orientations align.
	bool orient_agrees = false;
	if (!prior_untrusted && device_state.Txr_world_device_prior.has_value()) {
		const float dot =
		    fabsf(math_quat_dot(&Txr_world_device.orientation, &device_state.Txr_world_device_prior->orientation));
		const float angle_deg = 2.0f * acosf(fminf(1.0f, dot)) * (float)(180.0 / M_PI);
		orient_agrees = angle_deg <= (float)debug_get_num_option_constellation_reacquire_agree_deg();
	}
	// Copy the blobs claimed by `device` so we can test whether they actually belong to another tracked device's
	// projected LEDs in this camera (without mutating sample.blobs).
	t_blob claimed[XRT_CONSTELLATION_MAX_LEDS_PER_DEVICE];
	uint32_t n_claimed = 0;
	if (check_2d && cam_model != nullptr && sample.Txr_world_cam.has_value()) {
		for (uint32_t i = 0; i < sample.blob_count && n_claimed < XRT_CONSTELLATION_MAX_LEDS_PER_DEVICE; i++) {
			if (sample.blobs[i].matched_device_id == device->id) {
				claimed[n_claimed] = sample.blobs[i];
				claimed[n_claimed].matched_device_id = XRT_CONSTELLATION_INVALID_DEVICE_ID;
				claimed[n_claimed].matched_device_led_id = XRT_CONSTELLATION_INVALID_LED_ID;
				n_claimed++;
			}
		}
	}
	// The caller holds tracker->device_lock (shared), which keeps tracker->devices stable.
	for (const std::unique_ptr<Device> &other : tracker->devices) {
		if (other.get() == device) {
			continue;
		}
		std::optional<DeviceLastPose> other_last;
		{
			std::unique_lock<os::Mutex> lock(other->data_lock);
			other_last = other->locked_data.last_known_pose;
		}
		if (!other_last.has_value() || sample.timestamp_ns - other_last->timestamp_ns > gap_ns) {
			continue; // not tracked right now, so it has no claim on these LEDs
		}
		// Where the other device is now: its prediction for this sample, else its last optical pose.
		xrt_pose other_pose = other_last->Txr_world_device;
		for (uint32_t i = 0; i < sample.device_count; i++) {
			const DeviceState &ds = sample.device_states[i];
			if (ds.device_id == other->id && ds.Txr_world_device_prior.has_value()) {
				other_pose = ds.Txr_world_device_prior.value();
			}
		}
		const float dist_cm = m_vec3_len(Txr_world_device.position - other_pose.position) * 100.0f;
		if (!orient_agrees && exclude_cm > 0 && dist_cm <= (float)exclude_cm) {
			static std::atomic<uint64_t> refused[8];
			const uint64_t n = ++refused[std::min<size_t>((size_t)device->id, 7)];
			if (n <= 5 || (n & (n - 1)) == 0) {
				CT_WARN(tracker,
				        "Refused re-acquisition #%" PRIu64 " of device %d: %.0f cm from tracked device %d (limit %" PRIi64
				        " cm)",
				        n, (int)device->id, dist_cm, (int)other->id, exclude_cm);
			}
			return true;
		}
		// 2D cross-projection: if `other` is actively tracked (e.g. by another camera) and our claimed blobs in this
		// camera fall on `other`'s projected LEDs, this solve stole `other`'s unclaimed blobs (mirror-image false
		// solves can land ~10-12 cm off `other`'s origin, outside the 3D radius above).
		if (n_claimed > 0) {
			xrt_pose Txr_cam_world, Txr_cam_other, Tcv_cam_other;
			math_pose_invert(&sample.Txr_world_cam.value(), &Txr_cam_world);
			math_pose_transform(&Txr_cam_world, &other_pose, &Txr_cam_other);
			math_pose_convert_from_opencv(&Txr_cam_other, &Tcv_cam_other);
			pose_metrics_blob_match_info other_match;
			if (pose_metrics_match_pose_to_blobs(&Tcv_cam_other, claimed, (int)n_claimed, &other->params.led_model,
			                                     other->id, NULL, cam_model, &other_match)) {
				constexpr float kMarginPx = 15.0f;
				uint32_t in_bounds = 0;
				for (uint32_t i = 0; i < n_claimed; i++) {
					const float bx = claimed[i].center_undistorted.x;
					const float by = claimed[i].center_undistorted.y;
					if (bx >= other_match.bounds.left - kMarginPx && bx <= other_match.bounds.right + kMarginPx &&
					    by >= other_match.bounds.top - kMarginPx && by <= other_match.bounds.bottom + kMarginPx) {
						in_bounds++;
					}
				}
				const bool blob_stolen = orient_agrees ? (other_match.matched_blobs >= 3)
				                                       : (other_match.matched_blobs >= 3 || in_bounds * 2 >= n_claimed);
				if (blob_stolen) {
					static std::atomic<uint64_t> refused_2d[8];
					const uint64_t n = ++refused_2d[std::min<size_t>((size_t)device->id, 7)];
					if (n <= 5 || (n & (n - 1)) == 0) {
						CT_WARN(tracker,
						        "Refused 2D re-acquisition #%" PRIu64
						        " of device %d: %u/%u blobs (%u LED matches) belong to tracked device %d (%.0f cm apart)",
						        n, (int)device->id, in_bounds, n_claimed, other_match.matched_blobs, (int)other->id,
						        dist_cm);
					}
					return true;
				}
			}
		}
	}
	return false;
}

/*!
 * Even when a solve falls inside the 25 deg / 25 cm prior gate, pointing one controller at the other (e.g. watch
 * pose) puts both hands within 25 cm, so a mirror-ring steal of the other device's blobs can slip under the gate.
 * Refuse an in-gate solve that jumps meaningfully away from our own prior (>3 cm or >8 deg) and either lands right
 * on top of another actively tracked device (closer to it than to our prior) or claims blobs that belong to that
 * other device's projected LEDs in this camera.
 */
static bool
in_gate_steals_other_device(ConstellationTracker *tracker,
                            const CameraSample &sample,
                            const Device *device,
                            const xrt_pose &Txr_world_device,
                            float prior_dist_cm,
                            struct camera_model *cam_model,
                            int64_t gap_ns)
{
	const int64_t exclude_cm = debug_get_num_option_constellation_reacquire_exclude_cm();
	const bool check_2d = debug_get_bool_option_constellation_reacquire_2d_blob_check();
	if (exclude_cm <= 0 && !check_2d) {
		return false;
	}

	t_blob claimed[XRT_CONSTELLATION_MAX_LEDS_PER_DEVICE];
	uint32_t n_claimed = 0;
	if (check_2d && cam_model != nullptr && sample.Txr_world_cam.has_value()) {
		for (uint32_t i = 0; i < sample.blob_count && n_claimed < XRT_CONSTELLATION_MAX_LEDS_PER_DEVICE; i++) {
			if (sample.blobs[i].matched_device_id == device->id) {
				claimed[n_claimed] = sample.blobs[i];
				claimed[n_claimed].matched_device_id = XRT_CONSTELLATION_INVALID_DEVICE_ID;
				claimed[n_claimed].matched_device_led_id = XRT_CONSTELLATION_INVALID_LED_ID;
				n_claimed++;
			}
		}
	}

	static std::atomic<uint64_t> refused_steal[8];
	for (const std::unique_ptr<Device> &other : tracker->devices) {
		if (other.get() == device) {
			continue;
		}
		std::optional<DeviceLastPose> other_last;
		{
			std::unique_lock<os::Mutex> lock(other->data_lock);
			other_last = other->locked_data.last_known_pose;
		}
		if (!other_last.has_value() || sample.timestamp_ns - other_last->timestamp_ns > gap_ns) {
			continue;
		}
		xrt_pose other_pose = other_last->Txr_world_device;
		for (uint32_t i = 0; i < sample.device_count; i++) {
			const DeviceState &ds = sample.device_states[i];
			if (ds.device_id == other->id && ds.Txr_world_device_prior.has_value()) {
				other_pose = ds.Txr_world_device_prior.value();
			}
		}
		const float dist_to_other_cm = m_vec3_len(Txr_world_device.position - other_pose.position) * 100.0f;
		if (exclude_cm > 0 && dist_to_other_cm <= (float)exclude_cm && dist_to_other_cm < prior_dist_cm) {
			const uint64_t n = ++refused_steal[std::min<size_t>((size_t)device->id, 7)];
			if (n <= 5 || (n & (n - 1)) == 0) {
				CT_WARN(tracker,
				        "Refused in-gate steal #%" PRIu64 " of device %d: landed %.0f cm from tracked device %d (%.0f cm from own prior)",
				        n, (int)device->id, dist_to_other_cm, (int)other->id, prior_dist_cm);
			}
			return true;
		}
		if (n_claimed > 0 && dist_to_other_cm < prior_dist_cm + 5.0f) {
			xrt_pose Txr_cam_world, Txr_cam_other, Tcv_cam_other;
			math_pose_invert(&sample.Txr_world_cam.value(), &Txr_cam_world);
			math_pose_transform(&Txr_cam_world, &other_pose, &Txr_cam_other);
			math_pose_convert_from_opencv(&Txr_cam_other, &Tcv_cam_other);
			pose_metrics_blob_match_info other_match;
			if (pose_metrics_match_pose_to_blobs(&Tcv_cam_other, claimed, (int)n_claimed, &other->params.led_model,
			                                     other->id, NULL, cam_model, &other_match)) {
				constexpr float kMarginPx = 15.0f;
				uint32_t in_bounds = 0;
				for (uint32_t i = 0; i < n_claimed; i++) {
					const float bx = claimed[i].center_undistorted.x;
					const float by = claimed[i].center_undistorted.y;
					if (bx >= other_match.bounds.left - kMarginPx && bx <= other_match.bounds.right + kMarginPx &&
					    by >= other_match.bounds.top - kMarginPx && by <= other_match.bounds.bottom + kMarginPx) {
						in_bounds++;
					}
				}
				if (other_match.matched_blobs >= 3 || in_bounds * 2 >= n_claimed) {
					const uint64_t n = ++refused_steal[std::min<size_t>((size_t)device->id, 7)];
					if (n <= 5 || (n & (n - 1)) == 0) {
						CT_WARN(tracker,
						        "Refused in-gate steal #%" PRIu64
						        " of device %d: %u/%u blobs (%u LED matches) belong to tracked device %d (%.0f cm from other, %.0f cm from own prior)",
						        n, (int)device->id, in_bounds, n_claimed, other_match.matched_blobs, (int)other->id,
						        dist_to_other_cm, prior_dist_cm);
					}
					return true;
				}
			}
		}
	}
	return false;
}

static float
gravity_tilt_error_deg(const xrt_quat &q_a, const xrt_quat &q_b)
{
	xrt_quat q_a_inv, q_b_inv;
	math_quat_invert(&q_a, &q_a_inv);
	math_quat_invert(&q_b, &q_b_inv);
	const xrt_vec3 world_up = {0.0f, 1.0f, 0.0f};
	xrt_vec3 up_a, up_b;
	math_quat_rotate_vec3(&q_a_inv, &world_up, &up_a);
	math_quat_rotate_vec3(&q_b_inv, &world_up, &up_b);
	const float c = std::clamp(m_vec3_dot(up_a, up_b), -1.0f, 1.0f);
	return acosf(c) * (float)(180.0 / M_PI);
}

//! Two solves closer together than this are re-solves of one exposure, not independent evidence.
static constexpr int64_t kJumpSameExposureNs = 2 * U_TIME_1MS_IN_NS;

static float
quat_angle_deg(const xrt_quat &q_a, const xrt_quat &q_b)
{
	const float d = fabsf(math_quat_dot(&q_a, &q_b));
	return 2.0f * acosf(std::clamp(d, 0.0f, 1.0f)) * (float)(180.0 / M_PI);
}

/*!
 * Whether a solve may be accepted now.
 *
 * The prior gate is bypassed for a re-acquisition after CONSTELLATION_PRIOR_GATE_GAP_MS, so a single wrong
 * correspondence (the other controller's mirror-image ring, a depth-ambiguous solve) used to be accepted outright
 * and drag the fusion with it. Such a solve is remembered here and accepted only when the next independent exposure
 * agrees with it. A solve that is farther from the head than a held controller can be needs one more exposure, so a
 * controller set down across the room still re-acquires, just one frame later.
 *
 * Returns true to accept the solve, false to leave the device on its prior for this frame.
 */
static bool
jump_confirmation_accepts(ConstellationTracker *tracker,
                          const CameraSample &sample,
                          Device *device,
                          const xrt_pose &Txr_world_device,
                          const std::optional<xrt_pose> &Txr_world_origin,
                          bool reacquire)
{
	const float jump_cm = (float)debug_get_num_option_constellation_jump_confirm_cm();
	const float jump_deg = (float)debug_get_num_option_constellation_jump_confirm_deg();
	const float agree_cm = (float)debug_get_num_option_constellation_jump_agree_cm();
	const float agree_deg = (float)debug_get_num_option_constellation_jump_agree_deg();
	const float head_max_cm = (float)debug_get_num_option_constellation_head_max_cm();
	if (jump_cm <= 0.0f && head_max_cm <= 0.0f) {
		return true;
	}

	std::unique_lock<os::Mutex> lock(device->data_lock);
	auto &pending = device->locked_data.pending_jump;

	float moved_cm = -1.0f;
	float moved_deg = -1.0f;
	if (device->locked_data.last_known_pose) {
		const xrt_pose &last = device->locked_data.last_known_pose->Txr_world_device;
		moved_cm = m_vec3_len(Txr_world_device.position - last.position) * 100.0f;
		moved_deg = quat_angle_deg(last.orientation, Txr_world_device.orientation);
	}

	const bool far_from_prior = jump_cm > 0.0f && ((moved_cm >= 0.0f && moved_cm > jump_cm) ||
	                                               (moved_deg >= 0.0f && moved_deg > jump_deg));
	const bool far_from_head = head_max_cm > 0.0f && Txr_world_origin.has_value() &&
	                           m_vec3_len(Txr_world_device.position - Txr_world_origin->position) * 100.0f > head_max_cm;
	// Only a *new* far pose is suspicious: a controller resting across the room is far on every frame, and making it
	// confirm each of those would throw away two of every three solves.
	const bool head_suspicious = far_from_head && (reacquire || far_from_prior);
	if (!far_from_prior && !head_suspicious) {
		pending.valid = false;
		return true;
	}

	const uint32_t needed = head_suspicious ? 3u : 2u;
	const bool same_exposure = pending.valid && std::abs(sample.timestamp_ns - pending.last_ns) <= kJumpSameExposureNs;
	bool agrees = false;
	if (pending.valid && !same_exposure) {
		const float d = m_vec3_len(Txr_world_device.position - pending.pose.position) * 100.0f;
		const float a = quat_angle_deg(pending.pose.orientation, Txr_world_device.orientation);
		agrees = d <= agree_cm && a <= agree_deg;
	}

	static std::atomic<uint64_t> held[8], accepted[8];
	const size_t slot = std::min<size_t>((size_t)device->id, 7);
	if (!agrees) {
		pending.valid = true;
		pending.last_ns = sample.timestamp_ns;
		pending.exposures = 1;
		pending.pose = Txr_world_device;
		const uint64_t n = ++held[slot];
		if (n <= 5 || (n & (n - 1)) == 0) {
			if (moved_cm >= 0.0f) {
				CT_WARN(tracker,
				        "Held solve #%" PRIu64 " of device %d: %.0f cm / %.0f deg from its last pose%s; waiting "
				        "for another exposure",
				        n, (int)device->id, moved_cm, moved_deg, head_suspicious ? ", beyond arm's reach" : "");
			} else {
				CT_WARN(tracker,
				        "Held solve #%" PRIu64 " of device %d: first pose, %s; waiting for another exposure", n,
				        (int)device->id, head_suspicious ? "beyond arm's reach" : "no prior");
			}
		}
		return false;
	}

	pending.last_ns = sample.timestamp_ns;
	pending.pose = Txr_world_device;
	pending.exposures++;
	if (pending.exposures < needed) {
		return false;
	}
	pending.valid = false;
	const uint64_t n = ++accepted[slot];
	if (n <= 5 || (n & (n - 1)) == 0) {
		CT_WARN(tracker, "Accepted confirmed jump #%" PRIu64 " of device %d: %.0f cm / %.0f deg over %u exposures",
		        n, (int)device->id, moved_cm, moved_deg, needed);
	}
	return true;
}

static bool
prior_gate_accepts(ConstellationTracker *tracker,
                   const CameraSample &sample,
                   const DeviceState &device_state,
                   Device *device,
                   const xrt_pose &Tcv_cam_device,
                   struct camera_model *cam_model,
                   const std::optional<xrt_pose> &Txr_world_origin)
{
	const int64_t max_deg = debug_get_num_option_constellation_prior_gate_deg();
	if (max_deg <= 0 || !sample.Txr_world_cam.has_value()) {
		return true;
	}

	xrt_pose Txr_cam_device;
	xrt_pose Txr_world_device;
	math_pose_convert_from_opencv(&Tcv_cam_device, &Txr_cam_device);
	math_pose_transform(&sample.Txr_world_cam.value(), &Txr_cam_device, &Txr_world_device);

	const int64_t gap_ns = debug_get_num_option_constellation_prior_gate_gap_ms() * U_TIME_1MS_IN_NS;
	bool reacquire = !device_state.Txr_world_device_prior.has_value();
	if (!reacquire) {
		std::unique_lock<os::Mutex> lock(device->data_lock);
		const auto &last = device->locked_data.last_known_pose;
		reacquire = !last.has_value() || sample.timestamp_ns - last->timestamp_ns > gap_ns;
	}
	// Set when the escape below reset the fusion; until the fusion has a prior again, re-acquisition is as strict as
	// the escape itself (wide radius, no orientation exemption).
	static std::atomic<bool> prior_lost[8];
	static std::atomic<int64_t> first_seen_ns[8];
	const size_t lost_slot = std::min<size_t>((size_t)device->id, 7);
	int64_t seen0 = first_seen_ns[lost_slot].load(std::memory_order_relaxed);
	if (seen0 == 0) {
		first_seen_ns[lost_slot].compare_exchange_strong(seen0, sample.timestamp_ns, std::memory_order_relaxed);
		seen0 = first_seen_ns[lost_slot].load(std::memory_order_relaxed);
	}
	if (reacquire) {
		const bool untrusted = prior_lost[lost_slot].load();
		if (reacquire_lands_on_other_device(tracker, sample, device_state, device, Txr_world_device, cam_model,
		                                    gap_ns, untrusted)) {
			return false;
		}
	}

	// The gate above is bypassed while re-acquiring, so a jump still has to survive confirmation before it may move
	// the device (and become a keyframe). This also runs for an in-gate solve, where only the head distance can
	// trigger it.
	if (!jump_confirmation_accepts(tracker, sample, device, Txr_world_device, Txr_world_origin, reacquire)) {
		return false;
	}

	if (reacquire) {
		prior_lost[lost_slot].store(false);
		return true;
	}
	prior_lost[lost_slot].store(false);

	const xrt_pose &prior = device_state.Txr_world_device_prior.value();

	const float dot = fabsf(math_quat_dot(&Txr_world_device.orientation, &prior.orientation));
	const float angle_deg = 2.0f * acosf(fminf(1.0f, dot)) * (float)(180.0 / M_PI);
	const float tilt_deg = gravity_tilt_error_deg(Txr_world_device.orientation, prior.orientation);
	const float dist_cm = m_vec3_len(Txr_world_device.position - prior.position) * 100.0f;

	float eff_max_deg = (float)max_deg;
	float eff_max_cm = (float)debug_get_num_option_constellation_prior_gate_cm();
	const int64_t tilt_cfg = debug_get_num_option_constellation_prior_gate_tilt_deg();
	float eff_tilt_deg = (float)tilt_cfg;
	const int64_t cov_sigma = debug_get_num_option_constellation_prior_gate_cov_sigma();
	if (cov_sigma > 0) {
		if (device_state.prior_rot_sigma_deg > 0.0f) {
			const float min_d = (float)debug_get_num_option_constellation_prior_gate_min_deg();
			const float max_d = std::max(min_d, (float)debug_get_num_option_constellation_prior_gate_max_deg());
			eff_max_deg = std::clamp((float)cov_sigma * device_state.prior_rot_sigma_deg, min_d, max_d);
			if (tilt_cfg > 0) {
				const float min_t = (float)tilt_cfg;
				const float max_t = std::max(min_t, std::min(40.0f, (float)tilt_cfg * 2.0f));
				eff_tilt_deg =
				    std::clamp((float)cov_sigma * 0.75f * device_state.prior_rot_sigma_deg, min_t, max_t);
			}
		}
		if (device_state.prior_pos_sigma_cm > 0.0f) {
			const float min_c = (float)debug_get_num_option_constellation_prior_gate_min_cm();
			const float max_c = std::max(min_c, (float)debug_get_num_option_constellation_prior_gate_max_cm());
			eff_max_cm = std::clamp((float)cov_sigma * device_state.prior_pos_sigma_cm, min_c, max_c);
		}
	}

	// Per device, so one controller's rejections can be told from the other's.
	static std::atomic<uint64_t> checked[8], rejected[8];
	const size_t slot = std::min<size_t>((size_t)device->id, 7);
	checked[slot]++;
	const bool angle_ok = angle_deg <= eff_max_deg;
	const bool tilt_ok = (tilt_cfg <= 0) || (tilt_deg <= eff_tilt_deg);
	const bool dist_ok = dist_cm <= eff_max_cm;
	/*
	 * Rejected solves that agree with each other over several camera exposures while disagreeing with the prior mean
	 * the prior is what is wrong (the fusion diverged, e.g. at start-up). A few accepted stragglers keep the gap from
	 * ever expiring, so without this the device stays locked out and flies on its IMU. On escape the fusion is reset,
	 * so it restarts from the escaped solve instead of averaging it against the diverged window.
	 *
	 * One exposure is counted once: several solve attempts per sample (fast candidates, slow passes) and several
	 * cameras of one exposure re-solve the same blobs and are not independent evidence.
	 */
	struct RejectStreak
	{
		uint32_t exposures;
		int64_t first_ns;
		int64_t last_ns;
		xrt_pose Txr_world_device;
	};
	static std::mutex streak_mutex;
	static RejectStreak streaks[8];
	constexpr int64_t kSameExposureNs = 2 * U_TIME_1MS_IN_NS;
	constexpr int64_t kMaxStepNs = 100 * U_TIME_1MS_IN_NS;
	constexpr int64_t kMinSpanNs = 100 * U_TIME_1MS_IN_NS;
	if (angle_ok && tilt_ok && dist_ok) {
		if ((dist_cm > 3.0f || angle_deg > 8.0f) &&
		    in_gate_steals_other_device(tracker, sample, device, Txr_world_device, dist_cm, cam_model, gap_ns)) {
			rejected[slot]++;
			return false;
		}
		std::lock_guard<std::mutex> lock(streak_mutex);
		streaks[slot].exposures = 0;
		return true;
	}
	const int64_t startup_ns = debug_get_num_option_constellation_prior_gate_startup_s() * U_TIME_1S_IN_NS;
	const bool in_startup = startup_ns > 0 && (sample.timestamp_ns - seen0) < startup_ns;
	const int64_t escape_cfg = debug_get_num_option_constellation_prior_gate_escape();
	const int64_t escape = (escape_cfg > 0 && in_startup) ? std::min<int64_t>(escape_cfg, 2) : escape_cfg;
	const int64_t max_step_ns = in_startup ? 250 * U_TIME_1MS_IN_NS : kMaxStepNs;
	const int64_t min_span_ns = in_startup ? 30 * U_TIME_1MS_IN_NS : kMinSpanNs;
	bool escaped = false;
	if (escape > 0) {
		std::lock_guard<std::mutex> lock(streak_mutex);
		RejectStreak &st = streaks[slot];
		const int64_t dt = sample.timestamp_ns - st.last_ns;
		if (st.exposures > 0 && std::abs(dt) <= kSameExposureNs) {
			// Same exposure: neither counts nor breaks the streak.
		} else {
			bool consistent = false;
			if (st.exposures > 0 && dt > 0 && dt <= max_step_ns) {
				const float d = fabsf(math_quat_dot(&Txr_world_device.orientation, &st.Txr_world_device.orientation));
				const float a = 2.0f * acosf(fminf(1.0f, d)) * (float)(180.0 / M_PI);
				const float c = m_vec3_len(Txr_world_device.position - st.Txr_world_device.position) * 100.0f;
				consistent =
				    a <= (float)max_deg && c <= (float)debug_get_num_option_constellation_prior_gate_cm();
			}
			if (consistent) {
				st.exposures++;
				st.last_ns = sample.timestamp_ns;
				st.Txr_world_device = Txr_world_device;
			} else if (st.exposures == 0 || dt > 0) {
				// Start a new streak; an older sample (slow thread) does not replace a newer one.
				st.exposures = 1;
				st.first_ns = sample.timestamp_ns;
				st.last_ns = sample.timestamp_ns;
				st.Txr_world_device = Txr_world_device;
			}
			if (st.exposures >= (uint64_t)escape && st.last_ns - st.first_ns >= min_span_ns) {
				st.exposures = 0;
				escaped = true;
			}
		}
	}
	if (escaped) {
		if (reacquire_lands_on_other_device(tracker, sample, device_state, device, Txr_world_device, cam_model, gap_ns,
		                                    true)) {
			rejected[slot]++;
			return false;
		}
		static std::atomic<uint64_t> escapes[8];
		const uint64_t e = ++escapes[slot];
		if (e <= 5 || (e & (e - 1)) == 0) {
			CT_WARN(tracker,
			        "Prior of device %d lost (#%" PRIu64 "): %" PRIi64
			        " exposures agree %.0f deg / %.0f cm away from it; resetting its fusion",
			        (int)device->id, e, escape, angle_deg, dist_cm);
		}
		prior_lost[lost_slot].store(true);
		if (device->sensor_fusion) {
			device->sensor_fusion->requestReset();
		}
		return true;
	}

	const uint64_t n = ++rejected[slot];
	if (n <= 5 || (n & (n - 1)) == 0) {
		const char *reason = !dist_ok && (!angle_ok || !tilt_ok) ? "orientation and distance"
		                     : !angle_ok                         ? "angle"
		                     : !tilt_ok                          ? "tilt"
		                                                         : "distance";
		CT_WARN(tracker,
		        "Rejected solve #%" PRIu64 " of %" PRIu64
		        " gated for device %d: %.0f/%.0f deg (tilt %.0f/%.0f deg), %.0f/%.0f cm from its prior (%s)",
		        n, checked[slot].load(), (int)device->id, angle_deg, eff_max_deg, tilt_deg, eff_tilt_deg, dist_cm,
		        eff_max_cm, reason);
	}
	return false;
}

bool
Camera::pushPose(CameraSample &camera_sample,
                 DeviceState &device_state,
                 Device *device,
                 pose_metrics &score,
                 const xrt_pose &Tcv_cam_device_initial,
                 bool was_optimized,
                 bool from_multicam_seed)
{
	// We should never find two poses for the same device in a single frame
	assert(device_state.found_pose.has_value() == false);

	ConstellationTracker *tracker = this->tracker;

	uint32_t blobs_marked_before_update = num_blobs_for_device(camera_sample, device->id);

	// Save prior blob labels so a rejected pose restores any labels that belonged to another device.
	struct SavedBlobLabel
	{
		t_constellation_device_id_t dev_id;
		t_constellation_led_id_it led_id;
	};
	constexpr uint32_t kMaxSavedBlobs = 256;
	std::array<SavedBlobLabel, kMaxSavedBlobs> saved_labels;
	const uint32_t saved_count = std::min<uint32_t>(camera_sample.blob_count, kMaxSavedBlobs);
	for (uint32_t i = 0; i < saved_count; i++) {
		saved_labels[i] = {camera_sample.blobs[i].matched_device_id, camera_sample.blobs[i].matched_device_led_id};
	}

	auto restore_rejected_blobs = [&]() {
		for (uint32_t i = 0; i < saved_count; i++) {
			t_blob &b = camera_sample.blobs[i];
			const bool was_other = saved_labels[i].dev_id != XRT_CONSTELLATION_INVALID_DEVICE_ID &&
			                       saved_labels[i].dev_id != device->id;
			if (was_other &&
			    (b.matched_device_id == device->id || b.matched_device_id == XRT_CONSTELLATION_INVALID_DEVICE_ID)) {
				b.matched_device_id = saved_labels[i].dev_id;
				b.matched_device_led_id = saved_labels[i].led_id;
			} else if (b.matched_device_id == device->id) {
				b.matched_device_led_id = XRT_CONSTELLATION_INVALID_LED_ID;
				b.matched_device_id = XRT_CONSTELLATION_INVALID_DEVICE_ID;
			}
		}
		for (uint32_t i = saved_count; i < camera_sample.blob_count; i++) {
			t_blob &b = camera_sample.blobs[i];
			if (b.matched_device_id == device->id) {
				b.matched_device_led_id = XRT_CONSTELLATION_INVALID_LED_ID;
				b.matched_device_id = XRT_CONSTELLATION_INVALID_DEVICE_ID;
			}
		}
	};

	// Match visible blobs to the pose we found
	pose_metrics_blob_match_info blob_match_info;
	pose_metrics_match_pose_to_blobs(                //
	    &Tcv_cam_device_initial,                     //
	    camera_sample.blobs,                         //
	    camera_sample.blob_count,                    //
	    &device->params.led_model,                   //
	    device->id,                                  //
	    camera_sample.device_ids_by_distance.data(), //
	    &this->model,                                //
	    &blob_match_info);                           //

	// Mark all the new blobs using the match info
	camera_sample.markMatchingBlobs(tracker, device->params.led_model, device->id, blob_match_info);

	xrt_pose Tcv_cam_device = Tcv_cam_device_initial;

	// Only do an optimization if we haven't already optimized, or we marked new blobs.
	// This prevents us from optimizing a pose multiple times in a single frame.
	// Skip single-camera 6-DoF PnP for underdetermined (< 4 blob) cross-camera stereo rescues.
	const bool skip_single_cam_opt = from_multicam_seed && blob_match_info.matched_blobs < 4;
	if (skip_single_cam_opt && num_blobs_for_device(camera_sample, device->id) < 2) {
		restore_rejected_blobs();
		return false;
	}
	if (!skip_single_cam_opt &&
	    (!was_optimized || num_blobs_for_device(camera_sample, device->id) > blobs_marked_before_update)) {
		// Try to optimize the pose again, unmarking outliers
		xrt_pose Tcv_cam_device_optimized;
		bool success = optimizePose(   //
		    tracker->log_level,        //
		    tracker->deterministic,    //
		    this->model,               //
		    Tcv_cam_device,            //
		    camera_sample.blobs,       //
		    camera_sample.blob_count,  //
		    &device->params.led_model, //
		    device->id,                //
		    Tcv_cam_device_optimized); //

		if (!success) {
			CT_DEBUG(tracker,
			         "Camera %d (group %d) RANSAC-PnP refinement for device %d from %u "
			         "blobs failed",
			         0, 0, device->id, camera_sample.blob_count);
		} else {
			Tcv_cam_device = Tcv_cam_device_optimized;

			CT_DEBUG(tracker,
			         "Camera %d (group %d) RANSAC-PnP refinement for device %d from %u "
			         "blobs. Produced pose %f,%f,%f,%f pos %f,%f,%f",
			         0, 0, device->id, camera_sample.blob_count, Tcv_cam_device.orientation.x,
			         Tcv_cam_device.orientation.y, Tcv_cam_device.orientation.z,
			         Tcv_cam_device.orientation.w, Tcv_cam_device.position.x, Tcv_cam_device.position.y,
			         Tcv_cam_device.position.z);

			// Now that we've optimized the pose, we gotta update the match info
			pose_metrics_match_pose_to_blobs(                //
			    &Tcv_cam_device,                             //
			    camera_sample.blobs,                         //
			    camera_sample.blob_count,                    //
			    &device->params.led_model,                   //
			    device->id,                                  //
			    camera_sample.device_ids_by_distance.data(), //
			    &this->model,                                //
			    &blob_match_info);                           //

			// Unmark any other blobs
			camera_sample.markMatchingBlobs(tracker, device->params.led_model, device->id, blob_match_info);
		}

		// If after RANSAC and optimization no blobs remain, skip, so that we aren't putting an invalid pose
		// into the fusion/latest field.
		if (num_blobs_for_device(camera_sample, device->id) == 0) {
			restore_rejected_blobs();
			return false;
		}

		// We need to re-evaluate the pose after optimization, since the reprojection error may have changed.
		pose_metrics_evaluate_pose(                      //
		    &score,                                      //
		    &Tcv_cam_device,                             //
		    camera_sample.blobs,                         //
		    camera_sample.blob_count,                    //
		    &device->params.led_model,                   //
		    device->id,                                  //
		    camera_sample.device_ids_by_distance.data(), //
		    &this->model,                                //
		    NULL);                                       //
	}

	// The head pose for the distance sanity check: a solve far from it is more likely a bad correspondence than a
	// real move. Not available when the head itself is not tracked; the check is then skipped.
	std::optional<xrt_pose> Txr_world_origin;
	if (std::shared_ptr<CameraMosaic> mosaic = this->mosaic.lock()) {
		Txr_world_origin = mosaic->getTrackingOriginPose(camera_sample.timestamp_ns);
	}

	if (!prior_gate_accepts(tracker, camera_sample, device_state, device, Tcv_cam_device, &this->model,
	                        Txr_world_origin)) {
		restore_rejected_blobs();
		return false;
	}

	// Move to OpenXR space
	xrt_pose Txr_cam_device;
	math_pose_convert_from_opencv(&Tcv_cam_device, &Txr_cam_device);

	CT_DEBUG(tracker, "Pose: orient %f %f %f %f pos %f %f %f", Txr_cam_device.orientation.x,
	         Txr_cam_device.orientation.y, Txr_cam_device.orientation.z, Txr_cam_device.orientation.w,
	         Txr_cam_device.position.x, Txr_cam_device.position.y, Txr_cam_device.position.z);

	std::shared_ptr<CameraMosaic> mosaic = this->mosaic.lock();
	U_ASSERT_WEAK_PTR_RET(mosaic,
	                      "Camera mosaic was destroyed while processing a sample, this should never happen since "
	                      "the mosaic owns the camera",
	                      false);

	float average_brightness = 0.0f;
	uint32_t used_blobs = 0;
	for (uint32_t i = 0; i < camera_sample.blob_count; i++) {
		struct t_blob &b = camera_sample.blobs[i];
		if (b.matched_device_id == device->id) {
			average_brightness += b.brightness;
			used_blobs++;
		}
	}
	if (used_blobs > 0) {
		average_brightness /= used_blobs;
	}

	// CONSTELLATION_POSE_LOG=<file>: one CSV line per accepted camera-space pose (diagnostics).
	{
		static std::mutex log_mutex;
		static FILE *log_file = [] {
			const char *path = getenv("CONSTELLATION_POSE_LOG");
			FILE *f = (path != nullptr && path[0] != '\0') ? fopen(path, "w") : nullptr;
			if (f != nullptr) {
				fprintf(f, "ts_ns,camera,device,x,y,z,dist,prior_dist,used_blobs,optimized,qx,qy,qz,qw,wx,wy,wz,wqx,wqy,wqz,wqw\n");
			}
			return f;
		}();
		if (log_file != nullptr) {
			const xrt_vec3 &t = Tcv_cam_device.position;
			double dist = sqrt(t.x * t.x + t.y * t.y + t.z * t.z);
			double prior_dist = -1;
			if (device_state.Tcv_cam_device_predicted.has_value()) {
				const xrt_vec3 &q = device_state.Tcv_cam_device_predicted->pose.position;
				prior_dist = sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
			}
			std::lock_guard<std::mutex> guard(log_mutex);
			// World pose of this optical solve (camera pose from the sample, if any).
			xrt_pose w = {};
			w.orientation.w = 1;
			if (camera_sample.Txr_world_cam.has_value()) {
				xrt_pose Txr_cam_dev;
				math_pose_convert_from_opencv(&Tcv_cam_device, &Txr_cam_dev);
				math_pose_transform(&camera_sample.Txr_world_cam.value(), &Txr_cam_dev, &w);
			}
			const xrt_quat &o = Tcv_cam_device.orientation;
			fprintf(log_file,
			        "%" PRIi64 ",%u,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%u,%d,%.5f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.5f\n",
			        camera_sample.timestamp_ns, camera_sample.camera_index, (int)device->id, t.x, t.y, t.z, dist,
			        prior_dist, used_blobs, (int)was_optimized, o.x, o.y, o.z, o.w, w.position.x, w.position.y,
			        w.position.z, w.orientation.x, w.orientation.y, w.orientation.z, w.orientation.w);
			fflush(log_file);
		}
	}

	// Mark that we found a pose
	device_state.found_pose = {
	    .Tcv_cam_device = Tcv_cam_device,
	    .average_blob_brightness = average_brightness,
	};

	auto Txr_world_cam = camera_sample.Txr_world_cam;

	std::optional<xrt_pose> Txr_world_device = Txr_world_cam;
	if (Txr_world_cam.has_value()) {
		math_pose_transform(&Txr_world_cam.value(), &Txr_cam_device, &Txr_world_device.value());
	}

	// Compute the metrics
	t_constellation_tracker_sample_metrics metrics = {
	    .matched_blob_count = score.matched_blobs,
	    .visible_led_count = score.visible_leds,
	    .reprojection_error = score.matched_blobs > 0 ? sqrtf(score.reprojection_error / score.matched_blobs) : 0.0,
	};

	// Push the sample to the device
	t_constellation_tracker_sample sample = {
	    .timestamp_ns = camera_sample.timestamp_ns,
	    .sequence_id = camera_sample.sequence_id,
	    .has_world_pose = Txr_world_device.has_value(),
	    .world_pose = XRT_POSE_IDENTITY,
	    .mosaic_index = mosaic->index,
	    .camera_index = this->index,
	    .average_brightness = average_brightness,
	    .metrics = metrics,
	    .leds = {},
	};
	if (Txr_world_device.has_value()) {
		sample.world_pose = Txr_world_device.value();
	}

	for (int i = 0; i < blob_match_info.num_visible_leds; i++) {
		const auto &visible_led = blob_match_info.visible_leds[i];

		// Skip visible LEDs that have no matched blob
		if (visible_led.matched_blob == nullptr) {
			continue;
		}

		// Assert the IDs are valid indices into the array.
		assert(visible_led.led->id >= 0);
		assert((size_t)visible_led.led->id < ARRAY_SIZE(sample.leds));

		// Mark the LED as observed
		sample.leds[visible_led.led->id] = {
		    .observed = true,
		    .brightness = visible_led.matched_blob->brightness,
		    .greysum = visible_led.matched_blob->greysum,
		    .facing_dot = static_cast<float>(visible_led.facing_dot),
		};
	}

	// Push the sample now that the data is filled out.
	t_constellation_tracker_device_push_sample(device->device, &sample);

	const bool keep_full_last_known = !(from_multicam_seed && score.matched_blobs < 4);
	if (Txr_world_device.has_value()) {
		{
			std::unique_lock<os::Mutex> lock(device->data_lock);

			// If we already found a pose in the future, then don't mark blobs, since the device has definitely
			// moved.
			if (!device->locked_data.last_known_pose.has_value() ||
			    device->locked_data.last_known_pose->timestamp_ns <= camera_sample.timestamp_ns) {
				// Call back to the blobwatch to update the blobs for this device. Done after pose
				// optimization since the RANSAC process will unlabel any outliers.
				auto tbo = camera_sample.toBlobObservation();
				t_blobwatch_mark_blob_device(camera_sample.source, &tbo, device->id);
			}

			if (keep_full_last_known) {
				device->locked_data.last_known_pose =
				    DeviceLastPose(Txr_world_device.value(), camera_sample.timestamp_ns);
			}
		}

		// Record full-pose solves in the mosaic's same-exposure cache so sibling cameras seeing only
		// 2-3 LEDs can feed stereo observations into the shared SensorFusion keyframe.
		if (!from_multicam_seed && score.matched_blobs >= 3 && device->id >= 0 &&
		    (size_t)device->id < mosaic->last_exposure_solves.size()) {
			constexpr int64_t kSameExposureTolNs = U_TIME_1MS_IN_NS;
			std::unique_lock<os::Mutex> lock(mosaic->exposure_solves_lock);
			CameraMosaic::ExposureDeviceSolve &slot = mosaic->last_exposure_solves[(size_t)device->id];
			const bool newer = !slot.valid || camera_sample.timestamp_ns > slot.timestamp_ns;
			const bool same_exp_more_blobs =
			    slot.valid && std::abs(camera_sample.timestamp_ns - slot.timestamp_ns) < kSameExposureTolNs &&
			    score.matched_blobs > slot.matched_blobs;
			if (newer || same_exp_more_blobs) {
				slot.timestamp_ns = camera_sample.timestamp_ns;
				slot.camera_index = this->index;
				slot.matched_blobs = score.matched_blobs;
				slot.Txr_world_device = Txr_world_device.value();
				slot.valid = true;
			}
		}
	}

	CT_DEBUG(tracker, "Found pose for device %d", device->id);
	return true;
}

/*
 *
 * CameraMosaic implementations
 *
 */

CameraMosaic::CameraMosaic(ConstellationTracker *tracker,
                           const t_constellation_tracker_camera_mosaic &mosaic_params,
                           uint32_t index)
    : index(index)
{
	this->tracking_origin = mosaic_params.tracking_origin;
	this->world_gravity_m_s2 = mosaic_params.tracking_origin_gravity_m_s2 > 0.0
	                               ? mosaic_params.tracking_origin_gravity_m_s2
	                               : MATH_GRAVITY_M_S2;

	// NOTE: the stability of this vector is important since we're passing to C callbacks and APIs!
	this->cameras.reserve(mosaic_params.num_cameras);
}

std::optional<xrt_pose>
CameraMosaic::getTrackingOriginPose(timepoint_ns when_ns)
{
	if (this->tracking_origin) {
		xrt_space_relation relation;
		t_constellation_tracker_tracking_source_get_tracked_pose(this->tracking_origin, when_ns, &relation);

		// If the tracking source has a valid position, grab it
		if ((relation.relation_flags & XRT_SPACE_RELATION_POSITION_VALID_BIT) != 0 &&
		    (relation.relation_flags & XRT_SPACE_RELATION_ORIENTATION_VALID_BIT) != 0) {
			return relation.pose;
		} else {
			return std::nullopt;
		}
	}

	return std::optional<xrt_pose>(XRT_POSE_IDENTITY);
}

std::optional<xrt_pose_covariance>
CameraMosaic::getTrackingOriginCovariance(timepoint_ns when_ns)
{
	if (this->tracking_origin == nullptr) {
		return std::nullopt;
	}

	xrt_pose_covariance covariance;
	if (!t_constellation_tracker_tracking_source_get_pose_covariance(this->tracking_origin, when_ns, &covariance)) {
		return std::nullopt;
	}

	return covariance;
}

/*
 *
 * DeviceLastPose implementations
 *
 */

DeviceLastPose::DeviceLastPose(xrt_pose Txr_world_device, timepoint_ns timestamp_ns)
    : Txr_world_device(Txr_world_device), timestamp_ns(timestamp_ns)
{}

/*
 *
 * Device implementations
 *
 */

Device::Device(ConstellationTracker *tracker,
               t_constellation_tracker_device_params *params,
               t_constellation_tracker_device *device,
               t_constellation_device_id_t id)
    : params(*params),  //
      device(device),   //
      id(id),           //
      tracker(tracker), //
      data_lock(),      //
      locked_data({
          .last_known_pose = std::nullopt,
          .per_camera = {},
      })
{
	this->imu_sink = {
	    .push_imu =
	        [](xrt_imu_sink *ptr, xrt_imu_sample *sample) {
		        auto self = Device::fromXrtImuSink(ptr);
		        self->pushImuSample(*sample);
	        },
	};
	params->imu_sink = &this->imu_sink;

	// Copy the LED model leds into safe memory, since we want to mutate it into OpenCV space
	this->params.led_model.leds = new t_constellation_tracker_led[this->params.led_model.led_count];
	memcpy(this->params.led_model.leds, params->led_model.leds,
	       sizeof(t_constellation_tracker_led) * this->params.led_model.led_count);

	// flip all LEDs from OpenXR -> OpenCV coordinate space, since the tracker works in OpenCV space
	for (uint32_t i = 0; i < this->params.led_model.led_count; i++) {
		t_constellation_tracker_led &dst = this->params.led_model.leds[i];
		const t_constellation_tracker_led &src = params->led_model.leds[i];

		dst = src;
		math_vec3_convert_from_opencv(&src.position, &dst.position);
		math_vec3_convert_from_opencv(&src.normal, &dst.normal);
	}

	this->search_model = t_constellation_search_model_new(this->id, &this->params.led_model);
}

Device::~Device()
{
	// Clear the sensor fusion so it gets destructed.
	this->sensor_fusion.reset();

	if (this->search_model) {
		t_constellation_search_model_free(this->search_model);
		this->search_model = nullptr;
	}

	if (this->params.led_model.leds) {
		delete[] this->params.led_model.leds;
		this->params.led_model.leds = nullptr;
	}
}

void
Device::pushImuSample(const xrt_imu_sample &sample)
{
	this->tracker->rig_calibration->pushImuSample(this->id, sample);

	this->sensor_fusion->pushImuSample(sample);
}

/*
 *
 * ConstellationTracker implementations
 *
 */

ConstellationTracker::ConstellationTracker(t_constellation_tracker_params *params)
    : log_level(debug_get_log_option_constellation_tracker_log()), params(*params), rig_calibration_lock()
{
	this->ceres_context.reset(ceres::Context::Create());

	// If the deterministic flag is set, we enable single-threaded processing, and mark it as deterministic.
	if ((params->flags & T_CONSTELLATION_TRACKER_FLAGS_DETERMINISTIC) != 0) {
		this->deterministic = true;
	}

	this->mosaics.reserve(params->num_mosaics);

	// Fill in our internal data structures based on the provided params
	for (uint32_t mosaic_idx = 0; mosaic_idx < params->num_mosaics; mosaic_idx++) {
		const t_constellation_tracker_camera_mosaic &mosaic_params = params->mosaics[mosaic_idx];

		std::shared_ptr<CameraMosaic> mosaic = std::make_shared<CameraMosaic>(this, mosaic_params, mosaic_idx);

		// Assert pointer stability!
		assert(mosaic->cameras.capacity() >= mosaic_params.num_cameras);

		for (uint32_t cam_idx = 0; cam_idx < mosaic_params.num_cameras; cam_idx++) {
			const t_constellation_tracker_camera &camera_params = mosaic_params.cameras[cam_idx];

			// This can't be in the constructor since the `shared_ptr` of the `mosaic` isn't formed
			// yet, but the camera needs to own a weak_ptr to it's mosaic.
			mosaic->cameras.push_back(
			    std::make_unique<Camera>(this, mosaic, camera_params, &this->log_level, cam_idx));
		}

		this->mosaics.push_back(mosaic);
	}

	// Fill in the blob sinks for each camera
	for (size_t i = 0; i < this->mosaics.size(); i++) {
		std::shared_ptr<CameraMosaic> &mosaic = this->mosaics[i];

		for (size_t j = 0; j < mosaic->cameras.size(); j++) {
			Camera *camera = mosaic->cameras[j].get();

			params->mosaics[i].cameras[j].blob_sink = &camera->base;
		}
	}

	std::string data_recorder_output = debug_get_option_constellation_tracker_data_recorder_output();
	if (!data_recorder_output.empty()) {
		this->data_recorder = std::make_unique<DataRecorder>(this, data_recorder_output);
		CT_INFO(this, "Constellation tracker data recorder enabled, outputting to %s",
		        data_recorder_output.c_str());
	}

	if (debug_get_bool_option_constellation_tracker_enable_rerun()) {
#ifdef XRT_FEATURE_RERUN
		this->rerun_stream = std::make_unique<RerunContext>();
		CT_INFO(this, "Constellation tracker Rerun stream enabled, outputting to constellation_tracker.rerun");

		if (debug_get_bool_option_constellation_tracker_rerun_spawn()) {
			this->rerun_stream->spawnViewer();
		} else {
			this->rerun_stream->stream->connect_grpc().exit_on_failure();
		}
#else
		CT_ERROR(this, "Rerun stream requested but XRT_FEATURE_RERUN is not enabled");
#endif
	}

	this->rig_calibration = std::make_unique<rig_calibration::RigCalibration>();

	for (auto &mosaic : this->mosaics) {
		for (auto &camera : mosaic->cameras) {
			// The solve works in OpenCV space, and its world is the tracking origin: that is the frame the
			// solved poses are written back into below in checkSensorCalibration.
			xrt_pose Tcv_origin_cam;
			math_pose_convert_from_opencv(&camera->locked_data.Txr_origin_cam, &Tcv_origin_cam);

			// Add the camera to the sensor calibration job
			this->rig_calibration->addCamera({
			    .mosaic_idx = mosaic->index,
			    .camera_idx = camera->index,
			    .params = camera->model,
			    .Tcv_world_cam = Tcv_origin_cam,
			    .has_concrete_pose = camera->locked_data.has_concrete_pose,
			});
		}
	}

	CT_DEBUG(this, "Created constellation tracker with %zu mosaics", this->mosaics.size());
}

ConstellationTracker::~ConstellationTracker()
{
	if (this->rig_calibration_thread.initialized) {
		os_thread_helper_destroy(&this->rig_calibration_thread);
	}

	CT_DEBUG(this, "Destroying constellation tracker");
}

bool
ConstellationTracker::needSensorCalibration()
{
	bool need_sensor_calibration = false;

	// Check if any cameras need calibration.
	for (const auto &mosaic : this->mosaics) {
		for (const auto &camera : mosaic->cameras) {
			if (!camera->locked_data.has_concrete_pose) {
				need_sensor_calibration = true;
			}
		}
	}

	return need_sensor_calibration;
}

bool
ConstellationTracker::checkSensorCalibration()
{
	std::unique_lock<os::Mutex> lock(this->rig_calibration_lock);

	if (this->running_calibration) {
		return true;
	}

	uint32_t num_cameras = 0;
	for (const auto &mosaic : this->mosaics) {
		num_cameras += mosaic->cameras.size();
	}

	// No calibration needed
	if (!this->needSensorCalibration()) {
		return true;
	}

	auto &calib = this->rig_calibration;

	// Start collecting data if we haven't
	if (!calib->isCollectingData()) {
		calib->beginCollectingData();

		// Enable the first device, disable all others, for the purposes of clean data.
		bool is_first = true;
		for (auto &device : this->devices) {
			device->enabled.store(is_first);
			is_first = false;
		}
	}

	size_t num_samples;
	if (!calib->numSamplesForBestDevice(num_samples)) {
		// Nothing yet
		return true;
	}

	// @todo Figure out a good number for this, it probably is going to depend on time, "seen by multiple cameras at
	//       once", and other factors rather than pure sample count?
	if (num_samples < (num_cameras * 1500)) {
		return true;
	}

	// Stop collecting data
	calib->endCollectingData();

	if (!this->rig_calibration_thread.initialized) {
		os_thread_helper_init(&this->rig_calibration_thread);
	}

	// If one was already running, wait for it to stop.
	os_thread_helper_stop_and_wait(&this->rig_calibration_thread);

	// Mark that we're now going to be running one
	this->running_calibration = true;

	// Try to start the new thread
	os_thread_helper_start(&this->rig_calibration_thread, run_room_calibration_func, this);

	return true;
}

void
ConstellationTracker::setupVariableTracking()
{
	u_var_add_root(this, "Constellation Tracker", true);
	u_var_add_log_level(this, &this->log_level, "Log Level");

	uint32_t mosaic_idx = 0;
	for (auto &mosaic : this->mosaics) {
		uint32_t camera_idx = 0;
		for (auto &camera : mosaic->cameras) {
			auto str =
			    "Camera " + std::to_string(camera_idx) + " (Mosaic " + std::to_string(mosaic_idx) + ")";
			u_var_add_gui_header(this, nullptr, str.c_str());

			u_var_add_sink_debug(this, &camera->fast_processing_thread_data.debug_sink,
			                     "Blob Debug Sink (Fast)");
			u_var_add_sink_debug(this, &camera->slow_processing_thread_data.debug_sink,
			                     "Blob Debug Sink (Slow)");

			u_var_add_pose(this, &camera->locked_data.Txr_origin_cam, "Camera Origin Pose");
			u_var_add_bool(this, &camera->locked_data.has_concrete_pose, "Has Concrete Pose");

			camera->scribble_settings.setupDebugTracking(this);

			camera_idx++;
		}
		mosaic_idx++;
	}
}

t_constellation_device_id_t
ConstellationTracker::addDevice(t_constellation_tracker_device_params *params, t_constellation_tracker_device *device)
{
	if (params->led_model.led_count > XRT_CONSTELLATION_MAX_LEDS_PER_DEVICE) {
		throw std::runtime_error("Device has too many LEDs, maximum is " +
		                         std::to_string(XRT_CONSTELLATION_MAX_LEDS_PER_DEVICE));
	}

	std::unique_lock lock(this->device_lock);

	if (this->devices.size() >= XRT_CONSTELLATION_MAX_DEVICES) {
		throw std::runtime_error("Maximum number of devices already added to constellation tracker");
	}

	t_constellation_device_id_t id = this->next_device_id++;

	this->devices.push_back(std::make_unique<Device>(this, params, device, id));

	CT_DEBUG(this, "Added device with ID %d to constellation tracker", id);

	const auto &new_device = this->devices.back();

	// Enable the device if there's no calibration needed or this is the only device
	if (!this->needSensorCalibration() || this->devices.size() == 1) {
		new_device->enabled.store(true);
	}

	if (this->data_recorder) {
		this->data_recorder->recordDeviceInfo(*new_device);
	}

	// The fusion has one world, so it takes its gravity from the first mosaic that defines one.
	double world_gravity_m_s2 = MATH_GRAVITY_M_S2;
	for (auto &mosaic : this->mosaics) {
		if (mosaic->tracking_origin != nullptr) {
			world_gravity_m_s2 = mosaic->world_gravity_m_s2;
			break;
		}
	}

	new_device->sensor_fusion = std::make_unique<sensor_fusion::SensorFusion>( //
	    this->ceres_context.get(),                                             //
	    this->deterministic,                                                   //
	    id,                                                                    //
	    new_device->search_model->led_model,                                   //
	    world_gravity_m_s2,                                                    //
	    new_device->params.imu_extrinsics_known,                               //
	    new_device->params.imu_calibration);                                   //

	this->rig_calibration->addDevice(id, new_device->params.imu_calibration);

	for (auto &mosaic : this->mosaics) {
		for (auto &camera : mosaic->cameras) {
			// Add the camera to the sensor fusion job
			new_device->sensor_fusion->addCamera({
			    .mosaic_idx = mosaic->index,
			    .camera_idx = camera->index,
			    .params = camera->model,
			    .moving_camera = mosaic->tracking_origin != nullptr ? camera.get() : nullptr,
			});
		}
	}

	return id;
}

void
ConstellationTracker::removeDevice(t_constellation_device_id_t device_id)
{
	std::unique_lock lock(this->device_lock);

	size_t index = 0;
	for (auto &device : this->devices) {
		if (device->id == device_id) {
			break;
		}
		index++;
	}

	if (index == this->devices.size()) {
		throw std::invalid_argument("The device ID is not present in the device list.");
	}

	// Remove the device
	this->devices.erase(this->devices.begin() + index);

	this->rig_calibration->removeDevice(device_id);
}

void
ConstellationTracker::getTrackedPose(t_constellation_device_id_t device_id,
                                     timepoint_ns when_ns,
                                     xrt_space_relation &out_relation)
{
	out_relation = XRT_SPACE_RELATION_ZERO;

	std::shared_lock lock(this->device_lock);
	for (const auto &device : this->devices) {
		if (device->id != device_id) {
			continue;
		}

		device->sensor_fusion->getTrackedPose(when_ns, out_relation);

		return;
	}

	throw std::runtime_error("Device missing, failed to get tracked pose.");
}

}; // namespace xrt::tracking::constellation

using namespace xrt::tracking::constellation;

void *
constellation_tracker_camera_slow_thread(void *ptr)
{
	Camera *camera = (Camera *)ptr;

	os_thread_helper_lock(&camera->slow_processing_thread);
	while (os_thread_helper_is_running_locked(&camera->slow_processing_thread)) {
		os_thread_helper_wait_locked(&camera->slow_processing_thread);

		std::optional<CameraSample> maybe_sample = camera->slow_processing_thread_data.sample;
		camera->slow_processing_thread_data.sample.reset();

		os_thread_helper_unlock(&camera->slow_processing_thread);

		if (auto sample = maybe_sample) {
			camera->processSampleSlow(*sample);
		}

		os_thread_helper_lock(&camera->slow_processing_thread);
	}
	os_thread_helper_unlock(&camera->slow_processing_thread);

	return NULL;
}

void *
constellation_tracker_camera_fast_thread(void *ptr)
{
	Camera *camera = (Camera *)ptr;

	os_thread_helper_lock(&camera->fast_processing_thread);
	while (os_thread_helper_is_running_locked(&camera->fast_processing_thread)) {
		os_thread_helper_wait_locked(&camera->fast_processing_thread);

		std::optional<CameraSample> maybe_sample = camera->fast_processing_thread_data.sample;
		camera->fast_processing_thread_data.sample.reset();

		os_thread_helper_unlock(&camera->fast_processing_thread);

		if (auto sample = maybe_sample) {
			if (camera->processSampleFast(*sample)) {
				CT_TRACE(camera->tracker,
				         "Fast processing for camera %p failed, deferring to slow thread",
				         (void *)camera);
				camera->deferSampleToSlowThread(*sample);
			}
		}

		os_thread_helper_lock(&camera->fast_processing_thread);
	}
	os_thread_helper_unlock(&camera->fast_processing_thread);

	return NULL;
}

void
constellation_tracker_camera_push_blobs(t_blob_sink *tbs, t_blob_observation *tbo)
{
	Camera *camera = Camera::Get(tbs);
	ConstellationTracker *tracker = camera->tracker;

	CT_TRACE(tracker, "Received blob observation at %" PRIi64 " with %u blobs", tbo->timestamp_ns, tbo->num_blobs);

#ifdef XRT_FEATURE_RERUN
	if (tracker->rerun_stream && tbo->frame != nullptr) {
		auto mosaic = camera->mosaic.lock();
		if (mosaic) {
			tracker->rerun_stream->logImageFrame(*tracker, mosaic->index, camera->index, *tbo->frame);
		}
	}
#endif

	// We own the frame reference, and don't need it past this point.
	xrt_frame_reference(&tbo->frame, nullptr);

	if (tbo->num_blobs == 0) {
		CT_TRACE(tracker, "No blobs in observation, skipping processing");
		return;
	}

	if (tracker->deterministic) {
		auto sample = CameraSample(*tbo, camera);

		// If we're in single-threaded mode, just process the sample immediately on the fast thread
		if (camera->processSampleFast(sample)) {
			CT_TRACE(tracker,
			         "Fast processing for camera %p failed in single-threaded mode, doing slow processing",
			         (void *)camera);

			camera->processSampleSlow(sample);
		}
	} else {
		// Send to the fast thread
		os_thread_helper_lock(&camera->fast_processing_thread);
		{
			if (camera->fast_processing_thread_data.sample.has_value()) {
				// Warn that we're dropping a frame
				CT_WARN(tracker,
				        "Dropping fast sample %" PRIu64 " at ts %" PRIi64
				        ". Tracker is likely running slow.",
				        camera->fast_processing_thread_data.sample->id,
				        camera->fast_processing_thread_data.sample->timestamp_ns);
			}

			camera->fast_processing_thread_data.sample = CameraSample(*tbo, camera);
			os_thread_helper_signal_locked(&camera->fast_processing_thread);
		}
		os_thread_helper_unlock(&camera->fast_processing_thread);
	}
}

void
constellation_tracker_camera_destroy(t_blob_sink *tbs)
{
	// do nothing, the constellation tracker will clean up the blob sinks when it is destroyed.
}

void
constellation_tracker_node_break_apart(xrt_frame_node *node)
{
	ConstellationTracker *tracker = ConstellationTracker::Get(node);

	tracker->running = false;

	// Stop all the threads
	for (auto &mosaic : tracker->mosaics) {
		for (auto &camera : mosaic->cameras) {
			if (camera->slow_processing_thread.initialized) {
				os_thread_helper_stop_and_wait(&camera->slow_processing_thread);
			}

			if (camera->fast_processing_thread.initialized) {
				os_thread_helper_stop_and_wait(&camera->fast_processing_thread);
			}
		}
	}
}

void
constellation_tracker_node_destroy(xrt_frame_node *node)
{
	ConstellationTracker *tracker = ConstellationTracker::Get(node);

	u_var_remove_root(tracker);

	delete tracker;
}

int
t_constellation_tracker_create(xrt_frame_context *xfctx,
                               t_constellation_tracker_params *params,
                               t_constellation_tracker **out_tracker)
{
	try {
		ConstellationTracker *tracker = new ConstellationTracker(params);

		// Add us to the frame context
		xrt_frame_context_add(xfctx, &tracker->node);

		*out_tracker = (t_constellation_tracker *)tracker;

		tracker->setupVariableTracking();
	} catch (const std::exception &e) {
		U_LOG_E("Failed to create constellation tracker: %s", e.what());
		return -1;
	}

	return 0;
}

int
t_constellation_tracker_add_device(t_constellation_tracker *raw_tracker,
                                   t_constellation_tracker_device_params *params,
                                   t_constellation_tracker_device *device,
                                   t_constellation_device_id_t *out_device_id)
{
	ConstellationTracker *tracker = ConstellationTracker::Get(raw_tracker);

	try {
		t_constellation_device_id_t device_id = tracker->addDevice(params, device);
		*out_device_id = device_id;
	} catch (const std::exception &e) {
		CT_ERROR(tracker, "Failed to add device to constellation tracker: %s", e.what());
		return -1;
	}

	return 0;
}

int
t_constellation_tracker_remove_device(t_constellation_tracker *raw_tracker, t_constellation_device_id_t device)
{
	ConstellationTracker *tracker = ConstellationTracker::Get(raw_tracker);

	try {
		tracker->removeDevice(device);
	} catch (const std::exception &e) {
		CT_ERROR(tracker, "Failed to remove device from constellation tracker: %s", e.what());
		return -1;
	}

	return 0;
}

xrt_tracking_origin *
t_constellation_tracker_get_tracking_origin(t_constellation_tracker *raw_tracker)
{
	ConstellationTracker *tracker = ConstellationTracker::Get(raw_tracker);

	return &tracker->tracking_origin;
}

int
t_constellation_tracker_get_tracked_pose(struct t_constellation_tracker *raw_tracker,
                                         t_constellation_device_id_t device,
                                         timepoint_ns when_ns,
                                         struct xrt_space_relation *out_relation)
{
	ConstellationTracker *tracker = ConstellationTracker::Get(raw_tracker);

	try {
		tracker->getTrackedPose(device, when_ns, *out_relation);
	} catch (const std::exception &e) {
		CT_ERROR(tracker, "Failed to get the tracked pose for a device from constellation tracker: %s",
		         e.what());
		return -1;
	}

	return 0;
}
