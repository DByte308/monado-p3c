// Copyright 2019-2023, Collabora, Ltd.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The compositor compute based rendering code.
 * @author Jakob Bornecrantz <jakob@collabora.com>
 * @ingroup aux_render
 */

#include "math/m_api.h"
#include "math/m_matrix_4x4_f64.h"

#include "os/os_time.h"
#include "util/u_json.h"
#include "vk/vk_mini_helpers.h"

#include "render/render_interface.h"

#include <errno.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>


/*
 *
 * Helper functions.
 *
 */

/*!
 * Get the @ref vk_bundle from @ref render_compute.
 */
static inline struct vk_bundle *
vk_from_render(struct render_compute *render)
{
	return render->r->vk;
}

static uint32_t
uint_divide_and_round_up(uint32_t a, uint32_t b)
{
	return (a + (b - 1)) / b;
}

static void
calc_dispatch_dims_1_view(const struct render_viewport_data views, uint32_t *out_w, uint32_t *out_h)
{
	// Power of two divide and round up.
	uint32_t w = uint_divide_and_round_up(views.w, 8);
	uint32_t h = uint_divide_and_round_up(views.h, 8);

	*out_w = w;
	*out_h = h;
}

struct render_post_param_desc
{
	const char *key;
	float def;
	float min;
	float max;
};

static const struct render_post_param_desc k_post_params[6] = {
    {"XRT_COMPOSITOR_COLOR_R", 1.0f, 0.5f, 1.5f},
    {"XRT_COMPOSITOR_COLOR_G", 1.0f, 0.5f, 1.5f},
    {"XRT_COMPOSITOR_COLOR_B", 1.0f, 0.5f, 1.5f},
    {"XRT_COMPOSITOR_CONTRAST", 1.0f, 0.5f, 1.5f},
    {"XRT_COMPOSITOR_SATURATION", 1.0f, 0.0f, 2.0f},
    {"XRT_COMPOSITOR_SHARPNESS", 0.0f, 0.0f, 1.0f},
};

struct render_live_settings_cache
{
	pthread_mutex_t lock;
	bool initialized;
	float env_vals[6];
	float active_vals[6];
	float env_flow;
	float active_flow;
	char settings_path[1024];
	int64_t last_check_ns;
	bool have_stat;
	time_t last_mtime_sec;
	long last_mtime_nsec;
};

static struct render_live_settings_cache g_live_settings = {
    .lock = PTHREAD_MUTEX_INITIALIZER,
    .env_vals = {1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 0.0f},
    .active_vals = {1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 0.0f},
    .last_check_ns = -250000000LL,
};

static float
parse_clamped_float(const char *s, float fallback, float min_v, float max_v)
{
	if (s == NULL || s[0] == '\0') {
		return fallback;
	}
	char *end = NULL;
	errno = 0;
	double v = strtod(s, &end);
	if (errno != 0 || end == s || !isfinite(v)) {
		return fallback;
	}
	float f = (float)v;
	if (f < min_v) {
		return min_v;
	}
	if (f > max_v) {
		return max_v;
	}
	return f;
}

static float
parse_flow_strength(const char *s, float fallback)
{
	if (s == NULL || s[0] == '\0') {
		return fallback;
	}
	if (strcmp(s, "0") == 0 || strcmp(s, "off") == 0 || strcmp(s, "false") == 0 || strcmp(s, "no") == 0) {
		return 0.0f;
	}
	if (strcmp(s, "1") == 0 || strcmp(s, "on") == 0 || strcmp(s, "true") == 0 || strcmp(s, "yes") == 0) {
		return 1.0f;
	}
	return parse_clamped_float(s, fallback, 0.0f, 1.0f);
}

static void
reload_live_post_settings(const char *path,
                          const float env_vals[6],
                          float env_flow,
                          float active_vals[6],
                          float *active_flow)
{
	for (size_t i = 0; i < 6; ++i) {
		active_vals[i] = env_vals[i];
	}
	*active_flow = env_flow;
	if (path == NULL || path[0] == '\0') {
		return;
	}
	FILE *fp = fopen(path, "rb");
	if (fp == NULL) {
		return;
	}
	char buf[65536];
	size_t n = fread(buf, 1, sizeof(buf) - 1, fp);
	bool at_eof = (feof(fp) != 0);
	fclose(fp);
	if (!at_eof && n == sizeof(buf) - 1) {
		return;
	}
	buf[n] = '\0';

	cJSON *root = cJSON_Parse(buf);
	if (root == NULL) {
		return;
	}
	for (size_t i = 0; i < 6; ++i) {
		const struct render_post_param_desc *d = &k_post_params[i];
		const cJSON *item = u_json_get(root, d->key);
		if (item == NULL) {
			continue;
		}
		if (cJSON_IsNull(item)) {
			active_vals[i] = d->def;
		} else if (cJSON_IsNumber(item) && isfinite(item->valuedouble)) {
			float f = (float)item->valuedouble;
			active_vals[i] = f < d->min ? d->min : (f > d->max ? d->max : f);
		} else if (cJSON_IsString(item) && item->valuestring != NULL) {
			active_vals[i] = parse_clamped_float(item->valuestring, active_vals[i], d->min, d->max);
		}
	}

	const cJSON *flow_item = u_json_get(root, "XRT_SMART_SMOOTHING_FLOW");
	if (flow_item != NULL) {
		if (cJSON_IsNull(flow_item)) {
			*active_flow = 1.0f;
		} else if (cJSON_IsBool(flow_item)) {
			*active_flow = cJSON_IsTrue(flow_item) ? 1.0f : 0.0f;
		} else if (cJSON_IsNumber(flow_item) && isfinite(flow_item->valuedouble)) {
			float f = (float)flow_item->valuedouble;
			*active_flow = f < 0.0f ? 0.0f : (f > 1.0f ? 1.0f : f);
		} else if (cJSON_IsString(flow_item) && flow_item->valuestring != NULL) {
			*active_flow = parse_flow_strength(flow_item->valuestring, *active_flow);
		}
	}
	cJSON_Delete(root);
}

static void
sync_live_settings_locked(int64_t now_ns)
{
	struct render_live_settings_cache *s = &g_live_settings;
	if (!s->initialized) {
		for (size_t i = 0; i < 6; ++i) {
			const struct render_post_param_desc *d = &k_post_params[i];
			s->env_vals[i] = parse_clamped_float(getenv(d->key), d->def, d->min, d->max);
			s->active_vals[i] = s->env_vals[i];
		}

		const char *ss = getenv("XRT_SMART_SMOOTHING");
		bool ss_on = (ss != NULL && ss[0] != '\0' && strcmp(ss, "0") != 0 && strcmp(ss, "off") != 0 &&
		              strcmp(ss, "false") != 0 && strcmp(ss, "no") != 0);
		s->env_flow = parse_flow_strength(getenv("XRT_SMART_SMOOTHING_FLOW"), ss_on ? 1.0f : 0.0f);
		s->active_flow = s->env_flow;

		const char *rt = getenv("XDG_RUNTIME_DIR");
		if (rt != NULL && rt[0] != '\0') {
			snprintf(s->settings_path, sizeof(s->settings_path), "%s/pimax-p3c/settings.json", rt);
		}
		s->initialized = true;
	}

	if (s->settings_path[0] != '\0' && (now_ns - s->last_check_ns) >= 250000000LL) {
		s->last_check_ns = now_ns;
		struct stat st;
		if (stat(s->settings_path, &st) == 0) {
			if (!s->have_stat || st.st_mtim.tv_sec != s->last_mtime_sec ||
			    st.st_mtim.tv_nsec != s->last_mtime_nsec) {
				s->have_stat = true;
				s->last_mtime_sec = st.st_mtim.tv_sec;
				s->last_mtime_nsec = st.st_mtim.tv_nsec;
				reload_live_post_settings(s->settings_path, s->env_vals, s->env_flow, s->active_vals,
				                          &s->active_flow);
			}
		} else if (s->have_stat) {
			s->have_stat = false;
			s->last_mtime_sec = 0;
			s->last_mtime_nsec = 0;
			reload_live_post_settings(NULL, s->env_vals, s->env_flow, s->active_vals, &s->active_flow);
		}
	}
}

static float
render_get_smart_smoothing_flow_strength(int64_t now_ns)
{
	pthread_mutex_lock(&g_live_settings.lock);
	sync_live_settings_locked(now_ns);
	float flow = g_live_settings.active_flow;
	pthread_mutex_unlock(&g_live_settings.lock);
	return flow;
}

static void
render_post_process_fill_ubo(struct render_compute_distortion_ubo_data *data, float flow_scale)
{
	pthread_mutex_lock(&g_live_settings.lock);
	sync_live_settings_locked(os_monotonic_get_ns());

	for (size_t i = 0; i < 4; ++i) {
		data->color_gain_contrast[i] = g_live_settings.active_vals[i];
	}
	data->sat_sharp_pad[0] = g_live_settings.active_vals[4];
	data->sat_sharp_pad[1] = g_live_settings.active_vals[5];
	data->sat_sharp_pad[2] = flow_scale;
	data->sat_sharp_pad[3] = 0.0f;
	pthread_mutex_unlock(&g_live_settings.lock);
}

/*
 * For dispatching compute to the view, calculate the number of groups.
 */
static void
calc_dispatch_dims_views(const struct render_viewport_data views[XRT_MAX_VIEWS],
                         uint32_t view_count,
                         uint32_t *out_w,
                         uint32_t *out_h)
{
#define IMAX(a, b) ((a) > (b) ? (a) : (b))
	uint32_t w = 0;
	uint32_t h = 0;
	for (uint32_t i = 0; i < view_count; ++i) {
		w = IMAX(w, views[i].w);
		h = IMAX(h, views[i].h);
	}
#undef IMAX

	// Power of two divide and round up.
	w = uint_divide_and_round_up(w, 8);
	h = uint_divide_and_round_up(h, 8);

	*out_w = w;
	*out_h = h;
}


/*
 *
 * Vulkan helpers.
 *
 */

XRT_MAYBE_UNUSED static void
update_compute_layer_descriptor_set(struct vk_bundle *vk,
                                    uint32_t src_binding,
                                    VkSampler src_samplers[RENDER_MAX_IMAGES_SIZE],
                                    VkImageView src_image_views[RENDER_MAX_IMAGES_SIZE],
                                    uint32_t image_count,
                                    uint32_t target_binding,
                                    VkImageView target_image_view,
                                    uint32_t ubo_binding,
                                    VkBuffer ubo_buffer,
                                    VkDeviceSize ubo_size,
                                    VkDescriptorSet descriptor_set)
{
	VkDescriptorImageInfo src_image_info[RENDER_MAX_IMAGES_SIZE];
	for (uint32_t i = 0; i < image_count; i++) {
		src_image_info[i].sampler = src_samplers[i];
		src_image_info[i].imageView = src_image_views[i];
		src_image_info[i].imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
	}

	VkDescriptorImageInfo target_image_info = {
	    .imageView = target_image_view,
	    .imageLayout = VK_IMAGE_LAYOUT_GENERAL,
	};

	VkDescriptorBufferInfo buffer_info = {
	    .buffer = ubo_buffer,
	    .offset = 0,
	    .range = ubo_size,
	};

	VkWriteDescriptorSet write_descriptor_sets[3] = {
	    {
	        .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
	        .dstSet = descriptor_set,
	        .dstBinding = src_binding,
	        .descriptorCount = image_count,
	        .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
	        .pImageInfo = src_image_info,
	    },
	    {
	        .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
	        .dstSet = descriptor_set,
	        .dstBinding = target_binding,
	        .descriptorCount = 1,
	        .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,
	        .pImageInfo = &target_image_info,
	    },
	    {
	        .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
	        .dstSet = descriptor_set,
	        .dstBinding = ubo_binding,
	        .descriptorCount = 1,
	        .descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER,
	        .pBufferInfo = &buffer_info,
	    },
	};

	vk->vkUpdateDescriptorSets(            //
	    vk->device,                        //
	    ARRAY_SIZE(write_descriptor_sets), // descriptorWriteCount
	    write_descriptor_sets,             // pDescriptorWrites
	    0,                                 // descriptorCopyCount
	    NULL);                             // pDescriptorCopies
}

XRT_MAYBE_UNUSED static void
update_compute_shared_descriptor_set(struct vk_bundle *vk,
                                     uint32_t src_binding,
                                     VkSampler src_samplers[XRT_MAX_VIEWS],
                                     VkImageView src_image_views[XRT_MAX_VIEWS],
                                     uint32_t distortion_binding,
                                     VkSampler distortion_samplers[3 * XRT_MAX_VIEWS],
                                     VkImageView distortion_image_views[3 * XRT_MAX_VIEWS],
                                     uint32_t target_binding,
                                     VkImageView target_image_view,
                                     uint32_t ubo_binding,
                                     VkBuffer ubo_buffer,
                                     VkDeviceSize ubo_size,
                                     uint32_t optical_flow_binding,
                                     VkSampler optical_flow_samplers[XRT_MAX_VIEWS],
                                     VkImageView optical_flow_image_views[XRT_MAX_VIEWS],
                                     VkDescriptorSet descriptor_set,
                                     uint32_t view_count)
{
	VkDescriptorImageInfo src_image_info[XRT_MAX_VIEWS];
	for (uint32_t i = 0; i < view_count; ++i) {
		src_image_info[i].sampler = src_samplers[i];
		src_image_info[i].imageView = src_image_views[i];
		src_image_info[i].imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
	}

	VkDescriptorImageInfo distortion_image_info[3 * XRT_MAX_VIEWS];
	for (uint32_t i = 0; i < 3 * view_count; ++i) {
		distortion_image_info[i].sampler = distortion_samplers[i];
		distortion_image_info[i].imageView = distortion_image_views[i];
		distortion_image_info[i].imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
	}

	VkDescriptorImageInfo target_image_info = {
	    .imageView = target_image_view,
	    .imageLayout = VK_IMAGE_LAYOUT_GENERAL,
	};

	VkDescriptorBufferInfo buffer_info = {
	    .buffer = ubo_buffer,
	    .offset = 0,
	    .range = ubo_size,
	};

	VkDescriptorImageInfo flow_image_info[XRT_MAX_VIEWS];
	for (uint32_t i = 0; i < view_count; ++i) {
		flow_image_info[i].sampler = optical_flow_samplers[i];
		flow_image_info[i].imageView = optical_flow_image_views[i];
		flow_image_info[i].imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
	}

	VkWriteDescriptorSet write_descriptor_sets[5] = {
	    {
	        .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
	        .dstSet = descriptor_set,
	        .dstBinding = src_binding,
	        .descriptorCount = view_count,
	        .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
	        .pImageInfo = src_image_info,
	    },
	    {
	        .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
	        .dstSet = descriptor_set,
	        .dstBinding = distortion_binding,
	        .descriptorCount = 3 * view_count,
	        .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
	        .pImageInfo = distortion_image_info,
	    },
	    {
	        .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
	        .dstSet = descriptor_set,
	        .dstBinding = target_binding,
	        .descriptorCount = 1,
	        .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,
	        .pImageInfo = &target_image_info,
	    },
	    {
	        .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
	        .dstSet = descriptor_set,
	        .dstBinding = ubo_binding,
	        .descriptorCount = 1,
	        .descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER,
	        .pBufferInfo = &buffer_info,
	    },
	    {
	        .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
	        .dstSet = descriptor_set,
	        .dstBinding = optical_flow_binding,
	        .descriptorCount = view_count,
	        .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
	        .pImageInfo = flow_image_info,
	    },
	};

	vk->vkUpdateDescriptorSets(            //
	    vk->device,                        //
	    ARRAY_SIZE(write_descriptor_sets), // descriptorWriteCount
	    write_descriptor_sets,             // pDescriptorWrites
	    0,                                 // descriptorCopyCount
	    NULL);                             // pDescriptorCopies
}

XRT_MAYBE_UNUSED static void
update_compute_descriptor_set_target(struct vk_bundle *vk,
                                     uint32_t target_binding,
                                     VkImageView target_image_view,
                                     uint32_t ubo_binding,
                                     VkBuffer ubo_buffer,
                                     VkDeviceSize ubo_size,
                                     VkDescriptorSet descriptor_set,
                                     uint32_t view_count)
{
	VkDescriptorImageInfo target_image_info = {
	    .imageView = target_image_view,
	    .imageLayout = VK_IMAGE_LAYOUT_GENERAL,
	};

	VkDescriptorBufferInfo buffer_info = {
	    .buffer = ubo_buffer,
	    .offset = 0,
	    .range = ubo_size,
	};

	VkWriteDescriptorSet write_descriptor_sets[2] = {
	    {
	        .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
	        .dstSet = descriptor_set,
	        .dstBinding = target_binding,
	        .descriptorCount = 1,
	        .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,
	        .pImageInfo = &target_image_info,
	    },
	    {
	        .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
	        .dstSet = descriptor_set,
	        .dstBinding = ubo_binding,
	        .descriptorCount = 1,
	        .descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER,
	        .pBufferInfo = &buffer_info,
	    },
	};

	vk->vkUpdateDescriptorSets(            //
	    vk->device,                        //
	    ARRAY_SIZE(write_descriptor_sets), // descriptorWriteCount
	    write_descriptor_sets,             // pDescriptorWrites
	    0,                                 // descriptorCopyCount
	    NULL);                             // pDescriptorCopies
}

static void
dispatch_project_pipeline(struct render_compute *render,
                          VkSampler src_samplers[XRT_MAX_VIEWS],
                          VkImageView src_image_views[XRT_MAX_VIEWS],
                          const struct xrt_normalized_rect src_norm_rects[XRT_MAX_VIEWS],
                          VkImage target_image,
                          VkImageView target_image_view,
                          VkImageLayout target_final_layout,
                          const struct render_viewport_data views[XRT_MAX_VIEWS],
                          VkPipeline pipeline)
{
	struct vk_bundle *vk = vk_from_render(render);
	struct render_resources *r = render->r;


	/*
	 * UBO
	 */

	float flow_scale = r->compute.optical_flow.active_flow_scale;
	r->compute.optical_flow.active_flow_scale = 0.0f;

	struct render_compute_distortion_ubo_data *data =
	    (struct render_compute_distortion_ubo_data *)r->compute.distortion.ubo.mapped;
	for (uint32_t i = 0; i < render->r->view_count; ++i) {
		data->views[i] = views[i];
		data->post_transforms[i] = src_norm_rects[i];
	}
	render_post_process_fill_ubo(data, flow_scale);


	/*
	 * Source, target and distortion images.
	 */

	VkImageSubresourceRange subresource_range = {
	    .aspectMask = VK_IMAGE_ASPECT_COLOR_BIT,
	    .baseMipLevel = 0,
	    .levelCount = VK_REMAINING_MIP_LEVELS,
	    .baseArrayLayer = 0,
	    .layerCount = VK_REMAINING_ARRAY_LAYERS,
	};

	vk_cmd_image_barrier_gpu_locked( //
	    vk,                          //
	    r->cmd,                      //
	    target_image,                //
	    0,                           //
	    VK_ACCESS_SHADER_WRITE_BIT,  //
	    VK_IMAGE_LAYOUT_UNDEFINED,   //
	    VK_IMAGE_LAYOUT_GENERAL,     //
	    subresource_range);          //

	VkSampler sampler = r->samplers.clamp_to_edge;
	VkSampler distortion_samplers[3 * XRT_MAX_VIEWS];
	VkSampler flow_samplers[XRT_MAX_VIEWS];
	VkImageView flow_image_views[XRT_MAX_VIEWS];
	for (uint32_t i = 0; i < render->r->view_count; ++i) {
		distortion_samplers[3 * i + 0] = sampler;
		distortion_samplers[3 * i + 1] = sampler;
		distortion_samplers[3 * i + 2] = sampler;
		flow_samplers[i] = sampler;
		flow_image_views[i] = (flow_scale > 0.001f) ? r->compute.optical_flow.views[i].flow_smooth.view
		                                            : r->mock.color.image_view;
	}

	update_compute_shared_descriptor_set( //
	    vk,                               //
	    r->compute.src_binding,           //
	    src_samplers,                     //
	    src_image_views,                  //
	    r->compute.distortion_binding,    //
	    distortion_samplers,              //
	    r->distortion.image_views,        //
	    r->compute.target_binding,        //
	    target_image_view,                //
	    r->compute.ubo_binding,           //
	    r->compute.distortion.ubo.buffer, //
	    VK_WHOLE_SIZE,                    //
	    r->compute.optical_flow_binding,  //
	    flow_samplers,                    //
	    flow_image_views,                 //
	    render->shared_descriptor_set,    //
	    render->r->view_count);           //

	vk->vkCmdBindPipeline(              //
	    r->cmd,                         //
	    VK_PIPELINE_BIND_POINT_COMPUTE, // pipelineBindPoint
	    pipeline);                      // pipeline

	vk->vkCmdBindDescriptorSets(               //
	    r->cmd,                                //
	    VK_PIPELINE_BIND_POINT_COMPUTE,        // pipelineBindPoint
	    r->compute.distortion.pipeline_layout, // layout
	    0,                                     // firstSet
	    1,                                     // descriptorSetCount
	    &render->shared_descriptor_set,        // pDescriptorSets
	    0,                                     // dynamicOffsetCount
	    NULL);                                 // pDynamicOffsets


	uint32_t w = 0, h = 0;
	calc_dispatch_dims_views(views, render->r->view_count, &w, &h);
	assert(w != 0 && h != 0);

	vk->vkCmdDispatch(  //
	    r->cmd,         //
	    w,              // groupCountX
	    h,              // groupCountY
	    r->view_count); // groupCountZ

	VkImageMemoryBarrier memoryBarrier = {
	    .sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER,
	    .srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT,
	    .dstAccessMask = VK_ACCESS_MEMORY_READ_BIT,
	    .oldLayout = VK_IMAGE_LAYOUT_GENERAL,
	    .newLayout = target_final_layout,
	    .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
	    .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
	    .image = target_image,
	    .subresourceRange = subresource_range,
	};

	vk->vkCmdPipelineBarrier(                 //
	    r->cmd,                               //
	    VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, //
	    VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,    //
	    0,                                    //
	    0,                                    //
	    NULL,                                 //
	    0,                                    //
	    NULL,                                 //
	    1,                                    //
	    &memoryBarrier);                      //
}


/*
 *
 * 'Exported' functions.
 *
 */

bool
render_compute_init(struct render_compute *render, struct render_resources *r)
{
	VkResult ret;

	assert(render->r == NULL);

	struct vk_bundle *vk = r->vk;
	render->r = r;

	for (uint32_t i = 0; i < RENDER_MAX_LAYER_RUNS_COUNT(r); i++) {
		ret = vk_create_descriptor_set(             //
		    vk,                                     // vk_bundle
		    r->compute.descriptor_pool,             // descriptor_pool
		    r->compute.layer.descriptor_set_layout, // descriptor_set_layout
		    &render->layer_descriptor_sets[i]);     // descriptor_set
		VK_CHK_WITH_RET(ret, "vk_create_descriptor_set", false);

		VK_NAME_DESCRIPTOR_SET(vk, render->layer_descriptor_sets[i], "render_compute layer descriptor set");
	}

	ret = vk_create_descriptor_set(                  //
	    vk,                                          // vk_bundle
	    r->compute.descriptor_pool,                  // descriptor_pool
	    r->compute.distortion.descriptor_set_layout, // descriptor_set_layout
	    &render->shared_descriptor_set);             // descriptor_set
	VK_CHK_WITH_RET(ret, "vk_create_descriptor_set", false);

	VK_NAME_DESCRIPTOR_SET(vk, render->shared_descriptor_set, "render_compute shared descriptor set");

	return true;
}

bool
render_compute_begin(struct render_compute *render)
{
	VkResult ret;
	struct vk_bundle *vk = vk_from_render(render);

	ret = vk->vkResetCommandPool(vk->device, render->r->cmd_pool, 0);
	VK_CHK_WITH_RET(ret, "vkResetCommandPool", false);

	VkCommandBufferBeginInfo begin_info = {
	    .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
	    .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT,
	};

	ret = vk->vkBeginCommandBuffer( //
	    render->r->cmd,             //
	    &begin_info);               //
	VK_CHK_WITH_RET(ret, "vkBeginCommandBuffer", false);

	vk->vkCmdResetQueryPool(   //
	    render->r->cmd,        //
	    render->r->query_pool, //
	    0,                     // firstQuery
	    2);                    // queryCount

	vk->vkCmdWriteTimestamp(               //
	    render->r->cmd,                    //
	    VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, // pipelineStage
	    render->r->query_pool,             //
	    0);                                // query

	return true;
}

bool
render_compute_end(struct render_compute *render)
{
	struct vk_bundle *vk = vk_from_render(render);
	VkResult ret;

	vk->vkCmdWriteTimestamp(                  //
	    render->r->cmd,                       //
	    VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, // pipelineStage
	    render->r->query_pool,                //
	    1);                                   // query

	ret = vk->vkEndCommandBuffer(render->r->cmd);
	VK_CHK_WITH_RET(ret, "vkEndCommandBuffer", false);

	return true;
}

void
render_compute_fini(struct render_compute *render)
{
	assert(render->r != NULL);

	struct vk_bundle *vk = vk_from_render(render);

	// Reclaimed by vkResetDescriptorPool.
	render->shared_descriptor_set = VK_NULL_HANDLE;
	for (uint32_t i = 0; i < ARRAY_SIZE(render->layer_descriptor_sets); i++) {
		render->layer_descriptor_sets[i] = VK_NULL_HANDLE;
	}

	vk->vkResetDescriptorPool(vk->device, render->r->compute.descriptor_pool, 0);

	render->r = NULL;
}

void
render_compute_layers(struct render_compute *render,
                      VkDescriptorSet descriptor_set,
                      VkBuffer ubo,
                      VkSampler src_samplers[RENDER_MAX_IMAGES_SIZE],
                      VkImageView src_image_views[RENDER_MAX_IMAGES_SIZE],
                      uint32_t num_srcs,
                      VkImageView target_image_view,
                      const struct render_viewport_data *view,
                      bool do_timewarp)
{
	assert(render->r != NULL);

	struct vk_bundle *vk = vk_from_render(render);
	struct render_resources *r = render->r;


	/*
	 * Source, target and distortion images.
	 */

	update_compute_layer_descriptor_set( //
	    vk,                              //
	    r->compute.src_binding,          //
	    src_samplers,                    //
	    src_image_views,                 //
	    num_srcs,                        //
	    r->compute.target_binding,       //
	    target_image_view,               //
	    r->compute.ubo_binding,          //
	    ubo,                             //
	    VK_WHOLE_SIZE,                   //
	    descriptor_set);                 //

	VkPipeline pipeline = do_timewarp ? r->compute.layer.timewarp_pipeline : r->compute.layer.non_timewarp_pipeline;
	vk->vkCmdBindPipeline(              //
	    render->r->cmd,                 //
	    VK_PIPELINE_BIND_POINT_COMPUTE, // pipelineBindPoint
	    pipeline);                      // pipeline

	vk->vkCmdBindDescriptorSets(          //
	    r->cmd,                           //
	    VK_PIPELINE_BIND_POINT_COMPUTE,   // pipelineBindPoint
	    r->compute.layer.pipeline_layout, // layout
	    0,                                // firstSet
	    1,                                // descriptorSetCount
	    &descriptor_set,                  // pDescriptorSets
	    0,                                // dynamicOffsetCount
	    NULL);                            // pDynamicOffsets


	uint32_t w = 0, h = 0;
	calc_dispatch_dims_1_view(*view, &w, &h);
	assert(w != 0 && h != 0);

	vk->vkCmdDispatch( //
	    r->cmd,        //
	    w,             // groupCountX
	    h,             // groupCountY
	    1);            // groupCountZ
}

void
render_compute_projection_timewarp(struct render_compute *render,
                                   VkSampler src_samplers[XRT_MAX_VIEWS],
                                   VkImageView src_image_views[XRT_MAX_VIEWS],
                                   const struct xrt_normalized_rect src_norm_rects[XRT_MAX_VIEWS],
                                   const struct xrt_pose src_poses[XRT_MAX_VIEWS],
                                   const struct xrt_fov src_fovs[XRT_MAX_VIEWS],
                                   const struct xrt_pose new_poses_scanout_begin[XRT_MAX_VIEWS],
                                   const struct xrt_pose new_poses_scanout_end[XRT_MAX_VIEWS],
                                   VkImage target_image,
                                   VkImageView target_image_view,
                                   VkImageLayout target_final_layout,
                                   const struct render_viewport_data views[XRT_MAX_VIEWS])
{
	assert(render->r != NULL);
	struct render_resources *r = render->r;


	/*
	 * UBO
	 */

	struct xrt_matrix_4x4 time_warp_matrix_scanout_begin[XRT_MAX_VIEWS];
	struct xrt_matrix_4x4 time_warp_matrix_scanout_end[XRT_MAX_VIEWS];
	for (uint32_t i = 0; i < render->r->view_count; ++i) {
		render_calc_time_warp_matrix(            //
		    &src_poses[i],                       //
		    &src_fovs[i],                        //
		    &new_poses_scanout_begin[i],         //
		    &time_warp_matrix_scanout_begin[i]); //

		render_calc_time_warp_matrix(          //
		    &src_poses[i],                     //
		    &src_fovs[i],                      //
		    &new_poses_scanout_end[i],         //
		    &time_warp_matrix_scanout_end[i]); //
	}

	struct render_compute_distortion_ubo_data *data =
	    (struct render_compute_distortion_ubo_data *)r->compute.distortion.ubo.mapped;
	for (uint32_t i = 0; i < render->r->view_count; ++i) {
		data->views[i] = views[i];
		data->pre_transforms[i] = r->distortion.uv_to_tanangle[i];
		data->transform_timewarp_scanout_begin[i] = time_warp_matrix_scanout_begin[i];
		data->transform_timewarp_scanout_end[i] = time_warp_matrix_scanout_end[i];
		data->post_transforms[i] = src_norm_rects[i];
	}

	dispatch_project_pipeline(render, src_samplers, src_image_views, src_norm_rects, target_image,
	                          target_image_view, target_final_layout, views,
	                          r->compute.distortion.timewarp_pipeline);
}


/*
 * This function is intended to be used on content already timewarped to new_poses_scanout_begin.
 * It performs only the timewarp nesscary to compensate for the time delta between the start and end of
 * scanout.
 */
void
render_compute_projection_scanout_compensation(struct render_compute *render,
                                               VkSampler src_samplers[XRT_MAX_VIEWS],
                                               VkImageView src_image_views[XRT_MAX_VIEWS],
                                               const struct xrt_normalized_rect src_rects[XRT_MAX_VIEWS],
                                               const struct xrt_fov src_fovs[XRT_MAX_VIEWS],
                                               const struct xrt_pose new_poses_scanout_begin[XRT_MAX_VIEWS],
                                               const struct xrt_pose new_poses_scanout_end[XRT_MAX_VIEWS],
                                               VkImage target_image,
                                               VkImageView target_image_view,
                                               VkImageLayout target_final_layout,
                                               const struct render_viewport_data views[XRT_MAX_VIEWS])
{
	assert(render->r != NULL);
	struct render_resources *r = render->r;


	/*
	 * UBO
	 */

	struct xrt_matrix_4x4 time_warp_matrix_scanout_begin[XRT_MAX_VIEWS];
	struct xrt_matrix_4x4 time_warp_matrix_scanout_end[XRT_MAX_VIEWS];
	for (uint32_t i = 0; i < render->r->view_count; ++i) {
		render_calc_time_warp_projection(&src_fovs[i], &time_warp_matrix_scanout_begin[i]);

		render_calc_time_warp_matrix(          //
		    &new_poses_scanout_begin[i],       //
		    &src_fovs[i],                      //
		    &new_poses_scanout_end[i],         //
		    &time_warp_matrix_scanout_end[i]); //
	}

	struct render_compute_distortion_ubo_data *data =
	    (struct render_compute_distortion_ubo_data *)r->compute.distortion.ubo.mapped;
	for (uint32_t i = 0; i < render->r->view_count; ++i) {
		data->views[i] = views[i];
		data->pre_transforms[i] = r->distortion.uv_to_tanangle[i];
		data->transform_timewarp_scanout_begin[i] = time_warp_matrix_scanout_begin[i];
		data->transform_timewarp_scanout_end[i] = time_warp_matrix_scanout_end[i];
		data->post_transforms[i] = src_rects[i];
	}

	dispatch_project_pipeline(render, src_samplers, src_image_views, src_rects, target_image, target_image_view,
	                          target_final_layout, views, r->compute.distortion.timewarp_pipeline);
}

void
render_compute_projection_no_timewarp(struct render_compute *render,
                                      VkSampler src_samplers[XRT_MAX_VIEWS],
                                      VkImageView src_image_views[XRT_MAX_VIEWS],
                                      const struct xrt_normalized_rect src_rects[XRT_MAX_VIEWS],
                                      VkImage target_image,
                                      VkImageView target_image_view,
                                      VkImageLayout target_final_layout,
                                      const struct render_viewport_data views[XRT_MAX_VIEWS])
{
	assert(render->r != NULL);
	struct render_resources *r = render->r;

	dispatch_project_pipeline(render, src_samplers, src_image_views, src_rects, target_image, target_image_view,
	                          target_final_layout, views, r->compute.distortion.pipeline);
}

struct optical_flow_push_constants
{
	struct xrt_matrix_4x4 rot_prev_from_curr;
	float rect[4];
	float params[4];
};

static void
dispatch_optical_flow_pass(struct render_compute *render,
                           VkPipeline pipeline,
                           VkImageView in_a,
                           VkImageView in_b,
                           VkImageView in_c,
                           VkImage out_image,
                           VkImageView out_view,
                           uint32_t out_dim,
                           const struct optical_flow_push_constants *pc)
{
	struct vk_bundle *vk = vk_from_render(render);
	struct render_resources *r = render->r;

	VkDescriptorSet ds = VK_NULL_HANDLE;
	VkResult ret = vk_create_descriptor_set(               //
	    vk,                                                //
	    r->compute.descriptor_pool,                        //
	    r->compute.optical_flow.descriptor_set_layout,     //
	    &ds);                                              //
	if (ret != VK_SUCCESS) {
		return;
	}

	VkImageSubresourceRange subresource_range = {
	    .aspectMask = VK_IMAGE_ASPECT_COLOR_BIT,
	    .baseMipLevel = 0,
	    .levelCount = 1,
	    .baseArrayLayer = 0,
	    .layerCount = 1,
	};

	vk_cmd_image_barrier_locked(           //
	    vk,                                //
	    r->cmd,                            //
	    out_image,                         //
	    0,                                 //
	    VK_ACCESS_SHADER_WRITE_BIT,        //
	    VK_IMAGE_LAYOUT_UNDEFINED,         //
	    VK_IMAGE_LAYOUT_GENERAL,           //
	    VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, //
	    VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, //
	    subresource_range);                //

	VkSampler sampler = r->samplers.clamp_to_edge;
	VkDescriptorImageInfo infos[4] = {
	    {.sampler = sampler, .imageView = in_a, .imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
	    {.sampler = sampler, .imageView = in_b, .imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
	    {.sampler = sampler, .imageView = in_c, .imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
	    {.imageView = out_view, .imageLayout = VK_IMAGE_LAYOUT_GENERAL},
	};
	VkWriteDescriptorSet writes[4] = {
	    {.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, .dstSet = ds, .dstBinding = 0, .descriptorCount = 1, .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, .pImageInfo = &infos[0]},
	    {.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, .dstSet = ds, .dstBinding = 1, .descriptorCount = 1, .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, .pImageInfo = &infos[1]},
	    {.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, .dstSet = ds, .dstBinding = 2, .descriptorCount = 1, .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, .pImageInfo = &infos[2]},
	    {.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, .dstSet = ds, .dstBinding = 3, .descriptorCount = 1, .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, .pImageInfo = &infos[3]},
	};
	vk->vkUpdateDescriptorSets(vk->device, ARRAY_SIZE(writes), writes, 0, NULL);

	vk->vkCmdBindPipeline(r->cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline);
	vk->vkCmdBindDescriptorSets(r->cmd, VK_PIPELINE_BIND_POINT_COMPUTE, r->compute.optical_flow.pipeline_layout,
	                            0, 1, &ds, 0, NULL);
	vk->vkCmdPushConstants(r->cmd, r->compute.optical_flow.pipeline_layout, VK_SHADER_STAGE_COMPUTE_BIT, 0,
	                       sizeof(*pc), pc);

	uint32_t gx = uint_divide_and_round_up(out_dim, 8);
	vk->vkCmdDispatch(r->cmd, gx, gx, 1);

	vk_cmd_image_barrier_locked(                //
	    vk,                                     //
	    r->cmd,                                 //
	    out_image,                              //
	    VK_ACCESS_SHADER_WRITE_BIT,             //
	    VK_ACCESS_SHADER_READ_BIT,              //
	    VK_IMAGE_LAYOUT_GENERAL,                //
	    VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, //
	    VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,   //
	    VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,   //
	    subresource_range);                     //
}

void
render_compute_optical_flow_reset(struct render_compute *render)
{
	assert(render->r != NULL);
	render->r->compute.optical_flow.active_flow_scale = 0.0f;
	render->r->compute.optical_flow.has_last_layer = false;
	render->r->compute.optical_flow.has_prev = false;
	render->r->compute.optical_flow.has_curr = false;
	render->r->compute.optical_flow.flow_valid = false;
	render->r->compute.optical_flow.repeat_count = 0;
}

void
render_compute_optical_flow_update(struct render_compute *render,
                                   VkImageView src_image_views[XRT_MAX_VIEWS],
                                   const struct xrt_normalized_rect src_norm_rects[XRT_MAX_VIEWS],
                                   const struct xrt_pose src_poses[XRT_MAX_VIEWS],
                                   const struct xrt_fov src_fovs[XRT_MAX_VIEWS],
                                   bool is_new_app_frame)
{
	assert(render->r != NULL);
	struct render_resources *r = render->r;
	int64_t now_ns = os_monotonic_get_ns();
	float strength = render_get_smart_smoothing_flow_strength(now_ns);
	if (strength <= 0.001f) {
		r->compute.optical_flow.active_flow_scale = 0.0f;
		return;
	}

	uint32_t curr = r->compute.optical_flow.curr_slot;
	VkImageView mock_view = r->mock.color.image_view;

	if (is_new_app_frame) {
		curr ^= 1;
		r->compute.optical_flow.curr_slot = curr;

		int64_t dt = now_ns - r->compute.optical_flow.last_new_frame_ns;
		if (!r->compute.optical_flow.has_curr || r->compute.optical_flow.last_new_frame_ns == 0 ||
		    dt < 2000000LL || dt > 100000000LL) {
			r->compute.optical_flow.has_prev = false;
			r->compute.optical_flow.dt_app_ns = 0;
		} else {
			r->compute.optical_flow.has_prev = true;
			r->compute.optical_flow.dt_app_ns = dt;
		}
		r->compute.optical_flow.has_curr = true;
		r->compute.optical_flow.last_new_frame_ns = now_ns;
		r->compute.optical_flow.repeat_count = 0;
		r->compute.optical_flow.flow_valid = false;
		r->compute.optical_flow.active_flow_scale = 0.0f;

		for (uint32_t i = 0; i < r->view_count; ++i) {
			r->compute.optical_flow.hist_poses[curr][i] = src_poses[i];
			r->compute.optical_flow.hist_fovs[curr][i] = src_fovs[i];

			struct optical_flow_push_constants pc = {0};
			math_matrix_4x4_identity(&pc.rot_prev_from_curr);
			pc.rect[0] = src_norm_rects[i].x;
			pc.rect[1] = src_norm_rects[i].y;
			pc.rect[2] = src_norm_rects[i].w;
			pc.rect[3] = src_norm_rects[i].h;

			pc.params[0] = (float)RENDER_OPTICAL_FLOW_FINE_DIM;
			pc.params[1] = (float)RENDER_OPTICAL_FLOW_FINE_DIM;
			dispatch_optical_flow_pass( //
			    render,                 //
			    r->compute.optical_flow.luma_pipeline,
			    src_image_views[i], mock_view, mock_view,
			    r->compute.optical_flow.views[i].luma_fine[curr].image,
			    r->compute.optical_flow.views[i].luma_fine[curr].view,
			    RENDER_OPTICAL_FLOW_FINE_DIM, &pc);

			pc.params[0] = (float)RENDER_OPTICAL_FLOW_COARSE_DIM;
			pc.params[1] = (float)RENDER_OPTICAL_FLOW_COARSE_DIM;
			dispatch_optical_flow_pass( //
			    render,                 //
			    r->compute.optical_flow.luma_pipeline,
			    src_image_views[i], mock_view, mock_view,
			    r->compute.optical_flow.views[i].luma_coarse[curr].image,
			    r->compute.optical_flow.views[i].luma_coarse[curr].view,
			    RENDER_OPTICAL_FLOW_COARSE_DIM, &pc);
		}
		return;
	}

	// Repeated app frame: estimate once on repeat_count == 1, extrapolate smoothly up to repeat 3.
	r->compute.optical_flow.repeat_count++;
	uint32_t rep = r->compute.optical_flow.repeat_count;
	if (!r->compute.optical_flow.has_prev || !r->compute.optical_flow.has_curr ||
	    r->compute.optical_flow.dt_app_ns <= 0 || rep > 3) {
		r->compute.optical_flow.active_flow_scale = 0.0f;
		return;
	}

	uint32_t prev = curr ^ 1;
	if (rep == 1) {
		for (uint32_t i = 0; i < r->view_count; ++i) {
			struct render_optical_flow_view *rv = &r->compute.optical_flow.views[i];
			struct xrt_normalized_rect pre_rect = {0};
			render_calc_uv_to_tangent_lengths_rect(&r->compute.optical_flow.hist_fovs[curr][i], &pre_rect);

			struct optical_flow_push_constants pc = {0};
			render_calc_time_warp_matrix(&r->compute.optical_flow.hist_poses[prev][i],
			                             &r->compute.optical_flow.hist_fovs[prev][i],
			                             &r->compute.optical_flow.hist_poses[curr][i],
			                             &pc.rot_prev_from_curr);
			pc.rect[0] = pre_rect.x;
			pc.rect[1] = pre_rect.y;
			pc.rect[2] = pre_rect.w;
			pc.rect[3] = pre_rect.h;

			// Coarse search (64x64, radius 5)
			pc.params[0] = (float)RENDER_OPTICAL_FLOW_COARSE_DIM;
			pc.params[1] = (float)RENDER_OPTICAL_FLOW_COARSE_DIM;
			pc.params[2] = 5.0f;
			pc.params[3] = 0.0f;
			dispatch_optical_flow_pass(render, r->compute.optical_flow.estimate_pipeline,
			                           rv->luma_coarse[curr].view, rv->luma_coarse[prev].view,
			                           mock_view, rv->flow_coarse.image, rv->flow_coarse.view,
			                           RENDER_OPTICAL_FLOW_COARSE_DIM, &pc);

			// Fine refinement (256x256, radius 2)
			pc.params[0] = (float)RENDER_OPTICAL_FLOW_FINE_DIM;
			pc.params[1] = (float)RENDER_OPTICAL_FLOW_FINE_DIM;
			pc.params[2] = 2.0f;
			pc.params[3] = 1.0f;
			dispatch_optical_flow_pass(render, r->compute.optical_flow.estimate_pipeline,
			                           rv->luma_fine[curr].view, rv->luma_fine[prev].view,
			                           rv->flow_coarse.view, rv->flow_fine.image, rv->flow_fine.view,
			                           RENDER_OPTICAL_FLOW_FINE_DIM, &pc);

			// Spatial edge-aware smooth (256x256)
			pc.params[2] = 0.0f;
			pc.params[3] = 0.0f;
			dispatch_optical_flow_pass(render, r->compute.optical_flow.smooth_pipeline,
			                           rv->flow_fine.view, mock_view, mock_view,
			                           rv->flow_smooth.image, rv->flow_smooth.view,
			                           RENDER_OPTICAL_FLOW_FINE_DIM, &pc);
		}
		r->compute.optical_flow.flow_valid = true;
	}

	float alpha = (float)(now_ns - r->compute.optical_flow.last_new_frame_ns) /
	              (float)r->compute.optical_flow.dt_app_ns;
	if (alpha < 0.0f) {
		alpha = 0.0f;
	} else if (alpha > 0.85f) {
		alpha = 0.85f;
	}
	r->compute.optical_flow.active_flow_scale = r->compute.optical_flow.flow_valid ? (alpha * strength) : 0.0f;
}

void
render_compute_clear(struct render_compute *render,
                     VkImage target_image,
                     VkImageView target_image_view,
                     VkImageLayout target_final_layout,
                     const struct render_viewport_data views[XRT_MAX_VIEWS])
{
	assert(render->r != NULL);

	struct vk_bundle *vk = vk_from_render(render);
	struct render_resources *r = render->r;


	/*
	 * UBO
	 */

	// Calculate transforms.
	struct xrt_matrix_4x4 transforms[XRT_MAX_VIEWS];
	for (uint32_t i = 0; i < render->r->view_count; i++) {
		math_matrix_4x4_identity(&transforms[i]);
	}

	struct render_compute_distortion_ubo_data *data =
	    (struct render_compute_distortion_ubo_data *)r->compute.clear.ubo.mapped;
	for (uint32_t i = 0; i < render->r->view_count; ++i) {
		data->views[i] = views[i];
	}

	/*
	 * Source, target and distortion images.
	 */

	VkImageSubresourceRange subresource_range = {
	    .aspectMask = VK_IMAGE_ASPECT_COLOR_BIT,
	    .baseMipLevel = 0,
	    .levelCount = VK_REMAINING_MIP_LEVELS,
	    .baseArrayLayer = 0,
	    .layerCount = VK_REMAINING_ARRAY_LAYERS,
	};

	vk_cmd_image_barrier_gpu_locked( //
	    vk,                          //
	    r->cmd,                      //
	    target_image,                //
	    0,                           //
	    VK_ACCESS_SHADER_WRITE_BIT,  //
	    VK_IMAGE_LAYOUT_UNDEFINED,   //
	    VK_IMAGE_LAYOUT_GENERAL,     //
	    subresource_range);          //

	VkSampler sampler = r->samplers.mock;
	VkSampler src_samplers[XRT_MAX_VIEWS];
	VkImageView src_image_views[XRT_MAX_VIEWS];
	VkSampler distortion_samplers[3 * XRT_MAX_VIEWS];
	VkImageView flow_image_views[XRT_MAX_VIEWS];
	for (uint32_t i = 0; i < render->r->view_count; ++i) {
		src_samplers[i] = sampler;
		src_image_views[i] = r->mock.color.image_view;
		distortion_samplers[3 * i + 0] = sampler;
		distortion_samplers[3 * i + 1] = sampler;
		distortion_samplers[3 * i + 2] = sampler;
		flow_image_views[i] = r->mock.color.image_view;
	}

	update_compute_shared_descriptor_set( //
	    vk,                               //
	    r->compute.src_binding,           //
	    src_samplers,                     //
	    src_image_views,                  //
	    r->compute.distortion_binding,    //
	    distortion_samplers,              //
	    r->distortion.image_views,        //
	    r->compute.target_binding,        //
	    target_image_view,                //
	    r->compute.ubo_binding,           //
	    r->compute.clear.ubo.buffer,      //
	    VK_WHOLE_SIZE,                    // ubo_size
	    r->compute.optical_flow_binding,  //
	    src_samplers,                     //
	    flow_image_views,                 //
	    render->shared_descriptor_set,    // descriptor_set
	    render->r->view_count);           //

	vk->vkCmdBindPipeline(              //
	    r->cmd,                         //
	    VK_PIPELINE_BIND_POINT_COMPUTE, // pipelineBindPoint
	    r->compute.clear.pipeline);     // pipeline

	vk->vkCmdBindDescriptorSets(               //
	    r->cmd,                                //
	    VK_PIPELINE_BIND_POINT_COMPUTE,        // pipelineBindPoint
	    r->compute.distortion.pipeline_layout, // layout
	    0,                                     // firstSet
	    1,                                     // descriptorSetCount
	    &render->shared_descriptor_set,        // pDescriptorSets
	    0,                                     // dynamicOffsetCount
	    NULL);                                 // pDynamicOffsets


	uint32_t w = 0, h = 0;
	calc_dispatch_dims_views(views, render->r->view_count, &w, &h);
	assert(w != 0 && h != 0);

	vk->vkCmdDispatch(  //
	    r->cmd,         //
	    w,              // groupCountX
	    h,              // groupCountY
	    r->view_count); // groupCountZ

	VkImageMemoryBarrier memoryBarrier = {
	    .sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER,
	    .srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT,
	    .dstAccessMask = VK_ACCESS_MEMORY_READ_BIT,
	    .oldLayout = VK_IMAGE_LAYOUT_GENERAL,
	    .newLayout = target_final_layout,
	    .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
	    .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
	    .image = target_image,
	    .subresourceRange = subresource_range,
	};

	vk->vkCmdPipelineBarrier(                 //
	    r->cmd,                               //
	    VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, //
	    VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,    //
	    0,                                    //
	    0,                                    //
	    NULL,                                 //
	    0,                                    //
	    NULL,                                 //
	    1,                                    //
	    &memoryBarrier);                      //
}
