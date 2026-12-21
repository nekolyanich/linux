// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Copyright 2021 Alyssa Rosenzweig
 * Copyright The Asahi Linux Contributors
 */

#include <clocksource/arm_arch_timer.h>
#include <linux/align.h>
#include <linux/bitmap.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/iommu.h>
#include <linux/kref.h>
#include <linux/module.h>
#include <linux/of_device.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>

#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

#include "dcp.h"
#include "dcp-internal.h"
#include "dcp-edr.h"
#include "iomfb.h"
#include "iomfb_internal.h"
#include "parser.h"
#include "trace.h"
#include "version_utils.h"

/* Register defines used in bandwidth setup structure */
#define REG_DOORBELL_BIT(idx) (2 + (idx))

static_assert(offsetof(struct DCP_FW_NAME(dcp_swap), timestamp[6]) == 0x30);
static_assert(offsetof(struct DCP_FW_NAME(dcp_swap), flags1) == 0x40);

struct dcp_wait_cookie {
	struct kref refcount;
	struct completion done;
};

static void release_wait_cookie(struct kref *ref)
{
	struct dcp_wait_cookie *cookie;
	cookie = container_of(ref, struct dcp_wait_cookie, refcount);

        kfree(cookie);
}

DCP_THUNK_OUT(iomfb_a131_pmu_service_matched, iomfbep_a131_pmu_service_matched, u32);
DCP_THUNK_OUT(iomfb_a132_backlight_service_matched, iomfbep_a132_backlight_service_matched, u32);
DCP_THUNK_OUT(iomfb_a358_vi_set_temperature_hint, iomfbep_a358_vi_set_temperature_hint, u32);

IOMFB_THUNK_INOUT(set_matrix);
IOMFB_THUNK_INOUT(get_color_remap_mode);
IOMFB_THUNK_INOUT(last_client_close);
IOMFB_THUNK_INOUT(abort_swaps_dcp);

DCP_THUNK_INOUT(dcp_swap_submit, dcpep_swap_submit,
		struct DCP_FW_NAME(dcp_swap_submit_req),
		struct DCP_FW_NAME(dcp_swap_submit_resp));

DCP_THUNK_INOUT(dcp_swap_start, dcpep_swap_start, struct DCP_FW_NAME(dcp_swap_start_req),
		struct DCP_FW_NAME(dcp_swap_start_resp));

DCP_THUNK_INOUT(dcp_set_power_state, dcpep_set_power_state,
		struct dcp_set_power_state_req,
		struct dcp_set_power_state_resp);

DCP_THUNK_INOUT(dcp_set_digital_out_mode, dcpep_set_digital_out_mode,
		struct dcp_set_digital_out_mode_req, u32);

DCP_THUNK_INOUT(dcp_set_display_device, dcpep_set_display_device, u32, u32);

DCP_THUNK_OUT(dcp_set_display_refresh_properties,
	      dcpep_set_display_refresh_properties, u32);

#if DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0)
DCP_THUNK_INOUT(dcp_late_init_signal, dcpep_late_init_signal, u32, u32);
#else
DCP_THUNK_OUT(dcp_late_init_signal, dcpep_late_init_signal, u32);
#endif
DCP_THUNK_IN(dcp_flush_supports_power, dcpep_flush_supports_power, u32);
DCP_THUNK_OUT(dcp_create_default_fb, dcpep_create_default_fb, u32);
DCP_THUNK_OUT(dcp_start_signal, dcpep_start_signal, u32);
DCP_THUNK_VOID(dcp_setup_video_limits, dcpep_setup_video_limits);
DCP_THUNK_VOID(dcp_set_create_dfb, dcpep_set_create_dfb);
DCP_THUNK_VOID(dcp_first_client_open, dcpep_first_client_open);

DCP_THUNK_INOUT(dcp_set_parameter_dcp, dcpep_set_parameter_dcp,
		struct dcp_set_parameter_dcp, u32);

DCP_THUNK_INOUT(dcp_enable_disable_video_power_savings,
		dcpep_enable_disable_video_power_savings, u32, int);

DCP_THUNK_OUT(dcp_is_main_display, dcpep_is_main_display, u32);

/* DCP callback handlers */
static void dcpep_cb_nop(struct apple_dcp *dcp)
{
	/* No operation */
}

static u8 dcpep_cb_true(struct apple_dcp *dcp)
{
	return true;
}

static u8 dcpep_cb_false(struct apple_dcp *dcp)
{
	return false;
}

static u32 dcpep_cb_zero(struct apple_dcp *dcp)
{
	return 0;
}

static void dcpep_cb_swap_complete(struct apple_dcp *dcp,
				   struct DCP_FW_NAME(dc_swap_complete_resp) *resp)
{
	ktime_t now = ktime_get();
	unsigned long flags;

	trace_iomfb_swap_complete(dcp, resp->swap_id);
	dcp->last_swap_id = resp->swap_id;

	spin_lock_irqsave(&dcp->rate_lock, flags);
	dcp->rate_ring[dcp->rate_head] = now;
	dcp->rate_head = (dcp->rate_head + 1) % DCP_RATE_RING;
	if (dcp->rate_count < DCP_RATE_RING)
		dcp->rate_count++;
	spin_unlock_irqrestore(&dcp->rate_lock, flags);

	dcp_drm_crtc_page_flip(dcp, now);
	if (dcp->crc_enabled) {
		u32 crc32 = 0;
		drm_crtc_add_crc_entry(&dcp->crtc->base, true, resp->swap_id, &crc32);
	}
}

/* special */
static void complete_vi_set_temperature_hint(struct apple_dcp *dcp, void *out, void *cookie)
{
	// ack D100 cb_match_pmu_service
	dcp_ack(dcp, DCP_CONTEXT_CB);
}

static bool iomfbep_cb_match_pmu_service(struct apple_dcp *dcp, int tag, void *out, void *in)
{
	trace_iomfb_callback(dcp, tag, __func__);
	iomfb_a358_vi_set_temperature_hint(dcp, false,
					   complete_vi_set_temperature_hint,
					   NULL);

	// return false for deferred ACK
	return false;
}

static void complete_pmu_service_matched(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct dcp_channel *ch = &dcp->ch_cb;
	u8 *succ = ch->output[ch->depth - 1];

	*succ = true;

	// ack D206 cb_match_pmu_service_2
	dcp_ack(dcp, DCP_CONTEXT_CB);
}

static bool iomfbep_cb_match_pmu_service_2(struct apple_dcp *dcp, int tag, void *out, void *in)
{
	trace_iomfb_callback(dcp, tag, __func__);

	iomfb_a131_pmu_service_matched(dcp, false, complete_pmu_service_matched,
				       out);

	// return false for deferred ACK
	return false;
}

static void complete_backlight_service_matched(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct dcp_channel *ch = &dcp->ch_cb;
	u8 *succ = ch->output[ch->depth - 1];

	*succ = true;

	// ack D206 cb_match_backlight_service
	dcp_ack(dcp, DCP_CONTEXT_CB);
}

static bool iomfbep_cb_match_backlight_service(struct apple_dcp *dcp, int tag, void *out, void *in)
{
	trace_iomfb_callback(dcp, tag, __func__);

	if (!dcp_has_panel(dcp)) {
		u8 *succ = out;
		*succ = true;
		return true;
	}

	iomfb_a132_backlight_service_matched(dcp, false, complete_backlight_service_matched, out);

	// return false for deferred ACK
	return false;
}

static void iomfb_cb_pr_publish(struct apple_dcp *dcp, struct iomfb_property *prop)
{
	switch (prop->id) {
#if DCP_FW_VER < DCP_FW_VERSION(14, 7, 0)
	case IOMFB_PROPERTY_NITS_V13_3:
#else
	case IOMFB_PROPERTY_NITS_V14_7:
#endif
	{
		if (dcp_has_panel(dcp)) {
			dcp->brightness.nits = prop->value / dcp->brightness.scale;
			/* notify backlight device of the initial brightness */
			if (!dcp->brightness.bl_dev && dcp->brightness.maximum > 0)
				schedule_work(&dcp->bl_register_wq);
			trace_iomfb_brightness(dcp, prop->value);
		}
		break;
	}
	default:
		dev_dbg(dcp->dev, "pr_publish: id: %d = %u\n", prop->id, prop->value);
	}
}

static struct dcp_get_uint_prop_resp
dcpep_cb_get_uint_prop(struct apple_dcp *dcp, struct dcp_get_uint_prop_req *req)
{
	struct dcp_get_uint_prop_resp resp = (struct dcp_get_uint_prop_resp){
	    .value = 0
	};

	if (dcp->panel.has_mini_led &&
	    memcmp(req->obj, "SUMP", sizeof(req->obj)) == 0) { /* "PMUS */
	    if (strncmp(req->key, "Temperature", sizeof(req->key)) == 0) {
		/*
		 * TODO: value from j314c, find out if it is temperature in
		 *       centigrade C and which temperature sensor reports it
		 */
		resp.value = 3029;
		resp.ret = true;
	    }
	}

	return resp;
}

static u8 iomfbep_cb_sr_set_property_int(struct apple_dcp *dcp,
					 struct iomfb_sr_set_property_int_req *req)
{
	if (memcmp(req->obj, "FMOI", sizeof(req->obj)) == 0) { /* "IOMF */
		if (strncmp(req->key, "Brightness_Scale", sizeof(req->key)) == 0) {
			if (!req->value_null)
				dcp->brightness.scale = req->value;
		}
	}

	return 1;
}

static void iomfbep_cb_set_fx_prop(struct apple_dcp *dcp, struct iomfb_set_fx_prop_req *req)
{
    // TODO: trace this, see if there properties which needs to used later
}

/*
 * Callback to map a buffer allocated with allocate_buf for PIODMA usage.
 * PIODMA is separate from the main DCP and uses own IOVA space on a dedicated
 * stream of the display DART, rather than the expected DCP DART.
 */
static struct dcp_map_buf_resp dcpep_cb_map_piodma(struct apple_dcp *dcp,
						   struct dcp_map_buf_req *req)
{
	struct dcp_mem_descriptor *memdesc;
	struct sg_table *map;
	ssize_t ret;

	if (req->buffer >= ARRAY_SIZE(dcp->memdesc))
		goto reject;

	memdesc = &dcp->memdesc[req->buffer];
	map = &memdesc->map;

	if (!map->sgl)
		goto reject;

	/* use the piodma iommu domain to map against the right IOMMU */
	ret = iommu_map_sgtable(dcp->iommu_dom, memdesc->dva, map,
				IOMMU_READ | IOMMU_WRITE);

	/* HACK: expect size to be 16K aligned since the iommu API only maps
	 *       full pages
	 */
	if (ret < 0 || ret != ALIGN(memdesc->size, SZ_16K)) {
		dev_err(dcp->dev, "iommu_map_sgtable() returned %zd instead of expected buffer size of %zu\n", ret, memdesc->size);
		goto reject;
	}

	return (struct dcp_map_buf_resp){ .dva = memdesc->dva };

reject:
	dev_err(dcp->dev, "denying map of invalid buffer %llx for piodma\n",
		req->buffer);
	return (struct dcp_map_buf_resp){ .ret = EINVAL };
}

static void dcpep_cb_unmap_piodma(struct apple_dcp *dcp,
				  struct dcp_unmap_buf_resp *resp)
{
	struct dcp_mem_descriptor *memdesc;

	if (resp->buffer >= ARRAY_SIZE(dcp->memdesc)) {
		dev_warn(dcp->dev, "unmap request for out of range buffer %llu\n",
			 resp->buffer);
		return;
	}

	memdesc = &dcp->memdesc[resp->buffer];

	if (!memdesc->buf) {
		dev_warn(dcp->dev,
			 "unmap for non-mapped buffer %llu iova:0x%08llx\n",
			 resp->buffer, resp->dva);
		return;
	}

	if (memdesc->dva != resp->dva) {
		dev_warn(dcp->dev, "unmap buffer %llu address mismatch "
			 "memdesc.dva:%llx dva:%llx\n", resp->buffer,
			 memdesc->dva, resp->dva);
		return;
	}

	/* use the piodma iommu domain to unmap from the right IOMMU */
	/* HACK: expect size to be 16K aligned since the iommu API only maps
	 *       full pages
	 */
	iommu_unmap(dcp->iommu_dom, memdesc->dva, ALIGN(memdesc->size, SZ_16K));
}

/*
 * Allocate an IOVA contiguous buffer mapped to the DCP. The buffer need not be
 * physically contiguous, however we should save the sgtable in case the
 * buffer needs to be later mapped for PIODMA.
 */
static struct dcp_allocate_buffer_resp
dcpep_cb_allocate_buffer(struct apple_dcp *dcp,
			 struct dcp_allocate_buffer_req *req)
{
	struct dcp_allocate_buffer_resp resp = { 0 };
	struct dcp_mem_descriptor *memdesc;
	size_t size;
	u32 id;

	resp.dva_size = ALIGN(req->size, 4096);
	resp.mem_desc_id =
		find_first_zero_bit(dcp->memdesc_map, DCP_MAX_MAPPINGS);

	if (resp.mem_desc_id >= DCP_MAX_MAPPINGS) {
		dev_warn(dcp->dev, "DCP overflowed mapping table, ignoring\n");
		resp.dva_size = 0;
		resp.mem_desc_id = 0;
		return resp;
	}
	id = resp.mem_desc_id;
	set_bit(id, dcp->memdesc_map);

	memdesc = &dcp->memdesc[id];

	memdesc->size = resp.dva_size;
	/* HACK: align size to 16K since the iommu API only maps full pages */
	size = ALIGN(resp.dva_size, SZ_16K);
	memdesc->buf = dma_alloc_coherent(dcp->dev, size,
					  &memdesc->dva, GFP_KERNEL);

	dma_get_sgtable(dcp->dev, &memdesc->map, memdesc->buf, memdesc->dva,
			size);
	resp.dva = memdesc->dva;

	return resp;
}

static u8 dcpep_cb_release_mem_desc(struct apple_dcp *dcp, u32 *mem_desc_id)
{
	struct dcp_mem_descriptor *memdesc;
	size_t size;
	u32 id = *mem_desc_id;

	if (id >= DCP_MAX_MAPPINGS) {
		dev_warn(dcp->dev,
			 "unmap request for out of range mem_desc_id %u", id);
		return 0;
	}

	if (!test_and_clear_bit(id, dcp->memdesc_map)) {
		dev_warn(dcp->dev, "unmap request for unused mem_desc_id %u\n",
			 id);
		return 0;
	}

	memdesc = &dcp->memdesc[id];
	size = ALIGN(memdesc->size, SZ_16K);
	if (memdesc->buf) {
		dma_free_coherent(dcp->dev, size, memdesc->buf, memdesc->dva);
		memdesc->buf = NULL;
		memset(&memdesc->map, 0, sizeof(memdesc->map));
	} else if (memdesc->size) {
		/* A register range mapped by map_physical */
		dma_unmap_resource(dcp->dev, memdesc->dva, memdesc->size,
				   DMA_BIDIRECTIONAL, 0);
		memdesc->reg = 0;
	}
	memdesc->dva = 0;

	memdesc->size = 0;

	return 1;
}

/* Validate that the specified region is a display register */
static bool is_disp_register(struct apple_dcp *dcp, u64 start, u64 end)
{
	int i;

	for (i = 0; i < dcp->nr_disp_registers; ++i) {
		struct resource *r = dcp->disp_registers[i];

		if ((start >= r->start) && (end <= r->end))
			return true;
	}

	return false;
}

/*
 * Map contiguous physical memory into the DCP's address space. The firmware
 * uses this to map the display registers we advertise in
 * sr_map_device_memory_with_index, so we bounds check against that to guard
 * safe against malicious coprocessors.
 */
static struct dcp_map_physical_resp
dcpep_cb_map_physical(struct apple_dcp *dcp, struct dcp_map_physical_req *req)
{
	int size = ALIGN(req->size, 4096);
	dma_addr_t dva;
	u32 id;

	if (!is_disp_register(dcp, req->paddr, req->paddr + size - 1)) {
		dev_err(dcp->dev, "refusing to map phys address %llx size %llx\n",
			req->paddr, req->size);
		return (struct dcp_map_physical_resp){};
	}

	id = find_first_zero_bit(dcp->memdesc_map, DCP_MAX_MAPPINGS);
	set_bit(id, dcp->memdesc_map);
	dcp->memdesc[id].size = size;
	dcp->memdesc[id].reg = req->paddr;
	dcp->memdesc[id].dva = dva;

	dva = dma_map_resource(dcp->dev, req->paddr, size, DMA_BIDIRECTIONAL, 0);
	WARN_ON(dva == DMA_MAPPING_ERROR);

	return (struct dcp_map_physical_resp){
		.dva_size = size,
		.mem_desc_id = id,
		.dva = dva,
	};
}

static u64 dcpep_cb_get_frequency(struct apple_dcp *dcp)
{
	return clk_get_rate(dcp->clk);
}

static struct DCP_FW_NAME(dcp_map_reg_resp) dcpep_cb_map_reg(struct apple_dcp *dcp,
						struct DCP_FW_NAME(dcp_map_reg_req) *req)
{
	if (req->index >= dcp->nr_disp_registers) {
		dev_err(dcp->dev, "attempted to read invalid reg index %u\n",
			 req->index);

		return (struct DCP_FW_NAME(dcp_map_reg_resp)){ .ret = 1 };
	} else {
		struct resource *rsrc = dcp->disp_registers[req->index];
		// TODO: This is likely t8122 change and not fw dependent
#if DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0) && DCP_FW_VER < DCP_FW_VERSION(14, 0, 0)
		dma_addr_t dva = dma_map_resource(dcp->dev, rsrc->start, resource_size(rsrc),
						  DMA_BIDIRECTIONAL, 0);
		WARN_ON(dva == DMA_MAPPING_ERROR);
#endif

		return (struct DCP_FW_NAME(dcp_map_reg_resp)){
			.addr = rsrc->start,
			.length = resource_size(rsrc),
#if DCP_FW_VER >= DCP_FW_VERSION(14, 0, 0)
			.dva = rsrc->start,
#elif DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0)
			.dva = dva,
#endif
		};
	}
}

static struct dcp_read_edt_data_resp
dcpep_cb_read_edt_data(struct apple_dcp *dcp, struct dcp_read_edt_data_req *req)
{
	return (struct dcp_read_edt_data_resp){
		.value[0] = req->value[0],
		.ret = 0,
	};
}

static void iomfbep_cb_enable_backlight_message_ap_gated(struct apple_dcp *dcp,
							 u8 *enabled)
{
	/*
	 * update backlight brightness on next swap, on non mini-LED displays
	 * DCP seems to set an invalid iDAC value after coming out of DPMS.
	 * syslog: "[BrightnessLCD.cpp:743][AFK]nitsToDBV: iDAC out of range"
	 */
	dcp->brightness.update = true;
	schedule_work(&dcp->bl_update_wq);
}

/* Chunked data transfer for property dictionaries */
static u8 dcpep_cb_prop_start(struct apple_dcp *dcp, u32 *length)
{
	if (dcp->chunks.data != NULL) {
		dev_warn(dcp->dev, "ignoring spurious transfer start\n");
		return false;
	}

	dcp->chunks.length = *length;
	dcp->chunks.data = devm_kzalloc(dcp->dev, *length, GFP_KERNEL);

	if (!dcp->chunks.data) {
		dev_warn(dcp->dev, "failed to allocate chunks\n");
		return false;
	}

	return true;
}

static u8 dcpep_cb_prop_chunk(struct apple_dcp *dcp,
			      struct dcp_set_dcpav_prop_chunk_req *req)
{
	if (!dcp->chunks.data) {
		dev_warn(dcp->dev, "ignoring spurious chunk\n");
		return false;
	}

	if (req->offset + req->length > dcp->chunks.length) {
		dev_warn(dcp->dev, "ignoring overflowing chunk\n");
		return false;
	}

	memcpy(dcp->chunks.data + req->offset, req->data, req->length);
	return true;
}

static bool dcpep_process_chunks(struct apple_dcp *dcp,
				 struct dcp_set_dcpav_prop_end_req *req)
{
	struct dcp_parse_ctx ctx;
	int ret;

	if (!dcp->chunks.data) {
		dev_warn(dcp->dev, "ignoring spurious end\n");
		return false;
	}

	/* used just as opaque pointer for tracing */
	ctx.dcp = dcp;

	ret = parse(dcp->chunks.data, dcp->chunks.length, &ctx);

	if (ret) {
		dev_warn(dcp->dev, "bad header on dcpav props\n");
		return false;
	}

	if (!strcmp(req->key, "TimingElements")) {
		dcp->modes = enumerate_modes(&ctx, &dcp->nr_modes,
					     dcp->width_mm, dcp->height_mm,
					     dcp->notch_height,
					     dcp->connector_type ==
						     DRM_MODE_CONNECTOR_eDP);

		if (IS_ERR(dcp->modes)) {
			dev_warn(dcp->dev, "failed to parse modes\n");
			dcp->modes = NULL;
			dcp->nr_modes = 0;
			return false;
		}
		if (dcp->nr_modes == 0)
			dev_warn(dcp->dev, "TimingElements without valid modes!\n");
		if (!dcp->main_display) {
			unsigned int i, pq = 0;

			for (i = 0; i < dcp->nr_modes; i++)
				pq += dcp->modes[i].pq.score >= 0;
			dev_info(dcp->dev, "%u of %u timings have a PQ element\n",
				 pq, dcp->nr_modes);
		}
	} else if (!strcmp(req->key, "DisplayAttributes")) {
		ret = parse_display_attributes(&ctx, &dcp->width_mm,
					&dcp->height_mm);

		if (ret) {
			dev_warn(dcp->dev, "failed to parse display attribs\n");
			return false;
		}

		dcp_set_dimensions(dcp);
	}

	return true;
}

static u8 dcpep_cb_prop_end(struct apple_dcp *dcp,
			    struct dcp_set_dcpav_prop_end_req *req)
{
	u8 resp = dcpep_process_chunks(dcp, req);

	/* move chunked data to connector to provide it via debugfs */
	dcp_connector_update_dict(dcp->connector, req->key, &dcp->chunks);
	dcp->chunks.data = NULL;
	dcp->chunks.length = 0;

	return resp;
}

/* Boot sequence */
static void boot_done(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct dcp_channel *ch = &dcp->ch_cb;
	u8 *succ = ch->output[ch->depth - 1];
	dev_dbg(dcp->dev, "boot done\n");

	*succ = true;
	dcp_ack(dcp, DCP_CONTEXT_CB);
}

static void boot_5(struct apple_dcp *dcp, void *out, void *cookie)
{
	dcp_set_display_refresh_properties(dcp, false, boot_done, NULL);
}

static void boot_4(struct apple_dcp *dcp, void *out, void *cookie)
{
#if DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0)
	u32 v_true = 1;
	dcp_late_init_signal(dcp, false, &v_true, boot_5, NULL);
#else
	dcp_late_init_signal(dcp, false, boot_5, NULL);
#endif
}

static void boot_3(struct apple_dcp *dcp, void *out, void *cookie)
{
	u32 v_true = true;

	dcp_flush_supports_power(dcp, false, &v_true, boot_4, NULL);
}

static void boot_2(struct apple_dcp *dcp, void *out, void *cookie)
{
	dcp_setup_video_limits(dcp, false, boot_3, NULL);
}

static void boot_1_5(struct apple_dcp *dcp, void *out, void *cookie)
{
	dcp_create_default_fb(dcp, false, boot_2, NULL);
}

/* Use special function signature to defer the ACK */
static bool dcpep_cb_boot_1(struct apple_dcp *dcp, int tag, void *out, void *in)
{
	trace_iomfb_callback(dcp, tag, __func__);
	dcp_set_create_dfb(dcp, false, boot_1_5, NULL);
	return false;
}

static struct dcp_allocate_bandwidth_resp dcpep_cb_allocate_bandwidth(struct apple_dcp *dcp,
						struct dcp_allocate_bandwidth_req *req)
{
	return (struct dcp_allocate_bandwidth_resp){
		.unk1 = req->unk1,
		.unk2 = req->unk2,
		.ret = 1,
	};
}

static struct dcp_rt_bandwidth dcpep_cb_rt_bandwidth(struct apple_dcp *dcp)
{
	struct dcp_rt_bandwidth rt_bw = (struct dcp_rt_bandwidth){
			.reg_scratch = 0,
			.reg_doorbell = 0,
			.doorbell_bit = 0,
	};

	if (dcp->disp_bw_scratch_index) {
		u32 offset = dcp->disp_bw_scratch_offset;
		u32 index = dcp->disp_bw_scratch_index;
		rt_bw.reg_scratch = dcp->disp_registers[index]->start + offset;
	}

	if (dcp->disp_bw_doorbell_index) {
		u32 index = dcp->disp_bw_doorbell_index;
		rt_bw.reg_doorbell = dcp->disp_registers[index]->start;
		rt_bw.doorbell_bit = REG_DOORBELL_BIT(dcp->index);
		/*
		 * This is most certainly not padding. t8103-dcp crashes without
		 * setting this immediately during modeset on 12.3 and 13.5
		 * firmware.
		 */
		rt_bw.padding[3] = 0x4;
	}

	return rt_bw;
}

static struct dcp_set_frame_sync_props_resp
dcpep_cb_set_frame_sync_props(struct apple_dcp *dcp,
			      struct dcp_set_frame_sync_props_req *req)
{
	return (struct dcp_set_frame_sync_props_resp){};
}

/* Callback to get the current time as milliseconds since the UNIX epoch */
static u64 dcpep_cb_get_time(struct apple_dcp *dcp)
{
	return ktime_to_ms(ktime_get_real());
}

struct dcp_swap_cookie {
	struct kref refcount;
	struct completion done;
	u32 swap_id;
};

static void release_swap_cookie(struct kref *ref)
{
	struct dcp_swap_cookie *cookie;
	cookie = container_of(ref, struct dcp_swap_cookie, refcount);

        kfree(cookie);
}

static void dcp_swap_cleared(struct apple_dcp *dcp, void *data, void *cookie)
{
	struct DCP_FW_NAME(dcp_swap_submit_resp) *resp = data;

	if (cookie) {
		struct dcp_swap_cookie *info = cookie;
		complete(&info->done);
		kref_put(&info->refcount, release_swap_cookie);
	}

	if (resp->ret) {
		dev_err(dcp->dev, "swap_clear failed! status %u\n", resp->ret);
		dcp_drm_crtc_vblank(dcp->crtc);
		return;
	}

	while (!list_empty(&dcp->swapped_out_fbs)) {
		struct dcp_fb_reference *entry;
		entry = list_first_entry(&dcp->swapped_out_fbs,
					 struct dcp_fb_reference, head);
		if (entry->swap_id == dcp->last_swap_id)
			break;
		if (entry->fb)
			drm_framebuffer_put(entry->fb);
		list_del(&entry->head);
		kfree(entry);
	}
}

static void dcp_swap_clear_started(struct apple_dcp *dcp, void *data,
				   void *cookie)
{
	struct DCP_FW_NAME(dcp_swap_start_resp) *resp = data;
	DCP_FW_UNION(dcp->swap).swap.swap_id = resp->swap_id;

	if (cookie) {
		struct dcp_swap_cookie *info = cookie;
		info->swap_id = resp->swap_id;
	}

	dcp_swap_submit(dcp, false, &DCP_FW_UNION(dcp->swap), dcp_swap_cleared, cookie);
}

static void dcp_on_final(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct dcp_wait_cookie *wait = cookie;

	if (wait) {
		complete(&wait->done);
		kref_put(&wait->refcount, release_wait_cookie);
	}
}

static void dcp_on_set_power_state(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct dcp_set_power_state_req req = {
		.unklong = 1,
	};

	dcp_set_power_state(dcp, false, &req, dcp_on_final, cookie);
}

static void dcp_on_set_parameter(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct dcp_set_parameter_dcp param = {
		.param = IOMFBPARAM_ADAPTIVE_SYNC,
		.value = { 0 },
#if DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0)
		.count = 3,
#else
		.count = 1,
#endif
	};

	dcp_set_parameter_dcp(dcp, false, &param, dcp_on_set_power_state, cookie);
}

void DCP_FW_NAME(iomfb_poweron)(struct apple_dcp *dcp)
{
	struct dcp_wait_cookie *cookie;
	int ret;
	u32 handle;
	dev_info(dcp->dev, "dcp_poweron() starting\n");
	dcp_edr_resync(dcp);

	cookie = kzalloc(sizeof(*cookie), GFP_KERNEL);
	if (!cookie)
		return;

	init_completion(&cookie->done);
	kref_init(&cookie->refcount);
	/* increase refcount to ensure the receiver has a reference */
	kref_get(&cookie->refcount);

	if (dcp->main_display) {
		handle = 0;
		dcp_set_display_device(dcp, false, &handle, dcp_on_set_power_state,
				       cookie);
	} else {
		handle = 2;
		dcp_set_display_device(dcp, false, &handle,
				       dcp_on_set_parameter, cookie);
	}
	ret = wait_for_completion_timeout(&cookie->done, msecs_to_jiffies(10000));

	if (ret == 0) {
		dev_warn(dcp->dev, "wait for power timed out, connector will be broken\n");
	} else if (ret > 0) {
		int msecs = jiffies_to_msecs(ret);
		if (msecs > 6000)
			dev_info(dcp->dev, "dcp_set_power_state_req returned, %d ms remaining\n", msecs);
		else
			dev_warn(dcp->dev, "dcp_set_power_state_req returned, %d ms remaining\n", msecs);
	} else {
		drm_connector_set_link_status_property(&dcp->connector->base,
						       DRM_MODE_LINK_STATUS_BAD);
		dev_warn(dcp->dev, "wait for completion error: %d\n", ret);
	}

	kref_put(&cookie->refcount, release_wait_cookie);;

	/* Force a brightness update after poweron, to restore the brightness */
	dcp->brightness.update = true;
}

static void complete_set_powerstate(struct apple_dcp *dcp, void *out,
				    void *cookie)
{
	struct dcp_wait_cookie *wait = cookie;

	if (wait) {
		complete(&wait->done);
		kref_put(&wait->refcount, release_wait_cookie);
	}
}

static void last_client_closed_poff(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct dcp_set_power_state_req power_req = {
		.unklong = 0,
	};
	dcp_set_power_state(dcp, false, &power_req, complete_set_powerstate,
			    cookie);
}

static void aborted_swaps_dcp_poff(struct apple_dcp *dcp, void *out, void *cookie)
{
#if DCP_FW_VER >= DCP_FW_VERSION(14, 7, 0)
	/* iomfb_last_client_close times out on 14.7 */
	last_client_closed_poff(dcp, NULL, cookie);
#else
	struct iomfb_last_client_close_req last_client_req = {};
	iomfb_last_client_close(dcp, false, &last_client_req,
				last_client_closed_poff, cookie);
#endif
}

#if DCP_FW_VER == DCP_FW_VERSION(13, 3, 0)
/*
 * The SDR backlight of a 13.5 swap: calculate_dac() gives bits 55..24 of the
 * binary64 nit value, whose top byte is 0x40 (2..65535 nits); off is 0.
 * These are the bytes the old bl_unk/bl_value/bl_power names wrote.
 */
static void dcp_swap_set_bl(struct DCP_FW_NAME(dcp_swap) *swap, u32 dac, bool on)
{
	swap->bl_flags[0] = 1;
	swap->bl_nits = cpu_to_le64(on ? (0x40ULL << 56) | ((u64)dac << 24) : 0);
}

/*
 * EDR on the 13.5 panel, as macOS 13 runs it (notes/display/panel-edr-macos.md
 * §2; aurora 7e6b33aa, 20f21044): each swap asks for SDR white x H nits and
 * scales the picture by 1 / H, H moving up one step per swap to peak / white
 * (at most the ADT's EDRPotentialHeadroom) and down at once. The backlight
 * limit follows at 1.3 x nits, never under the SDR maximum; edr_headroom
 * carries H while EDR is on and 1.0 once after. Returns to SDR in one swap
 * (aurora 46861edf; not seen in macOS). Nothing is sent on a panel that has
 * never had EDR on, so its SDR swaps keep their bytes.
 */
static void dcp_edr_prepare(struct apple_dcp *dcp,
			    struct DCP_FW_NAME(dcp_swap) *swap, bool carries)
{
	u32 cur = dcp->edr.hm ?: DCP_EDR_UNITY, target = DCP_EDR_UNITY, next;
	u64 white, nits, limit, sdr_max;
	bool resync = dcp->edr.resync;

	if (!dcp->output_edr && !dcp->edr.hm && !(resync && dcp->edr.used)) {
		dcp->edr.resync = false;
		return;
	}
	dcp->edr.resync = false;
	dcp->edr.used = true;

	white = (0x40ULL << 56) | ((u64)dcp->brightness.dac << 24);
	if (dcp->output_edr)
		target = dcp_edr_target(dcp->panel.peak_nits,
					dcp_binary64_millinits(white),
					dcp->panel.edr_headroom);
	if (dcp->output_edr && dcp_edr_h_cap >= 100)
		target = min_t(u64, target,
			       div_u64((u64)dcp_edr_h_cap * DCP_EDR_UNITY, 100));
	if (resync)
		cur = DCP_EDR_UNITY;
	if (cur == target && !carries && !resync &&
	    dcp->edr.headroom_sent == dcp->output_edr)
		return;

	next = resync && dcp->output_edr ? DCP_EDR_UNITY : dcp_edr_next(cur, target);
	nits = next == DCP_EDR_UNITY ? white :
	       dcp_binary64_scale(white, next, DCP_EDR_UNITY);
	sdr_max = dcp_binary64_ratio(max(dcp->brightness.maximum, 2U), 1);
	limit = max(dcp_binary64_scale(nits, 13, 10), sdr_max);

	swap->bl_flags[0] = 1;
	swap->bl_nits = cpu_to_le64(nits);
	swap->bl_flags[1] = 1;
	swap->bl_limit = cpu_to_le64(limit);
	swap->bl_flags[2] = 1;
	swap->edr_scale = cpu_to_le64(dcp_binary64_ratio(DCP_EDR_UNITY, next));
	if (dcp->output_edr || dcp->edr.headroom_sent || resync) {
		swap->bl_flags[4] = 1;
		swap->edr_headroom = cpu_to_le64(dcp->output_edr ?
			dcp_binary64_ratio(next, DCP_EDR_UNITY) :
			dcp_binary64_ratio(1, 1));
		dcp->edr.headroom_sent = dcp->output_edr;
	}
	dcp->edr.hm = !dcp->output_edr && next == DCP_EDR_UNITY ? 0 : next;
	trace_iomfb_edr(dcp, dcp->output_edr, next, target,
			dcp_binary64_millinits(nits), dcp_binary64_millinits(limit));
}
#endif

void DCP_FW_NAME(iomfb_poweroff)(struct apple_dcp *dcp)
{
	int ret, swap_id;
	struct iomfb_abort_swaps_dcp_req abort_req = {
		.client = {
			.flag2 = 1,
		},
	};
	struct dcp_swap_cookie *cookie;
	struct dcp_wait_cookie *poff_cookie;
	struct DCP_FW_NAME(dcp_swap_start_req) swap_req = { 0 };
	struct DCP_FW_NAME(dcp_swap_submit_req) *swap = &DCP_FW_UNION(dcp->swap);

	cookie = kzalloc(sizeof(*cookie), GFP_KERNEL);
	if (!cookie)
		return;
	init_completion(&cookie->done);
	kref_init(&cookie->refcount);
	/* increase refcount to ensure the receiver has a reference */
	kref_get(&cookie->refcount);

	// clear surfaces
	memset(swap, 0, sizeof(*swap));

	swap->swap.swap_enabled =
		swap->swap.swap_completed = IOMFB_SET_BACKGROUND | 0xF;
	swap->swap.bg_color = 0xFF000000;

	/*
	 * Turn off the backlight. This matters because the DCP's idea of
	 * backlight brightness gets desynced after a power change, and it
	 * needs to be told it's going to turn off so it will consider the
	 * subsequent update on poweron an actual change and restore the
	 * brightness.
	 */
	if (dcp_has_panel(dcp)) {
#if DCP_FW_VER == DCP_FW_VERSION(13, 3, 0)
		dcp_swap_set_bl(&swap->swap, 0, false);
		/* Off at SDR scale: the first lit swap ramps EDR from 1 again. */
		if (dcp->edr.hm) {
			swap->swap.bl_flags[2] = 1;
			swap->swap.edr_scale = cpu_to_le64(dcp_binary64_ratio(1, 1));
			swap->swap.bl_flags[4] = 1;
			swap->swap.edr_headroom = cpu_to_le64(dcp_binary64_ratio(1, 1));
			dcp->edr.hm = 0;
			dcp->edr.headroom_sent = false;
		}
		dcp_edr_resync(dcp);
#else
#if DCP_FW_VER < DCP_FW_VERSION(14, 7, 0)
		swap->swap.bl_unk = 1;
#else
		swap->swap.bl_update = 1;
#endif
		swap->swap.bl_value = 0;
		swap->swap.bl_power = 0;
#endif
	}

	/* Null all surfaces */
	for (int l = 0; l < SWAP_SURFACES; l++)
		swap->surf_null[l] = true;
#if DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0)
	for (int l = 0; l < (5 + (DCP_FW_VER >= DCP_FW_VERSION(14, 0, 0))); l++)
		swap->surf2_null[l] = true;
	swap->unkU32Ptr_null = true;
	swap->unkU32out_null = true;
#endif

	dcp_swap_start(dcp, false, &swap_req, dcp_swap_clear_started, cookie);

	/*
	 * On unplug the firmware powers the external pipe down on its own and
	 * can take tens of milliseconds before it answers (and swallows) the
	 * clear swap. That is not a crash: a real one is reported through the
	 * RTKit crash callback. Wait longer and carry on with the power-off
	 * either way, otherwise every later modeset fails with -EINVAL.
	 */
	ret = wait_for_completion_timeout(&cookie->done, msecs_to_jiffies(500));
	swap_id = cookie->swap_id;
	kref_put(&cookie->refcount, release_swap_cookie);
	if (ret <= 0)
		dev_warn(dcp->dev, "%s: clear swap timed out\n", __func__);
	else
		dev_dbg(dcp->dev, "%s: clear swap submitted: %u\n", __func__,
			swap_id);

	poff_cookie = kzalloc(sizeof(*poff_cookie), GFP_KERNEL);
	if (!poff_cookie)
		return;
	init_completion(&poff_cookie->done);
	kref_init(&poff_cookie->refcount);
	/* increase refcount to ensure the receiver has a reference */
	kref_get(&poff_cookie->refcount);

	iomfb_abort_swaps_dcp(dcp, false, &abort_req,
				aborted_swaps_dcp_poff, poff_cookie);
	ret = wait_for_completion_timeout(&poff_cookie->done,
					  msecs_to_jiffies(1000));

	if (ret == 0)
		dev_warn(dcp->dev, "setPowerState(0) timeout %u ms\n", 1000);
	else if (ret > 0)
		dev_dbg(dcp->dev,
			"setPowerState(0) finished with %d ms to spare",
			jiffies_to_msecs(ret));

	kref_put(&poff_cookie->refcount, release_wait_cookie);

	dev_info(dcp->dev, "dcp_poweroff() done\n");
}

static void last_client_closed_sleep(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct dcp_set_power_state_req power_req = {
		.unklong = 0,
	};
	dcp_set_power_state(dcp, false, &power_req, complete_set_powerstate, cookie);
}

static void aborted_swaps_dcp_sleep(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct iomfb_last_client_close_req req = { 0 };
	iomfb_last_client_close(dcp, false, &req, last_client_closed_sleep, cookie);
}

void DCP_FW_NAME(iomfb_sleep)(struct apple_dcp *dcp)
{
	int ret;
	struct iomfb_abort_swaps_dcp_req req = {
		.client = {
			.flag2 = 1,
		},
	};

	struct dcp_wait_cookie *cookie;

	dcp_edr_resync(dcp);
	cookie = kzalloc(sizeof(*cookie), GFP_KERNEL);
	if (!cookie)
		return;
	init_completion(&cookie->done);
	kref_init(&cookie->refcount);
	/* increase refcount to ensure the receiver has a reference */
	kref_get(&cookie->refcount);

	iomfb_abort_swaps_dcp(dcp, false, &req, aborted_swaps_dcp_sleep,
				cookie);
	ret = wait_for_completion_timeout(&cookie->done,
					  msecs_to_jiffies(1000));

	if (ret == 0)
		dev_warn(dcp->dev, "setDCPPower(0) timeout %u ms\n", 1000);

	kref_put(&cookie->refcount, release_wait_cookie);
	dev_info(dcp->dev, "dcp_sleep() done\n");
}

static void dcpep_cb_hotplug(struct apple_dcp *dcp, u64 *connected)
{
	struct apple_connector *connector = dcp->connector;

	/* DCP issues hotplug_gated callbacks after SetPowerState() calls on
	 * devices with display (macbooks, imacs). This must not result in
	 * connector state changes on DRM side. Some applications won't enable
	 * a CRTC with a connector in disconnected state. Weston after DPMS off
	 * is one example. dcp_is_main_display() returns true on devices with
	 * integrated display. Ignore the hotplug_gated() callbacks there.
	 */
	if (dcp->main_display)
		return;

	if (dcp->during_modeset) {
		dev_info(dcp->dev,
			 "cb_hotplug() ignored during modeset connected:%llu\n",
			 *connected);
		return;
	}

	dev_info(dcp->dev, "cb_hotplug() connected:%llu, valid_mode:%d\n",
		 *connected, dcp->valid_mode);

	/* Hotplug invalidates mode. DRM doesn't always handle this. */
	if (!(*connected)) {
		dcp->valid_mode = false;
		/* after unplug swap will not complete until the next
		 * set_digital_out_mode */
		schedule_work(&dcp->vblank_wq);
	}

	if (connector && connector->connected != !!(*connected)) {
		connector->connected = !!(*connected);
		dcp->valid_mode = false;
		schedule_work(&connector->hotplug_wq);
	}
}

static void
dcpep_cb_swap_complete_intent_gated(struct apple_dcp *dcp,
				    struct dcp_swap_complete_intent_gated *info)
{
	trace_iomfb_swap_complete_intent_gated(dcp, info->swap_id,
		info->width, info->height);
}

static void
dcpep_cb_abort_swap_ap_gated(struct apple_dcp *dcp, u32 *swap_id)
{
	trace_iomfb_abort_swap_ap_gated(dcp, *swap_id);
}

static struct dcpep_get_tiling_state_resp
dcpep_cb_get_tiling_state(struct apple_dcp *dcp,
			  struct dcpep_get_tiling_state_req *req)
{
	return (struct dcpep_get_tiling_state_resp){
		.value = 0,
		.ret = 1,
	};
}

static u8 dcpep_cb_create_backlight_service(struct apple_dcp *dcp)
{
	return dcp_has_panel(dcp);
}

TRAMPOLINE_VOID(trampoline_nop, dcpep_cb_nop);
TRAMPOLINE_OUT(trampoline_true, dcpep_cb_true, u8);
TRAMPOLINE_OUT(trampoline_false, dcpep_cb_false, u8);
TRAMPOLINE_OUT(trampoline_zero, dcpep_cb_zero, u32);
TRAMPOLINE_IN(trampoline_swap_complete, dcpep_cb_swap_complete,
	      struct DCP_FW_NAME(dc_swap_complete_resp));
TRAMPOLINE_INOUT(trampoline_get_uint_prop, dcpep_cb_get_uint_prop,
		 struct dcp_get_uint_prop_req, struct dcp_get_uint_prop_resp);
TRAMPOLINE_IN(trampoline_set_fx_prop, iomfbep_cb_set_fx_prop,
	      struct iomfb_set_fx_prop_req)
TRAMPOLINE_INOUT(trampoline_map_piodma, dcpep_cb_map_piodma,
		 struct dcp_map_buf_req, struct dcp_map_buf_resp);
TRAMPOLINE_IN(trampoline_unmap_piodma, dcpep_cb_unmap_piodma,
	      struct dcp_unmap_buf_resp);
TRAMPOLINE_INOUT(trampoline_sr_set_property_int, iomfbep_cb_sr_set_property_int,
		 struct iomfb_sr_set_property_int_req, u8);
TRAMPOLINE_INOUT(trampoline_allocate_buffer, dcpep_cb_allocate_buffer,
		 struct dcp_allocate_buffer_req,
		 struct dcp_allocate_buffer_resp);
TRAMPOLINE_INOUT(trampoline_map_physical, dcpep_cb_map_physical,
		 struct dcp_map_physical_req, struct dcp_map_physical_resp);
TRAMPOLINE_INOUT(trampoline_release_mem_desc, dcpep_cb_release_mem_desc, u32,
		 u8);
TRAMPOLINE_INOUT(trampoline_map_reg, dcpep_cb_map_reg,
		 struct DCP_FW_NAME(dcp_map_reg_req),
		 struct DCP_FW_NAME(dcp_map_reg_resp));
TRAMPOLINE_INOUT(trampoline_read_edt_data, dcpep_cb_read_edt_data,
		 struct dcp_read_edt_data_req, struct dcp_read_edt_data_resp);
TRAMPOLINE_INOUT(trampoline_prop_start, dcpep_cb_prop_start, u32, u8);
TRAMPOLINE_INOUT(trampoline_prop_chunk, dcpep_cb_prop_chunk,
		 struct dcp_set_dcpav_prop_chunk_req, u8);
TRAMPOLINE_INOUT(trampoline_prop_end, dcpep_cb_prop_end,
		 struct dcp_set_dcpav_prop_end_req, u8);
TRAMPOLINE_INOUT(trampoline_allocate_bandwidth, dcpep_cb_allocate_bandwidth,
	       struct dcp_allocate_bandwidth_req, struct dcp_allocate_bandwidth_resp);
TRAMPOLINE_OUT(trampoline_rt_bandwidth, dcpep_cb_rt_bandwidth,
	       struct dcp_rt_bandwidth);
TRAMPOLINE_INOUT(trampoline_set_frame_sync_props, dcpep_cb_set_frame_sync_props,
	       struct dcp_set_frame_sync_props_req,
	       struct dcp_set_frame_sync_props_resp);
TRAMPOLINE_OUT(trampoline_get_frequency, dcpep_cb_get_frequency, u64);
TRAMPOLINE_OUT(trampoline_get_time, dcpep_cb_get_time, u64);
TRAMPOLINE_IN(trampoline_hotplug, dcpep_cb_hotplug, u64);
TRAMPOLINE_IN(trampoline_swap_complete_intent_gated,
	      dcpep_cb_swap_complete_intent_gated,
	      struct dcp_swap_complete_intent_gated);
TRAMPOLINE_IN(trampoline_abort_swap_ap_gated, dcpep_cb_abort_swap_ap_gated, u32);
TRAMPOLINE_IN(trampoline_enable_backlight_message_ap_gated,
	      iomfbep_cb_enable_backlight_message_ap_gated, u8);
TRAMPOLINE_IN(trampoline_pr_publish, iomfb_cb_pr_publish,
	      struct iomfb_property);
TRAMPOLINE_INOUT(trampoline_get_tiling_state, dcpep_cb_get_tiling_state,
		 struct dcpep_get_tiling_state_req, struct dcpep_get_tiling_state_resp);
TRAMPOLINE_OUT(trampoline_create_backlight_service, dcpep_cb_create_backlight_service, u8);

/*
 * Callback for swap requests. If a swap failed, we'll never get a swap
 * complete event so we need to fake a vblank event early to avoid a hang.
 */

static void dcp_swapped(struct apple_dcp *dcp, void *data, void *cookie)
{
	struct DCP_FW_NAME(dcp_swap_submit_resp) *resp = data;

	if (resp->ret) {
		dev_err(dcp->dev, "swap failed! status %u\n", resp->ret);
		dcp_drm_crtc_vblank(dcp->crtc);
		return;
	}
	dcp->swap_start = ktime_get();
	dcp->swap_submit_timestamp = arch_timer_read_counter();

	while (!list_empty(&dcp->swapped_out_fbs)) {
		struct dcp_fb_reference *entry;
		entry = list_first_entry(&dcp->swapped_out_fbs,
					 struct dcp_fb_reference, head);
		if (entry->swap_id == dcp->last_swap_id)
			break;
		if (entry->fb)
			drm_framebuffer_put(entry->fb);
		list_del(&entry->head);
		kfree(entry);
	}
}

#if DCP_FW_VER == DCP_FW_VERSION(13, 3, 0)
/*
 * The input stage (0) colour blocks of a surface slot, the words macOS 13
 * writes on the panel (notes/display/panel-edr-macos.md §3): curve block 0x33
 * (params swap, stage, channel mask R|G|B, slot) and matrix block 0x32
 * (swap, stage, slot). PQ BT.2020 for EDR; for SDR, macOS's desktop pair
 * (sRGB EOTF, Display P3 -> XYZ(D50)), sRGB -> XYZ(D50) on its cursor slot 3.
 */
#define DCP_BLOCK_MATRIX	0x32
#define DCP_BLOCK_CURVE		0x33
#define DCP_BLOCK_LEN		0x40
#define DCP_BLOCK_SDR_SRGB_SLOT	3

static const u32 dcp_curve_pq[] = { 1, 0, 7 };

/* An IEEE binary32 times permille / 1000, for the dcp_edr_pq_gain test. */
static u32 dcp_f32_scale(u32 f, u32 permille)
{
	u32 sign = f & 0x80000000, exp = (f >> 23) & 0xff;
	u64 man;

	if (!exp || exp == 0xff)
		return f;
	man = div_u64((u64)((f & 0x7fffff) | 0x800000) * permille << 20, 1000);
	while (man < (0x800000ULL << 20)) {
		man <<= 1;
		if (--exp == 0)
			return sign;
	}
	return sign | exp << 23 | (u32)((man >> 20) & 0x7fffff);
}
static const u32 dcp_curve_srgb[] = {
	1, 0, 4, 0x4019999a, 0x3f72a76e, 0x3d558919, 0x3d9e8391, 0x3d25aee6,
};
static const u32 dcp_matrix_bt2020[] = {
	1, 0, 0, 0,
	0x3f2c6991, 0x3e29a48f, 0x3e000c6c,
	0x3e8ede8f, 0x3f2ce3ad, 0x3d3ad0bb,
	0xbafe00c6, 0x3cf5a0c0, 0x3f4bfe9f,
};
static const u32 dcp_matrix_p3[] = {
	1, 0, 0, 0,
	0x3f03dee6, 0x3e957de3, 0x3e20dfe1,
	0x3e76fb09, 0x3f31364f, 0x3d885778,
	0xba89ffc5, 0x3d2b8fb6, 0x3f48b8aa,
};
static const u32 dcp_matrix_srgb[] = {
	1, 0, 0, 0,
	0x3edf3f4f, 0x3ec52ddb, 0x3e127cec,
	0x3e63d5c8, 0x3f37866f, 0x3d7841f0,
	0x3c63f2a9, 0x3dc6c45e, 0x3f36c44e,
};

static void dcp_edr_block_next(struct apple_dcp *dcp);

/* A slot is switched only when both its curve and matrix replies are 0. */
#define DCP_EDR_BLOCK_TRIES 3

static void dcp_edr_block_done(struct apple_dcp *dcp, void *out, void *cookie)
{
	u32 pos = (uintptr_t)cookie, slot = pos / 2, ret = *(u32 *)out;

	trace_iomfb_edr_block(dcp, pos & 1 ? DCP_BLOCK_MATRIX : DCP_BLOCK_CURVE,
			      slot, dcp->edr.todo_pq, ret);
	if (!(pos & 1)) {
		dcp->edr.curve_ret = ret;
		dcp_edr_block_next(dcp);
		return;
	}
	if (!ret && !dcp->edr.curve_ret) {
		if (dcp->edr.todo_pq)
			dcp->edr.pq_slots |= BIT(slot);
		else
			dcp->edr.pq_slots &= ~BIT(slot);
		dcp->edr.unknown_slots &= ~BIT(slot);
		dcp->edr.tries[slot] = 0;
	} else {
		/* half-switched or not at all: restate it on the next swap */
		dcp->edr.pq_slots &= ~BIT(slot);
		dcp->edr.unknown_slots |= BIT(slot);
		if (!dcp->edr.tries[slot])
			dev_warn(dcp->dev, "set_block_dcp %s slot %u: curve %u matrix %u\n",
				 dcp->edr.todo_pq ? "pq" : "sdr", slot,
				 dcp->edr.curve_ret, ret);
		if (++dcp->edr.tries[slot] >= DCP_EDR_BLOCK_TRIES) {
			dcp->edr.failed_slots |= BIT(slot);
			dev_warn(dcp->dev, "set_block_dcp %s slot %u: giving up after %u tries\n",
				 dcp->edr.todo_pq ? "pq" : "sdr", slot,
				 DCP_EDR_BLOCK_TRIES);
		}
	}
	dcp_edr_block_next(dcp);
}

/*
 * One block of the slots due before this swap, staged for it as macOS
 * stages them between swap_start and swap_submit; then the submit, whatever
 * the firmware answered.
 */
static void dcp_edr_block_next(struct apple_dcp *dcp)
{
	struct dcp_set_block_dcp_req *req = dcp->edr.block_req;
	struct DCP_FW_NAME(dcp_swap_submit_req) *swap = &DCP_FW_UNION(dcp->swap);
	u32 pos, slot;
	const u32 *words;
	size_t len;

	for (pos = dcp->edr.todo_pos; pos < 2 * SWAP_SURFACES; pos++)
		if (dcp->edr.todo_slots & BIT(pos / 2))
			break;
	if (pos >= 2 * SWAP_SURFACES || !req) {
		dcp->edr.todo_slots = 0;
		dcp_swap_submit(dcp, false, swap, dcp_swapped, NULL);
		return;
	}
	dcp->edr.todo_pos = pos + 1;
	slot = pos / 2;

	memset(req, 0, sizeof(*req));
	req->params[0] = swap->swap.swap_id;
	req->params[1] = 0;
	if (!(pos & 1)) {
		req->block = DCP_BLOCK_CURVE;
		req->params[2] = 7;
		req->params[3] = slot;
		req->param_count = 4;
		words = dcp->edr.todo_pq ? dcp_curve_pq : dcp_curve_srgb;
		len = dcp->edr.todo_pq ? sizeof(dcp_curve_pq) : sizeof(dcp_curve_srgb);
	} else {
		req->block = DCP_BLOCK_MATRIX;
		req->params[2] = slot;
		req->param_count = 3;
		words = dcp->edr.todo_pq ? dcp_matrix_bt2020 :
			slot == DCP_BLOCK_SDR_SRGB_SLOT ? dcp_matrix_srgb : dcp_matrix_p3;
		len = sizeof(dcp_matrix_p3);
	}
	memcpy(req->data, words, len);
	if (dcp->edr.todo_pq && req->block == DCP_BLOCK_MATRIX &&
	    dcp_edr_pq_gain && dcp_edr_pq_gain < 1000) {
		u32 *m = (u32 *)req->data;
		int i;

		for (i = 4; i < 13; i++)
			m[i] = dcp_f32_scale(m[i], dcp_edr_pq_gain);
		dev_info(dcp->dev, "EDR PQ matrix slot %u gain %u/1000: m00 %08x\n",
			 slot, dcp_edr_pq_gain, m[4]);
	}
	req->length = DCP_BLOCK_LEN;

	dcp_push(dcp, false, &dcp_methods[dcpep_set_block_dcp], sizeof(*req),
		 sizeof(u32), req, dcp_edr_block_done, (void *)(uintptr_t)pos);
}

/*
 * The slots whose input stage this swap has to switch: those with an RGB
 * surface into PQ while EDR is on, those in PQ back to SDR once it is off,
 * and those of a firmware that may have lost them either way.
 */
static void dcp_edr_blocks_plan(struct apple_dcp *dcp, u8 rgb_slots)
{
	u8 slots;

	if (dcp->edr.tries_pq != dcp->output_edr) {
		dcp->edr.tries_pq = dcp->output_edr;
		dcp->edr.failed_slots = 0;
		memset(dcp->edr.tries, 0, sizeof(dcp->edr.tries));
	}
	if (dcp->output_edr)
		slots = (rgb_slots | dcp->edr.unknown_slots) & ~dcp->edr.pq_slots;
	else
		slots = dcp->edr.pq_slots | dcp->edr.unknown_slots;
	slots &= ~dcp->edr.failed_slots;
	if (!slots || !dcp_methods[dcpep_set_block_dcp].tag[0])
		return;
	if (!dcp->edr.block_req)
		dcp->edr.block_req = devm_kzalloc(dcp->dev, sizeof(*dcp->edr.block_req),
						  GFP_KERNEL);
	if (!dcp->edr.block_req)
		return;
	dcp->edr.todo_slots = slots;
	dcp->edr.todo_pq = dcp->output_edr;
}
#endif

static void dcp_swap_started(struct apple_dcp *dcp, void *data, void *cookie)
{
	struct DCP_FW_NAME(dcp_swap_start_resp) *resp = data;

	DCP_FW_UNION(dcp->swap).swap.swap_id = resp->swap_id;

	trace_iomfb_swap_submit(dcp, resp->swap_id);
#if DCP_FW_VER == DCP_FW_VERSION(13, 3, 0)
	if (dcp->edr.todo_slots) {
		dcp->edr.todo_pos = 0;
		dcp_edr_block_next(dcp);
		return;
	}
#endif
	dcp_swap_submit(dcp, false, &DCP_FW_UNION(dcp->swap), dcp_swapped, NULL);
}

/* Helpers to modeset and swap, used to flush */
static void do_swap(struct apple_dcp *dcp, void *data, void *cookie)
{
	struct DCP_FW_NAME(dcp_swap_start_req) start_req = { 0 };

	if (dcp->connector && dcp->connector->connected)
		dcp_swap_start(dcp, false, &start_req, dcp_swap_started, NULL);
	else
		dcp_drm_crtc_vblank(dcp->crtc);
}

static void complete_set_digital_out_mode(struct apple_dcp *dcp, void *data,
					  void *cookie)
{
	struct dcp_wait_cookie *wait = cookie;

	if (wait) {
		complete(&wait->done);
		kref_put(&wait->refcount, release_wait_cookie);
	}
}

/*
 * After each mode set of an external display macOS 13.5 sends IOMFB
 * parameters 3 = 1.0, then 6 = 2.0 for a PQ colour element or 1.0 for an
 * SDR one (16.16; trace edr-d2, aurora 2bec7094). Sent here only into and
 * out of PQ: SDR has always run without them.
 */
static void dcp_after_hdr_param3(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct dcp_set_parameter_dcp param = {
		.param = IOMFBPARAM_EXT_HDR,
		.value = { dcp->output_pq ? 0x20000 : 0x10000 },
		.count = 1,
	};

	dcp_set_parameter_dcp(dcp, false, &param, complete_set_digital_out_mode,
			      cookie);
}

static void dcp_after_mode_set(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct dcp_set_parameter_dcp param = {
		.param = IOMFBPARAM_EXT_3,
		.value = { 0x10000 },
		.count = 1,
	};

	if (!dcp->hdr_params) {
		complete_set_digital_out_mode(dcp, out, cookie);
		return;
	}
	dcp_set_parameter_dcp(dcp, false, &param, dcp_after_hdr_param3, cookie);
}

/* DCP applies Adaptive Sync changes when the display mode is reselected. */
static void dcp_on_set_adaptive_sync(struct apple_dcp *dcp, void *out,
				     void *cookie)
{
	dcp_set_digital_out_mode(dcp, false, &dcp->mode,
				 dcp_after_mode_set, cookie);
}

static void dcp_set_adaptive_sync(struct apple_dcp *dcp, u32 min_vrr,
				  void *cookie)
{
	struct dcp_set_parameter_dcp param = {
		.param = IOMFBPARAM_ADAPTIVE_SYNC,
		.value = {
			min_vrr, /* minRR, 16.16 fixed-point Hz */
			0,       /* mediaTargetRate */
			0,       /* fractional rate */
		},
#if DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0)
		.count = 3,
#else
		.count = 1,
#endif
	};

	dcp_set_parameter_dcp(dcp, false, &param, dcp_on_set_adaptive_sync,
			      cookie);
}

int DCP_FW_NAME(iomfb_modeset)(struct apple_dcp *dcp,
			       struct drm_crtc_state *crtc_state)
{
	struct dcp_display_mode *mode;
	struct dcp_wait_cookie *cookie;
	struct dcp_color_mode *cmode = NULL;
	u32 color_mode_id;
	bool vrr, pq;
	int ret;

	mode = lookup_mode(dcp, &crtc_state->mode);
	if (!mode) {
		dev_err(dcp->dev, "no match for " DRM_MODE_FMT "\n",
			DRM_MODE_ARG(&crtc_state->mode));
		return -EIO;
	}

	/* An HDR commit scans out through the timing's PQ element. */
	pq = dcp->pq_requested && mode->pq.score >= 0;
	color_mode_id = pq ? mode->pq.id : mode->color_mode_id;

	dev_info(dcp->dev,
		 "set_digital_out_mode(color:%d timing:%d%s) " DRM_MODE_FMT "\n",
		 color_mode_id, mode->timing_mode_id, pq ? " pq" : "",
		 DRM_MODE_ARG(&crtc_state->mode));
	if (pq)
		cmode = &mode->pq;
	else if (mode->color_mode_id == mode->sdr_rgb.id)
		cmode = &mode->sdr_rgb;
	else if (mode->color_mode_id == mode->sdr_444.id)
		cmode = &mode->sdr_444;
	else if (mode->color_mode_id == mode->sdr.id)
		cmode = &mode->sdr;
	else if (mode->color_mode_id == mode->best.id)
		cmode = &mode->best;
	if (cmode)
		dev_info(dcp->dev,
			"set_digital_out_mode() color mode depth:%hhu format:%u "
			"colorimetry:%u eotf:%u range:%u vrr:%u\n", cmode->depth,
			cmode->format, cmode->colorimetry, cmode->eotf,
			cmode->range, mode->vrr);

	dcp->mode = (struct dcp_set_digital_out_mode_req){
		.color_mode_id = color_mode_id,
		.timing_mode_id = mode->timing_mode_id
	};
	dcp->hdr_params = pq || dcp->output_pq;
	dcp->output_pq = pq;

	/* Built-in ProMotion panels require timestamps even in fixed-120 mode. */
	dcp->use_timestamps = mode->vrr && dcp->main_display;

	/*
	 * A panel that takes VRR_ENABLED live (dcp_vrr_live()) gets a VRR
	 * timing with adaptive sync on whatever VRR_ENABLED says, at the
	 * mode's minimum rate: VRR_ENABLED then only moves the minimum on the
	 * live mode, see dcp_vrr_update(). Other pipes install what
	 * VRR_ENABLED asks.
	 */
	vrr = mode->vrr && (dcp_vrr_live(dcp) || crtc_state->vrr_enabled);
	dcp->vrr_floor.on = 0;

	cookie = kzalloc(sizeof(*cookie), GFP_KERNEL);
	if (!cookie) {
		return -ENOMEM;
	}

	init_completion(&cookie->done);
	kref_init(&cookie->refcount);
	/* increase refcount to ensure the receiver has a reference */
	kref_get(&cookie->refcount);

	dcp->during_modeset = true;
	dcp->swap_submit_timestamp = 0;
#if DCP_FW_VER == DCP_FW_VERSION(13, 3, 0)
	/*
	 * macOS never set a mode with EDR up: what the firmware keeps of the
	 * scale, nits and input stage across it is untraced. Restate them on
	 * the next swap, ramping from 1, as after a power cycle.
	 */
	if (dcp_has_panel(dcp))
		dcp_edr_resync(dcp);
#endif

	/* Leaving a VRR timing for a fixed one clears adaptive sync (minRR 0). */
	if (mode->vrr || dcp->vrr_enabled)
		dcp_set_adaptive_sync(dcp, vrr ? mode->min_vrr : 0, cookie);
	else
		dcp_set_digital_out_mode(dcp, false, &dcp->mode,
					 dcp_after_mode_set, cookie);

	/*
	 * The DCP firmware has an internal timeout of ~8 seconds for
	 * modesets. Add an extra 500ms to safe side that the modeset
	 * call has returned.
	 */
	ret = wait_for_completion_timeout(&cookie->done,
					  msecs_to_jiffies(8500));

	dcp->during_modeset = false;
	dev_info(dcp->dev, "set_digital_out_mode finished:%d\n", ret);

	if (ret == 0) {
		dev_info(dcp->dev, "set_digital_out_mode timed out\n");
		kref_put(&cookie->refcount, release_wait_cookie);
		return -EIO;
	} else if (ret < 0) {
		dev_info(dcp->dev,
			 "waiting on set_digital_out_mode failed:%d\n", ret);
		kref_put(&cookie->refcount, release_wait_cookie);
		return -EIO;
	} else {
		dev_dbg(dcp->dev,
			"set_digital_out_mode finished with %d to spare\n",
			jiffies_to_msecs(ret));
	}
	kref_put(&cookie->refcount, release_wait_cookie);
	dcp->valid_mode = true;
	dcp->vrr_enabled = vrr;
	if (vrr && dcp_vrr_live(dcp)) {
		u32 nominal = drm_mode_vrefresh(&crtc_state->mode) << 16;

		/* Fixed refresh holds the minimum at the nominal rate. */
		dcp->vrr_floor.on = mode->min_vrr;
		dcp->vrr_floor.off = mode->max_vrr && mode->max_vrr < nominal ?
				     mode->max_vrr : nominal;
		dcp->vrr_floor.sent = mode->min_vrr;
	}

	return 0;
}

/* The 13.3 instance that firmware 13.5 runs: its panel takes VRR_ENABLED live. */
#define DCP_VRR_LIVE (DCP_FW_VER == DCP_FW_VERSION(13, 3, 0))

#if DCP_VRR_LIVE
/*
 * VRR_ENABLED on a live VRR timing. The firmware takes a new minimum rate
 * (IOMFBParameter 14) without a mode set: the mode's own minimum lets the
 * panel follow the frames, the nominal rate holds it fixed. Sends it and
 * returns true when VRR_ENABLED changed, with @next to follow.
 */
static bool dcp_vrr_update(struct apple_dcp *dcp,
			   struct drm_crtc_state *crtc_state, dcp_callback_t next)
{
	struct dcp_set_parameter_dcp param = {
		.param = IOMFBPARAM_ADAPTIVE_SYNC,
		.count = 3,
	};
	u32 min;

	if (!dcp->vrr_enabled || !dcp->vrr_floor.on)
		return false;
	min = crtc_state->vrr_enabled ? dcp->vrr_floor.on : dcp->vrr_floor.off;
	if (min == dcp->vrr_floor.sent)
		return false;
	dcp->vrr_floor.sent = min;

	/* minRR (16.16 Hz), then mediaTargetRate and the fractional rate */
	param.value[0] = min;
	dev_dbg(dcp->dev, "adaptive sync minimum %#x (VRR_ENABLED %u)\n", min,
		crtc_state->vrr_enabled);
	trace_iomfb_vrr_floor(dcp, crtc_state->vrr_enabled, min);
	dcp_set_parameter_dcp(dcp, false, &param, next, NULL);
	return true;
}

/* After an adaptive sync update: the frame's colour matrix, then the swap. */
static void dcp_matrix_then_swap(struct apple_dcp *dcp, void *out, void *cookie)
{
	iomfb_set_matrix(dcp, false, &dcp->vrr_matrix, do_swap, NULL);
}
#endif

void DCP_FW_NAME(iomfb_flush)(struct apple_dcp *dcp, struct drm_crtc *crtc, struct drm_atomic_commit *commit)
{
	struct drm_plane *plane;
	struct drm_plane_state *new_state, *old_state;
	struct drm_crtc_state *crtc_state;
	struct DCP_FW_NAME(dcp_swap_submit_req) *req = &DCP_FW_UNION(dcp->swap);
	int plane_idx, l;
	int has_surface = 0;
#if DCP_FW_VER == DCP_FW_VERSION(13, 3, 0)
	bool carries = false;
	u8 rgb_slots = 0;
#endif

	crtc_state = drm_atomic_get_new_crtc_state(commit, crtc);
#if DCP_FW_VER == DCP_FW_VERSION(13, 3, 0)
	dcp->edr.todo_slots = 0;
#endif

	/* Reset all surfaces to defaults */
	memset(req, 0, sizeof(*req));
	for (l = 0; l < SWAP_SURFACES; l++)
		req->surf_null[l] = true;
#if DCP_FW_VER >= DCP_FW_VERSION(13, 2, 0)
	for (int l = 0; l < (5 + (DCP_FW_VER >= DCP_FW_VERSION(14, 0, 0))); l++)
		req->surf2_null[l] = true;
	req->unkU32Ptr_null = true;
	req->unkU32out_null = true;
#endif

	/*
	 * Clear all surfaces on startup. The boot framebuffer in surface 0
	 * sticks around.
	 */
	if (!dcp->surfaces_cleared) {
		req->swap.swap_enabled = IOMFB_SET_BACKGROUND | 0x7;
		req->swap.bg_color = 0xFF000000;
		dcp->surfaces_cleared = true;
	}

	for_each_oldnew_plane_in_state(commit, plane, old_state, new_state, plane_idx) {
		struct apple_plane_state *apple_state = to_apple_plane_state(new_state);
		struct apple_plane *apl_plane = to_apple_plane(plane);

		/* skip planes not for this crtc */
		if (old_state->crtc != crtc && new_state->crtc != crtc)
			continue;

		l = apl_plane->iomfb_surf;
		req->swap.swap_enabled |= BIT(l);

		if (old_state->fb && new_state->fb != old_state->fb) {
			/*
			 * Race condition between a framebuffer unbind getting
			 * swapped out and GEM unreferencing a framebuffer. If
			 * we lose the race, the display gets IOVA faults and
			 * the DCP crashes. We need to extend the lifetime of
			 * the drm_framebuffer (and hence the GEM object) until
			 * after we get a swap complete for the swap unbinding
			 * it.
			 */
			struct dcp_fb_reference *entry =
				kzalloc(sizeof(*entry), GFP_KERNEL);
			if (entry) {
				entry->fb = old_state->fb;
				entry->swap_id = dcp->last_swap_id;
				list_add_tail(&entry->head,
					      &dcp->swapped_out_fbs);
			}
			drm_framebuffer_get(old_state->fb);
		}

		if (!new_state->fb || !new_state->visible) {
			continue;
		}
		req->surf_null[l] = false;
		has_surface = 1;

		req->swap.src_rect[l] = apple_state->src_rect;
		req->swap.dst_rect[l] = apple_state->dst_rect;

		req->swap.surf_ids[apl_plane->iomfb_surf] = plane->base.id;

		if (dcp->notch_height > 0)
			req->swap.dst_rect[l].y += dcp->notch_height;

		req->surf_iova[l] = apple_state->iova;
		req->surf[l].base = apple_state->surf;

		/* Use sRGB colorspace only for internal panels. External
		 * displays are expected to have EDID and user space can use
		 * the contained colorimetry information to provide native
		 * colors.
		 */
		if (dcp->connector_type == DRM_MODE_CONNECTOR_eDP &&
		    req->surf[l].base.colorspace == DCP_COLORSPACE_BG_SRGB)
			req->surf[l].base.colorspace = DCP_COLORSPACE_NATIVE;

		/*
		 * On a PQ output the compositor has already encoded RGB
		 * surfaces for the sink: BT.2020 primaries, PQ code values.
		 * The EDR panel takes them the same way (macOS 13 hands DCP its
		 * PQ video as xfer 16 / colorspace 9); PQ wins over NATIVE.
		 */
		if ((dcp->output_pq || dcp->output_edr) &&
		    !new_state->fb->format->is_yuv) {
			req->surf[l].base.colorspace = DCP_COLORSPACE_BG_BT2020;
			req->surf[l].base.xfer_func = DCP_XFER_FUNC_HDR;
		}
#if DCP_FW_VER == DCP_FW_VERSION(13, 3, 0)
		if (!new_state->fb->format->is_yuv)
			rgb_slots |= BIT(l);
#endif
	}

	if (!has_surface && !crtc_state->color_mgmt_changed) {
		if (crtc_state->enable && crtc_state->active &&
		    !crtc_state->planes_changed) {
			schedule_work(&dcp->vblank_wq);
			return;
		}

		/* Set black background */
		req->swap.swap_enabled |= IOMFB_SET_BACKGROUND;
		req->swap.bg_color = 0xFF000000;
		req->clear = 1;
	}

	if (has_surface && (dcp->use_timestamps || dcp->vrr_enabled)) {
		u64 submit_timestamp = dcp->swap_submit_timestamp;
		u64 timestamp = arch_timer_read_counter();

		/*
		 * IOMobileFramebuffer uses Mach continuous-time values here. On
		 * Apple Silicon that is the ARM architectural counter. Empirical
		 * testing shows that using the current submission time together
		 * with the previous accepted swap makes DCP follow swap pacing.
		 */
		/*
		 * Firmware 27 in aurora, and the live panel here: a previous
		 * swap from the future or more than a second old, as after an
		 * idle period, is replaced by now; the firmware paces from it.
		 */
		if (!submit_timestamp ||
		    (dcp_vrr_live_armed(dcp) &&
		     (submit_timestamp > timestamp ||
		      timestamp - submit_timestamp > arch_timer_get_cntfrq())))
			submit_timestamp = timestamp;

		/* Firmware 12.x/13.x requires timestamp types 1, 2, and 7. */
		req->swap.timestamp[0] = timestamp;
		req->swap.timestamp[1] = submit_timestamp;
		req->swap.timestamp[6] = timestamp;

		trace_iomfb_vrr_timestamps(dcp, dcp->vrr_enabled, timestamp,
					   submit_timestamp);
	}

	/* These fields should be set together */
	req->swap.swap_completed = req->swap.swap_enabled;

	/* update brightness if changed */
	if (dcp_has_panel(dcp) && dcp->brightness.update) {
#if DCP_FW_VER == DCP_FW_VERSION(13, 3, 0)
		dcp_swap_set_bl(&req->swap, dcp->brightness.dac, true);
		carries = true;
#else
#if DCP_FW_VER >= DCP_FW_VERSION(14, 7, 0)
		req->swap.bl_update = 1;
#else
		req->swap.bl_unk = 1;
#endif
		req->swap.bl_value = dcp->brightness.dac;
		req->swap.bl_power = 0x40;
#endif
		dcp->brightness.update = false;
	}
#if DCP_FW_VER == DCP_FW_VERSION(13, 3, 0)
	/*
	 * A brightness-only swap (no surface) still carries SDR white in
	 * bl_nits: it needs the EDR fields too, or the firmware scales it
	 * by the last 1 / H. The input stage changes only with surfaces.
	 */
	if (dcp_has_panel(dcp) && has_surface)
		dcp_edr_blocks_plan(dcp, rgb_slots);
	if (dcp_has_panel(dcp) && (has_surface || carries))
		dcp_edr_prepare(dcp, &req->swap, carries);
#endif

	if (crtc_state->color_mgmt_changed) {
		struct iomfb_set_matrix_req mat = {
			.location = 9,
		};

		if (crtc_state->ctm) {
			struct drm_color_ctm *ctm = (struct drm_color_ctm *)crtc_state->ctm->data;
			memcpy(mat.matrix, ctm->matrix, sizeof(mat.matrix));
		} else {
			mat.matrix[0] = mat.matrix[4] = mat.matrix[8] = 1LLU << 32;
		}

#if DCP_VRR_LIVE
		dcp->vrr_matrix = mat;
		if (dcp_vrr_update(dcp, crtc_state, dcp_matrix_then_swap))
			return;
#endif
		iomfb_set_matrix(dcp, false, &mat, do_swap, NULL);
	} else {
#if DCP_VRR_LIVE
		if (dcp_vrr_update(dcp, crtc_state, do_swap))
			return;
#endif
		do_swap(dcp, NULL, NULL);
	}
}

static void res_is_main_display(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct apple_connector *connector;
	int result = *(int *)out;
	dev_info(dcp->dev, "DCP is_main_display: %d\n", result);

	dcp->main_display = result != 0;

	connector = dcp->connector;
	if (connector) {
		connector->connected = dcp->nr_modes > 0;
		schedule_work(&connector->hotplug_wq);
	}

	dcp->active = true;
	complete(&dcp->start_done);
}

static void init_3(struct apple_dcp *dcp, void *out, void *cookie)
{
	dcp_is_main_display(dcp, false, res_is_main_display, NULL);
}

static void init_2(struct apple_dcp *dcp, void *out, void *cookie)
{
	dcp_first_client_open(dcp, false, init_3, NULL);
}

static void init_1(struct apple_dcp *dcp, void *out, void *cookie)
{
	u32 val = 0;
	dcp_enable_disable_video_power_savings(dcp, false, &val, init_2, NULL);
}

static void dcp_started(struct apple_dcp *dcp, void *data, void *cookie)
{
	struct iomfb_get_color_remap_mode_req color_remap =
		(struct iomfb_get_color_remap_mode_req){
			.mode = 6,
		};

	dev_info(dcp->dev, "DCP booted\n");
	dcp_edr_resync(dcp);

	iomfb_get_color_remap_mode(dcp, false, &color_remap, init_1, cookie);
}

void DCP_FW_NAME(iomfb_shutdown)(struct apple_dcp *dcp)
{
	struct dcp_set_power_state_req req = {
		/* defaults are ok */
	};

	dcp_set_power_state(dcp, false, &req, NULL, NULL);
}

static void dcp_s2r_link_sleep_done(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct dcp_wait_cookie *wait = cookie;

	complete(&wait->done);
	kref_put(&wait->refcount, release_wait_cookie);
}

/*
 * Bench (native5, note 77 §14.52), after Ante042's t600x-s2r-reference 954a5cf8d300:
 * DCPPowerManager A500 (13.x firmware) drains the AP link and marks it inactive, so an AP
 * power IDLE can be acked. A true argument is a teardown that also unregisters the AP power
 * callbacks; the bench sends false.
 */
int DCP_FW_NAME(iomfb_s2r_link_sleep)(struct apple_dcp *dcp, bool teardown)
{
	struct dcp_wait_cookie *cookie;
	u32 in = teardown;
	long t;

	if (!dcp_methods[dcpep_s2r_link_sleep].tag[0])
		return -EOPNOTSUPP;
	dcp_edr_resync(dcp);
	cookie = kzalloc(sizeof(*cookie), GFP_KERNEL);
	if (!cookie)
		return -ENOMEM;
	init_completion(&cookie->done);
	kref_init(&cookie->refcount);
	kref_get(&cookie->refcount);
	dcp_push(dcp, false, &dcp_methods[dcpep_s2r_link_sleep], sizeof(in), 0, &in,
		 dcp_s2r_link_sleep_done, cookie);
	t = wait_for_completion_timeout(&cookie->done, msecs_to_jiffies(2000));
	kref_put(&cookie->refcount, release_wait_cookie);
	return t ? 0 : -ETIMEDOUT;
}
