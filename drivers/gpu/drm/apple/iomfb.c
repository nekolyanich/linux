// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2021 Alyssa Rosenzweig */

#include <linux/align.h>
#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/hdmi.h>
#include <linux/iommu.h>
#include <linux/kref.h>
#include <linux/module.h>
#include <linux/of_device.h>
#include <linux/ratelimit.h>
#include <linux/slab.h>
#include <linux/soc/apple/rtkit.h>

#include <drm/drm_atomic.h>
#include <drm/drm_edid.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

#include "av.h"
#include "dcp.h"
#include "dcp-internal.h"
#include "iomfb.h"
#include "iomfb_internal.h"
#include "parser.h"
#include "trace.h"

unsigned int dcp_edr_pq_gain = 1000;
module_param_named(edr_pq_gain, dcp_edr_pq_gain, uint, 0644);
unsigned int dcp_edr_h_cap;
module_param_named(edr_h_cap, dcp_edr_h_cap, uint, 0644);
MODULE_PARM_DESC(edr_h_cap, "Test: cap on the panel's EDR headroom in 1/100 (100 = H 1.0, 0 = none)");
MODULE_PARM_DESC(edr_pq_gain,
		 "Test: gain in per mille on the panel's PQ input matrix (1000 = macOS, 1..1000); applies at the next HDR on");

static int dcp_tx_offset(enum dcp_context_id id)
{
	switch (id) {
	case DCP_CONTEXT_CB:
	case DCP_CONTEXT_CMD:
		return 0x00000;
	case DCP_CONTEXT_OOBCB:
	case DCP_CONTEXT_OOBCMD:
		return 0x08000;
	default:
		return -EINVAL;
	}
}

static int dcp_channel_offset(enum dcp_context_id id)
{
	switch (id) {
	case DCP_CONTEXT_ASYNC:
		return 0x40000;
	case DCP_CONTEXT_OOBASYNC:
		return 0x48000;
	case DCP_CONTEXT_CB:
		return 0x60000;
	case DCP_CONTEXT_OOBCB:
		return 0x68000;
	default:
		return dcp_tx_offset(id);
	}
}

static inline u64 dcpep_set_shmem(u64 dart_va)
{
	return FIELD_PREP(IOMFB_MESSAGE_TYPE, IOMFB_MESSAGE_TYPE_SET_SHMEM) |
	       FIELD_PREP(IOMFB_SHMEM_FLAG, IOMFB_SHMEM_FLAG_VALUE) |
	       FIELD_PREP(IOMFB_SHMEM_DVA, dart_va);
}

static inline u64 dcpep_msg(enum dcp_context_id id, u32 length, u16 offset)
{
	return FIELD_PREP(IOMFB_MESSAGE_TYPE, IOMFB_MESSAGE_TYPE_MSG) |
		FIELD_PREP(IOMFB_MSG_CONTEXT, id) |
		FIELD_PREP(IOMFB_MSG_OFFSET, offset) |
		FIELD_PREP(IOMFB_MSG_LENGTH, length);
}

static inline u64 dcpep_ack(enum dcp_context_id id)
{
	return dcpep_msg(id, 0, 0) | IOMFB_MSG_ACK;
}

/*
 * A channel is busy if we have sent a message that has yet to be
 * acked. The driver must not sent a message to a busy channel.
 */
static bool dcp_channel_busy(struct dcp_channel *ch)
{
	return (ch->depth != 0);
}

/*
 * Get the context ID passed to the DCP for a command we push. The rule is
 * simple: callback contexts are used when replying to the DCP, command
 * contexts are used otherwise. That corresponds to a non/zero call stack
 * depth. This rule frees the caller from tracking the call context manually.
 */
static enum dcp_context_id dcp_call_context(struct apple_dcp *dcp, bool oob)
{
	u8 depth = oob ? dcp->ch_oobcmd.depth : dcp->ch_cmd.depth;

	if (depth)
		return oob ? DCP_CONTEXT_OOBCB : DCP_CONTEXT_CB;
	else
		return oob ? DCP_CONTEXT_OOBCMD : DCP_CONTEXT_CMD;
}

/* Get a channel for a context */
static struct dcp_channel *dcp_get_channel(struct apple_dcp *dcp,
					   enum dcp_context_id context)
{
	switch (context) {
	case DCP_CONTEXT_CB:
		return &dcp->ch_cb;
	case DCP_CONTEXT_CMD:
		return &dcp->ch_cmd;
	case DCP_CONTEXT_OOBCB:
		return &dcp->ch_oobcb;
	case DCP_CONTEXT_OOBCMD:
		return &dcp->ch_oobcmd;
	case DCP_CONTEXT_ASYNC:
		return &dcp->ch_async;
	case DCP_CONTEXT_OOBASYNC:
		return &dcp->ch_oobasync;
	default:
		return NULL;
	}
}

/* Get the start of a packet: after the end of the previous packet */
static u16 dcp_packet_start(struct dcp_channel *ch, u8 depth)
{
	if (depth > 0)
		return ch->end[depth - 1];
	else
		return 0;
}

/* Pushes and pops the depth of the call stack with safety checks */
static u8 dcp_push_depth(u8 *depth)
{
	u8 ret = (*depth)++;

	WARN_ON(ret >= DCP_MAX_CALL_DEPTH);
	return ret;
}

static u8 dcp_pop_depth(u8 *depth)
{
	WARN_ON((*depth) == 0);

	return --(*depth);
}

/* Call a DCP function given by a tag */
void dcp_push(struct apple_dcp *dcp, bool oob, const struct dcp_method_entry *call,
		     u32 in_len, u32 out_len, void *data, dcp_callback_t cb,
		     void *cookie)
{
	enum dcp_context_id context = dcp_call_context(dcp, oob);
	struct dcp_channel *ch = dcp_get_channel(dcp, context);

	struct dcp_packet_header header = {
		.in_len = in_len,
		.out_len = out_len,

		/* Tag is reversed due to endianness of the fourcc */
		.tag[0] = call->tag[3],
		.tag[1] = call->tag[2],
		.tag[2] = call->tag[1],
		.tag[3] = call->tag[0],
	};

	u8 depth = dcp_push_depth(&ch->depth);
	u16 offset = dcp_packet_start(ch, depth);

	void *out = dcp->shmem + dcp_tx_offset(context) + offset;
	void *out_data = out + sizeof(header);
	size_t data_len = sizeof(header) + in_len + out_len;

	memcpy(out, &header, sizeof(header));

	if (in_len > 0)
		memcpy(out_data, data, in_len);

	trace_iomfb_push(dcp, call, context, offset, depth);

	ch->callbacks[depth] = cb;
	ch->cookies[depth] = cookie;
	ch->output[depth] = out + sizeof(header) + in_len;
	ch->end[depth] = offset + ALIGN(data_len, DCP_PACKET_ALIGNMENT);

	dcp_send_message(dcp, IOMFB_ENDPOINT,
			 dcpep_msg(context, data_len, offset));
}

/* Parse a callback tag "D123" into the ID 123. Returns -EINVAL on failure. */
int dcp_parse_tag(char tag[4])
{
	u32 d[3];
	int i;

	if (tag[3] != 'D')
		return -EINVAL;

	for (i = 0; i < 3; ++i) {
		d[i] = (u32)(tag[i] - '0');

		if (d[i] > 9)
			return -EINVAL;
	}

	return d[0] + (d[1] * 10) + (d[2] * 100);
}

/* Ack a callback from the DCP */
void dcp_ack(struct apple_dcp *dcp, enum dcp_context_id context)
{
	struct dcp_channel *ch = dcp_get_channel(dcp, context);

	dcp_pop_depth(&ch->depth);
	dcp_send_message(dcp, IOMFB_ENDPOINT,
			 dcpep_ack(context));
}

/*
 * Helper to send a DRM hotplug event. The DCP is accessed from a single
 * (RTKit) thread. To handle hotplug callbacks, we need to call
 * drm_kms_helper_hotplug_event, which does an atomic commit (via DCP) and
 * waits for vblank (a DCP callback). That means we deadlock if we call from
 * the RTKit thread! Instead, move the call to another thread via a workqueue.
 */
void dcp_hotplug(struct work_struct *work)
{
	struct apple_connector *connector;
	struct apple_dcp *dcp;

	connector = container_of(work, struct apple_connector, hotplug_wq);

	dcp = platform_get_drvdata(connector->dcp);
	dev_info(dcp->dev, "%s() connected:%d valid_mode:%d nr_modes:%u\n", __func__,
		 connector->connected, dcp->valid_mode, dcp->nr_modes);

	/* against dcp_get_modes() and dcp_forget_edid(), on other workers */
	mutex_lock(&connector->base.dev->mode_config.mutex);
	if (!connector->connected) {
		drm_edid_free(connector->drm_edid);
		connector->drm_edid = NULL;
	}
	mutex_unlock(&connector->base.dev->mode_config.mutex);

	/*
	 * DCP defers link training until we set a display mode. But we set
	 * display modes from atomic_flush, so userspace needs to trigger a
	 * flush, or the CRTC gets no signal.
	 */
	if (connector->base.state && !dcp->valid_mode && connector->connected)
		drm_connector_set_link_status_property(&connector->base,
						       DRM_MODE_LINK_STATUS_BAD);

	drm_kms_helper_connector_hotplug_event(&connector->base);
}

static void dcpep_handle_cb(struct apple_dcp *dcp, enum dcp_context_id context,
			    void *data, u32 length, u16 offset)
{
	struct device *dev = dcp->dev;
	struct dcp_packet_header *hdr = data;
	void *in, *out;
	int tag = dcp_parse_tag(hdr->tag);
	struct dcp_channel *ch = dcp_get_channel(dcp, context);
	u8 depth;

	if (tag < 0 || tag >= IOMFB_MAX_CB || !dcp->cb_handlers || !dcp->cb_handlers[tag]) {
		dev_warn(dev, "received unknown callback %c%c%c%c\n",
			 hdr->tag[3], hdr->tag[2], hdr->tag[1], hdr->tag[0]);
		return;
	}

	in = data + sizeof(*hdr);
	out = in + hdr->in_len;

	// TODO: verify that in_len and out_len match our prototypes
	// for now just clear the out data to have at least consistent results
	if (hdr->out_len)
		memset(out, 0, hdr->out_len);

	depth = dcp_push_depth(&ch->depth);
	ch->output[depth] = out;
	ch->end[depth] = offset + ALIGN(length, DCP_PACKET_ALIGNMENT);

	if (dcp->cb_handlers[tag](dcp, tag, out, in))
		dcp_ack(dcp, context);
}

static void dcpep_handle_ack(struct apple_dcp *dcp, enum dcp_context_id context,
			     void *data, u32 length)
{
	struct dcp_packet_header *header = data;
	struct dcp_channel *ch = dcp_get_channel(dcp, context);
	void *cookie;
	dcp_callback_t cb;

	if (!ch) {
		dev_warn(dcp->dev, "ignoring ack on context %X\n", context);
		return;
	}

	dcp_pop_depth(&ch->depth);

	cb = ch->callbacks[ch->depth];
	cookie = ch->cookies[ch->depth];

	ch->callbacks[ch->depth] = NULL;
	ch->cookies[ch->depth] = NULL;

	if (cb)
		cb(dcp, data + sizeof(*header) + header->in_len, cookie);
}

static void dcpep_got_msg(struct apple_dcp *dcp, u64 message)
{
	enum dcp_context_id ctx_id;
	u16 offset;
	u32 length;
	int channel_offset;
	void *data;

	ctx_id = FIELD_GET(IOMFB_MSG_CONTEXT, message);
	offset = FIELD_GET(IOMFB_MSG_OFFSET, message);
	length = FIELD_GET(IOMFB_MSG_LENGTH, message);

	channel_offset = dcp_channel_offset(ctx_id);

	if (channel_offset < 0) {
		dev_warn(dcp->dev, "invalid context received %u\n", ctx_id);
		return;
	}

	data = dcp->shmem + channel_offset + offset;

	if (FIELD_GET(IOMFB_MSG_ACK, message))
		dcpep_handle_ack(dcp, ctx_id, data, length);
	else
		dcpep_handle_cb(dcp, ctx_id, data, length, offset);
}

/*
 * The CTA-861 code value of a max luminance: the largest CV with
 * 50 x 2^(CV / 32) <= @nits (50..10000), log2 taken to 1/32 by squaring.
 */
static u8 dcp_cta_luminance_cv(u32 nits)
{
	u64 m = div_u64((u64)nits << 16, 50);	/* Q16, >= 1.0 */
	u32 n = ilog2(m) - 16, cv;
	int i;

	m >>= n;				/* Q16 in [1, 2) */
	cv = n * 32;
	for (i = 4; i >= 0; i--) {
		m = (m * m) >> 16;
		if (m >= 2 << 16) {
			cv += 1 << i;
			m >>= 1;
		}
	}
	return min(cv, 255U);
}

/*
 * The EDR panel has no EDID, and compositors (wlroots) offer HDR only on a
 * connector whose EDID has BT.2020 colorimetry and PQ static metadata. Give it
 * one that carries just that (aurora 0618cae0, ae07fd5b, 66104428, cut down):
 * a base block with the panel's size, 10 bpc DisplayPort, Display P3
 * primaries and no timings (DCP stays the mode source; no range descriptor,
 * so dcp_get_modes() keeps DCP's VRR range), and a CTA block with the
 * colorimetry (BT2020_RGB) and HDR static metadata (SDR + PQ, type 1, the
 * panel's peak as max luminance, 1000 nits frame average).
 */
static const struct drm_edid *dcp_panel_edid(struct apple_dcp *dcp)
{
	static const u8 edid_header[8] = {
		0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00,
	};
	static const u8 p3[10] = {
		/* Display P3 x/y x1024: R .680/.320, G .265/.690, B .150/.060, D65 */
		0x0f, 0x91, 0xae, 0x52, 0x43, 0xb0, 0x26, 0x0f, 0x50, 0x54,
	};
	u8 edid[2 * EDID_LENGTH] = { 0 }, *cta = edid + EDID_LENGTH, *d;
	u32 peak = clamp(dcp->panel.peak_nits, 50U, 10000U);
	u8 max_cv;
	int i;

	max_cv = dcp_cta_luminance_cv(peak);

	memcpy(edid, edid_header, sizeof(edid_header));
	edid[8] = 0x06;				/* "APP" */
	edid[9] = 0x10;
	edid[10] = 0x16;			/* product 0x0416 */
	edid[11] = 0x04;
	edid[17] = 33;				/* 2023 */
	edid[18] = 1;				/* EDID 1.4 */
	edid[19] = 4;
	edid[20] = 0x80 | 0x30 | 0x05;		/* digital, 10 bpc, DisplayPort */
	edid[21] = DIV_ROUND_CLOSEST(dcp->panel.width_mm, 10);
	edid[22] = DIV_ROUND_CLOSEST(dcp->panel.height_mm, 10);
	edid[23] = 120;				/* gamma 2.2 */
	edid[24] = 0x00;			/* RGB 4:4:4 */
	memcpy(edid + 25, p3, sizeof(p3));
	for (i = 38; i < 54; i++)
		edid[i] = 0x01;			/* no standard timings */
	d = edid + 54;				/* display product name */
	d[3] = 0xfc;
	memcpy(d + 5, "Color LCD\n   ", 13);
	for (i = 1; i < 4; i++)
		edid[54 + 18 * i + 3] = 0x10;	/* dummy descriptors */
	edid[126] = 1;

	cta[0] = 0x02;
	cta[1] = 0x03;
	cta[3] = 0x80;				/* underscanned */
	d = cta + 4;
	*d++ = 0xe3;				/* colorimetry: BT2020_RGB */
	*d++ = 0x05;
	*d++ = 0x80;
	*d++ = 0x00;
	*d++ = 0xe6;				/* HDR static metadata */
	*d++ = 0x06;
	*d++ = BIT(0) | BIT(2);			/* SDR, SMPTE ST 2084 */
	*d++ = BIT(0);				/* static metadata type 1 */
	*d++ = max_cv;
	*d++ = 138;				/* ~1000 nits frame average */
	*d++ = 1;
	cta[2] = d - cta;			/* no DTDs */

	for (i = 0; i < 2; i++) {
		u8 *b = edid + i * EDID_LENGTH, sum = 0;
		int j;

		for (j = 0; j < EDID_LENGTH - 1; j++)
			sum += b[j];
		b[EDID_LENGTH - 1] = -sum;
	}
	return drm_edid_alloc(edid, sizeof(edid));
}

int dcp_get_modes(struct drm_connector *connector)
{
	struct apple_connector *apple_connector = to_apple_connector(connector);
	struct platform_device *pdev = apple_connector->dcp;
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	struct drm_device *dev = connector->dev;
	struct drm_display_mode *mode;
	u16 min_vfreq = 0, max_vfreq = 0;
	bool vrr_capable = false;
	int i;

	for (i = 0; i < dcp->nr_modes; ++i) {
		if (dcp->modes[i].vrr) {
			u16 lo = dcp->modes[i].min_vrr >> 16;
			u16 hi = dcp->modes[i].max_vrr >> 16;

			if (!min_vfreq || lo < min_vfreq)
				min_vfreq = lo;
			if (hi > max_vfreq)
				max_vfreq = hi;
		}
		vrr_capable |= dcp->modes[i].vrr;
		mode = drm_mode_duplicate(dev, &dcp->modes[i].mode);

		if (!mode) {
			dev_err(dev->dev, "Failed to duplicate display mode\n");
			return 0;
		}

		drm_mode_probed_add(connector, mode);
	}
	drm_connector_set_vrr_capable_property(connector, vrr_capable);

	if (dcp->nr_modes && dcp->dcpavserv.enabled &&
	    !apple_connector->drm_edid) {
		const struct drm_edid *edid;
		edid = dcpavserv_copy_edid(dcp->dcpavserv.service);
		if (IS_ERR_OR_NULL(edid)) {
			dev_info(dcp->dev, "copy_edid failed: %pe\n", edid);
		} else {
			drm_edid_free(apple_connector->drm_edid);
			apple_connector->drm_edid = edid;
		}
	}
	if (dcp->nr_modes && apple_connector->drm_edid) {
		drm_edid_connector_update(connector, apple_connector->drm_edid);
		av_eld_changed(dcp);
	} else if (dcp->nr_modes && dcp_panel_edr(pdev)) {
		/* The EDID gives no modes; keep the panel's size in mm, not cm. */
		u32 width_mm = connector->display_info.width_mm;
		u32 height_mm = connector->display_info.height_mm;
		const struct drm_edid *edid = dcp_panel_edid(dcp);

		drm_edid_connector_update(connector, edid);
		drm_edid_free(edid);
		connector->display_info.width_mm = width_mm;
		connector->display_info.height_mm = height_mm;
	}

	/*
	 * An internal panel has no EDID, so nothing fills in the refresh range
	 * that userspace needs before it will drive VRR. Supply the range DCP
	 * reported for the mode. This has to follow the EDID update, which
	 * resets display_info.
	 */
	if (vrr_capable && max_vfreq &&
	    !connector->display_info.monitor_range.max_vfreq) {
		connector->display_info.monitor_range.min_vfreq = min_vfreq;
		connector->display_info.monitor_range.max_vfreq = max_vfreq;
	}

	return dcp->nr_modes;
}

/* The user may own drm_display_mode, so we need to search for our copy */
struct dcp_display_mode *lookup_mode(struct apple_dcp *dcp,
					    const struct drm_display_mode *mode)
{
	int i;

	for (i = 0; i < dcp->nr_modes; ++i) {
		if (drm_mode_match(mode, &dcp->modes[i].mode,
				   DRM_MODE_MATCH_TIMINGS |
					   DRM_MODE_MATCH_CLOCK))
			return &dcp->modes[i];
	}

	return NULL;
}

enum drm_mode_status dcp_mode_valid(struct drm_connector *connector,
				    const struct drm_display_mode *mode)
{
	struct apple_connector *apple_connector = to_apple_connector(connector);
	struct platform_device *pdev = apple_connector->dcp;
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	return lookup_mode(dcp, mode) ? MODE_OK : MODE_BAD;
}

/*
 * PQ output has been brought up on the external DCPs of firmware 13.5
 * (macOS 13.5 drives the U2725QE in HDR through the timing's PQ element);
 * the panels and the other firmware keep SDR.
 */
static bool dcp_hdr_output_supported(struct apple_dcp *dcp)
{
	return dcp->fw_compat == DCP_FIRMWARE_V_13_5 && !dcp->main_display;
}

/* The state of the connector on @crtc in @commit, or its current one. */
static const struct drm_connector_state *
dcp_crtc_conn_state(struct apple_dcp *dcp, struct drm_crtc *crtc,
		    struct drm_atomic_commit *commit)
{
	const struct drm_connector_state *conn_state = NULL;
	struct drm_connector_state *state;
	struct drm_connector *connector;
	int i;

	for_each_new_connector_in_state(commit, connector, state, i)
		if (state->crtc == crtc)
			conn_state = state;
	/* A commit without the connector keeps the connector's own state. */
	if (!conn_state && dcp->connector && dcp->connector->base.state &&
	    dcp->connector->base.state->crtc == crtc)
		conn_state = dcp->connector->base.state;
	return conn_state;
}

/* The EOTF the compositor asks of the display on @crtc, an HDMI_EOTF_* value. */
static u8 dcp_crtc_eotf(struct apple_dcp *dcp, struct drm_crtc *crtc,
			struct drm_atomic_commit *commit)
{
	const struct drm_connector_state *conn_state =
		dcp_crtc_conn_state(dcp, crtc, commit);
	const struct hdr_output_metadata *hdr;

	if (!conn_state || !conn_state->hdr_output_metadata)
		return HDMI_EOTF_TRADITIONAL_GAMMA_SDR;
	hdr = conn_state->hdr_output_metadata->data;
	return hdr->hdmi_metadata_type1.eotf;
}

/*
 * The EDR panel once DCP runs it as the main display: EDR on the live link,
 * no mode set (aurora f2802e92; macOS 13 has none at the switch).
 */
static bool dcp_panel_edr_live(struct apple_dcp *dcp)
{
	return dcp->main_display && dcp_panel_edr(to_platform_device(dcp->dev));
}

/*
 * EDR for the frames of @commit: a PQ signal in BT.2020 (aurora 10c70d09:
 * PQ metadata alone stays SDR), on the EDR panel.
 */
static bool dcp_crtc_edr(struct apple_dcp *dcp, struct drm_crtc *crtc,
			 struct drm_atomic_commit *commit)
{
	const struct drm_connector_state *conn_state =
		dcp_crtc_conn_state(dcp, crtc, commit);

	return dcp_panel_edr_live(dcp) && conn_state &&
	       conn_state->colorspace == DRM_MODE_COLORIMETRY_BT2020_RGB &&
	       dcp_crtc_eotf(dcp, crtc, commit) == HDMI_EOTF_SMPTE_ST2084;
}

/*
 * Only an SDR or a PQ signal, and PQ only where the timing has an element,
 * or on the EDR panel, which takes it on any commit.
 */
int dcp_crtc_check_hdr(struct apple_dcp *dcp, struct drm_crtc *crtc,
		       struct drm_atomic_commit *commit)
{
	struct drm_crtc_state *crtc_state =
		drm_atomic_get_new_crtc_state(commit, crtc);
	struct dcp_display_mode *mode;
	u8 eotf;

	if (!crtc_state || !crtc_state->enable)
		return 0;

	eotf = dcp_crtc_eotf(dcp, crtc, commit);
	if (dcp_panel_edr(to_platform_device(dcp->dev)))
		return eotf == HDMI_EOTF_TRADITIONAL_GAMMA_SDR ||
		       (eotf == HDMI_EOTF_SMPTE_ST2084 && dcp->main_display) ?
		       0 : -EINVAL;
	if (!drm_atomic_crtc_needs_modeset(crtc_state))
		return 0;

	switch (eotf) {
	case HDMI_EOTF_TRADITIONAL_GAMMA_SDR:
		return 0;
	case HDMI_EOTF_SMPTE_ST2084:
		mode = lookup_mode(dcp, &crtc_state->mode);
		if (dcp_hdr_output_supported(dcp) && mode && mode->pq.score >= 0)
			return 0;
		fallthrough;
	default:
		return -EINVAL;
	}
}

int dcp_crtc_atomic_modeset(struct drm_crtc *crtc,
			    struct drm_atomic_commit *commit)
{
	struct apple_crtc *apple_crtc = to_apple_crtc(crtc);
	struct apple_dcp *dcp = platform_get_drvdata(apple_crtc->dcp);
	struct drm_crtc_state *crtc_state;
	int ret = -EIO;
	bool modeset;

	crtc_state = drm_atomic_get_new_crtc_state(commit, crtc);
	if (!crtc_state)
		return 0;

	modeset = drm_atomic_crtc_needs_modeset(crtc_state) || !dcp->valid_mode;

	if (!modeset)
		return 0;

	/* ignore no mode, poweroff is handled elsewhere */
	if (crtc_state->mode.hdisplay == 0 && crtc_state->mode.vdisplay == 0)
		return 0;

	dcp->pq_requested = dcp_hdr_output_supported(dcp) &&
		dcp_crtc_eotf(dcp, crtc, commit) == HDMI_EOTF_SMPTE_ST2084;

	switch (dcp->fw_compat) {
	case DCP_FIRMWARE_V_12_3:
		ret = iomfb_modeset_v12_3(dcp, crtc_state);
		break;
	case DCP_FIRMWARE_V_13_5:
		ret = iomfb_modeset_v13_3(dcp, crtc_state);
		break;
	case DCP_FIRMWARE_V_14_7:
		ret = iomfb_modeset_v14_7_0(dcp, crtc_state);
		break;
	default:
		WARN_ONCE(true, "Unexpected firmware version: %u\n",
			  dcp->fw_compat);
		break;
	}

	return ret;
}

bool dcp_crtc_mode_fixup(struct drm_crtc *crtc,
			 const struct drm_display_mode *mode,
			 struct drm_display_mode *adjusted_mode)
{
	struct apple_crtc *apple_crtc = to_apple_crtc(crtc);
	struct platform_device *pdev = apple_crtc->dcp;
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	/* TODO: support synthesized modes through scaling */
	return lookup_mode(dcp, mode) != NULL;
}


void dcp_flush(struct drm_crtc *crtc, struct drm_atomic_commit *commit)
{
	struct platform_device *pdev = to_apple_crtc(crtc)->dcp;
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	if (dcp_channel_busy(&dcp->ch_cmd))
	{
		if (!dcp->ch_cmd.warned_busy) {
			dev_err(dcp->dev, "unexpected busy command channel\n");
			dcp->ch_cmd.warned_busy = true;
		}
		/* HACK: issue a delayed vblank event to avoid timeouts in
		 * drm_atomic_helper_wait_for_vblanks().
		 */
		schedule_work(&dcp->vblank_wq);
		return;
	} else if (dcp->ch_cmd.warned_busy) {
		dcp->ch_cmd.warned_busy = false;
	}

	dcp->output_edr = dcp_crtc_edr(dcp, crtc, commit);

	switch (dcp->fw_compat) {
	case DCP_FIRMWARE_V_12_3:
		iomfb_flush_v12_3(dcp, crtc, commit);
		break;
	case DCP_FIRMWARE_V_13_5:
		iomfb_flush_v13_3(dcp, crtc, commit);
		break;
	case DCP_FIRMWARE_V_14_7:
		iomfb_flush_v14_7_0(dcp, crtc, commit);
		break;
	default:
		WARN_ONCE(true, "Unexpected firmware version: %u\n", dcp->fw_compat);
		break;
	}
}

static void iomfb_start(struct apple_dcp *dcp)
{
	switch (dcp->fw_compat) {
	case DCP_FIRMWARE_V_12_3:
		iomfb_start_v12_3(dcp);
		break;
	case DCP_FIRMWARE_V_13_5:
		iomfb_start_v13_3(dcp);
		break;
	case DCP_FIRMWARE_V_14_7:
		iomfb_start_v14_7_0(dcp);
		break;
	default:
		WARN_ONCE(true, "Unexpected firmware version: %u\n", dcp->fw_compat);
		break;
	}
}

bool dcp_is_initialized(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	return dcp->active;
}

void iomfb_recv_msg(struct apple_dcp *dcp, u64 message)
{
	enum dcpep_type type = FIELD_GET(IOMFB_MESSAGE_TYPE, message);

	if (type == IOMFB_MESSAGE_TYPE_INITIALIZED)
		iomfb_start(dcp);
	else if (type == IOMFB_MESSAGE_TYPE_MSG)
		dcpep_got_msg(dcp, message);
	else
		dev_warn(dcp->dev, "Ignoring unknown message %llx\n", message);
}

int iomfb_start_rtkit(struct apple_dcp *dcp)
{
	dma_addr_t shmem_iova;
	apple_rtkit_start_ep(dcp->rtk, IOMFB_ENDPOINT);

	dcp->shmem = dma_alloc_coherent(dcp->dev, DCP_SHMEM_SIZE, &shmem_iova,
					GFP_KERNEL);

	dcp_send_message(dcp, IOMFB_ENDPOINT, dcpep_set_shmem(shmem_iova));

	return 0;
}

/* Bench (native5): A500, the AP link drained before the DCP's AP idle; 13.5 firmware only */
int iomfb_s2r_link_sleep(struct apple_dcp *dcp)
{
	if (dcp->fw_compat != DCP_FIRMWARE_V_13_5)
		return -EOPNOTSUPP;
	return iomfb_s2r_link_sleep_v13_3(dcp, false);
}

void iomfb_shutdown(struct apple_dcp *dcp)
{
	/* We're going down */
	dcp->active = false;
	dcp->valid_mode = false;

	switch (dcp->fw_compat) {
	case DCP_FIRMWARE_V_12_3:
		iomfb_shutdown_v12_3(dcp);
		break;
	case DCP_FIRMWARE_V_13_5:
		iomfb_shutdown_v13_3(dcp);
		break;
	case DCP_FIRMWARE_V_14_7:
		iomfb_shutdown_v14_7_0(dcp);
		break;
	default:
		WARN_ONCE(true, "Unexpected firmware version: %u\n", dcp->fw_compat);
		break;
	}
}
