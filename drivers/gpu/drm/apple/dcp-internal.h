// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2021 Alyssa Rosenzweig */

#ifndef __APPLE_DCP_INTERNAL_H__
#define __APPLE_DCP_INTERNAL_H__

#include <linux/backlight.h>
#include <linux/device.h>
#include <linux/ioport.h>
#include <linux/mutex.h>
#include <linux/mux/consumer.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/usb/typec_mux.h>

#include "dptxep.h"
#include "iomfb.h"
#include "iomfb_v12_3.h"
#include "iomfb_v13_3.h"
#include "iomfb_v14_7.h"
#include "epic/dpavservep.h"
#include "version_utils.h"

#define DCP_MAX_PLANES 4

struct apple_dcp;
struct apple_dcp_afkep;

struct dcpav_service_epic;

enum {
	SYSTEM_ENDPOINT = 0x20,
	TEST_ENDPOINT = 0x21,
	DCP_EXPERT_ENDPOINT = 0x22,
	DISP0_ENDPOINT = 0x23,
	DPAVSERV_ENDPOINT = 0x28,
	AV_ENDPOINT = 0x29,
	DPTX_ENDPOINT = 0x2a,
	HDCP_ENDPOINT = 0x2b,
	REMOTE_ALLOC_ENDPOINT = 0x2d,
	IOMFB_ENDPOINT = 0x37,
};

/* Temporary backing for a chunked transfer via setDCPAVPropStart/Chunk/End */
struct dcp_chunks {
	size_t length;
	void *data;
};

#define DCP_MAX_MAPPINGS (128) /* should be enough */
#define MAX_DISP_REGISTERS (7)

struct dcp_mem_descriptor {
	size_t size;
	void *buf;
	dma_addr_t dva;
	struct sg_table map;
	u64 reg;
};

/* Limit on call stack depth (arbitrary). Some nesting is required */
#define DCP_MAX_CALL_DEPTH 8

typedef void (*dcp_callback_t)(struct apple_dcp *, void *, void *);

struct dcp_channel {
	dcp_callback_t callbacks[DCP_MAX_CALL_DEPTH];
	void *cookies[DCP_MAX_CALL_DEPTH];
	void *output[DCP_MAX_CALL_DEPTH];
	u16 end[DCP_MAX_CALL_DEPTH];

	/* Current depth of the call stack. Less than DCP_MAX_CALL_DEPTH */
	u8 depth;
	/* Already warned about busy channel */
	bool warned_busy;
};

struct dcp_fb_reference {
	struct list_head head;
	struct drm_framebuffer *fb;
	u32 swap_id;
};

#define MAX_NOTCH_HEIGHT 160

struct dcp_brightness {
	struct backlight_device *bl_dev;
	u32 maximum;
	u32 dac;
	int nits;
	int scale;
	bool update;
};

struct audiosrv_data;

/** laptop/AiO integrated panel parameters from DT */
struct dcp_panel {
	/// panel width in millimeter
	int width_mm;
	/// panel height in millimeter
	int height_mm;
	/// panel has a mini-LED backlight
	bool has_mini_led;
	/// EDR headroom the panel can give above SDR white, 16.16 (ADT EDRPotentialHeadroom); 0: none
	u32 edr_headroom;
	/// peak luminance in nits (ADT LmaxProduct); 0: unknown
	u32 peak_nits;
};

struct apple_dcp_hw_data {
	u32 num_dptx_ports;
};

/* TODO: move IOMFB members to its own struct */
struct apple_dcp {
	struct device *dev;
	struct platform_device *piodma;
	struct iommu_domain *iommu_dom;
	struct apple_rtkit *rtk;
	struct apple_crtc *crtc;
	struct apple_connector *connector;
	/*
	 * A DCP with a fixed HDMI port that the display switch may also route
	 * to a Type-C port gets a DisplayPort connector for those routes;
	 * connector points at whichever of the two is in use.
	 */
	struct apple_connector *connector_fixed;
	struct apple_connector *connector_switch;

	struct apple_dcp_hw_data hw;

	/* firmware version and compatible firmware version */
	enum dcp_firmware_version fw_compat;

	/* Coprocessor control register */
	void __iomem *coproc_reg;

	/* DCP has crashed */
	bool crashed;
	/* Bench (native5): the RTKit idle at the end of the suspend ran, and its result */
	bool bench_idle_ran;
	int bench_idle_ret;
	/* An IOMFB call at the suspend timed out (A500): channel depths reset before RUN */
	bool bench_call_lost;
	/* An idle external DCP stopped by its suspend, its domains released */
	bool dcpext_stopped;
	/* its sleep stop failed after the link sleep and the AFK queue stop */
	bool dcpext_half;
	/* its HDMI converter's pwren GPIOs driven low for this sleep */
	bool hdmi_power_cut;
	/* bench crumbs, one shot after a dcpext's return: its first message, its first HPD irq */
	bool crumb_rx;
	bool crumb_hpd;

	DECLARE_BITMAP(iomfb_surfaces, DCP_MAX_PLANES);

	/************* IOMFB **************************************************
	 * everything below is mostly used inside IOMFB but it could make     *
	 * sense to keep some of the members in apple_dcp.                    *
	 **********************************************************************/

	/* clock rate request by dcp in */
	struct clk *clk;

	/* DCP shared memory */
	void *shmem;

	/* Display registers mappable to the DCP */
	struct resource *disp_registers[MAX_DISP_REGISTERS];
	unsigned int nr_disp_registers;

	struct resource disp_bw_scratch_res;
	struct resource disp_bw_doorbell_res;
	u32 disp_bw_scratch_index;
	u32 disp_bw_scratch_offset;
	u32 disp_bw_doorbell_index;
	u32 disp_bw_doorbell_offset;

	u32 index;

	/* Bitmap of memory descriptors used for mappings made by the DCP */
	DECLARE_BITMAP(memdesc_map, DCP_MAX_MAPPINGS);

	/* Indexed table of memory descriptors */
	struct dcp_mem_descriptor memdesc[DCP_MAX_MAPPINGS];

	struct dcp_channel ch_cmd, ch_oobcmd;
	struct dcp_channel ch_cb, ch_oobcb, ch_async, ch_oobasync;

	/* iomfb EP callback handlers */
	const iomfb_cb_handler *cb_handlers;

	/* Active chunked transfer. There can only be one at a time. */
	struct dcp_chunks chunks;

	/* Queued swap. Owned by the DCP to avoid per-swap memory allocation */
	union {
		struct dcp_swap_submit_req_v12_3 v12_3;
		struct dcp_swap_submit_req_v13_3 v13_3;
		struct dcp_swap_submit_req_v14_7_0 v14_7_0;
	} swap;

	/* swap id of the last completed swap */
	u32 last_swap_id;
	/*
	 * Completion times of the last swaps, for the connector's frame_rate
	 * attribute (how fast frames reach the screen, e.g. under VRR).
	 */
#define DCP_RATE_RING 256	/* one second at 240 Hz */
	spinlock_t rate_lock;
	ktime_t rate_ring[DCP_RATE_RING];
	unsigned int rate_head, rate_count;
	ktime_t swap_start;
	/* arch counter at the last accepted swap, 0 after a mode set */
	u64 swap_submit_timestamp;

	/* Current display mode */
	bool during_modeset;
	bool valid_mode;
	bool use_timestamps;
	/* adaptive sync is on at the current mode */
	bool vrr_enabled;
	/* the compositor asks a PQ signal (HDR_OUTPUT_METADATA) of the next mode set */
	bool pq_requested;
	/* the current mode scans out through the timing's PQ element */
	bool output_pq;
	/* send IOMFB parameters 3 and 6 after this mode set */
	bool hdr_params;
	/* the EDR panel shows PQ BT.2020 as EDR from this swap on */
	bool output_edr;
	/* EDR on the 13.5 panel's swaps (dcp_edr_prepare()) */
	struct {
		/* headroom of the last swap, 16.16; 0: SDR, no EDR field sent */
		u32 hm;
		/* EDR has been on since boot */
		bool used;
		/* the firmware may have lost the EDR state: resend it, ramp from 1 */
		bool resync;
		/* edr_headroom above 1.0 was last sent */
		bool headroom_sent;
		/* surface slots whose input stage has the PQ curve and BT.2020 matrix */
		u8 pq_slots;
		/* slots of a firmware that may have lost them: restate */
		u8 unknown_slots;
		/* slots to write before this swap's submit, PQ or SDR */
		u8 todo_slots;
		bool todo_pq;
		/* the next write of the chain: slot x 2 + (matrix) */
		u8 todo_pos;
		/* status of the chain's last curve write, for its matrix reply */
		u32 curve_ret;
		/*
		 * Failed writes in a row per slot, toward PQ if @tries_pq; at
		 * DCP_EDR_BLOCK_TRIES the slot joins @failed_slots and is not
		 * written again until the direction changes or a resync.
		 */
		u8 tries[SWAP_SURFACES];
		bool tries_pq;
		u8 failed_slots;
		struct dcp_set_block_dcp_req *block_req;
	} edr;
	/*
	 * The adaptive sync minimum (16.16 Hz) of a VRR timing on a panel that
	 * takes VRR_ENABLED live (dcp_vrr_live()): @on for VRR_ENABLED on (the
	 * mode's minimum), @off for off (its nominal rate), @sent the one the
	 * firmware was last given. @on is zero while not armed that way.
	 */
	struct {
		u32 on, off, sent;
	} vrr_floor;
	/* The frame's colour matrix, sent after an adaptive sync update. */
	struct iomfb_set_matrix_req vrr_matrix;
	struct dcp_set_digital_out_mode_req mode;

	/* completion for active turning true */
	struct completion start_done;

	/* Is the DCP booted? */
	bool active;

	/* eDP display without DP-HDMI conversion */
	bool main_display;

	/* clear all surfaces on init */
	bool surfaces_cleared;

	/* enable CRC calculation */
	bool crc_enabled;

	/* Modes valid for the connected display */
	struct dcp_display_mode *modes;
	unsigned int nr_modes;

	/* Attributes of the connector */
	int connector_type;

	/* Attributes of the connected display */
	int width_mm, height_mm;

	unsigned notch_height;

	/* Workqueue for sending vblank events when a dcp swap is not possible */
	struct work_struct vblank_wq;

	/* List of referenced drm_framebuffers which can be unreferenced
	 * on the next successfully completed swap.
	 */
	struct list_head swapped_out_fbs;

	struct dcp_brightness brightness;
	/* Workqueue for updating the initial brightness */
	struct work_struct bl_register_wq;
	struct mutex bl_register_mutex;
	/* Workqueue for updating the brightness */
	struct work_struct bl_update_wq;

	/* integrated panel if present */
	struct dcp_panel panel;

	struct apple_dcp_afkep *systemep;
	struct completion systemep_done;

	struct apple_dcp_afkep *ibootep;
	struct apple_dcp_afkep *dcpavservep;
	struct dcpavserv dcpavserv;

	struct apple_dcp_afkep *avep;
	struct audiosrv_data *audiosrv;

	struct apple_dcp_afkep *dptxep;

	struct dptx_port dptxport[2];

	/* debugfs entries */
	struct dentry *ep_debugfs[0x20];

	/* these fields are output port specific */
	struct phy *phy;
	/* ATC PHY of the port a tunnelled DP IN sits on (pixel clock only) */
	struct phy *tunnel_phy;
	struct mux_control *xbar;
	struct typec_mux *typec_mux;

	struct gpio_desc *hdmi_hpd;
	struct gpio_desc *hdmi_pwren;
	struct gpio_desc *dp2hdmi_pwren;

	struct mutex hpd_mutex;

	u32 dptx_phy;
	u32 dptx_die;
	/* routed by the display switch (dp_switch.c) instead of a fixed phy */
	bool dp_switch;
	/* currently driving a sink the switch handed over */
	bool switch_active;
	/* the fixed route (HDMI on dcpext0) put aside while switch_active */
	struct {
		struct phy *phy;
		struct mux_control *xbar;
		u32 dptx_phy, dptx_core, dptx_die;
	} fixed;
	/* the fixed port's crossbar route, selected at probe */
	struct mux_control *fixed_xbar;
	bool fixed_xbar_selected;
	/* DP IN of a USB4 router: no local phy, the stream is tunnelled */
	bool dptx_tunneled;
	u32 dptx_core;
	/* tunnelled: the crossbar output is selected after connectTo */
	u32 xbar_index;
	bool xbar_selected;
	int hdmi_hpd_irq;
	/* the HPD irq is enabled (dcp_hpd_irq_on), and the suspend turned it off */
	bool hdmi_hpd_irq_on;
	bool hdmi_hpd_irq_suspended;
};

void dcp_drm_crtc_page_flip(struct apple_dcp *dcp, ktime_t now);

/*
 * The DCP was powered, put to sleep or restarted: its EDR state is not
 * known; the next swap of the EDR panel restates it (dcp_edr_prepare()).
 */
static inline void dcp_edr_resync(struct apple_dcp *dcp)
{
	dcp->edr.resync = true;
	dcp->edr.unknown_slots |= dcp->edr.pq_slots;
	dcp->edr.pq_slots = 0;
	dcp->edr.failed_slots = 0;
	memset(dcp->edr.tries, 0, sizeof(dcp->edr.tries));
}

int dcp_backlight_register(struct apple_dcp *dcp);
int dcp_backlight_update(struct apple_dcp *dcp);
bool dcp_has_panel(struct apple_dcp *dcp);

/*
 * Firmware 13.5's internal panel takes VRR_ENABLED on its live mode, through
 * the adaptive sync minimum rate (IOMFBParameter 14), see dcp_vrr_update().
 * The external processors ignore a new minimum on a live mode.
 */
static inline bool dcp_vrr_live(struct apple_dcp *dcp)
{
	return dcp->fw_compat == DCP_FIRMWARE_V_13_5 && dcp->main_display &&
	       dcp_has_panel(dcp);
}

static inline bool dcp_vrr_live_armed(struct apple_dcp *dcp)
{
	return READ_ONCE(dcp->vrr_enabled) && dcp_vrr_live(dcp);
}

#define DCP_AUDIO_MAX_CHANS 15

#endif /* __APPLE_DCP_INTERNAL_H__ */
