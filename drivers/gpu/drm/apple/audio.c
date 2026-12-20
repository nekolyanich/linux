// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * DCP Audio Bits
 *
 * Copyright (C) The Asahi Linux Contributors
 *
 * TODO:
 *  - figure some nice identification of the sound card (in case
 *    there's many DCP instances)
 */

#define DEBUG

#include <linux/component.h>
#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/of.h>
#include <linux/of_dma.h>
#include <linux/of_graph.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/suspend.h>
#include <sound/dmaengine_pcm.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/initval.h>
#include <sound/control.h>
#include <sound/jack.h>
#include <drm/drm_eld.h>

#include "av.h"
#include "dcp.h"
#include "audio.h"
#include "parser.h"

/* as macOS 13 asks for; DCP answers with nothing when they do not fit */
#define DCPAUD_ELEMENTS_MAXSIZE		SZ_256K
#define DCPAUD_PRODUCTATTRS_MAXSIZE	1024

struct dcp_audio {
	struct device *dev;
	struct device *dcp_dev;
	struct device *dma_dev;
	struct device_link *dma_link;
	struct dma_chan *chan;
	struct snd_card *card;
	struct snd_jack *jack;
	struct snd_pcm_substream *substream;
	unsigned int open_cookie;
	/* Suspended for a system sleep and kept when its sink went, see dcpaud_take_kept() */
	bool kept;

	struct mutex data_lock;
	bool dcp_connected; /// dcp status keep for delayed initialization
	bool connected;
	unsigned int connection_cookie;

	struct snd_pcm_chmap_elem selected_chmap;
	struct dcp_sound_cookie selected_cookie;
	/* the stream holds a runtime PM reference, put in sync_stop */
	bool pm_held;
	void *elements;
	void *productattrs;

	struct snd_pcm_chmap *chmap_info;

	/* the sink's ELD as last announced through the "ELD" control */
	struct snd_kcontrol *eld_ctl;
	u8 eld[MAX_ELD_BYTES];
	int eld_len;
};

/*
 * SIO takes one descriptor per period from a pool of 64 that all its channels
 * share, so a stream with many small periods fails to start with -ENOMEM.
 * Leave room for both DCPs' streams at once.
 */
#define DCPAUD_MAX_PERIODS	16

/*
 * System sleep with a stream open (aurora 327c774e's legacy part, by function). The ALSA core
 * suspends an open stream at every system sleep anyway, from the PCM device's own suspend
 * (sound/core/pcm.c, do_pcm_suspend); its order against this device and the display's sink drop
 * is not checked on m2pro (rv-dpaudio, batch 14). This switch only moves that suspend earlier,
 * to this device's .prepare (before any device suspends) and its .suspend. Off by default.
 */
static bool sleep_suspend_stream;
module_param(sleep_suspend_stream, bool, 0444);
MODULE_PARM_DESC(sleep_suspend_stream, "Suspend an open DP audio stream for system sleep (SIO idle for the sleep)");

static const struct snd_pcm_hardware dcp_pcm_hw = {
	.info	 = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID |
		   SNDRV_PCM_INFO_INTERLEAVED,
	.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S20_LE |
		   SNDRV_PCM_FMTBIT_S24_LE | SNDRV_PCM_FMTBIT_S32_LE,
	.rates			= SNDRV_PCM_RATE_CONTINUOUS,
	.rate_min		= 0,
	.rate_max		= UINT_MAX,
	.channels_min		= 1,
	.channels_max		= 16,
	.buffer_bytes_max	= SIZE_MAX,
	.period_bytes_min	= 4096, /* TODO */
	.period_bytes_max	= SIZE_MAX,
	.periods_min		= 2,
	.periods_max		= DCPAUD_MAX_PERIODS,
};

static const struct snd_pcm_hardware dcp_pcm_hw_unplugged = {
	.info	 = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID |
		   SNDRV_PCM_INFO_INTERLEAVED,
	.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE |
		   SNDRV_PCM_FMTBIT_S32_LE,
	.rates			= SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_44100 |
				  SNDRV_PCM_RATE_48000,
	.rate_min		= 32000,
	.rate_max		= 48000,
	.channels_min		= 2,
	.channels_max		= 2,
	.buffer_bytes_max	= SIZE_MAX,
	.period_bytes_min	= 4096,
	.period_bytes_max	= SIZE_MAX,
	.periods_min		= 2,
	.periods_max		= DCPAUD_MAX_PERIODS,
};

static int dcpaud_read_remote_info(struct dcp_audio *dcpaud)
{
	int ret;

	ret = dcp_audiosrv_get_elements(dcpaud->dcp_dev, dcpaud->elements,
					DCPAUD_ELEMENTS_MAXSIZE);
	if (ret < 0)
		return ret;

	ret = dcp_audiosrv_get_product_attrs(dcpaud->dcp_dev, dcpaud->productattrs,
					     DCPAUD_PRODUCTATTRS_MAXSIZE);
	if (ret < 0)
		return ret;

	return 0;
}

static int dcpaud_interval_bitmask(struct snd_interval *i,
				   unsigned int mask)
{
	struct snd_interval range;
	if (!mask)
		return -EINVAL;

	snd_interval_any(&range);
	range.min = __ffs(mask);
	range.max = __fls(mask);
	return snd_interval_refine(i, &range);
}

extern const struct snd_pcm_hw_constraint_list snd_pcm_known_rates;

static void dcpaud_fill_fmt_sieve(struct snd_pcm_hw_params *params,
				  struct dcp_sound_format_mask *sieve)
{
	struct snd_interval *c = hw_param_interval(params,
				SNDRV_PCM_HW_PARAM_CHANNELS);
	struct snd_interval *r = hw_param_interval(params,
				SNDRV_PCM_HW_PARAM_RATE);
	struct snd_mask *f = hw_param_mask(params,
				SNDRV_PCM_HW_PARAM_FORMAT);
	int i;

	sieve->nchans = GENMASK(c->max, c->min);
	sieve->formats = f->bits[0] | ((u64) f->bits[1]) << 32; /* TODO: don't open-code */

	sieve->rates = 0;
	for (i = 0; i < snd_pcm_known_rates.count; i++) {
		unsigned int rate = snd_pcm_known_rates.list[i];

		if (snd_interval_test(r, rate))
			sieve->rates |= 1u << i;
	}
}

static void dcpaud_consult_elements(struct dcp_audio *dcpaud,
				    struct snd_pcm_hw_params *params,
				    struct dcp_sound_format_mask *hits)
{
	struct dcp_sound_format_mask sieve;
	struct dcp_parse_ctx elements = {
		.dcp = dev_get_drvdata(dcpaud->dcp_dev),
		.blob = dcpaud->elements + 4,
		.len = DCPAUD_ELEMENTS_MAXSIZE - 4,
		.pos = 0,
	};

	dcpaud_fill_fmt_sieve(params, &sieve);
	dev_dbg(dcpaud->dev, "elements in: %llx %x %x\n", sieve.formats, sieve.nchans, sieve.rates);
	parse_sound_constraints(&elements, &sieve, hits);
	dev_dbg(dcpaud->dev, "elements out: %llx %x %x\n", hits->formats, hits->nchans, hits->rates);
}

static int dcpaud_select_cookie(struct dcp_audio *dcpaud,
				 struct snd_pcm_hw_params *params)
{
	struct dcp_sound_format_mask sieve;
	struct dcp_parse_ctx elements = {
		.dcp = dev_get_drvdata(dcpaud->dcp_dev),
		.blob = dcpaud->elements + 4,
		.len = DCPAUD_ELEMENTS_MAXSIZE - 4,
		.pos = 0,
	};

	dcpaud_fill_fmt_sieve(params, &sieve);
	return parse_sound_mode(&elements, &sieve, &dcpaud->selected_chmap,
				&dcpaud->selected_cookie);
}

static int dcpaud_rule_channels(struct snd_pcm_hw_params *params,
                                struct snd_pcm_hw_rule *rule)
{
	struct dcp_audio *dcpaud = rule->private;
	struct snd_interval *c = hw_param_interval(params,
				SNDRV_PCM_HW_PARAM_CHANNELS);
	struct dcp_sound_format_mask hits = {0, 0, 0};

        dcpaud_consult_elements(dcpaud, params, &hits);

        return dcpaud_interval_bitmask(c, hits.nchans);
}

static int dcpaud_refine_fmt_mask(struct snd_mask *m, u64 mask)
{
	struct snd_mask mask_mask;

	if (!mask)
		return -EINVAL;
	mask_mask.bits[0] = mask;
	mask_mask.bits[1] = mask >> 32;

	return snd_mask_refine(m, &mask_mask);
}

static int dcpaud_rule_format(struct snd_pcm_hw_params *params,
                               struct snd_pcm_hw_rule *rule)
{
	struct dcp_audio *dcpaud = rule->private;
	struct snd_mask *f = hw_param_mask(params,
				SNDRV_PCM_HW_PARAM_FORMAT);
	struct dcp_sound_format_mask hits;

        dcpaud_consult_elements(dcpaud, params, &hits);

        return dcpaud_refine_fmt_mask(f, hits.formats);
}

static int dcpaud_rule_rate(struct snd_pcm_hw_params *params,
                             struct snd_pcm_hw_rule *rule)
{
	struct dcp_audio *dcpaud = rule->private;
	struct snd_interval *r = hw_param_interval(params,
				SNDRV_PCM_HW_PARAM_RATE);
	struct dcp_sound_format_mask hits;

        dcpaud_consult_elements(dcpaud, params, &hits);

        return snd_interval_rate_bits(r, hits.rates);
}

static int dcpaud_init_dma(struct dcp_audio *dcpaud)
{
	struct dma_chan *chan;
	if (dcpaud->chan)
		return 0;

	chan = of_dma_request_slave_channel(dcpaud->dev->of_node, "tx");
	/* squelch dma channel request errors, the driver will try again alter */
	if (!chan) {
		dev_warn(dcpaud->dev, "audio TX DMA channel request failed\n");
		return -ENXIO;
	} else if (chan == ERR_PTR(-EPROBE_DEFER)) {
		dev_info(dcpaud->dev, "audio TX DMA channel is not ready yet\n");
		return -ENXIO;
	} else if (IS_ERR(chan)) {
		dev_warn(dcpaud->dev, "audio TX DMA channel request failed: %ld\n", PTR_ERR(chan));
		return PTR_ERR(chan);
	}
	dcpaud->chan = chan;

	snd_pcm_set_managed_buffer(dcpaud->substream, SNDRV_DMA_TYPE_DEV_IRAM,
				   dcpaud->chan->device->dev, 1024 * 1024,
				   SIZE_MAX);

	return 0;
}

static int dcp_pcm_open(struct snd_pcm_substream *substream)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	struct snd_dmaengine_dai_dma_data dma_data = {
		.flags = SND_DMAENGINE_PCM_DAI_FLAG_PACK,
	};
	struct snd_pcm_hardware hw;
	bool connected;
	int ret;

	mutex_lock(&dcpaud->data_lock);
	ret = dcpaud_init_dma(dcpaud);
	if (ret < 0) {
		mutex_unlock(&dcpaud->data_lock);
		return ret;
	}

	/*
	 * Open without a sink too, as HDA HDMI does: DCP drops the sink for a
	 * few seconds while it restarts its AV interfaces, and PipeWire's
	 * probe then dropped the card's profiles for good. A stream opened
	 * while the sink is away belongs to its next connection; it starts
	 * only on a live connection (trigger START).
	 */
	connected = dcpaud->connected;
	dcpaud->open_cookie = dcpaud->connection_cookie + !connected;
	mutex_unlock(&dcpaud->data_lock);

	if (connected) {
		ret = dcpaud_read_remote_info(dcpaud);
		if (ret < 0) {
			dev_dbg(dcpaud->dev, "no remote info: %d\n", ret);
			connected = false;
		}
	}

	/*
	 * Without a sink there are no elements to derive constraints from: offer
	 * plain stereo, as HDA HDMI does (aurora's dcp_pcm_hw_unplugged). PipeWire
	 * probes the PCM once as the card appears and drops its UCM profile for
	 * good if no configuration fits, so a display routed to this DCP later
	 * had no port. The stream starts only on a live connection (trigger).
	 */
	if (!connected) {
		hw = dcp_pcm_hw_unplugged;
		goto refine;
	}

	snd_pcm_hw_rule_add(substream->runtime, 0, SNDRV_PCM_HW_PARAM_FORMAT,
			    dcpaud_rule_format, dcpaud,
			    SNDRV_PCM_HW_PARAM_CHANNELS, SNDRV_PCM_HW_PARAM_RATE, -1);
	snd_pcm_hw_rule_add(substream->runtime, 0, SNDRV_PCM_HW_PARAM_CHANNELS,
			    dcpaud_rule_channels, dcpaud,
			    SNDRV_PCM_HW_PARAM_FORMAT, SNDRV_PCM_HW_PARAM_RATE, -1);
	snd_pcm_hw_rule_add(substream->runtime, 0, SNDRV_PCM_HW_PARAM_RATE,
			    dcpaud_rule_rate, dcpaud,
			    SNDRV_PCM_HW_PARAM_FORMAT, SNDRV_PCM_HW_PARAM_CHANNELS, -1);

	hw = dcp_pcm_hw;
refine:
	hw.info = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID |
			  SNDRV_PCM_INFO_INTERLEAVED;
	hw.periods_min = 2;
	hw.periods_max = DCPAUD_MAX_PERIODS;
	hw.period_bytes_min = 256;
	hw.period_bytes_max = SIZE_MAX; // TODO dma_get_max_seg_size(dma_dev);
	hw.buffer_bytes_max = SIZE_MAX;
	hw.fifo_size = 16;
	ret = snd_dmaengine_pcm_refine_runtime_hwparams(substream, &dma_data,
							&hw, dcpaud->chan);
	if (ret)
		return ret;
	substream->runtime->hw = hw;

	return snd_dmaengine_pcm_open(substream, dcpaud->chan);
}

static int dcp_pcm_close(struct snd_pcm_substream *substream)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	dcpaud->selected_chmap.channels = 0;
	WRITE_ONCE(dcpaud->kept, false);

	return snd_dmaengine_pcm_close(substream);
}

static int dcpaud_connection_up(struct dcp_audio *dcpaud)
{
	bool ret;
	mutex_lock(&dcpaud->data_lock);
	ret = dcpaud->connected &&
	      dcpaud->open_cookie == dcpaud->connection_cookie;
	mutex_unlock(&dcpaud->data_lock);
	return ret;
}

/*
 * A stream suspended for a system sleep is kept when the display drops its sink for the sleep
 * (dcpaud_report_hotplug()), and goes on with the sink connected after the wake (aurora 327c774e,
 * by function on our cookies). Live on every sleep, with or without sleep_suspend_stream: the
 * ALSA core suspends open streams itself (rv-dpaudio, batch 14: accepted as the fix for the
 * DISCONNECTED stream after a wake). Its next hw_params or prepare reads that sink's elements and
 * takes its connection; a prepare (userspace recovering the suspended stream) selects the
 * stream's element anew from its parameters. Without a sink, or with one that does not take the
 * stream's format, the stream fails and userspace opens a new one: a prepare before the sink is
 * back gets -ENXIO, and PipeWire reopens. The connection cookie is read here and stored after
 * the elements are read, outside the lock: a sink drop in between leaves the stream on the old
 * cookie, which the next START refuses (-ENXIO).
 */
static int dcpaud_take_kept(struct dcp_audio *dcpaud, struct snd_pcm_runtime *runtime)
{
	struct snd_pcm_hw_params params = { };
	struct snd_interval *i;
	unsigned int cookie;
	int ret;

	if (!READ_ONCE(dcpaud->kept))
		return 0;
	scoped_guard(mutex, &dcpaud->data_lock) {
		if (!dcpaud->connected)
			return -ENXIO;
		cookie = dcpaud->connection_cookie;
	}
	ret = dcpaud_read_remote_info(dcpaud);
	if (ret < 0)
		return ret;
	if (runtime) {
		snd_mask_set_format(hw_param_mask(&params, SNDRV_PCM_HW_PARAM_FORMAT),
				    runtime->format);
		i = hw_param_interval(&params, SNDRV_PCM_HW_PARAM_CHANNELS);
		i->min = i->max = runtime->channels;
		i = hw_param_interval(&params, SNDRV_PCM_HW_PARAM_RATE);
		i->min = i->max = runtime->rate;
		ret = dcpaud_select_cookie(dcpaud, &params);
		if (ret <= 0)
			return ret ? ret : -EINVAL;
	}
	scoped_guard(mutex, &dcpaud->data_lock)
		dcpaud->open_cookie = cookie;
	WRITE_ONCE(dcpaud->kept, false);
	dev_dbg(dcpaud->dev, "suspended stream goes on with the sink connected now\n");
	return 0;
}

static int dcp_pcm_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	struct dma_slave_config slave_config;
	struct dma_chan *chan = snd_dmaengine_pcm_get_chan(substream);
	int ret;

	ret = dcpaud_take_kept(dcpaud, NULL);
	if (ret)
		return ret;

	/* without the sink nothing to pick the element from (see open) */
	if (dcpaud_connection_up(dcpaud)) {
		ret = dcpaud_select_cookie(dcpaud, params);
		if (ret < 0)
			return ret;
		if (!ret)
			return -EINVAL;
	}

	memset(&slave_config, 0, sizeof(slave_config));
	ret = snd_hwparams_to_dma_slave_config(substream, params, &slave_config);
	dev_info(dcpaud->dev, "snd_hwparams_to_dma_slave_config: %d\n", ret);
	if (ret < 0)
		return ret;

	slave_config.direction = DMA_MEM_TO_DEV;
	/*
	 * The data entry from the DMA controller to the DPA peripheral
	 * is 32-bit wide no matter the actual sample size.
	 */
	slave_config.dst_addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES;

	ret = dmaengine_slave_config(chan, &slave_config);
	dev_info(dcpaud->dev, "dmaengine_slave_config: %d\n", ret);
	return ret;
}

static int dcp_pcm_hw_free(struct snd_pcm_substream *substream)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;

	if (!dcpaud_connection_up(dcpaud))
		return 0;

	return dcp_audiosrv_unprepare(dcpaud->dcp_dev);
}

static int dcp_pcm_prepare(struct snd_pcm_substream *substream)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	int ret;

	ret = dcpaud_take_kept(dcpaud, substream->runtime);
	if (ret)
		return ret;

	/* without the sink there is nothing to prepare (see open) */
	if (!dcpaud_connection_up(dcpaud))
		return 0;

	return dcp_audiosrv_prepare(dcpaud->dcp_dev,
				    &dcpaud->selected_cookie);
}

static int dcp_pcm_trigger(struct snd_pcm_substream *substream, int cmd)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	int ret;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		if (!dcpaud_connection_up(dcpaud))
			return -ENXIO;

		/*
		 * A failed START is undone with a STOP and then sync_stop, which
		 * puts the reference, whether or not START got it.
		 */
		if (!dcpaud->pm_held) {
			WARN_ON(pm_runtime_get_sync(dcpaud->dev) < 0);
			dcpaud->pm_held = true;
		}
		ret = dcp_audiosrv_startlink(dcpaud->dcp_dev,
					     &dcpaud->selected_cookie);
		if (ret < 0)
			return ret;
		break;

	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		break;

	default:
		return -EINVAL;
	}

	/*
	 * A suspended stream's DMA ends, as on STOP: a paused SIO channel stays busy, and the SIO
	 * firmware stops in the sleep. SUSPEND comes from snd_pcm_suspend_all() at every system
	 * sleep (the ALSA core's, or sleep_suspend_stream's earlier one). With no PAUSE in the
	 * PCM's info, dmaengine terminated the DMA on SUSPEND before this too.
	 */
	ret = snd_dmaengine_pcm_trigger(substream, cmd == SNDRV_PCM_TRIGGER_SUSPEND ?
					SNDRV_PCM_TRIGGER_STOP : cmd);
	if (ret < 0)
		return ret;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		break;

	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		/* the runtime PM reference goes in sync_stop */
		ret = dcp_audiosrv_stoplink(dcpaud->dcp_dev);
		if (ret < 0)
			return ret;
		break;
	}

	return 0;
}

/*
 * After a STOP or SUSPEND, outside the stream lock. The DMA terminate is
 * asynchronous: putting the runtime PM reference in trigger STOP powered
 * the DPA's domain (ps_dpa*) down while SIO still ran DMA towards it, and
 * SIO crashed ("Shim DMA unavailable", the TERMINATE timing out after
 * it). Wait for the terminate first.
 */
static int dcp_pcm_sync_stop(struct snd_pcm_substream *substream)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	bool held;

	snd_dmaengine_pcm_sync_stop(substream);

	/* START sets it under the stream lock */
	snd_pcm_stream_lock_irq(substream);
	held = dcpaud->pm_held;
	dcpaud->pm_held = false;
	snd_pcm_stream_unlock_irq(substream);

	if (held) {
		pm_runtime_mark_last_busy(dcpaud->dev);
		__pm_runtime_put_autosuspend(dcpaud->dev);
	}

	return 0;
}

struct snd_pcm_ops dcp_playback_ops = {
	.open = dcp_pcm_open,
	.close = dcp_pcm_close,
	.hw_params = dcp_pcm_hw_params,
	.hw_free = dcp_pcm_hw_free,
	.prepare = dcp_pcm_prepare,
	.trigger = dcp_pcm_trigger,
	.sync_stop = dcp_pcm_sync_stop,
	.pointer = snd_dmaengine_pcm_pointer,
};

// Transitional workaround: for the chmap control TLV, advertise options
// copied from hdmi-codec.c
#include "hdmi-codec-chmap.h"

static int dcpaud_chmap_ctl_get(struct snd_kcontrol *kcontrol,
			        struct snd_ctl_elem_value *ucontrol)
{
	struct snd_pcm_chmap *info = snd_kcontrol_chip(kcontrol);
	struct dcp_audio *dcpaud = info->private_data;
	unsigned int i;

	for (i = 0; i < info->max_channels; i++)
		ucontrol->value.integer.value[i] = \
				(i < dcpaud->selected_chmap.channels) ?
				dcpaud->selected_chmap.map[i] : SNDRV_CHMAP_UNKNOWN;

	return 0;
}


static int dcpaud_create_chmap_ctl(struct dcp_audio *dcpaud)
{
	struct snd_pcm *pcm = dcpaud->substream->pcm;
	struct snd_pcm_chmap *chmap_info;
	int ret;

	ret = snd_pcm_add_chmap_ctls(pcm, SNDRV_PCM_STREAM_PLAYBACK, NULL,
				     dcp_pcm_hw.channels_max, 0, &chmap_info);
	if (ret < 0)
		return ret;

	chmap_info->kctl->get = dcpaud_chmap_ctl_get;
	chmap_info->chmap = hdmi_codec_8ch_chmaps;
	chmap_info->private_data = dcpaud;

	return 0;
}

static int dcpaud_create_pcm(struct dcp_audio *dcpaud)
{
	struct snd_card *card = dcpaud->card;
	struct snd_pcm *pcm;
	int ret;

#define NUM_PLAYBACK 1
#define NUM_CAPTURE 0

	ret = snd_pcm_new(card, card->shortname, 0, NUM_PLAYBACK, NUM_CAPTURE, &pcm);
	if (ret)
		return ret;

	snd_pcm_set_ops(pcm, SNDRV_PCM_STREAM_PLAYBACK, &dcp_playback_ops);
	dcpaud->substream = pcm->streams[SNDRV_PCM_STREAM_PLAYBACK].substream;
	pcm->nonatomic = true;
	pcm->private_data = dcpaud;
	strscpy(pcm->name, card->shortname, sizeof(pcm->name));

	return 0;
}

/* reread the sink's ELD and tell userspace if it changed */
static void dcpaud_update_eld(struct dcp_audio *dcpaud)
{
	u8 eld[MAX_ELD_BYTES];
	int len = 0;
	bool changed;

	if (!dcpaud->eld_ctl)
		return;
	if (dcpaud->connected)
		len = dcp_get_eld(dcpaud->dcp_dev, eld, sizeof(eld));

	mutex_lock(&dcpaud->data_lock);
	changed = len != dcpaud->eld_len || memcmp(eld, dcpaud->eld, len);
	if (changed) {
		memcpy(dcpaud->eld, eld, len);
		dcpaud->eld_len = len;
	}
	mutex_unlock(&dcpaud->data_lock);

	if (changed)
		snd_ctl_notify(dcpaud->card, SNDRV_CTL_EVENT_MASK_VALUE |
			       SNDRV_CTL_EVENT_MASK_INFO, &dcpaud->eld_ctl->id);
}

/* the DCP side has a new ELD for the current sink (its EDID was read) */
void dcpaud_eld_changed(struct platform_device *pdev)
{
	dcpaud_update_eld(platform_get_drvdata(pdev));
}

static int dcpaud_eld_info(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_info *uinfo)
{
	struct dcp_audio *dcpaud = snd_kcontrol_chip(kcontrol);

	uinfo->type = SNDRV_CTL_ELEM_TYPE_BYTES;
	mutex_lock(&dcpaud->data_lock);
	uinfo->count = dcpaud->eld_len;
	mutex_unlock(&dcpaud->data_lock);

	return 0;
}

static int dcpaud_eld_get(struct snd_kcontrol *kcontrol,
			  struct snd_ctl_elem_value *ucontrol)
{
	struct dcp_audio *dcpaud = snd_kcontrol_chip(kcontrol);

	mutex_lock(&dcpaud->data_lock);
	memset(ucontrol->value.bytes.data, 0, sizeof(ucontrol->value.bytes.data));
	memcpy(ucontrol->value.bytes.data, dcpaud->eld, dcpaud->eld_len);
	mutex_unlock(&dcpaud->data_lock);

	return 0;
}

static const struct snd_kcontrol_new dcpaud_eld_ctl = {
	.access = SNDRV_CTL_ELEM_ACCESS_READ | SNDRV_CTL_ELEM_ACCESS_VOLATILE,
	.iface = SNDRV_CTL_ELEM_IFACE_PCM,
	.name = "ELD",
	.info = dcpaud_eld_info,
	.get = dcpaud_eld_get,
};

static int dcpaud_create_eld_ctl(struct dcp_audio *dcpaud)
{
	struct snd_kcontrol *kctl;
	int ret;

	kctl = snd_ctl_new1(&dcpaud_eld_ctl, dcpaud);
	if (!kctl)
		return -ENOMEM;
	/* the playback PCM's device number, as HDMI codecs do */
	kctl->id.device = 0;

	ret = snd_ctl_add(dcpaud->card, kctl);
	if (ret)
		return ret;

	dcpaud->eld_ctl = kctl;
	return 0;
}

/* expects to be called with data_lock locked and unlocks it */
static void dcpaud_report_hotplug(struct dcp_audio *dcpaud, bool connected)
{
	struct snd_pcm_substream *substream = dcpaud->substream;

	if (!dcpaud->card || dcpaud->connected == connected) {
		mutex_unlock(&dcpaud->data_lock);
		return;
	}

	dcpaud->connected = connected;
	if (connected)
		dcpaud->connection_cookie++;
	mutex_unlock(&dcpaud->data_lock);

	snd_jack_report(dcpaud->jack, connected ? SND_JACK_AVOUT : 0);
	dcpaud_update_eld(dcpaud);

	if (!connected) {
		snd_pcm_stream_lock(substream);
		/*
		 * One suspended for a system sleep is kept: the display drops its sink for the
		 * sleep, and the stream goes on with the sink connected after the wake, see
		 * dcpaud_take_kept(). The ALSA core suspends open streams at every sleep, so this
		 * is live by default, provided its suspend runs before the sink drop.
		 */
		if (substream->runtime && substream->runtime->state == SNDRV_PCM_STATE_SUSPENDED)
			WRITE_ONCE(dcpaud->kept, true);
		else if (substream->runtime)
			snd_pcm_stop(substream, SNDRV_PCM_STATE_DISCONNECTED);
		snd_pcm_stream_unlock(substream);
	}
}

static int dcpaud_create_jack(struct dcp_audio *dcpaud)
{
	struct snd_card *card = dcpaud->card;

	/* "HDMI/DP,pcm=N", the name alsa-ucm and PipeWire look for */
	return snd_jack_new(card, "HDMI/DP,pcm=0", SND_JACK_AVOUT,
			    &dcpaud->jack, true, false);
}

static void dcpaud_set_card_names(struct dcp_audio *dcpaud)
{
	struct snd_card *card = dcpaud->card;
	int id = of_alias_get_id(dcpaud->dcp_dev->of_node, "dcpext");

	strscpy(card->driver, "apple_dcp", sizeof(card->driver));
	/*
	 * One card per DCP, and the display switch moves sinks between them: name
	 * each after its DCP, in the short name too, which is what sound servers
	 * show next to the output.
	 */
	if (id >= 0) {
		snprintf(card->shortname, sizeof(card->shortname), "Apple dcpext%d", id);
		snprintf(card->longname, sizeof(card->longname),
			 "Apple DisplayPort (dcpext%d)", id);
	} else {
		strscpy(card->shortname, "Apple DisplayPort", sizeof(card->shortname));
		strscpy(card->longname, "Apple DisplayPort", sizeof(card->longname));
	}
}

#ifdef CONFIG_SND_DEBUG
static void dcpaud_expose_debugfs_blob(struct dcp_audio *dcpaud, const char *name, void *base, size_t size)
{
	struct debugfs_blob_wrapper *wrapper;
	wrapper = devm_kzalloc(dcpaud->dev, sizeof(*wrapper), GFP_KERNEL);
	if (!wrapper)
		return;
	wrapper->data = base;
	wrapper->size = size;
	debugfs_create_blob(name, 0600, dcpaud->card->debugfs_root, wrapper);
}
#else
static void dcpaud_expose_debugfs_blob(struct dcp_audio *dcpaud, const char *name, void *base, size_t size) {}
#endif

extern bool hdmi_audio;

static int dcpaud_init_snd_card(struct dcp_audio *dcpaud)
{
	int ret;
	if (!hdmi_audio)
		return -ENODEV;


	ret = snd_card_new(dcpaud->dev, SNDRV_DEFAULT_IDX1, SNDRV_DEFAULT_STR1,
			   THIS_MODULE, 0, &dcpaud->card);
	if (ret)
		return ret;

	dcpaud_set_card_names(dcpaud);

	ret = dcpaud_create_pcm(dcpaud);
	if (ret)
		goto err_free_card;

	ret = dcpaud_create_chmap_ctl(dcpaud);
	if (ret)
		goto err_free_card;

	ret = dcpaud_create_jack(dcpaud);
	if (ret)
		goto err_free_card;

	ret = dcpaud_create_eld_ctl(dcpaud);
	if (ret)
		goto err_free_card;

	ret = snd_card_register(dcpaud->card);
	if (ret)
		goto err_free_card;

	return 0;
err_free_card:
	dev_warn(dcpaud->dev, "Failed to initialize sound card: %d\n", ret);
	snd_card_free(dcpaud->card);
	dcpaud->card = NULL;
	return ret;
}

void dcpaud_connect(struct platform_device *pdev, bool connected)
{
	struct dcp_audio *dcpaud = platform_get_drvdata(pdev);

	mutex_lock(&dcpaud->data_lock);

	dcpaud_report_hotplug(dcpaud, connected);
}

void dcpaud_disconnect(struct platform_device *pdev)
{
	struct dcp_audio *dcpaud = platform_get_drvdata(pdev);

	mutex_lock(&dcpaud->data_lock);

	dcpaud_report_hotplug(dcpaud, false);
}

static int dcpaud_comp_bind(struct device *dev, struct device *main, void *data)
{
	struct dcp_audio *dcpaud = dev_get_drvdata(dev);
	struct device_node *endpoint, *dcp_node = NULL;
	struct platform_device *dcp_pdev, *dma_pdev;
	struct of_phandle_args dma_spec;
	int index;
	int ret;

	pm_runtime_get_noresume(dev);
	pm_runtime_set_active(dev);

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to enable runtime PM: %d\n", ret);

	/* find linked DCP instance */
	endpoint = of_graph_get_endpoint_by_regs(dev->of_node, 0, 0);
	if (endpoint) {
		dcp_node = of_graph_get_remote_port_parent(endpoint);
		of_node_put(endpoint);
	}
	if (!dcp_node || !of_device_is_available(dcp_node)) {
		of_node_put(dcp_node);
		dev_info(dev, "No audio support\n");
		goto rpm_put;
	}

	index = of_property_match_string(dev->of_node, "dma-names", "tx");
	if (index < 0) {
		dev_err(dev, "No dma-names property\n");
		goto rpm_put;
	}

	if (of_parse_phandle_with_args(dev->of_node, "dmas", "#dma-cells", index,
				       &dma_spec) || !dma_spec.np) {
		dev_err(dev, "Failed to parse dmas property\n");
		goto rpm_put;
	}

	dcp_pdev = of_find_device_by_node(dcp_node);
	of_node_put(dcp_node);
	if (!dcp_pdev) {
		dev_info(dev, "No DP/HDMI audio device, dcp not ready\n");
		goto rpm_put;
	}
	dcpaud->dcp_dev = &dcp_pdev->dev;

	dma_pdev = of_find_device_by_node(dma_spec.np);
	of_node_put(dma_spec.np);
	if (!dma_pdev) {
		dev_info(dev, "No DMA device\n");
		goto rpm_put;
	}
	dcpaud->dma_dev = &dma_pdev->dev;

	dcpaud->dma_link = device_link_add(dev, dcpaud->dma_dev,
					   DL_FLAG_PM_RUNTIME |
					   DL_FLAG_RPM_ACTIVE |
					   DL_FLAG_STATELESS);

	/* ignore errors to prevent audio issues affecting the display side */
	ret = dcpaud_init_snd_card(dcpaud);

	if (!ret) {
		dcpaud_expose_debugfs_blob(dcpaud, "selected_cookie", &dcpaud->selected_cookie,
					sizeof(dcpaud->selected_cookie));
		dcpaud_expose_debugfs_blob(dcpaud, "elements", dcpaud->elements,
					DCPAUD_ELEMENTS_MAXSIZE);
		dcpaud_expose_debugfs_blob(dcpaud, "product_attrs", dcpaud->productattrs,
					DCPAUD_PRODUCTATTRS_MAXSIZE);
	}

rpm_put:
	pm_runtime_put(dev);

	return 0;
}

static void dcpaud_comp_unbind(struct device *dev, struct device *main,
			       void *data)
{
	struct dcp_audio *dcpaud = dev_get_drvdata(dev);

	/* snd_card_free_when_closed() checks for NULL */
	snd_card_free_when_closed(dcpaud->card);

	if (dcpaud->dma_link)
		device_link_del(dcpaud->dma_link);
}

static const struct component_ops dcpaud_comp_ops = {
	.bind	= dcpaud_comp_bind,
	.unbind	= dcpaud_comp_unbind,
};

static void dcpaud_free_elements(void *elements)
{
	kvfree(elements);
}

static int dcpaud_probe(struct platform_device *pdev)
{
	struct dcp_audio *dcpaud;
	int ret;

	dcpaud = devm_kzalloc(&pdev->dev, sizeof(*dcpaud), GFP_KERNEL);
	if (!dcpaud)
		return -ENOMEM;

	dcpaud->elements = kvzalloc(DCPAUD_ELEMENTS_MAXSIZE, GFP_KERNEL);
	if (!dcpaud->elements)
		return -ENOMEM;
	ret = devm_add_action_or_reset(&pdev->dev, dcpaud_free_elements,
				       dcpaud->elements);
	if (ret)
		return ret;

	dcpaud->productattrs = devm_kzalloc(&pdev->dev, DCPAUD_PRODUCTATTRS_MAXSIZE,
					    GFP_KERNEL);
	if (!dcpaud->productattrs)
		return -ENOMEM;

	dcpaud->dev = &pdev->dev;
	mutex_init(&dcpaud->data_lock);
	platform_set_drvdata(pdev, dcpaud);

	return component_add(&pdev->dev, &dcpaud_comp_ops);
}

static void dcpaud_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &dcpaud_comp_ops);
}

static void dcpaud_shutdown(struct platform_device *pdev)
{
	component_del(&pdev->dev, &dcpaud_comp_ops);
}

static __maybe_unused int dcpaud_suspend(struct device *dev)
{
	/*
	 * Using snd_power_change_state() does not work since the sound card
	 * is what resumes runtime PM.
	 */

	return 0;
}

static __maybe_unused int dcpaud_resume(struct device *dev)
{
	return 0;
}

/*
 * With sleep_suspend_stream, a system sleep suspends an open stream: the PCM core triggers
 * SUSPEND, which ends its DMA, then sync_stop, which drains it, stops the link and puts the
 * runtime PM reference (the PM order of bd3ad17e holds). At the sleep's prepare, before any
 * device suspends, and again at .suspend. The PCM doesn't claim SNDRV_PCM_INFO_RESUME (it never
 * did here), so userspace prepares the stream again after the wake.
 */
static void dcpaud_sleep_quiesce(struct dcp_audio *dcpaud)
{
	if (!sleep_suspend_stream || !dcpaud || !dcpaud->substream)
		return;
	snd_pcm_suspend_all(dcpaud->substream->pcm);
}

static __maybe_unused int dcpaud_pm_prepare(struct device *dev)
{
	dcpaud_sleep_quiesce(dev_get_drvdata(dev));
	return 0;
}

static __maybe_unused int dcpaud_system_suspend(struct device *dev)
{
	dcpaud_sleep_quiesce(dev_get_drvdata(dev));
	return pm_runtime_force_suspend(dev);
}

/* As DEFINE_RUNTIME_DEV_PM_OPS, with the stream's suspend in front of the force suspend */
static const struct dev_pm_ops dcpaud_pm_ops = {
	.prepare = pm_sleep_ptr(dcpaud_pm_prepare),
	SYSTEM_SLEEP_PM_OPS(dcpaud_system_suspend, pm_runtime_force_resume)
	RUNTIME_PM_OPS(dcpaud_suspend, dcpaud_resume, NULL)
};

static const struct of_device_id dcpaud_of_match[] = {
	{ .compatible = "apple,dpaudio" },
	{}
};

static struct platform_driver dcpaud_driver = {
	.driver = {
		.name = "dcp-dp-audio",
		.of_match_table	= dcpaud_of_match,
		.pm		= pm_ptr(&dcpaud_pm_ops),
	},
	.probe		= dcpaud_probe,
	.remove		= dcpaud_remove,
	.shutdown	= dcpaud_shutdown,
};

void __init dcp_audio_register(void)
{
        platform_driver_register(&dcpaud_driver);
}

void __exit dcp_audio_unregister(void)
{
        platform_driver_unregister(&dcpaud_driver);
}

