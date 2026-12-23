// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple SoC PMP power state reporting driver
 *
 * Copyright The Asahi Linux Contributors
 */

#include <asm/arch_timer.h>
#include <clocksource/arm_arch_timer.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/cpuhotplug.h>
#include <linux/devm-helpers.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/kernel_stat.h>
#include <linux/kstrtox.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/ratelimit.h>
#include <linux/reboot.h>
#include <linux/slab.h>
#include <linux/soc/apple/pmp-report.h>
#include <linux/suspend.h>
#include <linux/sysfs.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include "pmp-agx-busy.h"
#include "pmp-floor-gov.h"

#define PMP_REPORT_READY 0x1

/*
 * @floor_ordered_slots, @floor_all_clients, @floor_confirm, @floor_through_sleep_entry: the CPU
 * memory floor (pmp-floor.c, from aurora), as aurora's per-SoC offsets set them.
 */
struct apple_pmp_report_offsets {
	u32 tgt_read;
	u32 tgt_write;
	u32 actual;
	u32 status;
	bool floor_ordered_slots;
	bool floor_all_clients;
	bool floor_confirm;
	bool floor_through_sleep_entry;
};

struct pmp_floor;

/* A CPU's deferrable sampler while nothing is raised, see pmp_floor_queue(). */
struct pmp_floor_idle {
	struct delayed_work work;
	struct pmp_floor *f;
};

struct apple_pmp_report {
	struct device *dev;
	const struct apple_pmp_report_offsets *offsets;
	void __iomem *base;
	spinlock_t lock;
	/* the entries, for the resume (lock) */
	struct list_head entries;
	/* CPU memory-floor owner (apple,cpu-memory-floor), else NULL */
	struct pmp_floor *floor;
	/* soc-device "AGX"'s request bit (-1: none); agx_lock covers the mode, agx_req and the writes */
	struct mutex agx_lock;
	int agx_bit;
	bool agx_req;
	enum { AGX_MODE_OFF, AGX_MODE_AUTO, AGX_MODE_ON } agx_mode;
	/* the auto mode's vote: GPU activity edges (vote_lock, any context), decided in vote_work */
	spinlock_t vote_lock;
	unsigned int inflight;
	u64 busy_ns, edge_ns, win_ns;
	u64 last_above_ns, resume_ns;
	unsigned int last_pct;
	bool vote_suspended;
	struct delayed_work vote_work;
	u64 raises, drops, reasserts, failed;
};

/*
 * Aurora's floor asks apple_sleep whether the PMS SRAM came back from a sleep; only its T6030
 * provider ever says no (a PMS_SRAM power state that timed out at the wake). Our sleep-seq
 * brings PMS_SRAM back before resume_noirq, which reads the report already, and the floor
 * touches the report only from process context (its .suspend/.resume and freezable work):
 * always true here, as aurora's is on T602x.
 */
static inline bool apple_sleep_pmp_sram_ok(void)
{
	return true;
}

static bool apple_pmp_report_fw_valid(const struct apple_pmp_report *rep)
{
	return apple_sleep_pmp_sram_ok();
}

/*
 * Request @id on or off under the report lock; then, unless @no_ack or the PMP isn't READY,
 * wait for its acknowledgement. The CPU memory floor's PS requests (aurora's signature).
 */
static int apple_pmp_report_set_state(struct apple_pmp_report *rep, u32 id,
				      bool enable, bool no_ack)
{
	u64 bit_val = BIT_ULL(id), val;
	unsigned long flags;

	if (id >= 64)
		return -EINVAL;
	spin_lock_irqsave(&rep->lock, flags);
	val = readq(rep->base + rep->offsets->tgt_read) & ~bit_val;
	if (enable)
		val |= bit_val;
	writeq(val, rep->base + rep->offsets->tgt_write);
	spin_unlock_irqrestore(&rep->lock, flags);
	if (no_ack || !(readq(rep->base + rep->offsets->status) & PMP_REPORT_READY))
		return 0;
	return readq_poll_timeout_atomic(rep->base + rep->offsets->actual, val,
					 !!(val & bit_val) == !!enable, 100, 50000);
}

#include "pmp-floor.c"

/*
 * soc-device "AGX"'s PS request (position 10 of the ADT's iop-pmp-nub soc-device table on T602x, so report bit 10).
 * Aurora found on t6001 that with the AGX request clear the PMP keeps memory at its idle floor under GPU load
 * (895c1acc, Joshua Warren: 241 vs 368 GB/s); on m2pro clpeak reads 153 vs 184 GB/s (Tanabota pmp-floor-port.md).
 * agx_request (sysfs on the report device) is the mode: 0 (off, the default), 1 (on, held), auto (the vote below).
 * A system sleep drops it at .suspend; the resume sets it again for 1, and auto waits for GPU activity.
 *
 * auto: modelled on aurora 895c1acc's t6001 activity vote, which raises on any GPU operation in flight and drops
 * 250 ms after the last one. That holds the request through light work too (60 Hz compositing never leaves a 250 ms
 * gap), where the bandwidth buys nothing and the watts may cost, so here the busy time is integrated per window:
 * raise when a window is busy at least agx_vote_pct percent (0: any activity, aurora's behaviour), drop when no
 * window has been for agx_vote_idle_ms. Raises follow GPU operations, so an idle or powered-off GPU holds no vote
 * beyond the idle time. Not checked against macOS (whether and when it sets report bit 10 under a Metal load).
 */
#define AGX_VOTE_WINDOW_MS 50
/* After a resume, drm/asahi's s2r may set and withdraw the bit itself (its warm restart, the AGX blip) */
#define AGX_VOTE_RESUME_GRACE_NS (2000ULL * NSEC_PER_MSEC)

static unsigned int agx_vote_pct_param = 50;
module_param_named(agx_vote_pct, agx_vote_pct_param, uint, 0644);
MODULE_PARM_DESC(agx_vote_pct, "agx_request auto: raise at this GPU busy percent per 50 ms window (0: any activity)");
static unsigned int agx_vote_idle_ms_param = 250;
module_param_named(agx_vote_idle_ms, agx_vote_idle_ms_param, uint, 0644);
MODULE_PARM_DESC(agx_vote_idle_ms, "agx_request auto: drop after this many ms without a busy window");
/* The mode at probe, so a boot line (a native bench run, NixOS kernelParams) can pick it without a sysfs write */
static unsigned int agx_request_init;
module_param(agx_request_init, uint, 0444);
MODULE_PARM_DESC(agx_request_init, "agx_request at probe: 0 off (default), 1 on, 2 auto");

static int apple_pmp_report_agx_lookup(struct apple_pmp_report *rep)
{
	static const char want[8] = "AGX";
	struct device_node *pmp;
	const u8 *table;
	int len, i, bit = -ENODEV;

	pmp = of_parse_phandle(rep->dev->of_node, "apple,pmp-tables", 0);
	if (!pmp)
		return -ENODEV;
	table = of_get_property(pmp, "apple,tunable-soc-device", &len);
	if (table && len > 0 && !(len % PMP_FLOOR_REC_SIZE)) {
		for (i = 0; i < len / PMP_FLOOR_REC_SIZE; i++) {
			if (!memcmp(table + i * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME,
				    want, sizeof(want))) {
				bit = i;
				break;
			}
		}
	}
	of_node_put(pmp);
	return bit;
}

static int apple_pmp_report_agx_write(struct apple_pmp_report *rep, bool on)
{
	int ret = apple_pmp_report_set_state(rep, rep->agx_bit, on, false);

	if (ret)
		dev_warn(rep->dev, "AGX request bit %d %s not acknowledged (%d)\n", rep->agx_bit,
			 on ? "set" : "clear", ret);
	return ret;
}

/* The window so far (vote_lock held): busy percent, and whether anything ran; starts the next window */
static unsigned int agx_vote_take(struct apple_pmp_report *rep, u64 now, bool *active)
{
	u64 busy = rep->busy_ns;
	unsigned int pct;

	if (rep->inflight) {
		busy += now - rep->edge_ns;
		rep->edge_ns = now;
	}
	pct = agx_vote_pct(busy, now - rep->win_ns);
	*active = busy || rep->inflight;
	rep->busy_ns = 0;
	rep->win_ns = now;
	return pct;
}

static void agx_vote_work_fn(struct work_struct *w)
{
	struct apple_pmp_report *rep = container_of(to_delayed_work(w), struct apple_pmp_report, vote_work);
	unsigned int thresh = READ_ONCE(agx_vote_pct_param), pct;
	unsigned long flags;
	bool active, above, more;
	u64 now;

	mutex_lock(&rep->agx_lock);
	if (rep->agx_mode != AGX_MODE_AUTO || rep->vote_suspended)
		goto out;
	now = ktime_get_ns();
	spin_lock_irqsave(&rep->vote_lock, flags);
	pct = agx_vote_take(rep, now, &active);
	spin_unlock_irqrestore(&rep->vote_lock, flags);
	rep->last_pct = pct;
	above = agx_vote_above(pct, active, thresh);
	if (above)
		rep->last_above_ns = now;
	switch (agx_vote_decide(rep->agx_req, above, now, rep->last_above_ns, READ_ONCE(agx_vote_idle_ms_param))) {
	case AGX_VOTE_RAISE:
		if (!apple_pmp_report_agx_write(rep, true)) {
			rep->agx_req = true;
			rep->raises++;
			dev_info_ratelimited(rep->dev, "agx: raised (busy %u%%, vote_pct %u)\n", pct, thresh);
		} else {
			rep->failed++;
		}
		break;
	case AGX_VOTE_DROP:
		apple_pmp_report_agx_write(rep, false);
		rep->agx_req = false;
		rep->drops++;
		dev_info_ratelimited(rep->dev, "agx: dropped after idle\n");
		break;
	case AGX_VOTE_KEEP:
		/* Someone else withdrew it (s2r at the wake): set it again once that is over */
		if (rep->agx_req && above && now - rep->resume_ns > AGX_VOTE_RESUME_GRACE_NS &&
		    !(readq(rep->base + rep->offsets->tgt_read) & BIT_ULL(rep->agx_bit))) {
			if (!apple_pmp_report_agx_write(rep, true)) {
				rep->reasserts++;
				dev_info_ratelimited(rep->dev, "agx: set again, cleared by someone else\n");
			}
		}
		break;
	}
	spin_lock_irqsave(&rep->vote_lock, flags);
	more = rep->agx_req || rep->inflight || rep->busy_ns;
	spin_unlock_irqrestore(&rep->vote_lock, flags);
	if (more)
		queue_delayed_work(system_power_efficient_wq, &rep->vote_work,
				   msecs_to_jiffies(AGX_VOTE_WINDOW_MS));
out:
	mutex_unlock(&rep->agx_lock);
}

/* The SoC's one report block, for apple_pmp_report_set() and the GPU's activity edges */
static struct apple_pmp_report *apple_pmp_report_inst;

/* Called with vote_lock held: start sampling if auto and not already */
static void agx_vote_kick(struct apple_pmp_report *rep)
{
	if (READ_ONCE(rep->agx_mode) == AGX_MODE_AUTO && !READ_ONCE(rep->vote_suspended))
		queue_delayed_work(system_power_efficient_wq, &rep->vote_work,
				   msecs_to_jiffies(AGX_VOTE_WINDOW_MS));
}

void apple_pmp_agx_activity_begin(void)
{
	struct apple_pmp_report *rep = READ_ONCE(apple_pmp_report_inst);
	unsigned long flags;

	if (!rep || rep->agx_bit < 0)
		return;
	spin_lock_irqsave(&rep->vote_lock, flags);
	if (!rep->inflight++) {
		rep->edge_ns = ktime_get_ns();
		agx_vote_kick(rep);
	}
	spin_unlock_irqrestore(&rep->vote_lock, flags);
}
EXPORT_SYMBOL_GPL(apple_pmp_agx_activity_begin);

void apple_pmp_agx_activity_end(void)
{
	struct apple_pmp_report *rep = READ_ONCE(apple_pmp_report_inst);
	unsigned long flags;

	if (!rep || rep->agx_bit < 0)
		return;
	spin_lock_irqsave(&rep->vote_lock, flags);
	if (rep->inflight && !--rep->inflight)
		rep->busy_ns += ktime_get_ns() - rep->edge_ns;
	spin_unlock_irqrestore(&rep->vote_lock, flags);
}
EXPORT_SYMBOL_GPL(apple_pmp_agx_activity_end);

static const char *const agx_mode_names[] = { "0", "auto", "1" };

static ssize_t agx_request_show(struct device *dev, struct device_attribute *a, char *buf)
{
	struct apple_pmp_report *rep = dev_get_drvdata(dev);
	ssize_t n;

	mutex_lock(&rep->agx_lock);
	n = sysfs_emit(buf, "%s raised=%u bit=%d word=%#llx busy_pct=%u vote_pct=%u idle_ms=%u raises=%llu drops=%llu reasserts=%llu failed=%llu\n",
		       agx_mode_names[rep->agx_mode], rep->agx_req, rep->agx_bit,
		       readq(rep->base + rep->offsets->tgt_read), rep->last_pct, READ_ONCE(agx_vote_pct_param),
		       READ_ONCE(agx_vote_idle_ms_param), rep->raises, rep->drops, rep->reasserts, rep->failed);
	mutex_unlock(&rep->agx_lock);
	return n;
}

static ssize_t agx_request_store(struct device *dev, struct device_attribute *a,
				 const char *buf, size_t count)
{
	struct apple_pmp_report *rep = dev_get_drvdata(dev);
	unsigned long flags;
	int mode, ret = 0;
	bool on;

	if (sysfs_streq(buf, "auto"))
		mode = AGX_MODE_AUTO;
	else if (!kstrtobool(buf, &on))
		mode = on ? AGX_MODE_ON : AGX_MODE_OFF;
	else
		return -EINVAL;
	if (rep->agx_bit < 0)
		return -ENODEV;

	/* The work takes agx_lock: stop it outside the lock, with the new mode already in place */
	mutex_lock(&rep->agx_lock);
	WRITE_ONCE(rep->agx_mode, mode);
	mutex_unlock(&rep->agx_lock);
	cancel_delayed_work_sync(&rep->vote_work);

	mutex_lock(&rep->agx_lock);
	if (rep->agx_mode == mode && !rep->vote_suspended) {
		if (mode == AGX_MODE_ON && !rep->agx_req) {
			ret = apple_pmp_report_agx_write(rep, true);
			if (!ret)
				rep->agx_req = true;
		} else if (mode == AGX_MODE_OFF && rep->agx_req) {
			ret = apple_pmp_report_agx_write(rep, false);
			rep->agx_req = false;
		} else if (mode == AGX_MODE_AUTO) {
			/* A held request stays until the vote drops it after idle_ms */
			rep->last_above_ns = ktime_get_ns();
			spin_lock_irqsave(&rep->vote_lock, flags);
			rep->busy_ns = 0;
			rep->win_ns = ktime_get_ns();
			rep->edge_ns = rep->win_ns;
			spin_unlock_irqrestore(&rep->vote_lock, flags);
			queue_delayed_work(system_power_efficient_wq, &rep->vote_work,
					   msecs_to_jiffies(AGX_VOTE_WINDOW_MS));
		}
	}
	mutex_unlock(&rep->agx_lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(agx_request);

static struct attribute *apple_pmp_report_agx_attrs[] = { &dev_attr_agx_request.attr, NULL };
static const struct attribute_group apple_pmp_report_agx_group = { .attrs = apple_pmp_report_agx_attrs };

static int apple_pmp_report_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct apple_pmp_report *rep;
	int ret;

	rep = devm_kzalloc(dev, sizeof(*rep), GFP_KERNEL);
	if (!rep)
		return -ENOMEM;

	spin_lock_init(&rep->lock);
	INIT_LIST_HEAD(&rep->entries);
	rep->dev = dev;
	spin_lock_init(&rep->lock);
	rep->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(rep->base))
		return PTR_ERR(rep->base);
	rep->offsets = of_device_get_match_data(dev);
	dev_set_drvdata(dev, rep);
	mutex_init(&rep->agx_lock);
	spin_lock_init(&rep->vote_lock);
	ret = devm_delayed_work_autocancel(dev, &rep->vote_work, agx_vote_work_fn);
	if (ret)
		return ret;
	rep->agx_bit = apple_pmp_report_agx_lookup(rep);
	if (rep->agx_bit >= 0) {
		ret = devm_device_add_group(dev, &apple_pmp_report_agx_group);
		if (ret)
			return ret;
		if (agx_request_init == 1 && !apple_pmp_report_agx_write(rep, true)) {
			rep->agx_mode = AGX_MODE_ON;
			rep->agx_req = true;
		} else if (agx_request_init == 2) {
			rep->agx_mode = AGX_MODE_AUTO;
			rep->win_ns = ktime_get_ns();
		}
		if (agx_request_init)
			dev_info(dev, "agx: request bit %d, mode %s at probe\n", rep->agx_bit,
				 agx_mode_names[rep->agx_mode]);
	}
	WRITE_ONCE(apple_pmp_report_inst, rep);
	ret = of_platform_populate(np, NULL, NULL, dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to create child devices\n");

	return pmp_floor_probe(rep);
}

static void apple_pmp_report_shutdown(struct platform_device *pdev)
{
	struct apple_pmp_report *rep = platform_get_drvdata(pdev);

	if (rep && rep->floor)
		pmp_floor_stop(rep->floor, "shutdown");
}

struct apple_pmp_report_entry {
	struct device *dev;
	struct generic_pm_domain genpd;
	struct list_head node;
	u32 id;
};

/*
 * The requests are written only as genpd turns an entry on or off, and the always-on ones once
 * at probe. A sleep that cut the SoC's power may come back with the request word reset while
 * genpd still has the entries on (disp0's 0x2000, dispext0/1): write every entry's request from
 * its genpd state again, before any consumer resumes. The PMP itself restarts later, in its
 * resume_early, and reads the requests then, so this doesn't wait for its acks.
 */
static int apple_pmp_report_resume_noirq(struct device *dev)
{
	struct apple_pmp_report *rep = dev_get_drvdata(dev);
	struct apple_pmp_report_entry *ent;
	unsigned long flags;
	u64 val, set = 0, mask = 0;

	spin_lock_irqsave(&rep->lock, flags);
	list_for_each_entry(ent, &rep->entries, node) {
		mask |= BIT_ULL(ent->id);
		if (ent->genpd.status == GENPD_STATE_ON)
			set |= BIT_ULL(ent->id);
	}
	val = readq(rep->base + rep->offsets->tgt_read);
	if ((val & mask) != set) {
		dev_info(dev, "resume: requests %#llx, genpd has %#llx: written again\n",
			 val & mask, set);
		writeq((val & ~mask) | set, rep->base + rep->offsets->tgt_write);
	}
	spin_unlock_irqrestore(&rep->lock, flags);
	return 0;
}

/*
 * The CPU memory floor across a system sleep, as aurora's pmp-report: .prepare publishes it for
 * the entry only on SoCs with @floor_through_sleep_entry (not T602x); .suspend publishes level 0
 * on the CPU clients (macOS's own sleep entry on J414s does) and stops sampling, before the PMP
 * stops in its suspend_late; .resume re-asserts lost PS claims and samples again.
 */
static int apple_pmp_report_prepare(struct device *dev)
{
	struct apple_pmp_report *rep = dev_get_drvdata(dev);
	struct pmp_floor *f = rep ? rep->floor : NULL;

	if (!f || !rep->offsets->floor_through_sleep_entry || !pm_suspend_via_firmware())
		return 0;
	mutex_lock(&f->lock);
	if (f->admitted && f->enabled && !f->stopped && !f->faulted && !f->gov.raised) {
		u64 now = ktime_get_ns();

		f->gov.raised = true;
		f->sleep_raised = true;
		pmp_floor_raise(f, now);
		dev_info(f->dev, "memory floor published for the sleep entry, word %#llx\n",
			 f->word);
	}
	mutex_unlock(&f->lock);
	return 0;
}

static void apple_pmp_report_complete(struct device *dev)
{
	struct apple_pmp_report *rep = dev_get_drvdata(dev);
	struct pmp_floor *f = rep ? rep->floor : NULL;

	if (!f)
		return;
	mutex_lock(&f->lock);
	if (f->sleep_raised) {
		f->sleep_raised = false;
		pmp_floor_queue(f);
	}
	mutex_unlock(&f->lock);
}

static int apple_pmp_report_suspend(struct device *dev)
{
	struct apple_pmp_report *rep = dev_get_drvdata(dev);
	struct pmp_floor *f = rep ? rep->floor : NULL;

	if (rep && rep->agx_bit >= 0) {
		mutex_lock(&rep->agx_lock);
		WRITE_ONCE(rep->vote_suspended, true);
		mutex_unlock(&rep->agx_lock);
		cancel_delayed_work_sync(&rep->vote_work);
		mutex_lock(&rep->agx_lock);
		if (rep->agx_req) {
			apple_pmp_report_agx_write(rep, false);
			dev_info(dev, "agx: dropped for the sleep (mode %s)\n", agx_mode_names[rep->agx_mode]);
		}
		rep->agx_req = false;
		mutex_unlock(&rep->agx_lock);
	}
	if (!f)
		return 0;
	mutex_lock(&f->lock);
	WRITE_ONCE(f->suspended, true);
	f->sleep_raised = false;
	pmp_floor_fw_enable(f, false);
	if (f->admitted && !f->stopped)
		pmp_floor_release(f, ktime_get_ns(), "suspend");
	mutex_unlock(&f->lock);
	pmp_floor_cancel(f);
	return 0;
}

static int apple_pmp_report_resume(struct device *dev)
{
	struct apple_pmp_report *rep = dev_get_drvdata(dev);
	struct pmp_floor *f = rep ? rep->floor : NULL;

	if (rep && rep->agx_bit >= 0) {
		unsigned long flags;

		mutex_lock(&rep->agx_lock);
		rep->resume_ns = ktime_get_ns();
		if (rep->agx_mode == AGX_MODE_ON && !apple_pmp_report_agx_write(rep, true)) {
			rep->agx_req = true;
			dev_info(dev, "agx: set again after the wake (mode 1)\n");
		}
		spin_lock_irqsave(&rep->vote_lock, flags);
		rep->busy_ns = 0;
		rep->win_ns = rep->resume_ns;
		rep->edge_ns = rep->resume_ns;
		WRITE_ONCE(rep->vote_suspended, false);
		if (rep->inflight)
			agx_vote_kick(rep);
		spin_unlock_irqrestore(&rep->vote_lock, flags);
		mutex_unlock(&rep->agx_lock);
	}
	if (!f)
		return 0;
	mutex_lock(&f->lock);
	WRITE_ONCE(f->suspended, false);
	if (!f->stopped && !f->admitted && !f->why)
		queue_delayed_work(system_freezable_power_efficient_wq, &f->start_work, 0);
	if (f->admitted && !f->stopped)
		pmp_floor_reclaim_ps(f);
	pmp_floor_prime(f);
	pmp_floor_queue(f);
	mutex_unlock(&f->lock);
	return 0;
}

static const struct dev_pm_ops apple_pmp_report_pm_ops = {
	.prepare = apple_pmp_report_prepare,
	.complete = apple_pmp_report_complete,
	SYSTEM_SLEEP_PM_OPS(apple_pmp_report_suspend, apple_pmp_report_resume)
	NOIRQ_SYSTEM_SLEEP_PM_OPS(NULL, apple_pmp_report_resume_noirq)
};

static const struct apple_pmp_report_offsets apple_pmp_offsets_t600x = {
	.tgt_read = 0xf80,
	.tgt_write = 0x107c0,
	.actual = 0x1000,
	.status = 0x10,
};

/* T602x: aurora's floor flags (EACC0, PACC0, PACC1 own SOC-DEV-DVFS entries 0-2, in order) */
static const struct apple_pmp_report_offsets apple_pmp_offsets_t602x = {
	.tgt_read = 0x2000,
	.tgt_write = 0x11000,
	.actual = 0x2080,
	.status = 0x10,
	.floor_ordered_slots = true,
	.floor_all_clients = true,
};

static const struct apple_pmp_report_offsets apple_pmp_offsets_t6030 = {
	.tgt_read = 0x1180,
	.tgt_write = 0x108c0,
	.actual = 0x11c0,
	.status = 0x10,
};

static const struct apple_pmp_report_offsets apple_pmp_offsets_t8112 = {
	.tgt_read = 0xa00,
	.tgt_write = 0x10500,
	.actual = 0xa40,
	.status = 0x10,
};

static const struct apple_pmp_report_offsets apple_pmp_offsets_t8122 = {
	.tgt_read = 0x1000,
	.tgt_write = 0x10800,
	.actual = 0x1080,
	.status = 0x10,
};

static const struct of_device_id apple_pmp_report_of_match[] = {
	{ .compatible = "apple,t6000-pmp-v2-report", .data = &apple_pmp_offsets_t600x },
	{ .compatible = "apple,t6020-pmp-v2-report", .data = &apple_pmp_offsets_t602x },
	{ .compatible = "apple,t6030-pmp-v2-report", .data = &apple_pmp_offsets_t6030 },
	{ .compatible = "apple,t8112-pmp-v2-report", .data = &apple_pmp_offsets_t8112 },
	{ .compatible = "apple,t8122-pmp-v2-report", .data = &apple_pmp_offsets_t8122 },
	{}
};

static struct platform_driver apple_pmp_report_driver = {
	.probe = apple_pmp_report_probe,
	.shutdown = apple_pmp_report_shutdown,
	.driver = {
		.name = "apple-pmp-report",
		.of_match_table = apple_pmp_report_of_match,
		.pm = pm_sleep_ptr(&apple_pmp_report_pm_ops),
	},
};

#define genpd_to_apple_pmp_report_entry(_genpd) \
	container_of(_genpd, struct apple_pmp_report_entry, genpd)

static int apple_pmp_report_entry_set_state(struct generic_pm_domain *genpd, bool enable)
{
	struct apple_pmp_report_entry *ent = genpd_to_apple_pmp_report_entry(genpd);
	struct apple_pmp_report *rep = dev_get_drvdata(ent->dev->parent);
	u64 bit_val = 1 << ent->id;
	u64 val;
	unsigned long flags;

	spin_lock_irqsave(&rep->lock, flags);
	val = readq(rep->base + rep->offsets->tgt_read);
	val &= ~bit_val;
	if (enable)
		val |= bit_val;
	writeq(val, rep->base + rep->offsets->tgt_write);
	spin_unlock_irqrestore(&rep->lock, flags);
	val = readq(rep->base + rep->offsets->status);
	if ((val & PMP_REPORT_READY) == 0)
		return 0;
	return readq_poll_timeout_atomic(
		rep->base + rep->offsets->actual,
		val,
		!!(val & bit_val) == !!enable,
		100,
		50000);
}

/*
 * Request @id on or off outside genpd (sleep-seq's external DCPs), under the same lock as the
 * entries' own writes, then wait for the PMP's acknowledgement as they do. -ENODEV without the
 * report block, -EAGAIN when the PMP isn't ready (written, not acknowledged), else the wait's.
 */
int apple_pmp_report_set(unsigned int id, bool enable)
{
	struct apple_pmp_report *rep = READ_ONCE(apple_pmp_report_inst);
	u64 bit_val = BIT_ULL(id), val;
	unsigned long flags;

	if (!rep || id >= 64)
		return -ENODEV;
	spin_lock_irqsave(&rep->lock, flags);
	val = readq(rep->base + rep->offsets->tgt_read) & ~bit_val;
	if (enable)
		val |= bit_val;
	writeq(val, rep->base + rep->offsets->tgt_write);
	spin_unlock_irqrestore(&rep->lock, flags);
	if (!(readq(rep->base + rep->offsets->status) & PMP_REPORT_READY))
		return -EAGAIN;
	return readq_poll_timeout_atomic(rep->base + rep->offsets->actual, val,
					 !!(val & bit_val) == !!enable, 100, 50000);
}
EXPORT_SYMBOL_GPL(apple_pmp_report_set);

static int apple_pmp_report_entry_power_on(struct generic_pm_domain *genpd)
{
	return apple_pmp_report_entry_set_state(genpd, true);
}

static int apple_pmp_report_entry_power_off(struct generic_pm_domain *genpd)
{
	return apple_pmp_report_entry_set_state(genpd, false);
}

static int apple_pmp_report_entry_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *node = dev->of_node;
	struct apple_pmp_report_entry *ent;
	int ret;
	const char *name;
	struct of_phandle_iterator it;

	ent = devm_kzalloc(dev, sizeof(*ent), GFP_KERNEL);
	if (!ent)
		return -ENOMEM;

	ent->dev = dev;

	ret = of_property_read_u32(node, "reg", &ent->id);
	if (ret)
		return dev_err_probe(dev, ret, "missing reg property\n");

	ret = of_property_read_string(node, "label", &name);
	if (ret < 0)
		return dev_err_probe(dev, ret, "missing label property\n");

	if (of_property_read_bool(node, "apple,always-on")) {
		ent->genpd.flags |= GENPD_FLAG_ACTIVE_WAKEUP;
		apple_pmp_report_entry_set_state(&ent->genpd, true);
	}

	ent->genpd.name = name;
	ent->genpd.power_on = apple_pmp_report_entry_power_on;
	ent->genpd.power_off = apple_pmp_report_entry_power_off;

	ret = pm_genpd_init(&ent->genpd, NULL, true);
	if (ret)
		return dev_err_probe(dev, ret, "pm_genpd_init failed\n");

	ret = of_genpd_add_provider_simple(node, &ent->genpd);
	if (ret)
		return dev_err_probe(dev, ret, "of_genpd_add_provider_simple failed\n");

	of_for_each_phandle(&it, ret, node, "power-domains", "#power-domain-cells", -1) {
		struct of_phandle_args parent, child;

		parent.np = it.node;
		parent.args_count = of_phandle_iterator_args(&it, parent.args, MAX_PHANDLE_ARGS);
		child.np = node;
		child.args_count = 0;
		ret = of_genpd_add_subdomain(&parent, &child);

		if (ret == -EPROBE_DEFER) {
			of_node_put(parent.np);
			goto err_remove;
		} else if (ret < 0) {
			dev_err(dev, "failed to add to parent domain: %d (%s -> %s)\n",
				ret, it.node->name, node->name);
			of_node_put(parent.np);
			goto err_remove;
		}
	}

	pm_genpd_remove_device(dev);

	{
		struct apple_pmp_report *rep = dev_get_drvdata(dev->parent);
		unsigned long flags;

		spin_lock_irqsave(&rep->lock, flags);
		list_add_tail(&ent->node, &rep->entries);
		spin_unlock_irqrestore(&rep->lock, flags);
	}

	return 0;
err_remove:
	of_genpd_del_provider(node);
	pm_genpd_remove(&ent->genpd);
	return ret;
}

static const struct of_device_id apple_pmp_report_entry_of_match[] = {
	{ .compatible = "apple,t6000-pmp-v2-report-entry" },
	{}
};

static struct platform_driver apple_pmp_report_entry_driver = {
	.probe = apple_pmp_report_entry_probe,
	.driver = {
		.name = "apple-pmp-report-entry",
		.of_match_table = apple_pmp_report_entry_of_match,
		/* its entry stays on the report's list: no unbind */
		.suppress_bind_attrs = true,
	},
};

MODULE_DEVICE_TABLE(of, apple_pmp_report_of_match);
MODULE_DEVICE_TABLE(of, apple_pmp_report_entry_of_match);

static int __init apple_pmp_report_init(void)
{
	platform_driver_register(&apple_pmp_report_entry_driver);
	platform_driver_register(&apple_pmp_report_driver);
	return 0;
}

static void __exit apple_pmp_report_exit(void)
{
	platform_driver_unregister(&apple_pmp_report_entry_driver);
	platform_driver_unregister(&apple_pmp_report_driver);
}

module_init(apple_pmp_report_init);
module_exit(apple_pmp_report_exit);

MODULE_DESCRIPTION("PMP power state reporting driver for Apple SoCs");
MODULE_LICENSE("Dual MIT/GPL");
