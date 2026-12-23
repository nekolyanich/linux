// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple SoC PMGR device power state driver
 *
 * Copyright The Asahi Linux Contributors
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#define APPLE_CLKGEN_PSTATE 0
#define APPLE_CLKGEN_PSTATE_DESIRED GENMASK(3, 0)
#define APPLE_CLKGEN_PSTATE_ACTUAL GENMASK(7, 4)
#define APPLE_CLKGEN_PSTATE_BUSY BIT(31)

/*
 * Bench switches for the PMP's refusal of sleep 2 after a wake with the memory floor (todo 313).
 * At every wake resume_noirq writes DCS desired 9 in one write from 5 (0x555 -> 0x559), while the
 * PMP is stopped; sleep 2's entry then reads DCS 0x599 (whole runs) or, after the floor's first
 * raise, 0x555/0x777 (refused runs). macOS's wake (pd315/316) writes the fabric to 5 (0x335),
 * DCS to 7 (0x557), and only once that reads 0x777 DCS to 9 (0x779).
 *
 * wake_order: 0 as before; 1 macOS's wake order: resume_noirq steps the fabric to its active
 * state, then DCS through 7 to its active state, each write waiting (<= 192 ms, as
 * _setDCSPerfState) for busy clear and actual == desired; suspend unchanged. 2 aurora's
 * hands-off with the PMP (not checked against macOS): suspend_noirq lowers only the fabric,
 * resume_noirq gives it back only if its desired still reads the suspend state; DCS never written.
 * words_log: log both words at suspend_noirq, resume_noirq (before/after) and .complete.
 */
static int wake_order;
module_param(wake_order, int, 0444);
MODULE_PARM_DESC(wake_order, "bench: 0 as before, 1 macOS's stepped wake (fab, DCS 7, DCS 9), 2 hands-off DCS (aurora)");
static bool words_log;
module_param(words_log, bool, 0444);
MODULE_PARM_DESC(words_log, "bench: log the fabric/DCS perf words around the sleep");

#define APPLE_PMGR_STEP_TIMEOUT_US 192000
#define DCS_WAKE_STEP_T602X 7

#define DCS_DEV_PSTATE_MIN_T600X 7
#define SYS_DEV_PSTATE_SUSPEND 1

enum sys_device {
	DEV_FABRIC,
	DEV_DCS,
	DEV_MAX,
};

struct apple_pmgr_sys_device {
	void __iomem *base;
	u32 active_state;
	u32 suspend_state;
};

struct apple_pmgr_misc_hw {
	u32 dev_min_ps[DEV_MAX];
};

struct apple_pmgr_misc {
	struct device *dev;
	struct apple_pmgr_sys_device devices[DEV_MAX];
	u32 fabric_saved;	/* wake_order 2: the fabric's desired before suspend lowered it */
	bool fabric_lowered;
};

static u32 apple_pmgr_word(struct apple_pmgr_misc *misc, enum sys_device dev)
{
	return misc->devices[dev].base ?
	       readl_relaxed(misc->devices[dev].base + APPLE_CLKGEN_PSTATE) : 0;
}

static void apple_pmgr_words_log(struct apple_pmgr_misc *misc, const char *when)
{
	if (words_log || wake_order)
		dev_info(misc->dev, "perf words %s: fabric %#x dcs %#x (wake_order %d)\n", when,
			 apple_pmgr_word(misc, DEV_FABRIC), apple_pmgr_word(misc, DEV_DCS),
			 wake_order);
}

/* One desired write, then wait for busy clear and actual == desired (_setDCSPerfState's wait). */
static int apple_pmgr_step(struct apple_pmgr_misc *misc, enum sys_device dev, u32 pstate)
{
	void __iomem *reg = misc->devices[dev].base + APPLE_CLKGEN_PSTATE;
	u32 before, val;
	int ret;

	ret = readl_poll_timeout(reg, before, !(before & APPLE_CLKGEN_PSTATE_BUSY), 10,
				 APPLE_PMGR_STEP_TIMEOUT_US);
	val = before;
	FIELD_MODIFY(APPLE_CLKGEN_PSTATE_DESIRED, &val, pstate);
	writel_relaxed(val, reg);
	if (!ret)
		ret = readl_poll_timeout(reg, val, !(val & APPLE_CLKGEN_PSTATE_BUSY) &&
					 FIELD_GET(APPLE_CLKGEN_PSTATE_ACTUAL, val) == pstate,
					 10, APPLE_PMGR_STEP_TIMEOUT_US);
	else
		val = readl_relaxed(reg);
	dev_info(misc->dev, "wake_order: %s %#x -> desired %u: %#x%s\n",
		 dev == DEV_FABRIC ? "fabric" : "dcs", before, pstate, val,
		 ret ? " (timed out)" : "");
	return ret;
}

static int apple_pmgr_wake_macos(struct apple_pmgr_misc *misc)
{
	struct apple_pmgr_sys_device *fab = &misc->devices[DEV_FABRIC];
	struct apple_pmgr_sys_device *dcs = &misc->devices[DEV_DCS];
	u32 now;
	int ret = 0;

	if (fab->base)
		ret = apple_pmgr_step(misc, DEV_FABRIC, fab->active_state);
	if (ret || !dcs->base)
		return ret;
	now = FIELD_GET(APPLE_CLKGEN_PSTATE_ACTUAL, apple_pmgr_word(misc, DEV_DCS));
	if (now < DCS_WAKE_STEP_T602X && dcs->active_state > DCS_WAKE_STEP_T602X) {
		ret = apple_pmgr_step(misc, DEV_DCS, DCS_WAKE_STEP_T602X);
		if (ret)
			return ret;
	}
	return apple_pmgr_step(misc, DEV_DCS, dcs->active_state);
}

static void apple_pmgr_sys_dev_set_pstate(struct apple_pmgr_misc *misc,
					  enum sys_device dev, bool active)
{
	u32 pstate;
	u32 val;

	if (!misc->devices[dev].base)
		return;

	if (active)
		pstate = misc->devices[dev].active_state;
	else
		pstate = misc->devices[dev].suspend_state;

	dev_dbg(misc->dev, "set %d ps to pstate %d\n", dev, pstate);

	val = readl_relaxed(misc->devices[dev].base + APPLE_CLKGEN_PSTATE);
	FIELD_MODIFY(APPLE_CLKGEN_PSTATE_DESIRED, &val, pstate);
	writel_relaxed(val, misc->devices[dev].base + APPLE_CLKGEN_PSTATE);
}

static int __maybe_unused apple_pmgr_misc_suspend_noirq(struct device *dev)
{
	struct apple_pmgr_misc *misc = dev_get_drvdata(dev);
	int i;

	apple_pmgr_words_log(misc, "before suspend_noirq");
	if (wake_order == 2) {
		u32 val = apple_pmgr_word(misc, DEV_FABRIC);

		misc->fabric_lowered = false;
		if (misc->devices[DEV_FABRIC].base) {
			misc->fabric_saved = FIELD_GET(APPLE_CLKGEN_PSTATE_DESIRED, val);
			apple_pmgr_sys_dev_set_pstate(misc, DEV_FABRIC, false);
			misc->fabric_lowered = true;
		}
	} else {
		for (i = 0; i < DEV_MAX; i++)
			apple_pmgr_sys_dev_set_pstate(misc, i, false);
	}
	apple_pmgr_words_log(misc, "after suspend_noirq");

	return 0;
}

static int __maybe_unused apple_pmgr_misc_resume_noirq(struct device *dev)
{
	struct apple_pmgr_misc *misc = dev_get_drvdata(dev);
	int i, ret;

	apple_pmgr_words_log(misc, "before resume_noirq");
	if (wake_order == 1) {
		ret = apple_pmgr_wake_macos(misc);
		if (ret)
			dev_warn(misc->dev, "wake_order: step failed: %d\n", ret);
	} else if (wake_order == 2) {
		struct apple_pmgr_sys_device *fab = &misc->devices[DEV_FABRIC];
		u32 val = apple_pmgr_word(misc, DEV_FABRIC);

		if (misc->fabric_lowered &&
		    FIELD_GET(APPLE_CLKGEN_PSTATE_DESIRED, val) == fab->suspend_state) {
			FIELD_MODIFY(APPLE_CLKGEN_PSTATE_DESIRED, &val, misc->fabric_saved);
			writel_relaxed(val, fab->base + APPLE_CLKGEN_PSTATE);
		}
		misc->fabric_lowered = false;
	} else {
		for (i = 0; i < DEV_MAX; i++)
			apple_pmgr_sys_dev_set_pstate(misc, i, true);
	}
	apple_pmgr_words_log(misc, "after resume_noirq");

	return 0;
}

static void __maybe_unused apple_pmgr_misc_complete(struct device *dev)
{
	struct apple_pmgr_misc *misc = dev_get_drvdata(dev);

	if (misc)
		apple_pmgr_words_log(misc, "in complete");
}

static int apple_pmgr_init_device(struct apple_pmgr_misc *misc,
				  const struct apple_pmgr_misc_hw *hw,
				  enum sys_device dev,
				  const char *device_name)
{
	void __iomem *base;
	char name[32];
	u32 val;

	snprintf(name, sizeof(name), "%s-ps", device_name);

	base = devm_platform_ioremap_resource_byname(
		to_platform_device(misc->dev), name);
	if (IS_ERR(base))
		return PTR_ERR(base);

	val = readl_relaxed(base + APPLE_CLKGEN_PSTATE);

	misc->devices[dev].base = base;
	misc->devices[dev].active_state =
		FIELD_GET(APPLE_CLKGEN_PSTATE_DESIRED, val);
	misc->devices[dev].suspend_state = hw->dev_min_ps[dev];

	return 0;
}

static int apple_pmgr_misc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct apple_pmgr_misc_hw *hw;
	struct apple_pmgr_misc *misc;
	int ret;

	misc = devm_kzalloc(dev, sizeof(*misc), GFP_KERNEL);
	if (!misc)
		return -ENOMEM;

	misc->dev = dev;
	hw = of_device_get_match_data(dev);
	if (!hw)
		return -EINVAL;

	ret = apple_pmgr_init_device(misc, hw, DEV_FABRIC, "fabric");
	if (ret)
		return ret;

	ret = apple_pmgr_init_device(misc, hw, DEV_DCS, "dcs");
	if (ret)
		return ret;

	platform_set_drvdata(pdev, misc);

	return 0;
}

static const struct apple_pmgr_misc_hw apple_pmgr_misc_hw_t600x = {
	.dev_min_ps = {
		[DEV_FABRIC] = SYS_DEV_PSTATE_SUSPEND,
		[DEV_DCS] = DCS_DEV_PSTATE_MIN_T600X,
	},
};

static const struct apple_pmgr_misc_hw apple_pmgr_misc_hw_t602x = {
	.dev_min_ps = {
		[DEV_FABRIC] = SYS_DEV_PSTATE_SUSPEND,
		[DEV_DCS] = SYS_DEV_PSTATE_SUSPEND,
	},
};

static const struct of_device_id apple_pmgr_misc_of_match[] = {
	{ .compatible = "apple,t6000-pmgr-misc", .data = &apple_pmgr_misc_hw_t600x },
	{ .compatible = "apple,t6020-pmgr-misc", .data = &apple_pmgr_misc_hw_t602x },
	{}
};

MODULE_DEVICE_TABLE(of, apple_pmgr_misc_of_match);

static const struct dev_pm_ops apple_pmgr_misc_pm_ops = {
	SET_NOIRQ_SYSTEM_SLEEP_PM_OPS(apple_pmgr_misc_suspend_noirq,
				      apple_pmgr_misc_resume_noirq)
	.complete = pm_sleep_ptr(apple_pmgr_misc_complete),
};

static struct platform_driver apple_pmgr_misc_driver = {
	.probe = apple_pmgr_misc_probe,
	.driver = {
		.name = "apple-pmgr-misc",
		.of_match_table = apple_pmgr_misc_of_match,
		.pm = pm_ptr(&apple_pmgr_misc_pm_ops),
	},
};

MODULE_AUTHOR("Hector Martin <marcan@marcan.st>");
MODULE_DESCRIPTION("PMGR misc driver for Apple SoCs");
MODULE_LICENSE("GPL");

module_platform_driver(apple_pmgr_misc_driver);
