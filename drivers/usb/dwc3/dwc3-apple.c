// SPDX-License-Identifier: GPL-2.0
/*
 * Apple Silicon DWC3 Glue driver
 * Copyright (C) The Asahi Linux Contributors
 *
 * Based on:
 *  - dwc3-qcom.c Copyright (c) 2018, The Linux Foundation. All rights reserved.
 *  - dwc3-of-simple.c Copyright (c) 2015 Texas Instruments Incorporated - https://www.ti.com
 */

#include <linux/of.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/suspend.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/phy/phy.h>
#include <linux/version.h>
#include <linux/workqueue.h>
#include <linux/pm_domain.h>
#include <linux/device/faux.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>

#include "glue.h"
#include "io.h"

/*
 * This platform requires a very specific sequence of operations to bring up dwc3 and its USB3 PHY:
 *
 * 1) The PHY itself has to be brought up; for this we need to know the mode (USB3,
 *    USB3+DisplayPort, USB4, etc) and the lane orientation. This happens through typec_mux_set.
 * 2) DWC3 has to be brought up but we must not touch the gadget area or start xhci yet.
 * 3) The PHY bring-up has to be finalized and dwc3's PIPE interface has to be switched to the
 *    USB3 PHY, this is done inside phy_set_mode.
 * 4) We can now initialize xhci or gadget mode.
 *
 * We can switch 1 and 2 but 3 has to happen after (1 and 2) and 4 has to happen after 3.
 *
 * And then to bring this all down again:
 *
 * 1) DWC3 has to exit host or gadget mode and must no longer touch those registers
 * 2) The PHY has to switch dwc3's PIPE interface back to the dummy backend
 * 3) The PHY itself can be shut down, this happens from typec_mux_set
 *
 * We also can't transition the PHY from one mode to another while dwc3 is up and running (this is
 * slightly wrong, some transitions are possible, others aren't but because we have no documentation
 * for this I'd rather play it safe).
 *
 * After both the PHY and dwc3 are initialized we will only ever see a single "new device connected"
 * event. If we just keep them running only the first device plugged in will ever work. XHCI's port
 * status register actually does show the correct state but no interrupt ever comes in. In gadget
 * mode we don't even get a USBDisconnected event and everything looks like there's still something
 * connected on the other end.
 * This can be partially explained because the USB2 D+/D- lines are connected through a stateful
 * eUSB2 repeater which in turn is controlled by a variant of the TI TPS6598x USB PD chip which
 * resets the repeater out-of-band everytime the CC lines are (dis)connected. This then requires a
 * PHY reset to make sure the PHY and the eUSB2 repeater state are synchronized again.
 *
 * And to make this all extra fun: If we get the order of some of this wrong either the port is just
 * broken until a phy+dwc3 reset, or it's broken until a full SoC reset (likely because we can't
 * reset some parts of the PHY), or some watchdog kicks in after a few seconds and forces a full SoC
 * reset (mostly seen this with USB4/Thunderbolt but there's clearly some watchdog that hates
 * invalid states).
 *
 * Hence there's really no good way to keep dwc3 fully up and running after we disconnect a cable
 * because then we can't shut down the PHY anymore. And if we kept the PHY running in whatever mode
 * it was until the next cable is connected we'd need to tear it all down and bring it back up again
 * anyway to detect and use the next device.
 *
 * Instead, we just shut down everything when a cable is disconnected and transition to
 * DWC3_APPLE_NO_CABLE.
 * During initial probe we don't have any information about the connected cable and can't bring up
 * the PHY properly and thus also can't fully bring up dwc3. Instead, we just keep everything off
 * and defer the first dwc3 probe until we get the first cable connected event. Until then we stay
 * in DWC3_APPLE_PROBE_PENDING.
 * Once a cable is connected we then keep track of the controller mode here by transitioning to
 * DWC3_APPLE_HOST or DWC3_APPLE_DEVICE.
 */
enum dwc3_apple_state {
	DWC3_APPLE_PROBE_PENDING, /* Before first cable connection, dwc3_core_probe not called */
	DWC3_APPLE_NO_CABLE, /* No cable connected, dwc3 suspended after dwc3_core_exit */
	DWC3_APPLE_HOST, /* Cable connected, dwc3 in host mode */
	DWC3_APPLE_DEVICE, /* Cable connected, dwc3 in device mode */
};

/**
 * struct dwc3_apple - Apple-specific DWC3 USB controller
 * @dwc: Core DWC3 structure
 * @dev: Pointer to the device structure
 * @mmio_resource: Resource to be passed to dwc3_core_probe
 * @apple_regs: Apple-specific DWC3 registers
 * @reset: Reset control
 * @role_sw: USB role switch
 * @lock: Mutex for synchronizing access
 * @state: Current state of the controller, see documentation for the enum for details
 */
struct dwc3_apple {
	struct dwc3 dwc;

	struct device *dev;
	struct resource *mmio_resource;
	void __iomem *apple_regs;

	struct reset_control *reset;
	struct usb_role_switch *role_sw;

	struct mutex lock;

	enum dwc3_apple_state state;

	/* sleep_stop: the controller stopped for a suspend to RAM, and what it was doing */
	struct notifier_block pm_nb;
	enum dwc3_apple_state sleep_state;
	bool sleep_stopped;
	bool sleep_wakeup;
	/* the stop and the start run outside the PM notifier chain (see dwc3_apple_pm_notify) */
	struct workqueue_struct *sleep_wq;
	struct work_struct sleep_stop_work;
	struct work_struct sleep_start_work;
	int sleep_stop_ret;
	struct faux_device *sleep_fdev;

	/* keep2: the arms armed for this sleep, and the globals saved before xHCI's CSS */
	unsigned int keep2_bits;
	bool keep2_link_wait;
	u32 keep2_regs[16];
};

#define to_dwc3_apple(d) container_of((d), struct dwc3_apple, dwc)

/*
 * Apple Silicon dwc3 vendor-specific registers
 *
 * These registers were identified by tracing XNU's memory access patterns and correlating them with
 * debug output over serial to determine their names. We don't exactly know what these do but
 * without these USB3 devices sometimes don't work.
 */
#define APPLE_DWC3_REGS_START 0xcd00
#define APPLE_DWC3_REGS_END 0xcdff

#define APPLE_DWC3_CIO_LFPS_OFFSET 0xcd38
#define APPLE_DWC3_CIO_LFPS_OFFSET_VALUE 0xf800f80

#define APPLE_DWC3_CIO_BW_NGT_OFFSET 0xcd3c
#define APPLE_DWC3_CIO_BW_NGT_OFFSET_VALUE 0xfc00fc0

#define APPLE_DWC3_CIO_LINK_TIMER 0xcd40
#define APPLE_DWC3_CIO_PENDING_HP_TIMER GENMASK(23, 16)
#define APPLE_DWC3_CIO_PENDING_HP_TIMER_VALUE 0x14
#define APPLE_DWC3_CIO_PM_LC_TIMER GENMASK(15, 8)
#define APPLE_DWC3_CIO_PM_LC_TIMER_VALUE 0xa
#define APPLE_DWC3_CIO_PM_ENTRY_TIMER GENMASK(7, 0)
#define APPLE_DWC3_CIO_PM_ENTRY_TIMER_VALUE 0x10

static inline void dwc3_apple_writel(struct dwc3_apple *appledwc, u32 offset, u32 value)
{
	writel(value, appledwc->apple_regs + offset - APPLE_DWC3_REGS_START);
}

static inline u32 dwc3_apple_readl(struct dwc3_apple *appledwc, u32 offset)
{
	return readl(appledwc->apple_regs + offset - APPLE_DWC3_REGS_START);
}

static inline void dwc3_apple_mask(struct dwc3_apple *appledwc, u32 offset, u32 mask, u32 value)
{
	u32 reg;

	reg = dwc3_apple_readl(appledwc, offset);
	reg &= ~mask;
	reg |= value;
	dwc3_apple_writel(appledwc, offset, reg);
}

static void dwc3_apple_setup_cio(struct dwc3_apple *appledwc)
{
	dwc3_apple_writel(appledwc, APPLE_DWC3_CIO_LFPS_OFFSET, APPLE_DWC3_CIO_LFPS_OFFSET_VALUE);
	dwc3_apple_writel(appledwc, APPLE_DWC3_CIO_BW_NGT_OFFSET,
			  APPLE_DWC3_CIO_BW_NGT_OFFSET_VALUE);
	dwc3_apple_mask(appledwc, APPLE_DWC3_CIO_LINK_TIMER, APPLE_DWC3_CIO_PENDING_HP_TIMER,
			FIELD_PREP(APPLE_DWC3_CIO_PENDING_HP_TIMER,
				   APPLE_DWC3_CIO_PENDING_HP_TIMER_VALUE));
	dwc3_apple_mask(appledwc, APPLE_DWC3_CIO_LINK_TIMER, APPLE_DWC3_CIO_PM_LC_TIMER,
			FIELD_PREP(APPLE_DWC3_CIO_PM_LC_TIMER, APPLE_DWC3_CIO_PM_LC_TIMER_VALUE));
	dwc3_apple_mask(appledwc, APPLE_DWC3_CIO_LINK_TIMER, APPLE_DWC3_CIO_PM_ENTRY_TIMER,
			FIELD_PREP(APPLE_DWC3_CIO_PM_ENTRY_TIMER,
				   APPLE_DWC3_CIO_PM_ENTRY_TIMER_VALUE));
}

static void dwc3_apple_set_ptrcap(struct dwc3_apple *appledwc, u32 mode)
{
	guard(spinlock_irqsave)(&appledwc->dwc.lock);
	dwc3_set_prtcap(&appledwc->dwc, mode, false);
}

static const struct dwc3_glue_ops dwc3_apple_keep_glue_ops;
static bool sleep_keep_hcd;
static unsigned int sleep_keep_atc;

/*
 * sleep_keep_hcd's ports: all, or with sleep_keep_atc set only the ATCs in its mask (bit N: atcN,
 * from the controller's address as phy-apple-atc's usb_aon index). The others take sleep_stop's
 * path when it is on: the daily entry keeps a stick on atc2 and stops atc1's Dell tree.
 */
static bool dwc3_apple_keeps(struct dwc3_apple *appledwc)
{
	int atc;

	if (!sleep_keep_hcd)
		return false;
	if (!sleep_keep_atc)
		return true;
	atc = ((appledwc->mmio_resource->start >> 32) - 7) / 4;
	return atc >= 0 && atc < 32 && (sleep_keep_atc & BIT(atc));
}

static int dwc3_apple_core_probe(struct dwc3_apple *appledwc)
{
	struct dwc3_probe_data probe_data = {};
	int ret;

	lockdep_assert_held(&appledwc->lock);
	WARN_ON_ONCE(appledwc->state != DWC3_APPLE_PROBE_PENDING);

	appledwc->dwc.dev = appledwc->dev;
	if (dwc3_apple_keeps(appledwc))
		appledwc->dwc.glue_ops = &dwc3_apple_keep_glue_ops;
	probe_data.dwc = &appledwc->dwc;
	probe_data.res = appledwc->mmio_resource;
	probe_data.ignore_clocks_and_resets = true;
	probe_data.skip_core_init_mode = true;
	probe_data.properties = DWC3_DEFAULT_PROPERTIES;

	ret = dwc3_core_probe(&probe_data);
	if (ret)
		return ret;

	appledwc->state = DWC3_APPLE_NO_CABLE;
	return 0;
}

static int dwc3_apple_core_init(struct dwc3_apple *appledwc)
{
	int ret;

	lockdep_assert_held(&appledwc->lock);

	switch (appledwc->state) {
	case DWC3_APPLE_PROBE_PENDING:
		ret = dwc3_apple_core_probe(appledwc);
		if (ret)
			dev_err(appledwc->dev, "Failed to probe DWC3 Core, err=%d\n", ret);
		break;
	case DWC3_APPLE_NO_CABLE:
		ret = dwc3_core_init(&appledwc->dwc);
		if (ret)
			dev_err(appledwc->dev, "Failed to initialize DWC3 Core, err=%d\n", ret);
		break;
	default:
		/* Unreachable unless there's a bug in this driver */
		WARN_ON_ONCE(1);
		ret = -EINVAL;
		break;
	}

	return ret;
}

static int dwc3_apple_init(struct dwc3_apple *appledwc, enum dwc3_apple_state state)
{
	int ret, ret_reset;

	lockdep_assert_held(&appledwc->lock);

	/*
	 * The USB2 PHY on this platform must be configured for host or device mode while it is
	 * still powered off and before dwc3 tries to access it. Otherwise, the new configuration
	 * will sometimes only take affect after the *next* time dwc3 is brought up which causes
	 * the connected device to just not work.
	 * The USB3 PHY must be configured later after dwc3 has already been initialized.
	 */
	switch (state) {
	case DWC3_APPLE_HOST:
		phy_set_mode(appledwc->dwc.usb2_generic_phy[0], PHY_MODE_USB_HOST);
		break;
	case DWC3_APPLE_DEVICE:
		phy_set_mode(appledwc->dwc.usb2_generic_phy[0], PHY_MODE_USB_DEVICE);
		break;
	default:
		/* Unreachable unless there's a bug in this driver */
		return -EINVAL;
	}

	ret = reset_control_deassert(appledwc->reset);
	if (ret) {
		dev_err(appledwc->dev, "Failed to deassert reset, err=%d\n", ret);
		return ret;
	}

	ret = dwc3_apple_core_init(appledwc);
	if (ret)
		goto reset_assert;

	/*
	 * Now that the core is initialized and already went through dwc3_core_soft_reset we can
	 * configure some unknown Apple-specific settings and then bring up xhci or gadget mode.
	 */
	dwc3_apple_setup_cio(appledwc);

	switch (state) {
	case DWC3_APPLE_HOST:
		appledwc->dwc.dr_mode = USB_DR_MODE_HOST;
		dwc3_apple_set_ptrcap(appledwc, DWC3_GCTL_PRTCAP_HOST);
		/*
		 * This platform requires SUSPHY to be enabled here already in order to properly
		 * configure the PHY and switch dwc3's PIPE interface to USB3 PHY. The USB2 PHY
		 * has already been configured to the correct mode earlier.
		 */
		dwc3_enable_susphy(&appledwc->dwc, true);
		phy_set_mode(appledwc->dwc.usb3_generic_phy[0], PHY_MODE_USB_HOST);
		ret = dwc3_host_init(&appledwc->dwc);
		if (ret) {
			dev_err(appledwc->dev, "Failed to initialize host, ret=%d\n", ret);
			goto core_exit;
		}

		break;
	case DWC3_APPLE_DEVICE:
		appledwc->dwc.dr_mode = USB_DR_MODE_PERIPHERAL;
		dwc3_apple_set_ptrcap(appledwc, DWC3_GCTL_PRTCAP_DEVICE);
		/*
		 * This platform requires SUSPHY to be enabled here already in order to properly
		 * configure the PHY and switch dwc3's PIPE interface to USB3 PHY. The USB2 PHY
		 * has already been configured to the correct mode earlier.
		 */
		dwc3_enable_susphy(&appledwc->dwc, true);
		phy_set_mode(appledwc->dwc.usb3_generic_phy[0], PHY_MODE_USB_DEVICE);
		ret = dwc3_gadget_init(&appledwc->dwc);
		if (ret) {
			dev_err(appledwc->dev, "Failed to initialize gadget, ret=%d\n", ret);
			goto core_exit;
		}
		break;
	default:
		/* Unreachable unless there's a bug in this driver */
		WARN_ON_ONCE(1);
		ret = -EINVAL;
		goto core_exit;
	}

	appledwc->state = state;
	/*
	 * With a cable connected the core and its PHY are one live unit that only a role
	 * change or an unplug takes down. Keep system sleep from power-gating it underneath
	 * xHCI, which would then find a dead core on resume.
	 */
	dev_pm_syscore_device(appledwc->dev, true);
	return 0;

core_exit:
	dwc3_core_exit(&appledwc->dwc);
reset_assert:
	ret_reset = reset_control_assert(appledwc->reset);
	if (ret_reset)
		dev_warn(appledwc->dev, "Failed to assert reset, err=%d\n", ret_reset);

	return ret;
}

static int dwc3_apple_exit(struct dwc3_apple *appledwc)
{
	int ret = 0;

	lockdep_assert_held(&appledwc->lock);

	switch (appledwc->state) {
	case DWC3_APPLE_PROBE_PENDING:
	case DWC3_APPLE_NO_CABLE:
		/* Nothing to do if we're already off */
		return 0;
	case DWC3_APPLE_DEVICE:
		dev_pm_syscore_device(appledwc->dev, false);
		dwc3_gadget_exit(&appledwc->dwc);
		break;
	case DWC3_APPLE_HOST:
		dev_pm_syscore_device(appledwc->dev, false);
		dwc3_host_exit(&appledwc->dwc);
		break;
	}

	/*
	 * This platform requires SUSPHY to be enabled in order to properly power down the PHY
	 * and switch dwc3's PIPE interface back to a dummy PHY (i.e. no USB3 support and USB2 via
	 * a different PHY connected through ULPI).
	 */
	dwc3_enable_susphy(&appledwc->dwc, true);
	dwc3_core_exit(&appledwc->dwc);
	appledwc->state = DWC3_APPLE_NO_CABLE;

	ret = reset_control_assert(appledwc->reset);
	if (ret) {
		dev_err(appledwc->dev, "Failed to assert reset, err=%d\n", ret);
		return ret;
	}

	return 0;
}

static int dwc3_usb_role_switch_set(struct usb_role_switch *sw, enum usb_role role)
{
	struct dwc3_apple *appledwc = usb_role_switch_get_drvdata(sw);
	int ret;

	guard(mutex)(&appledwc->lock);

	/*
	 * Skip role switches if appledwc is already in the desired state. The
	 * USB-C port controller on M2 and M1/M2 Pro/Max/Ultra devices issues
	 * additional interrupts which results in usb_role_switch_set_role()
	 * calls with the current role.
	 * Ignore those calls here to ensure the USB-C port controller and
	 * appledwc are in a consistent state.
	 * This matches the behaviour in __dwc3_set_mode().
	 * Do no handle USB_ROLE_NONE for DWC3_APPLE_NO_CABLE and
	 * DWC3_APPLE_PROBE_PENDING since that is no-op anyway.
	 */
	if (appledwc->state == DWC3_APPLE_HOST && role == USB_ROLE_HOST)
		return 0;
	if (appledwc->state == DWC3_APPLE_DEVICE && role == USB_ROLE_DEVICE)
		return 0;

	/*
	 * We need to tear all of dwc3 down and re-initialize it every time a cable is
	 * connected or disconnected or when the mode changes. See the documentation for enum
	 * dwc3_apple_state for details.
	 */
	ret = dwc3_apple_exit(appledwc);
	if (ret)
		return ret;

	switch (role) {
	case USB_ROLE_NONE:
		/* Nothing to do if no cable is connected */
		return 0;
	case USB_ROLE_HOST:
		return dwc3_apple_init(appledwc, DWC3_APPLE_HOST);
	case USB_ROLE_DEVICE:
		return dwc3_apple_init(appledwc, DWC3_APPLE_DEVICE);
	default:
		dev_err(appledwc->dev, "Invalid target role: %d\n", role);
		return -EINVAL;
	}
}

static enum usb_role dwc3_usb_role_switch_get(struct usb_role_switch *sw)
{
	struct dwc3_apple *appledwc = usb_role_switch_get_drvdata(sw);

	guard(mutex)(&appledwc->lock);

	switch (appledwc->state) {
	case DWC3_APPLE_HOST:
		return USB_ROLE_HOST;
	case DWC3_APPLE_DEVICE:
		return USB_ROLE_DEVICE;
	case DWC3_APPLE_NO_CABLE:
	case DWC3_APPLE_PROBE_PENDING:
		return USB_ROLE_NONE;
	default:
		/* Unreachable unless there's a bug in this driver */
		dev_err(appledwc->dev, "Invalid internal state: %d\n", appledwc->state);
		return USB_ROLE_NONE;
	}
}

/*
 * Suspend to RAM (aurora's dwc3-apple sleep, the path for a controller without a fixed hub, by
 * function): the SoC's power cut resets the core and its PHY, and the PHY's resume_early sets
 * the PHY up again with the controller in reset (phy-apple-atc s2r_assume_cut). So stop the
 * controller before the sleep, while everything is powered, as an unplug does, and start it in
 * the role it had once the system is back: the role switch skips a set to the current role, so
 * nothing else would deassert its reset. Devices enumerate again after the wake, and a mounted
 * USB disk loses its block device (the HCD goes before the freezer). Runs before the freezer,
 * where the sleep's target isn't known yet (pm_suspend_target_state is set after these
 * notifiers), so it goes by the state "mem" means now: writing "freeze" with deep selected
 * costs a USB restart, as aurora's. PM_POST_SUSPEND follows an abandoned sleep as well. Off by default: a daily sleep keeps a connected controller out of system
 * sleep (syscore), as before.
 */
static bool sleep_stop;
module_param(sleep_stop, bool, 0444);
MODULE_PARM_DESC(sleep_stop, "Stop the controller for a suspend to RAM and start it again after (with phy-apple-atc s2r_assume_cut)");

/*
 * Not inside the PM notifier chain: removing the xHCI there takes its devices with it, and a
 * driver that unregisters a PM notifier when closed (r8152, per open since 2016) then takes the
 * chain's rwsem for write under the same task's read: the entry deadlocks, with rtnl held
 * (tanabota m2pro-73-dp-s2r.md 12-05 13:25). The notifier queues the stop; a faux device under
 * a PM domain, registered before any xHCI child, waits for it in its .prepare (after the chain
 * and the freezer, before the children's prepare) and refuses the sleep if it failed. The start
 * after the sleep is queued behind it on the same ordered queue, never waited for in the chain.
 */
#define APPLE_ATC_USB2_KEEP2_ASK	(0x6b320000 | BIT(7))

/*
 * A kept port whose PHY is in a USB4/TBT tunnel (or DP only) or not in keep2's ports is stopped
 * instead: the tunnel goes down with the ACIO stop anyway, and only plain USB keeps its devices.
 */
static bool dwc3_apple_keep_asks(struct dwc3_apple *appledwc)
{
	struct phy *phy = appledwc->dwc.usb2_generic_phy[0];
	int ret;

	if (appledwc->state != DWC3_APPLE_HOST || !phy)
		return false;
	ret = phy_set_mode_ext(phy, PHY_MODE_USB_HOST, APPLE_ATC_USB2_KEEP2_ASK);
	if (ret)
		dev_info(appledwc->dev, "sleep: the port won't keep its host (%d), stopping it\n", ret);
	return !ret;
}

static void dwc3_apple_sleep_stop_work(struct work_struct *work)
{
	struct dwc3_apple *appledwc = container_of(work, struct dwc3_apple, sleep_stop_work);
	struct device *dev = appledwc->dev;
	int ret;

	guard(mutex)(&appledwc->lock);
	appledwc->sleep_stop_ret = 0;
	appledwc->sleep_state = appledwc->state;
	if (dwc3_apple_keeps(appledwc) && dwc3_apple_keep_asks(appledwc))
		return;
	if (appledwc->state != DWC3_APPLE_HOST && appledwc->state != DWC3_APPLE_DEVICE)
		return;
	ret = dwc3_apple_exit(appledwc);
	if (ret) {
		dev_err(dev, "refusing the sleep: the controller didn't stop: %d\n", ret);
		appledwc->sleep_stop_ret = ret;
		return;
	}
	/* A wakeup path would keep the domain on, and it's going away. */
	appledwc->sleep_wakeup = device_may_wakeup(dev);
	device_set_wakeup_enable(dev, false);
	appledwc->sleep_stopped = true;
}

static void dwc3_apple_sleep_start_work(struct work_struct *work)
{
	struct dwc3_apple *appledwc = container_of(work, struct dwc3_apple, sleep_start_work);
	struct device *dev = appledwc->dev;
	int ret;

	guard(mutex)(&appledwc->lock);
	if (!appledwc->sleep_stopped)
		return;
	appledwc->sleep_stopped = false;
	device_set_wakeup_enable(dev, appledwc->sleep_wakeup);
	/* A role change during the sleep went through the role switch already. */
	if (appledwc->state != DWC3_APPLE_NO_CABLE)
		return;
	ret = dwc3_apple_init(appledwc, appledwc->sleep_state);
	if (ret)
		dev_err(dev, "Failed to start after sleep, err=%d\n", ret);
}

static int dwc3_apple_sleep_prepare(struct device *fdev)
{
	struct dwc3_apple *appledwc = dev_get_drvdata(fdev);

	if (!appledwc)
		return 0;
	flush_work(&appledwc->sleep_stop_work);
	return appledwc->sleep_stop_ret;
}

static struct dev_pm_domain dwc3_apple_sleep_pmd = {
	.ops = { .prepare = dwc3_apple_sleep_prepare },
};

/* Set while the faux device is unbound: a bound device can't change its domain */
static int dwc3_apple_sleep_fdev_probe(struct faux_device *fdev)
{
	dev_pm_domain_set(&fdev->dev, &dwc3_apple_sleep_pmd);
	return 0;
}

static const struct faux_device_ops dwc3_apple_sleep_fdev_ops = {
	.probe = dwc3_apple_sleep_fdev_probe,
};

static void dwc3_apple_sleep_fdev_destroy(void *data)
{
	faux_device_destroy(data);
}

static int dwc3_apple_pm_notify(struct notifier_block *nb, unsigned long action, void *unused)
{
	struct dwc3_apple *appledwc = container_of(nb, struct dwc3_apple, pm_nb);

	switch (action) {
	case PM_SUSPEND_PREPARE:
		if (pm_suspend_default_s2idle())
			break;
		queue_work(appledwc->sleep_wq, &appledwc->sleep_stop_work);
		break;
	case PM_POST_SUSPEND:
		queue_work(appledwc->sleep_wq, &appledwc->sleep_start_work);
		break;
	default:
		break;
	}

	return NOTIFY_DONE;
}

/*
 * Suspend to RAM with the host kept (sleep_keep_hcd, with sleep_stop off and phy-apple-atc's
 * s2r_assume_cut on). The glue stays a syscore device, so the xHCI device under it suspends and
 * resumes as on any platform: its suspend halts the controller and saves its state. A real
 * power cut then resets the core, its Apple registers and the PHY; the PHY's resume_early sets
 * the PHY up again in its tracked mode and leaves the core held in reset. Without this, xHCI's
 * resume found its restore failed (SRE) and started the controller over on a core that was
 * never set up again and a PIPE still on the dummy backend: running, but its next suspend
 * could not halt it (the second sleep's "Clearing Run/Stop bit failed -110", bench and NixOS).
 *
 * Here, before xHCI touches the core: a core still in reset, or out of it without the GUID
 * dwc3_core_init() wrote, lost its state; take it out of reset and set it up again the way
 * dwc3_apple_init() does, without the host (the PHYs and the xHCI device stay), then tell
 * xHCI it lost power (a positive return): xhci_resume() resets and starts the controller over,
 * and usbcore's persist resets the devices back in place, so a mounted USB disk keeps its block
 * device. A core that kept its state (s2idle, an aborted sleep) is left to xHCI's restore.
 *
 * No appledwc->lock: dpm holds the xHCI device's lock here, and a role change that takes the
 * glue's lock waits for that one to remove the host (AB-BA). A role change can't touch the core
 * before it has removed the host, which waits for this resume.
 */
module_param(sleep_keep_hcd, bool, 0444);
MODULE_PARM_DESC(sleep_keep_hcd, "Keep the xHCI host over a suspend to RAM and set the core up again after a power cut (with phy-apple-atc s2r_assume_cut; without sleep_stop, or with it and sleep_keep_atc)");
module_param(sleep_keep_atc, uint, 0444);
MODULE_PARM_DESC(sleep_keep_atc, "With sleep_keep_hcd: keep only these ATC ports (bit N: atcN), the others follow sleep_stop");

static int dwc3_apple_core_reinit(struct dwc3_apple *appledwc)
{
	struct dwc3 *dwc = &appledwc->dwc;
	int i, ret;

	ret = reset_control_deassert(appledwc->reset);
	if (ret)
		return ret;
	ret = dwc3_core_init(dwc);
	if (ret)
		return ret;
	/* dwc3_core_init() took PHY references the core holds already (aurora's). */
	for (i = 0; i < dwc->num_usb3_ports; i++) {
		phy_power_off(dwc->usb3_generic_phy[i]);
		phy_exit(dwc->usb3_generic_phy[i]);
	}
	for (i = 0; i < dwc->num_usb2_ports; i++) {
		phy_power_off(dwc->usb2_generic_phy[i]);
		phy_exit(dwc->usb2_generic_phy[i]);
	}

	/*
	 * Host mode once the core is out of reset, as the root hub selects it at a plug: selected
	 * before, on a PHY the restore already runs, the USB2 port sees no connection for the
	 * session (aurora 154e31b133ab; the Dell's USB2 hub after a wake, 12-03).
	 */
	phy_set_mode(dwc->usb2_generic_phy[0], PHY_MODE_USB_HOST);
	dwc3_apple_setup_cio(appledwc);
	dwc3_apple_set_ptrcap(appledwc, DWC3_GCTL_PRTCAP_HOST);
	dwc3_enable_susphy(dwc, true);
	/* The PHY's restore left the PIPE parked: route it to USB3 before xHCI starts. */
	ret = phy_set_mode(dwc->usb3_generic_phy[0], PHY_MODE_USB_HOST);
	if (ret)
		dev_warn(appledwc->dev, "USB3 PHY setup failed after the power cut, USB2 only: %d\n",
			 ret);
	return 0;
}

/*
 * Bench (Tanabota keep2, with sleep_keep_hcd and phy-apple-atc s2r_assume_cut): a USB device kept
 * across a suspend to RAM the way macOS 13 keeps it on t6020 (Tanabota
 * notes/sleep/m2pro-73-usb-keep2.md; aurora #2072's J714s hibernation, ported by function).
 * Bit 0 (arm A): before xHCI's halt and save (CSS) the core's globals are saved and GUID marked;
 * the PHY suspends the USB2 PHY (MISCTUNE refclk gate, CTL 0) instead of powering it off and holds
 * the core in reset; at the wake the PHY gives the USB2 PHY back and releases the reset, and
 * here a core that lost its registers gets its globals written back with no dwc3_core_init()
 * soft reset, then xHCI restores its state (CRS) instead of starting over.
 * Bit 1 (arm B, implies A): plus GCTL's hibernation enable and the usb-drd's power control
 * handshake in the PHY (D3 at the entry, D0 at the wake).
 * Any failure falls back to the core set up again and xHCI starting over (sleep_keep_hcd's).
 */
static unsigned int keep2;
module_param(keep2, uint, 0644);
MODULE_PARM_DESC(keep2, "bench: keep a USB device across a suspend to RAM as macOS (bit 0: USB2 PHY suspended and the globals restored without a soft reset; bit 1: plus the power control D3/D0)");

/* The usb2 PHY's set_mode submode that hands phy-apple-atc this sleep's keep2 arms */
#define APPLE_ATC_USB2_KEEP2		0x6b320000
#define DWC3_APPLE_KEEP2_GUID		0x6b320002
#define DWC3_APPLE_HIB_PWRDNSCALE	0xd

/* Written back in dwc3_core_init()'s order; GUID last */
static const u32 dwc3_apple_keep2_offs[] = {
	DWC3_GSBUSCFG0, DWC3_GSBUSCFG1, DWC3_GUSB2PHYCFG(0), DWC3_GUSB3PIPECTL(0), DWC3_GCTL,
	DWC3_GUCTL, DWC3_GUCTL1, DWC3_GUCTL2, DWC3_GUCTL3, DWC3_GFLADJ, DWC3_GTXTHRCFG,
	DWC3_GRXTHRCFG, DWC3_GEVNTADRLO(0), DWC3_GEVNTADRHI(0), DWC3_GEVNTSIZ(0),
};
static_assert(ARRAY_SIZE(dwc3_apple_keep2_offs) <= ARRAY_SIZE(((struct dwc3_apple *)0)->keep2_regs));

/* No appledwc->lock, as pre_host_resume: dpm holds the xHCI device's lock */
static int dwc3_apple_pre_host_suspend(struct dwc3 *dwc)
{
	struct dwc3_apple *appledwc = to_dwc3_apple(dwc);
	unsigned int bits = keep2 & 3;
	int i, ret;
	u32 reg;

	appledwc->keep2_bits = 0;
	if (!bits || READ_ONCE(appledwc->state) != DWC3_APPLE_HOST ||
	    pm_suspend_target_state != PM_SUSPEND_MEM)
		return 0;
	if (bits & 2)
		bits |= 1;
	if (reset_control_status(appledwc->reset) != 0) {
		dev_info(appledwc->dev, "keep2: off: the core is not running\n");
		return 0;
	}

	if (bits & 2) {
		/* macOS sets these at the core's start: without them D3 saves nothing (#2072) */
		reg = dwc3_readl(dwc, DWC3_GCTL);
		reg &= ~DWC3_GCTL_PWRDNSCALE_MASK;
		reg |= DWC3_GCTL_PWRDNSCALE(DWC3_APPLE_HIB_PWRDNSCALE) | DWC3_GCTL_GBLHIBERNATIONEN;
		dwc3_writel(dwc, DWC3_GCTL, reg);
	}
	for (i = 0; i < ARRAY_SIZE(dwc3_apple_keep2_offs); i++)
		appledwc->keep2_regs[i] = dwc3_readl(dwc, dwc3_apple_keep2_offs[i]);

	ret = phy_set_mode_ext(dwc->usb2_generic_phy[0], PHY_MODE_USB_HOST,
			       APPLE_ATC_USB2_KEEP2 | bits);
	if (ret) {
		dev_info(appledwc->dev, "keep2: off: the PHY refused the arms (%d), sleep_keep_hcd's path\n",
			 ret);
		return 0;
	}
	dwc3_writel(dwc, DWC3_GUID, DWC3_APPLE_KEEP2_GUID);
	appledwc->keep2_bits = bits;
	dev_info(appledwc->dev, "keep2: entry, arm %s: globals saved (GCTL %#x, GUSB2PHYCFG %#x), GUID marked\n",
		 bits & 2 ? "B" : "A", appledwc->keep2_regs[4], appledwc->keep2_regs[2]);
	return 0;
}

/* The core's globals written back after it lost its registers, with no core soft reset (#2072) */
static void dwc3_apple_keep2_restore(struct dwc3_apple *appledwc)
{
	struct dwc3 *dwc = &appledwc->dwc;
	int i;

	for (i = 0; i < ARRAY_SIZE(dwc3_apple_keep2_offs); i++)
		dwc3_writel(dwc, dwc3_apple_keep2_offs[i], appledwc->keep2_regs[i]);
	dwc3_writel(dwc, DWC3_GUID, LINUX_VERSION_CODE);
	dwc3_apple_setup_cio(appledwc);
	dwc3_apple_set_ptrcap(appledwc, DWC3_GCTL_PRTCAP_HOST);
}

static int dwc3_apple_keep2_resume(struct dwc3_apple *appledwc, unsigned int bits)
{
	struct dwc3 *dwc = &appledwc->dwc;
	int held, ret;
	bool kept, restored;
	u32 guid, gctl;

	held = reset_control_status(appledwc->reset);
	if (held < 0) {
		/* The PHY found the core unpowered after D3: an access would be an SError */
		dev_err(appledwc->dev, "keep2: fail: the PHY reports the core unpowered (%d), xHCI kept away\n",
			held);
		return -EIO;
	}
	if (held) {
		ret = dwc3_apple_core_reinit(appledwc);
		if (ret) {
			dev_err(appledwc->dev, "keep2: fail: fallback core reinit failed: %d\n", ret);
			return ret;
		}
		dev_info(appledwc->dev, "keep2: fallback: the PHY restored the old way (core held in reset), core set up again, xHCI starts over\n");
		return 1;
	}

	/*
	 * Read before any write. With pwrctl kept across the cut (pmVC bit 0, Tanabota 11-30), the D3 -> D0 exit
	 * restores the globals by itself: macOS's W-g reads GCTL 0x691006 after its D0 with GUID back at its reset
	 * value 0x12345678, and macOS writes no globals before its CRS. So GCTL as saved means kept; GUID does not
	 * tell (the hibernation restore leaves it out), and rewriting the globals (PRTCAP among them) may disturb
	 * the restore.
	 */
	gctl = dwc3_readl(dwc, DWC3_GCTL);
	guid = dwc3_readl(dwc, DWC3_GUID);
	restored = (bits & 2) && gctl == appledwc->keep2_regs[4];
	kept = guid == DWC3_APPLE_KEEP2_GUID || restored;
	if (guid == DWC3_APPLE_KEEP2_GUID)
		dwc3_writel(dwc, DWC3_GUID, LINUX_VERSION_CODE);
	else if (!restored)
		dwc3_apple_keep2_restore(appledwc);
	if (!restored)
		dwc3_enable_susphy(dwc, true);
	/* A PHY restored after the cut parked the PIPE: route it to USB3 before xHCI starts (no-op if up). */
	ret = phy_set_mode(dwc->usb3_generic_phy[0], PHY_MODE_USB_HOST);
	if (ret)
		dev_warn(appledwc->dev, "keep2: USB3 PHY setup failed after the sleep, USB2 only: %d\n", ret);
	dev_info(appledwc->dev, "keep2: wake, arm %s: core %s (GUID %#x, GCTL %#x read first, %#x now), no soft reset, xHCI restores its state\n",
		 bits & 2 ? "B" : "A",
		 restored ? "restored by the D0 exit (GCTL as saved): no global writes, as macOS" :
		 kept ? "kept its registers" : "lost them: globals written back",
		 guid, gctl, dwc3_readl(dwc, DWC3_GCTL));
	appledwc->keep2_link_wait = true;
	return 0;
}

static int dwc3_apple_pre_host_resume(struct dwc3 *dwc)
{
	struct dwc3_apple *appledwc = to_dwc3_apple(dwc);
	unsigned int bits = appledwc->keep2_bits;
	int held, ret;
	u32 guid = 0;

	appledwc->keep2_bits = 0;
	if (READ_ONCE(appledwc->state) != DWC3_APPLE_HOST)
		return 0;
	if (bits)
		return dwc3_apple_keep2_resume(appledwc, bits);
	held = reset_control_status(appledwc->reset);
	if (held < 0) {
		dev_err(appledwc->dev, "keep_hcd: no reset status (%d): xHCI resumes as it is\n", held);
		return 0;
	}
	if (!held) {
		guid = dwc3_readl(dwc, DWC3_GUID);
		if (guid == LINUX_VERSION_CODE)
			return 0;
	}
	ret = dwc3_apple_core_reinit(appledwc);
	if (ret) {
		dev_err(appledwc->dev, "keep_hcd: the core didn't come back after the power cut: %d\n",
			ret);
		return ret;
	}
	dev_info(appledwc->dev, "keep_hcd: core set up again after the power cut (reset %s, GUID %#x, firmware resume %s), xHCI starts over\n",
		 held ? "held" : "released", guid, pm_resume_via_firmware() ? "yes" : "no");
	return 1;
}

/*
 * A kept SS link comes back through Inactive/Polling/Recovery after the D0 exit and settles in U3
 * (or Resume) a little later. The hub reads the port right after xHCI's resume: caught Inactive it
 * takes the device for gone (reset-resume, failed warm reset, disconnect), 140 ms later the port reads
 * U3 again (Tanabota 12-05 sleep 14). Wait for the links to settle before the root hubs resume.
 */
#define KEEP2_LINK_WAIT_MS	300
#define XHCI_PORTSC_PLS(v)	(((v) >> 5) & 0xf)
#define XHCI_PORTSC_SPEED(v)	(((v) >> 10) & 0xf)

static void dwc3_apple_post_host_resume(struct dwc3 *dwc, void __iomem *xhci_regs)
{
	struct dwc3_apple *appledwc = to_dwc3_apple(dwc);
	void __iomem *ports;
	u32 first[8], last[8];
	u8 path[8][6], steps[8];
	unsigned int n, i, j, waiting;
	ktime_t start;

	if (!appledwc->keep2_link_wait || !xhci_regs)
		return;
	appledwc->keep2_link_wait = false;
	ports = xhci_regs + readb(xhci_regs) + 0x400;
	n = min(readl(xhci_regs + 4) >> 24, (u32)ARRAY_SIZE(first));
	start = ktime_get();
	for (i = 0; i < n; i++) {
		first[i] = last[i] = readl(ports + 0x10 * i);
		path[i][0] = XHCI_PORTSC_PLS(first[i]);
		steps[i] = 1;
	}
	do {
		waiting = 0;
		for (i = 0; i < n; i++) {
			unsigned int pls;

			last[i] = readl(ports + 0x10 * i);
			pls = XHCI_PORTSC_PLS(last[i]);
			if (pls != path[i][steps[i] - 1] && steps[i] < ARRAY_SIZE(path[i]))
				path[i][steps[i]++] = pls;
			/* Inactive, Polling, Recovery: the link is still training */
			if (pls == 6 || pls == 7 || pls == 8)
				waiting++;
			/* Resume on a SuperSpeed port: the remote wake is not in U0 yet */
			if (pls == 15 && XHCI_PORTSC_SPEED(last[i]) >= 4)
				waiting++;
		}
		if (!waiting)
			break;
		usleep_range(1000, 2000);
	} while (ktime_ms_delta(ktime_get(), start) < KEEP2_LINK_WAIT_MS);
	for (i = 0; i < n; i++) {
		char buf[24];
		int len = 0;

		for (j = 0; j < steps[i]; j++)
			len += scnprintf(buf + len, sizeof(buf) - len, "%s%u", j ? ">" : "", path[i][j]);
		dev_info(appledwc->dev, "keep2: wake, port %u link: PORTSC %#x -> %#x, PLS %s after %lld ms%s\n",
			 i + 1, first[i], last[i], buf,
			 ktime_ms_delta(ktime_get(), start), waiting ? ", still training" : "");
	}
}

static const struct dwc3_glue_ops dwc3_apple_keep_glue_ops = {
	.pre_host_suspend = dwc3_apple_pre_host_suspend,
	.pre_host_resume = dwc3_apple_pre_host_resume,
	.post_host_resume = dwc3_apple_post_host_resume,
};

static void dwc3_apple_pm_notifier_remove(void *data)
{
	struct dwc3_apple *appledwc = data;

	unregister_pm_notifier(&appledwc->pm_nb);
}

static int dwc3_apple_setup_role_switch(struct dwc3_apple *appledwc)
{
	struct usb_role_switch_desc dwc3_role_switch = { NULL };

	dwc3_role_switch.fwnode = dev_fwnode(appledwc->dev);
	dwc3_role_switch.set = dwc3_usb_role_switch_set;
	dwc3_role_switch.get = dwc3_usb_role_switch_get;
	dwc3_role_switch.driver_data = appledwc;
	appledwc->role_sw = usb_role_switch_register(appledwc->dev, &dwc3_role_switch);
	if (IS_ERR(appledwc->role_sw))
		return PTR_ERR(appledwc->role_sw);

	return 0;
}

static int dwc3_apple_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dwc3_apple *appledwc;
	int ret;

	appledwc = devm_kzalloc(&pdev->dev, sizeof(*appledwc), GFP_KERNEL);
	if (!appledwc)
		return -ENOMEM;

	appledwc->dev = &pdev->dev;
	mutex_init(&appledwc->lock);

	appledwc->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(appledwc->reset))
		return dev_err_probe(&pdev->dev, PTR_ERR(appledwc->reset),
				     "Failed to get reset control\n");

	ret = reset_control_assert(appledwc->reset);
	if (ret) {
		dev_err(&pdev->dev, "Failed to assert reset, err=%d\n", ret);
		return ret;
	}

	appledwc->mmio_resource = platform_get_resource_byname(pdev, IORESOURCE_MEM, "dwc3-core");
	if (!appledwc->mmio_resource) {
		dev_err(dev, "Failed to get DWC3 MMIO\n");
		return -EINVAL;
	}

	appledwc->apple_regs = devm_platform_ioremap_resource_byname(pdev, "dwc3-apple");
	if (IS_ERR(appledwc->apple_regs))
		return dev_err_probe(dev, PTR_ERR(appledwc->apple_regs),
				     "Failed to map Apple-specific MMIO\n");

	/*
	 * On this platform, DWC3 can only be brought up after parts of the PHY have been
	 * initialized with knowledge of the target mode and cable orientation from typec_set_mux.
	 * Since this has not happened here we cannot setup DWC3 yet and instead defer this until
	 * the first cable is connected. See the documentation for enum dwc3_apple_state for
	 * details.
	 */
	appledwc->state = DWC3_APPLE_PROBE_PENDING;

	if (sleep_stop) {
		appledwc->sleep_wq = devm_alloc_ordered_workqueue(dev, "%s-sleep", 0, dev_name(dev));
		if (!appledwc->sleep_wq)
			return -ENOMEM;
		INIT_WORK(&appledwc->sleep_stop_work, dwc3_apple_sleep_stop_work);
		INIT_WORK(&appledwc->sleep_start_work, dwc3_apple_sleep_start_work);
		appledwc->sleep_fdev = faux_device_create(dev_name(dev), NULL, &dwc3_apple_sleep_fdev_ops);
		if (!appledwc->sleep_fdev)
			return -ENOMEM;
		ret = devm_add_action_or_reset(dev, dwc3_apple_sleep_fdev_destroy,
					       appledwc->sleep_fdev);
		if (ret)
			return ret;
		dev_set_drvdata(&appledwc->sleep_fdev->dev, appledwc);
		appledwc->pm_nb.notifier_call = dwc3_apple_pm_notify;
		ret = register_pm_notifier(&appledwc->pm_nb);
		if (ret)
			return dev_err_probe(dev, ret, "Failed to register the sleep notifier\n");
		ret = devm_add_action_or_reset(dev, dwc3_apple_pm_notifier_remove, appledwc);
		if (ret)
			return ret;
	}

	ret = dwc3_apple_setup_role_switch(appledwc);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "Failed to setup role switch\n");

	return 0;
}

static void dwc3_apple_remove(struct platform_device *pdev)
{
	struct dwc3 *dwc = platform_get_drvdata(pdev);
	struct dwc3_apple *appledwc = to_dwc3_apple(dwc);

	/* No sleep restarts a core being removed (the devm action's second unregister is a no-op) */
	if (sleep_stop)
		unregister_pm_notifier(&appledwc->pm_nb);

	guard(mutex)(&appledwc->lock);

	usb_role_switch_unregister(appledwc->role_sw);

	/*
	 * If we're still in DWC3_APPLE_PROBE_PENDING we never got any cable connected event and
	 * dwc3_core_probe was never called and there's hence no need to call dwc3_core_remove.
	 * dwc3_apple_exit can be called unconditionally because it checks the state itself.
	 */
	dwc3_apple_exit(appledwc);
	if (appledwc->state != DWC3_APPLE_PROBE_PENDING)
		dwc3_core_remove(&appledwc->dwc);
}

static const struct of_device_id dwc3_apple_of_match[] = {
	{ .compatible = "apple,t8103-dwc3" },
	{}
};
MODULE_DEVICE_TABLE(of, dwc3_apple_of_match);

static struct platform_driver dwc3_apple_driver = {
	.probe		= dwc3_apple_probe,
	.remove		= dwc3_apple_remove,
	.driver		= {
		.name	= "dwc3-apple",
		.of_match_table	= dwc3_apple_of_match,
	},
};

module_platform_driver(dwc3_apple_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Sven Peter <sven@kernel.org>");
MODULE_DESCRIPTION("DesignWare DWC3 Apple Silicon Glue Driver");
