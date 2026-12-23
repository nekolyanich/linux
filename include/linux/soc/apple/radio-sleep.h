/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_SOC_APPLE_RADIO_SLEEP_H
#define _LINUX_SOC_APPLE_RADIO_SLEEP_H

#include <linux/errno.h>
#include <linux/types.h>

struct device;

/*
 * Aurora's managed radio sleep (pcie-apple on J713) is not in this tree: no
 * endpoint sits below a managed-radio host, so every hook is the no-op of
 * aurora's !CONFIG_PCIE_APPLE branch.
 */
static inline bool apple_radio_sleep_managed(struct device *dev) { return false; }
static inline bool apple_radio_sleep_owned(struct device *dev) { return false; }
static inline int apple_radio_sleep_endpoint_prepare(struct device *dev,
						     void (*finish)(struct device *dev))
{
	return 0;
}
static inline int apple_radio_sleep_endpoint_suspended(struct device *dev) { return 0; }
static inline int apple_radio_sleep_endpoint_resume(struct device *dev) { return 0; }
static inline void apple_radio_sleep_endpoint_resumed(struct device *dev, int result) { }

#endif
