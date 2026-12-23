/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef _LINUX_SOC_APPLE_PMP_REPORT_H_
#define _LINUX_SOC_APPLE_PMP_REPORT_H_

#include <linux/errno.h>
#include <linux/types.h>

#if IS_ENABLED(CONFIG_APPLE_PMP_REPORT)
/* A request in the PMP report outside genpd, locked against its entries, acknowledged */
int apple_pmp_report_set(unsigned int id, bool enable);
/* GPU busy edges for the CPU memory floor (aurora's drm/asahi calls them; ours does not yet) */
void apple_pmp_floor_gpu_activity(bool busy);
void apple_pmp_floor_gpu_account(u64 start, u64 end, u64 hz, u64 busy_ns,
				unsigned int pct);
/* GPU operations in flight, for the AGX request's auto mode (drm/asahi's start_op/end_op); any context */
void apple_pmp_agx_activity_begin(void);
void apple_pmp_agx_activity_end(void);
#else
static inline int apple_pmp_report_set(unsigned int id, bool enable)
{
	return -ENODEV;
}

static inline void apple_pmp_floor_gpu_activity(bool busy)
{
}

static inline void apple_pmp_floor_gpu_account(u64 start, u64 end, u64 hz, u64 busy_ns,
					       unsigned int pct)
{
}

static inline void apple_pmp_agx_activity_begin(void)
{
}

static inline void apple_pmp_agx_activity_end(void)
{
}
#endif

struct device_node;

/* Not in this tree: only aurora's ANE H16 backend calls it (never on T6020/H14). */
static inline int apple_pmp_report_wait_running(struct device_node *report_np, unsigned int timeout_ms)
{
	return -EOPNOTSUPP;
}

#endif
