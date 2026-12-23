/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * The AGX vote's decisions, plain functions so a host test can drive them (tools/asahi/pmp-agx-busy-test.c).
 *
 * The GPU driver reports its operations in flight (begin/end edges). Each window the busy time is integrated into a
 * percentage of the window. The vote raises soc-device AGX's PS request when a window is at or above the threshold
 * (threshold 0: any activity, aurora 895c1acc's t6001 vote) and drops it once no window has been above it for idle_ms.
 * Not aurora's pmp-agx-vote.h (895c1acc, 049c63e8: T6000/T6001, any operation in flight + idle_ms, no load gate): the
 * entry points (apple_pmp_agx_activity_begin/end) and the pmp_report.agx_vote_idle_ms parameter keep its names.
 */
#ifndef _PMP_AGX_BUSY_H_
#define _PMP_AGX_BUSY_H_

#ifndef __KERNEL__
#include <stdbool.h>
#include <stdint.h>
typedef uint64_t u64;
#endif

enum agx_vote_act {
	AGX_VOTE_KEEP,
	AGX_VOTE_RAISE,
	AGX_VOTE_DROP,
};

/* Busy share of a window in percent (0..100); a window of 0 ns counts as idle */
static inline unsigned int agx_vote_pct(u64 busy_ns, u64 span_ns)
{
	if (!span_ns)
		return 0;
	if (busy_ns >= span_ns)
		return 100;
	return (unsigned int)(busy_ns * 100 / span_ns);
}

/* Whether a window counts as busy: at or above @thresh percent, or any activity at all when @thresh is 0 */
static inline bool agx_vote_above(unsigned int pct, bool active, unsigned int thresh)
{
	return thresh ? pct >= thresh : active;
}

/*
 * @raised: the request is set now; @above: this window counts as busy; @now_ns, @last_above_ns: the time now and of
 * the last busy window (the caller updates it after a busy window); @idle_ms: how long without a busy window before
 * the drop.
 */
static inline enum agx_vote_act agx_vote_decide(bool raised, bool above, u64 now_ns, u64 last_above_ns,
						unsigned int idle_ms)
{
	if (above)
		return raised ? AGX_VOTE_KEEP : AGX_VOTE_RAISE;
	if (raised && now_ns - last_above_ns >= (u64)idle_ms * 1000000)
		return AGX_VOTE_DROP;
	return AGX_VOTE_KEEP;
}

#endif
