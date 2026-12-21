/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/* Copyright 2026 Ryan Murray (dcp_binary64_ratio(), aurora 43f112d0) */

#ifndef __APPLE_DCP_EDR_H__
#define __APPLE_DCP_EDR_H__

#include <linux/bits.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/types.h>

/*
 * EDR headroom H in 16.16: 1.0 is SDR white at the panel level. A swap asks
 * for brightness SDR white x H and scales the picture by 1 / H.
 */
#define DCP_EDR_UNITY		0x10000U
/*
 * macOS 13.7.8 on the J416 panel steps H x1.01166 per swap, from 1 up to the
 * ADT's EDRPotentialHeadroom (16.0 in 239 swaps; notes/display/panel-edr-macos.md).
 */
#define DCP_EDR_STEP_UP		66301U

/* The binary64 nearest @num / @den, for small positive integers. */
static inline u64 dcp_binary64_ratio(u64 num, u64 den)
{
	u64 mantissa = 0;
	int exponent = 0;

	while (num >= 2 * den) {
		den <<= 1;
		exponent++;
	}
	while (num < den) {
		num <<= 1;
		exponent--;
	}
	/* den <= num < 2 den: 53 quotient bits, then round to nearest */
	for (unsigned int i = 0; i < 53; i++) {
		mantissa <<= 1;
		if (num >= den) {
			mantissa |= 1;
			num -= den;
		}
		num <<= 1;
	}
	if (num >= den && ++mantissa == 1ULL << 53) {
		mantissa >>= 1;
		exponent++;
	}
	return (u64)(exponent + 1023) << 52 | (mantissa & GENMASK_ULL(51, 0));
}

/*
 * The binary64 @bits (a positive normal number) times @num / @den, with
 * @num / @den between 2^-20 and 2^10, truncated to 53 bits.
 */
static inline u64 dcp_binary64_scale(u64 bits, u32 num, u32 den)
{
	int exponent = (bits >> 52) & 0x7ff;
	u64 m = (bits & GENMASK_ULL(51, 0)) | BIT_ULL(52);

	m = mul_u64_u64_div_u64(m, num, den);
	if (!m)
		return 0;
	while (m >= BIT_ULL(53)) {
		m >>= 1;
		exponent++;
	}
	while (m < BIT_ULL(52)) {
		m <<= 1;
		exponent--;
	}
	return (u64)exponent << 52 | (m & GENMASK_ULL(51, 0));
}

/* The binary64 nit value @bits (2..65535 nits) in millinits. */
static inline u64 dcp_binary64_millinits(u64 bits)
{
	int exponent = (bits >> 52) & 0x7ff;
	u64 m = (bits & GENMASK_ULL(51, 0)) | BIT_ULL(52);

	if (exponent < 1023 || exponent > 1038)
		return 0;
	return (m * 1000) >> (1075 - exponent);
}

/* The headroom the panel has above @white_mn millinits: peak / white, 1..@ceiling. */
static inline u32 dcp_edr_target(u32 peak_nits, u64 white_mn, u32 ceiling)
{
	u64 target;

	if (!white_mn)
		return DCP_EDR_UNITY;
	target = div64_u64((u64)peak_nits * 1000 * DCP_EDR_UNITY, white_mn);
	return clamp_t(u64, target, DCP_EDR_UNITY, ceiling);
}

/* The headroom for the next swap: up one step per swap, down at once. */
static inline u32 dcp_edr_next(u32 cur, u32 target)
{
	if (target <= cur)
		return target;
	return min_t(u64, ((u64)cur * DCP_EDR_STEP_UP >> 16) + 1, target);
}

#endif /* __APPLE_DCP_EDR_H__ */
