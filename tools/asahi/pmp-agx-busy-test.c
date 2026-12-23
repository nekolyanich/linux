// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Host test of drivers/pmdomain/apple/pmp-agx-busy.h: cc -I drivers/pmdomain/apple -o /tmp/t tools/asahi/pmp-agx-busy-test.c && /tmp/t
 * Drives the vote with 50 ms windows of a given busy share and checks when it raises and drops.
 */
#include <stdio.h>
#include "pmp-agx-busy.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

#define MS 1000000ULL

/* Run @n windows of @busy_pct each from @t; returns the state, updates *t, *last; counts raises/drops */
static int run(int raised, int n, unsigned int busy_pct, unsigned int thresh, unsigned int idle_ms, u64 *t, u64 *last,
	       int *raises, int *drops)
{
	for (int i = 0; i < n; i++) {
		u64 span = 50 * MS;
		unsigned int pct = agx_vote_pct(span * busy_pct / 100, span);
		int above = agx_vote_above(pct, busy_pct > 0, thresh);

		*t += span;
		if (above)
			*last = *t;
		switch (agx_vote_decide(raised, above, *t, *last, idle_ms)) {
		case AGX_VOTE_RAISE: raised = 1; (*raises)++; break;
		case AGX_VOTE_DROP: raised = 0; (*drops)++; break;
		case AGX_VOTE_KEEP: break;
		}
	}
	return raised;
}

int main(void)
{
	u64 t = 1000 * MS, last = 0;
	int r = 0, ra = 0, dr = 0;

	CHECK(agx_vote_pct(0, 0) == 0);
	CHECK(agx_vote_pct(60, 50) == 100);
	CHECK(agx_vote_pct(25, 100) == 25);
	CHECK(agx_vote_above(49, 1, 50) == 0 && agx_vote_above(50, 1, 50) == 1);
	CHECK(agx_vote_above(0, 1, 0) == 1 && agx_vote_above(0, 0, 0) == 0);

	/* compositing-like 15% busy for 10 s: threshold 50 never raises */
	r = run(r, 200, 15, 50, 250, &t, &last, &ra, &dr);
	CHECK(r == 0 && ra == 0);
	/* the same with threshold 0 (aurora): raises at once, holds */
	r = run(r, 200, 15, 0, 250, &t, &last, &ra, &dr);
	CHECK(r == 1 && ra == 1 && dr == 0);
	/* idle: drops after 250 ms (5 windows), not before */
	r = run(r, 4, 0, 0, 250, &t, &last, &ra, &dr);
	CHECK(r == 1 && dr == 0);
	r = run(r, 1, 0, 0, 250, &t, &last, &ra, &dr);
	CHECK(r == 0 && dr == 1);
	/* compute 95%: threshold 50 raises in the first window */
	ra = dr = 0;
	r = run(r, 1, 95, 50, 250, &t, &last, &ra, &dr);
	CHECK(r == 1 && ra == 1);
	/* a dip to 20% for 200 ms keeps it, then back to 95% */
	r = run(r, 4, 20, 50, 250, &t, &last, &ra, &dr);
	r = run(r, 2, 95, 50, 250, &t, &last, &ra, &dr);
	CHECK(r == 1 && ra == 1 && dr == 0);
	/* light load after compute: drops after 250 ms of 20% windows */
	r = run(r, 5, 20, 50, 250, &t, &last, &ra, &dr);
	CHECK(r == 0 && dr == 1);
	/* mutant control: a decide that ignores idle_ms would drop at once */
	CHECK(agx_vote_decide(1, 0, t, t - 249 * MS, 250) == AGX_VOTE_KEEP);
	CHECK(agx_vote_decide(1, 0, t, t - 250 * MS, 250) == AGX_VOTE_DROP);
	CHECK(agx_vote_decide(0, 0, t, 0, 250) == AGX_VOTE_KEEP);

	printf("%s (%d fails)\n", fails ? "FAILED" : "passed", fails);
	return !!fails;
}
