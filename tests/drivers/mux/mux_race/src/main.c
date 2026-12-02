/*
 * SPDX-FileCopyrightText: 2026 Texas Instruments Incorporated
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Race test for the AM13E2 Output XBAR read-modify-write.
 *
 * Two worker threads set different bits (0 and 17) of the same G0SEL
 * register at the same time. Without a lock around the read-modify-write in
 * am13e2_xbar_set(), one thread can write back a stale copy of the register
 * and clear the other thread's bit. Each iteration counts a lost bit when
 * the read-back of either control is not 1.
 */

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/mux.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#define NODE_A DT_NODELABEL(race_a)
#define NODE_B DT_NODELABEL(race_b)

#define ITER          2000
#define WORKER_STACK  1024
#define WORKER_PRIO   5

MUX_CONTROL_DT_SPEC_DEFINE_BY_IDX(NODE_A, 0);
MUX_CONTROL_DT_SPEC_DEFINE_BY_IDX(NODE_B, 0);

static const struct device *const xbar_dev = MUX_CONTROL_DT_DEV_GET(NODE_A);

struct worker {
	const struct mux_control *ctrl;
	struct k_sem start;
	struct k_sem done;
	int ret;
	struct k_thread thread;
};

static struct worker worker_a;
static struct worker worker_b;

K_THREAD_STACK_DEFINE(stack_a, WORKER_STACK);
K_THREAD_STACK_DEFINE(stack_b, WORKER_STACK);

static void worker_fn(void *p1, void *p2, void *p3)
{
	struct worker *w = p1;

	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	for (int i = 0; i < ITER; i++) {
		k_sem_take(&w->start, K_FOREVER);
		w->ret = mux_control_set(xbar_dev, w->ctrl, 1U);
		k_sem_give(&w->done);
	}
}

ZTEST(mux_race, test_same_register_rmw)
{
	int lost_a = 0;
	int lost_b = 0;
	k_tid_t ta;
	k_tid_t tb;

	worker_a.ctrl = MUX_CONTROL_DT_GET_BY_IDX(NODE_A, 0);
	worker_b.ctrl = MUX_CONTROL_DT_GET_BY_IDX(NODE_B, 0);

	k_sem_init(&worker_a.start, 0, 1);
	k_sem_init(&worker_a.done, 0, 1);
	k_sem_init(&worker_b.start, 0, 1);
	k_sem_init(&worker_b.done, 0, 1);

	ta = k_thread_create(&worker_a.thread, stack_a, WORKER_STACK, worker_fn,
			     &worker_a, NULL, NULL, WORKER_PRIO, 0, K_NO_WAIT);
	tb = k_thread_create(&worker_b.thread, stack_b, WORKER_STACK, worker_fn,
			     &worker_b, NULL, NULL, WORKER_PRIO, 0, K_NO_WAIT);

	for (int i = 0; i < ITER; i++) {
		uint32_t sa;
		uint32_t sb;

		/* Clear both bits so each iteration starts from a known state. */
		zassert_ok(mux_control_disconnect(xbar_dev, worker_a.ctrl));

		k_sem_give(&worker_a.start);
		k_sem_give(&worker_b.start);
		k_sem_take(&worker_a.done, K_FOREVER);
		k_sem_take(&worker_b.done, K_FOREVER);

		zassert_ok(worker_a.ret, "set A failed at iteration %d", i);
		zassert_ok(worker_b.ret, "set B failed at iteration %d", i);

		zassert_ok(mux_state_get(xbar_dev, worker_a.ctrl, &sa));
		zassert_ok(mux_state_get(xbar_dev, worker_b.ctrl, &sb));

		if (sa != 1U) {
			lost_a++;
		}
		if (sb != 1U) {
			lost_b++;
		}
	}

	k_thread_join(ta, K_FOREVER);
	k_thread_join(tb, K_FOREVER);

	TC_PRINT("iterations=%d lost_a=%d lost_b=%d\n", ITER, lost_a, lost_b);
	zassert_equal(lost_a + lost_b, 0,
		      "bits lost to a concurrent read-modify-write (a=%d, b=%d)",
		      lost_a, lost_b);
}

ZTEST_SUITE(mux_race, NULL, NULL, NULL, NULL, NULL);
