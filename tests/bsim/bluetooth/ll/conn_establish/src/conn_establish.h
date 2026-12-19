/*
 * Copyright (c) 2026 The ZMK Contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Shared parameters for the conn_establish test (zephyr#130179 repro).
 *
 *   host (central) --> DUT (peripheral + central) --7.5ms--> split (peripheral)
 *
 * zephyr#130179 claims a ZMK-shaped dual-role DUT fails 20-32% of host
 * connection attempts with 0x3e when the host's CONNECT_IND uses a large
 * transmit window (15 ms interval, 10 ms window, 7.5 ms offset): the 7.5 ms
 * split link preempts the peripheral's transmit-window RX (sync failure), or
 * the advertising event before CONNECT_IND RX (missed CONNECT_IND).
 *
 * ll_sw initiators always send a 1-2 unit window, so the host overrides its
 * CONNECT_IND through LLL_TEST_CONN_IND_HOOKS (shared/lll/lll_common.c), including where
 * in the window its first packet goes (anchor_us).
 */
#ifndef CONN_ESTABLISH_H_
#define CONN_ESTABLISH_H_

#define WAIT_TIME 300 /* seconds; the run script's -sim_length is slightly longer */

#define SPLIT_INTERVAL_UNITS 6U  /* 7.5 ms, DUT is central */
#define HOST_INTERVAL_UNITS  12U /* 15 ms, the interval in the PR's claim */
#define CONN_LATENCY         0U
#define CONN_TIMEOUT_UNITS   400U /* 4 s */

#define DUT_NAME   "bsim_dut"
#define SPLIT_NAME "bsim_split"

#define SINK_SVC_UUID \
	BT_UUID_128_ENCODE(0x9a7c0001, 0xbeef, 0x4d0e, 0x9e1a, 0xc0ffee0f100d)
#define SINK_CHR_UUID \
	BT_UUID_128_ENCODE(0x9a7c0002, 0xbeef, 0x4d0e, 0x9e1a, 0xc0ffee0f100d)

#define SINK_WRITE_LEN 20

/* DUT -> split traffic: one write every LIGHT_WRITE_MS, about typing rate. */
#define LIGHT_WRITE_MS 10

#define SETTLE_DELAY_MS 500

#endif /* CONN_ESTABLISH_H_ */
