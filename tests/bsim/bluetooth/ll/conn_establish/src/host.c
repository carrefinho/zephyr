/*
 * Copyright (c) 2026 The ZMK Contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Device 2 - the host. A central that connects to the DUT over and over:
 * connect, hold hold_ms, disconnect, wait gap_ms. With win_size > 0 its
 * CONNECT_IND carries that transmit window and offset, and its first packet
 * goes anchor_us into the window (LLL_TEST_CONN_IND_HOOKS in shared/lll/lll_common.c).
 *
 * The ll_sw central reports LE Connection Complete as soon as it sends
 * CONNECT_IND, so an attempt that never syncs shows up here as connected(0)
 * followed by disconnected(0x3e).
 *
 * Args (-argstest): win_size=N win_offset=N (1.25 ms units, 0 = stock)
 *                   anchor_us=N host_int=N hold_ms=N gap_ms=N
 */
#include <zephyr/kernel.h>
#include <string.h>
#include <errno.h>
#include <stdio.h>

#include "bs_types.h"
#include "bs_tracing.h"
#include "time_machine.h"
#include "bstests.h"

#include <zephyr/sys/printk.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/bluetooth/hci_types.h>

#include "conn_establish.h"

extern enum bst_result_t bst_result;

#define FAIL(...)					\
	do {						\
		bst_result = Failed;			\
		bs_trace_error_time_line(__VA_ARGS__);	\
	} while (0)

/* shared/lll/lll_common.c test hooks */
extern volatile uint8_t lll_test_conn_win_size;
extern volatile uint16_t lll_test_conn_win_offset;
extern volatile uint32_t lll_test_conn_anchor_us;

static uint32_t win_size;
static uint32_t win_offset;
static uint32_t anchor_us;
static uint32_t host_int = HOST_INTERVAL_UNITS;
static uint32_t hold_ms = 1000;
static uint32_t gap_ms = 200;

static struct bt_conn *dut_conn;
static volatile bool link_up;
static volatile bool closing;

static uint32_t attempts;     /* CONNECT_IND sent */
static uint32_t ok;           /* link survived hold_ms */
static uint32_t fail_3e;      /* never synced */
static uint32_t end_other;    /* dropped early for another reason */
static uint32_t create_err;   /* connection create itself failed */

static void test_args_parse(int argc, char *argv[])
{
	for (int i = 0; i < argc; i++) {
		if (sscanf(argv[i], "win_size=%u", &win_size) == 1 ||
		    sscanf(argv[i], "win_offset=%u", &win_offset) == 1 ||
		    sscanf(argv[i], "anchor_us=%u", &anchor_us) == 1 ||
		    sscanf(argv[i], "host_int=%u", &host_int) == 1 ||
		    sscanf(argv[i], "hold_ms=%u", &hold_ms) == 1 ||
		    sscanf(argv[i], "gap_ms=%u", &gap_ms) == 1) {
			continue;
		}
	}
}

struct name_match {
	const char *want;
	bool found;
};

static bool ad_name_cb(struct bt_data *data, void *user_data)
{
	struct name_match *m = user_data;

	if (data->type == BT_DATA_NAME_COMPLETE &&
	    data->data_len == strlen(m->want) &&
	    memcmp(data->data, m->want, data->data_len) == 0) {
		m->found = true;
		return false;
	}
	return true;
}

static void device_found(const bt_addr_le_t *addr, int8_t rssi, uint8_t type,
			 struct net_buf_simple *adv)
{
	struct name_match m = { .want = DUT_NAME, .found = false };
	struct bt_le_conn_param *param;
	int err;

	if (dut_conn || (type != BT_GAP_ADV_TYPE_ADV_IND)) {
		return;
	}

	bt_data_parse(adv, ad_name_cb, &m);
	if (!m.found) {
		return;
	}

	(void)bt_le_scan_stop();

	param = BT_LE_CONN_PARAM(host_int, host_int, CONN_LATENCY, CONN_TIMEOUT_UNITS);
	err = bt_conn_le_create(addr, BT_CONN_LE_CREATE_CONN, param, &dut_conn);
	if (err) {
		printk("Host: create failed (err %d)\n", err);
		dut_conn = NULL;
	}
}

static void connected(struct bt_conn *conn, uint8_t err)
{
	if (conn != dut_conn) {
		return;
	}

	if (err) {
		create_err++;
		printk("HOST_CREATE_ERR err=0x%02x t_ms=%lld\n", err, k_uptime_get());
		bt_conn_unref(dut_conn);
		dut_conn = NULL;
		return;
	}

	attempts++;
	link_up = true;
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	if (conn != dut_conn) {
		return;
	}

	if (!closing) {
		if (reason == BT_HCI_ERR_CONN_FAIL_TO_ESTAB) {
			fail_3e++;
			printk("HOST_FAIL_3E n=%u t_ms=%lld\n", attempts, k_uptime_get());
		} else {
			end_other++;
			printk("HOST_END_OTHER reason=0x%02x t_ms=%lld\n", reason,
			       k_uptime_get());
		}
	}

	link_up = false;
	bt_conn_unref(dut_conn);
	dut_conn = NULL;
}

static struct bt_conn_cb conn_callbacks = {
	.connected = connected,
	.disconnected = disconnected,
};

static void host_main(void)
{
	int err;

	if (win_size && (anchor_us >= win_size * 1250U)) {
		FAIL("anchor_us %u is outside the %u us window\n", anchor_us, win_size * 1250U);
		return;
	}
	lll_test_conn_win_size = win_size;
	lll_test_conn_win_offset = win_offset;
	lll_test_conn_anchor_us = anchor_us;
	printk("Host config: host_int=%u win_size=%u win_offset=%u anchor_us=%u\n",
	       host_int, win_size, win_offset, anchor_us);

	bt_conn_cb_register(&conn_callbacks);

	err = bt_enable(NULL);
	if (err) {
		FAIL("Host bt_enable failed (err %d)\n", err);
		return;
	}

	while (true) {
		int64_t up_since;

		closing = false;
		err = bt_le_scan_start(BT_LE_SCAN_PASSIVE, device_found);
		if (err && err != -EALREADY) {
			k_sleep(K_MSEC(100));
			continue;
		}

		/* Wait for a create to start, then for it to resolve. */
		while (!dut_conn) {
			k_sleep(K_MSEC(5));
		}
		while (dut_conn && !link_up) {
			k_sleep(K_MSEC(5));
		}
		if (!dut_conn) {
			continue;
		}

		up_since = k_uptime_get();
		while (dut_conn && (k_uptime_get() - up_since) < hold_ms) {
			k_sleep(K_MSEC(5));
		}

		if (dut_conn) {
			ok++;
			closing = true;
			(void)bt_conn_disconnect(dut_conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
			while (dut_conn) {
				k_sleep(K_MSEC(5));
			}
		}
		k_sleep(K_MSEC(gap_ms));
	}
}

static void host_init(void)
{
	bst_ticker_set_next_tick_absolute(WAIT_TIME * 1e6);
	bst_result = In_progress;
}

static void host_tick(bs_time_t HW_device_time)
{
	printk("HOST_FINAL attempts=%u ok=%u fail_3e=%u end_other=%u create_err=%u\n",
	       attempts, ok, fail_3e, end_other, create_err);
	if (bst_result == In_progress) {
		bst_result = Passed;
	}
}

static const struct bst_test_instance host_tests[] = {
	{
		.test_id = "host",
		.test_descr = "Host central: repeatedly connects to the DUT with a "
			      "configurable CONNECT_IND transmit window.",
		.test_args_f = test_args_parse,
		.test_pre_init_f = host_init,
		.test_tick_f = host_tick,
		.test_main_f = host_main,
	},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_host_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, host_tests);
}
