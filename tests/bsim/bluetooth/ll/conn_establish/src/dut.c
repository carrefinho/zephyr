/*
 * Copyright (c) 2026 The ZMK Contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Device 1 - the DUT, dual-role like a ZMK split central: central to `split`
 * at 7.5 ms with typing-rate traffic, and advertising connectably to `host`
 * with ZMK's advertising parameters (BT_LE_ADV_CONN_FAST_2).
 *
 * Counts, per host link: CONNECT_INDs received (peripheral connected, err 0)
 * and how each host link ended. A link that ends with 0x3e never synced in
 * its first 6 events (transmit-window failure). Host attempts minus
 * CONNECT_INDs received are CONNECT_INDs the DUT missed.
 *
 * Args (-argstest): split=0|1 (0 = control, no split link)
 */
#include <zephyr/kernel.h>
#include <string.h>
#include <stdio.h>
#include <errno.h>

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
#include "gatt_sink.h"

extern enum bst_result_t bst_result;

#define FAIL(...)					\
	do {						\
		bst_result = Failed;			\
		bs_trace_error_time_line(__VA_ARGS__);	\
	} while (0)

static struct bt_conn *split_conn; /* DUT is central */
static struct bt_conn *host_conn;  /* DUT is peripheral */

static uint32_t split_en = 1U;

static uint32_t conn_ind_rx;
static uint32_t host_end_3e;
static uint32_t host_end_other;
static uint32_t host_conn_err;

static void test_args_parse(int argc, char *argv[])
{
	for (int i = 0; i < argc; i++) {
		if (sscanf(argv[i], "split=%u", &split_en) == 1) {
			continue;
		}
	}
}

static const struct bt_data ad[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
	BT_DATA(BT_DATA_NAME_COMPLETE, DUT_NAME, sizeof(DUT_NAME) - 1),
};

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
	struct name_match m = { .want = SPLIT_NAME, .found = false };
	struct bt_le_conn_param *param;
	int err;

	if (split_conn || (type != BT_GAP_ADV_TYPE_ADV_IND)) {
		return;
	}

	bt_data_parse(adv, ad_name_cb, &m);
	if (!m.found) {
		return;
	}

	(void)bt_le_scan_stop();

	param = BT_LE_CONN_PARAM(SPLIT_INTERVAL_UNITS, SPLIT_INTERVAL_UNITS,
				 CONN_LATENCY, CONN_TIMEOUT_UNITS);
	err = bt_conn_le_create(addr, BT_CONN_LE_CREATE_CONN, param, &split_conn);
	if (err) {
		FAIL("DUT: create split connection failed (err %d)\n", err);
	}
}

static void adv_work_handler(struct k_work *work)
{
	int err = bt_le_adv_start(BT_LE_ADV_CONN_FAST_2, ad, ARRAY_SIZE(ad), NULL, 0);

	if (err && err != -EALREADY) {
		printk("DUT re-advertise failed (err %d)\n", err);
	}
}

static K_WORK_DEFINE(adv_work, adv_work_handler);

static void connected(struct bt_conn *conn, uint8_t err)
{
	struct bt_conn_info info;

	if (bt_conn_get_info(conn, &info) != 0) {
		return;
	}

	if (info.role == BT_CONN_ROLE_CENTRAL) {
		if (err) {
			FAIL("DUT: split connect failed (err 0x%02x)\n", err);
			return;
		}
		printk("DUT connected to split\n");
		return;
	}

	if (err) {
		host_conn_err++;
		printk("DUT_HOST_CONN_ERR err=0x%02x t_ms=%lld\n", err, k_uptime_get());
		return;
	}

	conn_ind_rx++;
	host_conn = bt_conn_ref(conn);
	printk("DUT_HOST_CONN t_ms=%lld\n", k_uptime_get());
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	if (conn == split_conn) {
		FAIL("DUT lost the split link (reason 0x%02x)\n", reason);
		bt_conn_unref(split_conn);
		split_conn = NULL;
		return;
	}

	if (conn == host_conn) {
		if (reason == BT_HCI_ERR_CONN_FAIL_TO_ESTAB) {
			host_end_3e++;
		} else {
			host_end_other++;
		}
		printk("DUT_HOST_DISC reason=0x%02x t_ms=%lld\n", reason, k_uptime_get());
		bt_conn_unref(host_conn);
		host_conn = NULL;
	}
}

static void recycled(void)
{
	if (!host_conn) {
		k_work_submit(&adv_work);
	}
}

static struct bt_conn_cb conn_callbacks = {
	.connected = connected,
	.disconnected = disconnected,
	.recycled = recycled,
};

static void dut_main(void)
{
	uint16_t split_sink = 0U;
	int err;

	bt_conn_cb_register(&conn_callbacks);

	err = bt_enable(NULL);
	if (err) {
		FAIL("DUT bt_enable failed (err %d)\n", err);
		return;
	}

	printk("DUT config: split=%u\n", split_en);

	if (split_en) {
		/* Bring the split link up before advertising to the host, like a
		 * ZMK central that already has its peripheral.
		 */
		err = bt_le_scan_start(BT_LE_SCAN_PASSIVE, device_found);
		if (err) {
			FAIL("DUT scan start failed (err %d)\n", err);
			return;
		}
		while (!split_conn) {
			k_sleep(K_MSEC(20));
			if (bst_result == Failed) {
				return;
			}
		}
		k_sleep(K_MSEC(SETTLE_DELAY_MS));
		if (sink_discover(split_conn, &split_sink) != 0) {
			FAIL("DUT could not discover split sink\n");
			return;
		}
	}

	err = bt_le_adv_start(BT_LE_ADV_CONN_FAST_2, ad, ARRAY_SIZE(ad), NULL, 0);
	if (err) {
		FAIL("DUT advertising failed (err %d)\n", err);
		return;
	}
	printk("DUT advertising as %s\n", DUT_NAME);

	while (true) {
		if (split_en && split_conn) {
			sink_blast_one(split_conn, split_sink);
		}
		k_sleep(K_MSEC(LIGHT_WRITE_MS));
	}
}

static void dut_init(void)
{
	bst_ticker_set_next_tick_absolute(WAIT_TIME * 1e6);
	bst_result = In_progress;
}

static void dut_tick(bs_time_t HW_device_time)
{
	printk("DUT_FINAL split=%u conn_ind_rx=%u dut_end_3e=%u dut_end_other=%u dut_conn_err=%u\n",
	       split_en, conn_ind_rx, host_end_3e, host_end_other, host_conn_err);
	if (bst_result == In_progress) {
		bst_result = Passed;
	}
}

static const struct bst_test_instance dut_tests[] = {
	{
		.test_id = "dut",
		.test_descr = "Dual-role DUT: 7.5 ms central link to split, "
			      "advertising to host.",
		.test_args_f = test_args_parse,
		.test_pre_init_f = dut_init,
		.test_tick_f = dut_tick,
		.test_main_f = dut_main,
	},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_dut_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, dut_tests);
}
