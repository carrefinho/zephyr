/*
 * Copyright (c) 2026 The ZMK Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/types.h>
#include <zephyr/ztest.h>

#define ULL_LLCP_UNITTEST

#include <zephyr/bluetooth/hci.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/slist.h>
#include <zephyr/sys/util.h>
#include "hal/ccm.h"

#include "util/util.h"
#include "util/mem.h"
#include "util/memq.h"
#include "util/dbuf.h"

#include "pdu_df.h"
#include "lll/pdu_vendor.h"
#include "pdu.h"
#include "ll.h"
#include "ll_settings.h"

#include "lll.h"
#include "lll/lll_df_types.h"
#include "lll_conn.h"
#include "lll_conn_iso.h"

#include "ull_tx_queue.h"

#include "isoal.h"
#include "ull_iso_types.h"
#include "ull_conn_iso_types.h"
#include "ull_internal.h"
#include "ull_conn_types.h"
#include "ull_llcp.h"
#include "ull_conn_internal.h"
#include "ull_llcp_internal.h"

#include "helper_pdu.h"
#include "helper_util.h"

/* Connection defaults */
#define INTERVAL            6U   /* 7.5 ms */
#define SUPERVISION_TIMEOUT 100U /* 1 s (multiple of 10 ms) */

/* Requested / negotiated subrating parameters */
#define SUBRATE_MIN  1U
#define SUBRATE_MAX  4U
#define MAX_LATENCY  0U
#define CONT_NUMBER  0U
#define SUBRATE_TO   SUPERVISION_TIMEOUT

static struct ll_conn conn;

#if defined(CONFIG_BT_CENTRAL) && defined(CONFIG_BT_CTLR_CONN_ISO)
static struct ll_conn *cis_acl;
static struct ll_conn_iso_group cis_groups[] = {
	{ .iso_interval = 60U },
	{ .iso_interval = 80U }, /* 100 ms, requires a timeout strictly above 200 ms. */
};
static struct ll_conn_iso_stream cis_streams[] = {
	{ .group = &cis_groups[0] },
	{ .group = &cis_groups[1] },
};

struct ll_conn_iso_stream *ll_conn_iso_stream_get_by_acl(struct ll_conn *acl, uint16_t *iter)
{
	if (acl != cis_acl) {
		return NULL;
	}
	if (!iter) {
		return &cis_streams[0];
	}
	++*iter; /* UINT16_MAX denotes the first lookup. */
	return *iter < ARRAY_SIZE(cis_streams) ? &cis_streams[*iter] : NULL;
}
#endif


static void subrate_setup(void *data)
{
#if defined(CONFIG_BT_CENTRAL) && defined(CONFIG_BT_CTLR_CONN_ISO)
	cis_acl = NULL;
#endif
	test_setup(&conn);

	struct lll_conn *lll = &conn.lll;

	lll->interval = INTERVAL;
	lll->latency = 0U;
	lll->event_counter = 0U;
	conn.supervision_timeout = SUPERVISION_TIMEOUT;

	/* test_setup() does not clear subrating working state; reset it so each
	 * test starts unsubrated (the static conn is reused across the suite).
	 */
	conn.subrate.factor = 0U;
	conn.subrate.base_event = 0U;
	conn.subrate.continuation_number = 0U;
	conn.subrate.peripheral_latency = 0U;
	conn.subrate.cont_num_left = 0U;

	/* Allow a Central to grant subrate factors > 1 to a Peripheral request. */
	conn.subrate.acc_factor_min = 1U;
	conn.subrate.acc_factor_max = 16U;
	conn.subrate.acc_max_latency = 0U;
	conn.subrate.acc_continuation_number = 0U;
	conn.subrate.acc_supervision_timeout = 0x0C80U;

	/* The Central accepts Peripheral requests only if its own Host has enabled
	 * Connection Subrating (5.1.20); set it so the accept-path tests run.
	 */
	ll_set_host_feature(BT_LE_FEAT_BIT_CONN_SUBRATING_HOST_SUPP, 1U);
}

/* Expected LL_SUBRATE_REQ emitted by a Peripheral initiator */
static struct pdu_data_llctrl_subrate_req exp_req = {
	.subrate_factor_min = SUBRATE_MIN,
	.subrate_factor_max = SUBRATE_MAX,
	.max_latency = MAX_LATENCY,
	.continuation_number = CONT_NUMBER,
	.timeout = SUBRATE_TO,
};

/* Expected LL_SUBRATE_IND emitted by a Central (subrate_base_event is not
 * checked - the Central computes it dynamically).
 */
static struct pdu_data_llctrl_subrate_ind exp_ind = {
	.subrate_factor = SUBRATE_MAX,
	.latency = MAX_LATENCY,
	.continuation_number = CONT_NUMBER,
	.timeout = SUBRATE_TO,
};

/* LL_SUBRATE_IND injected by a peer Central */
static struct pdu_data_llctrl_subrate_ind in_ind = {
	.subrate_factor = SUBRATE_MAX,
	.subrate_base_event = 6U,
	.latency = MAX_LATENCY,
	.continuation_number = CONT_NUMBER,
	.timeout = SUBRATE_TO,
};

/* LL_SUBRATE_REQ injected by a peer Peripheral */
static struct pdu_data_llctrl_subrate_req in_req = {
	.subrate_factor_min = SUBRATE_MIN,
	.subrate_factor_max = SUBRATE_MAX,
	.max_latency = MAX_LATENCY,
	.continuation_number = CONT_NUMBER,
	.timeout = SUBRATE_TO,
};

/* Expected HCI LE Subrate Change event data */
static struct node_rx_subrate_change exp_ntf = {
	.status = BT_HCI_ERR_SUCCESS,
	.subrate_factor = SUBRATE_MAX,
	.peripheral_latency = MAX_LATENCY,
	.continuation_number = CONT_NUMBER,
	.supervision_timeout = SUBRATE_TO,
};

/*
 * Central-initiated Connection Subrate Update (Core Spec 5.1.19).
 * Host requests subrating; Central sends LL_SUBRATE_IND and applies the new
 * parameters once it is acknowledged.
 */
ZTEST(subrate_central_loc, test_subrate_central_initiated)
{
	uint8_t err;
	struct node_tx *tx;
	struct node_rx_pdu *ntf;

	test_set_role(&conn, BT_HCI_ROLE_CENTRAL);
	ull_cp_state_set(&conn, ULL_CP_CONNECTED);

	/* The Central may only initiate once the peer advertises Connection
	 * Subrating (Host Support).
	 */
	conn.llcp.fex.valid = 1U;
	conn.llcp.fex.features_peer |= BIT64(BT_LE_FEAT_BIT_CONN_SUBRATING_HOST_SUPP);

	err = ull_cp_subrate_req(&conn, SUBRATE_MIN, SUBRATE_MAX, MAX_LATENCY, CONT_NUMBER,
				 SUBRATE_TO);
	zassert_equal(err, BT_HCI_ERR_SUCCESS, "err %u", err);

	event_prepare(&conn);
	lt_rx(LL_SUBRATE_IND, &conn, &tx, &exp_ind);
	lt_rx_q_is_empty(&conn);
	/* Acknowledge the LL_SUBRATE_IND within the event: params apply + notify */
	event_tx_ack(&conn, tx);
	event_done(&conn);
	ull_cp_release_tx(&conn, tx);

	ut_rx_node(NODE_SUBRATE_CHANGE, &ntf, &exp_ntf);
	ut_rx_q_is_empty();

	zassert_equal(conn.subrate.factor, SUBRATE_MAX, "factor %u", conn.subrate.factor);

	release_ntf(ntf);
	zassert_equal(llcp_ctx_buffers_free(), test_ctx_buffers_cnt(), "Free CTX buffers %d",
		      llcp_ctx_buffers_free());
}

static void request_subrate_before_features(uint64_t peer_features)
{
	struct pdu_data_llctrl_feature_req req;
	struct pdu_data_llctrl_feature_rsp rsp;
	struct node_tx *tx;

	test_set_role(&conn, BT_HCI_ROLE_CENTRAL);
	ull_cp_state_set(&conn, ULL_CP_CONNECTED);
	sys_put_le64(ll_feat_get(), req.features);
	sys_put_le64(peer_features, rsp.features);
	zassert_equal(ull_cp_subrate_req(&conn, SUBRATE_MIN, SUBRATE_MAX, MAX_LATENCY,
					CONT_NUMBER, SUBRATE_TO), BT_HCI_ERR_SUCCESS,
		      "Early subrate request rejected");

	event_prepare(&conn);
	lt_rx(LL_FEATURE_REQ, &conn, &tx, &req);
	lt_rx_q_is_empty(&conn);
	lt_tx(LL_FEATURE_RSP, &conn, &rsp);
	event_done(&conn);
	ull_cp_release_tx(&conn, tx);
	ut_rx_q_is_empty();
}

ZTEST(subrate_central_loc, test_subrate_waits_for_feature_exchange)
{
	struct node_rx_pdu *ntf;
	struct node_tx *tx;

	request_subrate_before_features(BIT64(BT_LE_FEAT_BIT_CONN_SUBRATING_HOST_SUPP));

	event_prepare(&conn);
	lt_rx(LL_SUBRATE_IND, &conn, &tx, &exp_ind);
	event_tx_ack(&conn, tx);
	event_done(&conn);
	ull_cp_release_tx(&conn, tx);
	ut_rx_node(NODE_SUBRATE_CHANGE, &ntf, &exp_ntf);
	release_ntf(ntf);
	zassert_equal(llcp_ctx_buffers_free(), test_ctx_buffers_cnt());
}

ZTEST(subrate_central_loc, test_subrate_feature_exchange_finds_unsupported_peer)
{
	struct node_rx_subrate_change expected = {
		.status = BT_HCI_ERR_UNSUPP_REMOTE_FEATURE,
		.supervision_timeout = SUPERVISION_TIMEOUT,
	};
	struct node_rx_pdu *ntf;

	request_subrate_before_features(0);

	event_prepare(&conn);
	lt_rx_q_is_empty(&conn);
	event_done(&conn);
	ut_rx_node(NODE_SUBRATE_CHANGE, &ntf, &expected);
	release_ntf(ntf);
	zassert_equal(llcp_ctx_buffers_free(), test_ctx_buffers_cnt());
}

ZTEST(subrate_central_loc, test_subrate_defaults_controller_reset)
{
	zassert_equal(ll_subrate_defaults_set(2U, 8U, 3U, 2U, 100U), BT_HCI_ERR_SUCCESS);
	ull_llcp_init(&conn);
	zassert_equal(conn.subrate.acc_factor_max, 8U);

	/* ull_conn_reset() reinitializes the LLCP through this entry point. */
	ull_cp_init();
	ull_llcp_init(&conn);
	zassert_equal(conn.subrate.acc_factor_min, 1U);
	zassert_equal(conn.subrate.acc_factor_max, 1U);
	zassert_equal(conn.subrate.acc_max_latency, 0U);
	zassert_equal(conn.subrate.acc_continuation_number, 0U);
	zassert_equal(conn.subrate.acc_supervision_timeout, BT_HCI_LE_SUPERVISION_TIMEOUT_MAX);
}

ZTEST(subrate_central_loc, test_subrate_failed_command_preserves_acceptable_range)
{
	struct ll_conn *link = ll_conn_acquire();
	uint16_t handle;

	zassert_not_null(link);
	handle = ll_conn_handle_get(link);
	link->lll.handle = handle;
	link->lll.role = BT_HCI_ROLE_CENTRAL;
	link->lll.interval = INTERVAL;
	ull_llcp_init(link);
	/* A completed feature exchange with a peer that lacks Subrating Host Support. */
	link->llcp.fex.valid = 1U;
	link->llcp.fex.features_peer = 0U;
	zassert_equal(ll_subrate_req(handle, 2U, 8U, 3U, 2U, SUBRATE_TO),
		      BT_HCI_ERR_UNSUPP_REMOTE_FEATURE);
	zassert_equal(link->subrate.acc_factor_min, 1U);
	zassert_equal(link->subrate.acc_factor_max, 1U);
	zassert_equal(link->subrate.acc_max_latency, 0U);
	zassert_equal(link->subrate.acc_continuation_number, 0U);
	zassert_equal(link->subrate.acc_supervision_timeout, BT_HCI_LE_SUPERVISION_TIMEOUT_MAX);
	link->lll.handle = UINT16_MAX;
	ll_conn_release(link);
}

#if defined(CONFIG_BT_CENTRAL) && defined(CONFIG_BT_CTLR_CONN_ISO)
ZTEST(subrate_central_loc, test_subrate_hci_timeout_respects_all_cis)
{
	struct ll_conn *link = ll_conn_acquire();
	uint16_t handle;

	zassert_not_null(link);
	handle = ll_conn_handle_get(link);
	link->lll.handle = handle;
	link->lll.role = BT_HCI_ROLE_CENTRAL;
	link->lll.interval = INTERVAL;
	ull_llcp_init(link);
	link->llcp.fex.valid = 1U;
	link->llcp.fex.features_peer = BIT64(BT_LE_FEAT_BIT_CONN_SUBRATING_HOST_SUPP);
	cis_acl = link;

	zassert_equal(ll_subrate_req(handle, 1U, 4U, 0U, 0U, 20U), BT_HCI_ERR_INVALID_PARAM,
		      "Accepted timeout equal to twice the longest CIS interval");
	zassert_true(ull_conn_subrate_cis_timeout_valid(link, 21U));

	cis_acl = NULL;
	link->lll.handle = UINT16_MAX;
	ll_conn_release(link);
}

ZTEST(subrate_central_rem, test_subrate_peer_timeout_respects_all_cis)
{
	struct pdu_data_llctrl_subrate_req req = in_req;
	struct pdu_data_llctrl_reject_ext_ind reject = {
		.reject_opcode = PDU_DATA_LLCTRL_TYPE_SUBRATE_REQ,
		.error_code = BT_HCI_ERR_UNSUPP_LL_PARAM_VAL,
	};
	struct node_tx *tx;

	test_set_role(&conn, BT_HCI_ROLE_CENTRAL);
	ull_cp_state_set(&conn, ULL_CP_CONNECTED);
	cis_acl = &conn;
	req.timeout = 20U;

	event_prepare(&conn);
	lt_tx(LL_SUBRATE_REQ, &conn, &req);
	event_done(&conn);
	event_prepare(&conn);
	lt_rx(LL_REJECT_EXT_IND, &conn, &tx, &reject);
	lt_rx_q_is_empty(&conn);
	event_done(&conn);
	ull_cp_release_tx(&conn, tx);
	ut_rx_q_is_empty();
	zassert_equal(llcp_ctx_buffers_free(), test_ctx_buffers_cnt());
}
#endif

#if defined(CONFIG_BT_CENTRAL) && defined(CONFIG_BT_CTLR_CONN_PARAM_REQ)
ZTEST(subrate_central_loc, test_subrate_waits_while_cpr_is_active)
{
	struct node_rx_pdu *ntf;
	struct node_tx *tx;

	test_set_role(&conn, BT_HCI_ROLE_CENTRAL);
	ull_cp_state_set(&conn, ULL_CP_CONNECTED);
	conn.llcp.fex.valid = 1U;
	conn.llcp.fex.features_peer = BIT64(BT_LE_FEAT_BIT_CONN_SUBRATING_HOST_SUPP);
	cpr_active_set(&conn);
	zassert_equal(ull_cp_subrate_req(&conn, SUBRATE_MIN, SUBRATE_MAX, MAX_LATENCY,
					CONT_NUMBER, SUBRATE_TO), BT_HCI_ERR_SUCCESS);

	event_prepare(&conn);
	lt_rx_q_is_empty(&conn);
	event_done(&conn);

	cpr_active_check_and_reset(&conn);
	event_prepare(&conn);
	lt_rx(LL_SUBRATE_IND, &conn, &tx, &exp_ind);
	event_tx_ack(&conn, tx);
	event_done(&conn);
	ull_cp_release_tx(&conn, tx);
	ut_rx_node(NODE_SUBRATE_CHANGE, &ntf, &exp_ntf);
	release_ntf(ntf);
	zassert_equal(llcp_ctx_buffers_free(), test_ctx_buffers_cnt());
}

ZTEST(subrate_central_loc, test_peer_cpr_is_rejected_during_subrate_update)
{
	struct pdu_data_llctrl_conn_param_req req = {
		.interval_min = INTERVAL, .interval_max = INTERVAL, .timeout = SUPERVISION_TIMEOUT,
		.offset0 = UINT16_MAX, .offset1 = UINT16_MAX, .offset2 = UINT16_MAX,
		.offset3 = UINT16_MAX, .offset4 = UINT16_MAX, .offset5 = UINT16_MAX,
	};
	struct pdu_data_llctrl_reject_ext_ind expected = {
		.reject_opcode = PDU_DATA_LLCTRL_TYPE_CONN_PARAM_REQ,
		.error_code = BT_HCI_ERR_DIFF_TRANS_COLLISION,
	};
	struct node_tx *subrate_tx, *reject_tx;
	struct node_rx_pdu *ntf;

	test_set_role(&conn, BT_HCI_ROLE_CENTRAL);
	ull_cp_state_set(&conn, ULL_CP_CONNECTED);
	conn.llcp.fex.valid = 1U;
	conn.llcp.fex.features_peer = BIT64(BT_LE_FEAT_BIT_CONN_SUBRATING_HOST_SUPP);
	zassert_equal(ull_cp_subrate_req(&conn, SUBRATE_MIN, SUBRATE_MAX, MAX_LATENCY,
					CONT_NUMBER, SUBRATE_TO), BT_HCI_ERR_SUCCESS);

	event_prepare(&conn);
	lt_rx(LL_SUBRATE_IND, &conn, &subrate_tx, &exp_ind);
	lt_tx(LL_CONNECTION_PARAM_REQ, &conn, &req);
	event_done(&conn);
	lt_rx(LL_REJECT_EXT_IND, &conn, &reject_tx, &expected);
	ull_cp_release_tx(&conn, reject_tx);
	ut_rx_q_is_empty();

	event_prepare(&conn);
	event_tx_ack(&conn, subrate_tx);
	event_done(&conn);
	ull_cp_release_tx(&conn, subrate_tx);
	ut_rx_node(NODE_SUBRATE_CHANGE, &ntf, &exp_ntf);
	release_ntf(ntf);
	zassert_equal(llcp_ctx_buffers_free(), test_ctx_buffers_cnt());
}
#endif

ZTEST(subrate_central_loc, test_subrate_base_at_counter_wrap)
{
	struct pdu_data_llctrl_subrate_ind ind = exp_ind;
	struct node_rx_subrate_change expected = exp_ntf;
	struct node_tx *tx;
	struct node_rx_pdu *ntf;
	struct pdu_data *pdu;

	test_set_role(&conn, BT_HCI_ROLE_CENTRAL);
	ull_cp_state_set(&conn, ULL_CP_CONNECTED);
	conn.llcp.fex.valid = 1U;
	conn.llcp.fex.features_peer |= BIT64(BT_LE_FEAT_BIT_CONN_SUBRATING_HOST_SUPP);
	conn.lll.event_counter = 65532U;
	ind.subrate_factor = 10U;
	expected.subrate_factor = 10U;

	zassert_equal(ull_cp_subrate_req(&conn, 10U, 10U, MAX_LATENCY, CONT_NUMBER,
				       SUBRATE_TO), BT_HCI_ERR_SUCCESS);

	event_prepare(&conn);
	lt_rx(LL_SUBRATE_IND, &conn, &tx, &ind);
	pdu = (struct pdu_data *)tx->pdu;
	/* 65532 + 6 - 10 has the intended phase and the queue event's epoch. */
	zassert_equal(sys_le16_to_cpu(pdu->llctrl.subrate_ind.subrate_base_event), 65528U);
	event_done(&conn);
	zassert_equal(conn.subrate.factor, 0U, "Applied before the ACK");

	conn.lll.event_counter = 6U;
	event_prepare(&conn);
	event_tx_ack(&conn, tx);
	event_done(&conn);
	ull_cp_release_tx(&conn, tx);
	zassert_equal(conn.subrate.base_event, 2U, "Phase changed across counter wrap");
	ut_rx_node(NODE_SUBRATE_CHANGE, &ntf, &expected);
	ut_rx_q_is_empty();
	release_ntf(ntf);
}

/*
 * Peripheral-initiated Connection Subrate Request (Core Spec 5.1.20).
 * Host requests subrating; Peripheral sends LL_SUBRATE_REQ and applies the
 * parameters in the Central's LL_SUBRATE_IND.
 */
ZTEST(subrate_periph_loc, test_subrate_periph_initiated)
{
	uint8_t err;
	struct node_tx *tx;
	struct node_rx_pdu *ntf;

	test_set_role(&conn, BT_HCI_ROLE_PERIPHERAL);
	ull_cp_state_set(&conn, ULL_CP_CONNECTED);

	err = ull_cp_subrate_req(&conn, SUBRATE_MIN, SUBRATE_MAX, MAX_LATENCY, CONT_NUMBER,
				 SUBRATE_TO);
	zassert_equal(err, BT_HCI_ERR_SUCCESS, "err %u", err);

	event_prepare(&conn);
	lt_rx(LL_SUBRATE_REQ, &conn, &tx, &exp_req);
	lt_rx_q_is_empty(&conn);
	event_done(&conn);
	ull_cp_release_tx(&conn, tx);

	/* Central responds with LL_SUBRATE_IND */
	event_prepare(&conn);
	lt_tx(LL_SUBRATE_IND, &conn, &in_ind);
	event_done(&conn);

	ut_rx_node(NODE_SUBRATE_CHANGE, &ntf, &exp_ntf);
	ut_rx_q_is_empty();

	zassert_equal(conn.subrate.factor, SUBRATE_MAX, "factor %u", conn.subrate.factor);

	release_ntf(ntf);
	zassert_equal(llcp_ctx_buffers_free(), test_ctx_buffers_cnt(), "Free CTX buffers %d",
		      llcp_ctx_buffers_free());
}

ZTEST(subrate_periph_loc, test_subrate_notification_waits_for_buffer)
{
	struct pdu_data_llctrl_unknown_rsp unknown = { .type = PDU_DATA_LLCTRL_TYPE_SUBRATE_REQ };
	struct node_rx_subrate_change expected = {
		.status = BT_HCI_ERR_UNSUPP_REMOTE_FEATURE,
		.supervision_timeout = SUPERVISION_TIMEOUT,
	};
	struct node_rx_pdu *reserved = NULL;
	struct node_rx_pdu *ntf;
	struct node_tx *tx;

	test_set_role(&conn, BT_HCI_ROLE_PERIPHERAL);
	ull_cp_state_set(&conn, ULL_CP_CONNECTED);
	zassert_equal(ull_cp_subrate_req(&conn, SUBRATE_MIN, SUBRATE_MAX, MAX_LATENCY,
				       CONT_NUMBER, SUBRATE_TO), BT_HCI_ERR_SUCCESS);

	event_prepare(&conn);
	lt_rx(LL_SUBRATE_REQ, &conn, &tx, &exp_req);
	event_done(&conn);
	ull_cp_release_tx(&conn, tx);

	while (ll_pdu_rx_alloc_peek(1)) {
		reserved = ll_pdu_rx_alloc();
		reserved->hdr.type = NODE_RX_TYPE_DC_PDU;
	}
	zassert_not_null(reserved);

	event_prepare(&conn);
	lt_tx(LL_UNKNOWN_RSP, &conn, &unknown);
	event_done(&conn);
	ut_rx_q_is_empty();

	event_prepare(&conn);
	event_done(&conn);
	ut_rx_q_is_empty();

	release_ntf(reserved);
	event_prepare(&conn);
	event_done(&conn);
	ut_rx_node(NODE_SUBRATE_CHANGE, &ntf, &expected);
	ut_rx_q_is_empty();
	release_ntf(ntf);
	zassert_equal(llcp_ctx_buffers_free(), test_ctx_buffers_cnt());
}

ZTEST(subrate_periph_loc, test_two_indications_with_no_notification_buffers)
{
	struct pdu_data_llctrl_subrate_ind later = in_ind;
	struct node_rx_subrate_change expected = exp_ntf;
	struct node_rx_pdu *ntf;
	struct node_tx *tx;

	test_set_role(&conn, BT_HCI_ROLE_PERIPHERAL);
	ull_cp_state_set(&conn, ULL_CP_CONNECTED);
	zassert_equal(ull_cp_subrate_req(&conn, SUBRATE_MIN, SUBRATE_MAX, MAX_LATENCY,
				       CONT_NUMBER, SUBRATE_TO), BT_HCI_ERR_SUCCESS);
	event_prepare(&conn);
	lt_rx(LL_SUBRATE_REQ, &conn, &tx, &exp_req);
	event_done(&conn);
	ull_cp_release_tx(&conn, tx);

	while (ll_pdu_rx_alloc_peek(1)) {
		(void)ll_pdu_rx_alloc();
	}

	event_prepare(&conn);
	lt_tx(LL_SUBRATE_IND, &conn, &in_ind);
	event_done(&conn);
	ut_rx_node(NODE_SUBRATE_CHANGE, &ntf, &expected);
	release_ntf(ntf);

	later.subrate_factor = SUBRATE_MAX - 1U;
	expected.subrate_factor = later.subrate_factor;
	event_prepare(&conn);
	lt_tx(LL_SUBRATE_IND, &conn, &later);
	event_done(&conn);
	zassert_equal(conn.subrate.factor, later.subrate_factor);
	ut_rx_node(NODE_SUBRATE_CHANGE, &ntf, &expected);
	release_ntf(ntf);
	ut_rx_q_is_empty();
	zassert_equal(llcp_ctx_buffers_free(), test_ctx_buffers_cnt());
}

/*
 * Central receives LL_SUBRATE_REQ from the Peripheral, accepts it, and responds
 * with LL_SUBRATE_IND (Core Spec 5.1.20 -> 5.1.19).
 */
ZTEST(subrate_central_rem, test_subrate_central_responds)
{
	struct node_tx *tx;
	struct node_rx_pdu *ntf;

	test_set_role(&conn, BT_HCI_ROLE_CENTRAL);
	ull_cp_state_set(&conn, ULL_CP_CONNECTED);

	event_prepare(&conn);
	lt_tx(LL_SUBRATE_REQ, &conn, &in_req);
	event_done(&conn);

	event_prepare(&conn);
	lt_rx(LL_SUBRATE_IND, &conn, &tx, &exp_ind);
	lt_rx_q_is_empty(&conn);
	event_tx_ack(&conn, tx);
	event_done(&conn);
	ull_cp_release_tx(&conn, tx);

	ut_rx_node(NODE_SUBRATE_CHANGE, &ntf, &exp_ntf);
	ut_rx_q_is_empty();

	zassert_equal(conn.subrate.factor, SUBRATE_MAX, "factor %u", conn.subrate.factor);

	release_ntf(ntf);
	zassert_equal(llcp_ctx_buffers_free(), test_ctx_buffers_cnt(), "Free CTX buffers %d",
		      llcp_ctx_buffers_free());
}

ZTEST(subrate_central_rem, test_subrate_selection_respects_supervision_timeout)
{
	struct pdu_data_llctrl_subrate_req req = in_req;
	struct pdu_data_llctrl_subrate_ind ind = exp_ind;
	struct node_rx_subrate_change expected = exp_ntf;
	struct node_tx *tx;
	struct node_rx_pdu *ntf;

	test_set_role(&conn, BT_HCI_ROLE_CENTRAL);
	ull_cp_state_set(&conn, ULL_CP_CONNECTED);
	conn.lll.interval = 24U; /* 30 ms */
	req.timeout = 18U; /* 180 ms */
	/* Factor 3 would hit equality: 2 * 30 ms * 3 == 180 ms. */
	ind.subrate_factor = 2U;
	ind.timeout = req.timeout;
	expected.subrate_factor = ind.subrate_factor;
	expected.supervision_timeout = ind.timeout;

	event_prepare(&conn);
	lt_tx(LL_SUBRATE_REQ, &conn, &req);
	event_done(&conn);

	event_prepare(&conn);
	lt_rx(LL_SUBRATE_IND, &conn, &tx, &ind);
	lt_rx_q_is_empty(&conn);
	event_tx_ack(&conn, tx);
	event_done(&conn);
	ull_cp_release_tx(&conn, tx);
	ut_rx_node(NODE_SUBRATE_CHANGE, &ntf, &expected);
	ut_rx_q_is_empty();
	release_ntf(ntf);
}

ZTEST(subrate_central_rem, test_subrate_base_uses_deferred_queue_event)
{
	struct pdu_data_llctrl_subrate_req req = in_req;
	struct pdu_data_llctrl_subrate_ind ind = exp_ind;
	struct node_rx_subrate_change expected = exp_ntf;
	struct node_tx *tx;
	struct node_rx_pdu *ntf;
	struct pdu_data *pdu;

	test_set_role(&conn, BT_HCI_ROLE_CENTRAL);
	ull_cp_state_set(&conn, ULL_CP_CONNECTED);
	req.subrate_factor_min = 10U;
	req.subrate_factor_max = 10U;
	ind.subrate_factor = 10U;
	expected.subrate_factor = 10U;
	conn.lll.event_counter = 65532U;

	llcp_rr_pause(&conn);
	event_prepare(&conn);
	lt_tx(LL_SUBRATE_REQ, &conn, &req);
	event_done(&conn);
	lt_rx_q_is_empty(&conn);

	conn.lll.event_counter = 6U;
	llcp_rr_resume(&conn);
	event_prepare(&conn);
	lt_rx(LL_SUBRATE_IND, &conn, &tx, &ind);
	pdu = (struct pdu_data *)tx->pdu;
	zassert_equal(sys_le16_to_cpu(pdu->llctrl.subrate_ind.subrate_base_event), 12U);
	event_tx_ack(&conn, tx);
	event_done(&conn);
	ull_cp_release_tx(&conn, tx);
	ut_rx_node(NODE_SUBRATE_CHANGE, &ntf, &expected);
	ut_rx_q_is_empty();
	release_ntf(ntf);
}

ZTEST(subrate_periph_rem, test_subrate_peer_phase_only_update_is_silent)
{
	struct pdu_data_llctrl_subrate_ind ind = in_ind;
	struct node_rx_pdu *ntf;

	test_set_role(&conn, BT_HCI_ROLE_PERIPHERAL);
	ull_cp_state_set(&conn, ULL_CP_CONNECTED);

	event_prepare(&conn);
	lt_tx(LL_SUBRATE_IND, &conn, &ind);
	event_done(&conn);
	ut_rx_node(NODE_SUBRATE_CHANGE, &ntf, &exp_ntf);
	release_ntf(ntf);

	ind.subrate_base_event++;
	event_prepare(&conn);
	lt_tx(LL_SUBRATE_IND, &conn, &ind);
	event_done(&conn);

	zassert_equal(conn.subrate.base_event % ind.subrate_factor,
		      ind.subrate_base_event % ind.subrate_factor);
	ut_rx_q_is_empty();
	zassert_equal(llcp_ctx_buffers_free(), test_ctx_buffers_cnt());
}

ZTEST(subrate_periph_rem, test_subrate_base_received_after_counter_wrap)
{
	struct pdu_data_llctrl_subrate_ind ind = in_ind;
	struct node_rx_subrate_change expected = exp_ntf;
	struct node_rx_pdu *ntf;

	test_set_role(&conn, BT_HCI_ROLE_PERIPHERAL);
	ull_cp_state_set(&conn, ULL_CP_CONNECTED);
	conn.lll.event_counter = 6U;
	ind.subrate_factor = 10U;
	ind.subrate_base_event = 65528U;
	expected.subrate_factor = 10U;

	event_prepare(&conn);
	lt_tx(LL_SUBRATE_IND, &conn, &ind);
	event_done(&conn);
	zassert_equal(conn.subrate.base_event, 2U, "Peripheral chose the wrong phase");
	ut_rx_node(NODE_SUBRATE_CHANGE, &ntf, &expected);
	ut_rx_q_is_empty();
	release_ntf(ntf);
}

/*
 * Peripheral receives LL_SUBRATE_IND from the Central and applies it
 * immediately (Core Spec 5.1.19).
 */
ZTEST(subrate_periph_rem, test_subrate_periph_applies)
{
	struct node_rx_pdu *ntf;

	test_set_role(&conn, BT_HCI_ROLE_PERIPHERAL);
	ull_cp_state_set(&conn, ULL_CP_CONNECTED);

	event_prepare(&conn);
	lt_tx(LL_SUBRATE_IND, &conn, &in_ind);
	event_done(&conn);

	ut_rx_node(NODE_SUBRATE_CHANGE, &ntf, &exp_ntf);
	ut_rx_q_is_empty();

	zassert_equal(conn.subrate.factor, SUBRATE_MAX, "factor %u", conn.subrate.factor);

	release_ntf(ntf);
	zassert_equal(llcp_ctx_buffers_free(), test_ctx_buffers_cnt(), "Free CTX buffers %d",
		      llcp_ctx_buffers_free());
}

/*
 * Central receives an unacceptable LL_SUBRATE_REQ (Max_Latency exceeds the
 * acceptable value) and rejects it with LL_REJECT_EXT_IND; subrating is left
 * unchanged (Core Spec 5.1.20).
 */
ZTEST(subrate_central_rem, test_subrate_central_rejects)
{
	struct node_tx *tx;
	struct pdu_data_llctrl_subrate_req in_req_unacceptable = {
		.subrate_factor_min = SUBRATE_MIN,
		.subrate_factor_max = SUBRATE_MAX,
		.max_latency = 5U, /* > acc_max_latency (0) -> not acceptable */
		.continuation_number = CONT_NUMBER,
		.timeout = SUBRATE_TO,
	};
	struct pdu_data_llctrl_reject_ext_ind reject = {
		.reject_opcode = PDU_DATA_LLCTRL_TYPE_SUBRATE_REQ,
		.error_code = BT_HCI_ERR_UNSUPP_LL_PARAM_VAL,
	};

	test_set_role(&conn, BT_HCI_ROLE_CENTRAL);
	ull_cp_state_set(&conn, ULL_CP_CONNECTED);

	event_prepare(&conn);
	lt_tx(LL_SUBRATE_REQ, &conn, &in_req_unacceptable);
	event_done(&conn);

	event_prepare(&conn);
	lt_rx(LL_REJECT_EXT_IND, &conn, &tx, &reject);
	lt_rx_q_is_empty(&conn);
	event_done(&conn);
	ull_cp_release_tx(&conn, tx);

	/* No notification, subrating unchanged */
	ut_rx_q_is_empty();
	zassert_equal(conn.subrate.factor, 0U, "factor %u", conn.subrate.factor);

	zassert_equal(llcp_ctx_buffers_free(), test_ctx_buffers_cnt(), "Free CTX buffers %d",
		      llcp_ctx_buffers_free());
}

/*
 * A Central whose own Host has not set the Connection Subrating (Host Support)
 * feature bit rejects an otherwise-acceptable Peripheral request (5.1.20).
 */
ZTEST(subrate_central_rem, test_subrate_central_no_host_support)
{
	struct node_tx *tx;
	struct pdu_data_llctrl_reject_ext_ind reject = {
		.reject_opcode = PDU_DATA_LLCTRL_TYPE_SUBRATE_REQ,
		.error_code = BT_HCI_ERR_UNSUPP_REMOTE_FEATURE,
	};

	/* Clear the local Host Support bit that subrate_setup enables. */
	ll_set_host_feature(BT_LE_FEAT_BIT_CONN_SUBRATING_HOST_SUPP, 0U);

	test_set_role(&conn, BT_HCI_ROLE_CENTRAL);
	ull_cp_state_set(&conn, ULL_CP_CONNECTED);

	event_prepare(&conn);
	lt_tx(LL_SUBRATE_REQ, &conn, &in_req);
	event_done(&conn);

	event_prepare(&conn);
	lt_rx(LL_REJECT_EXT_IND, &conn, &tx, &reject);
	lt_rx_q_is_empty(&conn);
	event_done(&conn);
	ull_cp_release_tx(&conn, tx);

	ut_rx_q_is_empty();

	zassert_equal(llcp_ctx_buffers_free(), test_ctx_buffers_cnt(), "Free CTX buffers %d",
		      llcp_ctx_buffers_free());
}

/*
 * Peripheral requests subrating but the Central does not support the feature
 * and replies LL_UNKNOWN_RSP; the feature is unmasked locally and the change is
 * reported with BT_HCI_ERR_UNSUPP_REMOTE_FEATURE (5.1.20).
 */
ZTEST(subrate_periph_loc, test_subrate_legacy_reject_completes_request)
{
	struct pdu_data_llctrl_reject_ind reject = { .error_code = BT_HCI_ERR_DIFF_TRANS_COLLISION };
	struct node_rx_subrate_change expected = {
		.status = BT_HCI_ERR_DIFF_TRANS_COLLISION,
		.supervision_timeout = SUPERVISION_TIMEOUT,
	};
	struct node_rx_pdu *ntf;
	struct node_tx *tx;

	test_set_role(&conn, BT_HCI_ROLE_PERIPHERAL);
	ull_cp_state_set(&conn, ULL_CP_CONNECTED);
	zassert_equal(ull_cp_subrate_req(&conn, SUBRATE_MIN, SUBRATE_MAX, MAX_LATENCY,
				       CONT_NUMBER, SUBRATE_TO), BT_HCI_ERR_SUCCESS);
	event_prepare(&conn);
	lt_rx(LL_SUBRATE_REQ, &conn, &tx, &exp_req);
	event_done(&conn);
	ull_cp_release_tx(&conn, tx);

	event_prepare(&conn);
	lt_tx(LL_REJECT_IND, &conn, &reject);
	event_done(&conn);
	zassert_equal(conn.llcp_terminate.reason_final, 0U, "Legacy reject terminated the ACL");
	ut_rx_node(NODE_SUBRATE_CHANGE, &ntf, &expected);
	release_ntf(ntf);
	ut_rx_q_is_empty();
	zassert_equal(llcp_ctx_buffers_free(), test_ctx_buffers_cnt());
}

ZTEST(subrate_periph_loc, test_subrate_periph_unknown)
{
	uint8_t err;
	struct node_tx *tx;
	struct node_rx_pdu *ntf;
	struct pdu_data_llctrl_unknown_rsp unknown = {
		.type = PDU_DATA_LLCTRL_TYPE_SUBRATE_REQ,
	};
	struct node_rx_subrate_change exp_unsupp = {
		.status = BT_HCI_ERR_UNSUPP_REMOTE_FEATURE,
		.subrate_factor = 0U,
		.peripheral_latency = 0U,
		.continuation_number = 0U,
		.supervision_timeout = SUPERVISION_TIMEOUT,
	};

	test_set_role(&conn, BT_HCI_ROLE_PERIPHERAL);
	ull_cp_state_set(&conn, ULL_CP_CONNECTED);

	err = ull_cp_subrate_req(&conn, SUBRATE_MIN, SUBRATE_MAX, MAX_LATENCY, CONT_NUMBER,
				 SUBRATE_TO);
	zassert_equal(err, BT_HCI_ERR_SUCCESS, "err %u", err);

	event_prepare(&conn);
	lt_rx(LL_SUBRATE_REQ, &conn, &tx, &exp_req);
	lt_rx_q_is_empty(&conn);
	event_done(&conn);
	ull_cp_release_tx(&conn, tx);

	event_prepare(&conn);
	lt_tx(LL_UNKNOWN_RSP, &conn, &unknown);
	event_done(&conn);

	ut_rx_node(NODE_SUBRATE_CHANGE, &ntf, &exp_unsupp);
	ut_rx_q_is_empty();

	release_ntf(ntf);
	zassert_equal(llcp_ctx_buffers_free(), test_ctx_buffers_cnt(), "Free CTX buffers %d",
		      llcp_ctx_buffers_free());
}

static bool central_enabled(const void *global_state)
{
	ARG_UNUSED(global_state);
	return IS_ENABLED(CONFIG_BT_CENTRAL);
}

ZTEST_SUITE(subrate_central_loc, central_enabled, NULL, subrate_setup, NULL, NULL);
ZTEST_SUITE(subrate_periph_loc, NULL, NULL, subrate_setup, NULL, NULL);
ZTEST_SUITE(subrate_central_rem, central_enabled, NULL, subrate_setup, NULL, NULL);
ZTEST_SUITE(subrate_periph_rem, NULL, NULL, subrate_setup, NULL, NULL);
