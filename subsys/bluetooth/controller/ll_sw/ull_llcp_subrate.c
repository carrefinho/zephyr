/*
 * Copyright (c) 2026 The ZMK Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * LE Connection Subrating, Bluetooth Core Specification v5.3+:
 *   - Vol 6, Part B, Section 4.5.1   (subrated connection events)
 *   - Vol 6, Part B, Section 5.1.19  (Connection Subrate Update procedure, Central)
 *   - Vol 6, Part B, Section 5.1.20  (Connection Subrate Request procedure, Peripheral)
 *   - Vol 6, Part B, Section 2.4.2.36/37 (LL_SUBRATE_REQ / LL_SUBRATE_IND)
 *
 * The two procedures are role-asymmetric:
 *   - Only the Central sends LL_SUBRATE_IND (5.1.19). It enters subrate transition
 *     mode and the new parameters take effect once the IND is acknowledged.
 *   - Only the Peripheral sends LL_SUBRATE_REQ (5.1.20). The Central either runs
 *     5.1.19 in response, or rejects with LL_REJECT_EXT_IND.
 *   - The Peripheral applies an LL_SUBRATE_IND immediately on receipt and shall accept.
 *
 * NOTE: This implements the control plane (negotiation, PDUs, HCI event). The actual
 * connection-event skipping in the LLL scheduler and the Central subrate-transition
 * listening window are wired separately (see TODO(subrate-sched) markers); until then
 * negotiated parameters are stored and reported but do not yet change radio scheduling.
 */

#include <zephyr/kernel.h>

#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/slist.h>
#include <zephyr/sys/util.h>

#include <zephyr/bluetooth/hci_types.h>

#include "hal/ccm.h"

#include "util/util.h"
#include "util/mem.h"
#include "util/memq.h"
#include "util/dbuf.h"

#include "pdu_df.h"
#include "lll/pdu_vendor.h"
#include "pdu.h"

#include "ll.h"
#include "ll_feat.h"
#include "ll_settings.h"

#include "lll.h"
#include "lll/lll_df_types.h"
#include "lll_conn.h"

#include "lll_conn_iso.h"

#include "ull_tx_queue.h"

#include "isoal.h"
#include "ull_iso_types.h"
#include "ull_conn_iso_types.h"
#include "ull_conn_iso_internal.h"

#include "ull_conn_internal.h"
#include "ull_conn_types.h"

#include "ull_internal.h"
#include "ull_llcp.h"
#include "ull_llcp_features.h"
#include "ull_llcp_internal.h"

#include <soc.h>
#include "hal/debug.h"

#if defined(CONFIG_BT_CTLR_SUBRATING)

/* Parameter ranges, Core Spec Vol 4, Part E, Section 7.8.124 */
#define SUBRATE_FACTOR_MIN          0x0001U
#define SUBRATE_FACTOR_MAX          0x01F4U /* 500 */
#define SUBRATE_MAX_LATENCY_MAX     0x01F3U /* 499 */
#define SUBRATE_CONT_NUM_MAX        0x01F3U /* 499 */
#define SUBRATE_TIMEOUT_MIN         0x000AU /* 100 ms */
#define SUBRATE_TIMEOUT_MAX         0x0C80U /* 32 s */

/* subrate_factor * (max_latency + 1) shall be <= 500 (Vol 6, Part B, 4.5.1) */
#define SUBRATE_FACTOR_LATENCY_PRODUCT_MAX 500U

/* Offset, in (underlying) connection events, used by the Central to place the
 * new connSubrateBaseEvent in the near future. Mirrors CONN_UPDATE_INSTANT_DELTA.
 */
#define SUBRATE_BASE_EVENT_DELTA    6U

/* LLCP Local Procedure Subrate FSM states */
enum {
	LP_SUBRATE_STATE_IDLE = LLCP_STATE_IDLE,
	/* Peripheral-initiated request (5.1.20) */
	LP_SUBRATE_STATE_WAIT_TX_SUBRATE_REQ,
	LP_SUBRATE_STATE_WAIT_RX_SUBRATE_IND,
	/* Central-initiated update (5.1.19) */
	LP_SUBRATE_STATE_WAIT_TX_SUBRATE_IND,
	LP_SUBRATE_STATE_WAIT_TX_ACK_SUBRATE_IND,
	LP_SUBRATE_STATE_WAIT_NTF_AVAIL,
};

/* LLCP Local Procedure Subrate FSM events */
enum {
	/* Procedure run */
	LP_SUBRATE_EVT_RUN,
	/* Indication received */
	LP_SUBRATE_EVT_SUBRATE_IND,
	/* Reject response received */
	LP_SUBRATE_EVT_REJECT,
	/* Unknown response received */
	LP_SUBRATE_EVT_UNKNOWN,
	/* Tx Ack received */
	LP_SUBRATE_EVT_ACK,
};

/* LLCP Remote Procedure Subrate FSM states */
enum {
	RP_SUBRATE_STATE_IDLE = LLCP_STATE_IDLE,
	/* Central handling a peripheral request (5.1.20 -> 5.1.19) */
	RP_SUBRATE_STATE_WAIT_RX_SUBRATE_REQ,
	RP_SUBRATE_STATE_WAIT_TX_SUBRATE_IND,
	RP_SUBRATE_STATE_WAIT_TX_ACK_SUBRATE_IND,
	RP_SUBRATE_STATE_WAIT_TX_REJECT_EXT_IND,
	/* Peripheral handling a central indication (5.1.19) */
	RP_SUBRATE_STATE_WAIT_RX_SUBRATE_IND,
	RP_SUBRATE_STATE_WAIT_NTF_AVAIL,
};

/* LLCP Remote Procedure Subrate FSM events */
enum {
	/* Procedure run */
	RP_SUBRATE_EVT_RUN,
	/* Request received */
	RP_SUBRATE_EVT_SUBRATE_REQ,
	/* Indication received */
	RP_SUBRATE_EVT_SUBRATE_IND,
	/* Tx Ack received */
	RP_SUBRATE_EVT_ACK,
};

#if defined(CONFIG_BT_CENTRAL)
struct proc_ctx *llcp_subrate_awaiting_ack(struct ll_conn *conn)
{
	struct proc_ctx *ctx = llcp_lr_peek(conn);

	if (ctx && ctx->proc == PROC_SUBRATE_UPDATE &&
	    ctx->state == LP_SUBRATE_STATE_WAIT_TX_ACK_SUBRATE_IND) {
		return ctx;
	}

	ctx = llcp_rr_peek(conn);
	if (ctx && ctx->proc == PROC_SUBRATE_UPDATE &&
	    ctx->state == RP_SUBRATE_STATE_WAIT_TX_ACK_SUBRATE_IND) {
		return ctx;
	}

	return NULL;
}
#endif /* CONFIG_BT_CENTRAL */

/*
 * Shared helpers
 */

/* Core Vol 6, Part B, 5.1.19 uses the top two bits of the event counter
 * when the indication is first queued to disambiguate the phase after wrap.
 */
static uint16_t subrate_base_event_calc(struct ll_conn *conn, uint16_t factor)
{
	uint16_t event = ull_conn_event_counter(conn);
	uint16_t epoch_end = event | BIT_MASK(14);
	uint32_t base = (uint32_t)event + SUBRATE_BASE_EVENT_DELTA;

	if (base > epoch_end) {
		/* Preserve the selected phase in the queue event's epoch. */
		base -= DIV_ROUND_UP(base - epoch_end, factor) * factor;
	}

	return (uint16_t)base;
}

/* Validate a received LL_SUBRATE_REQ against the Host-provided acceptable
 * parameters and, if acceptable, fill in the negotiated values to be sent in
 * the LL_SUBRATE_IND. Core Spec Vol 6, Part B, Section 5.1.20.
 * Returns true if the request is acceptable.
 */
__maybe_unused static bool subrate_req_negotiate(struct ll_conn *conn, struct proc_ctx *ctx)
{
	const uint16_t req_min = ctx->data.subrate.subrate_factor_min;
	const uint16_t req_max = ctx->data.subrate.subrate_factor_max;
	const uint16_t req_latency = ctx->data.subrate.max_latency;
	const uint16_t req_cont = ctx->data.subrate.continuation_number;
	const uint16_t req_timeout = ctx->data.subrate.timeout;

	const uint16_t acc_min = conn->subrate.acc_factor_min;
	const uint16_t acc_max = conn->subrate.acc_factor_max;
	const uint16_t acc_latency = conn->subrate.acc_max_latency;
	const uint16_t acc_timeout = conn->subrate.acc_supervision_timeout;
	const uint16_t acc_cont = conn->subrate.acc_continuation_number;

	uint32_t max_events;
	uint16_t factor;
	uint16_t latency;
	uint16_t cont;
	uint16_t timeout;

	/* Acceptance criteria (5.1.20) */
	if ((req_latency > acc_latency) || (req_timeout > acc_timeout) ||
	    (req_max < acc_min) || (req_min > acc_max)) {
		return false;
	}

	/* Supervision timeout must exceed 2 x connInterval x SubrateFactorMin x
	 * (Max_Latency + 1). connInterval is in 1.25 ms units and the timeout in
	 * 10 ms units, so the comparison is scaled by 4 (see ull_llcp_conn_upd.c).
	 */
	if (((uint32_t)req_timeout * 4U) <=
	    ((uint32_t)conn->lll.interval * req_min * (req_latency + 1U))) {
		return false;
	}

	/* The selected factor and latency must also satisfy the strict timeout
	 * bound. Subtract one before dividing to exclude equality.
	 */
	max_events = MIN(SUBRATE_FACTOR_LATENCY_PRODUCT_MAX,
			 ((uint32_t)req_timeout * 4U - 1U) / conn->lll.interval);
	factor = MIN(MIN(acc_max, req_max), max_events);
	if (factor < MAX(acc_min, req_min) ||
	    factor < SUBRATE_FACTOR_MIN || factor > SUBRATE_FACTOR_MAX) {
		return false;
	}

	latency = MIN(MIN(req_latency, acc_latency), max_events / factor - 1U);

	cont = MIN(MAX(acc_cont, req_cont), (uint16_t)(factor - 1U));
	timeout = MIN(req_timeout, acc_timeout);
	if (!ull_conn_subrate_cis_timeout_valid(conn, timeout)) {
		return false;
	}

	ctx->data.subrate.subrate_factor = factor;
	ctx->data.subrate.latency = latency;
	ctx->data.subrate.continuation_number = cont;
	ctx->data.subrate.timeout = timeout;

	return true;
}

/* Choose the parameters for a Central-initiated update (5.1.19), driven by the
 * Host's HCI_LE_Subrate_Request values already stored in ctx. The Host has
 * validated ranges and the latency/timeout relationship; pick the largest
 * acceptable subrate factor for maximum power saving.
 */
__maybe_unused static void subrate_ind_params_calc(struct ll_conn *conn, struct proc_ctx *ctx)
{
	uint16_t factor = ctx->data.subrate.subrate_factor_max;
	uint16_t latency = ctx->data.subrate.max_latency;
	uint16_t cont = ctx->data.subrate.continuation_number;

	if (factor < SUBRATE_FACTOR_MIN) {
		factor = SUBRATE_FACTOR_MIN;
	}

	if (factor * (latency + 1U) > SUBRATE_FACTOR_LATENCY_PRODUCT_MAX) {
		latency = (SUBRATE_FACTOR_LATENCY_PRODUCT_MAX / factor) - 1U;
	}

	cont = MIN(cont, (uint16_t)(factor - 1U));

	ctx->data.subrate.subrate_factor = factor;
	ctx->data.subrate.latency = latency;
	ctx->data.subrate.continuation_number = cont;
	/* timeout already in ctx from the Host request */
	ctx->data.subrate.subrate_base_event = subrate_base_event_calc(conn, factor);
}

/* Store the negotiated subrate parameters on the connection. The peripheral
 * connection-event scheduler in ull_conn_done() consumes conn->subrate.* to
 * skip to subrated events (5.1.19/5.1.20 + 4.5.1).
 */
static void subrate_apply(struct ll_conn *conn, struct proc_ctx *ctx)
{
	uint16_t factor = ctx->data.subrate.subrate_factor;
	uint16_t base_event = ctx->data.subrate.subrate_base_event;

	/* Normalise connSubrateBaseEvent to the most recent subrated event at or
	 * before the current event counter, preserving (base mod factor). Any
	 * value congruent mod factor selects the same set of subrated events, and
	 * keeping it close to "now" simplifies the scheduler's next-event math.
	 * (Mirrors NimBLE ble_ll_conn_subrate_set.)
	 */
	if (factor > 1U) {
		int16_t event_diff = (int16_t)(ull_conn_event_counter(conn) - base_event);
		int16_t subrate_events_diff = event_diff / (int16_t)factor;

		base_event += (uint16_t)(factor * subrate_events_diff);
	}

	conn->subrate.factor = factor;
	conn->subrate.base_event = base_event;
	conn->subrate.continuation_number = ctx->data.subrate.continuation_number;
	conn->subrate.peripheral_latency = ctx->data.subrate.latency;

#if defined(CONFIG_BT_PERIPHERAL)
	/* Factor one uses the ordinary peripheral-latency scheduler. */
	if (factor == 1U && conn->lll.role == BT_HCI_ROLE_PERIPHERAL) {
		conn->lll.latency = conn->subrate.peripheral_latency;
	}
#endif
	conn->subrate.cont_num_left = 0U;
	conn->supervision_timeout = ctx->data.subrate.timeout;
}

static void subrate_ntf(struct ll_conn *conn, struct proc_ctx *ctx, bool piggy_back)
{
	struct node_rx_pdu *ntf;
	struct node_rx_subrate_change *sr;

	ntf = ctx->node_ref.rx;
	ctx->node_ref.rx = NULL;
	LL_ASSERT(ntf);

	ntf->hdr.type = NODE_RX_TYPE_SUBRATE_CHANGE;
	ntf->hdr.handle = conn->lll.handle;

	sr = (struct node_rx_subrate_change *)ntf->pdu;
	sr->status = ctx->data.subrate.error;
	sr->subrate_factor = conn->subrate.factor;
	sr->peripheral_latency = conn->subrate.peripheral_latency;
	sr->continuation_number = conn->subrate.continuation_number;
	sr->supervision_timeout = conn->supervision_timeout;

	/* The RX return path delivers an indication reused for notification. */
	if (!piggy_back) {
		ll_rx_put_sched(ntf->hdr.link, ntf);
	}
}

/*
 * LLCP Local Procedure Subrate FSM
 */

static void lp_subrate_tx(struct ll_conn *conn, struct proc_ctx *ctx, uint8_t opcode)
{
	struct node_tx *tx;
	struct pdu_data *pdu;

	tx = llcp_tx_alloc(conn, ctx);
	LL_ASSERT(tx);

	pdu = (struct pdu_data *)tx->pdu;

	switch (opcode) {
#if defined(CONFIG_BT_PERIPHERAL)
	case PDU_DATA_LLCTRL_TYPE_SUBRATE_REQ:
		llcp_pdu_encode_subrate_req(ctx, pdu);
		break;
#endif /* CONFIG_BT_PERIPHERAL */
#if defined(CONFIG_BT_CENTRAL)
	case PDU_DATA_LLCTRL_TYPE_SUBRATE_IND:
		llcp_pdu_encode_subrate_ind(ctx, pdu);
		/* New parameters take effect once this PDU is acknowledged */
		ctx->node_ref.tx_ack = tx;
		break;
#endif /* CONFIG_BT_CENTRAL */
	default:
		LL_ASSERT(0);
		break;
	}

	ctx->tx_opcode = pdu->llctrl.opcode;

	llcp_tx_enqueue(conn, tx);

	/* Restart procedure response timeout timer */
	llcp_lr_prt_restart(conn);
}

static void lp_subrate_complete(struct ll_conn *conn, struct proc_ctx *ctx)
{
	llcp_lr_prt_stop(conn);
	llcp_lr_complete(conn);
	ctx->state = LP_SUBRATE_STATE_IDLE;
}

static void lp_subrate_ntf_complete(struct ll_conn *conn, struct proc_ctx *ctx, bool piggy_back)
{
	subrate_ntf(conn, ctx, piggy_back);
	lp_subrate_complete(conn, ctx);
}

#if defined(CONFIG_BT_PERIPHERAL)
static void lp_subrate_send_subrate_req(struct ll_conn *conn, struct proc_ctx *ctx)
{
	if (llcp_lr_ispaused(conn) || !llcp_tx_alloc_peek(conn, ctx)) {
		ctx->state = LP_SUBRATE_STATE_WAIT_TX_SUBRATE_REQ;
	} else {
		lp_subrate_tx(conn, ctx, PDU_DATA_LLCTRL_TYPE_SUBRATE_REQ);
		ctx->rx_opcode = PDU_DATA_LLCTRL_TYPE_SUBRATE_IND;
		ctx->state = LP_SUBRATE_STATE_WAIT_RX_SUBRATE_IND;
	}
}
#endif /* CONFIG_BT_PERIPHERAL */

#if defined(CONFIG_BT_CENTRAL)
static bool subrate_blocked_by_cpr(struct ll_conn *conn)
{
#if defined(CONFIG_BT_CTLR_CONN_PARAM_REQ)
	return conn_upd_curr == conn;
#else
	return false;
#endif
}

static void lp_subrate_send_subrate_ind(struct ll_conn *conn, struct proc_ctx *ctx)
{
	if (subrate_blocked_by_cpr(conn) || llcp_lr_ispaused(conn) ||
	    !llcp_tx_alloc_peek(conn, ctx)) {
		ctx->state = LP_SUBRATE_STATE_WAIT_TX_SUBRATE_IND;
	} else {
		subrate_ind_params_calc(conn, ctx);
		lp_subrate_tx(conn, ctx, PDU_DATA_LLCTRL_TYPE_SUBRATE_IND);
		ctx->rx_opcode = PDU_DATA_LLCTRL_TYPE_UNUSED;
		ctx->state = LP_SUBRATE_STATE_WAIT_TX_ACK_SUBRATE_IND;
	}
}
#endif /* CONFIG_BT_CENTRAL */

static void lp_subrate_st_idle(struct ll_conn *conn, struct proc_ctx *ctx, uint8_t evt,
			       void *param)
{
	switch (evt) {
	case LP_SUBRATE_EVT_RUN:
		switch (conn->lll.role) {
#if defined(CONFIG_BT_CENTRAL)
		case BT_HCI_ROLE_CENTRAL:
			if (!conn->llcp.fex.valid || !feature_peer_subrate_host(conn)) {
				ctx->data.subrate.error = BT_HCI_ERR_UNSUPP_REMOTE_FEATURE;
				if (llcp_ntf_alloc_is_available()) {
					ctx->node_ref.rx = llcp_ntf_alloc();
					lp_subrate_ntf_complete(conn, ctx, false);
				} else {
					ctx->state = LP_SUBRATE_STATE_WAIT_NTF_AVAIL;
				}
			} else {
				lp_subrate_send_subrate_ind(conn, ctx);
			}
			break;
#endif /* CONFIG_BT_CENTRAL */
#if defined(CONFIG_BT_PERIPHERAL)
		case BT_HCI_ROLE_PERIPHERAL:
			lp_subrate_send_subrate_req(conn, ctx);
			break;
#endif /* CONFIG_BT_PERIPHERAL */
		default:
			LL_ASSERT(0);
			break;
		}
		break;
	default:
		/* Ignore other evts */
		break;
	}
}

#if defined(CONFIG_BT_PERIPHERAL)
static void lp_subrate_st_wait_tx_subrate_req(struct ll_conn *conn, struct proc_ctx *ctx,
					      uint8_t evt, void *param)
{
	switch (evt) {
	case LP_SUBRATE_EVT_RUN:
		lp_subrate_send_subrate_req(conn, ctx);
		break;
	default:
		break;
	}
}

static void lp_subrate_st_wait_rx_subrate_ind(struct ll_conn *conn, struct proc_ctx *ctx,
					      uint8_t evt, void *param)
{
	struct pdu_data *pdu = (struct pdu_data *)param;

	switch (evt) {
	case LP_SUBRATE_EVT_SUBRATE_IND:
		llcp_pdu_decode_subrate_ind(ctx, pdu);
		subrate_apply(conn, ctx);
		ctx->data.subrate.error = BT_HCI_ERR_SUCCESS;
		lp_subrate_ntf_complete(conn, ctx, true);
		return;
	case LP_SUBRATE_EVT_UNKNOWN:
		/* Peer does not support the feature; disable locally */
		feature_unmask_features(conn, LL_FEAT_BIT_CONN_SUBRATING);
		ctx->data.subrate.error = BT_HCI_ERR_UNSUPP_REMOTE_FEATURE;
		break;
	case LP_SUBRATE_EVT_REJECT:
		ctx->data.subrate.error = pdu->llctrl.opcode == PDU_DATA_LLCTRL_TYPE_REJECT_IND ?
			pdu->llctrl.reject_ind.error_code : pdu->llctrl.reject_ext_ind.error_code;
		break;
	default:
		return;
	}

	/* A failed request may wait for a buffer, but no longer owns PDUs. */
	ctx->rx_opcode = PDU_DATA_LLCTRL_TYPE_UNUSED;
	ctx->tx_opcode = PDU_DATA_LLCTRL_TYPE_UNUSED;
	if (llcp_ntf_alloc_is_available()) {
		ctx->node_ref.rx = llcp_ntf_alloc();
		lp_subrate_ntf_complete(conn, ctx, false);
	} else {
		ctx->state = LP_SUBRATE_STATE_WAIT_NTF_AVAIL;
	}
}
#endif /* CONFIG_BT_PERIPHERAL */

#if defined(CONFIG_BT_CENTRAL)
static void lp_subrate_st_wait_tx_subrate_ind(struct ll_conn *conn, struct proc_ctx *ctx,
					      uint8_t evt, void *param)
{
	switch (evt) {
	case LP_SUBRATE_EVT_RUN:
		lp_subrate_send_subrate_ind(conn, ctx);
		break;
	default:
		break;
	}
}

static void lp_subrate_st_wait_tx_ack_subrate_ind(struct ll_conn *conn, struct proc_ctx *ctx,
						  uint8_t evt, void *param)
{
	switch (evt) {
	case LP_SUBRATE_EVT_ACK:
		/* IND acknowledged: leave subrate transition mode and apply. */
		subrate_apply(conn, ctx);
		ctx->data.subrate.error = BT_HCI_ERR_SUCCESS;
		if (llcp_ntf_alloc_is_available()) {
			ctx->node_ref.rx = llcp_ntf_alloc();
			lp_subrate_ntf_complete(conn, ctx, false);
		} else {
			ctx->state = LP_SUBRATE_STATE_WAIT_NTF_AVAIL;
		}
		break;
	default:
		break;
	}
}
#endif /* CONFIG_BT_CENTRAL */

static void lp_subrate_st_wait_ntf_avail(struct ll_conn *conn, struct proc_ctx *ctx,
					 uint8_t evt, void *param)
{
	switch (evt) {
	case LP_SUBRATE_EVT_RUN:
		if (llcp_ntf_alloc_is_available()) {
			ctx->node_ref.rx = llcp_ntf_alloc();
			lp_subrate_ntf_complete(conn, ctx, false);
		}
		break;
	default:
		break;
	}
}

static void lp_subrate_execute_fsm(struct ll_conn *conn, struct proc_ctx *ctx, uint8_t evt,
				   void *param)
{
	switch (ctx->state) {
	case LP_SUBRATE_STATE_IDLE:
		lp_subrate_st_idle(conn, ctx, evt, param);
		break;
#if defined(CONFIG_BT_PERIPHERAL)
	case LP_SUBRATE_STATE_WAIT_TX_SUBRATE_REQ:
		lp_subrate_st_wait_tx_subrate_req(conn, ctx, evt, param);
		break;
	case LP_SUBRATE_STATE_WAIT_RX_SUBRATE_IND:
		lp_subrate_st_wait_rx_subrate_ind(conn, ctx, evt, param);
		break;
#endif /* CONFIG_BT_PERIPHERAL */
#if defined(CONFIG_BT_CENTRAL)
	case LP_SUBRATE_STATE_WAIT_TX_SUBRATE_IND:
		lp_subrate_st_wait_tx_subrate_ind(conn, ctx, evt, param);
		break;
	case LP_SUBRATE_STATE_WAIT_TX_ACK_SUBRATE_IND:
		lp_subrate_st_wait_tx_ack_subrate_ind(conn, ctx, evt, param);
		break;
#endif /* CONFIG_BT_CENTRAL */
	case LP_SUBRATE_STATE_WAIT_NTF_AVAIL:
		lp_subrate_st_wait_ntf_avail(conn, ctx, evt, param);
		break;
	default:
		LL_ASSERT(0);
		break;
	}
}

void llcp_lp_subrate_rx(struct ll_conn *conn, struct proc_ctx *ctx, struct node_rx_pdu *rx)
{
	struct pdu_data *pdu = (struct pdu_data *)rx->pdu;

	switch (pdu->llctrl.opcode) {
	case PDU_DATA_LLCTRL_TYPE_SUBRATE_IND:
		lp_subrate_execute_fsm(conn, ctx, LP_SUBRATE_EVT_SUBRATE_IND, pdu);
		break;
	case PDU_DATA_LLCTRL_TYPE_UNKNOWN_RSP:
		lp_subrate_execute_fsm(conn, ctx, LP_SUBRATE_EVT_UNKNOWN, pdu);
		break;
	case PDU_DATA_LLCTRL_TYPE_REJECT_IND:
	case PDU_DATA_LLCTRL_TYPE_REJECT_EXT_IND:
		lp_subrate_execute_fsm(conn, ctx, LP_SUBRATE_EVT_REJECT, pdu);
		break;
	default:
		/* Invalid PDU received, terminate connection */
		conn->llcp_terminate.reason_final = BT_HCI_ERR_LMP_PDU_NOT_ALLOWED;
		lp_subrate_complete(conn, ctx);
		break;
	}
}

void llcp_lp_subrate_tx_ack(struct ll_conn *conn, struct proc_ctx *ctx, struct node_tx *tx)
{
	lp_subrate_execute_fsm(conn, ctx, LP_SUBRATE_EVT_ACK, tx);
}

void llcp_lp_subrate_init_proc(struct proc_ctx *ctx)
{
	ctx->state = LP_SUBRATE_STATE_IDLE;
}

void llcp_lp_subrate_run(struct ll_conn *conn, struct proc_ctx *ctx, void *param)
{
	lp_subrate_execute_fsm(conn, ctx, LP_SUBRATE_EVT_RUN, param);
}

/*
 * LLCP Remote Procedure Subrate FSM
 */

__maybe_unused static void rp_subrate_tx(struct ll_conn *conn, struct proc_ctx *ctx, uint8_t opcode)
{
	struct node_tx *tx;
	struct pdu_data *pdu;

	tx = llcp_tx_alloc(conn, ctx);
	LL_ASSERT(tx);

	pdu = (struct pdu_data *)tx->pdu;

	switch (opcode) {
#if defined(CONFIG_BT_CENTRAL)
	case PDU_DATA_LLCTRL_TYPE_SUBRATE_IND:
		llcp_pdu_encode_subrate_ind(ctx, pdu);
		/* New parameters take effect once this PDU is acknowledged */
		ctx->node_ref.tx_ack = tx;
		break;
	case PDU_DATA_LLCTRL_TYPE_REJECT_EXT_IND:
		llcp_pdu_encode_reject_ext_ind(pdu, PDU_DATA_LLCTRL_TYPE_SUBRATE_REQ,
					       ctx->data.subrate.error);
		break;
#endif /* CONFIG_BT_CENTRAL */
	default:
		LL_ASSERT(0);
		break;
	}

	ctx->tx_opcode = pdu->llctrl.opcode;

	llcp_tx_enqueue(conn, tx);

	llcp_rr_prt_restart(conn);
}

static void rp_subrate_complete(struct ll_conn *conn, struct proc_ctx *ctx)
{
	llcp_rr_prt_stop(conn);
	llcp_rr_complete(conn);
	ctx->state = RP_SUBRATE_STATE_IDLE;
}

static void rp_subrate_ntf_complete(struct ll_conn *conn, struct proc_ctx *ctx, bool piggy_back)
{
	subrate_ntf(conn, ctx, piggy_back);
	rp_subrate_complete(conn, ctx);
}

static void rp_subrate_apply(struct ll_conn *conn, struct proc_ctx *ctx, bool received)
{
	/* The HCI event excludes the base event, which may change independently. */
	bool changed = conn->subrate.factor != ctx->data.subrate.subrate_factor ||
		       conn->subrate.peripheral_latency != ctx->data.subrate.latency ||
		       conn->subrate.continuation_number != ctx->data.subrate.continuation_number ||
		       conn->supervision_timeout != ctx->data.subrate.timeout;

	subrate_apply(conn, ctx);
	ctx->data.subrate.error = BT_HCI_ERR_SUCCESS;
	if (!changed) {
		rp_subrate_complete(conn, ctx);
	} else if (received) {
		rp_subrate_ntf_complete(conn, ctx, true);
	} else if (llcp_ntf_alloc_is_available()) {
		ctx->node_ref.rx = llcp_ntf_alloc();
		rp_subrate_ntf_complete(conn, ctx, false);
	} else {
		ctx->state = RP_SUBRATE_STATE_WAIT_NTF_AVAIL;
	}
}

#if defined(CONFIG_BT_CENTRAL)
static void rp_subrate_send_reject_ext_ind(struct ll_conn *conn, struct proc_ctx *ctx)
{
	if (llcp_rr_ispaused(conn) || !llcp_tx_alloc_peek(conn, ctx)) {
		ctx->state = RP_SUBRATE_STATE_WAIT_TX_REJECT_EXT_IND;
	} else {
		rp_subrate_tx(conn, ctx, PDU_DATA_LLCTRL_TYPE_REJECT_EXT_IND);
		rp_subrate_complete(conn, ctx);
	}
}

static void rp_subrate_send_subrate_ind(struct ll_conn *conn, struct proc_ctx *ctx)
{
	if (subrate_blocked_by_cpr(conn) || llcp_rr_ispaused(conn) ||
	    !llcp_tx_alloc_peek(conn, ctx)) {
		ctx->state = RP_SUBRATE_STATE_WAIT_TX_SUBRATE_IND;
	} else {
		ctx->data.subrate.subrate_base_event =
			subrate_base_event_calc(conn, ctx->data.subrate.subrate_factor);
		rp_subrate_tx(conn, ctx, PDU_DATA_LLCTRL_TYPE_SUBRATE_IND);
		ctx->rx_opcode = PDU_DATA_LLCTRL_TYPE_UNUSED;
		ctx->state = RP_SUBRATE_STATE_WAIT_TX_ACK_SUBRATE_IND;
	}
}

static void rp_subrate_st_wait_rx_subrate_req(struct ll_conn *conn, struct proc_ctx *ctx,
					      uint8_t evt, void *param)
{
	switch (evt) {
	case RP_SUBRATE_EVT_SUBRATE_REQ:
		llcp_pdu_decode_subrate_req(ctx, (struct pdu_data *)param);
		if (!(ll_feat_get() & BIT64(BT_LE_FEAT_BIT_CONN_SUBRATING_HOST_SUPP))) {
			/* Core Spec 5.1.20: the Central shall reject a Peripheral
			 * request if its own Host has not set the Connection Subrating
			 * (Host Support) feature bit.
			 */
			ctx->data.subrate.error = BT_HCI_ERR_UNSUPP_REMOTE_FEATURE;
			rp_subrate_send_reject_ext_ind(conn, ctx);
		} else if (subrate_req_negotiate(conn, ctx)) {
			rp_subrate_send_subrate_ind(conn, ctx);
		} else {
			ctx->data.subrate.error = BT_HCI_ERR_UNSUPP_LL_PARAM_VAL;
			rp_subrate_send_reject_ext_ind(conn, ctx);
		}
		break;
	default:
		break;
	}
}

static void rp_subrate_st_wait_tx_subrate_ind(struct ll_conn *conn, struct proc_ctx *ctx,
					      uint8_t evt, void *param)
{
	switch (evt) {
	case RP_SUBRATE_EVT_RUN:
		rp_subrate_send_subrate_ind(conn, ctx);
		break;
	default:
		break;
	}
}

static void rp_subrate_st_wait_tx_reject_ext_ind(struct ll_conn *conn, struct proc_ctx *ctx,
						 uint8_t evt, void *param)
{
	switch (evt) {
	case RP_SUBRATE_EVT_RUN:
		rp_subrate_send_reject_ext_ind(conn, ctx);
		break;
	default:
		break;
	}
}

static void rp_subrate_st_wait_tx_ack_subrate_ind(struct ll_conn *conn, struct proc_ctx *ctx,
						  uint8_t evt, void *param)
{
	switch (evt) {
	case RP_SUBRATE_EVT_ACK:
		rp_subrate_apply(conn, ctx, false);
		break;
	default:
		break;
	}
}
#endif /* CONFIG_BT_CENTRAL */

#if defined(CONFIG_BT_PERIPHERAL)
static void rp_subrate_st_wait_rx_subrate_ind(struct ll_conn *conn, struct proc_ctx *ctx,
					      uint8_t evt, void *param)
{
	switch (evt) {
	case RP_SUBRATE_EVT_SUBRATE_IND:
		/* Peripheral shall accept and apply immediately on receipt (5.1.19) */
		llcp_pdu_decode_subrate_ind(ctx, (struct pdu_data *)param);
		rp_subrate_apply(conn, ctx, true);
		break;
	default:
		break;
	}
}
#endif /* CONFIG_BT_PERIPHERAL */

static void rp_subrate_st_wait_ntf_avail(struct ll_conn *conn, struct proc_ctx *ctx,
					 uint8_t evt, void *param)
{
	switch (evt) {
	case RP_SUBRATE_EVT_RUN:
		if (llcp_ntf_alloc_is_available()) {
			ctx->node_ref.rx = llcp_ntf_alloc();
			rp_subrate_ntf_complete(conn, ctx, false);
		}
		break;
	default:
		break;
	}
}

static void rp_subrate_st_idle(struct ll_conn *conn, struct proc_ctx *ctx, uint8_t evt,
			       void *param)
{
	switch (evt) {
	case RP_SUBRATE_EVT_RUN:
		switch (conn->lll.role) {
#if defined(CONFIG_BT_CENTRAL)
		case BT_HCI_ROLE_CENTRAL:
			ctx->state = RP_SUBRATE_STATE_WAIT_RX_SUBRATE_REQ;
			break;
#endif /* CONFIG_BT_CENTRAL */
#if defined(CONFIG_BT_PERIPHERAL)
		case BT_HCI_ROLE_PERIPHERAL:
			ctx->state = RP_SUBRATE_STATE_WAIT_RX_SUBRATE_IND;
			break;
#endif /* CONFIG_BT_PERIPHERAL */
		default:
			LL_ASSERT(0);
			break;
		}
		break;
	default:
		break;
	}
}

static void rp_subrate_execute_fsm(struct ll_conn *conn, struct proc_ctx *ctx, uint8_t evt,
				   void *param)
{
	switch (ctx->state) {
	case RP_SUBRATE_STATE_IDLE:
		rp_subrate_st_idle(conn, ctx, evt, param);
		break;
#if defined(CONFIG_BT_CENTRAL)
	case RP_SUBRATE_STATE_WAIT_RX_SUBRATE_REQ:
		rp_subrate_st_wait_rx_subrate_req(conn, ctx, evt, param);
		break;
	case RP_SUBRATE_STATE_WAIT_TX_SUBRATE_IND:
		rp_subrate_st_wait_tx_subrate_ind(conn, ctx, evt, param);
		break;
	case RP_SUBRATE_STATE_WAIT_TX_ACK_SUBRATE_IND:
		rp_subrate_st_wait_tx_ack_subrate_ind(conn, ctx, evt, param);
		break;
	case RP_SUBRATE_STATE_WAIT_TX_REJECT_EXT_IND:
		rp_subrate_st_wait_tx_reject_ext_ind(conn, ctx, evt, param);
		break;
#endif /* CONFIG_BT_CENTRAL */
#if defined(CONFIG_BT_PERIPHERAL)
	case RP_SUBRATE_STATE_WAIT_RX_SUBRATE_IND:
		rp_subrate_st_wait_rx_subrate_ind(conn, ctx, evt, param);
		break;
#endif /* CONFIG_BT_PERIPHERAL */
	case RP_SUBRATE_STATE_WAIT_NTF_AVAIL:
		rp_subrate_st_wait_ntf_avail(conn, ctx, evt, param);
		break;
	default:
		LL_ASSERT(0);
		break;
	}
}

void llcp_rp_subrate_rx(struct ll_conn *conn, struct proc_ctx *ctx, struct node_rx_pdu *rx)
{
	struct pdu_data *pdu = (struct pdu_data *)rx->pdu;

	switch (pdu->llctrl.opcode) {
	case PDU_DATA_LLCTRL_TYPE_SUBRATE_REQ:
		rp_subrate_execute_fsm(conn, ctx, RP_SUBRATE_EVT_SUBRATE_REQ, pdu);
		break;
	case PDU_DATA_LLCTRL_TYPE_SUBRATE_IND:
		rp_subrate_execute_fsm(conn, ctx, RP_SUBRATE_EVT_SUBRATE_IND, pdu);
		break;
	default:
		/* Invalid PDU received, terminate connection */
		conn->llcp_terminate.reason_final = BT_HCI_ERR_LMP_PDU_NOT_ALLOWED;
		rp_subrate_complete(conn, ctx);
		break;
	}
}

void llcp_rp_subrate_tx_ack(struct ll_conn *conn, struct proc_ctx *ctx, struct node_tx *tx)
{
	rp_subrate_execute_fsm(conn, ctx, RP_SUBRATE_EVT_ACK, tx);
}

void llcp_rp_subrate_init_proc(struct proc_ctx *ctx)
{
	ctx->state = RP_SUBRATE_STATE_IDLE;
}

void llcp_rp_subrate_run(struct ll_conn *conn, struct proc_ctx *ctx, void *param)
{
	rp_subrate_execute_fsm(conn, ctx, RP_SUBRATE_EVT_RUN, param);
}

#endif /* CONFIG_BT_CTLR_SUBRATING */
