/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The rsvc medium: a frame or a receiver enable sent to the medium
 * server, a datagram the server sends checked and handed to the receiver
 * or the transmitter, and the latch that says whether the server is
 * still answering. Also the two inputs every medium delivers,
 * emu_node_rx() and emu_node_tx_done().
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <pthread.h>

#include "model.h"
#include "medium.h"


/* The medium server answered a call. Clears the unreachable latch, so
 * that a server which stalls once and recovers is reported once per
 * spell rather than once ever.
 */
static void e_medium_ok(struct dw1000_emulation *e) {
    /* medium_gone is guarded by the mutex, the read included: an
     * unlocked test races e_medium_lost()'s write.
     */
    e_lock(e);
    e->medium_gone = false;
    e_unlock(e);
}

/* The medium server is unreachable.
 *
 * Returns true the first time, so the caller can say so once. Takes the
 * mutex itself: the callers are the paths that talk to the server, and
 * those run with it released.
 */
static bool e_medium_lost(struct dw1000_emulation *e) {
    bool first;

    e_lock(e);
    first = !e->medium_gone;
    e->medium_gone = true;


    /* Nothing is on the air any more, and nothing is going to complete.
     * Say so in the model's own state rather than leaving it in TX or RX
     * waiting for a report that cannot arrive, and drop the deadlines
     * with it.
     */
    e_deadline_disarm_all_locked(e);
    E_SET_STATE(e, IDLE);
    e_unlock(e);

    return first;
}

/* Send one packet to the server. A server that has gone is not fatal: a
 * node outliving its medium is how every simulation ends, and aborting
 * there turns an orderly shutdown into what looks like a crash. The
 * model goes IDLE (e_medium_lost()): a receiver then never hears
 * anything again, which is the truthful model of a radio with nothing on
 * the other end, and a transmitter does not sit in TX waiting for a
 * TX_DONE that cannot come, refusing every later command on the
 * "transmit in progress" check.
 */
static int e_medium_rsvc_send(rsvc_t *rsvc, struct dw1000_emulation *e,
			      struct dw1000_driver_iopkt *pkt, size_t len) {
    E_ASSERT_UNLOCKED(e);
    /* Not const: rsvc_i() takes void*, and adding a cast here to keep a
     * const that the call cannot honour would say less than this does.
     */
    if (rsvc_i(rsvc, RSVC_UWB_IO, pkt, len) < 0) {
	if (e_medium_lost(e))
	    EMU_WARNING("the medium server is not answering; this node"
			" hears and says nothing until it does");
	return -1;
    }
    e_medium_ok(e);
    return 0;
}

static int e_medium_rsvc_tx(void *ctx, struct dw1000_emulation *e,
			    struct emu_tx *tx) {
    tx->pkt.drvid = (uintptr_t) e;
    return e_medium_rsvc_send(ctx, e, &tx->pkt, tx->len);
}

static int e_medium_rsvc_rx_on(void *ctx, struct dw1000_emulation *e) {
    struct dw1000_driver_iopkt iopkt = {
	 .drvid           = (uintptr_t) e,
	 .type            = DW1000_RSVC_RX_CONFIG,
	 .rx_config.flags = 0,
    };
    return e_medium_rsvc_send(ctx, e, &iopkt,
			      DW1000_DRIVER_PKTLEN_RX_CONFIG());
}

/* The reader calls rsvc_uwb_handler() with this model as its argument,
 * and rsvc_unregister() returns only once no call is running, after
 * which none starts. Once rsvc_close() has run there is no reader and
 * this is a no-op.
 */
static void e_medium_rsvc_detach(void *ctx, struct dw1000_emulation *e) {
    (void)e;
    rsvc_unregister(ctx, RSVC_UWB_IO);
}

const struct emu_medium emu_medium_rsvc = {
    .tx     = e_medium_rsvc_tx,
    .rx_on  = e_medium_rsvc_rx_on,
    .detach = e_medium_rsvc_detach,
};


void emu_node_rx(struct dw1000_emulation *e, const struct emu_rx *rx) {
    bool edge  = false;
    bool taken = false;

    if ((rx->len < 2) || (rx->len > DW1000_LEN_RX_BUFFER)) {
	EMU_WARNING("RX frame of %zu bytes, outside 2 to %d, dropped",
		    rx->len, DW1000_LEN_RX_BUFFER);
	return;
    }

    e_lock(e);
    emu_time_t now = e_clock_full();
    if (!e_rx_arrival_locked(e, now, rx, &edge, &taken))
	goto done;

    edge = e_irq_update_locked(e, now);
    if (taken)
	e_dblbuff_advance_ic_locked(e);

 done:
    e_unlock(e);

    if (edge) e_irq_fire(e);
}

void emu_node_tx_done(struct dw1000_emulation *e,
		      uint64_t stamp, uint32_t seq) {
    bool edge = false;

    e_lock(e);
    emu_time_t now = e_clock_full();
    if (e_tx_done_locked(e, now, stamp, seq))
	edge = e_irq_update_locked(e, now);
    e_unlock(e);

    if (edge) e_irq_fire(e);
}


void rsvc_uwb_handler(rsvc_t *rsvc, uint16_t type, void *data, size_t length, void *args) {
    struct dw1000_driver_iopkt *iopkt = data;
    struct dw1000_emulation    *e     = args;

    /* The service type is what got us here, and the connection is reached
     * through the emulation; neither is needed again.
     */
    (void)rsvc; (void)type;

    /* The datagram comes from the medium, which is another program: no
     * field is read before the length says it is there, and what does
     * not fit is dropped with the model untouched.
     */
    if (length < DW1000_DRIVER_PKT_HDRLEN) {
	EMU_WARNING("interrupt datagram too short for its header"
		    " (%zu bytes), dropped", length);
	return;
    }

    /* A datagram longer than the packet cannot be one the medium built
     * from this protocol: reading it would run past the frame array.
     */
    if (length > sizeof(*iopkt)) {
	EMU_WARNING("interrupt datagram longer than any packet"
		    " (%zu bytes), dropped", length);
	return;
    }

    size_t iopktlen = length;

    EMU_DEBUG("Got RSVC interrupt (type: 0x%0x)", iopkt->type);

    switch (iopkt->type) {
    case DW1000_RSVC_RX:
	if (iopktlen < offsetof(struct dw1000_driver_iopkt, rx.frame) + 2) {
	    EMU_WARNING("RX datagram too short for a frame and its FCS"
			" (%zu bytes), dropped", iopktlen);
	    return;
	}
	if (iopktlen - offsetof(struct dw1000_driver_iopkt, rx.frame)
	    > DW1000_LEN_RX_BUFFER) {
	    EMU_WARNING("RX frame longer than the receive buffer"
			" (%zu bytes), dropped", iopktlen);
	    return;
	}
	struct emu_rx rx = {
	    .stamp   = dw1000_le64_to_cpu(iopkt->rx.timestamp),
	    .ranging = iopkt->rx.flags & DW1000_RSVC_FLG_RANGING,
	    .len     = iopktlen - offsetof(struct dw1000_driver_iopkt,
					   rx.frame),
	    .frame   = iopkt->rx.frame,
	};
	emu_node_rx(e, &rx);
	return;
    case DW1000_RSVC_TX_DONE:
	if (iopktlen < offsetof(struct dw1000_driver_iopkt,
				tx_done.seq) +
	               sizeof(iopkt->tx_done.seq)) {
	    EMU_WARNING("TX_DONE datagram too short for its sequence"
			" (%zu bytes), dropped", iopktlen);
	    return;
	}
	emu_node_tx_done(e, dw1000_le64_to_cpu(iopkt->tx_done.timestamp),
			 iopkt->tx_done.seq);
	return;
    default:
	EMU_WARNING("interrupt datagram of unknown type 0x%x"
		    " (%zu bytes), dropped", iopkt->type, iopktlen);
	return;
    }
}
