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
 * emu_node_rx() and emu_node_tx_done(), each one hold and then the
 * send of what that hold queued.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <pthread.h>

#include "model.h"
#include "medium.h"


/* Send one packet to the server, and keep the latch. A server that has
 * gone is not fatal: a node outliving its medium is how every
 * simulation ends, and aborting there turns an orderly shutdown into
 * what looks like a crash. The call returns -1, and e_out_send() puts
 * the model idle.
 *
 * The latch says it once per spell: set the first time the server does
 * not answer, cleared when it answers again, so that a server which
 * stalls once and recovers is reported once per spell rather than once
 * ever. medium_gone is guarded by the mutex, taken after the call: it
 * is never held across rsvc_i().
 */
static int e_medium_rsvc_send(rsvc_t *rsvc, struct dw1000_emulation *e,
			      struct dw1000_driver_iopkt *pkt, size_t len) {
    E_ASSERT_UNLOCKED(e);
    /* Not const: rsvc_i() takes void*, and adding a cast here to keep a
     * const that the call cannot honour would say less than this does.
     */
    bool gone = rsvc_i(rsvc, RSVC_UWB_IO, pkt, len) < 0;

    e_lock(e);
    bool first = gone && !e->medium_gone;
    e->medium_gone = gone;
    e_unlock(e);

    if (first)
	EMU_WARNING("the medium server is not answering; this node"
		    " hears and says nothing until it does");
    return gone ? -1 : 0;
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


/* The two inputs below run on the rsvc reader with this medium. Neither
 * queues a frame or a receiver enable in any state (an automatic
 * re-enable tells the medium nothing, e_rx_auto_reenable()), so what
 * they take is empty and the reader never calls rsvc_i(), whose reply
 * only the reader can read. They take it all the same: what a thread
 * sends is what its own hold queued, on every medium.
 */
void emu_node_rx(struct dw1000_emulation *e, const struct emu_rx *rx) {
    struct emu_sends own;
    bool taken = false;

    if ((rx->len < 2) || (rx->len > DW1000_LEN_RX_BUFFER)) {
	EMU_WARNING("RX frame of %zu bytes, outside 2 to %d, dropped",
		    rx->len, DW1000_LEN_RX_BUFFER);
	return;
    }

    e_lock(e);
    emu_time_t now = e_clock_full();
    if (e_rx_arrival_locked(e, now, rx, &taken)) {
	e_irq_update_locked(e, now);
	if (taken)
	    e_dblbuff_advance_ic_locked(e);
    }
    e_out_take_locked(e, &own);
    e_unlock(e);

    e_out_send(e, &own);
}

void emu_node_tx_done(struct dw1000_emulation *e,
		      uint64_t stamp, uint32_t seq) {
    struct emu_sends own;

    e_lock(e);
    emu_time_t now = e_clock_full();
    if (e_tx_done_locked(e, now, stamp, seq))
	e_irq_update_locked(e, now);
    e_out_take_locked(e, &own);
    e_unlock(e);

    e_out_send(e, &own);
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
