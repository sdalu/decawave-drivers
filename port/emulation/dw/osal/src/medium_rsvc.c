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
 * still answering. The datagrams become the node's inputs,
 * emu_node_rx() and emu_node_tx_done() (node.c).
 */

#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>

#include "node.h"


/* Send one packet to the server, and keep the latch. A server that has
 * gone is not fatal: a node outliving its medium is how every
 * simulation ends, and aborting there turns an orderly shutdown into
 * what looks like a crash. The call returns -1, and e_out_send() puts
 * the model idle.
 *
 * The latch says it once per spell: set the first time the server does
 * not answer, cleared when it answers again, so that a server which
 * stalls once and recovers is reported once per spell rather than once
 * ever. Two threads of a node may send at once (the host's write, the
 * deadline thread's pass), so the latch is one atomic exchange: the
 * medium takes no lock of the node's.
 */
struct e_medium_rsvc {
    rsvc_t	*rsvc;
    atomic_bool	 gone;
};

void *emu_medium_rsvc_ctx(rsvc_t *rsvc) {
    struct e_medium_rsvc *m = malloc(sizeof(*m));

    if (m == NULL)
	EMU_FATAL("no memory for the rsvc medium");
    m->rsvc = rsvc;
    atomic_init(&m->gone, false);
    return m;
}

static int e_medium_rsvc_send(struct e_medium_rsvc *m,
			      struct dw1000_emulation *e,
			      struct dw1000_driver_iopkt *pkt, size_t len) {
    // Read only by the assertion, which test builds compile.
    (void)e;
    E_ASSERT_UNLOCKED(e);
    /* Not const: rsvc_i() takes void*, and adding a cast here to keep a
     * const that the call cannot honour would say less than this does.
     */
    bool gone  = rsvc_i(m->rsvc, RSVC_UWB_IO, pkt, len) < 0;
    bool was   = atomic_exchange(&m->gone, gone);
    bool first = gone && !was;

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
 * that is a no-op. The node's own threads still send through the
 * context: they are stopped before it is freed.
 */
static void e_medium_rsvc_detach(void *ctx, struct dw1000_emulation *e) {
    struct e_medium_rsvc *m = ctx;

    rsvc_unregister(m->rsvc, RSVC_UWB_IO);
    dw1000_emulation_stop(e);
    free(m);
}

const struct emu_medium emu_medium_rsvc = {
    .tx     = e_medium_rsvc_tx,
    .rx_on  = e_medium_rsvc_rx_on,
    .detach = e_medium_rsvc_detach,
};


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
