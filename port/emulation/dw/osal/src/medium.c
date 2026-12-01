/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The register model's side of the medium server: a datagram the server
 * sends, checked and handed to the receiver or the transmitter, and the
 * latch that says whether the server is still answering.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <pthread.h>

#include "model.h"


/* The medium server answered a call. Clears the unreachable latch, so
 * that a server which stalls once and recovers is reported once per
 * spell rather than once ever.
 */
void e_medium_ok(struct dw1000_emulation *e) {
    /* medium_gone is guarded by the mutex, the read included: an
     * unlocked test races e_medium_lost()'s write.
     */
    pthread_mutex_lock(&e->mutex);
    e->medium_gone = false;
    pthread_mutex_unlock(&e->mutex);
}

/* The medium server is unreachable.
 *
 * Returns true the first time, so the caller can say so once. Takes the
 * mutex itself: the callers are the paths that talk to the server, and
 * those run with it released.
 */
bool e_medium_lost(struct dw1000_emulation *e) {
    bool first;

    pthread_mutex_lock(&e->mutex);
    first = !e->medium_gone;
    e->medium_gone = true;


    /* Nothing is on the air any more, and nothing is going to complete.
     * Say so in the model's own state rather than leaving it in TX or RX
     * waiting for a report that cannot arrive, and drop the deadlines
     * with it.
     */
    e_deadline_disarm_all(e);
    E_SET_STATE(e, IDLE);
    pthread_mutex_unlock(&e->mutex);

    return first;
}


void rsvc_uwb_handler(rsvc_t *rsvc, uint16_t type, void *data, size_t length, void *args) {
    struct dw1000_driver_iopkt *iopkt = data;
    struct dw1000_emulation    *e     = args;
    bool                        edge  = false;
    bool                        taken = false;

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
	break;
    case DW1000_RSVC_TX_DONE:
	if (iopktlen < offsetof(struct dw1000_driver_iopkt,
				tx_done.seq) +
	               sizeof(iopkt->tx_done.seq)) {
	    EMU_WARNING("TX_DONE datagram too short for its sequence"
			" (%zu bytes), dropped", iopktlen);
	    return;
	}
	break;
    default:
	EMU_WARNING("interrupt datagram of unknown type 0x%x"
		    " (%zu bytes), dropped", iopkt->type, iopktlen);
	return;
    }

    pthread_mutex_lock(&e->mutex);

    // Dispatch according to type
    switch (iopkt->type) {
    case DW1000_RSVC_RX:
	if (!e_rx_arrival(e, iopkt, iopktlen, &edge, &taken))
	    goto done;
	break;
	
    case DW1000_RSVC_TX_DONE:
	if (!e_tx_done(e, iopkt))
	    goto done;
	break;

    default:
	/* Types were filtered on arrival, so this is the model's own
	 * bug.
	 */
	DW1000_ASSERT(false, "interrupt type was checked on arrival");
    }


    edge = e_irq_update(e);
    if (taken)
	e_dblbuff_advance_ic(e);

 done:
    pthread_mutex_unlock(&e->mutex);

    if (edge) e_irq_fire(e);
}
