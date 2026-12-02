/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The node's input sequence, which every emu_node_* call and every
 * public knob that reaches the core runs:
 *
 *   1. enter: the mutex, and the next deadline as the hold finds it;
 *   2. the core input, at the instant read in this hold;
 *   3. the take of what the input queued (e_out_take_locked());
 *   4. leave: the deadline thread signalled if the next deadline moved,
 *      then the mutex released;
 *   5. the send of what step 3 took (e_out_send()), no lock held.
 *
 * A read and a knob queue nothing and raise no edge: they run 1, 2
 * and 4. The deadline thread holds the mutex its own way (timer.c): it
 * re-derives its wait on every pass, so its advance signals nobody.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <pthread.h>

#include "node.h"


#if defined(DW1000_EMULATION_TEST_HOOKS)
/* The model whose mutex this thread holds (node.h, e_lock()). */
_Thread_local struct dw1000_emulation *e_held = NULL;
#endif

/*-- The hold ----------------------------------------------------------*/

/* The earliest deadline as enter found it, for leave to compare. */
struct e_hold {
    bool	armed;
    emu_time_t	at;
};

/* Step 1. Never from a thread that holds this node's mutex. */
static void e_enter(struct dw1000_emulation *e, struct e_hold *h) {
    E_ASSERT_UNLOCKED(e);
    e_lock(e);
    h->at    = 0;
    h->armed = emu_core_next_deadline(&e->core, &h->at);
}

/* Step 4. The deadline thread sleeps until the earliest deadline it last
 * read: it is woken when the hold armed, disarmed or moved that
 * deadline, and not on traffic that leaves it as it was. A test build
 * with DW1000_EMULATION_TEST_WAKE_ALWAYS wakes it on every leave, which
 * keeps the mutex contended between the deadline thread and the inputs.
 */
static void e_leave(struct dw1000_emulation *e, const struct e_hold *h) {
    E_ASSERT_LOCKED(e);
#if defined(DW1000_EMULATION_TEST_WAKE_ALWAYS)
    (void)h;
    pthread_cond_signal(&e->timer_cond);
#else
    emu_time_t at    = 0;
    bool       armed = emu_core_next_deadline(&e->core, &at);
    if ((armed != h->armed) || (armed && (at != h->at)))
	pthread_cond_signal(&e->timer_cond);
#endif
    e_unlock(e);
}

/*-- Outputs -----------------------------------------------------------*/

/* Taken in the hold that queued them, so that the queue is empty again
 * whenever the mutex is free: a thread whose own transition queued
 * nothing finds nothing, and never sends another thread's frame. That
 * matters for the rsvc reader: rsvc_i() on its thread waits for a reply
 * only it can read.
 */
void e_out_take_locked(struct dw1000_emulation *e, struct emu_sends *own) {
    E_ASSERT_LOCKED(e);
    own->tx_ready = emu_core_take_tx(&e->core, &own->tx);
    own->rx_on    = emu_core_take_rx_on(&e->core);
#if defined(DW1000_EMULATION_TEST_HOOKS)
    own->gap     = NULL;
    own->gap_arg = NULL;
    if (own->tx_ready && (e->send_gap != NULL)) {
	own->gap         = e->send_gap;
	own->gap_arg     = e->send_gap_arg;
	e->send_gap      = NULL;
	e->send_gap_arg  = NULL;
    }
#endif
}

/* A medium call that fails is a return value here, on every thread: the
 * model goes idle (emu_core_medium_lost()) and the node lives on, a node
 * outliving its medium being how a simulation ends.
 */
static void e_out_sent(struct dw1000_emulation *e, int rc) {
    struct e_hold h;

    if (rc >= 0)
	return;
    e_enter(e, &h);
    emu_core_medium_lost(&e->core, e_clock_full());
    e_leave(e, &h);
}

void e_out_send(struct dw1000_emulation *e, struct emu_sends *own) {
    E_ASSERT_UNLOCKED(e);
#if defined(DW1000_EMULATION_TEST_HOOKS)
    if (own->gap != NULL)
	own->gap(own->gap_arg);
#endif
    if (own->tx_ready)
	e_out_sent(e, e->medium->tx(e->medium_ctx, e, &own->tx));
    for (unsigned i = 0 ; i < own->rx_on ; i++)
	e_out_sent(e, e->medium->rx_on(e->medium_ctx, e));

    /* The edges are one count, whichever thread raised them. Their take
     * changes no deadline, so it needs no leave.
     */
    e_lock(e);
    unsigned edges = emu_core_irq_edges(&e->core);
    for (unsigned i = 0 ; i < edges ; i++)
	(void)emu_core_take_irq_edge(&e->core);
    e_unlock(e);
    e_irq_fire(e, edges);
}


/*-- Inputs ------------------------------------------------------------*/

void emu_node_spi_write(struct dw1000_emulation *e, uint8_t reg,
			size_t offset, uint8_t *data, size_t datalen) {
    struct e_hold    h;
    struct emu_sends own;

    e_enter(e, &h);
    emu_core_spi_write(&e->core, e_clock_full(), reg, offset, data, datalen);
    e_out_take_locked(e, &own);
    e_leave(e, &h);

    e_out_send(e, &own);
}

void emu_node_spi_read(struct dw1000_emulation *e, uint8_t reg,
		       size_t offset, uint8_t *data, size_t datalen) {
    struct e_hold h;

    e_enter(e, &h);
    emu_core_spi_read(&e->core, e_clock_full(), reg, offset, data, datalen);
    e_leave(e, &h);
}

/* A host can drive the reset line at any moment, the rsvc reader or the
 * deadline thread part way through a transition included: the reset is
 * a transition like any other, in its own hold.
 */
void emu_node_reset(struct dw1000_emulation *e) {
    struct e_hold    h;
    struct emu_sends own;

    e_enter(e, &h);
    emu_core_reset(&e->core, e_clock_full());
    // The reset queues no frame and no enable; only edges may be owed.
    e_out_take_locked(e, &own);
    e_leave(e, &h);

    e_out_send(e, &own);
}

void emu_node_reset_line(struct dw1000_emulation *e, bool held) {
    struct e_hold h;

    e_enter(e, &h);
    emu_core_reset_line(&e->core, e_clock_full(), held);
    e_leave(e, &h);
}

/* The two inputs below run on the rsvc reader with this medium. Neither
 * queues a frame or a receiver enable in any state (an automatic
 * re-enable tells the medium nothing, e_rx_auto_reenable()), so what
 * they take is empty and the reader never calls rsvc_i(), whose reply
 * only the reader can read. They take it all the same: what a thread
 * sends is what its own hold queued, on every medium.
 */
void emu_node_rx(struct dw1000_emulation *e, const struct emu_rx *rx) {
    struct e_hold    h;
    struct emu_sends own;

    if (!emu_core_rx_len_ok(rx->len)) {
	EMU_WARNING("RX frame of %zu bytes, outside 2 to %d, dropped",
		    rx->len, DW1000_LEN_RX_BUFFER);
	return;
    }

    e_enter(e, &h);
    emu_core_rx(&e->core, e_clock_full(), rx);
    e_out_take_locked(e, &own);
    e_leave(e, &h);

    e_out_send(e, &own);
}

void emu_node_tx_done(struct dw1000_emulation *e,
		      uint64_t stamp, uint32_t seq) {
    struct e_hold    h;
    struct emu_sends own;

    e_enter(e, &h);
    emu_core_tx_done(&e->core, e_clock_full(), stamp, seq);
    e_out_take_locked(e, &own);
    e_leave(e, &h);

    e_out_send(e, &own);
}


/*-- Knobs -------------------------------------------------------------*/

void dw1000_emulation_reset(struct dw1000_emulation *e) {
    emu_node_reset(e);
}

void dw1000_emulation_drop_next_start(struct dw1000_emulation *e) {
    struct e_hold h;

    e_enter(e, &h);
    emu_core_drop_next_start(&e->core);
    e_leave(e, &h);
}

unsigned dw1000_emulation_rf_writes_in_send(struct dw1000_emulation *e) {
    struct e_hold h;

    e_enter(e, &h);
    unsigned count = emu_core_rf_writes_in_send(&e->core);
    e_leave(e, &h);
    return count;
}

void dw1000_emulation_rx_default(struct dw1000_emulation *e,
				 const struct dw1000_emulation_rx_plan *plan) {
    struct e_hold h;

    e_enter(e, &h);
    emu_core_rx_plan_default(&e->core, plan);
    e_leave(e, &h);
}

void dw1000_emulation_rx_next(struct dw1000_emulation *e,
			      const struct dw1000_emulation_rx_plan *plan) {
    struct e_hold h;

    e_enter(e, &h);
    emu_core_rx_plan_next(&e->core, plan);
    e_leave(e, &h);
}

#if defined(DW1000_EMULATION_TEST_HOOKS)
void dw1000_emulation_reset_ignore_hold(struct dw1000_emulation *e,
					bool ignore) {
    struct e_hold h;

    e_enter(e, &h);
    emu_core_reset_hold_ignore(&e->core, ignore);
    e_leave(e, &h);
}

void dw1000_emulation_send_gap(struct dw1000_emulation *e,
			       void (*fn)(void *arg), void *arg) {
    e_lock(e);
    e->send_gap     = fn;
    e->send_gap_arg = arg;
    e_unlock(e);
}
#endif
