/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The node's input sequence, which every emu_node_* call and every
 * public knob that reaches the core runs, through the node's runtime
 * (e->rt) and nothing else:
 *
 *   1. enter the hold;
 *   2. the core input, at the runtime's now;
 *   3. the take of what the input queued (e_out_take_locked());
 *   4. leave the hold;
 *   5. the send of what step 3 took (e_out_send()), outside the hold.
 *
 * A read and a knob queue nothing and raise no edge: they run 1, 2
 * and 4. The live deadline thread holds its pass its own way
 * (rt_live.c) and runs its middle here (emu_node_advance_locked()).
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "node.h"


/*-- Outputs -----------------------------------------------------------*/

/* Taken in the hold that queued them, so that the queue is empty again
 * whenever the hold is free: a thread whose own transition queued
 * nothing finds nothing, and never sends another thread's frame. That
 * matters for the rsvc reader: rsvc_i() on its thread waits for a reply
 * only it can read.
 */
void e_out_take_locked(struct dw1000_emulation *e, struct emu_sends *own) {
    E_ASSERT_LOCKED(e);
    own->tx_ready = emu_core_take_tx(&e->core, &own->tx);
    own->rx_on    = emu_core_take_rx_on(&e->core);
#if defined(DW1000_EMULATION_TEST_HOOKS)
    own->gap     = e->gap_hook;
    own->gap_arg = e->gap_hook_arg;
#endif
}

/* A medium call that fails is a return value here, on every thread: the
 * model goes idle (emu_core_medium_lost()) and the node lives on, a node
 * outliving its medium being how a simulation ends.
 */
static void e_out_sent(struct dw1000_emulation *e, int rc) {
    if (rc >= 0)
	return;
    e->rt->enter(e);
    emu_core_medium_lost(&e->core, e->rt->now(e));
    e->rt->leave(e);
}

void e_out_send(struct dw1000_emulation *e, struct emu_sends *own) {
    E_ASSERT_UNLOCKED(e);
#if defined(DW1000_EMULATION_TEST_HOOKS)
    if (own->gap != NULL)
	own->gap(own->gap_arg, own->tx_ready);
#endif
    if (own->tx_ready)
	e_out_sent(e, e->medium->tx(e->medium_ctx, e, &own->tx));
    for (unsigned i = 0 ; i < own->rx_on ; i++)
	e_out_sent(e, e->medium->rx_on(e->medium_ctx, e));

    /* The edges are one count, whichever thread raised them, handed
     * over after this thread's sends in a hold of their own: its leave
     * wakes the IRQ thread. With no line callback they are dropped.
     */
    e->rt->enter(e);
    unsigned edges = emu_core_irq_edges(&e->core);
    for (unsigned i = 0 ; i < edges ; i++)
	(void)emu_core_take_irq_edge(&e->core);
    if (e->line_cb != NULL)
	e->irq_pending += edges;
    e->rt->leave(e);
}


/*-- Deadlines ---------------------------------------------------------*/

void emu_node_advance_locked(struct dw1000_emulation *e, emu_time_t now,
			     struct emu_sends *own) {
    emu_core_advance(&e->core, now);
    e_out_take_locked(e, own);
}

void emu_node_advance(struct dw1000_emulation *e) {
    struct emu_sends own;

    e->rt->enter(e);
    emu_node_advance_locked(e, e->rt->now(e), &own);
    e->rt->leave(e);

    e_out_send(e, &own);
}


/*-- Inputs ------------------------------------------------------------*/

void emu_node_spi_write(struct dw1000_emulation *e, uint8_t reg,
			size_t offset, uint8_t *data, size_t datalen) {
    struct emu_sends own;

    e->rt->enter(e);
    emu_core_spi_write(&e->core, e->rt->now(e), reg, offset, data, datalen);
    e_out_take_locked(e, &own);
    e->rt->leave(e);

    e_out_send(e, &own);
}

void emu_node_spi_read(struct dw1000_emulation *e, uint8_t reg,
		       size_t offset, uint8_t *data, size_t datalen) {
#if defined(DW1000_EMULATION_TEST_HOOKS)
    void (*hook)(void *arg, uint8_t reg);
    void  *hook_arg;
#endif

    e->rt->enter(e);
    emu_core_spi_read(&e->core, e->rt->now(e), reg, offset, data, datalen);
#if defined(DW1000_EMULATION_TEST_HOOKS)
    hook     = e->read_hook;
    hook_arg = e->read_hook_arg;
#endif
    e->rt->leave(e);

#if defined(DW1000_EMULATION_TEST_HOOKS)
    if (hook != NULL)
	hook(hook_arg, reg);
#endif
}

/* A host can drive the reset line at any moment, the rsvc reader or the
 * deadline thread part way through a transition included: the reset is
 * a transition like any other, in its own hold.
 */
void emu_node_reset(struct dw1000_emulation *e) {
    struct emu_sends own;

    e->rt->enter(e);
    emu_core_reset(&e->core, e->rt->now(e));
    // The reset queues no frame and no enable; only edges may be owed.
    e_out_take_locked(e, &own);
    e->rt->leave(e);

    e_out_send(e, &own);
}

void emu_node_reset_line(struct dw1000_emulation *e, bool held) {
    e->rt->enter(e);
    emu_core_reset_line(&e->core, e->rt->now(e), held);
    e->rt->leave(e);
}

bool emu_node_irq_level(struct dw1000_emulation *e) {
    e->rt->enter(e);
    const bool level = emu_core_irq_level(&e->core);
    e->rt->leave(e);
    return level;
}

/* The two inputs below run on the rsvc reader with this medium. Neither
 * queues a frame or a receiver enable in any state (an automatic
 * re-enable tells the medium nothing, e_rx_auto_reenable()), so what
 * they take is empty and the reader never calls rsvc_i(), whose reply
 * only the reader can read. They take it all the same: what a thread
 * sends is what its own hold queued, on every medium.
 */
void emu_node_rx(struct dw1000_emulation *e, const struct emu_rx *rx) {
    struct emu_sends own;

    if (!emu_core_rx_len_ok(rx->len)) {
	EMU_WARNING("RX frame of %zu bytes, outside 2 to %d, dropped",
		    rx->len, DW1000_LEN_RX_BUFFER);
	return;
    }

    e->rt->enter(e);
    emu_core_rx(&e->core, e->rt->now(e), rx);
    e_out_take_locked(e, &own);
    e->rt->leave(e);

    e_out_send(e, &own);
}

void emu_node_tx_done(struct dw1000_emulation *e,
		      uint64_t stamp, uint32_t seq) {
    struct emu_sends own;

    e->rt->enter(e);
    emu_core_tx_done(&e->core, e->rt->now(e), stamp, seq);
    e_out_take_locked(e, &own);
    e->rt->leave(e);

    e_out_send(e, &own);
}


/*-- Knobs -------------------------------------------------------------*/

void dw1000_emulation_reset(struct dw1000_emulation *e) {
    emu_node_reset(e);
}

void dw1000_emulation_stop(struct dw1000_emulation *e) {
    if (e == NULL)
	return;
    e->rt->stop(e);
}

void dw1000_emulation_destroy(struct dw1000_emulation *e) {
    if (e == NULL)
	return;
    e->rt->destroy(e);
}

void dw1000_emulation_drop_next_start(struct dw1000_emulation *e) {
    e->rt->enter(e);
    emu_core_drop_next_start(&e->core);
    e->rt->leave(e);
}

void dw1000_emulation_drop_next_rx_enable(struct dw1000_emulation *e) {
    e->rt->enter(e);
    emu_core_drop_next_rx_enable(&e->core);
    e->rt->leave(e);
}

unsigned dw1000_emulation_rf_writes_in_send(struct dw1000_emulation *e) {
    e->rt->enter(e);
    unsigned count = emu_core_rf_writes_in_send(&e->core);
    e->rt->leave(e);
    return count;
}

void dw1000_emulation_rx_default(struct dw1000_emulation *e,
				 const struct dw1000_emulation_rx_plan *plan) {
    e->rt->enter(e);
    emu_core_rx_plan_default(&e->core, plan);
    e->rt->leave(e);
}

void dw1000_emulation_rx_next(struct dw1000_emulation *e,
			      const struct dw1000_emulation_rx_plan *plan) {
    e->rt->enter(e);
    emu_core_rx_plan_next(&e->core, plan);
    e->rt->leave(e);
}

bool dw1000_emulation_rx_state(struct dw1000_emulation *e,
			       uint64_t *on_ago, uint64_t *off_ago) {
    e->rt->enter(e);
    bool up = emu_core_rx_state(&e->core, e->rt->now(e), on_ago, off_ago);
    e->rt->leave(e);
    return up;
}

#if defined(DW1000_EMULATION_TEST_HOOKS)
void dw1000_emulation_reset_ignore_hold(struct dw1000_emulation *e,
					bool ignore) {
    e->rt->enter(e);
    emu_core_reset_hold_ignore(&e->core, ignore);
    e->rt->leave(e);
}

void dw1000_emulation_irq_stuck(struct dw1000_emulation *e, int level) {
    e->rt->enter(e);
    emu_core_irq_stuck(&e->core, level);
    e->rt->leave(e);
}

unsigned dw1000_emulation_rx_resets_exposed(struct dw1000_emulation *e) {
    e->rt->enter(e);
    unsigned count = emu_core_rx_resets_exposed(&e->core);
    e->rt->leave(e);
    return count;
}

void dw1000_emulation_spi_fault(struct dw1000_emulation *e,
				const struct dw1000_emulation_spi_fault *f) {
    e->rt->enter(e);
    emu_core_spi_fault(&e->core, f);
    e->rt->leave(e);
}

void dw1000_emulation_gap_hook(struct dw1000_emulation *e,
			       void (*fn)(void *arg, bool frame), void *arg) {
    e->rt->enter(e);
    e->gap_hook     = fn;
    e->gap_hook_arg = arg;
    e->rt->leave(e);
}

void dw1000_emulation_read_hook(struct dw1000_emulation *e,
				void (*fn)(void *arg, uint8_t reg), void *arg) {
    e->rt->enter(e);
    e->read_hook     = fn;
    e->read_hook_arg = arg;
    e->rt->leave(e);
}
#endif
