/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The emulation for tests: a node whose medium is the test itself (the
 * air). What the node sends reaches the test's ops; what it hears, the
 * test hands it with dw1000_emulation_air_rx() and
 * dw1000_emulation_air_tx_done().
 *
 * Such a node runs live (dw1000_emulation_create_air(): threads, the
 * host clock) or in a sim (dw1000_emulation_sim_node(): no thread, a
 * virtual clock that only dw1000_emulation_sim_run_until() moves).
 *
 * Test-only: not part of the port, and not compiled by a consumer of it.
 */

#ifndef DW1000_EMULATION_SIM_H
#define DW1000_EMULATION_SIM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dw1000/emulation.h"


/* A frame the node sends: the number its TX_DONE must echo, the TX_ANTD
 * it was built with, TX_FCTRL.TR, and the frame, FCS included.
 */
struct dw1000_emulation_tx {
    uint32_t       seq;
    uint16_t       antenna_delay;
    bool           ranging;
    size_t         len;
    const uint8_t *frame;
};

/* The test's side of the air. Both are required. Each is called with no
 * lock held, and may call dw1000_emulation_air_rx() and
 * dw1000_emulation_air_tx_done(). The frame is valid for the call only.
 */
struct dw1000_emulation_air {
    void (*tx)(void *ctx, struct dw1000_emulation *e,
               const struct dw1000_emulation_tx *tx);
    void (*rx_on)(void *ctx, struct dw1000_emulation *e);
};

/**
 * Create a register model on the air, with the threads of
 * dw1000_emulation_create(). Destroyed with dw1000_emulation_destroy().
 *
 * For the two timing steps that need chip time to pass inside one
 * driver call (tx_lead_measure, and tx_late_no_retry in the profiling
 * builds): on a sim node every read in one call sees the same now.
 *
 * @param air		the test's ops, kept: it must outlive the model
 * @param ctx		opaque argument for @p air's ops
 * @param line_cb	as for dw1000_emulation_create()
 * @param line_args	opaque argument for @p line_cb
 */
struct dw1000_emulation *
dw1000_emulation_create_air(const struct dw1000_emulation_air *air, void *ctx,
                            void (*line_cb)(int line, void *args),
                            void *line_args);

/**
 * A frame arrives now. @p stamp is its RX_STAMP; @p frame holds @p len
 * bytes, the FCS included. A length outside 2 to the receive buffer's
 * size is dropped with a warning.
 */
void dw1000_emulation_air_rx(struct dw1000_emulation *e, uint64_t stamp,
                             bool ranging, const uint8_t *frame, size_t len);

/**
 * The send numbered @p seq completed, its TX_STAMP @p stamp. Applied
 * only while that send is the one in progress.
 */
void dw1000_emulation_air_tx_done(struct dw1000_emulation *e,
                                  uint64_t stamp, uint32_t seq);


/*
 * The sim: nodes on the air, run on one thread and one virtual clock.
 *
 * Every call below, and every call into a sim node, is made on the
 * thread that created the sim; any other thread is fatal. A driver call
 * takes no virtual time: its accesses all read the same now. Time moves
 * only in dw1000_emulation_sim_run_until(), which runs the queued events
 * in order of their instant, and within one instant the
 * dw1000_emulation_sim_at() calls first (in the order they were made),
 * then the nodes' deadlines (in the order the nodes were created), then
 * the line callbacks the two raised (in the order they were raised).
 * The line callbacks and the dw1000_emulation_sim_at() calls run inside
 * it, and may call the driver and the air inputs.
 */
struct dw1000_emulation_sim;

/** A sim with no node, its clock at @p start. Fatal if out of memory. */
struct dw1000_emulation_sim *dw1000_emulation_sim_create(uint64_t start);

/** Free @p sim, its nodes and its events not yet run. */
void dw1000_emulation_sim_destroy(struct dw1000_emulation_sim *sim);

/**
 * A node on the air in @p sim, freed by dw1000_emulation_sim_destroy()
 * (dw1000_emulation_destroy() on it is fatal), and so are the test hooks
 * of the live runtime (dw1000_emulation_irq_hold() and the others).
 *
 * @param air		the test's ops, kept: it must outlive the node
 * @param ctx		opaque argument for @p air's ops
 * @param line_cb	called once per rising edge of the IRQ line, inside
 *			dw1000_emulation_sim_run_until()
 * @param line_args	opaque argument for @p line_cb
 */
struct dw1000_emulation *
dw1000_emulation_sim_node(struct dw1000_emulation_sim *sim,
                          const struct dw1000_emulation_air *air, void *ctx,
                          void (*line_cb)(int line, void *args),
                          void *line_args);

/** The sim's clock, in device ticks, unmasked. */
uint64_t dw1000_emulation_sim_now(const struct dw1000_emulation_sim *sim);

/** Whether an event is queued, and if so the instant of the earliest. */
bool dw1000_emulation_sim_next(const struct dw1000_emulation_sim *sim,
                               uint64_t *at);

/** @p fn(@p arg) at @p at; fatal if @p at is before now. */
void dw1000_emulation_sim_at(struct dw1000_emulation_sim *sim, uint64_t at,
                             void (*fn)(void *arg), void *arg);

/**
 * Run every event due at or before @p t, those it queues at or before
 * @p t included, then leave the clock at @p t. Fatal if @p t is before
 * now, if called from inside a run, past 1 000 000 events in one call,
 * and if on return a node still owes a line callback or has a deadline
 * at or before @p t.
 */
void dw1000_emulation_sim_run_until(struct dw1000_emulation_sim *sim,
                                    uint64_t t);

#if defined(DW1000_EMULATION_TEST_HOOKS)
/**
 * Move the clock to @p t at once, running nothing: for a test that lets
 * chip time pass inside one driver call, in the gap of an SPI access
 * (dw1000_emulation_gap_hook(), dw1000_emulation_read_hook()), and then
 * runs the deadline now due itself (emu_node_advance()). A line callback
 * owed moves to @p t with the clock, still owed. Fatal inside a run,
 * inside a node's hold, before now, and with any other event (a call, a
 * deadline) due before @p t.
 */
void dw1000_emulation_sim_jump(struct dw1000_emulation_sim *sim, uint64_t t);
#endif

#endif
