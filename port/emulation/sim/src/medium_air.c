/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The air medium: what the node sends goes to the test's ops, decoded
 * from the TX packet; what it hears, the test delivers through the same
 * inputs the rsvc medium uses (emu_node_rx(), emu_node_tx_done()).
 */

#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <pthread.h>

#include "dw1000/emulation_sim.h"

#include "model.h"
#include "medium.h"
#include "air.h"


struct emu_air {
    const struct dw1000_emulation_air *ops;
    void                              *ctx;
};

/* The node and its air in one allocation: dw1000_emulation_destroy()
 * frees the node with free(e), after the threads that call the air have
 * stopped, and the air goes with it.
 */
struct e_air_node {
    struct dw1000_emulation e;		/* first: free(e) frees both */
    struct emu_air          air;
};


static int e_medium_air_tx(void *ctx, struct dw1000_emulation *e,
			   struct emu_tx *tx) {
    const struct emu_air *air = ctx;
    const struct dw1000_emulation_tx out = {
	.seq           = tx->pkt.tx.seq,
	.antenna_delay = tx->pkt.tx.antenna_delay,
	.ranging       = tx->pkt.tx.flags & DW1000_RSVC_FLG_RANGING,
	.len           = tx->len - DW1000_DRIVER_PKTLEN_TX(0),
	.frame         = tx->pkt.tx.frame,
    };

    air->ops->tx(air->ctx, e, &out);
    return 0;
}

static int e_medium_air_rx_on(void *ctx, struct dw1000_emulation *e) {
    const struct emu_air *air = ctx;

    air->ops->rx_on(air->ctx, e);
    return 0;
}

/* Inbound calls come from the test, which stops making them before it
 * destroys the node; there is nothing to unhook.
 */
static void e_medium_air_detach(void *ctx, struct dw1000_emulation *e) {
    (void)ctx; (void)e;
}

const struct emu_medium emu_medium_air = {
    .tx     = e_medium_air_tx,
    .rx_on  = e_medium_air_rx_on,
    .detach = e_medium_air_detach,
};


void dw1000_emulation_air_rx(struct dw1000_emulation *e, uint64_t stamp,
			     bool ranging, const uint8_t *frame, size_t len) {
    const struct emu_rx rx = {
	.stamp   = stamp,
	.ranging = ranging,
	.len     = len,
	.frame   = frame,
    };
    emu_node_rx(e, &rx);
}

void dw1000_emulation_air_tx_done(struct dw1000_emulation *e,
				  uint64_t stamp, uint32_t seq) {
    emu_node_tx_done(e, stamp, seq);
}


/* dw1000_emulation_create() with the air for its medium: nothing to
 * register, the test being the only caller of the inputs.
 */
struct dw1000_emulation *
dw1000_emulation_create_air(const struct dw1000_emulation_air *air, void *ctx,
			    void (*line_cb)(int line, void *args),
			    void *line_args) {
    if ((air == NULL) || (air->tx == NULL) || (air->rx_on == NULL))
	EMU_FATAL("the air needs both its tx and rx_on ops");

    struct e_air_node *n = calloc(1, sizeof(struct e_air_node));
    if (n == NULL)
	EMU_FATAL("out of memory allocating the emulation");
    struct dw1000_emulation *e = &n->e;

    atomic_fetch_add(&e_models, 1);
    pthread_mutex_init(&e->mutex, NULL);
    pthread_cond_init(&e->timer_cond, NULL);
    pthread_mutex_init(&e->irq_mutex, NULL);
    pthread_cond_init(&e->irq_cond, NULL);
    pthread_cond_init(&e->irq_drained, NULL);
#if defined(DW1000_EMULATION_TEST_HOOKS)
    pthread_cond_init(&e->timer_held_cond, NULL);
#endif

    n->air.ops    = air;
    n->air.ctx    = ctx;
    e->medium     = &emu_medium_air;
    e->medium_ctx = &n->air;
    e->line_cb    = line_cb;
    e->line_args  = line_args;

    E_SET_STATE(e, OFF);

    e_reg_attach(e);

    dw1000_emulation_reset(e);

    /* Last, so that nothing the threads can reach is still being built. */
    if (pthread_create(&e->irq_thread, NULL, e_irq_thread, e) != 0)
	EMU_FATAL("failed to start the IRQ thread");
    if (pthread_create(&e->timer, NULL, e_timer_thread, e) != 0)
	EMU_FATAL("failed to start the deadline thread");
    e->timer_running = true;

    return e;
}
