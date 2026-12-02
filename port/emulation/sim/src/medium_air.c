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

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>

#include "dw1000/emulation_sim.h"

#include "node.h"
#include "air.h"


/* The medium's context, one per node, owned by the node: freed when the
 * node detaches it.
 */
struct emu_air {
    const struct dw1000_emulation_air *ops;
    void                              *ctx;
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
 * destroys the node; there is nothing to unhook. The outbound ones come,
 * on a live node, from its own threads, which destroy detaches before it
 * stops them: they are stopped here, before the air they call is freed
 * (a no-op on a sim node, which has no thread).
 */
static void e_medium_air_detach(void *ctx, struct dw1000_emulation *e) {
    dw1000_emulation_stop(e);
    free(ctx);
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


struct emu_air *e_air_new(const struct dw1000_emulation_air *air,
			  void *ctx) {
    if ((air == NULL) || (air->tx == NULL) || (air->rx_on == NULL))
	EMU_FATAL("the air needs both its tx and rx_on ops");

    struct emu_air *a = calloc(1, sizeof(struct emu_air));
    if (a == NULL)
	EMU_FATAL("out of memory allocating the emulation");
    a->ops = air;
    a->ctx = ctx;
    return a;
}

/* dw1000_emulation_create() with the air for its medium: nothing to
 * register, the test being the only caller of the inputs. Kept for the
 * two timing steps that need chip time inside one driver call
 * (emulation_sim.h).
 */
struct dw1000_emulation *
dw1000_emulation_create_air(const struct dw1000_emulation_air *air, void *ctx,
			    void (*line_cb)(int line, void *args),
			    void *line_args) {
    return e_live_create(&emu_medium_air, e_air_new(air, ctx),
			 line_cb, line_args);
}
