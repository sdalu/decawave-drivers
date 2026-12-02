/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The medium a node sends on and hears from, as the model sees it: what
 * goes out (a frame, a receiver enable), what comes in (a frame, a
 * transmit completion), and the media that carry them. The rsvc medium
 * is here; the air medium, for tests, is in port/emulation/sim.
 */

#ifndef DW1000_EMULATION_MEDIUM_H
#define DW1000_EMULATION_MEDIUM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dw1000/emulation.h"
#include "rsvc.h"
#include "core.h"

struct dw1000_emulation;

/* A medium. tx and rx_on are called with no lock held, and return 0, or
 * -1 when the medium is unreachable. After detach returns, the medium
 * makes no emu_node_* call on e.
 */
struct emu_medium {
    int  (*tx)(void *ctx, struct dw1000_emulation *e, struct emu_tx *tx);
    int  (*rx_on)(void *ctx, struct dw1000_emulation *e);
    void (*detach)(void *ctx, struct dw1000_emulation *e);
};

/* ctx is made by emu_medium_rsvc_ctx() and freed by its detach;
 * inbound datagrams arrive on the rsvc reader, through
 * rsvc_uwb_handler().
 */
extern const struct emu_medium emu_medium_rsvc;

/* The rsvc medium's context for one node on @p rsvc: the connection
 * and the latch that says whether the server is still answering.
 */
void *emu_medium_rsvc_ctx(rsvc_t *rsvc);

void rsvc_uwb_handler(rsvc_t *rsvc, uint16_t type,
                      void *data, size_t length, void *args);

/* The inputs a medium delivers. Each takes the node's lock and must be
 * called without it. A frame whose length is outside 2 to
 * DW1000_LEN_RX_BUFFER is dropped with a warning.
 */
void emu_node_rx(struct dw1000_emulation *e, const struct emu_rx *rx);
void emu_node_tx_done(struct dw1000_emulation *e,
                      uint64_t stamp, uint32_t seq);

#endif
