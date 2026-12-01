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

struct dw1000_emulation;

/* A frame going out: the TX packet as the transmitter builds it, and its
 * length on the wire (DW1000_DRIVER_PKTLEN_TX of the frame's length).
 */
struct emu_tx {
    struct dw1000_driver_iopkt pkt;
    size_t                     len;
};

/* A frame coming in. `stamp` is in host order; `frame` holds `len`
 * bytes, the FCS included.
 */
struct emu_rx {
    uint64_t       stamp;
    bool           ranging;
    size_t         len;
    const uint8_t *frame;
};

/* A medium. tx and rx_on are called with no lock held, and return 0, or
 * -1 when the medium is unreachable. After detach returns, the medium
 * makes no emu_node_* call on e.
 */
struct emu_medium {
    int  (*tx)(void *ctx, struct dw1000_emulation *e, struct emu_tx *tx);
    int  (*rx_on)(void *ctx, struct dw1000_emulation *e);
    void (*detach)(void *ctx, struct dw1000_emulation *e);
};

/* ctx is the rsvc_t *; inbound datagrams arrive on the rsvc reader,
 * through rsvc_uwb_handler().
 */
extern const struct emu_medium emu_medium_rsvc;

void rsvc_uwb_handler(rsvc_t *rsvc, uint16_t type,
                      void *data, size_t length, void *args);

/* The inputs a medium delivers. Each takes the model's mutex and must be
 * called without it. A frame whose length is outside 2 to
 * DW1000_LEN_RX_BUFFER is dropped with a warning.
 */
void emu_node_rx(struct dw1000_emulation *e, const struct emu_rx *rx);
void emu_node_tx_done(struct dw1000_emulation *e,
                      uint64_t stamp, uint32_t seq);

#endif
