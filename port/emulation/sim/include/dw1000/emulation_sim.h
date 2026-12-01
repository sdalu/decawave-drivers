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

#endif
