/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_SNIFFER_DRAIN_H
#define DW1000_SNIFFER_DRAIN_H

#include <poll.h>
#include <stdbool.h>

#include "uwb.h"

/* How many events one wake-up may drain before going back to poll(2).
 *
 * dw1000_process_events() takes one snapshot of the status register and
 * handles at most one frame from it, and it returns whether it did: with
 * two frames in the two buffers, one call leaves one of them sitting
 * there. So it is called until it says there was nothing, which is what
 * its return value is for.
 *
 * Bounded rather than a bare `while`, because the condition being waited
 * on is a bit in a register on the other end of an SPI bus: a status bit
 * that nothing here knows how to clear would turn an unbounded loop into
 * a program that never returns to poll(2) again. Sixteen is the ring's
 * depth, so a wake-up can never drain more than the ring can hold
 * anyway, and the next wake-up, a poll(2) timeout included, picks up the
 * remainder.
 */
#define DRAIN_MAX		16

/**
 * One wake-up's worth of the chip's events, for loop() in main.c.
 *
 * Kept out of main.c, which needs bitters, so that tests/sniffer can run
 * it against a stub uwb_wait_events() and uwb_process_events().
 *
 * Drains on every wake-up, a poll(2) timeout included: the interrupt line
 * is level, and while events are left pending it stays high and raises
 * no new edge, so a missed edge, or more than DRAIN_MAX events behind
 * one, would otherwise leave the sniffer capturing nothing more.
 *
 * @param[in] edge	poll(2) saw the interrupt's edge, which
 *			uwb_wait_events() then consumes; false on a
 *			timeout, where there is no edge to consume and
 *			waiting for one would block
 * @return		the number of events handled, 0 to DRAIN_MAX
 */
static inline int
drain_events(bool edge)
{
    if (edge)
	uwb_wait_events();

    int n = 0;
    while ((n < DRAIN_MAX) && uwb_process_events())
	n++;
    return n;
}

#endif
