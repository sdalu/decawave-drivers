/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Private to probe/src: the capture's counters, owned by exchange.c (whose
 * dw1000_probe_*_capture() hooks are the only writers) and read by
 * solo.c's roles as well, and the event pass every role runs. Not under
 * include/ because no application has any business reading them: what a
 * run counted is in its result.
 *
 * Every count is monotonic, never reset: a role takes a snapshot when it
 * starts and a difference when it ends. Read on the role's thread, the
 * only one that runs the pass, and so the only one the writers run on.
 */

#ifndef __DW1000_PROBE_CAPTURE_H__
#define __DW1000_PROBE_CAPTURE_H__

#include <stdbool.h>
#include <stdint.h>

#include <dw1000/dw1000.h>

uint32_t _dw1000_probe_rx_count(void);         /* frames delivered      */
uint32_t _dw1000_probe_tx_count(void);         /* transmits completed   */
uint32_t _dw1000_probe_rx_error_count(void);   /* frames rejected       */

/* Read back the interrupt mask the chip holds, for the pass: once, when
 * a role starts, before its first pass. */
void _dw1000_probe_events_start(dw1000_t *dw);

/* One pass: dw1000_process_events() with the interrupts masked around
 * it, the application's callbacks running inside, on the caller's
 * thread. */
void _dw1000_probe_events_pass(dw1000_t *dw);

/* Wait on the interrupt latch until @p deadline, running no pass.
 * True when woken. */
bool _dw1000_probe_latch_wait(dw1000_time_t deadline);

/* Wait on the interrupt latch until @p deadline, then run the pass,
 * woken or not. True when woken. */
bool _dw1000_probe_events_wait(dw1000_t *dw, dw1000_time_t deadline);

/* The pass, if a wake-up is latched; never waits. */
void _dw1000_probe_events_poll(dw1000_t *dw);

/* Until @p until, taking every event as it comes. */
void _dw1000_probe_events_sleep(dw1000_t *dw, dw1000_time_t until);

#endif
