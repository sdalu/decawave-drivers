/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Private to probe/src: the preemption stress the tx role runs beside
 * its sends (stress.c). One at a time: its state is the file's.
 */

#ifndef __DW1000_PROBE_STRESS_H__
#define __DW1000_PROBE_STRESS_H__

#include <stdint.h>

#include <dw1000/probe/solo.h>

/* Start a thread busy @p busy_us of every @p period_us, pinned; a
 * refusal says why it could not, and sets @p step_us to the clock's
 * step when the period is below two of them. */
enum dw1000_probe_tx_refusal
_dw1000_probe_stress_start(uint32_t busy_us, uint32_t period_us,
                           uint32_t *step_us);

/* Stop and join it; the periods it missed. */
uint32_t _dw1000_probe_stress_stop(void);

#endif
