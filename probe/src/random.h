/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Private to probe/src: the generator the tx role's jitter and the
 * preemption stress draw from, each with a state of its own.
 */

#ifndef __DW1000_PROBE_RANDOM_H__
#define __DW1000_PROBE_RANDOM_H__

#include <stdint.h>

/* xorshift32: the jitter needs spread, not quality. Never 0. */
static inline uint32_t
_dw1000_probe_random(uint32_t *state)
{
    uint32_t x = *state;

    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return *state = x;
}

#endif
