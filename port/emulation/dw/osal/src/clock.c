/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The register model's clock: device time from the host clock, and
 * the conversion the rest of the model takes its deadlines through.
 */

#include <stdint.h>
#include <time.h>

#include "node.h"


/*-- The clock ---------------------------------------------------------*/

/* Device time from the host clock.
 *
 * DW1000_TIME_CLOCK_HZ is 63 897 600 000, so the seconds term overflows
 * 64 bits long before the epoch reaches 2026. That is deliberate and
 * harmless: unsigned multiplication wraps modulo 2^64, 2^40 divides
 * 2^64, so masking the wrapped product to 40 bits gives exactly the same
 * answer as reducing the true product. The Ruby server computes
 * `(Time.now.to_r * DW1000_HZ).to_i & MASK` in arbitrary precision and
 * lands on the same number.
 *
 * The sub-second term is folded differently only to keep it in range:
 * DW1000_TIME_CLOCK_HZ / 10^9 is 638976/10^4 exactly, and nanoseconds
 * times 638976 cannot overflow. Truncating there matches the server's
 * floor, since the seconds term is a whole number of ticks.
 */
uint64_t e_real_now(void) {
    struct timespec ts;

    if (clock_gettime(CLOCK_REALTIME, &ts) != 0)
	EMU_FATAL("clock_gettime(CLOCK_REALTIME) failed");

    return ((uint64_t)ts.tv_sec * DW1000_TIME_CLOCK_HZ)
	 + ((uint64_t)ts.tv_nsec * 638976ull) / 10000ull;
}

uint64_t dw1000_emulation_clock(void) {
    return e_real_now() & E_CLOCK_MASK;
}

/* The next moment at which the 40-bit counter will read @p at, as a
 * 64-bit tick count.
 *
 * A programmed time is 40 bits, so on its own it says nothing about
 * which of the counter's 17.2-second laps is meant, and the chip
 * answers that the same way every time: the next one. UM 3.3 makes the
 * consequence explicit, that a host which programs a time just gone by
 * "has to complete almost a whole clock count period before the start
 * time is reached", and that this is what HPDWARN exists to warn about.
 *
 * Deadlines are therefore carried at 64 bits, where that lap is not in
 * doubt. The wider counter has itself wrapped since the epoch, which
 * costs nothing: differences are exact modulo 2^64, so any interval
 * shorter than about three years subtracts correctly.
 */
uint64_t e_clock_forward(uint64_t now_full, uint64_t at) {
    return now_full + (((at & E_CLOCK_MASK) - (now_full & E_CLOCK_MASK))
		       & E_CLOCK_MASK);
}
