/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The null OSAL: the whole port contract, wired to nothing.
 *
 * Not a host. It exists so the core can be compiled where there is no
 * DW1000 and no RTOS, which is what `make check` does, over every
 * combination of the compile-time options, so a combination that stopped
 * compiling is found here rather than by whoever selects it. Every other
 * port needs its vendor headers to say that much, so none of them can.
 *
 * It is also the shortest thing to copy when writing a new port: the
 * symbols below are the entire contract, and the SPI transfers observe
 * the two rules the real ports learned the hard way: a failed read
 * zeroes the caller's buffer, and the first failure is latched in
 * spi->error and left for the caller to clear.
 *
 * Linked into a program it builds a driver that finds no device:
 * every transfer fails with -ENODEV, so dw1000_initialise() returns -1
 * on the device ID and nothing proceeds on a radio that is not there.
 */

#ifndef DW1000_OSAL_H
#define DW1000_OSAL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <assert.h>
#include <errno.h>
#include <sys/uio.h>


/*----------------------------------------------------------------------*/
/* Config                                                               */
/*----------------------------------------------------------------------*/

#if  defined(DW1000_SFD_TIMEOUT_DEFAULT) &&	\
    !defined(DW1000_WITH_SFD_TIMEOUT_DEFAULT)
#if DW1000_SFD_TIMEOUT_DEFAULT > 0
#define DW1000_WITH_SFD_TIMEOUT_DEFAULT 1
#else
#define DW1000_WITH_SFD_TIMEOUT_DEFAULT 0
#endif
#endif


/*----------------------------------------------------------------------*/
/* Debug / Assert                                                       */
/*----------------------------------------------------------------------*/

/* The reason rides in the expression, so a failure prints it beside the
 * condition; the "" makes a reason that is not a string literal a
 * compile error. A host port: the text costs no memory that matters.
 */
#define DW1000_ASSERT(x, reason) assert((x) && "" reason)


/*----------------------------------------------------------------------*/
/* Time                                                                 */
/*----------------------------------------------------------------------*/

/* Nothing to wait for. Returning at once is honest here in a way it
 * would not be in a port that drives a chip.
 */
static inline void
_dw1000_delay_usec(uint16_t us) {
    (void)us;
}

static inline void
_dw1000_delay_msec(uint16_t ms) {
    (void)ms;
}

/* No host clock: there is no host to keep time on
 * (<dw1000/dw1000_time.h>).
 */
#define DW1000_HOST_CLOCK 0

/* The cycle clock of DW1000_WITH_PROFILING_SPI, standing still: nothing
 * here takes time to measure. Defined so the option compiles here, as
 * every other option does.
 */
#define DW1000_CYCLE_CLOCK 1
#define DW1000_CYCLE_CLOCK_ELAPSED 1

static inline uint32_t
_dw1000_cycles_get(void) {
    return 0;
}

static inline uint32_t
_dw1000_cycles_hz(void) {
    return 1;
}


/*----------------------------------------------------------------------*/
/* IO line                                                              */
/*----------------------------------------------------------------------*/

typedef int dw1000_ioline_t;

#define DW1000_IOLINE_NONE -1

static inline void
_dw1000_ioline_set(dw1000_ioline_t line) {
    (void)line;
}

static inline void
_dw1000_ioline_clear(dw1000_ioline_t line) {
    (void)line;
}

static inline void
_dw1000_ioline_pull_low(dw1000_ioline_t line) {
    (void)line;
}

static inline void
_dw1000_ioline_release(dw1000_ioline_t line) {
    (void)line;
}

/* No line to read: -1, as for DW1000_IOLINE_NONE. */
static inline int
_dw1000_ioline_get(dw1000_ioline_t line) {
    (void)line;
    return -1;
}


/*----------------------------------------------------------------------*/
/* SPI                                                                  */
/*----------------------------------------------------------------------*/

/* A real port carries its bus handle here; there is none to carry, so
 * only the error field the contract requires is left.
 */
typedef struct dw1000_spi_driver {
    int  error;
} dw1000_spi_driver_t;

void _dw1000_spi_send(dw1000_spi_driver_t *spi,
	      uint8_t *hdr, size_t hdrlen, uint8_t *data, size_t datalen);
void _dw1000_spi_recv(dw1000_spi_driver_t *spi,
	      uint8_t *hdr, size_t hdrlen, uint8_t *data, size_t datalen);

void _dw1000_spi_low_speed(dw1000_spi_driver_t *spi);

void _dw1000_spi_high_speed(dw1000_spi_driver_t *spi);

#endif
