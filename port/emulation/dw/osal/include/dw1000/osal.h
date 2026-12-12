/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The emulation OSAL: the port contract, wired to a register model.
 *
 * No chip and no bus. Every SPI transfer lands in the register model of
 * src/osal.c, and the air interface is a unix socket to a medium server
 * (see include/dw1000/emulation.h for the wire packet). The driver runs
 * whole, unmodified, against it.
 *
 * The delay functions block signals while they sleep: a node driving this
 * port runs its own timers on SIGALRM, and a usleep() cut short by one
 * would shorten a delay the driver asked for.
 */

#ifndef DW1000_OSAL_H
#define DW1000_OSAL_H

#include <stdint.h>
#include <stdbool.h>
#include <unistd.h>
#include <assert.h>
#include <pthread.h>
#include <errno.h>
#include <sys/uio.h>
#include <signal.h>
#include <time.h>

#include "dw1000/dw1000_reg.h"
#include "rsvc.h"


typedef struct dw1000 dw1000_t;


/* The register model behind the lines and the bus. Its constructor and
 * the wire packet it speaks live in dw1000/emulation.h, which is what a
 * medium server includes; a consumer of the port only needs the handle.
 */
struct dw1000_emulation;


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

static inline  void
_dw1000_delay_usec(uint16_t us) {
    sigset_t mask, oldmask;
    sigfillset(&mask);
    pthread_sigmask(SIG_SETMASK, &mask, &oldmask);
    usleep(us);
    pthread_sigmask(SIG_SETMASK, &oldmask, NULL);
}

static inline void
_dw1000_delay_msec(uint16_t ms) {
    sigset_t mask, oldmask;
    sigfillset(&mask);
    pthread_sigmask(SIG_SETMASK, &mask, &oldmask);
    usleep(ms * 1000);
    pthread_sigmask(SIG_SETMASK, &oldmask, NULL);
}

/* A host clock, dw1000_now() in src/osal.c (<dw1000/dw1000_time.h>).
 * A build may set DW1000_HOST_CLOCK to 0 to run the driver as on a port
 * without one, its chip-clock paths then exercised; dw1000_now() stays
 * defined either way, for the code outside the driver that reads it. */
#if !defined(DW1000_HOST_CLOCK)
#define DW1000_HOST_CLOCK 1
#endif

/* The cycle clock of DW1000_WITH_PROFILING_SPI: CLOCK_MONOTONIC in
 * nanoseconds, kept to its low 32 bits; a difference of two readings
 * holds for 4.29 s. */
#define DW1000_CYCLE_CLOCK 1
#define DW1000_CYCLE_CLOCK_ELAPSED 1

static inline uint32_t
_dw1000_cycles_get(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000000000u
		      + (uint64_t)ts.tv_nsec);
}

static inline uint32_t
_dw1000_cycles_hz(void) {
    return 1000000000u;
}


/*----------------------------------------------------------------------*/
/* IO line                                                              */
/*----------------------------------------------------------------------*/

typedef struct dw1000_ioline {
    struct dw1000_emulation *emulation;
    int line;
    struct {
	void (*cb)(void *data);
	void *data;
    } irq;
}  *dw1000_ioline_t;


#define DW1000_IOLINE_NONE	0
#define DW1000_IOLINE_IRQ	1
#define DW1000_IOLINE_RESET	2
#define DW1000_IOLINE_WAKEUP	3


void _dw1000_ioline_set(dw1000_ioline_t line);
void _dw1000_ioline_clear(dw1000_ioline_t line);
void _dw1000_ioline_pull_low(dw1000_ioline_t line);
void _dw1000_ioline_release(dw1000_ioline_t line);
/* The IRQ line's level, the model's (IRQS as last computed); -1 for any
 * other line and for DW1000_IOLINE_NONE. */
int  _dw1000_ioline_get(dw1000_ioline_t line);



/*----------------------------------------------------------------------*/
/* SPI                                                                  */
/*----------------------------------------------------------------------*/

/* @p error: the first transfer failed since the driver last cleared it,
 * read through the driver's SPI error hook below. @p fail, a test hook:
 * when not 0, the @p fail-th transfer from now fails, as a bus does: a
 * write not delivered, a read returning zeros (the OSAL contract). */
typedef struct dw1000_spi_driver {
    struct dw1000_emulation *emulation;
    int                      error;
    unsigned                 fail;
} dw1000_spi_driver_t;

/* The driver's optional SPI error hook (<dw1000/dw1000.h>) */
#define DW1000_SPI_ERROR(spi)        ((spi)->error != 0)
#define DW1000_SPI_ERROR_CLEAR(spi)  ((void)((spi)->error = 0))

void _dw1000_spi_send(dw1000_spi_driver_t *spi,
              uint8_t *hdr, size_t hdrlen, uint8_t *data, size_t datalen);
void _dw1000_spi_recv(dw1000_spi_driver_t *spi,
              uint8_t *hdr, size_t hdrlen, uint8_t *data, size_t datalen);

void _dw1000_spi_low_speed(dw1000_spi_driver_t *spi);

void _dw1000_spi_high_speed(dw1000_spi_driver_t *spi);

#endif
