/*
 * Copyright (c) 2018-2019
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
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

#include <bitters/gpio.h>
#include <bitters/spi.h>
#include <bitters/delay.h>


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
    bitters_delay_usec(us);
}

static inline void
_dw1000_delay_msec(uint16_t ms) {
    bitters_delay_msec(ms);
}

/* A host clock, dw1000_now() in src/osal.c (<dw1000/dw1000_time.h>). */
#define DW1000_HOST_CLOCK 1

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

typedef bitters_gpio_pin_t *dw1000_ioline_t;

#define DW1000_IOLINE_NONE BITTERS_GPIO_PIN_NONE

static inline void
_dw1000_ioline_set(dw1000_ioline_t line) {
    bitters_gpio_pin_write(line, 1);
}

static inline void
_dw1000_ioline_clear(dw1000_ioline_t line) {
    bitters_gpio_pin_write(line, 0);
}

/* The reset line is requested open-drain (BITTERS_GPIO_MODE_OPEN_DRAIN):
 * bitters cannot reconfigure a requested line, so writing 1 lets go of it. */
static inline void
_dw1000_ioline_pull_low(dw1000_ioline_t line) {
    bitters_gpio_pin_write(line, 0);
}

static inline void
_dw1000_ioline_release(dw1000_ioline_t line) {
    bitters_gpio_pin_write(line, 1);
}

/* The line's level as bitters reads it: the physical one for a pin
 * enabled without active_low, as the probe and the sniffer enable theirs;
 * -1 when the read fails or there is no line. */
static inline int
_dw1000_ioline_get(dw1000_ioline_t line) {
    int value;

    if (line == DW1000_IOLINE_NONE || bitters_gpio_pin_read(line, &value) < 0)
        return -1;
    return value;
}



/*----------------------------------------------------------------------*/
/* SPI                                                                  */
/*----------------------------------------------------------------------*/

typedef struct dw1000_spi_driver {
    struct bitters_spi      *dev;
    struct bitters_spi_cfg  *config;
    uint32_t      	     high_speed;
    uint32_t	             low_speed;
    int                      error;
} dw1000_spi_driver_t;

/* The driver's optional SPI error hook (<dw1000/dw1000.h>): @p error, the
 * first bitters failure since the driver last cleared it */
#define DW1000_SPI_ERROR(spi)        ((spi)->error != 0)
#define DW1000_SPI_ERROR_CLEAR(spi)  ((void)((spi)->error = 0))

void _dw1000_spi_send(dw1000_spi_driver_t *spi,
              uint8_t *hdr, size_t hdrlen, uint8_t *data, size_t datalen);
void _dw1000_spi_recv(dw1000_spi_driver_t *spi,
              uint8_t *hdr, size_t hdrlen, uint8_t *data, size_t datalen);

void _dw1000_spi_low_speed(dw1000_spi_driver_t *spi);

void _dw1000_spi_high_speed(dw1000_spi_driver_t *spi);

#endif
