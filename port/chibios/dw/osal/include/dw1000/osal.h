/*
 * Copyright (c) 2018-2019,2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_OSAL_H
#define DW1000_OSAL_H

#include <ch.h>
#include <hal.h>

#include "sys/_iovec.h"


/*----------------------------------------------------------------------*/
/* Config                                                               */
/*----------------------------------------------------------------------*/


//#define DW1000_WITH_PROPRIETARY_PREAMBLE_LENGTH 




/*----------------------------------------------------------------------*/
/* Debug / Assert                                                       */
/*----------------------------------------------------------------------*/

#define DW1000_ASSERT(x, reason) osalDbgAssert(x, reason)



/*----------------------------------------------------------------------*/
/* Time                                                                 */
/*----------------------------------------------------------------------*/

static inline  void
_dw1000_delay_usec(uint16_t us) {
    osalThreadSleepMicroseconds(us);
}

static inline void
_dw1000_delay_msec(uint16_t ms) {
    osalThreadSleepMilliseconds(ms);
}

/* A host clock, dw1000_now() in src/dw_osal.c (<dw1000/dw1000_time.h>),
 * only where the kernel keeps a 64-bit time: see there.
 */
#if (CH_CFG_ST_RESOLUTION == 64) ||					\
    ((CH_CFG_ST_RESOLUTION == 32) && (CH_CFG_USE_TIMESTAMP == TRUE))
#define DW1000_HOST_CLOCK 1
#else
#define DW1000_HOST_CLOCK 0
#endif



/*----------------------------------------------------------------------*/
/* IO line                                                              */
/*----------------------------------------------------------------------*/

typedef ioline_t dw1000_ioline_t;

#define DW1000_IOLINE_NONE PAL_NOLINE

static inline void
_dw1000_ioline_set(dw1000_ioline_t line) {
    palSetLine(line);
}

static inline void
_dw1000_ioline_clear(dw1000_ioline_t line) {
    palClearLine(line);
}

/* Reset pair: the level is cleared before the mode changes, so the pin
 * never drives high; release returns it to high impedance. */
static inline void
_dw1000_ioline_pull_low(dw1000_ioline_t line) {
    palClearLine(line);
    palSetLineMode(line, PAL_MODE_OUTPUT_PUSHPULL);
}

static inline void
_dw1000_ioline_release(dw1000_ioline_t line) {
    palSetLineMode(line, PAL_MODE_INPUT);
}

/* The line's level: not read on this port, which no bench has verified;
 * -1, as for DW1000_IOLINE_NONE. */
static inline int
_dw1000_ioline_get(dw1000_ioline_t line) {
    (void)line;
    return -1;
}



/*----------------------------------------------------------------------*/
/* SPI                                                                  */
/*----------------------------------------------------------------------*/

typedef struct dw1000_spi_driver {
    SPIDriver *drv;
    const SPIConfig *low_cfg;
    const SPIConfig *high_cfg;
    /* First failure of a transfer since the field was last cleared
     * (a ChibiOS msg_t, so MSG_TIMEOUT or MSG_RESET), 0 when all
     * transfers went through. The driver has no error path: a failed
     * read zeroes its buffer so it can never pass for data, so the
     * caller must look here to tell a failure from a register that
     * really did read 0. Cleared by whoever reports it.
     *
     * The transfers set it on the SPI v2 API only: the v1 spiSend()
     * and spiReceive() return void and report nothing. A bus that
     * would not start sets it on v2, and on v1 from HAL 9. The field
     * is carried in every case so the interface stays the same as the
     * unix and zephyr ports. */
    int error;
} dw1000_spi_driver_t;

/* The driver's optional SPI error hook (<dw1000/dw1000.h>): @p error,
 * the first failure since the driver last cleared it. */
#define DW1000_SPI_ERROR(spi)        ((spi)->error != 0)
#define DW1000_SPI_ERROR_CLEAR(spi)  ((void)((spi)->error = 0))

void _dw1000_spi_send(dw1000_spi_driver_t *spi,
	      uint8_t *hdr, size_t hdrlen, uint8_t *data, size_t datalen);
void _dw1000_spi_recv(dw1000_spi_driver_t *spi,
	      uint8_t *hdr, size_t hdrlen, uint8_t *data, size_t datalen);

void _dw1000_spi_low_speed(dw1000_spi_driver_t *spi);

void _dw1000_spi_high_speed(dw1000_spi_driver_t *spi);

#endif
