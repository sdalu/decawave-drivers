/*
 * Copyright (c) 2018-2019,2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_OSAL_H
#define DW1000_OSAL_H

#include "FreeRTOS.h"
#include "task.h"
#include "cfassert.h"
#include "sleepus.h"
#include "deck_constants.h"
#include "deck_digital.h"
#include "deck_spi.h"
#include "sys/_iovec.h"


/*----------------------------------------------------------------------*/
/* Debug / Assert                                                       */
/*----------------------------------------------------------------------*/

#define DW1000_ASSERT(x, reason)  do			\
	if (!(x)) { __asm__ __volatile__ ("bkpt #1"); } \
    while(0)



/*----------------------------------------------------------------------*/
/* Time (using CF sleepus.c and FreeRTOS)                               */
/*----------------------------------------------------------------------*/

static inline
void _dw1000_delay_usec(uint16_t us) {
    sleepus(us);
}

static inline
void _dw1000_delay_msec(uint16_t ms) {
    vTaskDelay(pdMS_TO_TICKS(ms));
}

/* A host clock, dw1000_now() in src/osal.c (<dw1000/dw1000_time.h>). */
#define DW1000_HOST_CLOCK 1



/*----------------------------------------------------------------------*/
/* IO line (using CF deck_digital.c wrapper)                            */
/*----------------------------------------------------------------------*/

#define DECK_MAX_PIN 13

typedef uint32_t dw1000_ioline_t;

#define DW1000_IOLINE_NONE 0

static inline void
_dw1000_ioline_set(dw1000_ioline_t line) {
    if (line > 0xFFFF) {
	GPIO_TypeDef *port;
	uint16_t      pin  = line & 0xFFFF;
	switch(line >> 16) {
	case 3: port = GPIOC; break;
	default:
	    /* No mapping for this port index, so there is no pin to drive.
	     * Returning leaves the line alone; falling through would call
	     * GPIO_WriteBit() with an uninitialised pointer, and
	     * DW1000_ASSERT is a bkpt that does not stop a build running
	     * without a debugger attached. */
	    DW1000_ASSERT(0, "unhandled GPIO port");
	    return;
	}
	GPIO_WriteBit(port, pin, 1);
    } else {
	digitalWrite(line, HIGH);
    }
}

static inline void
_dw1000_ioline_clear(dw1000_ioline_t line) {
    if (line > 0xFFFF) {
	GPIO_TypeDef *port;
	uint16_t      pin  = line & 0xFFFF;
	switch(line >> 16) {
	case 3: port = GPIOC; break;
	default:
	    /* No mapping for this port index, so there is no pin to drive.
	     * Returning leaves the line alone; falling through would call
	     * GPIO_WriteBit() with an uninitialised pointer, and
	     * DW1000_ASSERT is a bkpt that does not stop a build running
	     * without a debugger attached. */
	    DW1000_ASSERT(0, "unhandled GPIO port");
	    return;
	}
	GPIO_WriteBit(port, pin, 0);
    } else {
	digitalWrite(line, LOW);
    }
}

/* The reset line: pulled low, then let go to high impedance, never
 * driven high (datasheet §5.6.3.1). The level is written before the
 * pin turns output, so it never drives the previous high. Deck pins go
 * through the deck API (pinMode's OUTPUT is push-pull, INPUT no pull),
 * as the Loco deck driver resets its DW1000; GPIOC lines get the same
 * GPIO_Init settings pinMode() uses. */
static inline void
_dw1000_ioline_reset_mode(dw1000_ioline_t line, int output) {
    if (line > 0xFFFF) {
	GPIO_TypeDef *port;
	uint16_t      pin  = line & 0xFFFF;
	switch(line >> 16) {
	case 3: port = GPIOC; break;
	default:
	    /* No mapping for this port index: see _dw1000_ioline_set(). */
	    DW1000_ASSERT(0, "unhandled GPIO port");
	    return;
	}
	GPIO_InitTypeDef init = { 0 };
	init.GPIO_Pin   = pin;
	init.GPIO_Mode  = output ? GPIO_Mode_OUT : GPIO_Mode_IN;
	init.GPIO_OType = GPIO_OType_PP;
	init.GPIO_PuPd  = GPIO_PuPd_NOPULL;
	init.GPIO_Speed = GPIO_Medium_Speed;
	if (output)
	    GPIO_WriteBit(port, pin, 0);
	GPIO_Init(port, &init);
    } else {
	if (output)
	    digitalWrite(line, LOW);
	pinMode(line, output ? OUTPUT : INPUT);
    }
}

static inline void
_dw1000_ioline_pull_low(dw1000_ioline_t line) {
    _dw1000_ioline_reset_mode(line, 1);
}

static inline void
_dw1000_ioline_release(dw1000_ioline_t line) {
    _dw1000_ioline_reset_mode(line, 0);
}

/* The line's level: not read on this port, which no bench has verified;
 * -1, as for DW1000_IOLINE_NONE. */
static inline int
_dw1000_ioline_get(dw1000_ioline_t line) {
    (void)line;
    return -1;
}



/*----------------------------------------------------------------------*/
/* SPI (using CF deck_spi.c wrapper)                                    */
/*----------------------------------------------------------------------*/

typedef struct dw1000_spi_driver {
    dw1000_ioline_t cs_pin;
    uint16_t speed;
    /* First failure of a transfer since the field was last cleared
     * (-1; spiExchange() reports only a boolean), 0 when all transfers
     * went through. The driver has no error path: a failed read zeroes
     * its buffer so it can never pass for data, so the caller must look
     * here to tell a failure from a register that really did read 0.
     * Cleared by whoever reports it. */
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

static inline
void _dw1000_spi_low_speed(dw1000_spi_driver_t *spi) {
    /* dw1000_initialise() calls this in thread context before any
     * transfer, which makes it the port's init hook: sleepus(0) starts
     * the Crazyflie microsecond timer once, through sleepus()'s own
     * guard, so dw1000_now() never reads it unstarted. Calling
     * initUsecTimer() directly would restart the count instead.
     */
    sleepus(0);
    spi->speed = SPI_BAUDRATE_2MHZ;
}

static inline
void _dw1000_spi_high_speed(dw1000_spi_driver_t *spi) {
    spi->speed = SPI_BAUDRATE_21MHZ;
}

#endif
