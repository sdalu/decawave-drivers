/*
 * Copyright (c) 2018-2019,2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>

#include "dw1000/osal.h"
#include "dw1000/dw1000_time.h"


/* The host clock (<dw1000/dw1000_time.h>), offered only where the kernel
 * keeps a 64-bit time, as <dw1000/osal.h> decides:
 *
 *  - CH_CFG_ST_RESOLUTION == 64: the system time itself, which
 *    chVTGetSystemTimeX() reads from any context;
 *  - CH_CFG_ST_RESOLUTION == 32 with CH_CFG_USE_TIMESTAMP: the 64-bit
 *    time stamp. chVTGetTimeStamp() takes chSysLock(), which is wrong
 *    from an interrupt handler or under the lock, so the I-class call is
 *    made inside chSysGetStatusAndLockX(), which works from every
 *    context. The stamp stays monotonic only if it is read at least once
 *    per wrap of the 32-bit system time, 2^32 / CH_CFG_ST_FREQUENCY
 *    seconds (about 71 minutes at 1 MHz, 5 days at 10 kHz): an
 *    application that may go longer without calling dw1000_now() keeps
 *    it in step with a periodic virtual timer that reads it;
 *  - otherwise (16 bits, or 32 without time stamps) no host clock.
 *
 * The ticks become microseconds by whole seconds and a remainder rather
 * than through TIME_I2US(), whose result is a 32-bit time_usecs_t that
 * would wrap; neither product here can overflow 64 bits.
 */
#if DW1000_HOST_CLOCK
dw1000_time_t
dw1000_now(void) {
    const uint64_t hz = (uint64_t)CH_CFG_ST_FREQUENCY;
    uint64_t       ticks;
#if CH_CFG_ST_RESOLUTION == 64
    ticks = (uint64_t)chVTGetSystemTimeX();
#else
    const syssts_t sts = chSysGetStatusAndLockX();
    ticks = (uint64_t)chVTGetTimeStampI();
    chSysRestoreStatusX(sts);
#endif
    return (ticks / hz) * 1000000u + ((ticks % hz) * 1000000u) / hz;
}
#endif


/*
 * ChibiOS has two SPI APIs. The low level driver selects between them
 * by defining HAL_LLD_SELECT_SPI_V2. The v2 spiSend() and spiReceive()
 * return a msg_t (MSG_OK, MSG_TIMEOUT or MSG_RESET); the v1 ones return
 * void, so there a failed transfer cannot be told from a good one at
 * all. spiStart() returns a msg_t in v2, and in v1 too from HAL 9 on
 * (ChibiOS 21.x); before that it returns void.
 *
 * Each call is wrapped so the transfer code below reads the same either
 * way; where the API reports nothing the wrapper evaluates to MSG_OK,
 * which is all "no error was reported" can mean there.
 *
 * The blocking calls exist only with the synchronous API enabled:
 * SPI_USE_SYNCHRONIZATION in v2, SPI_USE_WAIT in v1. Without it they
 * are not declared, so say which setting is missing.
 */
#if defined(HAL_LLD_SELECT_SPI_V2)
#if SPI_USE_SYNCHRONIZATION != TRUE
#error "the DW1000 port needs SPI_USE_SYNCHRONIZATION (SPI v2) in halconf.h"
#endif
#define DW1000_SPI_SEND(drv, n, buf)     spiSend(drv, n, buf)
#define DW1000_SPI_RECEIVE(drv, n, buf)  spiReceive(drv, n, buf)
#define DW1000_SPI_START(drv, cfg)       spiStart(drv, cfg)
#else
#if SPI_USE_WAIT != TRUE
#error "the DW1000 port needs SPI_USE_WAIT (SPI v1) in halconf.h"
#endif
#define DW1000_SPI_SEND(drv, n, buf)     (spiSend(drv, n, buf),    MSG_OK)
#define DW1000_SPI_RECEIVE(drv, n, buf)  (spiReceive(drv, n, buf), MSG_OK)
#if CH_HAL_MAJOR >= 9
#define DW1000_SPI_START(drv, cfg)       spiStart(drv, cfg)
#else
#define DW1000_SPI_START(drv, cfg)       (spiStart(drv, cfg),      MSG_OK)
#endif
#endif


/* Keep the first failure for the caller to find (see the error field):
 * asserting here would take the node down on a transient bus error,
 * and returning nothing leaves a zeroed read passing for register
 * content. */
static inline
void _dw1000_spi_record(dw1000_spi_driver_t *spi, msg_t msg) {
    if ((msg != MSG_OK) && (spi->error == 0))
	spi->error = (int)msg;
}


/*
 * A zero length transfer must not reach spiSend() or spiReceive():
 * both open with osalDbgCheck((spip != NULL) && (n > 0U) && ...), which
 * halts the system through chSysHalt() whenever CH_DBG_ENABLE_CHECKS is
 * set. Without the check the transfer is started anyway and the calling
 * thread waits on a completion interrupt that never arrives, with chip
 * select held low. The check is in the v1 and the v2 API alike.
 *
 * The header is never empty (_dw1000_spi_header() always builds at
 * least one byte) but the data segment is, for a register access with
 * no payload or an iovec entry of length 0.
 */

void _dw1000_spi_send(dw1000_spi_driver_t *spi,
		      uint8_t *hdr,  size_t hdrlen,
		      uint8_t *data, size_t datalen) {
    msg_t msg;

    spiSelect  (spi->drv);
    msg = DW1000_SPI_SEND(spi->drv, hdrlen,  hdr );  // Send register request
    if ((msg == MSG_OK) && (datalen > 0))
	msg = DW1000_SPI_SEND(spi->drv, datalen, data);  // Write data
    spiUnselect(spi->drv);

    _dw1000_spi_record(spi, msg);
}

void _dw1000_spi_recv(dw1000_spi_driver_t *spi,
		      uint8_t *hdr,  size_t hdrlen,
		      uint8_t *data, size_t datalen) {
    msg_t msg;

    spiSelect  (spi->drv);
    msg = DW1000_SPI_SEND(spi->drv, hdrlen,  hdr );  // Send register request
    if ((msg == MSG_OK) && (datalen > 0))
	msg = DW1000_SPI_RECEIVE(spi->drv, datalen, data);  // Read data
    spiUnselect(spi->drv);

    _dw1000_spi_record(spi, msg);
    /* The read helpers (_dw1000_reg_read8/16/32/64) hand us an
     * uninitialised stack local and return it whatever happens, so a
     * failed transfer must not leave it holding what the stack held:
     * zero it, so it can never pass for register content. */
    if (msg != MSG_OK)
	memset(data, 0, datalen);
}

/* spiStart() reports a configuration the driver rejected, on the v2 API
 * and on v1 from HAL 9. A bus that would not start is worth the same
 * latch as a transfer that failed on it. */
void _dw1000_spi_low_speed(dw1000_spi_driver_t *spi) {
    _dw1000_spi_record(spi, DW1000_SPI_START(spi->drv, spi->low_cfg));
}

void _dw1000_spi_high_speed(dw1000_spi_driver_t *spi) {
    _dw1000_spi_record(spi, DW1000_SPI_START(spi->drv, spi->high_cfg));
}
