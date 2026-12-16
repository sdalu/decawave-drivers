/*
 * Copyright (c) 2018-2020,2023-2024
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_OSAL_H
#define DW1000_OSAL_H

/* The generated header is <zephyr/version.h> in every kernel recent
 * enough to have it; the unprefixed one survives only as a legacy
 * include path, gone by default since Zephyr 4.5. Older kernels have
 * only <version.h>. */
#if __has_include(<zephyr/version.h>)
#include <zephyr/version.h>
#else
#include <version.h>
#endif

#if (KERNEL_VERSION_NUMBER < 0x030100) || defined(CONFIG_LEGACY_INCLUDE_PATH)
#include <kernel.h>
#include <drivers/gpio.h>
#include <drivers/spi.h>
#else
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#endif

#include "sys/_iovec.h"


/*----------------------------------------------------------------------*/
/* Config                                                               */
/*----------------------------------------------------------------------*/

#if defined(CONFIG_DW1000_PROPRIETARY_PREAMBLE_LENGTH)
#define DW1000_WITH_PROPRIETARY_PREAMBLE_LENGTH		1
#else
#define DW1000_WITH_PROPRIETARY_PREAMBLE_LENGTH		0
#endif

#if defined(CONFIG_DW1000_PROPRIETARY_SFD)
#define DW1000_WITH_PROPRIETARY_SFD			1
#else
#define DW1000_WITH_PROPRIETARY_SFD			0
#endif

#if defined(CONFIG_DW1000_PROPRIETARY_LONG_FRAME)
#define DW1000_WITH_PROPRIETARY_LONG_FRAME		1
#else
#define DW1000_WITH_PROPRIETARY_LONG_FRAME		0
#endif

#if defined(CONFIG_DW1000_SFD_TIMEOUT)
#define DW1000_WITH_SFD_TIMEOUT				1
#else
#define DW1000_WITH_SFD_TIMEOUT				0
#endif

#if defined(CONFIG_DW1000_LEAD_ALLOWANCE_US)
#define DW1000_TX_LEAD_ALLOWANCE_US	CONFIG_DW1000_LEAD_ALLOWANCE_US
#endif

#if CONFIG_DW1000_SFD_TIMEOUT_DEFAULT > 0
#define DW1000_WITH_SFD_TIMEOUT_DEFAULT			1
#define DW1000_SFD_TIMEOUT_DEFAULT	CONFIG_DW1000_SFD_TIMEOUT_DEFAULT
#else
#define DW1000_WITH_SFD_TIMEOUT_DEFAULT			0
#endif

#if defined(CONFIG_DW1000_EVENT_COUNTERS)
#define DW1000_WITH_EVENT_COUNTERS			1
#else
#define DW1000_WITH_EVENT_COUNTERS			0
#endif

#if defined(CONFIG_DW1000_ACCUMULATOR)
#define DW1000_WITH_ACCUMULATOR				1
#else
#define DW1000_WITH_ACCUMULATOR				0
#endif

#if defined(CONFIG_DW1000_TEMP_COMPENSATION)
#define DW1000_WITH_TEMP_COMPENSATION			1
#else
#define DW1000_WITH_TEMP_COMPENSATION			0
#endif

#if defined(CONFIG_DW1000_PROFILING)
#define DW1000_WITH_PROFILING				1
#else
#define DW1000_WITH_PROFILING				0
#endif

#if defined(CONFIG_DW1000_PROFILING_TXSTRT)
#define DW1000_WITH_PROFILING_TXSTRT			1
#else
#define DW1000_WITH_PROFILING_TXSTRT			0
#endif

#if defined(CONFIG_DW1000_PROFILING_SPI)
#define DW1000_WITH_PROFILING_SPI			1
#else
#define DW1000_WITH_PROFILING_SPI			0
#endif

#if defined(CONFIG_DW1000_TEST_FORCE)
#define DW1000_WITH_TEST_FORCE				1
#else
#define DW1000_WITH_TEST_FORCE				0
#endif

#if defined(CONFIG_DW1000_SPI_COUNT)
#define DW1000_WITH_SPI_COUNT				1
#else
#define DW1000_WITH_SPI_COUNT				0
#endif

/*----------------------------------------------------------------------*/
/* Debug / Assert                                                       */
/*----------------------------------------------------------------------*/

#define DW1000_ASSERT(x, reason) __ASSERT(x, reason)


/*----------------------------------------------------------------------*/
/* Time                                                                 */
/*----------------------------------------------------------------------*/

static inline  void
_dw1000_delay_usec(uint16_t us) {
    k_busy_wait(us);
}

static inline void
_dw1000_delay_msec(uint16_t ms) {
    while (ms != 0) {
#if KERNEL_VERSION_NUMBER < 0x020300
        ms = k_sleep(ms);
#else
	ms = k_msleep(ms);
#endif
    }
}

/* A host clock, dw1000_now() in src/osal.c (<dw1000/dw1000_time.h>). */
#define DW1000_HOST_CLOCK 1

/* The cycle clock (CONFIG_DW1000_CYCLE_CLOCK, which
 * CONFIG_DW1000_PROFILING_SPI selects), a 32-bit counter, so
 * that a difference of two readings kept to 32 bits wraps correctly.
 * Started by _dw1000_spi_low_speed() (src/osal.c), which
 * dw1000_initialise() calls before any transfer.
 *
 * With a counter chosen in the devicetree
 * (decawave,dw1000-profile-counter), that counter: it runs while the
 * core sleeps, so a transfer the thread waits for in k_sem_take() is
 * timed whole. On an nRF52840, a TIMER at prescaler 0, 16 MHz.
 *
 * Without one, the timing API (CONFIG_TIMING_FUNCTIONS, which the
 * option then selects): on a Cortex-M the DWT cycle counter at the CPU
 * clock, which stops while the core sleeps in WFI, so a transfer counts
 * only the CPU's own time around it.
 *
 * The kernel's cycle counter would do for neither, at 32768 Hz on an
 * nRF52 with the RTC system timer. */
#if defined(CONFIG_DW1000_CYCLE_CLOCK)
#define DW1000_CYCLE_CLOCK 1

#if DT_HAS_CHOSEN(decawave_dw1000_profile_counter)
#if (KERNEL_VERSION_NUMBER < 0x030100) || defined(CONFIG_LEGACY_INCLUDE_PATH)
#include <drivers/counter.h>
#else
#include <zephyr/drivers/counter.h>
#endif

#define DW1000_CYCLE_COUNTER \
    DEVICE_DT_GET(DT_CHOSEN(decawave_dw1000_profile_counter))
#define DW1000_CYCLE_CLOCK_ELAPSED 1

/* _dw1000_spi_low_speed() has checked the counter is ready, started
 * and 32 bits wide, so the read has no failure left to report */
static inline uint32_t
_dw1000_cycles_get(void) {
    uint32_t ticks = 0;
    (void)counter_get_value(DW1000_CYCLE_COUNTER, &ticks);
    return ticks;
}

static inline uint32_t
_dw1000_cycles_hz(void) {
    return counter_get_frequency(DW1000_CYCLE_COUNTER);
}
#else
#if (KERNEL_VERSION_NUMBER < 0x030100) || defined(CONFIG_LEGACY_INCLUDE_PATH)
#include <timing/timing.h>
#else
#include <zephyr/timing/timing.h>
#endif

/* On a Cortex-M the DWT cycle counter, stopped while the core sleeps */
#define DW1000_CYCLE_CLOCK_ELAPSED 0

static inline uint32_t
_dw1000_cycles_get(void) {
    return (uint32_t)timing_counter_get();
}

static inline uint32_t
_dw1000_cycles_hz(void) {
    return (uint32_t)timing_freq_get();
}
#endif
#endif


/*----------------------------------------------------------------------*/
/* IO line                                                              */
/*----------------------------------------------------------------------*/

struct dw1000_ioline {
#if KERNEL_VERSION_NUMBER < 0x020400
    struct device *gpio_dev;
#else
    const struct device *gpio_dev;
#endif
    uint32_t gpio_pin;
};
typedef struct dw1000_ioline *dw1000_ioline_t;

#define DW1000_IOLINE_NONE NULL

static inline void
_dw1000_ioline_set(dw1000_ioline_t line) {
#if KERNEL_VERSION_NUMBER < 0x020200
    gpio_pin_write(line->gpio_dev, line->gpio_pin, 1);
#else
    gpio_pin_set_raw(line->gpio_dev, line->gpio_pin, 1);
#endif
}

static inline void
_dw1000_ioline_clear(dw1000_ioline_t line) {
#if KERNEL_VERSION_NUMBER < 0x020200
    gpio_pin_write(line->gpio_dev, line->gpio_pin, 0);
#else
    gpio_pin_set_raw(line->gpio_dev, line->gpio_pin, 0);
#endif
}

/* Reset pair: drive low, then let go to high impedance (an input). */
#if KERNEL_VERSION_NUMBER < 0x020200
#error "_dw1000_ioline_pull_low/_release need Zephyr 2.2 (gpio_pin_configure flags)"
#endif

static inline void
_dw1000_ioline_pull_low(dw1000_ioline_t line) {
    gpio_pin_configure(line->gpio_dev, line->gpio_pin, GPIO_OUTPUT_LOW);
}

static inline void
_dw1000_ioline_release(dw1000_ioline_t line) {
    gpio_pin_configure(line->gpio_dev, line->gpio_pin, GPIO_INPUT);
}

/* The line's physical level: gpio_pin_get_raw() ignores GPIO_ACTIVE_LOW,
 * as _dw1000_ioline_set()'s gpio_pin_set_raw() does, so a devicetree
 * flag cannot invert what the chip drives. -1 on an error (-EIO,
 * -EWOULDBLOCK) or with no line. Zephyr 2.2 or later, as the reset pair
 * above. */
static inline int
_dw1000_ioline_get(dw1000_ioline_t line) {
    if (line == DW1000_IOLINE_NONE)
        return -1;
    const int value = gpio_pin_get_raw(line->gpio_dev, line->gpio_pin);
    return value < 0 ? -1 : value;
}



/*----------------------------------------------------------------------*/
/* SPI                                                                  */
/*----------------------------------------------------------------------*/

typedef struct dw1000_spi_driver {
#if KERNEL_VERSION_NUMBER < 0x020400
    struct device     *dev;
#else
    const struct device *dev;
#endif
    struct spi_config *config_low_speed;
    struct spi_config *config_high_speed;
    struct spi_config *config;
    /* First failure of a transfer since the field was last cleared
     * (a negative errno), 0 when all transfers went through. The
     * driver has no error path: a failed read zeroes its buffer so it
     * can never pass for data, so the caller must look here to tell a
     * failure from a register that really did read 0.
     * Cleared by whoever reports it. */
    int                error;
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
