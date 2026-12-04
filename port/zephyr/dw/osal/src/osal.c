/*
 * Copyright (c) 2018-2020
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "dw1000/osal.h"
#include "dw1000/dw1000_time.h"
#include <string.h>


/* The host clock (<dw1000/dw1000_time.h>). Ticks rather than
 * k_uptime_get(), which is milliseconds; k_ticks_to_us_floor64() converts
 * whatever CONFIG_SYS_CLOCK_TICKS_PER_SEC is, and k_uptime_ticks() is 64
 * bits and safe from an interrupt handler.
 */
dw1000_time_t
dw1000_now(void) {
    return (dw1000_time_t)k_ticks_to_us_floor64(k_uptime_ticks());
}


/* Keep the first failure for the caller to find (see the error field):
 * asserting here would take the node down on a transient bus error,
 * and returning nothing leaves a zeroed read passing for register
 * content. */
static inline
void _dw1000_spi_record(dw1000_spi_driver_t *spi, int rc) {
    if (rc < 0 && spi->error == 0)
        spi->error = rc;
}

/* A register access is a header of 1 to 3 bytes and its data. Handed
 * to the SPI driver as two buffers, each one becomes its own transfer
 * with its own interrupt, which on the nRF52840 SPIM3 adds about 19 us
 * to a 5-byte access (52 us against 33 us as one buffer). An access
 * small enough is therefore assembled into one buffer on the stack;
 * larger ones (frame data) keep the two buffers, where the copy would
 * cost more than the second transfer saves.
 *
 * What a second buffer costs is the SPI controller's own, so the limit
 * is CONFIG_DW1000_SPI_ONE_BUFFER_MAX, and 0 (or the symbol left
 * undefined) compiles the one-buffer path out: the limit is then a
 * constant no length passes, and the small paths below are dead code.
 * The buffers keep one octet in that case, an array of none not being
 * C. */
#if CONFIG_DW1000_SPI_ONE_BUFFER_MAX > 0
#define DW1000_SPI_ONE_BUFFER_MAX  CONFIG_DW1000_SPI_ONE_BUFFER_MAX
#define DW1000_SPI_ONE_BUFFER_SIZE CONFIG_DW1000_SPI_ONE_BUFFER_MAX
#else
#define DW1000_SPI_ONE_BUFFER_MAX  0
#define DW1000_SPI_ONE_BUFFER_SIZE 1
#endif

static inline
bool _dw1000_spi_fits_one_buffer(size_t len) {
    return (DW1000_SPI_ONE_BUFFER_MAX > 0) &&
	   (len <= DW1000_SPI_ONE_BUFFER_MAX);
}

void _dw1000_spi_send(dw1000_spi_driver_t *spi,
		      uint8_t *hdr,  size_t hdrlen,
		      uint8_t *data, size_t datalen) {
    // The small write: header and data in one buffer, and nothing
    // asked back, so no receive buffer either
    if (_dw1000_spi_fits_one_buffer(hdrlen + datalen)) {
	uint8_t out[DW1000_SPI_ONE_BUFFER_SIZE];

	memcpy(out,          hdr,  hdrlen);
	memcpy(out + hdrlen, data, datalen);

	const struct spi_buf_set one = {
	    .buffers = (struct spi_buf []) { { .buf = out,
					       .len = hdrlen + datalen } },
	    .count   = 1,
	};

	_dw1000_spi_record(spi, spi_write(spi->dev, spi->config, &one));
	return;
    }

    const struct spi_buf_set tx = {
        .buffers = (struct spi_buf []) { { .buf = hdr,  .len = hdrlen  },
					 { .buf = data, .len = datalen } },
	.count   = 2,
    };

    _dw1000_spi_record(spi, spi_write(spi->dev, spi->config, &tx));
}

void _dw1000_spi_recv(dw1000_spi_driver_t *spi,
		      uint8_t *hdr,  size_t hdrlen,
		      uint8_t *data, size_t datalen) {
    // The small read: one buffer each way, both spanning the whole
    // access. The SPI layer ends a transfer where the shorter of the
    // two current buffers ends, a NULL one included, so a header sent
    // on its own, or skipped on its own, would split the transfer
    // again. Zeros follow the header on the way out (the chip ignores
    // them, and the stack's content stays off the bus).
    if (_dw1000_spi_fits_one_buffer(hdrlen + datalen)) {
	const size_t len = hdrlen + datalen;
	uint8_t out[DW1000_SPI_ONE_BUFFER_SIZE];
	uint8_t in [DW1000_SPI_ONE_BUFFER_SIZE];

	memcpy(out, hdr, hdrlen);
	memset(out + hdrlen, 0, datalen);

	const struct spi_buf_set one_tx = {
	    .buffers = (struct spi_buf []) { { .buf = out, .len = len } },
	    .count   = 1,
	};
	const struct spi_buf_set one_rx = {
	    .buffers = (struct spi_buf []) { { .buf = in,  .len = len } },
	    .count   = 1,
	};

	int rc = spi_transceive(spi->dev, spi->config, &one_tx, &one_rx);
	_dw1000_spi_record(spi, rc);
	// A failed read must not pass for register content (see below)
	if (rc < 0)
	    memset(data, 0, datalen);
	else
	    memcpy(data, in + hdrlen, datalen);
	return;
    }

    const struct spi_buf_set tx = {
        .buffers = (struct spi_buf []) { { .buf = hdr,  .len = hdrlen  },
					 { .buf = NULL, .len = datalen } },
	.count   = 2,
    };
    const struct spi_buf_set rx = {
        .buffers = (struct spi_buf []) { { .buf = NULL, .len = hdrlen  },
					 { .buf = data, .len = datalen } },
	.count   = 2,
    };

    int rc = spi_transceive(spi->dev, spi->config, &tx, &rx);
    _dw1000_spi_record(spi, rc);
    /* The read helpers (_dw1000_reg_read8/16/32/64) hand us an
     * uninitialised stack local and return it whatever happens, so a
     * failed transfer must not leave it holding what the stack held:
     * zero it, so it can never pass for register content. */
    if (rc < 0)
        memset(data, 0, datalen);
}

/* Also starts the cycle clock (CONFIG_DW1000_CYCLE_CLOCK), once:
 * dw1000_initialise() calls this before its first transfer, and nothing
 * reads the clock before dw1000_initialise(). Here rather than at
 * the clock's first read, which would put a test on every timed
 * transfer, inside the time measured. */
void _dw1000_spi_low_speed(dw1000_spi_driver_t *spi) {
#if defined(CONFIG_DW1000_CYCLE_CLOCK)
    static bool clock_started;
    if (! clock_started) {
#if DT_HAS_CHOSEN(decawave_dw1000_profile_counter)
	// A counter that is not ready, or not 32 bits wide, would give
	// every transfer a wrong time: stop here rather than profile
	const struct device *counter = DW1000_CYCLE_COUNTER;
	if (! device_is_ready(counter) ||
	    (counter_get_max_top_value(counter) != UINT32_MAX)) {
	    printk("dw1000: profile counter %s not ready or not 32-bit\n",
		   counter->name);
	    k_panic();
	}
	const int rc = counter_start(counter);
	if ((rc != 0) && (rc != -EALREADY)) {
	    printk("dw1000: profile counter %s: start failed (%d)\n",
		   counter->name, rc);
	    k_panic();
	}
#else
	timing_init();
	timing_start();
#endif
	clock_started = true;
    }
#endif
    spi->config = spi->config_low_speed;
}

void _dw1000_spi_high_speed(dw1000_spi_driver_t *spi) {
    spi->config = spi->config_high_speed;
}
