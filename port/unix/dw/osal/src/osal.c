/*
 * Copyright (c) 2018-2019
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "dw1000/osal.h"
#include "dw1000/dw1000_time.h"
#include <string.h>
#include <time.h>


/* The host clock (<dw1000/dw1000_time.h>). CLOCK_MONOTONIC, because a step
 * of the wall clock (NTP, a user setting the time) must not move it; it
 * cannot fail with a valid clock id and a valid pointer, so its result is
 * not checked.
 */
dw1000_time_t
dw1000_now(void) {
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (dw1000_time_t)ts.tv_sec * 1000000u +
	   (dw1000_time_t)(ts.tv_nsec / 1000);
}

static inline
void _dw1000_spi_record(dw1000_spi_driver_t *spi, int rc) {
    if (rc < 0 && spi->error == 0)
        spi->error = rc;
}

void _dw1000_spi_send(dw1000_spi_driver_t *spi,
		      uint8_t *hdr,  size_t hdrlen,
		      uint8_t *data, size_t datalen) {
    const struct bitters_spi_transfer xfr[] = {
        { .tx = hdr,  .len = hdrlen  },
	{ .tx = data, .len = datalen }
    };

    int rc = bitters_spi_transfer(spi->dev, xfr, 2);
    _dw1000_spi_record(spi, rc);
}

void _dw1000_spi_recv(dw1000_spi_driver_t *spi,
		      uint8_t *hdr,  size_t hdrlen,
		      uint8_t *data, size_t datalen) {
    const struct bitters_spi_transfer xfr[] = {
        { .tx = hdr,  .len = hdrlen  },
	{ .rx = data, .len = datalen }
    };

    int rc = bitters_spi_transfer(spi->dev, xfr, 2);
    _dw1000_spi_record(spi, rc);
    if (rc < 0)
        memset(data, 0, datalen);
}

void _dw1000_spi_low_speed(dw1000_spi_driver_t *spi) {
    _dw1000_spi_record(spi, bitters_spi_set_speed(spi->dev, spi->low_speed));
}

void _dw1000_spi_high_speed(dw1000_spi_driver_t *spi) {
    _dw1000_spi_record(spi, bitters_spi_set_speed(spi->dev, spi->high_speed));
}
