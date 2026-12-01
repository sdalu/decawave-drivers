/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_PROBE_CONFIG_H
#define DW1000_PROBE_CONFIG_H

/*
 * Pin map for a Raspberry Pi carrying a DW1000 HAT, modelled directly on
 * rpi-redskin/config.h, the working example of wiring this driver to
 * bitters on this exact hardware. Kept identical (SPI0/CE0, reset on
 * P1_18, wakeup on P1_16, interrupt on P1_15) so a bench that already
 * has redskin wired up needs nothing rewired to also run this probe.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <bitters/rpi.h>
#include <bitters/version.h>

/* The reset line asks for no pull (BITTERS_GPIO_BIAS_DISABLED), which an
 * older bitters drops on an output without a word. */
#if !BITTERS_VERSION_AT_LEAST(1, 3, 4)
#error "bitters 1.3.4 or later is required: bias on an output line"
#endif

#include "options.h"

#define RPI_DW1000_MOSI         BITTERS_RPI_SPI0_MOSI	// RPI_P1_19
#define RPI_DW1000_MISO         BITTERS_RPI_SPI0_MISO	// RPI_P1_21
#define RPI_DW1000_SCLK         BITTERS_RPI_SPI0_SCLK	// RPI_P1_23
#define RPI_DW1000_SS           BITTERS_RPI_SPI0_CE0	// RPI_P1_24

#define RPI_DW1000_SPI		BITTERS_RPI_SPI0
#define RPI_DW1000_WAKEUP       BITTERS_RPI_P1_16
#define RPI_DW1000_RESET        BITTERS_RPI_P1_18
#define RPI_DW1000_IRQ          BITTERS_RPI_P1_15

#define RPI_GPIO_PIN_INITIALIZER(name)					\
    BITTERS_GPIO_PIN_INITIALIZER(BITTERS_RPI_GPIO_CHIP, RPI_##name)

#define RPI_SPI_INITIALIZER(name, ce)					\
    BITTERS_SPI_INITIALIZER(RPI_##name, ce)

#define INFO(x, ...)					\
    fprintf(stdout, x "\n", ##__VA_ARGS__)

#define WARN_ERRNO(x, ...)				\
    WARN(x " (%s)", ##__VA_ARGS__, strerror(errno))

#define DIE_ERRNO(x, ...)				\
    DIE(x " (%s)", ##__VA_ARGS__, strerror(errno))

#endif
