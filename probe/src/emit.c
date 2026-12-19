/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file    emit.c
 * @brief   dw1000_emit(): every line the probe writes, numbered and
 *          checked, to the OSAL's console.
 *
 * The one place every line passes, on the Pi and on a board: the roles
 * write SETUP, PARAMS, READY and the CIR lines here, and each host its
 * buffered lines when the run is over. So the trailer is added here,
 * once, the same on both: `*N:CRC` (dw1000_probe_trailer_format()), N
 * counting the run's lines from 1 at SETUP (_dw1000_probe_emit_reset()),
 * in the order they reach the console. A line the console mangles fails
 * its CRC; one it loses leaves a gap in N.
 *
 * Free of <dw1000/dw1000.h>. One counter of static RAM, 4 octets; the
 * trailer is made on the stack and never held.
 */

#include <stdint.h>

#include <dw1000/probe/osal.h>
#include <dw1000/probe/record.h>

#include "emit.h"

static uint32_t emit_lines;   /* lines written since the run's SETUP */

void
_dw1000_probe_emit_reset(void)
{
    emit_lines = 0;
}

void
dw1000_emit(const char *line)
{
    char trailer[DW1000_PROBE_TRAILER_MAX];

    emit_lines++;
    (void)dw1000_probe_trailer_format(trailer, sizeof(trailer), emit_lines,
                                      line);
    dw1000_console(line, trailer);
}
