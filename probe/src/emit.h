/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Private to probe/src: the line counter dw1000_emit() numbers the
 * console's lines with (emit.c).
 */

#ifndef DW1000_PROBE_EMIT_H
#define DW1000_PROBE_EMIT_H

/* Number the next line 1: the run's SETUP line, which
 * dw1000_probe_setup_emit() writes first. */
void _dw1000_probe_emit_reset(void);

#endif
