/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Private to probe/src: what a role takes from the run the application
 * set (<dw1000/probe/run.h>), and its END line. Not under include/
 * because only the roles write these.
 */

#ifndef DW1000_PROBE_RUN_IMPL_H
#define DW1000_PROBE_RUN_IMPL_H

#include <dw1000/dw1000.h>
#include <dw1000/probe/record.h>
#include <dw1000/probe/run.h>

/* The run's params for @p role, the library's defaults when the
 * application set none, the driver's three switches as dw1000_init()
 * was given them. The role then writes in the values it was called
 * with, and its PARAMS line says what ran. */
void _dw1000_probe_params_for(struct dw1000_probe_params *p, dw1000_t *dw,
                              dw1000_probe_role_t role);

/* The run's id, for an origin's `run=`: NULL when none was set. */
const char *_dw1000_probe_run_id(void);

/* `END <body> node= role= [end=] run=` to @p emit_line, the body
 * written by @p fmt: the role's results, as keys. */
__attribute__((format(printf, 3, 4)))
void _dw1000_probe_end_emit(void (*emit_line)(const char *line),
                            const struct dw1000_probe_origin *origin,
                            const char *fmt, ...);

#endif
