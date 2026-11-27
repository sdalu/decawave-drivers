/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Private to probe/src: the line format's rule for a string field, shared
 * by every file that writes a line (record.c, settle.c, radio.c). Not
 * under include/ because the format is the probe's to keep, not an
 * application's to reuse.
 *
 * Free of <dw1000/dw1000.h>, as record.c and settle.c are.
 */

#ifndef __DW1000_PROBE_FMT_H__
#define __DW1000_PROBE_FMT_H__

#include <stddef.h>

/* A string field as a line prints it: "-" when it has no value, so that
 * every field keeps one and the line splits the same way. */
static inline const char *
fmt_str(const char *s)
{
    return (s != NULL && s[0] != '\0') ? s : "-";
}

#endif
