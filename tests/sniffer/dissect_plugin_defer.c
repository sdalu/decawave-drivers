/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * A fixture for tests/sniffer/dissect.c: a loaded dissector that defers
 * to the compiled-in dissector it shadows, the way DISSECT_ABI 3 lets a
 * plugin do. Its name is "defer", so the test registers a compiled-in
 * dissector of that name to be shadowed, or none to see NULL.
 *
 * A frame whose first byte is 0x7f is one it declines on its own, without
 * asking the shadowed dissector, so the test can tell a registry that
 * wrongly consults the shadowed one from a plugin that defers.
 */

#include <stdio.h>
#include <string.h>

#include "dissect.h"

static const struct dissector *behind;
static char                    at_open[64];

static int
_open(const char *args, const struct dissector *shadowed)
{
    static const struct dissect_frame probe;	/* all zero: length 0 */

    (void)args;
    behind = shadowed;
    at_open[0] = '\0';

    /* What the shadowed dissector says to an empty frame, kept to show
     * that it was already open by now. */
    if ((shadowed != NULL) && (shadowed->describe != NULL))
	(void)shadowed->describe(&probe, at_open, sizeof(at_open));
    return 0;
}

static bool
_declined(const struct dissect_frame *frame)
{
    return (frame->length > 0) && (frame->data[0] == 0x7f);
}

static bool
_accept(const struct dissect_frame *frame)
{
    if (_declined(frame) || (behind == NULL) || (behind->accept == NULL))
	return false;
    return behind->accept(frame);
}

static size_t
_describe(const struct dissect_frame *frame, char *out, size_t outsz)
{
    char inner[48] = "";
    int  n;

    if (_declined(frame))
	return 0;
    if (behind == NULL) {
	n = snprintf(out, outsz, "defer(none)");
    } else {
	if (behind->describe != NULL)
	    (void)behind->describe(frame, inner, sizeof(inner));
	n = snprintf(out, outsz, "defer(%s): %s [open saw: %s]",
		     behind->name, inner, at_open);
    }
    return (n < 0) ? 0 : (size_t)n;
}

static const struct dissector plugin_defer = {
    .abi      = DISSECT_ABI,
    .name     = "defer",
    .version  = "fixture",
    .open     = _open,
    .accept   = _accept,
    .describe = _describe,
};

DISSECT_EXPORT const struct dissector *uwb_dissector(void);

DISSECT_EXPORT const struct dissector *
uwb_dissector(void)
{
    return &plugin_defer;
}
