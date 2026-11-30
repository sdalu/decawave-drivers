/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdbool.h>
#include <stddef.h>

#include "forward.h"
#include "dissect.h"

/* How much room a dissector gets for its one line. It shares the pcapng
 * packet comment with the radio metadata, which takes most of
 * pcapng.c's 224 bytes, so this is deliberately the smaller half: a
 * dissector's job here is one line, not a decode tree. */
#define DISSECT_LINE_MAX	128

/* Marks a sink failed and releases it. The sink's own write has already
 * said why it failed, so nothing is reported here. */
static void
_fail(struct forward_sink *s)
{
    s->failed = true;
    if (!s->closed) {
	s->closed = true;
	if ((s->close != NULL) && (s->close(s->ctx) < 0))
	    s->close_failed = true;
    }
}

enum forward_result
forward_frame(const struct forward_opts *opts,
	      struct forward_sink *sinks, size_t nsinks,
	      const struct capture_frame *frame,
	      unsigned long lost_ring, unsigned long lost_chip)
{
    enum forward_result res  = FORWARD_DELIVERED;
    const char         *note = NULL;
    char                line[DISSECT_LINE_MAX];

    /* The dissectors, and the only place they run: on the forwarding
     * loop's thread, never in the receive callback. A dissector is
     * exactly the unbounded work the ring exists to keep out of rx_ok,
     * and a slow one shows up here as the ring's high-water mark
     * climbing toward its depth, which is the number that says whether
     * it is affordable.
     *
     * accept() first, so a frame nothing wants costs neither a describe()
     * nor a syscall. describe() only when a line has somewhere to go.
     */
    if (dissect_count() > 0) {
	struct dissect_frame df;

	capture_to_dissect(&df, frame);

	if (opts->filter && !dissect_accept(&df))
	    return FORWARD_FILTERED;

	if (opts->want_line &&
	    (dissect_describe(&df, line, sizeof(line)) > 0))
	    note = line;
    }

    for (size_t i = 0; i < nsinks; i++) {
	struct forward_sink *s = &sinks[i];

	if (s->failed)
	    continue;
	if (s->write(s->ctx, frame, note, lost_ring, lost_chip) < 0) {
	    _fail(s);
	    res = FORWARD_NOT_DELIVERED;
	} else {
	    s->written++;
	}
    }

    return res;
}

size_t
forward_outputs_open(const struct forward_sink *sinks, size_t nsinks)
{
    size_t n = 0;

    for (size_t i = 0; i < nsinks; i++) {
	if (sinks[i].output && !sinks[i].failed)
	    n++;
    }
    return n;
}

int
forward_close(struct forward_sink *sinks, size_t nsinks)
{
    int rc = 0;

    for (size_t i = 0; i < nsinks; i++) {
	struct forward_sink *s = &sinks[i];

	if (!s->closed) {
	    s->closed = true;
	    if ((s->close != NULL) && (s->close(s->ctx) < 0))
		s->close_failed = true;
	}
	if (s->close_failed)
	    rc = -1;
    }

    return rc;
}

/*
 * Local Variables:
 * c-basic-offset: 4
 * End:
 */
