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

int
forward_frame(const struct forward_opts *opts,
	      const struct forward_sink *sinks, size_t nsinks,
	      const struct capture_frame *frame,
	      unsigned long lost_ring, unsigned long lost_chip,
	      bool *passed)
{
    int         rc   = 0;
    const char *note = NULL;
    char        line[DISSECT_LINE_MAX];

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

	if (opts->filter && !dissect_accept(&df)) {
	    *passed = false;
	    return 0;
	}

	if (opts->want_line &&
	    (dissect_describe(&df, line, sizeof(line)) > 0))
	    note = line;
    }

    *passed = true;

    for (size_t i = 0; i < nsinks; i++) {
	if (sinks[i].write(sinks[i].ctx, frame, note,
			   lost_ring, lost_chip) < 0)
	    rc = -1;
    }

    return rc;
}

int
forward_close(const struct forward_sink *sinks, size_t nsinks)
{
    int rc = 0;

    for (size_t i = 0; i < nsinks; i++) {
	if ((sinks[i].close != NULL) && (sinks[i].close(sinks[i].ctx) < 0))
	    rc = -1;
    }

    return rc;
}

/*
 * Local Variables:
 * c-basic-offset: 4
 * End:
 */
